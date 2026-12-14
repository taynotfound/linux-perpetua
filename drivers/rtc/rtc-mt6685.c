// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6685 RTC. */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>
#include <linux/rtc.h>
#include <linux/spmi.h>
#include <linux/unaligned.h>

#define MT6685_RTC_CKPDN	0x514
#define MT6685_RTC_CKPDN_SET	0x515
#define MT6685_RTC_CKPDN_CLR	0x516
#define MT6685_RTC_CKPDN_MASK	(BIT(4) | BIT(5))
#define MT6685_RTC_INT_CON	0x528
#define MT6685_RTC_INT_STATUS	0x534
#define MT6685_RTC_INT_RTC	BIT(0)

#define MT6685_RTC_BBPU		0x08
#define MT6685_RTC_BBPU_KEY	0x4300
#define MT6685_RTC_BBPU_PWREN	BIT(0)
#define MT6685_RTC_BBPU_RESET_AL	BIT(3)
#define MT6685_RTC_BBPU_CBUSY	BIT(6)
#define MT6685_RTC_IRQ_STA	0x0a
#define MT6685_RTC_IRQ_EN	0x0c
#define MT6685_RTC_IRQ_AL	BIT(0)
#define MT6685_RTC_AL_MASK	0x10
#define MT6685_RTC_AL_MASK_DOW	BIT(4)
#define MT6685_RTC_TC_SEC	0x12
#define MT6685_RTC_AL_SEC	0x20
#define MT6685_RTC_WRTGR	0x42
#define MT6685_RTC_YEAR_BASE	1968

enum mt6685_calendar_field {
	SEC, MIN, HOUR, DAY, WDAY, MONTH, YEAR, NUM_FIELDS,
};

static const u16 mt6685_calendar_mask[NUM_FIELDS] = {
	[SEC] = 0x3f,
	[MIN] = 0x3f,
	[HOUR] = 0x1f,
	[DAY] = 0x1f,
	[MONTH] = 0x0f,
	[YEAR] = 0x7f,
};

struct mt6685_rtc {
	struct spmi_device *spmi;
	struct rtc_device *rtc_dev;
	u16 base;
};

static int mt6685_rtc_read_counter(struct mt6685_rtc *rtc, u16 offset)
{
	u8 data[2];
	int ret;

	ret = spmi_ext_register_readl(rtc->spmi, rtc->base + offset,
				      data, sizeof(data));
	if (ret)
		return ret;

	return get_unaligned_le16(data);
}

/* The alarm registers have the time counters' layout. */
static void mt6685_rtc_fields_to_tm(const u16 *counters, struct rtc_time *tm)
{
	tm->tm_sec = counters[SEC] & mt6685_calendar_mask[SEC];
	tm->tm_min = counters[MIN] & mt6685_calendar_mask[MIN];
	tm->tm_hour = counters[HOUR] & mt6685_calendar_mask[HOUR];
	tm->tm_mday = counters[DAY] & mt6685_calendar_mask[DAY];
	tm->tm_mon = (counters[MONTH] & mt6685_calendar_mask[MONTH]) - 1;
	tm->tm_year = (counters[YEAR] & mt6685_calendar_mask[YEAR]) +
		      MT6685_RTC_YEAR_BASE - 1900;
}

static void mt6685_rtc_tm_to_fields(const struct rtc_time *tm, u16 *counters)
{
	counters[SEC] = tm->tm_sec;
	counters[MIN] = tm->tm_min;
	counters[HOUR] = tm->tm_hour;
	counters[DAY] = tm->tm_mday;
	counters[WDAY] = 0;
	counters[MONTH] = tm->tm_mon + 1;
	counters[YEAR] = tm->tm_year + 1900 - MT6685_RTC_YEAR_BASE;
}

static int mt6685_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	u16 counters[NUM_FIELDS];
	int attempt, i, ret;

	/* The PMIC exposes live counters. Retry a snapshot spanning a tick. */
	for (attempt = 0; attempt < 3; attempt++) {
		for (i = 0; i < ARRAY_SIZE(counters); i++) {
			ret = mt6685_rtc_read_counter(rtc, MT6685_RTC_TC_SEC + 2 * i);
			if (ret < 0)
				return ret;
			counters[i] = ret;
		}

		ret = mt6685_rtc_read_counter(rtc, MT6685_RTC_TC_SEC);
		if (ret < 0)
			return ret;
		if ((ret & mt6685_calendar_mask[SEC]) ==
		    (counters[SEC] & mt6685_calendar_mask[SEC]))
			break;
	}
	if (attempt == 3)
		return -EAGAIN;

	mt6685_rtc_fields_to_tm(counters, tm);
	ret = rtc_valid_tm(tm);
	if (ret)
		return ret;
	/* Derive weekday and yearday from the date, as weekday can be stale. */
	rtc_time64_to_tm(rtc_tm_to_time64(tm), tm);

	return 0;
}

static int mt6685_rtc_write_counter(struct mt6685_rtc *rtc, u16 offset, u16 val)
{
	u8 data[2];

	put_unaligned_le16(val, data);
	return spmi_ext_register_writel(rtc->spmi, rtc->base + offset,
					data, sizeof(data));
}

static int mt6685_rtc_wait_ready(struct mt6685_rtc *rtc)
{
	int bbpu, ret;

	ret = read_poll_timeout(mt6685_rtc_read_counter, bbpu,
				bbpu < 0 || !(bbpu & MT6685_RTC_BBPU_CBUSY),
				50, USEC_PER_SEC, false, rtc, MT6685_RTC_BBPU);
	return ret ? ret : min(bbpu, 0);
}

/* Latch the written registers into the RTC. */
static int mt6685_rtc_write_trigger(struct mt6685_rtc *rtc)
{
	int ret = mt6685_rtc_write_counter(rtc, MT6685_RTC_WRTGR, 1);

	return ret ? ret : mt6685_rtc_wait_ready(rtc);
}

static int mt6685_rtc_update_counter(struct mt6685_rtc *rtc, u16 offset,
				     u16 mask, u16 val)
{
	int ret = mt6685_rtc_read_counter(rtc, offset);

	if (ret < 0)
		return ret;
	return mt6685_rtc_write_counter(rtc, offset, (ret & ~mask) | val);
}

/* Time or alarm fields from @start; only the bits each field owns change. */
static int mt6685_rtc_write_fields(struct mt6685_rtc *rtc, u16 start,
				   const u16 *counters)
{
	int field, ret;
	u16 mask;

	for (field = 0; field < NUM_FIELDS; field++) {
		mask = mt6685_calendar_mask[field];
		if (!mask)
			continue;

		ret = mt6685_rtc_update_counter(rtc, start + 2 * field, mask,
						counters[field]);
		if (ret)
			return ret;
	}
	return 0;
}

static int mt6685_rtc_commit_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	time64_t written, requested = rtc_tm_to_time64(tm);
	struct rtc_time readback;
	u16 counters[NUM_FIELDS];
	int ret;

	mt6685_rtc_tm_to_fields(tm, counters);
	ret = mt6685_rtc_wait_ready(rtc);
	if (ret)
		return ret;
	ret = mt6685_rtc_write_fields(rtc, MT6685_RTC_TC_SEC, counters);
	if (ret)
		return ret;
	ret = mt6685_rtc_write_trigger(rtc);
	if (ret)
		return ret;

	ret = mt6685_rtc_read_time(dev, &readback);
	if (ret)
		return ret;
	written = rtc_tm_to_time64(&readback);
	return written < requested || written > requested + 1 ? -EIO : 0;
}

/*
 * Keep both RTC clocks running during a write. @gates gets the gates that
 * were set, for mt6685_rtc_clocks_restore().
 */
static int mt6685_rtc_clocks_on(struct mt6685_rtc *rtc, u8 *gates)
{
	int ret;

	*gates = 0;
	ret = spmi_ext_register_readl(rtc->spmi, MT6685_RTC_CKPDN, gates, 1);
	if (ret)
		return ret;
	*gates &= MT6685_RTC_CKPDN_MASK;
	if (!*gates)
		return 0;

	ret = spmi_ext_register_writel(rtc->spmi, MT6685_RTC_CKPDN_CLR, gates, 1);
	if (!ret)
		usleep_range(1000, 1500);
	return ret;
}

static int mt6685_rtc_clocks_restore(struct mt6685_rtc *rtc, u8 gates)
{
	int ret;

	if (!gates)
		return 0;
	ret = spmi_ext_register_writel(rtc->spmi, MT6685_RTC_CKPDN_SET, &gates, 1);
	if (ret)
		dev_err(&rtc->rtc_dev->dev, "Failed to restore RTC clock gates: %d\n",
			ret);
	return ret;
}

static int mt6685_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	int ret, restore;
	u8 gates;

	ret = mt6685_rtc_clocks_on(rtc, &gates);
	if (!ret)
		ret = mt6685_rtc_commit_time(dev, tm);
	restore = mt6685_rtc_clocks_restore(rtc, gates);
	return ret ? ret : restore;
}

static int mt6685_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	u16 counters[NUM_FIELDS];
	int i, ret;

	ret = mt6685_rtc_read_counter(rtc, MT6685_RTC_IRQ_EN);
	if (ret < 0)
		return ret;
	alm->enabled = !!(ret & MT6685_RTC_IRQ_AL);

	for (i = 0; i < NUM_FIELDS; i++) {
		ret = mt6685_rtc_read_counter(rtc, MT6685_RTC_AL_SEC + 2 * i);
		if (ret < 0)
			return ret;
		counters[i] = ret;
	}
	mt6685_rtc_fields_to_tm(counters, &alm->time);
	return 0;
}

/* Called with the clocks on. The alarm compares every field but the weekday. */
static int mt6685_rtc_commit_alarm(struct mt6685_rtc *rtc, struct rtc_wkalrm *alm)
{
	u16 counters[NUM_FIELDS];
	int ret;

	mt6685_rtc_tm_to_fields(&alm->time, counters);
	ret = mt6685_rtc_write_fields(rtc, MT6685_RTC_AL_SEC, counters);
	if (ret)
		return ret;
	ret = mt6685_rtc_write_counter(rtc, MT6685_RTC_AL_MASK,
				       MT6685_RTC_AL_MASK_DOW);
	if (ret)
		return ret;
	ret = mt6685_rtc_update_counter(rtc, MT6685_RTC_IRQ_EN, MT6685_RTC_IRQ_AL,
					alm->enabled ? MT6685_RTC_IRQ_AL : 0);
	if (ret)
		return ret;
	/* The trigger latches time and enable together, so no half-set alarm fires. */
	return mt6685_rtc_write_trigger(rtc);
}

static int mt6685_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	int ret, restore;
	u8 gates;

	ret = mt6685_rtc_clocks_on(rtc, &gates);
	if (!ret)
		ret = mt6685_rtc_commit_alarm(rtc, alm);
	restore = mt6685_rtc_clocks_restore(rtc, gates);
	return ret ? ret : restore;
}

static int mt6685_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	int ret, restore;
	u8 gates;

	ret = mt6685_rtc_clocks_on(rtc, &gates);
	if (!ret)
		ret = mt6685_rtc_update_counter(rtc, MT6685_RTC_IRQ_EN,
						MT6685_RTC_IRQ_AL,
						enabled ? MT6685_RTC_IRQ_AL : 0);
	if (!ret)
		ret = mt6685_rtc_write_trigger(rtc);
	restore = mt6685_rtc_clocks_restore(rtc, gates);
	return ret ? ret : restore;
}

/* Reached through the PMIF's RCS interrupt for this PMIC's slave ID. */
static irqreturn_t mt6685_rtc_irq(int irq, void *data)
{
	struct mt6685_rtc *rtc = data;
	bool top_pending = false;
	int sta, ret;
	u8 top[2], gates;

	rtc_lock(rtc->rtc_dev);
	ret = mt6685_rtc_clocks_on(rtc, &gates);
	/* IRQ_STA clears on read. */
	sta = ret ? ret : mt6685_rtc_read_counter(rtc, MT6685_RTC_IRQ_STA);

	/* The top status is write-1-to-clear; the PMIC asks again until it is clear. */
	if (!spmi_ext_register_readl(rtc->spmi, MT6685_RTC_INT_STATUS, top,
				     sizeof(top)) && (top[0] || top[1])) {
		spmi_ext_register_writel(rtc->spmi, MT6685_RTC_INT_STATUS, top,
					 sizeof(top));
		top_pending = true;
	}

	if (sta > 0 && (sta & MT6685_RTC_IRQ_AL)) {
		/*
		 * One shot, as the RTC core expects. Also reset the alarm status
		 * in BBPU, which otherwise stays set as a power-on request; the
		 * vendor driver does the same with PWREN kept on.
		 */
		ret = mt6685_rtc_update_counter(rtc, MT6685_RTC_IRQ_EN,
						MT6685_RTC_IRQ_AL, 0);
		if (!ret)
			ret = mt6685_rtc_write_counter(rtc, MT6685_RTC_BBPU,
						       MT6685_RTC_BBPU_KEY |
						       MT6685_RTC_BBPU_PWREN |
						       MT6685_RTC_BBPU_RESET_AL);
		if (!ret)
			ret = mt6685_rtc_write_trigger(rtc);
		if (ret)
			dev_err(&rtc->rtc_dev->dev, "Cannot clear the alarm: %d\n", ret);
	}
	mt6685_rtc_clocks_restore(rtc, gates);
	rtc_unlock(rtc->rtc_dev);

	if (sta <= 0 || !(sta & MT6685_RTC_IRQ_AL))
		return sta > 0 || top_pending ? IRQ_HANDLED : IRQ_NONE;

	rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops mt6685_rtc_ops = {
	.read_time = mt6685_rtc_read_time,
	.set_time = mt6685_rtc_set_time,
	.read_alarm = mt6685_rtc_read_alarm,
	.set_alarm = mt6685_rtc_set_alarm,
	.alarm_irq_enable = mt6685_rtc_alarm_irq_enable,
};

static int mt6685_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtc_device *rtc_dev;
	struct mt6685_rtc *rtc;
	u32 base;
	u8 int_con;
	int irq, ret;

	if (!dev->parent ||
	    !of_device_is_compatible(dev->parent->of_node,
				     "mediatek,mt6685-consys-regmap"))
		return -ENODEV;

	ret = device_property_read_u32(dev, "reg", &base);
	if (ret)
		return dev_err_probe(dev, ret, "Cannot read RTC register base\n");
	if (base > U16_MAX - MT6685_RTC_WRTGR - 1)
		return -EINVAL;

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->spmi = to_spmi_device(dev->parent);
	rtc->base = base;
	platform_set_drvdata(pdev, rtc);

	rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc_dev))
		return PTR_ERR(rtc_dev);

	rtc->rtc_dev = rtc_dev;
	rtc_dev->ops = &mt6685_rtc_ops;
	rtc_dev->range_min = 0;
	rtc_dev->range_max = 3976214399LL; /* 2095-12-31 23:59:59 UTC */

	/* Without an interrupt the RTC keeps time only. */
	irq = platform_get_irq_optional(pdev, 0);
	if (irq == -EPROBE_DEFER)
		return irq;
	if (irq > 0) {
		/*
		 * Let the RTC raise the PMIC's interrupt, as the vendor driver
		 * does. Its _SET register at 0x52a does not take on this PMIC.
		 */
		ret = spmi_ext_register_readl(rtc->spmi, MT6685_RTC_INT_CON,
					      &int_con, sizeof(int_con));
		if (!ret && !(int_con & MT6685_RTC_INT_RTC)) {
			int_con |= MT6685_RTC_INT_RTC;
			ret = spmi_ext_register_writel(rtc->spmi, MT6685_RTC_INT_CON,
						       &int_con, sizeof(int_con));
		}
		if (ret)
			return dev_err_probe(dev, ret, "Cannot enable the RTC interrupt\n");
		ret = devm_request_threaded_irq(dev, irq, NULL, mt6685_rtc_irq,
						IRQF_ONESHOT, dev_name(dev), rtc);
		if (ret)
			return dev_err_probe(dev, ret, "Cannot request the alarm IRQ\n");
		ret = devm_device_init_wakeup(dev);
		if (!ret)
			ret = devm_pm_set_wake_irq(dev, irq);
		if (ret)
			return dev_err_probe(dev, ret, "Cannot make the alarm a wakeup\n");
	} else {
		clear_bit(RTC_FEATURE_ALARM, rtc_dev->features);
	}

	return devm_rtc_register_device(rtc_dev);
}

/*
 * At power-off, clear PWREN and the alarm, as the vendor driver does at
 * shutdown (and mt6323-poweroff does to power those PMICs off). Power-on
 * alarms are not supported. Reboots are left alone.
 */
static void mt6685_rtc_shutdown(struct platform_device *pdev)
{
	struct mt6685_rtc *rtc = platform_get_drvdata(pdev);
	int ret;
	u8 gates;

	if (system_state != SYSTEM_POWER_OFF)
		return;
	ret = mt6685_rtc_clocks_on(rtc, &gates);
	if (!ret)
		ret = mt6685_rtc_update_counter(rtc, MT6685_RTC_IRQ_EN,
						MT6685_RTC_IRQ_AL, 0);
	if (!ret)
		ret = mt6685_rtc_write_counter(rtc, MT6685_RTC_BBPU,
					       MT6685_RTC_BBPU_KEY);
	if (!ret)
		ret = mt6685_rtc_write_trigger(rtc);
	mt6685_rtc_clocks_restore(rtc, gates);
	if (ret)
		dev_err(&pdev->dev, "Cannot clear PWREN: %d\n", ret);
}

static const struct of_device_id mt6685_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6685-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6685_rtc_of_match);

static struct platform_driver mt6685_rtc_driver = {
	.probe = mt6685_rtc_probe,
	.shutdown = mt6685_rtc_shutdown,
	.driver = {
		.name = "mt6685-rtc",
		.of_match_table = mt6685_rtc_of_match,
	},
};
module_platform_driver(mt6685_rtc_driver);

MODULE_DESCRIPTION("MediaTek MT6685 RTC");
MODULE_LICENSE("GPL");
