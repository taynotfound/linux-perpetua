// SPDX-License-Identifier: GPL-2.0-only
/* MediaTek MT6685 RTC. */

#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/rtc.h>
#include <linux/spmi.h>
#include <linux/unaligned.h>

#define MT6685_RTC_CKPDN	0x514
#define MT6685_RTC_CKPDN_SET	0x515
#define MT6685_RTC_CKPDN_CLR	0x516
#define MT6685_RTC_CKPDN_MASK	(BIT(4) | BIT(5))

#define MT6685_RTC_BBPU		0x08
#define MT6685_RTC_BBPU_CBUSY	BIT(6)
#define MT6685_RTC_TC_SEC	0x12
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

	tm->tm_sec = counters[SEC] & mt6685_calendar_mask[SEC];
	tm->tm_min = counters[MIN] & mt6685_calendar_mask[MIN];
	tm->tm_hour = counters[HOUR] & mt6685_calendar_mask[HOUR];
	tm->tm_mday = counters[DAY] & mt6685_calendar_mask[DAY];
	tm->tm_mon = (counters[MONTH] & mt6685_calendar_mask[MONTH]) - 1;
	tm->tm_year = (counters[YEAR] & mt6685_calendar_mask[YEAR]) +
		      MT6685_RTC_YEAR_BASE - 1900;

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

static int mt6685_rtc_commit_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	const u16 counters[NUM_FIELDS] = {
		[SEC] = tm->tm_sec,
		[MIN] = tm->tm_min,
		[HOUR] = tm->tm_hour,
		[DAY] = tm->tm_mday,
		[MONTH] = tm->tm_mon + 1,
		[YEAR] = tm->tm_year + 1900 - MT6685_RTC_YEAR_BASE,
	};
	time64_t written, requested = rtc_tm_to_time64(tm);
	struct rtc_time readback;
	int field, ret;
	u16 offset, mask;

	ret = mt6685_rtc_wait_ready(rtc);
	if (ret)
		return ret;

	for (field = 0; field < NUM_FIELDS; field++) {
		mask = mt6685_calendar_mask[field];
		if (!mask)
			continue;

		offset = MT6685_RTC_TC_SEC + 2 * field;
		ret = mt6685_rtc_read_counter(rtc, offset);
		if (ret < 0)
			return ret;
		ret = mt6685_rtc_write_counter(rtc, offset,
					       (ret & ~mask) | counters[field]);
		if (ret)
			return ret;
	}

	ret = mt6685_rtc_write_counter(rtc, MT6685_RTC_WRTGR, 1);
	if (ret)
		return ret;
	ret = mt6685_rtc_wait_ready(rtc);
	if (ret)
		return ret;

	ret = mt6685_rtc_read_time(dev, &readback);
	if (ret)
		return ret;
	written = rtc_tm_to_time64(&readback);
	return written < requested || written > requested + 1 ? -EIO : 0;
}

static int mt6685_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct mt6685_rtc *rtc = dev_get_drvdata(dev);
	u8 clock_bits;
	int ret, restore;

	ret = spmi_ext_register_readl(rtc->spmi, MT6685_RTC_CKPDN,
				      &clock_bits, sizeof(clock_bits));
	if (ret)
		return ret;
	clock_bits &= MT6685_RTC_CKPDN_MASK;
	if (!clock_bits)
		return mt6685_rtc_commit_time(dev, tm);

	/* Keep both RTC clocks running during the write, then restore the gates. */
	ret = spmi_ext_register_writel(rtc->spmi, MT6685_RTC_CKPDN_CLR,
					&clock_bits, sizeof(clock_bits));
	if (!ret) {
		usleep_range(1000, 1500);
		ret = mt6685_rtc_commit_time(dev, tm);
	}

	restore = spmi_ext_register_writel(rtc->spmi, MT6685_RTC_CKPDN_SET,
					    &clock_bits, sizeof(clock_bits));
	if (restore)
		dev_err(dev, "Failed to restore RTC clock gates: %d\n", restore);
	return ret ? ret : restore;
}

static const struct rtc_class_ops mt6685_rtc_ops = {
	.read_time = mt6685_rtc_read_time,
	.set_time = mt6685_rtc_set_time,
};

static int mt6685_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtc_device *rtc_dev;
	struct mt6685_rtc *rtc;
	u32 base;
	int ret;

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

	rtc_dev->ops = &mt6685_rtc_ops;
	rtc_dev->range_min = 0;
	rtc_dev->range_max = 3976214399LL; /* 2095-12-31 23:59:59 UTC */

	return devm_rtc_register_device(rtc_dev);
}

static const struct of_device_id mt6685_rtc_of_match[] = {
	{ .compatible = "mediatek,mt6685-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6685_rtc_of_match);

static struct platform_driver mt6685_rtc_driver = {
	.probe = mt6685_rtc_probe,
	.driver = {
		.name = "mt6685-rtc",
		.of_match_table = mt6685_rtc_of_match,
	},
};
module_platform_driver(mt6685_rtc_driver);

MODULE_DESCRIPTION("MediaTek MT6685 RTC");
MODULE_LICENSE("GPL");
