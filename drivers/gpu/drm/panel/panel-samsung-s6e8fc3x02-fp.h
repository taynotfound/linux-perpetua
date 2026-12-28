/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * /dev/fp_illumination for the S6E8FC3X02: the stock driver's fingerprint
 * high brightness mode (its hbm_mode_store), which brightens the whole panel
 * while the compositor shows the optical sensor's spot. Disable, close,
 * blank and a 3 s timeout restore normal mode at the backlight's level.
 * The pattern follows panel-samsung-ams643ag01-fp.h in linux-perpetua.
 */

#define S6E8FC3X02_FP_TIMEOUT_MS	3000

struct s6e8fc3x02_fp {
	struct kref refs;
	/* Serialises opened/ctx; taken before ctx->lock, never after it. */
	struct mutex lock;
	struct miscdevice misc;
	struct delayed_work timeout;
	struct s6e8fc3x02 *ctx;
	bool opened;
	bool registered;
};

/* Stock HBM off: F0 key, WRCTRLD 0x20, DBV at the backlight level, F7 update. */
static int s6e8fc3x02_fp_off_locked(struct s6e8fc3x02_fp *fp)
{
	struct s6e8fc3x02 *ctx = fp->ctx;
	struct mipi_dsi_multi_context dsi_ctx;
	unsigned long flags;
	u8 dbv[3];

	cancel_delayed_work(&fp->timeout);
	if (!ctx)
		return 0;
	mutex_lock(&ctx->lock);
	if (!ctx->hbm || !ctx->prepared) {
		ctx->hbm = false;
		mutex_unlock(&ctx->lock);
		return 0;
	}
	s6e8fc3x02_dbv(ctx, dbv);
	dsi_ctx = (struct mipi_dsi_multi_context) { .dsi = ctx->dsi };
	flags = s6e8fc3x02_hs_begin(ctx);
	s6e8fc3x02_write_seq(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	s6e8fc3x02_write_seq(&dsi_ctx, 0x53, 0x20);
	s6e8fc3x02_write(&dsi_ctx, dbv, sizeof(dbv));
	s6e8fc3x02_write_seq(&dsi_ctx, 0xf7, 0x0b);
	s6e8fc3x02_write_seq(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	ctx->dsi->mode_flags = flags;
	if (dsi_ctx.accum_err)
		/* Keep the HBM state and retry while the restore is unconfirmed. */
		mod_delayed_work(system_dfl_wq, &fp->timeout, msecs_to_jiffies(1000));
	else
		ctx->hbm = false;
	mutex_unlock(&ctx->lock);

	return dsi_ctx.accum_err;
}

/* Stock HBM on: WRCTRLD 0xe0, DBV 0x5f4, F7 update, then 17 ms to settle. */
static int s6e8fc3x02_fp_on_locked(struct s6e8fc3x02_fp *fp)
{
	struct s6e8fc3x02 *ctx = fp->ctx;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	struct backlight_device *bl = ctx->panel.backlight;
	unsigned long flags;

	mutex_lock(&ctx->lock);
	if (!ctx->prepared || ctx->idle || backlight_is_blank(bl) || !backlight_get_brightness(bl)) {
		mutex_unlock(&ctx->lock);
		return -EHOSTDOWN;
	}
	if (ctx->hbm) {
		mutex_unlock(&ctx->lock);
		return 0; /* Repeated enable cannot extend the deadline. */
	}
	ctx->hbm = true;
	flags = s6e8fc3x02_hs_begin(ctx);
	s6e8fc3x02_write_seq(&dsi_ctx, 0x53, 0xe0);
	s6e8fc3x02_write_seq(&dsi_ctx, 0x51, 0x05, 0xf4);
	s6e8fc3x02_write_seq(&dsi_ctx, 0xf7, 0x0b);
	ctx->dsi->mode_flags = flags;
	mutex_unlock(&ctx->lock);
	if (dsi_ctx.accum_err) {
		s6e8fc3x02_fp_off_locked(fp);
		return dsi_ctx.accum_err;
	}
	msleep(17);
	mod_delayed_work(system_dfl_wq, &fp->timeout,
			 msecs_to_jiffies(S6E8FC3X02_FP_TIMEOUT_MS));

	return 0;
}

static void s6e8fc3x02_fp_timeout(struct work_struct *work)
{
	struct s6e8fc3x02_fp *fp = container_of(to_delayed_work(work),
						 struct s6e8fc3x02_fp, timeout);

	mutex_lock(&fp->lock);
	if (s6e8fc3x02_fp_off_locked(fp) && fp->ctx)
		dev_err(&fp->ctx->dsi->dev, "failed to leave fingerprint HBM\n");
	mutex_unlock(&fp->lock);
}

static void s6e8fc3x02_fp_free(struct kref *refs)
{
	struct s6e8fc3x02_fp *fp = container_of(refs, struct s6e8fc3x02_fp, refs);

	mutex_destroy(&fp->lock);
	kfree(fp);
}

static int s6e8fc3x02_fp_open(struct inode *inode, struct file *file)
{
	struct s6e8fc3x02_fp *fp = container_of(file->private_data,
						 struct s6e8fc3x02_fp, misc);
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->ctx) {
		ret = -ENODEV;
	} else if (fp->opened) {
		ret = -EBUSY;
	} else {
		fp->opened = true;
		kref_get(&fp->refs);
		file->private_data = fp;
	}
	mutex_unlock(&fp->lock);

	return ret ?: nonseekable_open(inode, file);
}

static int s6e8fc3x02_fp_release(struct inode *inode, struct file *file)
{
	struct s6e8fc3x02_fp *fp = file->private_data;

	mutex_lock(&fp->lock);
	s6e8fc3x02_fp_off_locked(fp);
	fp->opened = false;
	mutex_unlock(&fp->lock);
	kref_put(&fp->refs, s6e8fc3x02_fp_free);

	return 0;
}

static long s6e8fc3x02_fp_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct s6e8fc3x02_fp *fp = file->private_data;
	struct fp_illumination_info info = {
		.version = 1,
		.panel_width = 1080,
		.panel_height = 2400,
		.max_duration_ms = S6E8FC3X02_FP_TIMEOUT_MS,
		.compatible = "samsung,s6e8fc3x02",
	};
	u32 on;
	int ret = 0;

	mutex_lock(&fp->lock);
	if (!fp->ctx) {
		ret = -ENODEV;
		goto out;
	}

	switch (cmd) {
	case FP_ILLUMINATION_GET_INFO:
		mutex_lock(&fp->ctx->lock);
		info.enabled = fp->ctx->hbm;
		info.panel_on = fp->ctx->prepared &&
				!backlight_is_blank(fp->ctx->panel.backlight);
		mutex_unlock(&fp->ctx->lock);
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	case FP_ILLUMINATION_SET:
		if (copy_from_user(&on, (void __user *)arg, sizeof(on)))
			ret = -EFAULT;
		else if (on > 1)
			ret = -EINVAL;
		else
			ret = on ? s6e8fc3x02_fp_on_locked(fp) :
				   s6e8fc3x02_fp_off_locked(fp);
		break;
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&fp->lock);

	return ret;
}

static const struct file_operations s6e8fc3x02_fp_fops = {
	.owner = THIS_MODULE,
	.open = s6e8fc3x02_fp_open,
	.release = s6e8fc3x02_fp_release,
	.unlocked_ioctl = s6e8fc3x02_fp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void s6e8fc3x02_fp_destroy(void *data)
{
	struct s6e8fc3x02_fp *fp = data;

	mutex_lock(&fp->lock);
	s6e8fc3x02_fp_off_locked(fp);
	fp->ctx = NULL;
	mutex_unlock(&fp->lock);
	if (fp->registered)
		misc_deregister(&fp->misc);
	cancel_delayed_work_sync(&fp->timeout);
	kref_put(&fp->refs, s6e8fc3x02_fp_free);
}

static int s6e8fc3x02_fp_init(struct s6e8fc3x02 *ctx)
{
	struct s6e8fc3x02_fp *fp;
	int ret;

	fp = kzalloc_obj(*fp);
	if (!fp)
		return -ENOMEM;

	kref_init(&fp->refs);
	mutex_init(&fp->lock);
	INIT_DELAYED_WORK(&fp->timeout, s6e8fc3x02_fp_timeout);
	fp->ctx = ctx;
	fp->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "fp_illumination",
		.fops = &s6e8fc3x02_fp_fops,
		.parent = &ctx->dsi->dev,
		.mode = 0600,
	};

	ret = misc_register(&fp->misc);
	if (ret) {
		kref_put(&fp->refs, s6e8fc3x02_fp_free);
		return ret;
	}
	fp->registered = true;

	return devm_add_action_or_reset(&ctx->dsi->dev, s6e8fc3x02_fp_destroy, fp);
}
