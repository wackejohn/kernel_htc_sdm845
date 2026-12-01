// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898123F40 Flash-ROM OIS driver
 * Used on HTC U12+ rear main camera (IMX363).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>

#define LC898123_NAME		"lc898123f40"
#define LC898123_REG_STATUS	0xf100
#define LC898123_REG_OIS_ENABLE	0xf012
#define LC898123_REG_OIS_MODE	0xf013

static const char * const lc898123_supply_names[] = {
	"vio",
	"vaf",
	"drv",
};

struct lc898123_device {
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898123_supply_names)];
	bool ois_enabled;
	u32 ois_mode; /* 0 = still, 1 = movie */
	bool sysfs_active;
};

static inline struct lc898123_device *to_lc898123(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct lc898123_device, ctrls);
}

static inline struct lc898123_device *sd_to_lc898123(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898123_device, sd);
}

static int lc898123_write32(struct i2c_client *client, u16 reg, u32 val)
{
	u8 buf[6] = {
		(reg >> 8) & 0xff, reg & 0xff,
		(val >> 24) & 0xff, (val >> 16) & 0xff,
		(val >> 8) & 0xff, val & 0xff,
	};
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret != sizeof(buf)) {
		dev_err(&client->dev, "OIS reg 0x%04x write failed: %d\n", reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int lc898123_read32(struct i2c_client *client, u16 reg, u32 *val)
{
	u8 reg_buf[2] = { (reg >> 8) & 0xff, reg & 0xff };
	u8 data_buf[4] = {};
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = sizeof(reg_buf),
			.buf = reg_buf,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = sizeof(data_buf),
			.buf = data_buf,
		},
	};
	int ret;

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return ret < 0 ? ret : -EIO;

	*val = ((u32)data_buf[0] << 24) | ((u32)data_buf[1] << 16) |
	       ((u32)data_buf[2] << 8) | data_buf[3];
	return 0;
}

static int lc898123_wait_ready(struct i2c_client *client)
{
	u32 status = 0;
	int i, ret;

	for (i = 0; i < 50; i++) {
		ret = lc898123_read32(client, LC898123_REG_STATUS, &status);
		if (!ret && (status & 0x04) == 0)
			return 0;
		usleep_range(5000, 6000);
	}

	dev_warn(&client->dev, "OIS ready poll timed out (status=0x%08x)\n", status);
	return -ETIMEDOUT;
}

static int lc898123_apply_ois(struct lc898123_device *ois, bool enable)
{
	struct i2c_client *client = v4l2_get_subdevdata(&ois->sd);
	int ret;

	lc898123_wait_ready(client);
	ret = lc898123_write32(client, LC898123_REG_OIS_ENABLE, enable ? 1 : 0);
	if (ret)
		return ret;
	if (enable) {
		usleep_range(5000, 6000);
		lc898123_wait_ready(client);
		ret = lc898123_write32(client, LC898123_REG_OIS_MODE, ois->ois_mode);
	}
	return ret;
}

static ssize_t ois_enable_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898123_device *ois = sd_to_lc898123(sd);

	return sysfs_emit(buf, "%u\n", ois->sysfs_active ? (ois->ois_mode + 1) : 0);
}

static ssize_t ois_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898123_device *ois = sd_to_lc898123(sd);
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;

	if (val > 0) {
		ois->ois_mode = (val >= 2) ? 1 : 0;
		ois->ois_enabled = true;
		if (!ois->sysfs_active) {
			ret = pm_runtime_resume_and_get(dev);
			if (ret)
				return ret;
			ois->sysfs_active = true;
		} else {
			ret = lc898123_apply_ois(ois, true);
			if (ret)
				return ret;
		}
	} else if (ois->sysfs_active) {
		ois->sysfs_active = false;
		pm_runtime_put_sync(dev);
	}

	return count;
}
static DEVICE_ATTR_RW(ois_enable);

static int lc898123_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898123_device *ois = to_lc898123(ctrl);
	struct i2c_client *client = v4l2_get_subdevdata(&ois->sd);

	if (ctrl->id != V4L2_CID_IMAGE_STABILIZATION)
		return -EINVAL;

	ois->ois_enabled = !!ctrl->val;
	if (pm_runtime_suspended(&client->dev))
		return 0;

	return lc898123_apply_ois(ois, ois->ois_enabled);
}

static const struct v4l2_ctrl_ops lc898123_ctrl_ops = {
	.s_ctrl = lc898123_set_ctrl,
};

static int lc898123_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int lc898123_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops lc898123_int_ops = {
	.open = lc898123_open,
	.close = lc898123_close,
};

static const struct v4l2_subdev_core_ops lc898123_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops lc898123_ops = {
	.core = &lc898123_core_ops,
};

static int lc898123_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898123_device *ois = sd_to_lc898123(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ois->supplies), ois->supplies);
	if (ret) {
		dev_err(dev, "failed to enable OIS supplies: %d\n", ret);
		return ret;
	}

	/* Allow LC898123F40 internal Flash MCU to boot */
	msleep(125);

	return lc898123_apply_ois(ois, ois->ois_enabled);
}

static int lc898123_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898123_device *ois = sd_to_lc898123(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);

	lc898123_write32(client, LC898123_REG_OIS_ENABLE, 0);
	usleep_range(5000, 6000);
	regulator_bulk_disable(ARRAY_SIZE(ois->supplies), ois->supplies);
	return 0;
}

static const struct dev_pm_ops lc898123_pm_ops = {
	SET_RUNTIME_PM_OPS(lc898123_runtime_suspend, lc898123_runtime_resume, NULL)
};

static int lc898123_probe(struct i2c_client *client)
{
	struct lc898123_device *ois;
	unsigned int i;
	int ret;

	ois = devm_kzalloc(&client->dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(lc898123_supply_names); i++)
		ois->supplies[i].supply = lc898123_supply_names[i];

	ret = devm_regulator_bulk_get(&client->dev, ARRAY_SIZE(ois->supplies),
				      ois->supplies);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to get OIS supplies\n");

	ois->ois_enabled = true;

	v4l2_i2c_subdev_init(&ois->sd, client, &lc898123_ops);
	ois->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	ois->sd.internal_ops = &lc898123_int_ops;

	v4l2_ctrl_handler_init(&ois->ctrls, 1);
	v4l2_ctrl_new_std(&ois->ctrls, &lc898123_ctrl_ops,
			  V4L2_CID_IMAGE_STABILIZATION, 0, 1, 1, 1);
	if (ois->ctrls.error) {
		ret = ois->ctrls.error;
		goto err_free_handler;
	}
	ois->sd.ctrl_handler = &ois->ctrls;

	ret = media_entity_pads_init(&ois->sd.entity, 0, NULL);
	if (ret)
		goto err_free_handler;
	ois->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&ois->sd);
	if (ret)
		goto err_cleanup_entity;

	pm_runtime_set_suspended(&client->dev);
	pm_runtime_enable(&client->dev);

	ret = device_create_file(&client->dev, &dev_attr_ois_enable);
	if (ret)
		dev_warn(&client->dev, "failed to create ois_enable sysfs: %d\n", ret);

	dev_info(&client->dev, "LC898123F40 Flash-ROM OIS registered\n");
	return 0;

err_cleanup_entity:
	media_entity_cleanup(&ois->sd.entity);
err_free_handler:
	v4l2_ctrl_handler_free(&ois->ctrls);
	return ret;
}

static void lc898123_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898123_device *ois = sd_to_lc898123(sd);

	device_remove_file(&client->dev, &dev_attr_ois_enable);
	if (ois->sysfs_active) {
		ois->sysfs_active = false;
		pm_runtime_put_sync(&client->dev);
	}
	pm_runtime_disable(&client->dev);
	v4l2_async_unregister_subdev(&ois->sd);
	v4l2_ctrl_handler_free(&ois->ctrls);
	media_entity_cleanup(&ois->sd.entity);
}

static const struct of_device_id lc898123_of_table[] = {
	{ .compatible = "onnn,lc898123f40" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898123_of_table);

static struct i2c_driver lc898123_i2c_driver = {
	.driver = {
		.name = LC898123_NAME,
		.pm = &lc898123_pm_ops,
		.of_match_table = lc898123_of_table,
	},
	.probe = lc898123_probe,
	.remove = lc898123_remove,
};
module_i2c_driver(lc898123_i2c_driver);

MODULE_DESCRIPTION("ON Semi LC898123F40 Flash-ROM OIS driver");
MODULE_LICENSE("GPL");
