// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898214XD closed-loop VCM lens driver
 * Used on HTC U12+ rear main (IMX363) and rear telephoto (IMX351) cameras.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>

#define LC898214_NAME			"lc898214xd"
#define LC898214_REG_POS		0xa0
#define LC898214_REG_INIT		0xe0
#define LC898214_MAX_FOCUS_POS		4095
#define LC898214_DEFAULT_FOCUS_POS	512

static const char * const lc898214_supply_names[] = {
	"vio",
	"vaf",
	"drv",
};

struct lc898214_device {
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_subdev sd;
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898214_supply_names)];
	u16 current_val;
};

static inline struct lc898214_device *to_lc898214(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct lc898214_device, ctrls);
}

static inline struct lc898214_device *sd_to_lc898214(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898214_device, sd);
}

static int lc898214_write_reg8(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	int ret;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret != sizeof(buf)) {
		dev_err(&client->dev, "reg 0x%02x write failed: %d\n", reg, ret);
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}

static int lc898214_write_pos(struct lc898214_device *dev, u16 pos)
{
	struct i2c_client *client = v4l2_get_subdevdata(&dev->sd);
	u8 buf[3];
	int ret;

	pos &= LC898214_MAX_FOCUS_POS;
	buf[0] = LC898214_REG_POS;
	buf[1] = (pos >> 8) & 0xff;
	buf[2] = pos & 0xff;

	ret = i2c_master_send(client, buf, sizeof(buf));
	if (ret != sizeof(buf)) {
		dev_err(&client->dev, "pos %u write failed: %d\n", pos, ret);
		return ret < 0 ? ret : -EIO;
	}

	dev->current_val = pos;
	return 0;
}

static int lc898214_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898214_device *dev = to_lc898214(ctrl);
	struct i2c_client *client = v4l2_get_subdevdata(&dev->sd);

	if (ctrl->id != V4L2_CID_FOCUS_ABSOLUTE)
		return -EINVAL;

	if (pm_runtime_suspended(&client->dev)) {
		dev->current_val = ctrl->val;
		return 0;
	}

	return lc898214_write_pos(dev, ctrl->val);
}

static const struct v4l2_ctrl_ops lc898214_ctrl_ops = {
	.s_ctrl = lc898214_set_ctrl,
};

static int lc898214_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int lc898214_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops lc898214_int_ops = {
	.open = lc898214_open,
	.close = lc898214_close,
};

static const struct v4l2_subdev_core_ops lc898214_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_ops lc898214_ops = {
	.core = &lc898214_core_ops,
};

static int lc898214_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898214_device *vcm = sd_to_lc898214(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	if (ret) {
		dev_err(dev, "failed to enable supplies: %d\n", ret);
		return ret;
	}

	usleep_range(5000, 6000);

	/* Trigger internal EEPROM calibration download into closed-loop RAM */
	ret = lc898214_write_reg8(client, LC898214_REG_INIT, 0x01);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
		return ret;
	}

	usleep_range(10000, 12000);

	return lc898214_write_pos(vcm, vcm->current_val);
}

static int lc898214_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898214_device *vcm = sd_to_lc898214(sd);

	regulator_bulk_disable(ARRAY_SIZE(vcm->supplies), vcm->supplies);
	return 0;
}

static const struct dev_pm_ops lc898214_pm_ops = {
	SET_RUNTIME_PM_OPS(lc898214_runtime_suspend, lc898214_runtime_resume, NULL)
};

static int lc898214_probe(struct i2c_client *client)
{
	struct lc898214_device *vcm;
	unsigned int i;
	int ret;

	vcm = devm_kzalloc(&client->dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(lc898214_supply_names); i++)
		vcm->supplies[i].supply = lc898214_supply_names[i];

	ret = devm_regulator_bulk_get(&client->dev, ARRAY_SIZE(vcm->supplies),
				      vcm->supplies);
	if (ret)
		return dev_err_probe(&client->dev, ret, "failed to get supplies\n");

	vcm->current_val = LC898214_DEFAULT_FOCUS_POS;

	v4l2_i2c_subdev_init(&vcm->sd, client, &lc898214_ops);
	vcm->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	vcm->sd.internal_ops = &lc898214_int_ops;

	v4l2_ctrl_handler_init(&vcm->ctrls, 1);
	v4l2_ctrl_new_std(&vcm->ctrls, &lc898214_ctrl_ops,
			  V4L2_CID_FOCUS_ABSOLUTE, 0, LC898214_MAX_FOCUS_POS,
			  1, LC898214_DEFAULT_FOCUS_POS);
	if (vcm->ctrls.error) {
		ret = vcm->ctrls.error;
		goto err_free_handler;
	}
	vcm->sd.ctrl_handler = &vcm->ctrls;

	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret)
		goto err_free_handler;
	vcm->sd.entity.function = MEDIA_ENT_F_LENS;

	ret = v4l2_async_register_subdev(&vcm->sd);
	if (ret)
		goto err_cleanup_entity;

	pm_runtime_set_suspended(&client->dev);
	pm_runtime_enable(&client->dev);

	dev_info(&client->dev, "LC898214XD closed-loop VCM registered\n");
	return 0;

err_cleanup_entity:
	media_entity_cleanup(&vcm->sd.entity);
err_free_handler:
	v4l2_ctrl_handler_free(&vcm->ctrls);
	return ret;
}

static void lc898214_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898214_device *vcm = sd_to_lc898214(sd);

	pm_runtime_disable(&client->dev);
	v4l2_async_unregister_subdev(&vcm->sd);
	v4l2_ctrl_handler_free(&vcm->ctrls);
	media_entity_cleanup(&vcm->sd.entity);
}

static const struct of_device_id lc898214_of_table[] = {
	{ .compatible = "onnn,lc898214xd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898214_of_table);

static struct i2c_driver lc898214_i2c_driver = {
	.driver = {
		.name = LC898214_NAME,
		.pm = &lc898214_pm_ops,
		.of_match_table = lc898214_of_table,
	},
	.probe = lc898214_probe,
	.remove = lc898214_remove,
};
module_i2c_driver(lc898214_i2c_driver);

MODULE_DESCRIPTION("ON Semi LC898214XD closed-loop VCM driver");
MODULE_LICENSE("GPL");
