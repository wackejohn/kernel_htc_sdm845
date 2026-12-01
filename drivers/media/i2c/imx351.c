// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX351 16MP CMOS Image Sensor driver (HTC U12+ Rear 2x Telephoto)
 *
 * Mode: 4208x3156 @ 30fps, RAW10, 4-lane MIPI CSI-2, 627 MHz link frequency
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mux/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#include "imx351_regs.h"

#define IMX351_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX351_CHIP_ID			0x0351

#define IMX351_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX351_MODE_STANDBY		0x00
#define IMX351_MODE_STREAMING		0x01

#define IMX351_REG_GROUP_HOLD		CCI_REG8(0x0104)
#define IMX351_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX351_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX351_REG_VTS			CCI_REG16(0x0340)

#define IMX351_WIDTH			4208
#define IMX351_HEIGHT			3156
#define IMX351_LLPC			6032
#define IMX351_VTS_30FPS		3568
#define IMX351_VTS_MAX			0xfffe
#define IMX351_LINK_FREQ		627000000ULL
#define IMX351_PIXEL_RATE		501600000ULL

#define IMX351_EXPOSURE_MIN		4
#define IMX351_EXPOSURE_MARGIN		20
#define IMX351_EXPOSURE_DEFAULT		1600

#define IMX351_ANA_GAIN_MIN		0
#define IMX351_ANA_GAIN_MAX		960
#define IMX351_ANA_GAIN_DEFAULT		0

static const s64 imx351_link_freq_menu[] = {
	IMX351_LINK_FREQ,
};

static const char * const imx351_supply_names[] = {
	"vana",
	"vdig",
	"vio",
	"drv",
};

struct imx351 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *sid_gpio;
	struct mux_control *mux;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx351_supply_names)];

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *analogue_gain;

	struct mutex mutex;
	bool streaming;
};

static inline struct imx351 *to_imx351(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx351, sd);
}

static int imx351_write_table(struct imx351 *imx351,
			      const struct sensor_reg_delay *table,
			      size_t count)
{
	int ret = 0;
	size_t i;

	for (i = 0; i < count; i++) {
		ret = cci_write(imx351->regmap, table[i].reg, table[i].val, NULL);
		if (ret)
			return ret;
		if (table[i].delay_us)
			usleep_range(table[i].delay_us, table[i].delay_us + 500);
	}
	return 0;
}

static int imx351_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx351 *imx351 = to_imx351(sd);
	int ret;

	if (imx351->mux) {
		ret = mux_control_select(imx351->mux, 0);
		if (ret) {
			dev_err(dev, "Failed to select CSIPHY1 mux for IMX351: %d\n", ret);
			return ret;
		}
	}

	if (imx351->sid_gpio)
		gpiod_set_value_cansleep(imx351->sid_gpio, 1);

	gpiod_set_value_cansleep(imx351->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(imx351_supply_names),
				    imx351->supplies);
	if (ret) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		goto err_mux;
	}

	ret = clk_prepare_enable(imx351->xclk);
	if (ret) {
		dev_err(dev, "Failed to enable xclk: %d\n", ret);
		goto err_reg;
	}

	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(imx351->reset_gpio, 0);
	usleep_range(5000, 6000);

	return 0;

err_reg:
	regulator_bulk_disable(ARRAY_SIZE(imx351_supply_names),
			       imx351->supplies);
err_mux:
	if (imx351->mux)
		mux_control_deselect(imx351->mux);
	return ret;
}

static int imx351_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx351 *imx351 = to_imx351(sd);

	gpiod_set_value_cansleep(imx351->reset_gpio, 1);
	clk_disable_unprepare(imx351->xclk);
	regulator_bulk_disable(ARRAY_SIZE(imx351_supply_names),
			       imx351->supplies);
	if (imx351->sid_gpio)
		gpiod_set_value_cansleep(imx351->sid_gpio, 0);
	if (imx351->mux)
		mux_control_deselect(imx351->mux);

	return 0;
}

static int imx351_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx351 *imx351 =
		container_of(ctrl->handler, struct imx351, ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&imx351->sd);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max_exp = IMX351_HEIGHT + ctrl->val - IMX351_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(imx351->exposure,
					 imx351->exposure->minimum,
					 max_exp,
					 imx351->exposure->step,
					 min_t(s64, imx351->exposure->val, max_exp));
	}

	if (!pm_runtime_get_if_in_use(&client->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx351->regmap, IMX351_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx351->regmap, IMX351_REG_ANALOG_GAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(imx351->regmap, IMX351_REG_VTS,
				IMX351_HEIGHT + ctrl->val, NULL);
		break;
	default:
		break;
	}

	pm_runtime_put(&client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops imx351_ctrl_ops = {
	.s_ctrl = imx351_set_ctrl,
};

static int imx351_start_streaming(struct imx351 *imx351)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx351->sd);
	int ret;

	ret = imx351_write_table(imx351, imx351_init_regs,
				 ARRAY_SIZE(imx351_init_regs));
	if (ret) {
		dev_err(&client->dev, "Failed to write init regs: %d\n", ret);
		return ret;
	}

	ret = imx351_write_table(imx351, imx351_mode_4208x3156_regs,
				 ARRAY_SIZE(imx351_mode_4208x3156_regs));
	if (ret) {
		dev_err(&client->dev, "Failed to write mode regs: %d\n", ret);
		return ret;
	}

	ret = __v4l2_ctrl_handler_setup(imx351->sd.ctrl_handler);
	if (ret)
		return ret;

	return cci_write(imx351->regmap, IMX351_REG_MODE_SELECT,
			 IMX351_MODE_STREAMING, NULL);
}

static int imx351_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx351 *imx351 = to_imx351(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret = 0;

	mutex_lock(&imx351->mutex);
	if (imx351->streaming == !!enable) {
		mutex_unlock(&imx351->mutex);
		return 0;
	}

	if (enable) {
		ret = pm_runtime_resume_and_get(&client->dev);
		if (ret < 0)
			goto err_unlock;

		ret = imx351_start_streaming(imx351);
		if (ret) {
			pm_runtime_put(&client->dev);
			goto err_unlock;
		}
	} else {
		cci_write(imx351->regmap, IMX351_REG_MODE_SELECT,
			  IMX351_MODE_STANDBY, NULL);
		pm_runtime_put(&client->dev);
	}

	imx351->streaming = !!enable;

err_unlock:
	mutex_unlock(&imx351->mutex);
	return ret;
}

static int imx351_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	return 0;
}

static int imx351_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != MEDIA_BUS_FMT_SRGGB10_1X10)
		return -EINVAL;

	fse->min_width = IMX351_WIDTH;
	fse->max_width = IMX351_WIDTH;
	fse->min_height = IMX351_HEIGHT;
	fse->max_height = IMX351_HEIGHT;
	return 0;
}

static void imx351_fill_pad_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = IMX351_WIDTH;
	fmt->height = IMX351_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SRGGB10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx351_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);

	imx351_fill_pad_format(fmt);
	return 0;
}

static int imx351_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt =
		v4l2_subdev_state_get_format(state, fmt->pad);

	imx351_fill_pad_format(&fmt->format);
	*framefmt = fmt->format;
	return 0;
}

static const struct v4l2_subdev_video_ops imx351_video_ops = {
	.s_stream = imx351_set_stream,
};

static const struct v4l2_subdev_pad_ops imx351_pad_ops = {
	.enum_mbus_code = imx351_enum_mbus_code,
	.enum_frame_size = imx351_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx351_set_pad_format,
};

static const struct v4l2_subdev_ops imx351_subdev_ops = {
	.video = &imx351_video_ops,
	.pad = &imx351_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx351_internal_ops = {
	.init_state = imx351_init_state,
};

static int imx351_identify_module(struct imx351 *imx351)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx351->sd);
	u64 val = 0;
	int ret;

	ret = cci_read(imx351->regmap, IMX351_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(&client->dev, "Failed to read chip ID: %d\n", ret);
		return ret;
	}

	if (val != IMX351_CHIP_ID) {
		dev_err(&client->dev, "Chip ID mismatch: got 0x%04llx, expected 0x%04x\n",
			val, IMX351_CHIP_ID);
		return -ENODEV;
	}

	dev_info(&client->dev, "Sony IMX351 detected (ID 0x%04llx)\n", val);
	return 0;
}

static int imx351_init_controls(struct imx351 *imx351)
{
	struct i2c_client *client = v4l2_get_subdevdata(&imx351->sd);
	struct v4l2_ctrl_handler *hdl = &imx351->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 8);
	if (ret)
		return ret;

	hdl->lock = &imx351->mutex;

	imx351->link_freq = v4l2_ctrl_new_int_menu(hdl, &imx351_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(imx351_link_freq_menu) - 1,
						   0, imx351_link_freq_menu);
	if (imx351->link_freq)
		imx351->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx351->pixel_rate = v4l2_ctrl_new_std(hdl, &imx351_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       IMX351_PIXEL_RATE,
					       IMX351_PIXEL_RATE,
					       1, IMX351_PIXEL_RATE);

	imx351->hblank = v4l2_ctrl_new_std(hdl, &imx351_ctrl_ops,
					   V4L2_CID_HBLANK,
					   IMX351_LLPC - IMX351_WIDTH,
					   IMX351_LLPC - IMX351_WIDTH,
					   1, IMX351_LLPC - IMX351_WIDTH);
	if (imx351->hblank)
		imx351->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	imx351->vblank = v4l2_ctrl_new_std(hdl, &imx351_ctrl_ops,
					   V4L2_CID_VBLANK,
					   IMX351_VTS_30FPS - IMX351_HEIGHT,
					   IMX351_VTS_MAX - IMX351_HEIGHT,
					   1, IMX351_VTS_30FPS - IMX351_HEIGHT);

	imx351->exposure = v4l2_ctrl_new_std(hdl, &imx351_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX351_EXPOSURE_MIN,
					     IMX351_VTS_30FPS - IMX351_EXPOSURE_MARGIN,
					     1, IMX351_EXPOSURE_DEFAULT);

	imx351->analogue_gain = v4l2_ctrl_new_std(hdl, &imx351_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  IMX351_ANA_GAIN_MIN,
						  IMX351_ANA_GAIN_MAX,
						  1, IMX351_ANA_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &imx351_ctrl_ops, &props);
	if (ret)
		goto err_free;

	imx351->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int imx351_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx351 *imx351;
	int ret, i;

	imx351 = devm_kzalloc(dev, sizeof(*imx351), GFP_KERNEL);
	if (!imx351)
		return -ENOMEM;

	mutex_init(&imx351->mutex);

	imx351->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx351->regmap))
		return PTR_ERR(imx351->regmap);

	imx351->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(imx351->xclk))
		return dev_err_probe(dev, PTR_ERR(imx351->xclk), "Failed to get xclk\n");

	ret = clk_set_rate(imx351->xclk, 24000000);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set xclk rate\n");

	imx351->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(imx351->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx351->reset_gpio), "Failed to get reset gpio\n");

	imx351->sid_gpio = devm_gpiod_get_optional(dev, "sid", GPIOD_OUT_LOW);
	if (IS_ERR(imx351->sid_gpio))
		return dev_err_probe(dev, PTR_ERR(imx351->sid_gpio), "Failed to get sid gpio\n");

	if (device_property_present(dev, "mux-controls")) {
		imx351->mux = devm_mux_control_get(dev, NULL);
		if (IS_ERR(imx351->mux))
			return dev_err_probe(dev, PTR_ERR(imx351->mux), "Failed to get mux\n");
	}

	for (i = 0; i < ARRAY_SIZE(imx351_supply_names); i++)
		imx351->supplies[i].supply = imx351_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(imx351_supply_names),
				      imx351->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	v4l2_i2c_subdev_init(&imx351->sd, client, &imx351_subdev_ops);
	imx351->sd.internal_ops = &imx351_internal_ops;

	ret = imx351_power_on(dev);
	if (ret)
		return ret;

	ret = imx351_identify_module(imx351);
	if (ret)
		goto err_power_off;

	ret = imx351_init_controls(imx351);
	if (ret)
		goto err_power_off;

	imx351->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	imx351->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	imx351->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&imx351->sd.entity, 1, &imx351->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&imx351->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&imx351->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&imx351->sd);
err_entity:
	media_entity_cleanup(&imx351->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&imx351->ctrl_handler);
err_power_off:
	imx351_power_off(dev);
	return ret;
}

static void imx351_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx351 *imx351 = to_imx351(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&imx351->ctrl_handler);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx351_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	mutex_destroy(&imx351->mutex);
}

static const struct dev_pm_ops imx351_pm_ops = {
	SET_RUNTIME_PM_OPS(imx351_power_off, imx351_power_on, NULL)
};

static const struct of_device_id imx351_of_match[] = {
	{ .compatible = "sony,imx351" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx351_of_match);

static struct i2c_driver imx351_i2c_driver = {
	.driver = {
		.name = "imx351",
		.pm = &imx351_pm_ops,
		.of_match_table = imx351_of_match,
	},
	.probe = imx351_probe,
	.remove = imx351_remove,
};

module_i2c_driver(imx351_i2c_driver);

MODULE_DESCRIPTION("Sony IMX351 image sensor driver");
MODULE_LICENSE("GPL");
