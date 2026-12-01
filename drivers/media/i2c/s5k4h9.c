// SPDX-License-Identifier: GPL-2.0
/*
 * Samsung S5K4H9 8MP CMOS Image Sensor driver (HTC U12+ Front Main & Front Aux)
 *
 * Mode: 3264x2448 @ 30fps, RAW10, 2-lane MIPI CSI-2, 726 MHz link frequency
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

#include "s5k4h9_regs.h"

#define S5K4H9_REG_CHIP_ID		CCI_REG16(0x0000)
#define S5K4H9_CHIP_ID			0x4089

#define S5K4H9_REG_PAGE_SEL		CCI_REG16(0x6028)
#define S5K4H9_PAGE_DIRECT		0x4000

#define S5K4H9_REG_MODE_SELECT		CCI_REG16(0x0100)
#define S5K4H9_MODE_STANDBY		0x0000
#define S5K4H9_MODE_STREAMING		0x0103

#define S5K4H9_REG_EXPOSURE		CCI_REG16(0x0202)
#define S5K4H9_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define S5K4H9_REG_VTS			CCI_REG16(0x0340)

#define S5K4H9_WIDTH			3264
#define S5K4H9_HEIGHT			2448
#define S5K4H9_LLPC			4656
#define S5K4H9_VTS_30FPS		2564
#define S5K4H9_VTS_MAX			0xfffe
#define S5K4H9_LINK_FREQ		726000000ULL
#define S5K4H9_PIXEL_RATE		290400000ULL

#define S5K4H9_EXPOSURE_MIN		4
#define S5K4H9_EXPOSURE_MARGIN		16
#define S5K4H9_EXPOSURE_DEFAULT		1200

/* Samsung S5K4H9 analog gain: 32 = 1x, 512 = 16x */
#define S5K4H9_ANA_GAIN_MIN		32
#define S5K4H9_ANA_GAIN_MAX		512
#define S5K4H9_ANA_GAIN_DEFAULT		32

static const s64 s5k4h9_link_freq_menu[] = {
	S5K4H9_LINK_FREQ,
};

static const char * const s5k4h9_supply_names[] = {
	"vana",
	"vdig",
	"vio",
};

struct s5k4h9 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset_gpio;
	struct mux_control *mux;
	struct regulator *drv_supply;
	struct regulator_bulk_data supplies[ARRAY_SIZE(s5k4h9_supply_names)];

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

static inline struct s5k4h9 *to_s5k4h9(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k4h9, sd);
}

static int s5k4h9_write_table(struct s5k4h9 *s5k4h9,
			      const struct sensor_reg_delay *table,
			      size_t count)
{
	int ret = 0;
	size_t i;

	for (i = 0; i < count; i++) {
		ret = cci_write(s5k4h9->regmap, table[i].reg, table[i].val, NULL);
		if (ret)
			return ret;
		if (table[i].delay_us)
			usleep_range(table[i].delay_us, table[i].delay_us + 500);
	}
	return 0;
}

static int s5k4h9_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h9 *s5k4h9 = to_s5k4h9(sd);
	int ret;

	if (s5k4h9->mux) {
		ret = mux_control_select(s5k4h9->mux, 1);
		if (ret) {
			dev_err(dev, "Failed to select CSIPHY1 mux for S5K4H9: %d\n", ret);
			return ret;
		}
	}

	gpiod_set_value_cansleep(s5k4h9->reset_gpio, 1);

	if (s5k4h9->drv_supply) {
		ret = regulator_enable(s5k4h9->drv_supply);
		if (ret) {
			dev_err(dev, "Failed to enable drv supply: %d\n", ret);
			goto err_mux;
		}
	}

	ret = regulator_bulk_enable(ARRAY_SIZE(s5k4h9_supply_names),
				    s5k4h9->supplies);
	if (ret) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		goto err_drv;
	}

	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(s5k4h9->reset_gpio, 0);
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(s5k4h9->xclk);
	if (ret) {
		dev_err(dev, "Failed to enable xclk: %d\n", ret);
		goto err_reg;
	}

	usleep_range(5000, 6000);
	return 0;

err_reg:
	gpiod_set_value_cansleep(s5k4h9->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(s5k4h9_supply_names),
			       s5k4h9->supplies);
err_drv:
	if (s5k4h9->drv_supply)
		regulator_disable(s5k4h9->drv_supply);
err_mux:
	if (s5k4h9->mux)
		mux_control_deselect(s5k4h9->mux);
	return ret;
}

static int s5k4h9_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k4h9 *s5k4h9 = to_s5k4h9(sd);

	clk_disable_unprepare(s5k4h9->xclk);
	gpiod_set_value_cansleep(s5k4h9->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(s5k4h9_supply_names),
			       s5k4h9->supplies);
	if (s5k4h9->drv_supply)
		regulator_disable(s5k4h9->drv_supply);
	if (s5k4h9->mux)
		mux_control_deselect(s5k4h9->mux);

	return 0;
}

static int s5k4h9_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k4h9 *s5k4h9 =
		container_of(ctrl->handler, struct s5k4h9, ctrl_handler);
	struct i2c_client *client = v4l2_get_subdevdata(&s5k4h9->sd);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max_exp = S5K4H9_HEIGHT + ctrl->val - S5K4H9_EXPOSURE_MARGIN;
		__v4l2_ctrl_modify_range(s5k4h9->exposure,
					 s5k4h9->exposure->minimum,
					 max_exp,
					 s5k4h9->exposure->step,
					 min_t(s64, s5k4h9->exposure->val, max_exp));
	}

	if (!pm_runtime_get_if_in_use(&client->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		ret = cci_write(s5k4h9->regmap, S5K4H9_REG_EXPOSURE, ctrl->val, NULL);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(s5k4h9->regmap, S5K4H9_REG_ANALOG_GAIN, ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(s5k4h9->regmap, S5K4H9_REG_VTS,
				S5K4H9_HEIGHT + ctrl->val, NULL);
		break;
	default:
		break;
	}

	pm_runtime_put(&client->dev);
	return ret;
}

static const struct v4l2_ctrl_ops s5k4h9_ctrl_ops = {
	.s_ctrl = s5k4h9_set_ctrl,
};

static int s5k4h9_start_streaming(struct s5k4h9 *s5k4h9)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s5k4h9->sd);
	int ret;

	ret = s5k4h9_write_table(s5k4h9, s5k4h9_init_regs,
				 ARRAY_SIZE(s5k4h9_init_regs));
	if (ret) {
		dev_err(&client->dev, "Failed to write init regs: %d\n", ret);
		return ret;
	}

	ret = s5k4h9_write_table(s5k4h9, s5k4h9_mode_3264x2448_regs,
				 ARRAY_SIZE(s5k4h9_mode_3264x2448_regs));
	if (ret) {
		dev_err(&client->dev, "Failed to write mode regs: %d\n", ret);
		return ret;
	}

	ret = cci_write(s5k4h9->regmap, S5K4H9_REG_PAGE_SEL,
			S5K4H9_PAGE_DIRECT, NULL);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_handler_setup(s5k4h9->sd.ctrl_handler);
	if (ret)
		return ret;

	return cci_write(s5k4h9->regmap, S5K4H9_REG_MODE_SELECT,
			 S5K4H9_MODE_STREAMING, NULL);
}

static int s5k4h9_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct s5k4h9 *s5k4h9 = to_s5k4h9(sd);
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret = 0;

	mutex_lock(&s5k4h9->mutex);
	if (s5k4h9->streaming == !!enable) {
		mutex_unlock(&s5k4h9->mutex);
		return 0;
	}

	if (enable) {
		ret = pm_runtime_resume_and_get(&client->dev);
		if (ret < 0)
			goto err_unlock;

		ret = s5k4h9_start_streaming(s5k4h9);
		if (ret) {
			pm_runtime_put(&client->dev);
			goto err_unlock;
		}
	} else {
		cci_write(s5k4h9->regmap, S5K4H9_REG_PAGE_SEL,
			  S5K4H9_PAGE_DIRECT, NULL);
		cci_write(s5k4h9->regmap, S5K4H9_REG_MODE_SELECT,
			  S5K4H9_MODE_STANDBY, NULL);
		pm_runtime_put(&client->dev);
	}

	s5k4h9->streaming = !!enable;

err_unlock:
	mutex_unlock(&s5k4h9->mutex);
	return ret;
}

static int s5k4h9_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	return 0;
}

static int s5k4h9_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index > 0 || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = S5K4H9_WIDTH;
	fse->max_width = S5K4H9_WIDTH;
	fse->min_height = S5K4H9_HEIGHT;
	fse->max_height = S5K4H9_HEIGHT;
	return 0;
}

static void s5k4h9_fill_pad_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = S5K4H9_WIDTH;
	fmt->height = S5K4H9_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k4h9_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, 0);

	s5k4h9_fill_pad_format(fmt);
	return 0;
}

static int s5k4h9_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt =
		v4l2_subdev_state_get_format(state, fmt->pad);

	s5k4h9_fill_pad_format(&fmt->format);
	*framefmt = fmt->format;
	return 0;
}

static const struct v4l2_subdev_video_ops s5k4h9_video_ops = {
	.s_stream = s5k4h9_set_stream,
};

static const struct v4l2_subdev_pad_ops s5k4h9_pad_ops = {
	.enum_mbus_code = s5k4h9_enum_mbus_code,
	.enum_frame_size = s5k4h9_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k4h9_set_pad_format,
};

static const struct v4l2_subdev_ops s5k4h9_subdev_ops = {
	.video = &s5k4h9_video_ops,
	.pad = &s5k4h9_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k4h9_internal_ops = {
	.init_state = s5k4h9_init_state,
};

static int s5k4h9_identify_module(struct s5k4h9 *s5k4h9)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s5k4h9->sd);
	u64 val = 0;
	int ret;

	ret = cci_read(s5k4h9->regmap, S5K4H9_REG_CHIP_ID, &val, NULL);
	if (ret) {
		dev_err(&client->dev, "Failed to read chip ID: %d\n", ret);
		return ret;
	}

	if (val != S5K4H9_CHIP_ID) {
		dev_err(&client->dev, "Chip ID mismatch: got 0x%04llx, expected 0x%04x\n",
			val, S5K4H9_CHIP_ID);
		return -ENODEV;
	}

	dev_info(&client->dev, "Samsung S5K4H9 detected (ID 0x%04llx)\n", val);
	return 0;
}

static int s5k4h9_init_controls(struct s5k4h9 *s5k4h9)
{
	struct i2c_client *client = v4l2_get_subdevdata(&s5k4h9->sd);
	struct v4l2_ctrl_handler *hdl = &s5k4h9->ctrl_handler;
	struct v4l2_fwnode_device_properties props;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 8);
	if (ret)
		return ret;

	hdl->lock = &s5k4h9->mutex;

	s5k4h9->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5k4h9_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5k4h9_link_freq_menu) - 1,
						   0, s5k4h9_link_freq_menu);
	if (s5k4h9->link_freq)
		s5k4h9->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k4h9->pixel_rate = v4l2_ctrl_new_std(hdl, &s5k4h9_ctrl_ops,
					       V4L2_CID_PIXEL_RATE,
					       S5K4H9_PIXEL_RATE,
					       S5K4H9_PIXEL_RATE,
					       1, S5K4H9_PIXEL_RATE);

	s5k4h9->hblank = v4l2_ctrl_new_std(hdl, &s5k4h9_ctrl_ops,
					   V4L2_CID_HBLANK,
					   S5K4H9_LLPC - S5K4H9_WIDTH,
					   S5K4H9_LLPC - S5K4H9_WIDTH,
					   1, S5K4H9_LLPC - S5K4H9_WIDTH);
	if (s5k4h9->hblank)
		s5k4h9->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	s5k4h9->vblank = v4l2_ctrl_new_std(hdl, &s5k4h9_ctrl_ops,
					   V4L2_CID_VBLANK,
					   S5K4H9_VTS_30FPS - S5K4H9_HEIGHT,
					   S5K4H9_VTS_MAX - S5K4H9_HEIGHT,
					   1, S5K4H9_VTS_30FPS - S5K4H9_HEIGHT);

	s5k4h9->exposure = v4l2_ctrl_new_std(hdl, &s5k4h9_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K4H9_EXPOSURE_MIN,
					     S5K4H9_VTS_30FPS - S5K4H9_EXPOSURE_MARGIN,
					     1, S5K4H9_EXPOSURE_DEFAULT);

	s5k4h9->analogue_gain = v4l2_ctrl_new_std(hdl, &s5k4h9_ctrl_ops,
						  V4L2_CID_ANALOGUE_GAIN,
						  S5K4H9_ANA_GAIN_MIN,
						  S5K4H9_ANA_GAIN_MAX,
						  1, S5K4H9_ANA_GAIN_DEFAULT);

	if (hdl->error) {
		ret = hdl->error;
		goto err_free;
	}

	ret = v4l2_fwnode_device_parse(&client->dev, &props);
	if (ret)
		goto err_free;

	ret = v4l2_ctrl_new_fwnode_properties(hdl, &s5k4h9_ctrl_ops, &props);
	if (ret)
		goto err_free;

	s5k4h9->sd.ctrl_handler = hdl;
	return 0;

err_free:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int s5k4h9_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k4h9 *s5k4h9;
	int ret, i;

	s5k4h9 = devm_kzalloc(dev, sizeof(*s5k4h9), GFP_KERNEL);
	if (!s5k4h9)
		return -ENOMEM;

	mutex_init(&s5k4h9->mutex);

	s5k4h9->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(s5k4h9->regmap))
		return PTR_ERR(s5k4h9->regmap);

	s5k4h9->xclk = devm_clk_get(dev, NULL);
	if (IS_ERR(s5k4h9->xclk))
		return dev_err_probe(dev, PTR_ERR(s5k4h9->xclk), "Failed to get xclk\n");

	ret = clk_set_rate(s5k4h9->xclk, 24000000);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set xclk rate\n");

	s5k4h9->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(s5k4h9->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(s5k4h9->reset_gpio), "Failed to get reset gpio\n");

	if (device_property_present(dev, "mux-controls")) {
		s5k4h9->mux = devm_mux_control_get(dev, NULL);
		if (IS_ERR(s5k4h9->mux))
			return dev_err_probe(dev, PTR_ERR(s5k4h9->mux), "Failed to get mux\n");
	}

	s5k4h9->drv_supply = devm_regulator_get_optional(dev, "drv");
	if (IS_ERR(s5k4h9->drv_supply)) {
		if (PTR_ERR(s5k4h9->drv_supply) == -ENODEV)
			s5k4h9->drv_supply = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(s5k4h9->drv_supply),
					     "Failed to get drv supply\n");
	}

	for (i = 0; i < ARRAY_SIZE(s5k4h9_supply_names); i++)
		s5k4h9->supplies[i].supply = s5k4h9_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(s5k4h9_supply_names),
				      s5k4h9->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	v4l2_i2c_subdev_init(&s5k4h9->sd, client, &s5k4h9_subdev_ops);
	s5k4h9->sd.internal_ops = &s5k4h9_internal_ops;

	ret = s5k4h9_power_on(dev);
	if (ret)
		return ret;

	ret = s5k4h9_identify_module(s5k4h9);
	if (ret)
		goto err_power_off;

	ret = s5k4h9_init_controls(s5k4h9);
	if (ret)
		goto err_power_off;

	s5k4h9->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	s5k4h9->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	s5k4h9->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&s5k4h9->sd.entity, 1, &s5k4h9->pad);
	if (ret)
		goto err_ctrls;

	ret = v4l2_subdev_init_finalize(&s5k4h9->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&s5k4h9->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&s5k4h9->sd);
err_entity:
	media_entity_cleanup(&s5k4h9->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&s5k4h9->ctrl_handler);
err_power_off:
	s5k4h9_power_off(dev);
	return ret;
}

static void s5k4h9_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k4h9 *s5k4h9 = to_s5k4h9(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&s5k4h9->ctrl_handler);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k4h9_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	mutex_destroy(&s5k4h9->mutex);
}

static const struct dev_pm_ops s5k4h9_pm_ops = {
	SET_RUNTIME_PM_OPS(s5k4h9_power_off, s5k4h9_power_on, NULL)
};

static const struct of_device_id s5k4h9_of_match[] = {
	{ .compatible = "samsung,s5k4h9" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s5k4h9_of_match);

static struct i2c_driver s5k4h9_i2c_driver = {
	.driver = {
		.name = "s5k4h9",
		.pm = &s5k4h9_pm_ops,
		.of_match_table = s5k4h9_of_match,
	},
	.probe = s5k4h9_probe,
	.remove = s5k4h9_remove,
};

module_i2c_driver(s5k4h9_i2c_driver);

MODULE_DESCRIPTION("Samsung S5K4H9 image sensor driver");
MODULE_LICENSE("GPL");
