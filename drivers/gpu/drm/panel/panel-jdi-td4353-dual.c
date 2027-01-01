// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 Antigravity
 *
 * Driver for JDI TD4353 5.99" 1440x2880 Dual-DSI command mode panel
 * as found on the HTC U12+ (IME).
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/nanohub_htc.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

#ifdef CONFIG_GOODIX_FP_TEE
extern void goodix_display_status(bool on);
#else
static inline void goodix_display_status(bool on) {}
#endif

#ifdef CONFIG_RMI4_I2C
extern void rmi_i2c_htc_prepare_off(void);
extern void rmi_i2c_htc_early_on(void);
extern void rmi_i2c_htc_late_on(void);
#else
static inline void rmi_i2c_htc_prepare_off(void) {}
static inline void rmi_i2c_htc_early_on(void) {}
static inline void rmi_i2c_htc_late_on(void) {}
#endif

struct jdi_td4353_dual {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi[2];
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset_gpio;
};

static inline struct jdi_td4353_dual *to_jdi_td4353_dual(struct drm_panel *panel)
{
	return container_of(panel, struct jdi_td4353_dual, panel);
}

static int jdi_td4353_dual_on(struct jdi_td4353_dual *ctx)
{
	struct mipi_dsi_device *dsi0 = ctx->dsi[0];
	struct mipi_dsi_device *dsi1 = ctx->dsi[1];
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi0 };

	dsi0->mode_flags |= MIPI_DSI_MODE_LPM;
	dsi1->mode_flags |= MIPI_DSI_MODE_LPM;

	/* Column address set: 0 to 1439 (0x059f) */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_COLUMN_ADDRESS,
					  0x00, 0x00, 0x05, 0x9f);
	/* Page address set: 0 to 2879 (0x0b3f) */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_PAGE_ADDRESS,
					  0x00, 0x00, 0x0b, 0x3f);
	/* Tear scanline */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_TEAR_SCANLINE,
					  0x00, 0x00);
	/* TE on */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_TEAR_ON, 0x00);
	/* Address mode */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_ADDRESS_MODE, 0x00);
	/* Pixel format 24bpp */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_PIXEL_FORMAT, 0x77);
	/* Partial rows */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_PARTIAL_ROWS,
					  0x00, 0x00, 0x0b, 0x3f);

	/* Manufacturer commands: gamma setup */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb0, 0x00);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xd6, 0x40);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb0, 0x03);

	/* Exit sleep */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_EXIT_SLEEP_MODE);
	mipi_dsi_msleep(&dsi_ctx, 70);

	/* Display on */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_DISPLAY_ON);
	mipi_dsi_msleep(&dsi_ctx, 40);

	/* Display brightness & control */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					  0xff, 0xf0);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_WRITE_CONTROL_DISPLAY,
					  0x24);

	/* CABC & PWM calibration */
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb0, 0x00);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0x55, 0x82);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb8,
					  0x57, 0x3d, 0x19, 0xbe, 0x1e, 0x0a, 0x0a);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb9,
					  0x89, 0x59, 0x04, 0xbc, 0x28, 0x00, 0x06);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xba,
					  0xcd, 0x33, 0x27, 0xbe, 0x64, 0x00, 0x00);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xce,
					  0xbb, 0x40, 0x49, 0x53, 0x59, 0x5e, 0x63,
					  0x68, 0x6e, 0x74, 0x7e, 0x8a, 0x98, 0xa8,
					  0xbb, 0xd0, 0xe7, 0xff, 0x04, 0x28);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb0, 0x04);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xf9, 0x46);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1, 0xb0, 0x03);

	return dsi_ctx.accum_err;
}

static void jdi_td4353_dual_off(struct jdi_td4353_dual *ctx)
{
	struct mipi_dsi_device *dsi0 = ctx->dsi[0];
	struct mipi_dsi_device *dsi1 = ctx->dsi[1];
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi0 };

	dsi0->mode_flags &= ~MIPI_DSI_MODE_LPM;
	dsi1->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_DISPLAY_OFF);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_SET_TEAR_OFF);
	mipi_dsi_dual_dcs_write_seq_multi(&dsi_ctx, dsi0, dsi1,
					  MIPI_DCS_ENTER_SLEEP_MODE);
	mipi_dsi_msleep(&dsi_ctx, 80);
}

static int jdi_td4353_dual_prepare(struct drm_panel *panel)
{
	struct jdi_td4353_dual *ctx = to_jdi_td4353_dual(panel);
	int ret;

	rmi_i2c_htc_early_on();

	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0)
		return ret;

	msleep(10);

	/* Pulse reset low for 10ms, then high for 50ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(50);

	ret = jdi_td4353_dual_on(ctx);
	if (ret < 0) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		return ret;
	}

	rmi_i2c_htc_late_on();
	nanohub_display_status(true);
	goodix_display_status(true);

	return 0;
}

static int jdi_td4353_dual_unprepare(struct drm_panel *panel)
{
	struct jdi_td4353_dual *ctx = to_jdi_td4353_dual(panel);

	goodix_display_status(false);
	nanohub_display_status(false);

	jdi_td4353_dual_off(ctx);

	rmi_i2c_htc_prepare_off();

	/*
	 * The touch controller lives in the same TDDI chip, and holding the
	 * panel reset also takes the touch side down: its rmi4 I2C transfers
	 * fail, and its suspend error aborts every system
	 * suspend. Sleep-in is enough here; prepare() pulses reset anyway.
	 */
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);

	return 0;
}

/*
 * Command mode: only the active pixels go over DSI, and msm derives the DSI
 * bit clock from .clock. With the real porches (76/4/76) that is 862 Mb/s per
 * lane and a frame takes almost the whole 16.7 ms to send, so most frames
 * missed the next TE and the display ran at ~30 fps. Downstream asks for a
 * 13.4 ms transfer (qcom,mdss-mdp-transfer-time-us = <13400>); the padded
 * horizontal blanking below gets the same ~1073 Mb/s per lane while the
 * refresh rate stays at exactly 60 Hz (1986 * 3002 * 60).
 */
static const struct drm_display_mode htc_u12_mode = {
	.clock = 357719,
	.hdisplay = 1440,
	.hsync_start = 1440 + 271,
	.hsync_end = 1440 + 271 + 4,
	.htotal = 1440 + 271 + 4 + 271,
	.vdisplay = 2880,
	.vsync_start = 2880 + 60,
	.vsync_end = 2880 + 60 + 2,
	.vtotal = 2880 + 60 + 2 + 60,
	.width_mm = 68,
	.height_mm = 136,
};

static int jdi_td4353_dual_get_modes(struct drm_panel *panel,
				     struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &htc_u12_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static const struct drm_panel_funcs jdi_td4353_dual_panel_funcs = {
	.prepare = jdi_td4353_dual_prepare,
	.unprepare = jdi_td4353_dual_unprepare,
	.get_modes = jdi_td4353_dual_get_modes,
};

static int jdi_td4353_dual_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct device_node *dsi1;
	struct mipi_dsi_host *dsi1_host;
	struct jdi_td4353_dual *ctx;
	const struct mipi_dsi_device_info info = {
		.type = "jdi,td4353-dual-cmd",
		.channel = 0,
		.node = NULL,
	};
	int i, ret;

	ctx = devm_drm_panel_alloc(dev, struct jdi_td4353_dual, panel,
				   &jdi_td4353_dual_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->supplies[0].supply = "vddio";
	ctx->supplies[1].supply = "avdd";
	ctx->supplies[2].supply = "avee";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset GPIO\n");

	/* Find secondary DSI host on port 1 */
	dsi1 = of_graph_get_remote_node(dev->of_node, 1, -1);
	if (!dsi1)
		return dev_err_probe(dev, -ENODEV, "Failed to get secondary DSI node\n");

	dsi1_host = of_find_mipi_dsi_host_by_node(dsi1);
	of_node_put(dsi1);
	if (!dsi1_host)
		return dev_err_probe(dev, -EPROBE_DEFER, "Failed to find secondary DSI host\n");

	ctx->dsi[1] = devm_mipi_dsi_device_register_full(dev, dsi1_host, &info);
	if (IS_ERR(ctx->dsi[1]))
		return dev_err_probe(dev, PTR_ERR(ctx->dsi[1]),
				     "Failed to register secondary DSI device\n");

	ctx->dsi[0] = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	for (i = 0; i < 2; i++) {
		ctx->dsi[i]->lanes = 4;
		ctx->dsi[i]->format = MIPI_DSI_FMT_RGB888;
		ctx->dsi[i]->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;
	}

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	ctx->panel.prepare_prev_first = true;
	drm_panel_add(&ctx->panel);

	for (i = 0; i < 2; i++) {
		ret = devm_mipi_dsi_attach(dev, ctx->dsi[i]);
		if (ret < 0) {
			dev_err(dev, "Failed to attach DSI%d: %d\n", i, ret);
			drm_panel_remove(&ctx->panel);
			return ret;
		}
	}

	return 0;
}

static void jdi_td4353_dual_remove(struct mipi_dsi_device *dsi)
{
	struct jdi_td4353_dual *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id jdi_td4353_dual_of_match[] = {
	{ .compatible = "jdi,td4353-dual-cmd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, jdi_td4353_dual_of_match);

static struct mipi_dsi_driver jdi_td4353_dual_driver = {
	.probe = jdi_td4353_dual_probe,
	.remove = jdi_td4353_dual_remove,
	.driver = {
		.name = "panel-jdi-td4353-dual",
		.of_match_table = jdi_td4353_dual_of_match,
	},
};
module_mipi_dsi_driver(jdi_td4353_dual_driver);

MODULE_AUTHOR("Antigravity");
MODULE_DESCRIPTION("DRM panel driver for JDI TD4353 Dual-DSI WQHD+ command mode panel");
MODULE_LICENSE("GPL");
