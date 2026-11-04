// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI TUSB544 USB Type-C Re-driver / Switch Driver
 *
 * Translated from HTC U12+ Android 4.9 downstream driver to
 * Mainline Linux Type-C Switch subsystem.
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/usb/typec_mux.h>

/* TUSB544 寄存器定义 (来自 HTC 原厂 tusb544.h) */
#define REG_CONFIG_CTRL		0x0A
#define REG_DP_TX2		0x10
#define REG_DP_TX1		0x11
#define REG_DP_AUX		0x13
#define REG_USB3_TX2		0x20
#define REG_USB3_TX1		0x21

#define DISABLE_TX_RX		0x00
#define USB3_ON_CC1		0x01
#define USB3_ON_CC2		0x05
#define EQ_OVERRIDE		0x10
#define ENABLE_AUX_SNOOP	0x00

struct tusb544 {
	struct device *dev;
	struct regmap *regmap;
	struct typec_switch_dev *sw;
	/* The SoC side (QMP PHY) follows the same orientation */
	struct typec_switch *typec_switch;
	enum typec_orientation orientation;
};

static const struct regmap_config tusb544_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

/* 核心：接收来自 PMI8998 的正反插事件，物理翻转数据线 */
static int tusb544_apply(struct tusb544 *tusb, enum typec_orientation orientation)
{
	u8 config_val = DISABLE_TX_RX;

	tusb->orientation = orientation;

	/* 1. 解析方向 */
	if (orientation == TYPEC_ORIENTATION_NORMAL)
		config_val = USB3_ON_CC1;
	else if (orientation == TYPEC_ORIENTATION_REVERSE)
		config_val = USB3_ON_CC2;

	if (config_val != DISABLE_TX_RX)
		config_val |= EQ_OVERRIDE;

	/* 2. 写入核心路由寄存器 (0x0A) */
	regmap_write(tusb->regmap, REG_CONFIG_CTRL, config_val);

	/* 3. 完美复刻 HTC 原厂的 TX/RX 信号初始化序列 */
	if (config_val != DISABLE_TX_RX) {
		regmap_write(tusb->regmap, REG_DP_AUX, ENABLE_AUX_SNOOP);
		regmap_write(tusb->regmap, REG_USB3_TX1, 0x07);
		regmap_write(tusb->regmap, REG_USB3_TX2, 0x07);
		regmap_write(tusb->regmap, REG_DP_TX1, 0x70);
		regmap_write(tusb->regmap, REG_DP_TX2, 0x70);
	}

	dev_dbg(tusb->dev, "TUSB544 orientation set to %d, config=0x%02x\n",
		orientation, config_val);

	/*
	 * The re-driver passes the lane pair in use through to the matching
	 * SoC lanes (as the stock kernel also flips the QMP PHY by CC).
	 */
	return typec_switch_set(tusb->typec_switch, orientation);
}

static int tusb544_set_orientation(struct typec_switch_dev *sw,
				   enum typec_orientation orientation)
{
	return tusb544_apply(typec_switch_get_drvdata(sw), orientation);
}

static int tusb544_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct tusb544 *tusb;

	tusb = devm_kzalloc(dev, sizeof(*tusb), GFP_KERNEL);
	if (!tusb)
		return -ENOMEM;

	tusb->dev = dev;
	tusb->regmap = devm_regmap_init_i2c(client, &tusb544_regmap_config);
	if (IS_ERR(tusb->regmap))
		return PTR_ERR(tusb->regmap);

	tusb->typec_switch = fwnode_typec_switch_get(dev_fwnode(dev));
	if (IS_ERR(tusb->typec_switch))
		return dev_err_probe(dev, PTR_ERR(tusb->typec_switch),
				     "failed to get the QMP PHY switch\n");

	/* 将自己注册为 Linux 主线的 Type-C 翻转器 (Switch) */
	sw_desc.drvdata = tusb;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = tusb544_set_orientation;

	i2c_set_clientdata(client, tusb);

	/* Until the Type-C port reports a cable */
	tusb544_apply(tusb, TYPEC_ORIENTATION_NONE);

	tusb->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(tusb->sw)) {
		typec_switch_put(tusb->typec_switch);
		return dev_err_probe(dev, PTR_ERR(tusb->sw),
				     "failed to register typec switch\n");
	}

	dev_info(dev, "TI TUSB544 Type-C switch driver probed\n");
	return 0;
}

static void tusb544_remove(struct i2c_client *client)
{
	struct tusb544 *tusb = i2c_get_clientdata(client);

	typec_switch_unregister(tusb->sw);
	typec_switch_put(tusb->typec_switch);
}

static const struct of_device_id tusb544_of_match[] = {
	{ .compatible = "ti,tusb544" },
	{ }
};
MODULE_DEVICE_TABLE(of, tusb544_of_match);

static struct i2c_driver tusb544_driver = {
	.driver = {
		.name = "tusb544",
		.of_match_table = tusb544_of_match,
	},
	.probe = tusb544_probe,
	.remove = tusb544_remove,
};
module_i2c_driver(tusb544_driver);

MODULE_AUTHOR("Wacke Cao <cao88yu@gmail.com>");
MODULE_DESCRIPTION("TI TUSB544 Type-C Switch Driver");
MODULE_LICENSE("GPL v2");
