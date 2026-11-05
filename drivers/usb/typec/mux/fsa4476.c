// SPDX-License-Identifier: GPL-2.0-only
/*
 * Fairchild/onsemi FSA4476 USB Type-C analog audio switch
 *
 * A GPIO controlled switch which routes the USB 2.0 lines either to the
 * USB PHY or, for an analog audio accessory, the headset lines (left,
 * right, mic and ground on SBU) to the codec. In audio mode it switches
 * first and then passes the event on to the codec, which detects the
 * headset and asks for the mic and ground lines to be swapped through the
 * orientation switch.
 *
 * As HTC wired it on the U12+ (techpack/audio wcd-mbhc-v2.c): EN1 selects
 * audio, EN2 swaps mic and ground, and two board switches go with it, one
 * which swaps the mic lines the other way round to EN2 (miclr_flip_en) and
 * one which grounds the headset (miclr_dgnd_sw_en).
 */

#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_mux.h>

struct fsa4476 {
	struct device *dev;
	struct mutex lock;

	struct gpio_desc *enable_gpio;
	struct gpio_desc *audio_gpio;
	struct gpio_desc *swap_gpio;
	struct gpio_desc *mic_flip_gpio;
	struct gpio_desc *gnd_switch_gpio;

	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	/* The codec, told after the switch */
	struct typec_switch *codec_switch;
	struct typec_mux *codec;

	unsigned long mode;
	enum typec_orientation orientation;
};

static void fsa4476_set(struct fsa4476 *fsa)
{
	bool audio = fsa->mode == TYPEC_MODE_AUDIO;
	bool swap = audio && fsa->orientation == TYPEC_ORIENTATION_REVERSE;

	gpiod_set_value_cansleep(fsa->audio_gpio, audio);
	gpiod_set_value_cansleep(fsa->swap_gpio, swap);
	gpiod_set_value_cansleep(fsa->mic_flip_gpio, audio && !swap);
	gpiod_set_value_cansleep(fsa->gnd_switch_gpio, audio);

	dev_dbg(fsa->dev, "%s, %s\n", audio ? "audio" : "usb",
		swap ? "swapped" : "normal");
}

static int fsa4476_switch_set(struct typec_switch_dev *sw,
			      enum typec_orientation orientation)
{
	struct fsa4476 *fsa = typec_switch_get_drvdata(sw);

	mutex_lock(&fsa->lock);
	if (fsa->orientation != orientation) {
		fsa->orientation = orientation;
		fsa4476_set(fsa);
	}
	mutex_unlock(&fsa->lock);

	return typec_switch_set(fsa->codec_switch, orientation);
}

static int fsa4476_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct fsa4476 *fsa = typec_mux_get_drvdata(mux);

	mutex_lock(&fsa->lock);
	if (fsa->mode != state->mode) {
		fsa->mode = state->mode;
		fsa4476_set(fsa);
	}
	mutex_unlock(&fsa->lock);

	return typec_mux_set(fsa->codec, state);
}

static int fsa4476_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_mux_desc mux_desc = { };
	struct fsa4476 *fsa;
	int ret;

	fsa = devm_kzalloc(dev, sizeof(*fsa), GFP_KERNEL);
	if (!fsa)
		return -ENOMEM;

	fsa->dev = dev;
	fsa->mode = TYPEC_STATE_SAFE;
	fsa->orientation = TYPEC_ORIENTATION_NONE;
	mutex_init(&fsa->lock);

	/* Enabled all the time, in USB mode to start with */
	fsa->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(fsa->enable_gpio))
		return PTR_ERR(fsa->enable_gpio);
	fsa->audio_gpio = devm_gpiod_get(dev, "audio", GPIOD_OUT_LOW);
	if (IS_ERR(fsa->audio_gpio))
		return PTR_ERR(fsa->audio_gpio);
	fsa->swap_gpio = devm_gpiod_get(dev, "swap", GPIOD_OUT_LOW);
	if (IS_ERR(fsa->swap_gpio))
		return PTR_ERR(fsa->swap_gpio);
	fsa->mic_flip_gpio = devm_gpiod_get_optional(dev, "htc,mic-flip", GPIOD_OUT_LOW);
	if (IS_ERR(fsa->mic_flip_gpio))
		return PTR_ERR(fsa->mic_flip_gpio);
	fsa->gnd_switch_gpio = devm_gpiod_get_optional(dev, "htc,gnd-switch", GPIOD_OUT_LOW);
	if (IS_ERR(fsa->gnd_switch_gpio))
		return PTR_ERR(fsa->gnd_switch_gpio);

	fsa->codec = fwnode_typec_mux_get(dev_fwnode(dev));
	if (IS_ERR(fsa->codec))
		return dev_err_probe(dev, PTR_ERR(fsa->codec),
				     "failed to get the codec mode-switch\n");

	fsa->codec_switch = fwnode_typec_switch_get(dev_fwnode(dev));
	if (IS_ERR(fsa->codec_switch)) {
		ret = dev_err_probe(dev, PTR_ERR(fsa->codec_switch),
				    "failed to get the codec orientation-switch\n");
		goto err_codec;
	}

	sw_desc.drvdata = fsa;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = fsa4476_switch_set;

	fsa->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(fsa->sw)) {
		ret = dev_err_probe(dev, PTR_ERR(fsa->sw), "failed to register switch\n");
		goto err_codec_switch;
	}

	mux_desc.drvdata = fsa;
	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.set = fsa4476_mux_set;

	fsa->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(fsa->mux)) {
		ret = dev_err_probe(dev, PTR_ERR(fsa->mux), "failed to register mux\n");
		goto err_switch;
	}

	platform_set_drvdata(pdev, fsa);

	return 0;

err_switch:
	typec_switch_unregister(fsa->sw);
err_codec_switch:
	typec_switch_put(fsa->codec_switch);
err_codec:
	typec_mux_put(fsa->codec);

	return ret;
}

static void fsa4476_remove(struct platform_device *pdev)
{
	struct fsa4476 *fsa = platform_get_drvdata(pdev);

	typec_mux_unregister(fsa->mux);
	typec_switch_unregister(fsa->sw);
	typec_switch_put(fsa->codec_switch);
	typec_mux_put(fsa->codec);
}

static const struct of_device_id fsa4476_of_match[] = {
	{ .compatible = "fcs,fsa4476" },
	{ }
};
MODULE_DEVICE_TABLE(of, fsa4476_of_match);

static struct platform_driver fsa4476_driver = {
	.driver = {
		.name = "fsa4476",
		.of_match_table = fsa4476_of_match,
	},
	.probe = fsa4476_probe,
	.remove = fsa4476_remove,
};
module_platform_driver(fsa4476_driver);

MODULE_DESCRIPTION("FSA4476 USB Type-C analog audio switch driver");
MODULE_LICENSE("GPL");
