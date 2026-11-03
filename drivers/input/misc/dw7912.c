// SPDX-License-Identifier: GPL-2.0-only
/*
 * Dongwoon DW7912 haptic driver, as used for the vibrator of the HTC U12+.
 *
 * Based on HTC's dw7912 driver (Copyright (C) 2017 Dongwoon Anatech Co.
 * Ltd.). The chip plays waveforms from its own memory: at probe the HTC
 * waveforms are written into slots 1-6, and a vibration is a sequence of
 * slots started with the GO bit. Slot 6 holds the long "buzz" waveform,
 * picked from 21 variants by the LRA's resonant frequency.
 *
 * Interface (LED class device "vibrator", as on the stock kernel):
 *   duration  vibration length in ms (up to 15000) for the next activate,
 *             or one of HTC's effect codes (100000 ... 600000), which play
 *             a short preset waveform instead
 *   activate  1 starts the vibration, 0 stops it
 *   state     whether the chip is vibrating
 *   vmax      drive level of the buzz waveform (0-253)
 *   vmax_click  drive level of the click waveform used by the effects
 *   applyK    resonant frequency in Hz (140-160) to pick the buzz from
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/input/dw7912.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "dw7912-waveforms.h"

#define DW7912_CHIP_ID		0x00
#define DW7912_STATUS		0x01
#define DW7912_MODE		0x03
#define DW7912_MODE_MEMORY	0x01
#define DW7912_PLAYBACK		0x09
#define DW7912_PLAYBACK_GO	0x01
#define DW7912_SEQ(n)		(0x0c + (n))	/* slots of the sequence, 0-7 */
#define DW7912_SEQ_LOOP(n)	(0x14 + (n))	/* loop counts, 0-3 */
#define DW7912_TRIG_CTRL	0x19
#define DW7912_MEM_ADDR		0x1b
#define DW7912_BOOST_OPTION	0x23
#define DW7912_SW_RESET		0x2f

#define DW7912_MAX_PLAY_MS	15000
#define DW7912_MAX_VMAX		253
#define DW7912_FREQ_MIN		140
#define DW7912_FREQ_MAX		160
#define DW7912_BUZZ_SLOT	6
#define DW7912_MEM_CHUNK	250

/* HTC's effect codes, written to duration in place of a length */
struct dw7912_effect {
	u32 code;
	u8 slot;
};

static const struct dw7912_effect dw7912_effects[] = {
	{ 100000, 1 },
	{ 200000, 5 },
	{ 300000, 5 },
	{ 400000, 1 },
	{ 410000, 1 },
	{ 500000, 5 },
	{ 600000, 1 },
};

struct dw7912 {
	struct i2c_client *client;
	struct gpio_desc *en_gpio;
	struct led_classdev cdev;
	struct work_struct play_work;
	struct work_struct load_work;
	struct hrtimer stop_timer;
	/* serialises the chip's registers and the fields below */
	struct mutex lock;

	bool active;		/* requested */
	bool playing;		/* what the chip is doing */
	u32 duration;
	u32 freq;
	u8 vmax;
	u8 vmax_click;
	u8 buf[DW7912_MEM_CHUNK + 3];
};

/* Set once the waveforms are loaded; there is only one vibrator. */
static struct dw7912 *dw7912_dev;

static int dw7912_write(struct dw7912 *dw, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(dw->client, reg, val);
}

/*
 * Write one waveform into the chip's memory. The header names the slot,
 * its address and size, and the drive level in its last byte; vmax overrides
 * that level.
 */
static int dw7912_load(struct dw7912 *dw, const u8 *header, const u8 *wave,
		       int size, u8 vmax)
{
	struct i2c_client *client = dw->client;
	u8 hdr[8];
	int addr, off, len, ret;

	memcpy(hdr, header, sizeof(hdr));
	hdr[7] = vmax;

	ret = dw7912_write(dw, DW7912_MODE, DW7912_MODE_MEMORY);
	if (ret)
		return ret;

	ret = i2c_master_send(client, hdr, sizeof(hdr));
	if (ret < 0)
		return ret;
	msleep(10);

	addr = (hdr[3] << 8) | hdr[4];
	for (off = 0; off < size; off += len) {
		len = min(size - off, DW7912_MEM_CHUNK);
		dw->buf[0] = DW7912_MEM_ADDR;
		dw->buf[1] = (addr + off) >> 8;
		dw->buf[2] = addr + off;
		memcpy(&dw->buf[3], wave + off, len);
		ret = i2c_master_send(client, dw->buf, len + 3);
		if (ret < 0)
			return ret;
		msleep(10);
	}

	return 0;
}

static int dw7912_load_click(struct dw7912 *dw)
{
	return dw7912_load(dw, dw7912_header1, dw7912_wave1,
			   sizeof(dw7912_wave1), dw->vmax_click);
}

static int dw7912_load_buzz(struct dw7912 *dw)
{
	const u8 *header = dw7912_cali_header[dw->freq - DW7912_FREQ_MIN];

	return dw7912_load(dw, header,
			   dw7912_cali_wave[dw->freq - DW7912_FREQ_MIN],
			   ((header[5] & 0x0f) << 8) | header[6], dw->vmax);
}

static void dw7912_clear_seq(struct dw7912 *dw)
{
	int i;

	for (i = 0; i < 8; i++)
		dw7912_write(dw, DW7912_SEQ(i), 0);
	for (i = 0; i < 4; i++)
		dw7912_write(dw, DW7912_SEQ_LOOP(i), 0);
}

static void dw7912_stop_locked(struct dw7912 *dw)
{
	dw7912_write(dw, DW7912_PLAYBACK, 0);
	dw7912_clear_seq(dw);
	dw->playing = false;
}

static void dw7912_play_slot_locked(struct dw7912 *dw, u8 slot, u8 loop)
{
	dw7912_write(dw, DW7912_PLAYBACK, 0);
	dw7912_write(dw, DW7912_MODE, DW7912_MODE_MEMORY);
	dw7912_write(dw, DW7912_SEQ(0), slot);
	if (loop)
		dw7912_write(dw, DW7912_SEQ_LOOP(0), loop);
	dw7912_write(dw, DW7912_PLAYBACK, DW7912_PLAYBACK_GO);
	dw->playing = true;
}

static void dw7912_play_work(struct work_struct *work)
{
	struct dw7912 *dw = container_of(work, struct dw7912, play_work);
	int i;

	mutex_lock(&dw->lock);

	if (!dw->active) {
		dw7912_stop_locked(dw);
		goto out;
	}

	for (i = 0; i < ARRAY_SIZE(dw7912_effects); i++) {
		if (dw->duration == dw7912_effects[i].code) {
			/* The preset ends on its own. */
			dw7912_play_slot_locked(dw, dw7912_effects[i].slot, 0);
			goto out;
		}
	}

	/* Loop the buzz until the timer stops it. */
	dw7912_play_slot_locked(dw, DW7912_BUZZ_SLOT, 0x0f);
	hrtimer_start(&dw->stop_timer, ms_to_ktime(dw->duration),
		      HRTIMER_MODE_REL);
out:
	mutex_unlock(&dw->lock);
}

static enum hrtimer_restart dw7912_stop_timer(struct hrtimer *timer)
{
	struct dw7912 *dw = container_of(timer, struct dw7912, stop_timer);

	dw->active = false;
	schedule_work(&dw->play_work);

	return HRTIMER_NORESTART;
}

static void dw7912_set_active(struct dw7912 *dw, bool on)
{
	hrtimer_cancel(&dw->stop_timer);
	cancel_work_sync(&dw->play_work);

	mutex_lock(&dw->lock);
	dw->active = on && dw->duration;
	mutex_unlock(&dw->lock);

	schedule_work(&dw->play_work);
}

/**
 * dw7912_vibrate() - vibrate for a while, for other kernel drivers
 * @ms: length in ms, 0 to stop
 *
 * Return: 0, or -ENODEV when there is no DW7912 (yet).
 */
int dw7912_vibrate(unsigned int ms)
{
	struct dw7912 *dw = READ_ONCE(dw7912_dev);

	if (!dw)
		return -ENODEV;

	mutex_lock(&dw->lock);
	dw->duration = min_t(unsigned int, ms, DW7912_MAX_PLAY_MS);
	mutex_unlock(&dw->lock);
	dw7912_set_active(dw, ms);

	return 0;
}
EXPORT_SYMBOL_GPL(dw7912_vibrate);

static struct dw7912 *cdev_to_dw7912(struct device *dev)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);

	return container_of(cdev, struct dw7912, cdev);
}

static ssize_t activate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	return sysfs_emit(buf, "%d\n", cdev_to_dw7912(dev)->active);
}

static ssize_t activate_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	dw7912_set_active(cdev_to_dw7912(dev), on);

	return count;
}
static DEVICE_ATTR_RW(activate);

static ssize_t duration_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct dw7912 *dw = cdev_to_dw7912(dev);
	s64 ms = 0;

	if (hrtimer_active(&dw->stop_timer))
		ms = ktime_to_ms(hrtimer_get_remaining(&dw->stop_timer));

	return sysfs_emit(buf, "%lld\n", ms);
}

static ssize_t duration_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct dw7912 *dw = cdev_to_dw7912(dev);
	bool effect = false;
	u32 val;
	int i, ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(dw7912_effects); i++)
		effect |= val == dw7912_effects[i].code;
	if (!effect && val > DW7912_MAX_PLAY_MS)
		return -EINVAL;

	mutex_lock(&dw->lock);
	dw->duration = val;
	mutex_unlock(&dw->lock);

	return count;
}
static DEVICE_ATTR_RW(duration);

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	return sysfs_emit(buf, "%d\n", cdev_to_dw7912(dev)->playing);
}
static DEVICE_ATTR_RO(state);

/* Set a drive level or the frequency, and reload the waveform it affects. */
static ssize_t dw7912_store_reload(struct dw7912 *dw, const char *buf,
				   size_t count, u32 min, u32 max, void *field,
				   bool is_u8, int (*reload)(struct dw7912 *))
{
	u32 val;
	int ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;
	if (val < min || val > max)
		return -EINVAL;

	hrtimer_cancel(&dw->stop_timer);
	cancel_work_sync(&dw->play_work);

	mutex_lock(&dw->lock);
	dw->active = false;
	dw7912_stop_locked(dw);
	if (is_u8)
		*(u8 *)field = val;
	else
		*(u32 *)field = val;
	ret = reload(dw);
	mutex_unlock(&dw->lock);

	return ret ? ret : count;
}

static ssize_t vmax_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(cdev_to_dw7912(dev)->vmax));
}

static ssize_t vmax_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct dw7912 *dw = cdev_to_dw7912(dev);

	return dw7912_store_reload(dw, buf, count, 0, DW7912_MAX_VMAX,
				   &dw->vmax, true, dw7912_load_buzz);
}
static DEVICE_ATTR_RW(vmax);

static ssize_t vmax_click_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n",
			  READ_ONCE(cdev_to_dw7912(dev)->vmax_click));
}

static ssize_t vmax_click_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct dw7912 *dw = cdev_to_dw7912(dev);

	return dw7912_store_reload(dw, buf, count, 0, DW7912_MAX_VMAX,
				   &dw->vmax_click, true, dw7912_load_click);
}
static DEVICE_ATTR_RW(vmax_click);

static ssize_t applyK_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(cdev_to_dw7912(dev)->freq));
}

static ssize_t applyK_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct dw7912 *dw = cdev_to_dw7912(dev);

	return dw7912_store_reload(dw, buf, count, DW7912_FREQ_MIN,
				   DW7912_FREQ_MAX, &dw->freq, false,
				   dw7912_load_buzz);
}
static DEVICE_ATTR_RW(applyK);

static struct attribute *dw7912_attrs[] = {
	&dev_attr_activate.attr,
	&dev_attr_duration.attr,
	&dev_attr_state.attr,
	&dev_attr_vmax.attr,
	&dev_attr_vmax_click.attr,
	&dev_attr_applyK.attr,
	NULL
};
ATTRIBUTE_GROUPS(dw7912);

static void dw7912_brightness_set(struct led_classdev *cdev,
				  enum led_brightness level)
{
	/* Vibration is driven through activate/duration only. */
}

/* Loading all waveforms takes about a second of I2C writes. */
static void dw7912_load_work(struct work_struct *work)
{
	struct dw7912 *dw = container_of(work, struct dw7912, load_work);
	struct device *dev = &dw->client->dev;
	static const struct {
		const u8 *header;
		const u8 *wave;
		int size;
	} presets[] = {
		{ dw7912_header2, dw7912_wave2, sizeof(dw7912_wave2) },
		{ dw7912_header3, dw7912_wave3, sizeof(dw7912_wave3) },
		{ dw7912_header4, dw7912_wave4, sizeof(dw7912_wave4) },
		{ dw7912_header5, dw7912_wave5, sizeof(dw7912_wave5) },
	};
	int i, ret;

	mutex_lock(&dw->lock);
	ret = dw7912_load_click(dw);
	for (i = 0; !ret && i < ARRAY_SIZE(presets); i++)
		ret = dw7912_load(dw, presets[i].header, presets[i].wave,
				  presets[i].size, presets[i].header[7]);
	if (!ret)
		ret = dw7912_load_buzz(dw);
	if (!ret)
		ret = dw7912_write(dw, DW7912_TRIG_CTRL, 0x01);
	mutex_unlock(&dw->lock);

	if (ret)
		dev_err(dev, "failed to load waveforms: %d\n", ret);
	else
		WRITE_ONCE(dw7912_dev, dw);
}

static int dw7912_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct dw7912 *dw;
	int ret;

	dw = devm_kzalloc(dev, sizeof(*dw), GFP_KERNEL);
	if (!dw)
		return -ENOMEM;

	dw->client = client;
	mutex_init(&dw->lock);
	INIT_WORK(&dw->play_work, dw7912_play_work);
	INIT_WORK(&dw->load_work, dw7912_load_work);
	hrtimer_setup(&dw->stop_timer, dw7912_stop_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);

	dw->freq = 153;
	of_property_read_u32(dev->of_node, "dongwoon,resonant-frequency-hz",
			     &dw->freq);
	if (dw->freq < DW7912_FREQ_MIN || dw->freq > DW7912_FREQ_MAX)
		return dev_err_probe(dev, -EINVAL, "bad resonant frequency %u\n",
				     dw->freq);
	dw->vmax = dw7912_cali_header[dw->freq - DW7912_FREQ_MIN][7];
	dw->vmax_click = dw7912_header1[7];

	/*
	 * HTC's driver pulses the enable line low-high-low and leaves it
	 * low. The levels are raw: its DT flags (active low) were ignored.
	 */
	dw->en_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(dw->en_gpio))
		return dev_err_probe(dev, PTR_ERR(dw->en_gpio),
				     "failed to get enable GPIO\n");
	gpiod_set_raw_value_cansleep(dw->en_gpio, 0);
	msleep(10);
	gpiod_set_raw_value_cansleep(dw->en_gpio, 1);
	msleep(10);
	gpiod_set_raw_value_cansleep(dw->en_gpio, 0);
	msleep(10);

	ret = i2c_smbus_read_byte_data(client, DW7912_CHIP_ID);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read chip ID\n");
	dev_info(dev, "chip ID 0x%02x\n", ret);

	/* The chip resets before it acks, so this write reports -EIO. */
	dw7912_write(dw, DW7912_SW_RESET, 0x01);
	msleep(2);
	ret = dw7912_write(dw, DW7912_BOOST_OPTION, 0x06);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset chip\n");

	dw->cdev.name = "vibrator";
	dw->cdev.max_brightness = 1;
	dw->cdev.brightness_set = dw7912_brightness_set;
	dw->cdev.groups = dw7912_groups;
	ret = devm_led_classdev_register(dev, &dw->cdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register LED device\n");

	i2c_set_clientdata(client, dw);
	schedule_work(&dw->load_work);

	return 0;
}

static void dw7912_remove(struct i2c_client *client)
{
	struct dw7912 *dw = i2c_get_clientdata(client);

	WRITE_ONCE(dw7912_dev, NULL);
	cancel_work_sync(&dw->load_work);
	hrtimer_cancel(&dw->stop_timer);
	cancel_work_sync(&dw->play_work);
	mutex_lock(&dw->lock);
	dw7912_stop_locked(dw);
	mutex_unlock(&dw->lock);
}

static int dw7912_suspend(struct device *dev)
{
	struct dw7912 *dw = dev_get_drvdata(dev);

	hrtimer_cancel(&dw->stop_timer);
	cancel_work_sync(&dw->play_work);
	mutex_lock(&dw->lock);
	dw->active = false;
	if (dw->playing)
		dw7912_stop_locked(dw);
	mutex_unlock(&dw->lock);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dw7912_pm_ops, dw7912_suspend, NULL);

static const struct of_device_id dw7912_of_match[] = {
	{ .compatible = "dongwoon,dw7912" },
	{ }
};
MODULE_DEVICE_TABLE(of, dw7912_of_match);

static struct i2c_driver dw7912_driver = {
	.driver = {
		.name = "dw7912",
		.of_match_table = dw7912_of_match,
		.pm = pm_sleep_ptr(&dw7912_pm_ops),
	},
	.probe = dw7912_probe,
	.remove = dw7912_remove,
};
module_i2c_driver(dw7912_driver);

MODULE_DESCRIPTION("Dongwoon DW7912 haptic driver");
MODULE_LICENSE("GPL");
