// SPDX-License-Identifier: GPL-2.0-only
/*
 * AKM AK8789 dual Hall effect switch, the flip cover sensor of the HTC U12+
 *
 * Ported from HTC's hall_sensor.c, keeping what Sense and the sensor hub
 * expect of it: each pole has an open drain output, low while a magnet of
 * that pole is near, reported as the keys HALL_N_POLE and HALL_S_POLE of the
 * input device "AK8789_HALL_SENSOR" and to the hall sensor notifier chain
 * (the nanohub driver passes it on to the hub). /sys/android_cover/read_att
 * shows both outputs, and writing 0 or 1 to it stops or restarts the
 * reporting.
 *
 * As HTC did, the interrupts are level triggered, turned round to the other
 * level each time, and a cover already closed at boot is only reported when
 * read_att is first read.
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/hall_sensor.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/sysfs.h>

#define AK8789_WAKE_MS	2000

static BLOCKING_NOTIFIER_HEAD(hallsensor_notifier_list);

int hallsensor_register_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&hallsensor_notifier_list, nb);
}
EXPORT_SYMBOL(hallsensor_register_notifier);

int hallsensor_unregister_notifier(struct notifier_block *nb)
{
	return blocking_notifier_chain_unregister(&hallsensor_notifier_list, nb);
}
EXPORT_SYMBOL(hallsensor_unregister_notifier);

int hallsensor_notifier_call_chain(unsigned long val, void *v)
{
	return blocking_notifier_call_chain(&hallsensor_notifier_list, val, v);
}
EXPORT_SYMBOL(hallsensor_notifier_call_chain);

static const char * const ak8789_pole_names[] = {
	[HALL_POLE_N] = "n",
	[HALL_POLE_S] = "s",
};

static const unsigned int ak8789_keys[] = {
	[HALL_POLE_N] = HALL_N_POLE,
	[HALL_POLE_S] = HALL_S_POLE,
};

struct ak8789_pole {
	struct gpio_desc *gpio;
	int irq;
	/* Output level last reported, 1 is far */
	int val;
	bool first_read;
};

struct ak8789 {
	struct device *dev;
	struct input_dev *input;
	struct kobject *cover_kobj;
	/* Serialises the reports and enabling */
	struct mutex lock;
	struct ak8789_pole poles[2];
	bool enabled;
};

/* For the sysfs files, outside the device as HTC had them */
static struct ak8789 *ak8789_cover;

static void ak8789_report(struct ak8789 *hl, int pole)
{
	struct ak8789_pole *p = &hl->poles[pole];
	int val = gpiod_get_value_cansleep(p->gpio);

	irq_set_irq_type(p->irq, val ? IRQ_TYPE_LEVEL_LOW : IRQ_TYPE_LEVEL_HIGH);
	pm_wakeup_event(hl->dev, AK8789_WAKE_MS);

	if (val == p->val)
		return;

	input_report_key(hl->input, ak8789_keys[pole], !val);
	input_sync(hl->input);
	p->val = val;
	dev_info(hl->dev, "att_%s[%s]\n", ak8789_pole_names[pole], val ? "Far" : "Near");
	hallsensor_notifier_call_chain((pole << HALL_POLE_BIT) | !val, NULL);
}

static irqreturn_t ak8789_irq_thread(int irq, void *data)
{
	struct ak8789 *hl = data;
	int pole = irq == hl->poles[HALL_POLE_S].irq ? HALL_POLE_S : HALL_POLE_N;

	mutex_lock(&hl->lock);
	ak8789_report(hl, pole);
	mutex_unlock(&hl->lock);

	return IRQ_HANDLED;
}

static ssize_t read_att_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	struct ak8789 *hl = ak8789_cover;
	int val[2];
	int pole;

	mutex_lock(&hl->lock);
	for (pole = HALL_POLE_N; pole <= HALL_POLE_S; pole++) {
		struct ak8789_pole *p = &hl->poles[pole];

		val[pole] = gpiod_get_value_cansleep(p->gpio);
		/* Closed at boot: report it now that Android is listening */
		if (p->first_read && !val[pole]) {
			p->val = 1;
			ak8789_report(hl, pole);
		}
		p->first_read = false;
	}
	mutex_unlock(&hl->lock);

	return sysfs_emit(buf, "ATT(2):ATT_N=%d, ATT_S=%d\n", val[HALL_POLE_N], val[HALL_POLE_S]);
}

static void ak8789_set_enabled(struct ak8789 *hl, bool enable)
{
	int pole;

	if (hl->enabled == enable)
		return;

	for (pole = HALL_POLE_N; pole <= HALL_POLE_S; pole++) {
		struct ak8789_pole *p = &hl->poles[pole];

		if (enable) {
			ak8789_report(hl, pole);
			enable_irq(p->irq);
			enable_irq_wake(p->irq);
		} else {
			disable_irq_wake(p->irq);
			disable_irq_nosync(p->irq);
		}
	}
	hl->enabled = enable;
	dev_info(hl->dev, "%s\n", enable ? "enabled" : "disabled");
}

static ssize_t read_att_store(struct kobject *kobj, struct kobj_attribute *attr,
			      const char *buf, size_t count)
{
	struct ak8789 *hl = ak8789_cover;

	if (buf[0] != '0' && buf[0] != '1')
		return -EINVAL;

	mutex_lock(&hl->lock);
	ak8789_set_enabled(hl, buf[0] == '1');
	mutex_unlock(&hl->lock);

	return count;
}

static struct kobj_attribute ak8789_read_att = __ATTR_RW(read_att);

static struct attribute *ak8789_cover_attrs[] = {
	&ak8789_read_att.attr,
	NULL
};

static const struct attribute_group ak8789_cover_group = {
	.attrs = ak8789_cover_attrs,
};

static int ak8789_probe(struct platform_device *pdev)
{
	static const char * const gpio_names[] = {
		[HALL_POLE_N] = "n-pole",
		[HALL_POLE_S] = "s-pole",
	};
	struct device *dev = &pdev->dev;
	struct ak8789 *hl;
	int pole;
	int ret;

	if (ak8789_cover)
		return -EBUSY;

	hl = devm_kzalloc(dev, sizeof(*hl), GFP_KERNEL);
	if (!hl)
		return -ENOMEM;

	hl->dev = dev;
	hl->enabled = true;
	mutex_init(&hl->lock);

	hl->input = devm_input_allocate_device(dev);
	if (!hl->input)
		return -ENOMEM;

	hl->input->name = "AK8789_HALL_SENSOR";
	input_set_capability(hl->input, EV_KEY, HALL_N_POLE);
	input_set_capability(hl->input, EV_KEY, HALL_S_POLE);

	ret = input_register_device(hl->input);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);

	for (pole = HALL_POLE_N; pole <= HALL_POLE_S; pole++) {
		struct ak8789_pole *p = &hl->poles[pole];

		p->gpio = devm_gpiod_get(dev, gpio_names[pole], GPIOD_IN);
		if (IS_ERR(p->gpio))
			return dev_err_probe(dev, PTR_ERR(p->gpio), "failed to get %s gpio\n",
					     gpio_names[pole]);

		p->irq = gpiod_to_irq(p->gpio);
		if (p->irq < 0)
			return p->irq;

		p->val = gpiod_get_value_cansleep(p->gpio);
		p->first_read = true;

		ret = devm_request_threaded_irq(dev, p->irq, NULL, ak8789_irq_thread,
						(p->val ? IRQF_TRIGGER_LOW : IRQF_TRIGGER_HIGH) |
						IRQF_ONESHOT, gpio_names[pole], hl);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request %s irq\n",
					     gpio_names[pole]);

		enable_irq_wake(p->irq);
	}

	platform_set_drvdata(pdev, hl);

	hl->cover_kobj = kobject_create_and_add("android_cover", NULL);
	if (!hl->cover_kobj)
		return -ENOMEM;

	ak8789_cover = hl;
	ret = sysfs_create_group(hl->cover_kobj, &ak8789_cover_group);
	if (ret) {
		ak8789_cover = NULL;
		kobject_put(hl->cover_kobj);
		return ret;
	}

	dev_info(dev, "n-pole %s, s-pole %s\n",
		 hl->poles[HALL_POLE_N].val ? "far" : "near",
		 hl->poles[HALL_POLE_S].val ? "far" : "near");

	return 0;
}

static void ak8789_remove(struct platform_device *pdev)
{
	struct ak8789 *hl = platform_get_drvdata(pdev);

	sysfs_remove_group(hl->cover_kobj, &ak8789_cover_group);
	kobject_put(hl->cover_kobj);
	ak8789_cover = NULL;
}

static const struct of_device_id ak8789_of_match[] = {
	{ .compatible = "akm,ak8789" },
	{ }
};
MODULE_DEVICE_TABLE(of, ak8789_of_match);

static struct platform_driver ak8789_driver = {
	.driver = {
		.name = "ak8789",
		.of_match_table = ak8789_of_match,
	},
	.probe = ak8789_probe,
	.remove = ak8789_remove,
};
module_platform_driver(ak8789_driver);

MODULE_DESCRIPTION("AKM AK8789 Hall effect switch driver");
MODULE_LICENSE("GPL");
