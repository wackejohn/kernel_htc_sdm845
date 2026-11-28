// SPDX-License-Identifier: GPL-2.0-only
/*
 * FPC1020/FPC1272 Fingerprint sensor platform TEE driver (mainline Linux 7.2)
 *
 * Ported from HTC U12+ (sdm845) 4.9 vendor driver for Qualcomm TEE fingerprint
 * HAL (fingerprint.fpc.so). Controls electrical/GPIO/IRQ/wakelock resources
 * and exposes sysfs attributes; SPI communication happens in TrustZone.
 */

#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>

#define FPC_TTW_HOLD_TIME		1000
#define RESET_LOW_SLEEP_MIN_US		5000
#define RESET_LOW_SLEEP_MAX_US		(RESET_LOW_SLEEP_MIN_US + 100)
#define RESET_HIGH_SLEEP1_MIN_US	100
#define RESET_HIGH_SLEEP1_MAX_US	(RESET_HIGH_SLEEP1_MIN_US + 100)
#define RESET_HIGH_SLEEP2_MIN_US	5000
#define RESET_HIGH_SLEEP2_MAX_US	(RESET_HIGH_SLEEP2_MIN_US + 100)
#define PWR_ON_SLEEP_MIN_US		100
#define PWR_ON_SLEEP_MAX_US		(PWR_ON_SLEEP_MIN_US + 900)
#define NUM_PARAMS_REG_ENABLE_SET	2

#define RELEASE_WAKELOCK_W_V		"release_wakelock_with_verification"
#define RELEASE_WAKELOCK		"release_wakelock"
#define START_IRQS_RECEIVED_CNT		"start_irqs_received_counter"

static const char * const pctl_names[] = {
	"fpc1020_reset_reset",
	"fpc1020_reset_active",
	"fpc1020_irq_active",
	"fpc1020_fp1v8_enable",
};

struct vreg_config {
	const char *name;
	unsigned long vmin;
	unsigned long vmax;
	int ua_load;
};

static const struct vreg_config vreg_conf[] = {
	{ "vdd_ana", 1800000UL, 1800000UL, 6000 },
	{ "vcc_spi", 1800000UL, 1800000UL, 10 },
	{ "vdd_io",  1800000UL, 1800000UL, 6000 },
};

struct fpc1020_data {
	struct device *dev;
	struct pinctrl *fingerprint_pinctrl;
	struct pinctrl_state *pinctrl_state[ARRAY_SIZE(pctl_names)];
	struct regulator *vreg[ARRAY_SIZE(vreg_conf)];
	struct wakeup_source *ttw_wl;
	struct mutex lock;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *rst_gpio;
	struct gpio_desc *pwr_gpio;
	int irq_num;
	int nbr_irqs_received;
	int nbr_irqs_received_counter_start;
	bool prepared;
	atomic_t wakeup_enabled;
};

static int vreg_setup(struct fpc1020_data *fpc1020, const char *name,
		      bool enable)
{
	size_t i;
	int rc;
	struct regulator *vreg;
	struct device *dev = fpc1020->dev;

	for (i = 0; i < ARRAY_SIZE(vreg_conf); i++) {
		const char *n = vreg_conf[i].name;

		if (!strncmp(n, name, strlen(n)))
			goto found;
	}
	dev_err(dev, "Regulator %s not found\n", name);
	return -EINVAL;

found:
	vreg = fpc1020->vreg[i];
	if (enable) {
		if (!vreg) {
			vreg = regulator_get(dev, name);
			if (IS_ERR(vreg)) {
				dev_err(dev, "Unable to get %s\n", name);
				return PTR_ERR(vreg);
			}
		}

		if (regulator_count_voltages(vreg) > 0) {
			rc = regulator_set_voltage(vreg, vreg_conf[i].vmin,
						   vreg_conf[i].vmax);
			if (rc)
				dev_err(dev, "Unable to set voltage on %s, %d\n",
					name, rc);
		}

		rc = regulator_set_load(vreg, vreg_conf[i].ua_load);
		if (rc < 0)
			dev_err(dev, "Unable to set current on %s, %d\n",
				name, rc);

		rc = regulator_enable(vreg);
		if (rc) {
			dev_err(dev, "error enabling %s: %d\n", name, rc);
			regulator_put(vreg);
			vreg = NULL;
		}
		fpc1020->vreg[i] = vreg;
	} else {
		if (vreg) {
			if (regulator_is_enabled(vreg))
				regulator_disable(vreg);
			regulator_put(vreg);
			fpc1020->vreg[i] = NULL;
		}
		rc = 0;
	}

	return rc;
}

static ssize_t clk_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_WO(clk_enable);

static int select_pin_ctl(struct fpc1020_data *fpc1020, const char *name)
{
	size_t i;
	int rc;
	struct device *dev = fpc1020->dev;

	for (i = 0; i < ARRAY_SIZE(pctl_names); i++) {
		const char *n = pctl_names[i];

		if (!strncmp(n, name, strlen(n))) {
			rc = pinctrl_select_state(fpc1020->fingerprint_pinctrl,
						  fpc1020->pinctrl_state[i]);
			if (rc)
				dev_err(dev, "cannot select '%s'\n", name);
			return rc;
		}
	}

	dev_err(dev, "%s: '%s' not found\n", __func__, name);
	return -EINVAL;
}

static ssize_t pinctl_set_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int rc;

	mutex_lock(&fpc1020->lock);
	rc = select_pin_ctl(fpc1020, buf);
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}
static DEVICE_ATTR_WO(pinctl_set);

static ssize_t regulator_enable_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	char op;
	char name[16];
	int rc;
	bool enable;

	if (sscanf(buf, "%15[^,],%c", name, &op) != NUM_PARAMS_REG_ENABLE_SET)
		return -EINVAL;
	if (op == 'e')
		enable = true;
	else if (op == 'd')
		enable = false;
	else
		return -EINVAL;

	mutex_lock(&fpc1020->lock);
	rc = vreg_setup(fpc1020, name, enable);
	mutex_unlock(&fpc1020->lock);

	return rc ? rc : count;
}
static DEVICE_ATTR_WO(regulator_enable);

static int hw_reset(struct fpc1020_data *fpc1020)
{
	int irq_val;
	int rc;

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");
	if (rc)
		return rc;
	usleep_range(RESET_HIGH_SLEEP1_MIN_US, RESET_HIGH_SLEEP1_MAX_US);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
	if (rc)
		return rc;
	usleep_range(RESET_LOW_SLEEP_MIN_US, RESET_LOW_SLEEP_MAX_US);

	rc = select_pin_ctl(fpc1020, "fpc1020_reset_active");
	if (rc)
		return rc;
	usleep_range(RESET_HIGH_SLEEP2_MIN_US, RESET_HIGH_SLEEP2_MAX_US);

	irq_val = gpiod_get_value_cansleep(fpc1020->irq_gpio);
	dev_info(fpc1020->dev, "IRQ after reset %d\n", irq_val);

	return 0;
}

static ssize_t hw_reset_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int rc = -EINVAL;

	if (!strncmp(buf, "reset", strlen("reset"))) {
		mutex_lock(&fpc1020->lock);
		rc = hw_reset(fpc1020);
		mutex_unlock(&fpc1020->lock);
	}

	return rc ? rc : count;
}
static DEVICE_ATTR_WO(hw_reset);

static int device_prepare(struct fpc1020_data *fpc1020, bool enable)
{
	int rc = 0;

	mutex_lock(&fpc1020->lock);
	if (enable && !fpc1020->prepared) {
		fpc1020->prepared = true;
		select_pin_ctl(fpc1020, "fpc1020_reset_reset");

		rc = vreg_setup(fpc1020, "vcc_spi", true);
		if (rc)
			goto exit;

		rc = vreg_setup(fpc1020, "vdd_io", true);
		if (rc)
			goto exit_1;

		rc = vreg_setup(fpc1020, "vdd_ana", true);
		if (rc)
			goto exit_2;

		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);
		select_pin_ctl(fpc1020, "fpc1020_reset_active");
	} else if (!enable && fpc1020->prepared) {
		rc = 0;
		select_pin_ctl(fpc1020, "fpc1020_reset_reset");
		usleep_range(PWR_ON_SLEEP_MIN_US, PWR_ON_SLEEP_MAX_US);

		vreg_setup(fpc1020, "vdd_ana", false);
exit_2:
		vreg_setup(fpc1020, "vdd_io", false);
exit_1:
		vreg_setup(fpc1020, "vcc_spi", false);
exit:
		fpc1020->prepared = false;
	}
	mutex_unlock(&fpc1020->lock);

	return rc;
}

static ssize_t device_prepare_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int rc;

	if (!strncmp(buf, "enable", strlen("enable")))
		rc = device_prepare(fpc1020, true);
	else if (!strncmp(buf, "disable", strlen("disable")))
		rc = device_prepare(fpc1020, false);
	else
		return -EINVAL;

	return rc ? rc : count;
}
static DEVICE_ATTR_WO(device_prepare);

static ssize_t wakeup_enable_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	ssize_t ret = count;

	mutex_lock(&fpc1020->lock);
	if (!strncmp(buf, "enable", strlen("enable")))
		atomic_set(&fpc1020->wakeup_enabled, 1);
	else if (!strncmp(buf, "disable", strlen("disable")))
		atomic_set(&fpc1020->wakeup_enabled, 0);
	else
		ret = -EINVAL;
	mutex_unlock(&fpc1020->lock);

	return ret;
}
static DEVICE_ATTR_WO(wakeup_enable);

static ssize_t handle_wakelock_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	ssize_t ret = count;

	mutex_lock(&fpc1020->lock);
	if (!strncmp(buf, RELEASE_WAKELOCK_W_V,
		     min(count, strlen(RELEASE_WAKELOCK_W_V)))) {
		if (fpc1020->nbr_irqs_received_counter_start ==
		    fpc1020->nbr_irqs_received)
			__pm_relax(fpc1020->ttw_wl);
	} else if (!strncmp(buf, RELEASE_WAKELOCK,
			    min(count, strlen(RELEASE_WAKELOCK)))) {
		__pm_relax(fpc1020->ttw_wl);
	} else if (!strncmp(buf, START_IRQS_RECEIVED_CNT,
			    min(count, strlen(START_IRQS_RECEIVED_CNT)))) {
		fpc1020->nbr_irqs_received_counter_start =
			fpc1020->nbr_irqs_received;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&fpc1020->lock);

	return ret;
}
static DEVICE_ATTR_WO(handle_wakelock);

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct fpc1020_data *fpc1020 = dev_get_drvdata(dev);
	int irq = gpiod_get_value_cansleep(fpc1020->irq_gpio);

	return sysfs_emit(buf, "%i\n", irq);
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(irq);

static ssize_t hal_footprint_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	dev_dbg(dev, "[fp][HAL] %.*s\n", (int)min_t(size_t, count, 120), buf);
	return count;
}
static DEVICE_ATTR_WO(hal_footprint);

static ssize_t fp_charger_control_store(struct device *dev,
					struct device_attribute *attr,
					const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_WO(fp_charger_control);

static struct attribute *fpc1020_attrs[] = {
	&dev_attr_pinctl_set.attr,
	&dev_attr_device_prepare.attr,
	&dev_attr_regulator_enable.attr,
	&dev_attr_hw_reset.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_handle_wakelock.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_irq.attr,
	&dev_attr_hal_footprint.attr,
	&dev_attr_fp_charger_control.attr,
	NULL
};

static const struct attribute_group fpc1020_attr_group = {
	.attrs = fpc1020_attrs,
};

static irqreturn_t fpc1020_irq_handler(int irq, void *handle)
{
	struct fpc1020_data *fpc1020 = handle;

	mutex_lock(&fpc1020->lock);
	if (atomic_read(&fpc1020->wakeup_enabled)) {
		fpc1020->nbr_irqs_received++;
		pm_wakeup_ws_event(fpc1020->ttw_wl, FPC_TTW_HOLD_TIME, true);
	}
	mutex_unlock(&fpc1020->lock);

	sysfs_notify(&fpc1020->dev->kobj, NULL, dev_attr_irq.attr.name);

	return IRQ_HANDLED;
}

static int fpc1020_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fpc1020_data *fpc1020;
	size_t i;
	int irqf;
	int rc;

	fpc1020 = devm_kzalloc(dev, sizeof(*fpc1020), GFP_KERNEL);
	if (!fpc1020)
		return -ENOMEM;

	fpc1020->dev = dev;
	platform_set_drvdata(pdev, fpc1020);
	mutex_init(&fpc1020->lock);

	fpc1020->pwr_gpio = devm_gpiod_get_optional(dev, "enable",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(fpc1020->pwr_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc1020->pwr_gpio),
				     "failed to get enable gpio\n");

	fpc1020->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc1020->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc1020->irq_gpio),
				     "failed to get irq gpio\n");

	fpc1020->rst_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(fpc1020->rst_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc1020->rst_gpio),
				     "failed to get reset gpio\n");

	fpc1020->fingerprint_pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(fpc1020->fingerprint_pinctrl))
		return dev_err_probe(dev, PTR_ERR(fpc1020->fingerprint_pinctrl),
				     "failed to get pinctrl\n");

	for (i = 0; i < ARRAY_SIZE(pctl_names); i++) {
		struct pinctrl_state *state;

		state = pinctrl_lookup_state(fpc1020->fingerprint_pinctrl,
					     pctl_names[i]);
		if (IS_ERR(state)) {
			dev_err(dev, "cannot find pinctrl state '%s'\n",
				pctl_names[i]);
			return PTR_ERR(state);
		}
		fpc1020->pinctrl_state[i] = state;
	}

	rc = select_pin_ctl(fpc1020, "fpc1020_fp1v8_enable");
	if (rc)
		return rc;
	rc = select_pin_ctl(fpc1020, "fpc1020_reset_reset");
	if (rc)
		return rc;
	rc = select_pin_ctl(fpc1020, "fpc1020_irq_active");
	if (rc)
		return rc;

	atomic_set(&fpc1020->wakeup_enabled, 0);

	fpc1020->irq_num = gpiod_to_irq(fpc1020->irq_gpio);
	if (fpc1020->irq_num < 0) {
		dev_err(dev, "failed to get irq number: %d\n", fpc1020->irq_num);
		return fpc1020->irq_num;
	}

	fpc1020->ttw_wl = wakeup_source_register(dev, "fpc_ttw_wl");
	if (!fpc1020->ttw_wl)
		return -ENOMEM;

	irqf = IRQF_TRIGGER_RISING | IRQF_ONESHOT;
	if (of_property_read_bool(dev->of_node, "fpc,enable-wakeup")) {
		irqf |= IRQF_NO_SUSPEND;
		device_init_wakeup(dev, true);
	}

	rc = devm_request_threaded_irq(dev, fpc1020->irq_num, NULL,
				       fpc1020_irq_handler, irqf,
				       dev_name(dev), fpc1020);
	if (rc) {
		dev_err(dev, "could not request irq %d: %d\n",
			fpc1020->irq_num, rc);
		wakeup_source_unregister(fpc1020->ttw_wl);
		return rc;
	}

	enable_irq_wake(fpc1020->irq_num);

	rc = sysfs_create_group(&dev->kobj, &fpc1020_attr_group);
	if (rc) {
		dev_err(dev, "could not create sysfs group: %d\n", rc);
		disable_irq_wake(fpc1020->irq_num);
		wakeup_source_unregister(fpc1020->ttw_wl);
		return rc;
	}

	rc = hw_reset(fpc1020);
	dev_info(dev, "fpc1020_probe: ok (irq=%d, reset=%d)\n",
		 fpc1020->irq_num, rc);

	return 0;
}

static void fpc1020_remove(struct platform_device *pdev)
{
	struct fpc1020_data *fpc1020 = platform_get_drvdata(pdev);

	sysfs_remove_group(&pdev->dev.kobj, &fpc1020_attr_group);
	disable_irq_wake(fpc1020->irq_num);
	wakeup_source_unregister(fpc1020->ttw_wl);
	vreg_setup(fpc1020, "vdd_ana", false);
	vreg_setup(fpc1020, "vdd_io", false);
	vreg_setup(fpc1020, "vcc_spi", false);
	mutex_destroy(&fpc1020->lock);
}

static const struct of_device_id fpc1020_of_match[] = {
	{ .compatible = "fpc,fpc1020" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc1020_of_match);

static struct platform_driver fpc1020_driver = {
	.driver = {
		.name = "fpc1020",
		.of_match_table = fpc1020_of_match,
	},
	.probe = fpc1020_probe,
	.remove = fpc1020_remove,
};
module_platform_driver(fpc1020_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("FPC1020/FPC1272 Fingerprint sensor TEE platform driver");
