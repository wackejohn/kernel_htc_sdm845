// SPDX-License-Identifier: GPL-2.0-only
/*
 * Charging policy of the HTC U12+, ported from HTC's htc_battery.c:
 *
 * - The fast charge current follows the battery temperature (with
 *   hysteresis) and is cut down once the battery voltage gets high for that
 *   temperature, with the screen on (from a minute after plugging in),
 *   during calls and at the request of the thermal engine.
 * - The input is suspended when the USB connector overheats: much hotter
 *   than the battery, past 68 C, or heating up fast after plugging in.
 *
 * The values and the state machines are HTC's; the charger and the fuel
 * gauge are the mainline qcom_smbx and pmi8998_fg drivers.
 */

#include <linux/backlight.h>
#include <linux/devm-helpers.h>
#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* How often the policy is applied (BATT_TIMER_UPDATE_TIME) */
#define HTC_BATT_UPDATE_MS			60000
/* The screen-on limit starts this long after plugging in */
#define SCREEN_LIMIT_IBAT_DELAY_MS		60000

#define IBAT_MAX_MA				2600
/* During calls */
#define IBAT_LIMITED_MA				300
/* thermal_limit_ma below this lifts the limit */
#define THERMAL_LIMIT_MIN_MA			100

/* Temperatures are in tenths of a degree, as HTC kept them */
#define USB_OVERHEAT_CHECK_PERIOD_MS		30000
#define USB_OVERHEAT_TEMP			650
#define USB_OVERHEAT_RISE			300
#define USB_OVERHEAT_RISE_CHECKS		6

#define USB_OH_POLLING_TIME_MS			5000
#define USB_OH_POLLING_TEMP			550
#define USB_OH_POLLING_DELTA			100
#define USB_OH_POLLING_COUNT			12
#define USB_OH_TRIGGER_TEMP			680
#define USB_OH_TRIGGER_DELTA			150
#define USB_OH_RECOVER_TEMP			600

#define CHG_LIMIT_BIT_TALK			BIT(0)
#define CHG_LIMIT_BIT_NET_TALK			BIT(4)

/* HTC battery extension bitmask (matches Stock htc_battery.h) */
#define HTC_EXT_UNKNOWN_USB_CHARGER		BIT(0)
#define HTC_EXT_CHG_UNDER_RATING		BIT(1)
#define HTC_EXT_CHG_SAFTY_TIMEOUT		BIT(2)
#define HTC_EXT_CHG_FULL_EOC_STOP		BIT(3)
#define HTC_EXT_BAD_CABLE_USED			BIT(4)
#define HTC_EXT_QUICK_CHARGER_USED		BIT(5)
#define HTC_EXT_USB_OVERHEAT			BIT(6)
#define HTC_EXT_AI_CHARGING			BIT(8)

enum {
	HEALTH_COOL3,
	HEALTH_COOL2,
	HEALTH_COOL1,
	HEALTH_GOOD,
	HEALTH_WARM1,
	HEALTH_WARM2,
	HEALTH_LEVELS
};

/* Move to the next level at nextTemp, back at recoverTemp */
static const struct {
	int next_temp;
	int recover_temp;
} thermal_stage[HEALTH_LEVELS] = {
	{ -INT_MAX,  70 },
	{       50, 170 },
	{      150, 220 },
	{      420, 200 },
	{      480, 390 },
	{  INT_MAX, 460 },
};

/* Above this battery voltage (mV), until it drops below the second */
static const int thermal_limit_vol[HEALTH_LEVELS] = {
	4100, 4100, 4300, 4300, 4300, 4100
};
static const int thermal_limit_vol_recover[HEALTH_LEVELS] = {
	3900, 3900, 4100, 4100, 4100, 4000
};

/*
 * Fast charge current (mA) by < voltage limited, screen on > and health
 * level, for DCP, QC 2.0 and QC 3.0 chargers; HTC had the same table three
 * times. HTC's Type-C table (no screen-on limit) has no use until the
 * charger tells Type-C current sources apart.
 */
static const int ibat_map[4][HEALTH_LEVELS] = {
	{ 1300, 1300, IBAT_MAX_MA, IBAT_MAX_MA, 1800, 1300 },
	{ 1000, 1000,        1000,        1000, 1000, 1000 },
	{  250,  500,        1800,        1800, 1800,    0 },
	{  250,  500,        1000,        1000, 1000,    0 },
};

enum usb_conn_state {
	USB_CONN_STAT_INIT,
	USB_CONN_STAT_POLLING,
	USB_CONN_STAT_OVERHEAT,
	USB_CONN_STAT_POLLING_END_CHK,
};

struct htc_battery {
	struct device *dev;
	struct power_supply *chg_psy;
	struct power_supply *batt_psy;
	struct thermal_zone_device *usb_conn_tz;
	struct backlight_device *backlight;
	struct notifier_block nb;
	struct mutex lock;

	struct delayed_work update_work;
	struct delayed_work screen_limit_work;
	struct delayed_work usb_overheat_check_work;
	struct delayed_work usb_overheat_poll_work;

	bool online;
	int batt_thermal;
	bool vol_limited;
	bool screen_on_limit;
	bool screen_limit;
	unsigned int chg_limit_reason;
	int thermal_limit_ma;
	int ibat_max_ma;

	/* is_usb_overheat_worker() */
	bool usb_overheat;
	int usb_overheat_checks;
	int usb_overheat_first_temp;

	/* htc_usb_overheat_worker() */
	enum usb_conn_state usb_conn_state;
	bool htc_usb_overheat;
	int usb_oh_polls;

	bool input_suspended;
};

static int htc_batt_get(struct power_supply *psy, enum power_supply_property psp,
			int *val)
{
	union power_supply_propval prop;
	int ret;

	ret = power_supply_get_property(psy, psp, &prop);
	if (ret)
		return ret;

	*val = prop.intval;
	return 0;
}

static int htc_batt_temp(struct htc_battery *hb)
{
	int temp;

	if (htc_batt_get(hb->batt_psy, POWER_SUPPLY_PROP_TEMP, &temp))
		return 250;

	return temp;
}

static int htc_usb_conn_temp(struct htc_battery *hb)
{
	int temp;

	if (thermal_zone_get_temp(hb->usb_conn_tz, &temp))
		return 250;

	/* millicelsius to tenths */
	return temp / 100;
}

static bool htc_screen_on(struct htc_battery *hb)
{
	return hb->backlight && !backlight_is_blank(hb->backlight);
}

/* update_ibat_setting() */
static int htc_batt_ibat(struct htc_battery *hb)
{
	int batt_temp = htc_batt_temp(hb);
	int batt_vol, usb_type, ibat_ma, idx, count = 0;
	bool screen_on;

	if (htc_batt_get(hb->batt_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &batt_vol))
		batt_vol = 0;
	batt_vol /= 1000;

	/* Health level, with hysteresis */
	while (count++ < 10) {
		int t = hb->batt_thermal;

		if (t >= HEALTH_GOOD) {
			if (batt_temp >= thermal_stage[t].next_temp)
				hb->batt_thermal++;
			else if (batt_temp <= thermal_stage[t].recover_temp)
				hb->batt_thermal--;
			else
				break;
		} else {
			if (batt_temp <= thermal_stage[t].next_temp)
				hb->batt_thermal--;
			else if (batt_temp >= thermal_stage[t].recover_temp)
				hb->batt_thermal++;
			else
				break;
		}
		hb->batt_thermal = clamp(hb->batt_thermal, HEALTH_COOL3,
					 HEALTH_LEVELS - 1);
	}

	if (batt_vol > thermal_limit_vol[hb->batt_thermal])
		hb->vol_limited = true;
	else if (batt_vol < thermal_limit_vol_recover[hb->batt_thermal])
		hb->vol_limited = false;

	screen_on = htc_screen_on(hb) && hb->screen_on_limit && hb->screen_limit;

	idx = 2 * hb->vol_limited + screen_on;

	if (htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type))
		usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;

	switch (usb_type) {
	case POWER_SUPPLY_USB_TYPE_DCP:
		ibat_ma = ibat_map[idx][hb->batt_thermal];
		break;
	default:
		ibat_ma = hb->ibat_max_ma;
		break;
	}

	if (hb->chg_limit_reason && ibat_ma > IBAT_LIMITED_MA)
		ibat_ma = IBAT_LIMITED_MA;

	if (hb->thermal_limit_ma > 0 && ibat_ma > hb->thermal_limit_ma)
		ibat_ma = hb->thermal_limit_ma;

	dev_dbg(hb->dev,
		"batt_thermal=%d, vol_limited(>%dmV)=%d, screen_on=%d, idx=%d, ibat=%dmA\n",
		hb->batt_thermal, thermal_limit_vol[hb->batt_thermal],
		hb->vol_limited, screen_on, idx, ibat_ma);

	return ibat_ma * 1000;
}

static void htc_batt_set_input_suspend(struct htc_battery *hb, bool suspend)
{
	union power_supply_propval val = {
		/* qcom_smbx suspends the input on a status of 0 */
		.intval = suspend ? 0 : POWER_SUPPLY_STATUS_CHARGING,
	};

	if (suspend == hb->input_suspended)
		return;

	if (power_supply_set_property(hb->chg_psy, POWER_SUPPLY_PROP_STATUS, &val))
		return;

	hb->input_suspended = suspend;
	dev_info(hb->dev, "charger input %s\n", suspend ? "suspended" : "resumed");
}

/* htc_usb_overheat_routine(), run on every update */
static void htc_usb_overheat_routine(struct htc_battery *hb)
{
	int usb_temp = htc_usb_conn_temp(hb);
	int delta = usb_temp - htc_batt_temp(hb);
	bool hot = usb_temp >= USB_OH_POLLING_TEMP || delta >= USB_OH_POLLING_DELTA;

	switch (hb->usb_conn_state) {
	case USB_CONN_STAT_INIT:
		if (hot) {
			dev_info(hb->dev, "USB connector at %d, quick polling\n",
				 usb_temp);
			pm_stay_awake(hb->dev);
			hb->usb_conn_state = USB_CONN_STAT_POLLING;
			mod_delayed_work(system_wq, &hb->usb_overheat_poll_work, 0);
		}
		break;
	case USB_CONN_STAT_POLLING_END_CHK:
		if (hot) {
			hb->usb_conn_state = USB_CONN_STAT_POLLING;
			mod_delayed_work(system_wq, &hb->usb_overheat_poll_work, 0);
		} else {
			hb->usb_conn_state = USB_CONN_STAT_INIT;
			pm_relax(hb->dev);
		}
		break;
	default:
		break;
	}
}

static void htc_batt_update(struct htc_battery *hb)
{
	union power_supply_propval val;
	int online;

	/* Plugged in; the input may be suspended */
	if (htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_PRESENT, &online))
		online = 0;

	if (online && !hb->online) {
		schedule_delayed_work(&hb->screen_limit_work,
				      msecs_to_jiffies(SCREEN_LIMIT_IBAT_DELAY_MS));
		mod_delayed_work(system_wq, &hb->usb_overheat_check_work, 0);
	} else if (!online && hb->online) {
		cancel_delayed_work(&hb->screen_limit_work);
		hb->screen_on_limit = false;
		hb->usb_overheat = false;
		hb->usb_overheat_checks = 0;
		hb->usb_overheat_first_temp = 0;
	}
	hb->online = online;

	htc_usb_overheat_routine(hb);

	htc_batt_set_input_suspend(hb, hb->usb_overheat || hb->htc_usb_overheat);

	if (online) {
		val.intval = htc_batt_ibat(hb);
		power_supply_set_property(hb->chg_psy,
					  POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
					  &val);
	}
}

static void htc_batt_update_work(struct work_struct *work)
{
	struct htc_battery *hb = container_of(work, struct htc_battery,
					      update_work.work);

	mutex_lock(&hb->lock);
	htc_batt_update(hb);
	mutex_unlock(&hb->lock);

	schedule_delayed_work(&hb->update_work,
			      msecs_to_jiffies(HTC_BATT_UPDATE_MS));
}

static void htc_batt_schedule_update(struct htc_battery *hb)
{
	mod_delayed_work(system_wq, &hb->update_work, 0);
}

static void htc_screen_limit_work(struct work_struct *work)
{
	struct htc_battery *hb = container_of(work, struct htc_battery,
					      screen_limit_work.work);

	mutex_lock(&hb->lock);
	hb->screen_on_limit = true;
	mutex_unlock(&hb->lock);

	htc_batt_schedule_update(hb);
}

/* is_usb_overheat_worker() */
static void htc_usb_overheat_check_work(struct work_struct *work)
{
	struct htc_battery *hb = container_of(work, struct htc_battery,
					      usb_overheat_check_work.work);
	int usb_temp = htc_usb_conn_temp(hb);

	mutex_lock(&hb->lock);
	if (!hb->online) {
		mutex_unlock(&hb->lock);
		return;
	}

	if (!hb->usb_overheat) {
		if (usb_temp > USB_OVERHEAT_TEMP)
			hb->usb_overheat = true;
		if (hb->usb_overheat_checks == 0)
			hb->usb_overheat_first_temp = usb_temp;
		else if (usb_temp - hb->usb_overheat_first_temp > USB_OVERHEAT_RISE &&
			 hb->usb_overheat_checks <= USB_OVERHEAT_RISE_CHECKS)
			hb->usb_overheat = true;
	}
	hb->usb_overheat_checks++;

	if (hb->usb_overheat)
		dev_warn(hb->dev, "USB overheat: %d at plug-in, %d now, check %d\n",
			 hb->usb_overheat_first_temp, usb_temp,
			 hb->usb_overheat_checks);
	else
		schedule_delayed_work(&hb->usb_overheat_check_work,
				      msecs_to_jiffies(USB_OVERHEAT_CHECK_PERIOD_MS));
	mutex_unlock(&hb->lock);

	if (hb->usb_overheat)
		htc_batt_schedule_update(hb);
}

/* htc_usb_overheat_worker() */
static void htc_usb_overheat_poll_work(struct work_struct *work)
{
	struct htc_battery *hb = container_of(work, struct htc_battery,
					      usb_overheat_poll_work.work);
	int usb_temp = htc_usb_conn_temp(hb);
	int batt_temp = htc_batt_temp(hb);
	int delta = usb_temp - batt_temp;
	bool next = false, update = false;

	mutex_lock(&hb->lock);
	switch (hb->usb_conn_state) {
	case USB_CONN_STAT_POLLING:
		hb->usb_oh_polls++;
		if (usb_temp >= USB_OH_TRIGGER_TEMP || delta >= USB_OH_TRIGGER_DELTA) {
			dev_warn(hb->dev, "USB overheat: connector %d, battery %d\n",
				 usb_temp, batt_temp);
			hb->usb_oh_polls = 0;
			hb->htc_usb_overheat = true;
			hb->usb_conn_state = USB_CONN_STAT_OVERHEAT;
			update = true;
			next = true;
		} else if (hb->usb_oh_polls > USB_OH_POLLING_COUNT) {
			if (usb_temp >= USB_OH_POLLING_TEMP ||
			    delta >= USB_OH_POLLING_DELTA)
				next = true;
			else
				hb->usb_conn_state = USB_CONN_STAT_POLLING_END_CHK;
			hb->usb_oh_polls = 0;
		} else {
			next = true;
		}
		break;
	case USB_CONN_STAT_OVERHEAT:
		if (usb_temp < USB_OH_RECOVER_TEMP && delta < USB_OH_POLLING_DELTA) {
			dev_info(hb->dev, "USB connector cooled down to %d\n",
				 usb_temp);
			hb->htc_usb_overheat = false;
			hb->usb_conn_state = USB_CONN_STAT_INIT;
			pm_relax(hb->dev);
			update = true;
		} else {
			next = true;
		}
		break;
	default:
		break;
	}

	if (next)
		schedule_delayed_work(&hb->usb_overheat_poll_work,
				      msecs_to_jiffies(USB_OH_POLLING_TIME_MS));
	mutex_unlock(&hb->lock);

	if (update)
		htc_batt_schedule_update(hb);
}

static int htc_batt_notifier_call(struct notifier_block *nb,
				  unsigned long val, void *v)
{
	struct htc_battery *hb = container_of(nb, struct htc_battery, nb);

	if (val == PSY_EVENT_PROP_CHANGED && v == hb->chg_psy)
		htc_batt_schedule_update(hb);

	return NOTIFY_OK;
}

/*
 * The context the HTC framework reported through the battery's attributes;
 * the names are HTC's.
 */
static ssize_t htc_batt_set_limit_bit(struct device *dev, const char *buf,
				      size_t count, unsigned int bit)
{
	struct htc_battery *hb = dev_get_drvdata(dev);
	int on, ret;

	ret = kstrtoint(buf, 10, &on);
	if (ret)
		return ret;

	mutex_lock(&hb->lock);
	if (on)
		hb->chg_limit_reason |= bit;
	else
		hb->chg_limit_reason &= ~bit;
	mutex_unlock(&hb->lock);

	return count;
}

static ssize_t phone_call_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	return htc_batt_set_limit_bit(dev, buf, count, CHG_LIMIT_BIT_TALK);
}
static DEVICE_ATTR_WO(phone_call);

static ssize_t net_call_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	return htc_batt_set_limit_bit(dev, buf, count, CHG_LIMIT_BIT_NET_TALK);
}
static DEVICE_ATTR_WO(net_call);

static ssize_t thermal_limit_ma_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct htc_battery *hb = dev_get_drvdata(dev);
	int ma, ret;

	ret = kstrtoint(buf, 10, &ma);
	if (ret)
		return ret;

	mutex_lock(&hb->lock);
	hb->thermal_limit_ma = ma < THERMAL_LIMIT_MIN_MA ? 0 : ma;
	mutex_unlock(&hb->lock);

	if (ma >= THERMAL_LIMIT_MIN_MA)
		htc_batt_schedule_update(hb);

	return count;
}
static DEVICE_ATTR_WO(thermal_limit_ma);

static ssize_t screen_limit_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct htc_battery *hb = dev_get_drvdata(dev);
	int screen, ret;

	ret = kstrtoint(buf, 10, &screen);
	if (ret)
		return ret;

	mutex_lock(&hb->lock);
	hb->screen_limit = screen;
	mutex_unlock(&hb->lock);

	return count;
}
static DEVICE_ATTR_WO(screen_limit);

static ssize_t usb_overheat_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct htc_battery *hb = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", hb->usb_overheat || hb->htc_usb_overheat);
}
static DEVICE_ATTR_RO(usb_overheat);

static ssize_t htc_extension_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct htc_battery *hb = dev_get_drvdata(dev);
	unsigned int ext = 0;
	int online = 0, status = 0, usb_type = 0;
	int vbus_uv = 0, cur_ua = 0;

	htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_ONLINE, &online);
	htc_batt_get(hb->batt_psy, POWER_SUPPLY_PROP_STATUS, &status);
	if (status == POWER_SUPPLY_STATUS_FULL)
		ext |= HTC_EXT_CHG_FULL_EOC_STOP;

	if (online) {
		htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_USB_TYPE, &usb_type);
		htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &vbus_uv);
		htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_CURRENT_MAX, &cur_ua);
		if (usb_type == POWER_SUPPLY_USB_TYPE_UNKNOWN)
			ext |= HTC_EXT_UNKNOWN_USB_CHARGER;
		/* Quick charge: HVDCP/PD (>6.5V) or high-wattage (>=10W) */
		if (vbus_uv >= 6500000 ||
		    ((u64)(vbus_uv / 1000) * (u64)(cur_ua / 1000) >= 10000000ULL))
			ext |= HTC_EXT_QUICK_CHARGER_USED;
	}

	if (hb->usb_overheat || hb->htc_usb_overheat)
		ext |= HTC_EXT_USB_OVERHEAT;

	return sysfs_emit(buf, "%u\n", ext);
}
static DEVICE_ATTR_RO(htc_extension);

static struct attribute *htc_batt_attrs[] = {
	&dev_attr_phone_call.attr,
	&dev_attr_net_call.attr,
	&dev_attr_thermal_limit_ma.attr,
	&dev_attr_screen_limit.attr,
	&dev_attr_usb_overheat.attr,
	&dev_attr_htc_extension.attr,
	NULL
};
ATTRIBUTE_GROUPS(htc_batt);

static int htc_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct htc_battery *hb;
	const char *tz_name;
	int ret;

	hb = devm_kzalloc(dev, sizeof(*hb), GFP_KERNEL);
	if (!hb)
		return -ENOMEM;

	hb->dev = dev;
	hb->batt_thermal = HEALTH_GOOD;
	hb->screen_limit = true;
	mutex_init(&hb->lock);

	hb->chg_psy = devm_power_supply_get_by_reference(dev, "htc,charger");
	if (IS_ERR_OR_NULL(hb->chg_psy))
		return dev_err_probe(dev, hb->chg_psy ? PTR_ERR(hb->chg_psy) : -EPROBE_DEFER,
				     "no charger\n");

	hb->batt_psy = devm_power_supply_get_by_reference(dev, "htc,fuel-gauge");
	if (IS_ERR_OR_NULL(hb->batt_psy))
		return dev_err_probe(dev, hb->batt_psy ? PTR_ERR(hb->batt_psy) : -EPROBE_DEFER,
				     "no fuel gauge\n");

	ret = of_property_read_string(dev->of_node, "htc,usb-conn-thermal-zone",
				      &tz_name);
	if (ret)
		return dev_err_probe(dev, ret, "no USB connector thermal zone\n");

	hb->usb_conn_tz = thermal_zone_get_zone_by_name(tz_name);
	if (IS_ERR(hb->usb_conn_tz))
		return dev_err_probe(dev, -EPROBE_DEFER, "no thermal zone %s\n",
				     tz_name);

	hb->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(hb->backlight))
		return dev_err_probe(dev, PTR_ERR(hb->backlight), "no backlight\n");

	if (htc_batt_get(hb->chg_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
			 &hb->ibat_max_ma))
		hb->ibat_max_ma = IBAT_MAX_MA * 1000;
	hb->ibat_max_ma /= 1000;

	platform_set_drvdata(pdev, hb);

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &hb->update_work,
					   htc_batt_update_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &hb->screen_limit_work,
					   htc_screen_limit_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &hb->usb_overheat_check_work,
					   htc_usb_overheat_check_work);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &hb->usb_overheat_poll_work,
					   htc_usb_overheat_poll_work);
	if (ret)
		return ret;

	hb->nb.notifier_call = htc_batt_notifier_call;
	ret = power_supply_reg_notifier(&hb->nb);
	if (ret)
		return ret;

	schedule_delayed_work(&hb->update_work, 0);

	return 0;
}

static void htc_battery_remove(struct platform_device *pdev)
{
	struct htc_battery *hb = platform_get_drvdata(pdev);

	power_supply_unreg_notifier(&hb->nb);
}

static const struct of_device_id htc_battery_of_match[] = {
	{ .compatible = "htc,ime-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, htc_battery_of_match);

static struct platform_driver htc_battery_driver = {
	.probe = htc_battery_probe,
	.remove = htc_battery_remove,
	.driver = {
		.name = "htc-battery",
		.of_match_table = htc_battery_of_match,
		.dev_groups = htc_batt_groups,
	},
};
module_platform_driver(htc_battery_driver);

MODULE_DESCRIPTION("HTC U12+ charging policy");
MODULE_LICENSE("GPL");
