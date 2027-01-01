// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2020, The Linux Foundation. All rights reserved. */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/workqueue.h>

/* SOC */
#define BATT_MONOTONIC_SOC		0x009

/* BATT */
#define PARAM_ADDR_BATT_TEMP		0x150
#define BATT_INFO_JEITA_COLD		0x162
#define BATT_INFO_JEITA_COOL		0x163
#define BATT_INFO_JEITA_WARM		0x164
#define BATT_INFO_JEITA_HOT		0x165
#define PARAM_ADDR_BATT_VOLTAGE		0x1a0
#define PARAM_ADDR_BATT_CURRENT		0x1a2

/* MEMIF */
#define MEM_INTF_MEM_INTF_CFG		0x450
#define MEM_INTF_IMA_CTL		0x451
#define MEM_INTF_IMA_CFG		0x452
#define MEM_INTF_IMA_OPR_STS		0x454
#define MEM_INTF_IMA_EXP_STS		0x455
#define MEM_INTF_IMA_HW_STS		0x456
#define MEM_INTF_FG_BEAT_COUNT		0x457
#define MEM_INTF_IMA_ERR_STS		0x45f
#define MEM_INTF_ADDR_LSB		0x461
#define MEM_INTF_RD_DATA0		0x467
#define MEM_INTF_WR_DATA0		0x463
#define MEM_IF_DMA_STS			0x470
#define MEM_IF_DMA_CTL			0x471

#define MEM_ACCESS_REQ_BIT		BIT(7)
#define IACS_SLCT_BIT			BIT(5)
#define IMA_CTL_MASK			GENMASK(7, 6)
#define IACS_RDY_BIT			BIT(1)
#define BEAT_COUNT_MASK			GENMASK(3, 0)

/* FG Gen3 SRAM words (from PMI8998 qpnp-fg-gen3) */
#define FG_SRAM_NOM_CAP_WORD		58
#define FG_SRAM_ACT_BATT_CAP_WORD	74
#define FG_SRAM_CYCLE_COUNT_WORD	75
#define FG_SRAM_BATT_SOC_WORD		91
#define FG_SRAM_OCV_WORD		97
#define FG_SRAM_OCV_OFFSET		2

#define DEFAULT_CHARGE_FULL_DESIGN_UAH	3500000

#define BATT_TEMP_LSB_MASK		GENMASK(7, 0)
#define BATT_TEMP_MSB_MASK		GENMASK(2, 0)

struct pmi8998_fg_chip {
	struct device *dev;
	unsigned int base;
	struct regmap *regmap;
	struct notifier_block nb;

	struct power_supply *batt_psy;
	struct power_supply *chg_psy;
	int status;
	int charge_full_design_uah;
	struct mutex sram_lock;
	struct delayed_work status_changed_work;
};

static int pmi8998_fg_clear_ima(struct pmi8998_fg_chip *chip, bool check_hw_sts);

/*
 * IO functions
 */

/**
 * @brief pmi8998_fg_read() - Read multiple registers with regmap_bulk_read
 *
 * @param chip Pointer to chip
 * @param val Pointer to read values into
 * @param addr Address to read from
 * @param len Number of registers (bytes) to read
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_read(struct pmi8998_fg_chip *chip, u8 *val, u16 addr, int len)
{
	if (((chip->base + addr) & 0xff00) == 0)
		return -EINVAL;

	dev_vdbg(chip->dev, "%s: Reading 0x%x bytes from 0x%x", __func__, len, addr);

	return regmap_bulk_read(chip->regmap, chip->base + addr, val, len);
}

/**
 * @brief pmi8998_fg_write() - Write multiple registers with regmap_bulk_write
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of registers (bytes) to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_write(struct pmi8998_fg_chip *chip, u8 *val, u16 addr, int len)
{
	bool sec_access = (addr & 0xff) > 0xd0;
	u8 sec_addr_val = 0xa5;
	int ret;

	if (((chip->base + addr) & 0xff00) == 0)
		return -EINVAL;

	dev_vdbg(chip->dev, "%s: Writing 0x%x to 0x%x", __func__, *val, addr);

	if (sec_access) {
		ret = regmap_bulk_write(chip->regmap,
					((chip->base + addr) & 0xff00) | 0xd0,
				&sec_addr_val, 1);
		if (ret)
			return ret;
	}

	return regmap_bulk_write(chip->regmap, chip->base + addr, val, len);
}

/**
 * @brief pmi8998_fg_masked_write() - like pmi8998_fg_write but applies
 * a mask first.
 *
 * @param chip Pointer to chip
 * @param val Pointer to write values from
 * @param addr Address to write to
 * @param len Number of registers (bytes) to write
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_masked_write(struct pmi8998_fg_chip *chip, u16 addr, u8 mask, u8 val)
{
	u8 reg;
	int ret;

	ret = pmi8998_fg_read(chip, &reg, addr, 1);
	if (ret)
		return ret;

	reg &= ~mask;
	reg |= val & mask;

	return pmi8998_fg_write(chip, &reg, addr, 1);
}

/*
 * Battery status
 */

/**
 * @brief pmi8998_fg_get_capacity() - Get remaining capacity of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_capacity(struct pmi8998_fg_chip *chip, int *val)
{
	u8 cap[2];
	int ret;

	ret = pmi8998_fg_read(chip, cap, BATT_MONOTONIC_SOC, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read capacity: %d", ret);
		return ret;
	}

	if (cap[0] != cap[1])
		cap[0] = cap[0] < cap[1] ? cap[0] : cap[1];

	/* As in qpnp-fg-gen3: only a full raw SOC reads 100%, and empty 0%. */
	if (cap[0] == 0xff)
		*val = 100;
	else if (cap[0] == 0)
		*val = 0;
	else
		*val = DIV_ROUND_CLOSEST((cap[0] - 1) * 98, 0xff - 2) + 1;

	return 0;
}

/**
 * @brief pmi8998_fg_get_temperature() - Get temperature of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_temperature(struct pmi8998_fg_chip *chip, int *val)
{
	int ret, temp;
	u8 readval[2];

	ret = pmi8998_fg_read(chip, readval, PARAM_ADDR_BATT_TEMP, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read temperature: %d\n", ret);
		return ret;
	}

	temp = ((readval[1] & BATT_TEMP_MSB_MASK) << 8) |
		(readval[0] & BATT_TEMP_LSB_MASK);
	temp = DIV_ROUND_CLOSEST(temp * 10, 4);

	*val = temp - 2730;

	return 0;
}

/**
 * @brief pmi8998_fg_get_current() - Get current being drawn from battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_current(struct pmi8998_fg_chip *chip, int *val)
{
	s16 temp;
	u8 readval[2];
	int ret;

	ret = pmi8998_fg_read(chip, readval, PARAM_ADDR_BATT_CURRENT, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read current: %d\n", ret);
		return ret;
	}

	/* handle rev 1 too */
	temp = (s16)(readval[1] << 8 | readval[0]);
	*val = div_s64((s64)temp * 488281, 1000);

	/*
	 * PSY API expects charging batteries to report a positive current, which is inverted
	 * to what the PMIC reports.
	 */
	*val = -*val;

	return 0;
}

/**
 * @brief pmi8998_fg_get_voltage() - Get voltage of battery
 *
 * @param chip Pointer to chip
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_voltage(struct pmi8998_fg_chip *chip, int *val)
{
	int temp;
	u8 readval[2];
	int ret;

	ret = pmi8998_fg_read(chip, readval, PARAM_ADDR_BATT_VOLTAGE, 2);
	if (ret) {
		dev_err(chip->dev, "Failed to read voltage: %d\n", ret);
		return ret;
	}

	/* handle rev 1 too */
	temp = readval[1] << 8 | readval[0];
	*val = div_u64((u64)temp * 122070, 1000);

	return 0;
}

/**
 * @brief pmi8998_fg_get_temp_threshold() - Get configured temperature thresholds
 *
 * @param chip Pointer to chip
 * @param psp Power supply property of temperature limit
 * @param val Pointer to store value at
 * @return int 0 on success, negative errno on error
 */
static int pmi8998_fg_get_temp_threshold(struct pmi8998_fg_chip *chip,
					 enum power_supply_property psp, int *val)
{
	u8 temp;
	u16 reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_TEMP_MIN:
		reg = BATT_INFO_JEITA_COLD;
		break;
	case POWER_SUPPLY_PROP_TEMP_MAX:
		reg = BATT_INFO_JEITA_HOT;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
		reg = BATT_INFO_JEITA_COOL;
		break;
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		reg = BATT_INFO_JEITA_WARM;
		break;
	default:
		return -EINVAL;
	}

	ret = pmi8998_fg_read(chip, &temp, reg, 1);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read JEITA property %d level: %d\n", psp, ret);
		return ret;
	}

	/* Resolution is 0.5C. Base is -30C. */
	*val = (((5 * temp) / 10) - 30) * 10;

	return 0;
}

/*
 * Program the JEITA thresholds from the battery's temperature ranges: the
 * charger stops charging outside operating-range-celsius, and between that
 * and alert-celsius lowers the float voltage or current, as it is set up to.
 */
static int pmi8998_fg_set_temp_thresholds(struct pmi8998_fg_chip *chip)
{
	struct power_supply_battery_info *info;
	int ret, i;

	if (power_supply_get_battery_info(chip->batt_psy, &info))
		return 0;

	const struct {
		u16 reg;
		int temp;
	} thresholds[] = {
		{ BATT_INFO_JEITA_COLD, info->temp_min },
		{ BATT_INFO_JEITA_COOL, info->temp_alert_min },
		{ BATT_INFO_JEITA_WARM, info->temp_alert_max },
		{ BATT_INFO_JEITA_HOT, info->temp_max },
	};

	for (i = 0; i < ARRAY_SIZE(thresholds); i++) {
		u8 val;

		if (thresholds[i].temp == INT_MIN || thresholds[i].temp == INT_MAX)
			continue;

		/* Resolution is 0.5C. Base is -30C. */
		val = clamp((thresholds[i].temp + 30) * 2, 0, 255);
		ret = pmi8998_fg_write(chip, &val, thresholds[i].reg, 1);
		if (ret < 0) {
			dev_err(chip->dev, "Failed to set JEITA threshold: %d\n", ret);
			return ret;
		}
	}

	return 0;
}

static int pmi8998_fg_check_iacs_ready(struct pmi8998_fg_chip *chip)
{
	int tries = 50;
	u8 opr_sts = 0;
	int ret;

	usleep_range(30, 40);
	while (tries--) {
		ret = pmi8998_fg_read(chip, &opr_sts, MEM_INTF_IMA_OPR_STS, 1);
		if (ret)
			return ret;
		if (opr_sts & IACS_RDY_BIT)
			return 0;
		usleep_range(2000, 3000);
	}

	pmi8998_fg_clear_ima(chip, false);
	return -EBUSY;
}

static int pmi8998_fg_sram_read(struct pmi8998_fg_chip *chip, u16 word,
				u8 offset, u8 *val, int len)
{
	u8 addr_buf[2] = { word & 0xff, 0 };
	u8 start_beat, end_beat;
	int tries, ret = -EIO;

	if (offset + len > 4)
		return -EINVAL;

	mutex_lock(&chip->sram_lock);

	for (tries = 0; tries < 3; tries++) {
		ret = pmi8998_fg_clear_ima(chip, true);
		if (ret == -EAGAIN)
			continue;
		if (ret)
			break;

		/* Request IMA access */
		ret = pmi8998_fg_masked_write(chip, MEM_INTF_MEM_INTF_CFG,
					      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT,
					      MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT);
		if (ret)
			break;

		/* Single-word read mode */
		ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CTL,
					      IMA_CTL_MASK, 0);
		if (ret)
			break;

		ret = pmi8998_fg_check_iacs_ready(chip);
		if (ret)
			continue;

		ret = pmi8998_fg_read(chip, &start_beat, MEM_INTF_FG_BEAT_COUNT, 1);
		if (ret)
			break;
		start_beat &= BEAT_COUNT_MASK;

		ret = pmi8998_fg_write(chip, addr_buf, MEM_INTF_ADDR_LSB, 2);
		if (ret)
			break;

		ret = pmi8998_fg_check_iacs_ready(chip);
		if (ret)
			continue;

		ret = pmi8998_fg_read(chip, val, MEM_INTF_RD_DATA0 + offset, len);
		if (ret)
			break;

		ret = pmi8998_fg_clear_ima(chip, false);
		if (ret == -EAGAIN)
			continue;
		if (ret)
			break;

		ret = pmi8998_fg_read(chip, &end_beat, MEM_INTF_FG_BEAT_COUNT, 1);
		if (ret)
			break;
		end_beat &= BEAT_COUNT_MASK;

		if (start_beat == end_beat) {
			ret = 0;
			break;
		}
		ret = -EAGAIN;
	}

	/* Release IMA access */
	pmi8998_fg_masked_write(chip, MEM_INTF_MEM_INTF_CFG,
				MEM_ACCESS_REQ_BIT | IACS_SLCT_BIT, 0);

	mutex_unlock(&chip->sram_lock);
	return ret;
}

static int pmi8998_fg_get_charge_full(struct pmi8998_fg_chip *chip, int *val)
{
	u8 buf[2];
	u16 cap_mah;
	int ret;

	ret = pmi8998_fg_sram_read(chip, FG_SRAM_ACT_BATT_CAP_WORD, 0, buf, 2);
	if (!ret) {
		cap_mah = buf[0] | (buf[1] << 8);
		if (cap_mah >= 500 && cap_mah <= 6000) {
			*val = (int)cap_mah * 1000;
			return 0;
		}
	}

	ret = pmi8998_fg_sram_read(chip, FG_SRAM_NOM_CAP_WORD, 0, buf, 2);
	if (!ret) {
		cap_mah = buf[0] | (buf[1] << 8);
		if (cap_mah >= 500 && cap_mah <= 6000) {
			*val = (int)cap_mah * 1000;
			return 0;
		}
	}

	*val = chip->charge_full_design_uah;
	return 0;
}

static int pmi8998_fg_get_charge_counter(struct pmi8998_fg_chip *chip, int *val)
{
	u8 buf[4];
	u32 batt_soc;
	int full_uah, ret;

	ret = pmi8998_fg_get_charge_full(chip, &full_uah);
	if (ret)
		return ret;

	ret = pmi8998_fg_sram_read(chip, FG_SRAM_BATT_SOC_WORD, 0, buf, 4);
	if (ret) {
		int cap;

		ret = pmi8998_fg_get_capacity(chip, &cap);
		if (ret)
			return ret;
		*val = div_u64((u64)full_uah * cap, 100);
		return 0;
	}

	batt_soc = buf[0] | (buf[1] << 8) | (buf[2] << 16) | (buf[3] << 24);
	*val = div_u64((u64)batt_soc * full_uah, 0xFFFFFFFFULL);
	return 0;
}

static int pmi8998_fg_get_ocv(struct pmi8998_fg_chip *chip, int *val)
{
	u8 buf[2];
	u16 raw;
	int ret;

	ret = pmi8998_fg_sram_read(chip, FG_SRAM_OCV_WORD, FG_SRAM_OCV_OFFSET, buf, 2);
	if (ret)
		return ret;

	raw = (buf[0] | (buf[1] << 8)) & 0x7FFF;
	*val = div_u64((u64)raw * 244141, 1000);
	return 0;
}

static int pmi8998_fg_get_cycle_count(struct pmi8998_fg_chip *chip, int *val)
{
	u8 buf[2];
	int ret;

	ret = pmi8998_fg_sram_read(chip, FG_SRAM_CYCLE_COUNT_WORD, 0, buf, 2);
	if (ret)
		return ret;

	*val = buf[0] | (buf[1] << 8);
	return 0;
}

/*
 * Battery power supply
 */

static enum power_supply_property pmi8998_fg_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_CAPACITY_LEVEL,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CHARGE_FULL,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CYCLE_COUNT,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TEMP_MIN,
	POWER_SUPPLY_PROP_TEMP_MAX,
	POWER_SUPPLY_PROP_TEMP_ALERT_MIN,
	POWER_SUPPLY_PROP_TEMP_ALERT_MAX,
};

/*
 * Ask the charger rather than keep its status from its last change
 * notification: it does not notify when charging stops and starts again,
 * and not at all if the cable was in before the fuel gauge probed. Then the
 * status fell back to the current, which reads "discharging" whenever the
 * phone draws more than the charger supplies (500 mA from a USB port, with
 * the screen on), and turned the charging light off.
 */
static int pmi8998_fg_charger_status(struct pmi8998_fg_chip *chip)
{
	union power_supply_propval val;

	if (!chip->chg_psy ||
	    power_supply_get_property(chip->chg_psy, POWER_SUPPLY_PROP_STATUS, &val))
		return POWER_SUPPLY_STATUS_UNKNOWN;

	return val.intval;
}

static int pmi8998_fg_get_property(struct power_supply *psy,
				   enum power_supply_property psp,
				   union power_supply_propval *val)
{
	struct pmi8998_fg_chip *chip = power_supply_get_drvdata(psy);
	int temp, ret = 0;

	dev_dbg(chip->dev, "Getting property: %d", psp);

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		/* Get status from charger if available */
		temp = pmi8998_fg_charger_status(chip);
		if (temp != POWER_SUPPLY_STATUS_UNKNOWN) {
			val->intval = temp;
		} else {
			/*
			 * Fall back to capacity and current-based
			 * status checking
			 */
			ret = pmi8998_fg_get_capacity(chip, &temp);
			if (ret) {
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
				break;
			}
			if (temp == 100) {
				val->intval = POWER_SUPPLY_STATUS_FULL;
				break;
			}

			ret = pmi8998_fg_get_current(chip, &temp);
			if (ret) {
				val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
				break;
			}
			if (temp < 0)
				val->intval = POWER_SUPPLY_STATUS_CHARGING;
			else if (temp > 0)
				val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			else
				val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}

		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		/*
		 * Charging stops with the monotonic SOC a step short of full
		 * (0xfe). qpnp-fg-gen3 reports 100% once the charger is done.
		 */
		if (pmi8998_fg_charger_status(chip) == POWER_SUPPLY_STATUS_FULL)
			val->intval = 100;
		else
			ret = pmi8998_fg_get_capacity(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CAPACITY_LEVEL:
		if (pmi8998_fg_charger_status(chip) == POWER_SUPPLY_STATUS_FULL) {
			val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
		} else {
			ret = pmi8998_fg_get_capacity(chip, &temp);
			if (ret)
				break;
			if (temp >= 100)
				val->intval = POWER_SUPPLY_CAPACITY_LEVEL_FULL;
			else if (temp >= 80)
				val->intval = POWER_SUPPLY_CAPACITY_LEVEL_HIGH;
			else if (temp >= 20)
				val->intval = POWER_SUPPLY_CAPACITY_LEVEL_NORMAL;
			else if (temp >= 5)
				val->intval = POWER_SUPPLY_CAPACITY_LEVEL_LOW;
			else
				val->intval = POWER_SUPPLY_CAPACITY_LEVEL_CRITICAL;
		}
		break;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = pmi8998_fg_get_current(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		ret = pmi8998_fg_get_voltage(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		ret = pmi8998_fg_get_ocv(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL:
		ret = pmi8998_fg_get_charge_full(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = pmi8998_fg_get_charge_counter(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_CYCLE_COUNT:
		ret = pmi8998_fg_get_cycle_count(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		ret = pmi8998_fg_get_temperature(chip, &val->intval);
		break;
	case POWER_SUPPLY_PROP_TEMP_MIN:
	case POWER_SUPPLY_PROP_TEMP_MAX:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MIN:
	case POWER_SUPPLY_PROP_TEMP_ALERT_MAX:
		ret = pmi8998_fg_get_temp_threshold(chip, psp, &val->intval);
		break;
	default:
		dev_err(chip->dev, "invalid property: %d\n", psp);
		return -EINVAL;
	}

	return ret;
}

static void pmi8998_fg_external_power_changed(struct power_supply *psy)
{
	power_supply_changed(psy);
}

static const struct power_supply_desc batt_psy_desc = {
	.name = "qcom-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pmi8998_fg_props,
	.num_properties = ARRAY_SIZE(pmi8998_fg_props),
	.get_property = pmi8998_fg_get_property,
	.external_power_changed = pmi8998_fg_external_power_changed,
};

/*
 * Init functions
 */

static int pmi8998_fg_iacs_clear_sequence(struct pmi8998_fg_chip *chip)
{
	u8 temp;
	int ret;

	/* clear the error */
	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(2), BIT(2));
	if (ret) {
		dev_err(chip->dev, "Failed to write IMA_CFG: %d\n", ret);
		return ret;
	}

	temp = 0x4;
	ret = pmi8998_fg_write(chip, &temp, MEM_INTF_ADDR_LSB + 1, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to write MEM_INTF_ADDR_MSB: %d\n", ret);
		return ret;
	}

	temp = 0x0;
	ret = pmi8998_fg_write(chip, &temp, MEM_INTF_WR_DATA0 + 3, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to write WR_DATA3: %d\n", ret);
		return ret;
	}

	ret = pmi8998_fg_read(chip, &temp, MEM_INTF_RD_DATA0 + 3, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to write RD_DATA3: %d\n", ret);
		return ret;
	}

	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(2), 0);
	if (ret) {
		dev_err(chip->dev, "Failed to write IMA_CFG: %d\n", ret);
		return ret;
	}

	return 0;
}

static int pmi8998_fg_clear_ima(struct pmi8998_fg_chip *chip, bool check_hw_sts)
{
	u8 err_sts, exp_sts, hw_sts;
	bool run_err_clr_seq = false;
	int ret;

	ret = pmi8998_fg_read(chip, &err_sts, MEM_INTF_IMA_ERR_STS, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read IMA_ERR_STS: %d\n", ret);
		return ret;
	}

	ret = pmi8998_fg_read(chip, &exp_sts,
			      MEM_INTF_IMA_EXP_STS, 1);
	if (ret) {
		dev_err(chip->dev, "Failed to read IMA_EXP_STS: %d\n", ret);
		return ret;
	}

	if (check_hw_sts) {
		ret = pmi8998_fg_read(chip, &hw_sts,
				      MEM_INTF_IMA_HW_STS, 1);
		if (ret) {
			dev_err(chip->dev, "Failed to read IMA_HW_STS: %d\n", ret);
			return ret;
		}
		/*
		 * Lower nibble should be equal to upper nibble before SRAM
		 * transactions begins from SW side.
		 */
		if ((hw_sts & 0x0f) != hw_sts >> 4) {
			dev_dbg(chip->dev, "IMA HW not in correct state, hw_sts=%x\n",
				hw_sts);
			run_err_clr_seq = true;
		}
	}

	if (exp_sts & (BIT(0) | BIT(1) | BIT(3) |
		BIT(4) | BIT(5) | BIT(6) |
		BIT(7))) {
		dev_dbg(chip->dev, "IMA exception bit set, exp_sts=%x\n", exp_sts);
		run_err_clr_seq = true;
	}

	if (run_err_clr_seq) {
		ret = pmi8998_fg_iacs_clear_sequence(chip);
		if (!ret)
			return -EAGAIN;
	}

	return 0;
}

static irqreturn_t pmi8998_fg_handle_soc_delta(int irq, void *data)
{
	struct pmi8998_fg_chip *chip = data;

	/* Signal change in state of charge */
	power_supply_changed(chip->batt_psy);
	dev_dbg(chip->dev, "SOC changed");

	return IRQ_HANDLED;
}

static void pmi8998_fg_status_changed_worker(struct work_struct *work)
{
	struct pmi8998_fg_chip *chip = container_of(work, struct pmi8998_fg_chip,
						    status_changed_work.work);

	power_supply_changed(chip->batt_psy);
}

static int pmi8998_fg_notifier_call(struct notifier_block *nb, unsigned long val, void *v)
{
	struct pmi8998_fg_chip *chip = container_of(nb, struct pmi8998_fg_chip, nb);
	struct power_supply *psy = v;
	union power_supply_propval propval;
	int ret;

	if (psy == chip->chg_psy) {
		ret = power_supply_get_property(psy,
						POWER_SUPPLY_PROP_STATUS, &propval);
		if (ret)
			chip->status = POWER_SUPPLY_STATUS_UNKNOWN;

		chip->status = propval.intval;

		power_supply_changed(chip->batt_psy);

		if (chip->status == POWER_SUPPLY_STATUS_UNKNOWN) {
			/*
			 * REVISIT: Find better solution or remove current-based
			 * status checking once checking is properly implemented
			 * in charger drivers

			 * Sometimes it take a while for current to stabilize,
			 * so signal property change again later to make sure
			 * current-based status is properly detected.
			 */
			cancel_delayed_work_sync(&chip->status_changed_work);
			schedule_delayed_work(&chip->status_changed_work,
					      msecs_to_jiffies(1000));
		}
	}

	return NOTIFY_OK;
}

static int pmi8998_fg_probe(struct platform_device *pdev)
{
	struct power_supply_config supply_config = {};
	struct pmi8998_fg_chip *chip;
	const __be32 *prop_addr;
	int irq;
	u8 dma_status;
	bool error_present;
	int ret;

	chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	mutex_init(&chip->sram_lock);
	chip->charge_full_design_uah = DEFAULT_CHARGE_FULL_DESIGN_UAH;

	chip->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!chip->regmap) {
		dev_err(chip->dev, "Failed to locate the regmap\n");
		return -ENODEV;
	}

	/* Get base address */
	prop_addr = of_get_address(pdev->dev.of_node, 0, NULL, NULL);
	if (!prop_addr) {
		dev_err(chip->dev, "Failed to read SOC base address from dt\n");
		return -EINVAL;
	}
	chip->base = be32_to_cpu(*prop_addr);

	/*
	 * Change the FG_MEM_INT interrupt to track IACS_READY
	 * condition instead of end-of-transaction. This makes sure
	 * that the next transaction starts only after the hw is ready.
	 * IACS_INTR_SRC_SLCT is BIT(3)
	 */
	ret = pmi8998_fg_masked_write(chip, MEM_INTF_IMA_CFG, BIT(3), BIT(3));
	if (ret) {
		dev_err(chip->dev,
			"Failed to configure interrupt sourete: %d\n", ret);
		return ret;
	}

	ret = pmi8998_fg_clear_ima(chip, true);
	if (ret && ret != -EAGAIN) {
		dev_err(chip->dev, "Failed to clear IMA exception: %d\n", ret);
		return ret;
	}

	/* Check and clear DMA errors */
	ret = pmi8998_fg_read(chip, &dma_status, MEM_IF_DMA_STS, 1);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to read dma_status: %d\n", ret);
		return ret;
	}

	error_present = dma_status & (BIT(1) | BIT(2));
	ret = pmi8998_fg_masked_write(chip, MEM_IF_DMA_CTL, BIT(0),
				      error_present ? BIT(0) : 0);
	if (ret < 0) {
		dev_err(chip->dev, "Failed to write dma_ctl: %d\n", ret);
		return ret;
	}

	supply_config.drv_data = chip;
	supply_config.fwnode = dev_fwnode(&pdev->dev);

	chip->batt_psy = devm_power_supply_register(chip->dev,
						    &batt_psy_desc, &supply_config);
	if (IS_ERR(chip->batt_psy)) {
		if (PTR_ERR(chip->batt_psy) != -EPROBE_DEFER)
			dev_err(&pdev->dev, "Failed to register battery\n");
		return PTR_ERR(chip->batt_psy);
	}

	ret = pmi8998_fg_set_temp_thresholds(chip);
	if (ret)
		return ret;

	{
		struct power_supply_battery_info *info;

		if (!power_supply_get_battery_info(chip->batt_psy, &info)) {
			if (info->charge_full_design_uah > 0)
				chip->charge_full_design_uah = info->charge_full_design_uah;
			power_supply_put_battery_info(chip->batt_psy, info);
		}
	}

	platform_set_drvdata(pdev, chip);

	/* Get soc-delta IRQ */
	irq = of_irq_get_byname(pdev->dev.of_node, "soc-delta");
	if (irq < 0) {
		dev_err(&pdev->dev, "Failed to get irq soc-delta byname: %d\n",
			irq);
		return irq;
	}

	ret = devm_request_threaded_irq(chip->dev, irq, NULL,
					pmi8998_fg_handle_soc_delta,
					IRQF_ONESHOT, "soc-delta", chip);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to request soc-delta IRQ: %d\n", ret);
		return ret;
	}

	/* Optional: Get charger power supply for status checking */
	chip->chg_psy = power_supply_get_by_reference(of_fwnode_handle(chip->dev->of_node),
						      "power-supplies");
	if (IS_ERR(chip->chg_psy)) {
		ret = PTR_ERR(chip->chg_psy);
		dev_warn(chip->dev, "Failed to get charger supply: %d\n", ret);
		chip->chg_psy = NULL;
	}

	if (chip->chg_psy) {
		INIT_DELAYED_WORK(&chip->status_changed_work,
				  pmi8998_fg_status_changed_worker);

		chip->nb.notifier_call = pmi8998_fg_notifier_call;
		ret = power_supply_reg_notifier(&chip->nb);
		if (ret) {
			dev_err(chip->dev,
				"Failed to register notifier: %d\n", ret);
			return ret;
		}
	}

	return 0;
}

static const struct of_device_id fg_match_id_table[] = {
	{ .compatible = "qcom,pmi8998-fg" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, fg_match_id_table);

static struct platform_driver pmi8998_fg_driver = {
	.probe = pmi8998_fg_probe,
	.driver = {
		.name = "pmi8998-fg",
		.of_match_table = fg_match_id_table,
	},
};

module_platform_driver(pmi8998_fg_driver);

MODULE_AUTHOR("Casey Connolly <casey@connolly.tech>");
MODULE_AUTHOR("Joel Selvaraj <jo@jsfamily.in>");
MODULE_AUTHOR("Yassine Oudjana <y.oudjana@protonmail.com>");
MODULE_DESCRIPTION("Qualcomm PMI8998 Fuel Gauge Driver");
MODULE_LICENSE("GPL");
