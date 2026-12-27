// SPDX-License-Identifier: GPL-2.0-only
/*
 * Summit Microelectronics SMB328AET Switching Battery Charger Driver
 *
 */

#include <linux/alarmtimer.h>
#include <linux/delay.h>
#include <linux/extcon.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

#define SMB328_NAME				"smb328-charger"

/* Configuration registers (volatile writes require CMD_A_ALLOW_WRITE) */
#define SMB328_REG_CHARGE_CURRENT		0x00
#define SMB328_REG_INPUT_CURRENT_LIMIT		0x01
#define SMB328_REG_FLOAT_VOLTAGE		0x02
#define SMB328_REG_FUNCTION_CONTROL_A		0x03
#define SMB328_REG_FUNCTION_CONTROL_B		0x04
#define SMB328_REG_FUNCTION_CONTROL_C		0x05
#define SMB328_REG_OTG_POWER_AND_LDO		0x06
#define SMB328_REG_VARIOUS_FUNCTIONS		0x07
#define SMB328_REG_OTHER_CONFIG			0x08
#define SMB328_REG_IRQ_SIGNAL_SEL		0x09

/* Command and status registers */
#define SMB328_REG_IRQ_CLEAR			0x30
#define SMB328_REG_COMMAND			0x31
#define SMB328_REG_INT_STATUS_A			0x32
#define SMB328_REG_CHG_STATUS_A			0x33
#define SMB328_REG_INT_STATUS_B			0x34
#define SMB328_REG_CHG_STATUS_B			0x35
#define SMB328_REG_CHG_STATUS_C			0x36
#define SMB328_REG_INT_STATUS_C			0x37
#define SMB328_REG_CHG_STATUS_D			0x38
#define SMB328_REG_AICL_STATUS			0x39
#define SMB328_MAX_REGISTER			0x39

/* 0x00: CHARGE_CURRENT */
#define SMB328_FCC_MASK				GENMASK(7, 5)
#define SMB328_FCC_SHIFT			5
#define SMB328_TC_MASK				GENMASK(2, 0)
#define SMB328_TC_SHIFT				0

/* 0x01: INPUT_CURRENT_LIMIT */
#define SMB328_INLIM_MASK			GENMASK(7, 5)
#define SMB328_INLIM_SHIFT			5
#define SMB328_AICL_DISABLE			BIT(2)
#define SMB328_AICL_VTH_MASK			GENMASK(1, 0)

/* 0x02: FLOAT_VOLTAGE */
#define SMB328_FLOAT_VOLT_MASK			GENMASK(6, 1)
#define SMB328_FLOAT_VOLT_SHIFT			1

/* 0x03 / 0x04 / 0x05: FUNCTION_CONTROL */
#define SMB328_FUNC_A_DEFAULT			0xda
#define SMB328_FUNC_B_IRQ_EN			0x6d
#define SMB328_FUNC_B_IRQ_DIS			0x6e
#define SMB328_FUNC_C_I2C_EN			0x00

/* 0x06: OTG_POWER_AND_LDO */
#define SMB328_OTG_ENABLE			BIT(5)

/* 0x07: VARIOUS_FUNCTIONS */
#define SMB328_STAT_TERM_MASK			GENMASK(7, 5)
#define SMB328_STAT_TERM_SHIFT			5

/* 0x09: IRQ_SIGNAL_SEL */
#define SMB328_IRQ_SIGNAL_EN			BIT(0)

/* 0x31: COMMAND */
#define SMB328_CMD_ALLOW_WRITE			BIT(7)
#define SMB328_CMD_CHARGE_DISABLE		BIT(4)
#define SMB328_CMD_USB_MODE_MASK		GENMASK(3, 2)
#define SMB328_CMD_USB_MODE_USB			(0x2 << 2)
#define SMB328_CMD_USB_MODE_AC			(0x3 << 2)

/* 0x35: CHG_STATUS_B */
#define SMB328_STAT_B_BATT_MISSING		BIT(0)

/* 0x36: CHG_STATUS_C */
#define SMB328_STAT_C_CHG_ENABLED		BIT(0)
#define SMB328_STAT_C_CHG_PHASE_MASK		GENMASK(2, 1)
#define SMB328_STAT_C_HOLDOFF_MASK		GENMASK(5, 4)
#define SMB328_STAT_C_TERM_MASK			GENMASK(7, 6)

/* 0x37: INT_STATUS_C */
#define SMB328_INT_C_OVP_MASK			(BIT(1) | BIT(2))
#define SMB328_INT_C_WATCHDOG			BIT(7)
#define SMB328_INT_C_BATT_MISSING		BIT(4)

/* Hardware safety bounds */
#define SMB328_FLOAT_MIN_UV			3500000
#define SMB328_FLOAT_MAX_UV			4330000
#define SMB328_TERM_DEFAULT_UA			200000
#define SMB328_SDP_INPUT_UA			500000
#define SMB328_SDP_FAST_UA			500000
#define SMB328_DCP_INPUT_UA			1000000
#define SMB328_DCP_FAST_UA			1550000

/* Battery temperature limits, in units of 0.1 degrees Celsius */
#define SMB328_TEMP_MIN_DECI_C			0
#define SMB328_TEMP_MAX_DECI_C			450
#define SMB328_TEMP_MIN_HYST_DECI_C		30
#define SMB328_TEMP_MAX_HYST_DECI_C		50
/* Charge slowly below the first, and only to a lower voltage from the second */
#define SMB328_TEMP_COOL_DECI_C			100
#define SMB328_TEMP_WARM_DECI_C			450
#define SMB328_TEMP_ZONE_HYST_DECI_C		20
#define SMB328_COOL_FAST_UA			500000
#define SMB328_WARM_FLOAT_UV			4100000
#define SMB328_TEMP_POLL_MS			60000
/* Time to get from the alarm to the check, including the resume */
#define SMB328_TEMP_WAKE_MS			5000

enum smb328_cable_state {
	SMB328_CABLE_NONE = 0,
	SMB328_CABLE_USB_SDP,
	SMB328_CABLE_USB_DCP,
};

struct smb328_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct power_supply_battery_info *bat_info;
	struct regulator_dev *otg_rdev;
	struct gpio_desc *chg_en_gpio;
	struct extcon_dev *edev;
	struct notifier_block edev_nb;
	struct work_struct extcon_work;
	struct work_struct temp_work;
	struct alarm temp_alarm;
	struct mutex lock;

	enum smb328_cable_state cable;
	bool otg_enabled;
	/* Decides whether and how to charge */
	int temp_health;
	int temp_min_deci_c;
	int temp_max_deci_c;
	bool config_failed;

	u32 float_voltage_uv;
	u32 term_current_ua;
	u32 max_fast_current_ua;
	u32 input_current_ua;
	u32 fast_current_ua;
};

static bool smb328_volatile_reg(struct device *dev, unsigned int reg)
{
	return reg >= SMB328_REG_IRQ_CLEAR;
}

static bool smb328_readable_reg(struct device *dev, unsigned int reg)
{
	return reg <= SMB328_REG_IRQ_SIGNAL_SEL ||
	       (reg >= SMB328_REG_IRQ_CLEAR && reg <= SMB328_MAX_REGISTER);
}

static const struct regmap_config smb328_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SMB328_MAX_REGISTER,
	.volatile_reg = smb328_volatile_reg,
	.readable_reg = smb328_readable_reg,
	.cache_type = REGCACHE_NONE,
};

static int smb328_set_writable(struct smb328_charger *chg, bool writable)
{
	unsigned int val = writable ? SMB328_CMD_ALLOW_WRITE : 0;

	return regmap_update_bits(chg->regmap, SMB328_REG_COMMAND,
				  SMB328_CMD_ALLOW_WRITE, val);
}

static int smb328_write_verify(struct smb328_charger *chg, unsigned int reg,
			       unsigned int mask, unsigned int val)
{
	unsigned int readback;
	int ret;

	ret = regmap_update_bits(chg->regmap, reg, mask, val);
	if (ret)
		return ret;

	ret = regmap_read(chg->regmap, reg, &readback);
	if (ret)
		return ret;

	if ((readback & mask) != (val & mask)) {
		dev_err(chg->dev,
			"reg 0x%02x readback mismatch: got 0x%02x, expected 0x%02x\n",
			reg, readback & mask, val & mask);
		return -EIO;
	}

	return 0;
}

static void smb328_set_gpio_enable(struct smb328_charger *chg, bool enable)
{
	if (chg->chg_en_gpio)
		gpiod_set_value_cansleep(chg->chg_en_gpio, enable ? 1 : 0);
}

static int smb328_disable_charging_locked(struct smb328_charger *chg)
{
	int ret;

	smb328_set_gpio_enable(chg, false);

	ret = regmap_update_bits(chg->regmap, SMB328_REG_COMMAND,
				 SMB328_CMD_CHARGE_DISABLE,
				 SMB328_CMD_CHARGE_DISABLE);
	return ret;
}

static u8 smb328_encode_current_step(u32 ua)
{
	u32 ma = ua / 1000;

	if (ma < 500)
		return 0x0;
	if (ma > 1200)
		return 0x7;

	return (ma - 500) / 100;
}

static u8 smb328_encode_term_step(u32 ua)
{
	u32 ma = ua / 1000;

	if (ma < 25)
		return 0x0;
	if (ma > 200)
		return 0x7;

	return (ma - 25) / 25;
}

static u8 smb328_encode_float_voltage(u32 uv)
{
	u32 clamped = clamp_t(u32, uv, SMB328_FLOAT_MIN_UV, SMB328_FLOAT_MAX_UV);
	u32 mv = clamped / 1000;

	return ((mv - 3500) / 20) + 2;
}

static bool smb328_temp_allows_charging(struct smb328_charger *chg)
{
	return chg->temp_health == POWER_SUPPLY_HEALTH_GOOD ||
	       chg->temp_health == POWER_SUPPLY_HEALTH_COOL ||
	       chg->temp_health == POWER_SUPPLY_HEALTH_WARM;
}

static u32 smb328_float_voltage(struct smb328_charger *chg)
{
	if (chg->temp_health == POWER_SUPPLY_HEALTH_WARM)
		return min(chg->float_voltage_uv, SMB328_WARM_FLOAT_UV);

	return chg->float_voltage_uv;
}

static u32 smb328_fast_current(struct smb328_charger *chg)
{
	u32 ua = min(chg->fast_current_ua, chg->max_fast_current_ua);

	if (chg->temp_health == POWER_SUPPLY_HEALTH_COOL)
		return min(ua, SMB328_COOL_FAST_UA);

	return ua;
}

static int smb328_configure_charger_locked(struct smb328_charger *chg)
{
	u8 float_code, term_code, inlim_code, fast_code, usb_mode;
	int ret;

	ret = smb328_set_writable(chg, true);
	if (ret)
		return ret;

	/* Never enable charging while OTG boost is active or cable is absent */
	if (chg->otg_enabled || chg->cable == SMB328_CABLE_NONE ||
	    !smb328_temp_allows_charging(chg)) {
		ret = smb328_disable_charging_locked(chg);
		goto out_lock;
	}

	/* Ensure OTG boost is off before enabling charging */
	ret = smb328_write_verify(chg, SMB328_REG_OTG_POWER_AND_LDO,
				  SMB328_OTG_ENABLE, 0);
	if (ret)
		goto out_disable;

	ret = smb328_write_verify(chg, SMB328_REG_FUNCTION_CONTROL_C,
				  0xff, SMB328_FUNC_C_I2C_EN);
	if (ret)
		goto out_disable;

	ret = smb328_write_verify(chg, SMB328_REG_FUNCTION_CONTROL_A,
				  0xff, SMB328_FUNC_A_DEFAULT);
	if (ret)
		goto out_disable;

	/* Program float voltage (hard-clamped <= 4.33 V) */
	float_code = smb328_encode_float_voltage(smb328_float_voltage(chg));
	ret = smb328_write_verify(chg, SMB328_REG_FLOAT_VOLTAGE,
				  SMB328_FLOAT_VOLT_MASK,
				  float_code << SMB328_FLOAT_VOLT_SHIFT);
	if (ret)
		goto out_disable;

	/* Program termination current and STAT assertion threshold */
	term_code = smb328_encode_term_step(chg->term_current_ua);
	ret = smb328_write_verify(chg, SMB328_REG_CHARGE_CURRENT,
				  SMB328_TC_MASK,
				  term_code << SMB328_TC_SHIFT);
	if (ret)
		goto out_disable;

	ret = smb328_write_verify(chg, SMB328_REG_VARIOUS_FUNCTIONS,
				  SMB328_STAT_TERM_MASK,
				  term_code << SMB328_STAT_TERM_SHIFT);
	if (ret)
		goto out_disable;

	/* Program input current limit and enable AICL at 4.25 V */
	inlim_code = smb328_encode_current_step(chg->input_current_ua);
	ret = smb328_write_verify(chg, SMB328_REG_INPUT_CURRENT_LIMIT,
				  SMB328_INLIM_MASK | SMB328_AICL_DISABLE |
				  SMB328_AICL_VTH_MASK,
				  inlim_code << SMB328_INLIM_SHIFT);
	if (ret)
		goto out_disable;

	/* Program fast charge current */
	fast_code = smb328_encode_current_step(smb328_fast_current(chg));
	ret = smb328_write_verify(chg, SMB328_REG_CHARGE_CURRENT,
				  SMB328_FCC_MASK,
				  fast_code << SMB328_FCC_SHIFT);
	if (ret)
		goto out_disable;

	/* Select USB/AC mode and enable charging */
	usb_mode = (chg->cable == SMB328_CABLE_USB_DCP) ?
		   SMB328_CMD_USB_MODE_AC : SMB328_CMD_USB_MODE_USB;
	ret = regmap_update_bits(chg->regmap, SMB328_REG_COMMAND,
				 SMB328_CMD_USB_MODE_MASK |
				 SMB328_CMD_CHARGE_DISABLE,
				 usb_mode);
	if (ret)
		goto out_disable;

	smb328_set_gpio_enable(chg, true);
	goto out_lock;

out_disable:
	smb328_disable_charging_locked(chg);
out_lock:
	smb328_set_writable(chg, false);
	return ret;
}

static int smb328_battery_temp(struct power_supply *psy, void *data)
{
	union power_supply_propval *val = data;
	size_t i;
	int ret;

	for (i = 0; i < psy->num_supplies; i++) {
		if (strcmp(psy->supplied_from[i], SMB328_NAME))
			continue;
		ret = power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP,
						val);
		if (!ret)
			return 1;
		/* There is a sensor, but it cannot be read */
		if (ret == -ENODATA)
			return ret;
	}

	return 0;
}

static int smb328_temp_to_health(struct smb328_charger *chg, int temp)
{
	int min = chg->temp_min_deci_c;
	int max = chg->temp_max_deci_c;
	int cool = SMB328_TEMP_COOL_DECI_C;
	int warm = SMB328_TEMP_WARM_DECI_C;

	/* Do not go back right after the temperature has crossed a limit */
	switch (chg->temp_health) {
	case POWER_SUPPLY_HEALTH_COLD:
		min += SMB328_TEMP_MIN_HYST_DECI_C - 1;
		fallthrough;
	case POWER_SUPPLY_HEALTH_COOL:
		cool += SMB328_TEMP_ZONE_HYST_DECI_C;
		break;
	case POWER_SUPPLY_HEALTH_OVERHEAT:
		max -= SMB328_TEMP_MAX_HYST_DECI_C - 1;
		fallthrough;
	case POWER_SUPPLY_HEALTH_WARM:
		warm -= SMB328_TEMP_ZONE_HYST_DECI_C;
		break;
	}

	if (temp >= max)
		return POWER_SUPPLY_HEALTH_OVERHEAT;
	if (temp <= min)
		return POWER_SUPPLY_HEALTH_COLD;
	if (temp >= warm)
		return POWER_SUPPLY_HEALTH_WARM;
	if (temp < cool)
		return POWER_SUPPLY_HEALTH_COOL;

	return POWER_SUPPLY_HEALTH_GOOD;
}

/* Returns true if the charger has to be configured again */
static bool smb328_check_temp(struct smb328_charger *chg)
{
	union power_supply_propval val;
	int health, ret;

	/* Not under the lock, as this calls into the driver of the battery */
	ret = power_supply_for_each_psy(&val, smb328_battery_temp);
	if (ret <= 0 && ret != -ENODATA)
		return false;

	guard(mutex)(&chg->lock);

	if (ret > 0)
		health = smb328_temp_to_health(chg, val.intval);
	else
		health = POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	if (health == chg->temp_health)
		return false;

	chg->temp_health = health;
	if (ret > 0)
		dev_info(chg->dev, "battery at %d dC, charging %s\n", val.intval,
			 health == POWER_SUPPLY_HEALTH_COOL ? "slowly" :
			 health == POWER_SUPPLY_HEALTH_WARM ? "to a lower voltage" :
			 health == POWER_SUPPLY_HEALTH_GOOD ? "allowed" : "stopped");
	else
		dev_warn(chg->dev, "battery temperature unknown, charging stopped\n");

	return true;
}

/* The battery also has to be checked while the system is asleep */
static void smb328_start_alarm_locked(struct smb328_charger *chg)
{
	if (chg->cable != SMB328_CABLE_NONE)
		alarm_start_timer(&chg->temp_alarm,
				  ms_to_ktime(SMB328_TEMP_POLL_MS), true);
	else
		alarm_cancel(&chg->temp_alarm);
}

static void smb328_temp_alarm(struct alarm *alarm, ktime_t now)
{
	struct smb328_charger *chg =
		container_of(alarm, struct smb328_charger, temp_alarm);

	pm_wakeup_event(chg->dev, SMB328_TEMP_WAKE_MS);
	queue_work(system_freezable_wq, &chg->temp_work);
}

static void smb328_temp_work(struct work_struct *work)
{
	struct smb328_charger *chg =
		container_of(work, struct smb328_charger, temp_work);
	bool changed;

	changed = smb328_check_temp(chg);

	mutex_lock(&chg->lock);
	/* It may have finished at the lower voltage, so start from the beginning */
	if (changed && !smb328_set_writable(chg, true))
		smb328_disable_charging_locked(chg);
	/* Try again if the charger did not respond, or it may still be on */
	if (changed || chg->config_failed)
		chg->config_failed = smb328_configure_charger_locked(chg) < 0;
	smb328_start_alarm_locked(chg);
	mutex_unlock(&chg->lock);

	if (changed)
		power_supply_changed(chg->psy);

	pm_relax(chg->dev);
}

static void smb328_update_cable_state(struct smb328_charger *chg)
{
	enum smb328_cable_state next = SMB328_CABLE_NONE;
	u32 input_ua = 0;
	u32 fast_ua = 0;

	if (chg->edev) {
		if (extcon_get_state(chg->edev, EXTCON_CHG_USB_DCP) > 0 ||
		    extcon_get_state(chg->edev, EXTCON_CHG_USB_CDP) > 0) {
			next = SMB328_CABLE_USB_DCP;
			input_ua = SMB328_DCP_INPUT_UA;
			fast_ua = SMB328_DCP_FAST_UA;
		} else if (extcon_get_state(chg->edev, EXTCON_CHG_USB_SDP) > 0 ||
			   extcon_get_state(chg->edev, EXTCON_USB) > 0) {
			next = SMB328_CABLE_USB_SDP;
			input_ua = SMB328_SDP_INPUT_UA;
			fast_ua = SMB328_SDP_FAST_UA;
		}
	}

	/* It was not checked while there was no cable */
	if (next != SMB328_CABLE_NONE)
		smb328_check_temp(chg);

	mutex_lock(&chg->lock);
	chg->cable = next;
	chg->input_current_ua = input_ua;
	chg->fast_current_ua = fast_ua;
	chg->config_failed = smb328_configure_charger_locked(chg) < 0;
	smb328_start_alarm_locked(chg);
	mutex_unlock(&chg->lock);

	if (chg->psy)
		power_supply_changed(chg->psy);
}

static void smb328_extcon_work(struct work_struct *work)
{
	struct smb328_charger *chg =
		container_of(work, struct smb328_charger, extcon_work);

	smb328_update_cable_state(chg);
}

static int smb328_extcon_notifier(struct notifier_block *nb,
				  unsigned long event, void *ptr)
{
	struct smb328_charger *chg =
		container_of(nb, struct smb328_charger, edev_nb);

	schedule_work(&chg->extcon_work);
	return NOTIFY_DONE;
}

static int smb328_otg_vbus_enable(struct regulator_dev *rdev)
{
	struct smb328_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	ret = smb328_set_writable(chg, true);
	if (ret)
		goto out_unlock;

	/* Strictly disable charging before enabling 5V OTG boost */
	ret = smb328_disable_charging_locked(chg);
	if (ret)
		goto out_lock;

	ret = smb328_write_verify(chg, SMB328_REG_OTG_POWER_AND_LDO,
				  SMB328_OTG_ENABLE, SMB328_OTG_ENABLE);
	if (!ret)
		chg->otg_enabled = true;

out_lock:
	smb328_set_writable(chg, false);
out_unlock:
	mutex_unlock(&chg->lock);
	if (!ret && chg->psy)
		power_supply_changed(chg->psy);
	return ret;
}

static int smb328_otg_vbus_disable(struct regulator_dev *rdev)
{
	struct smb328_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	mutex_lock(&chg->lock);
	ret = smb328_set_writable(chg, true);
	if (ret)
		goto out_unlock;

	ret = smb328_write_verify(chg, SMB328_REG_OTG_POWER_AND_LDO,
				  SMB328_OTG_ENABLE, 0);
	if (!ret)
		chg->otg_enabled = false;

	smb328_set_writable(chg, false);

	/* Restore charging if a charger cable is currently attached */
	if (!ret && chg->cable != SMB328_CABLE_NONE)
		smb328_configure_charger_locked(chg);

out_unlock:
	mutex_unlock(&chg->lock);
	if (!ret && chg->psy)
		power_supply_changed(chg->psy);
	return ret;
}

static int smb328_otg_vbus_is_enabled(struct regulator_dev *rdev)
{
	struct smb328_charger *chg = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret;

	ret = regmap_read(chg->regmap, SMB328_REG_OTG_POWER_AND_LDO, &val);
	if (ret)
		return ret;

	return !!(val & SMB328_OTG_ENABLE);
}

static const struct regulator_ops smb328_otg_vbus_ops = {
	.is_enabled = smb328_otg_vbus_is_enabled,
	.enable = smb328_otg_vbus_enable,
	.disable = smb328_otg_vbus_disable,
};

static const struct regulator_desc smb328_otg_vbus_desc = {
	.name = "smb328-otg-vbus",
	.of_match = of_match_ptr("usb-otg-vbus"),
	.regulators_node = of_match_ptr("regulators"),
	.ops = &smb328_otg_vbus_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static int smb328_get_status(struct smb328_charger *chg, int *status)
{
	unsigned int stat_c;
	int ret;

	if (chg->cable == SMB328_CABLE_NONE || chg->otg_enabled) {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
		return 0;
	}

	if (!smb328_temp_allows_charging(chg)) {
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		return 0;
	}

	ret = regmap_read(chg->regmap, SMB328_REG_CHG_STATUS_C, &stat_c);
	if (ret)
		return ret;

	if (stat_c & SMB328_STAT_C_TERM_MASK) {
		/* The battery is not full at the lower voltage */
		*status = chg->temp_health == POWER_SUPPLY_HEALTH_WARM ?
			  POWER_SUPPLY_STATUS_NOT_CHARGING :
			  POWER_SUPPLY_STATUS_FULL;
	} else if (stat_c & SMB328_STAT_C_CHG_ENABLED) {
		if ((stat_c & SMB328_STAT_C_HOLDOFF_MASK) ||
		    !(stat_c & SMB328_STAT_C_CHG_PHASE_MASK))
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			*status = POWER_SUPPLY_STATUS_CHARGING;
	} else {
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	}

	return 0;
}

static int smb328_get_health(struct smb328_charger *chg, int *health)
{
	unsigned int int_c;
	int ret;

	ret = regmap_read(chg->regmap, SMB328_REG_INT_STATUS_C, &int_c);
	if (ret)
		return ret;

	if (int_c & SMB328_INT_C_OVP_MASK) {
		*health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	} else if (int_c & SMB328_INT_C_WATCHDOG) {
		*health = POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE;
		regmap_write(chg->regmap, SMB328_REG_IRQ_CLEAR, 0xff);
		mutex_lock(&chg->lock);
		smb328_configure_charger_locked(chg);
		mutex_unlock(&chg->lock);
	} else {
		*health = chg->cable == SMB328_CABLE_NONE ?
			  POWER_SUPPLY_HEALTH_GOOD : chg->temp_health;
	}

	return 0;
}

static int smb328_get_property(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct smb328_charger *chg = power_supply_get_drvdata(psy);
	unsigned int regval;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = (chg->cable != SMB328_CABLE_NONE &&
			       !chg->otg_enabled) ? 1 : 0;
		return 0;

	case POWER_SUPPLY_PROP_STATUS:
		return smb328_get_status(chg, &val->intval);

	case POWER_SUPPLY_PROP_HEALTH:
		return smb328_get_health(chg, &val->intval);

	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = smb328_get_status(chg, &val->intval);
		if (ret)
			return ret;
		if (val->intval == POWER_SUPPLY_STATUS_CHARGING)
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
		else
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;

	case POWER_SUPPLY_PROP_PRESENT:
		ret = regmap_read(chg->regmap, SMB328_REG_CHG_STATUS_B, &regval);
		if (ret)
			return ret;
		val->intval = !(regval & SMB328_STAT_B_BATT_MISSING);
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		if (chg->cable == SMB328_CABLE_NONE || chg->otg_enabled) {
			val->intval = 0;
			return 0;
		}
		ret = regmap_read(chg->regmap, SMB328_REG_CHARGE_CURRENT, &regval);
		if (ret)
			return ret;
		val->intval = (500 + ((regval & SMB328_FCC_MASK) >>
				      SMB328_FCC_SHIFT) * 100) * 1000;
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = chg->max_fast_current_ua;
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		val->intval = smb328_float_voltage(chg);
		return 0;

	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = chg->float_voltage_uv;
		return 0;

	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		if (chg->cable == SMB328_CABLE_NONE || chg->otg_enabled) {
			val->intval = 0;
			return 0;
		}
		ret = regmap_read(chg->regmap, SMB328_REG_INPUT_CURRENT_LIMIT,
				  &regval);
		if (ret)
			return ret;
		val->intval = (500 + ((regval & SMB328_INLIM_MASK) >>
				      SMB328_INLIM_SHIFT) * 100) * 1000;
		return 0;

	default:
		return -EINVAL;
	}
}

static enum power_supply_property smb328_properties[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static const struct power_supply_desc smb328_psy_desc = {
	.name = SMB328_NAME,
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = smb328_properties,
	.num_properties = ARRAY_SIZE(smb328_properties),
	.get_property = smb328_get_property,
};

static irqreturn_t smb328_irq_handler(int irq, void *data)
{
	struct smb328_charger *chg = data;
	unsigned int int_c = 0;

	regmap_read(chg->regmap, SMB328_REG_INT_STATUS_C, &int_c);
	if (int_c & SMB328_INT_C_WATCHDOG) {
		mutex_lock(&chg->lock);
		smb328_configure_charger_locked(chg);
		mutex_unlock(&chg->lock);
	}

	regmap_write(chg->regmap, SMB328_REG_IRQ_CLEAR, 0xff);
	power_supply_changed(chg->psy);

	return IRQ_HANDLED;
}

static int smb328_hw_init(struct smb328_charger *chg)
{
	int ret;

	ret = smb328_set_writable(chg, true);
	if (ret)
		return ret;

	/* Disable OTG boost and charging cleanly at probe */
	ret = smb328_write_verify(chg, SMB328_REG_OTG_POWER_AND_LDO,
				  SMB328_OTG_ENABLE, 0);
	if (ret)
		goto out_lock;

	ret = smb328_write_verify(chg, SMB328_REG_FUNCTION_CONTROL_B,
				  0xff, SMB328_FUNC_B_IRQ_EN);
	if (ret)
		goto out_lock;

	ret = smb328_write_verify(chg, SMB328_REG_IRQ_SIGNAL_SEL,
				  SMB328_IRQ_SIGNAL_EN, SMB328_IRQ_SIGNAL_EN);
	if (ret)
		goto out_lock;

	regmap_write(chg->regmap, SMB328_REG_IRQ_CLEAR, 0xff);

out_lock:
	smb328_set_writable(chg, false);
	return ret;
}

static void smb328_stop(void *data)
{
	struct smb328_charger *chg = data;

	/* The work starts the alarm, and the alarm queues the work */
	disable_work_sync(&chg->extcon_work);
	disable_work_sync(&chg->temp_work);
	alarm_cancel(&chg->temp_alarm);
}

static int smb328_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = {};
	struct regulator_config rdev_cfg = {};
	struct smb328_charger *chg;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	mutex_init(&chg->lock);
	i2c_set_clientdata(client, chg);

	INIT_WORK(&chg->extcon_work, smb328_extcon_work);
	INIT_WORK(&chg->temp_work, smb328_temp_work);
	alarm_init(&chg->temp_alarm, ALARM_BOOTTIME, smb328_temp_alarm);
	chg->temp_health = POWER_SUPPLY_HEALTH_GOOD;
	chg->temp_min_deci_c = SMB328_TEMP_MIN_DECI_C;
	chg->temp_max_deci_c = SMB328_TEMP_MAX_DECI_C;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	chg->regmap = devm_regmap_init_i2c(client, &smb328_regmap_config);
	if (IS_ERR(chg->regmap))
		return PTR_ERR(chg->regmap);

	chg->chg_en_gpio = devm_gpiod_get_optional(dev, "charge-enable",
						   GPIOD_OUT_LOW);
	if (IS_ERR(chg->chg_en_gpio))
		return dev_err_probe(dev, PTR_ERR(chg->chg_en_gpio),
				     "failed to get charge-enable gpio\n");

	if (device_property_present(dev, "extcon")) {
		chg->edev = extcon_get_edev_by_phandle(dev, 0);
		if (IS_ERR(chg->edev))
			return dev_err_probe(dev, PTR_ERR(chg->edev),
					     "failed to get extcon\n");
	}

	ret = smb328_hw_init(chg);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize SMB328\n");

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &smb328_psy_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register power supply\n");

	ret = devm_add_action_or_reset(dev, smb328_stop, chg);
	if (ret)
		return ret;

	chg->float_voltage_uv = SMB328_FLOAT_MAX_UV;
	chg->term_current_ua = SMB328_TERM_DEFAULT_UA;
	chg->max_fast_current_ua = SMB328_DCP_FAST_UA;

	if (!power_supply_get_battery_info(chg->psy, &chg->bat_info)) {
		if (chg->bat_info->constant_charge_voltage_max_uv > 0)
			chg->float_voltage_uv = clamp_t(u32,
				chg->bat_info->constant_charge_voltage_max_uv,
				SMB328_FLOAT_MIN_UV, SMB328_FLOAT_MAX_UV);
		if (chg->bat_info->charge_term_current_ua > 0)
			chg->term_current_ua =
				chg->bat_info->charge_term_current_ua;
		if (chg->bat_info->constant_charge_current_max_ua > 0)
			chg->max_fast_current_ua =
				chg->bat_info->constant_charge_current_max_ua;
		if (chg->bat_info->temp_alert_min != INT_MIN)
			chg->temp_min_deci_c =
				chg->bat_info->temp_alert_min * 10;
		if (chg->bat_info->temp_alert_max != INT_MAX)
			chg->temp_max_deci_c =
				chg->bat_info->temp_alert_max * 10;
		power_supply_put_battery_info(chg->psy, chg->bat_info);
	}

	rdev_cfg.dev = dev;
	rdev_cfg.driver_data = chg;
	rdev_cfg.regmap = chg->regmap;
	chg->otg_rdev = devm_regulator_register(dev, &smb328_otg_vbus_desc,
						&rdev_cfg);
	if (IS_ERR(chg->otg_rdev))
		return dev_err_probe(dev, PTR_ERR(chg->otg_rdev),
				     "failed to register OTG VBUS regulator\n");

	if (chg->edev) {
		chg->edev_nb.notifier_call = smb328_extcon_notifier;
		ret = devm_extcon_register_notifier_all(dev, chg->edev,
							&chg->edev_nb);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register extcon notifier\n");
	}

	if (client->irq > 0) {
		ret = devm_request_threaded_irq(dev, client->irq, NULL,
						smb328_irq_handler,
						IRQF_TRIGGER_FALLING |
						IRQF_ONESHOT,
						SMB328_NAME, chg);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request irq %d\n",
					     client->irq);
	}

	smb328_update_cable_state(chg);

	dev_info(dev, "SMB328 charger probed (float=%u uV, term=%u uA)\n",
		 chg->float_voltage_uv, chg->term_current_ua);

	return 0;
}

static void smb328_shutdown(struct i2c_client *client)
{
	struct smb328_charger *chg = i2c_get_clientdata(client);

	mutex_lock(&chg->lock);
	if (!smb328_set_writable(chg, true)) {
		smb328_write_verify(chg, SMB328_REG_OTG_POWER_AND_LDO,
				    SMB328_OTG_ENABLE, 0);
		smb328_set_writable(chg, false);
	}
	mutex_unlock(&chg->lock);
}

static int smb328_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);

	if (client->irq > 0)
		enable_irq_wake(client->irq);

	return pinctrl_pm_select_sleep_state(dev);
}

static int smb328_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	int ret;

	ret = pinctrl_pm_select_default_state(dev);
	if (client->irq > 0)
		disable_irq_wake(client->irq);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(smb328_pm_ops, smb328_suspend, smb328_resume);

static const struct i2c_device_id smb328_id[] = {
	{ "smb328" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, smb328_id);

static const struct of_device_id smb328_of_match[] = {
	{ .compatible = "summit,smb328" },
	{ }
};
MODULE_DEVICE_TABLE(of, smb328_of_match);

static struct i2c_driver smb328_driver = {
	.driver = {
		.name = SMB328_NAME,
		.of_match_table = smb328_of_match,
		.pm = pm_sleep_ptr(&smb328_pm_ops),
	},
	.probe = smb328_probe,
	.shutdown = smb328_shutdown,
	.id_table = smb328_id,
};
module_i2c_driver(smb328_driver);

MODULE_DESCRIPTION("Summit Microelectronics SMB328AET Battery Charger Driver");
MODULE_LICENSE("GPL");
