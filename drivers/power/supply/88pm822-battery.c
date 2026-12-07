// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell 88PM822 GPADC-based Battery Fuel Gauge Driver
 *
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/iio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define PM822_POLL_INTERVAL_MS		30000
#define PM822_ADC_SAMPLES		4
#define PM822_NTC_BIAS_UA		31
#define PM822_TEMP_MIN_DECI_C		(-250)
#define PM822_TEMP_MAX_DECI_C		650

/*
 * Standard 10k NTC @ 25C thermistor resistance table (-25C .. +65C, 1C step),
 * scaled by 10000 (0.1 Ohm units) for 31 uA GPADC2 bias current.
 */
static const int pm822_ntc_table[] = {
	/* -25 .. -21 */
	1926293, 1831332, 1741659, 1656946, 1576891,
	/* -20 .. -11 */
	1501207, 1429795, 1362219, 1298249, 1237673,
	1180290, 1125914, 1074369, 1025491, 979128,
	/* -10 .. -1 */
	935136, 893194, 853391, 815603, 779718,
	745628, 713233, 682439, 653159, 625308,
	/* 0 .. 9 */
	598810, 573672, 549729, 526920, 505183,
	484463, 464707, 445864, 427888, 410735,
	/* 10 .. 19 */
	394361, 378705, 363758, 349483, 335847,
	322818, 310365, 298460, 287077, 276188,
	/* 20 .. 29 */
	265772, 255819, 246284, 237149, 228393,
	220000, 211953, 204236, 196834, 189733,
	/* 30 .. 39 */
	182920, 176398, 170142, 164140, 158381,
	152854, 147547, 142452, 137558, 132857,
	/* 40 .. 49 */
	128340, 123985, 119798, 115771, 111898,
	108172, 104587, 101136, 97815, 94618,
	/* 50 .. 59 */
	91539, 88576, 85721, 82972, 80322,
	77769, 75308, 72935, 70648, 68442,
	/* 60 .. 65 */
	66314, 64292, 62342, 60461, 58646,
	56895
};

struct pm822_battery {
	struct device *dev;
	struct power_supply *psy;
	struct power_supply_battery_info *bat_info;
	struct iio_channel *vbat_chan;
	struct iio_channel *temp_chan;
	struct delayed_work poll_work;
	struct mutex lock;

	int vbat_uv;
	int filtered_vbat_uv;
	int temp_deci_c;
	int capacity;
	int status;
	bool initialized;
};

static int pm822_read_avg_mv(struct iio_channel *chan, int *mv_out)
{
	int sum = 0;
	int val, ret, i;

	for (i = 0; i < PM822_ADC_SAMPLES; i++) {
		ret = iio_read_channel_processed(chan, &val);
		if (ret < 0)
			return ret;
		sum += val;
		if (i + 1 < PM822_ADC_SAMPLES)
			usleep_range(1000, 2000);
	}

	*mv_out = sum / PM822_ADC_SAMPLES;
	return 0;
}

static int pm822_ntc_mv_to_deci_c(int mv)
{
	int r_ntc = (mv * 10000) / PM822_NTC_BIAS_UA;
	int n = ARRAY_SIZE(pm822_ntc_table);
	int i, r_hi, r_lo, frac;

	if (r_ntc >= pm822_ntc_table[0])
		return PM822_TEMP_MIN_DECI_C;
	if (r_ntc <= pm822_ntc_table[n - 1])
		return PM822_TEMP_MAX_DECI_C;

	for (i = 0; i < n - 1; i++) {
		if (r_ntc <= pm822_ntc_table[i] &&
		    r_ntc >= pm822_ntc_table[i + 1]) {
			r_hi = pm822_ntc_table[i];
			r_lo = pm822_ntc_table[i + 1];
			frac = (r_hi - r_ntc) * 10 / max(1, r_hi - r_lo);
			return (-25 + i) * 10 + frac;
		}
	}

	return 250;
}

static int pm822_get_charger_status(struct pm822_battery *bat)
{
	struct power_supply *chg_psy;
	union power_supply_propval val;
	int ret;

	chg_psy = power_supply_get_by_name("smb328-charger");
	if (!chg_psy)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	ret = power_supply_get_property(chg_psy, POWER_SUPPLY_PROP_STATUS, &val);
	power_supply_put(chg_psy);
	if (ret)
		return POWER_SUPPLY_STATUS_DISCHARGING;

	return val.intval;
}

static int pm822_calc_soc(struct pm822_battery *bat, int ocv_uv, int temp_deci_c)
{
	const struct power_supply_battery_ocv_table *table;
	int table_len = 0;
	int soc;

	if (!bat->bat_info)
		return 50;

	table = power_supply_find_ocv2cap_table(bat->bat_info,
						temp_deci_c / 10, &table_len);
	if (!table || !table_len)
		return 50;

	soc = power_supply_ocv2cap_simple(table, table_len, ocv_uv);
	return clamp(soc, 0, 100);
}

static void pm822_battery_sample(struct pm822_battery *bat)
{
	int vbat_mv, temp_mv = 0;
	int next_soc, next_status, ret;

	ret = pm822_read_avg_mv(bat->vbat_chan, &vbat_mv);
	if (ret < 0)
		return;

	if (bat->temp_chan && pm822_read_avg_mv(bat->temp_chan, &temp_mv) == 0)
		bat->temp_deci_c = pm822_ntc_mv_to_deci_c(temp_mv);
	else
		bat->temp_deci_c = 250;

	next_status = pm822_get_charger_status(bat);

	mutex_lock(&bat->lock);
	bat->vbat_uv = vbat_mv * 1000;
	if (!bat->initialized) {
		bat->filtered_vbat_uv = bat->vbat_uv;
		bat->capacity = pm822_calc_soc(bat, bat->filtered_vbat_uv,
					       bat->temp_deci_c);
		bat->initialized = true;
	} else {
		/* Smooth transient load dips with 1/4 IIR filter */
		bat->filtered_vbat_uv =
			(bat->filtered_vbat_uv * 3 + bat->vbat_uv) / 4;
		next_soc = pm822_calc_soc(bat, bat->filtered_vbat_uv,
					  bat->temp_deci_c);

		if (next_status == POWER_SUPPLY_STATUS_FULL)
			bat->capacity = 100;
		else if (next_status == POWER_SUPPLY_STATUS_CHARGING)
			bat->capacity = max(bat->capacity, next_soc);
		else if (next_status == POWER_SUPPLY_STATUS_DISCHARGING)
			bat->capacity = min(bat->capacity, next_soc);
		else
			bat->capacity = next_soc;
	}
	bat->status = next_status;
	mutex_unlock(&bat->lock);
}

static void pm822_battery_poll_work(struct work_struct *work)
{
	struct pm822_battery *bat =
		container_of(to_delayed_work(work), struct pm822_battery,
			     poll_work);

	pm822_battery_sample(bat);
	power_supply_changed(bat->psy);

	schedule_delayed_work(&bat->poll_work,
			      msecs_to_jiffies(PM822_POLL_INTERVAL_MS));
}

static void pm822_external_power_changed(struct power_supply *psy)
{
	struct pm822_battery *bat = power_supply_get_drvdata(psy);

	pm822_battery_sample(bat);
	power_supply_changed(bat->psy);
}

static int pm822_battery_get_property(struct power_supply *psy,
				      enum power_supply_property psp,
				      union power_supply_propval *val)
{
	struct pm822_battery *bat = power_supply_get_drvdata(psy);

	mutex_lock(&bat->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		val->intval = bat->status;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		if (bat->temp_deci_c > 450)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (bat->temp_deci_c < 0)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		val->intval = bat->capacity;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = bat->vbat_uv;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN:
		val->intval = bat->bat_info ?
			      bat->bat_info->voltage_min_design_uv : 3350000;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN:
		val->intval = bat->bat_info ?
			      bat->bat_info->voltage_max_design_uv : 4330000;
		break;
	case POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN:
		val->intval = bat->bat_info ?
			      bat->bat_info->charge_full_design_uah : 3600000;
		break;
	case POWER_SUPPLY_PROP_TEMP:
		val->intval = bat->temp_deci_c;
		break;
	default:
		mutex_unlock(&bat->lock);
		return -EINVAL;
	}
	mutex_unlock(&bat->lock);

	return 0;
}

static enum power_supply_property pm822_battery_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MIN_DESIGN,
	POWER_SUPPLY_PROP_VOLTAGE_MAX_DESIGN,
	POWER_SUPPLY_PROP_CHARGE_FULL_DESIGN,
	POWER_SUPPLY_PROP_TEMP,
};

static const struct power_supply_desc pm822_battery_desc = {
	.name = "88pm822-battery",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pm822_battery_props,
	.num_properties = ARRAY_SIZE(pm822_battery_props),
	.get_property = pm822_battery_get_property,
	.external_power_changed = pm822_external_power_changed,
};

static int pm822_battery_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config psy_cfg = {};
	struct pm822_battery *bat;
	int ret;

	bat = devm_kzalloc(dev, sizeof(*bat), GFP_KERNEL);
	if (!bat)
		return -ENOMEM;

	bat->dev = dev;
	mutex_init(&bat->lock);
	platform_set_drvdata(pdev, bat);

	ret = devm_delayed_work_autocancel(dev, &bat->poll_work,
					   pm822_battery_poll_work);
	if (ret)
		return ret;

	bat->vbat_chan = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(bat->vbat_chan))
		return dev_err_probe(dev, PTR_ERR(bat->vbat_chan),
				     "failed to get vbat iio channel\n");

	bat->temp_chan = devm_iio_channel_get(dev, "temp");
	if (IS_ERR(bat->temp_chan)) {
		if (PTR_ERR(bat->temp_chan) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		bat->temp_chan = NULL;
	}

	psy_cfg.drv_data = bat;
	psy_cfg.fwnode = dev_fwnode(dev);
	bat->psy = devm_power_supply_register(dev, &pm822_battery_desc,
					      &psy_cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(dev, PTR_ERR(bat->psy),
				     "failed to register battery power supply\n");

	ret = power_supply_get_battery_info(bat->psy, &bat->bat_info);
	if (ret)
		dev_warn(dev, "no monitored-battery info (%d), using defaults\n",
			 ret);

	pm822_battery_sample(bat);
	schedule_delayed_work(&bat->poll_work,
			      msecs_to_jiffies(PM822_POLL_INTERVAL_MS));

	dev_info(dev, "88PM822 battery probed (vbat=%d uV, temp=%d dC, soc=%d%%)\n",
		 bat->vbat_uv, bat->temp_deci_c, bat->capacity);

	return 0;
}

static const struct of_device_id pm822_battery_of_match[] = {
	{ .compatible = "marvell,88pm822-battery" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm822_battery_of_match);

static struct platform_driver pm822_battery_driver = {
	.probe = pm822_battery_probe,
	.driver = {
		.name = "88pm822-battery",
		.of_match_table = pm822_battery_of_match,
	},
};
module_platform_driver(pm822_battery_driver);

MODULE_DESCRIPTION("Marvell 88PM822 GPADC Battery Fuel Gauge Driver");
MODULE_LICENSE("GPL");
