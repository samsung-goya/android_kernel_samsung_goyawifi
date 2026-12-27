// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell 88PM822 GPADC-based Battery Fuel Gauge Driver
 *
 * The PMIC measures the battery voltage, but not the current. The current is
 * therefore estimated with a model of the battery: a voltage source that depends
 * on the state of charge, a resistor, and two RC pairs for the slow part of the
 * voltage drop. The state of charge is the sum of that current over time. As a
 * wrong state of charge leads to a wrong current of the opposite sign, errors
 * go away by themselves within a few hours.
 */

#include <linux/delay.h>
#include <linux/iio/consumer.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#define PM822_POLL_INTERVAL_MS		10000
#define PM822_ADC_SAMPLES		4
#define PM822_NTC_BIAS_UA		31
#define PM822_TEMP_MIN_DECI_C		(-250)
#define PM822_TEMP_MAX_DECI_C		650

/* The state of charge is kept in units of 1e-9 */
#define PM822_SOC_PERCENT		10000000LL
#define PM822_SOC_FULL			(100 * PM822_SOC_PERCENT)

/* Each RC pair adds this much of the resistance to it, and their time constants */
#define PM822_RC_PERCENT		27
#define PM822_RC1_MS			43000
#define PM822_RC2_MS			430000
/* Below this state of charge, the resistance rises by 20% per percent */
#define PM822_LOW_SOC			(10 * PM822_SOC_PERCENT)

#define PM822_STEP_MS			60000
#define PM822_MAX_STEPS			480
#define PM822_MICRO			1000000
#define PM822_MAX_UA			3000000
/* Largest difference between the voltage under load and at rest */
#define PM822_LOAD_UV			250000
/* The same, for the first voltage after waking up. Measured: 0.08 V to 0.12 V */
#define PM822_WAKE_LOAD_UV		120000
/* The battery is at rest after not being used for this time */
#define PM822_REST_MS			(30 * 60 * MSEC_PER_SEC)
/* The reported capacity follows the model by at most 1% in this time */
#define PM822_CAPACITY_MS		30000
#define PM822_CAPACITY_JUMP_MS		(5 * 60 * MSEC_PER_SEC)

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

/* Model of the battery. Currents are positive while discharging. */
struct pm822_model {
	const struct power_supply_battery_ocv_table *table;
	int table_len;
	int full_uah;
	s64 soc;
	int rc1_uv;
	int rc2_uv;
	int current_ua;
};

struct pm822_battery {
	struct device *dev;
	struct power_supply *psy;
	struct power_supply_battery_info *bat_info;
	struct nvmem_cell *soc_cell;
	struct iio_channel *vbat_chan;
	struct iio_channel *temp_chan;
	struct delayed_work poll_work;
	struct mutex lock;

	/* Only used by the work, or while it cannot run */
	struct pm822_model model;
	s64 awake_ms;
	s64 boot_ms;
	s64 capacity_ms;
	int saved;

	/* Protected by lock */
	int vbat_uv;
	int ocv_uv;
	int current_ua;
	int temp_deci_c;
	int temp_error;
	int temp_min_deci_c;
	int temp_max_deci_c;
	int capacity;
	int status;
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

/* Voltage at rest for a state of charge */
static int pm822_soc_to_uv(const struct pm822_model *m, s64 soc)
{
	const struct power_supply_battery_ocv_table *t = m->table;
	s64 low;
	int i;

	for (i = 1; i < m->table_len - 1; i++)
		if (soc >= t[i].capacity * PM822_SOC_PERCENT)
			break;

	low = t[i].capacity * PM822_SOC_PERCENT;
	if (soc <= low)
		return t[i].ocv;

	return t[i].ocv + div_s64((t[i - 1].ocv - t[i].ocv) * (soc - low),
				  (t[i - 1].capacity - t[i].capacity) *
				  (s32)PM822_SOC_PERCENT);
}

/* State of charge for a voltage at rest */
static s64 pm822_uv_to_soc(const struct pm822_model *m, int uv)
{
	const struct power_supply_battery_ocv_table *t = m->table;
	int i;

	if (uv >= t[0].ocv)
		return t[0].capacity * PM822_SOC_PERCENT;

	for (i = 1; i < m->table_len; i++)
		if (uv >= t[i].ocv)
			return t[i].capacity * PM822_SOC_PERCENT +
			       div_s64((t[i - 1].capacity - t[i].capacity) *
				       PM822_SOC_PERCENT * (uv - t[i].ocv),
				       t[i - 1].ocv - t[i].ocv);

	return t[i - 1].capacity * PM822_SOC_PERCENT;
}

/*
 * One step of the model. The voltages of the RC pairs and the current are those
 * at the end of the step, so that it is stable for any length.
 */
static void pm822_model_step(struct pm822_model *m, int uv, int uohm, int ms)
{
	int rc, sum, keep1, keep2;
	s64 ua;

	if (m->soc < PM822_LOW_SOC)
		uohm += div_s64((PM822_LOW_SOC - m->soc) * uohm,
				5 * (s32)PM822_SOC_PERCENT);

	rc = uohm / 100 * PM822_RC_PERCENT;
	keep1 = div_s64((s64)m->rc1_uv * PM822_RC1_MS, PM822_RC1_MS + ms);
	keep2 = div_s64((s64)m->rc2_uv * PM822_RC2_MS, PM822_RC2_MS + ms);
	sum = uohm +
	      (int)div_s64((s64)rc * ms, PM822_RC1_MS + ms) +
	      (int)div_s64((s64)rc * ms, PM822_RC2_MS + ms);

	ua = pm822_soc_to_uv(m, m->soc) - uv - keep1 - keep2;
	ua = div_s64(ua * PM822_MICRO, sum);
	ua = clamp_t(s64, ua, -PM822_MAX_UA, PM822_MAX_UA);

	m->current_ua = ua;
	m->rc1_uv = keep1 + (int)div_s64(div_s64(ua * rc, PM822_MICRO) * ms,
					 PM822_RC1_MS + ms);
	m->rc2_uv = keep2 + (int)div_s64(div_s64(ua * rc, PM822_MICRO) * ms,
					 PM822_RC2_MS + ms);
	m->soc -= div_s64(ua * ms * 2500, 9 * m->full_uah);
	m->soc = clamp_t(s64, m->soc, 0, PM822_SOC_FULL);
}

static void pm822_model_run(struct pm822_model *m, int uv, int uohm, s64 ms)
{
	int i;

	for (i = 0; ms > 0 && i < PM822_MAX_STEPS; i++) {
		pm822_model_step(m, uv, uohm, min_t(s64, ms, PM822_STEP_MS));
		ms -= PM822_STEP_MS;
	}
}

/* The battery was not used for this time */
static void pm822_model_rest(struct pm822_model *m, int uv, s64 ms)
{
	m->rc1_uv = div64_s64((s64)m->rc1_uv * PM822_RC1_MS, PM822_RC1_MS + ms);
	m->rc2_uv = div64_s64((s64)m->rc2_uv * PM822_RC2_MS, PM822_RC2_MS + ms);
	m->current_ua = 0;
	/* The model does not see what was used while asleep, the voltage does */
	if (ms >= PM822_REST_MS)
		m->soc = clamp(m->soc, pm822_uv_to_soc(m, uv),
			       pm822_uv_to_soc(m, uv + PM822_WAKE_LOAD_UV));
}

static int pm822_next_capacity(int capacity, s64 soc, int status, bool empty)
{
	int target = div_s64(soc + PM822_SOC_PERCENT / 2,
			     (s32)PM822_SOC_PERCENT);

	/* Do not go back and forth between two values */
	if (abs(soc - capacity * PM822_SOC_PERCENT) < PM822_SOC_PERCENT * 7 / 10)
		target = capacity;

	switch (status) {
	case POWER_SUPPLY_STATUS_FULL:
		return min(capacity + 1, 100);
	case POWER_SUPPLY_STATUS_CHARGING:
		/* 100 is for the charger to decide */
		target = clamp(target, 1, 99);
		break;
	default:
		/* Rise only to correct an error */
		if (target > capacity && target <= capacity + 3)
			target = capacity;
		/* 0 makes the system shut down, so leave that to the voltage */
		target = empty ? 0 : max(target, 1);
		break;
	}

	return capacity + clamp(target - capacity, -1, 1);
}

static int pm822_get_charger_status(struct pm822_battery *bat)
{
	union power_supply_propval val;

	if (power_supply_get_property_from_supplier(bat->psy,
						    POWER_SUPPLY_PROP_STATUS,
						    &val))
		return POWER_SUPPLY_STATUS_DISCHARGING;

	return val.intval;
}

static void pm822_battery_save(struct pm822_battery *bat)
{
	u8 percent = div_s64(bat->model.soc + PM822_SOC_PERCENT / 2,
			     (s32)PM822_SOC_PERCENT);

	if (!bat->soc_cell || percent == bat->saved)
		return;

	if (nvmem_cell_write(bat->soc_cell, &percent, 1) == 1)
		bat->saved = percent;
}

/* Returns 25 degrees for the model if the temperature is not known */
static int pm822_update_temp(struct pm822_battery *bat)
{
	int mv, temp = 250, error = 0;

	if (!bat->temp_chan)
		error = -ENODEV;
	else if (pm822_read_avg_mv(bat->temp_chan, &mv))
		error = -ENODATA;
	else
		temp = pm822_ntc_mv_to_deci_c(mv);

	guard(mutex)(&bat->lock);
	bat->temp_deci_c = temp;
	bat->temp_error = error;

	return temp;
}

/* Find out where to start: the last value before the reboot, if it is possible */
static int pm822_battery_start(struct pm822_battery *bat)
{
	struct pm822_model *m = &bat->model;
	int ret, mv, uv, min_uv, uohm;
	u8 percent;

	ret = pm822_read_avg_mv(bat->vbat_chan, &mv);
	if (ret < 0)
		return ret;

	uv = mv * 1000;
	pm822_update_temp(bat);
	bat->status = pm822_get_charger_status(bat);
	bat->saved = -1;

	/* Starting up takes about 0.5 A */
	uohm = bat->bat_info->factory_internal_resistance_uohm;
	m->soc = pm822_uv_to_soc(m, uv + uohm / 2);

	if (bat->soc_cell &&
	    !nvmem_cell_read_u8(bat->dev, "soc", &percent) && percent <= 100) {
		bat->saved = percent;
		min_uv = uv;
		if (bat->status != POWER_SUPPLY_STATUS_DISCHARGING)
			min_uv -= PM822_LOAD_UV;
		if (percent * PM822_SOC_PERCENT >= pm822_uv_to_soc(m, min_uv) -
						   PM822_SOC_PERCENT &&
		    percent * PM822_SOC_PERCENT <=
		    pm822_uv_to_soc(m, uv + PM822_LOAD_UV))
			m->soc = percent * PM822_SOC_PERCENT;
	}

	bat->vbat_uv = uv;
	bat->ocv_uv = pm822_soc_to_uv(m, m->soc);
	bat->capacity = div_s64(m->soc + PM822_SOC_PERCENT / 2,
				(s32)PM822_SOC_PERCENT);
	if (bat->status != POWER_SUPPLY_STATUS_FULL)
		bat->capacity = clamp(bat->capacity, 1, 99);
	bat->awake_ms = ktime_to_ms(ktime_get());
	bat->boot_ms = ktime_to_ms(ktime_get_boottime());
	bat->capacity_ms = bat->boot_ms;

	return 0;
}

static bool pm822_battery_sample(struct pm822_battery *bat)
{
	struct pm822_model *m = &bat->model;
	s64 awake_ms, boot_ms, awake, asleep;
	int mv, uv, temp, status, capacity, uohm;
	bool changed, empty, external;

	/* First, as the charger must not rely on an old value */
	temp = pm822_update_temp(bat);
	if (pm822_read_avg_mv(bat->vbat_chan, &mv) < 0)
		return false;

	uv = mv * 1000;
	status = pm822_get_charger_status(bat);
	/* If the charger is stopped, the system runs from the battery */
	external = status == POWER_SUPPLY_STATUS_CHARGING ||
		   status == POWER_SUPPLY_STATUS_FULL;

	uohm = bat->bat_info->factory_internal_resistance_uohm;
	if (bat->bat_info->resist_table)
		uohm = uohm / 100 *
		       power_supply_temp2resist_simple(bat->bat_info->resist_table,
						       bat->bat_info->resist_table_size,
						       temp / 10);

	awake_ms = ktime_to_ms(ktime_get());
	boot_ms = ktime_to_ms(ktime_get_boottime());
	awake = awake_ms - bat->awake_ms;
	asleep = boot_ms - bat->boot_ms - awake;
	bat->awake_ms = awake_ms;
	bat->boot_ms = boot_ms;

	if (status == POWER_SUPPLY_STATUS_FULL) {
		m->soc = PM822_SOC_FULL;
		m->rc1_uv = 0;
		m->rc2_uv = 0;
		m->current_ua = 0;
	} else if (asleep > 0 && !external) {
		pm822_model_rest(m, uv, asleep);
		pm822_model_run(m, uv, uohm, awake);
	} else {
		pm822_model_run(m, uv, uohm, awake + asleep);
	}

	empty = !external && uv <= bat->bat_info->voltage_min_design_uv;
	capacity = bat->capacity;
	if (asleep >= PM822_CAPACITY_JUMP_MS && !empty &&
	    status != POWER_SUPPLY_STATUS_FULL) {
		capacity = clamp_t(int, div_s64(m->soc + PM822_SOC_PERCENT / 2,
						(s32)PM822_SOC_PERCENT), 1, 99);
		if (!external)
			capacity = min(capacity, bat->capacity);
	} else if (empty || boot_ms - bat->capacity_ms >= PM822_CAPACITY_MS) {
		capacity = pm822_next_capacity(capacity, m->soc, status, empty);
	}
	if (capacity != bat->capacity)
		bat->capacity_ms = boot_ms;

	mutex_lock(&bat->lock);
	changed = capacity != bat->capacity || status != bat->status;
	bat->vbat_uv = uv;
	bat->ocv_uv = pm822_soc_to_uv(m, m->soc);
	bat->current_ua = -m->current_ua;
	bat->capacity = capacity;
	bat->status = status;
	mutex_unlock(&bat->lock);

	pm822_battery_save(bat);

	return changed;
}

static void pm822_battery_poll_work(struct work_struct *work)
{
	struct pm822_battery *bat =
		container_of(to_delayed_work(work), struct pm822_battery,
			     poll_work);

	if (pm822_battery_sample(bat))
		power_supply_changed(bat->psy);

	queue_delayed_work(system_freezable_wq, &bat->poll_work,
			   msecs_to_jiffies(PM822_POLL_INTERVAL_MS));
}

static void pm822_external_power_changed(struct power_supply *psy)
{
	struct pm822_battery *bat = power_supply_get_drvdata(psy);

	mod_delayed_work(system_freezable_wq, &bat->poll_work, 0);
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
		if (bat->temp_error)
			val->intval = POWER_SUPPLY_HEALTH_UNKNOWN;
		else if (bat->temp_deci_c >= bat->temp_max_deci_c)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (bat->temp_deci_c <= bat->temp_min_deci_c)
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
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		val->intval = bat->ocv_uv;
		break;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		/* An estimate, see above */
		val->intval = bat->current_ua;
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
		if (bat->temp_error) {
			mutex_unlock(&bat->lock);
			return bat->temp_error;
		}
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
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_AVG,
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

static void pm822_battery_stop(void *data)
{
	struct pm822_battery *bat = data;

	disable_delayed_work_sync(&bat->poll_work);
}

static int pm822_battery_resume(struct device *dev)
{
	struct pm822_battery *bat = dev_get_drvdata(dev);

	/* Before the load goes up again. The work is still frozen. */
	if (pm822_battery_sample(bat))
		power_supply_changed(bat->psy);
	mod_delayed_work(system_freezable_wq, &bat->poll_work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pm822_battery_pm_ops, NULL,
				pm822_battery_resume);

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
	bat->temp_min_deci_c = 0;
	bat->temp_max_deci_c = 450;
	mutex_init(&bat->lock);
	INIT_DEFERRABLE_WORK(&bat->poll_work, pm822_battery_poll_work);
	/* Not before the model is ready */
	disable_delayed_work(&bat->poll_work);
	platform_set_drvdata(pdev, bat);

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

	bat->soc_cell = devm_nvmem_cell_get(dev, "soc");
	if (IS_ERR(bat->soc_cell)) {
		if (PTR_ERR(bat->soc_cell) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		bat->soc_cell = NULL;
	}

	/* The charger may ask for it as soon as the battery is registered */
	pm822_update_temp(bat);

	psy_cfg.drv_data = bat;
	psy_cfg.fwnode = dev_fwnode(dev);
	bat->psy = devm_power_supply_register(dev, &pm822_battery_desc,
					      &psy_cfg);
	if (IS_ERR(bat->psy))
		return dev_err_probe(dev, PTR_ERR(bat->psy),
				     "failed to register battery power supply\n");

	ret = power_supply_get_battery_info(bat->psy, &bat->bat_info);
	if (ret)
		return dev_err_probe(dev, ret, "no monitored-battery info\n");

	if (bat->bat_info->temp_alert_min != INT_MIN)
		bat->temp_min_deci_c = bat->bat_info->temp_alert_min * 10;
	if (bat->bat_info->temp_alert_max != INT_MAX)
		bat->temp_max_deci_c = bat->bat_info->temp_alert_max * 10;

	bat->model.table = power_supply_find_ocv2cap_table(bat->bat_info, 25,
							   &bat->model.table_len);
	bat->model.full_uah = bat->bat_info->charge_full_design_uah;
	if (!bat->model.table || bat->model.table_len < 2 ||
	    bat->model.full_uah <= 0 ||
	    bat->bat_info->factory_internal_resistance_uohm <= 0)
		return dev_err_probe(dev, -EINVAL, "incomplete battery info\n");

	ret = pm822_battery_start(bat);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the battery\n");

	/* Stop the work before the power supply goes away */
	ret = devm_add_action_or_reset(dev, pm822_battery_stop, bat);
	if (ret)
		return ret;

	enable_delayed_work(&bat->poll_work);
	queue_delayed_work(system_freezable_wq, &bat->poll_work, 0);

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
		.pm = pm_sleep_ptr(&pm822_battery_pm_ops),
	},
};
module_platform_driver(pm822_battery_driver);

MODULE_DESCRIPTION("Marvell 88PM822 GPADC Battery Fuel Gauge Driver");
MODULE_LICENSE("GPL");
