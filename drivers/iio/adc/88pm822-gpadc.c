// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell 88PM822 GPADC IIO driver
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/iio/types.h>
#include <linux/mfd/88pm80x.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#define PM822_GPADC_MEAS_EN1_VAL	(BIT(1) | BIT(2) | BIT(3))
#define PM822_GPADC_MEAS_EN2_VAL	(PM800_MEAS_GP0_EN | PM800_MEAS_GP1_EN | \
					 PM800_MEAS_GP2_EN | PM800_MEAS_GP3_EN | \
					 PM800_MEAS_GP4_EN)
#define PM822_GPADC_NON_STOP		BIT(1)
/* Measure less often while the system is asleep */
#define PM822_GPADC_SLP_DUTY		(BIT(4) | BIT(5))
#define PM822_GPADC_BIAS3		0x0D
#define PM822_GPADC_BIAS4		0x0E
#define PM822_GPADC_BIAS_OUT2		BIT(6)
#define PM822_GPADC_BIAS_OUT3		BIT(7)
#define PM822_GPADC_GP_BIAS_EN3		BIT(3)

#define PM822_GPADC0_MEAS1		0x54
#define PM822_GPADC1_MEAS1		0x56
#define PM822_GPADC2_MEAS1		0x58
#define PM822_GPADC3_MEAS1		0x5A
#define PM822_GPADC4_MEAS1		0x5C

/* Full scale of the general purpose channels, for 12 bits */
#define PM822_GPADC_FULL_MV		1400
#define PM822_GPADC_STEPS		4096

/*
 * Bias currents for the battery thermistor on GPADC2, as in the stock kernel.
 * With the highest one alone, the voltage exceeds the range below 7 degrees.
 */
static const struct {
	u8 code;
	u8 ua;
} pm822_gpadc_biases[] = {
	{ 0x06, 31 }, { 0x03, 16 }, { 0x02, 11 }, { 0x01, 6 },
};

/* Change the current beyond these. No step between two currents is this large. */
#define PM822_GPADC_BIAS_MIN_MV		500
#define PM822_GPADC_BIAS_MAX_MV		1250
#define PM822_GPADC_BIAS_SETTLE_US	20000

struct pm822_gpadc {
	struct regmap *map;
	struct mutex lock;		/* protects bias */
	unsigned int bias;
};

enum pm822_gpadc_channel {
	PM822_CHAN_VBAT = 0,
	PM822_CHAN_VSYS,
	PM822_CHAN_VBBAT,
	PM822_CHAN_GPADC0,
	PM822_CHAN_GPADC1,
	PM822_CHAN_GPADC2,
	PM822_CHAN_GPADC3,
	PM822_CHAN_GPADC4,
};

static const unsigned int pm822_gpadc_regs[] = {
	[PM822_CHAN_VBAT] = PM800_VBAT_MEAS1,
	[PM822_CHAN_VSYS] = PM800_VSYS_MEAS1,
	[PM822_CHAN_VBBAT] = PM800_VBBAT_MEAS1,
	[PM822_CHAN_GPADC0] = PM822_GPADC0_MEAS1,
	[PM822_CHAN_GPADC1] = PM822_GPADC1_MEAS1,
	[PM822_CHAN_GPADC2] = PM822_GPADC2_MEAS1,
	[PM822_CHAN_GPADC3] = PM822_GPADC3_MEAS1,
	[PM822_CHAN_GPADC4] = PM822_GPADC4_MEAS1,
};

#define PM822_ADC_CHANNEL(idx, full_scale_mv, name)		\
{								\
	.type = IIO_VOLTAGE,					\
	.indexed = 1,						\
	.channel = idx,						\
	.address = full_scale_mv,				\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |		\
			      BIT(IIO_CHAN_INFO_SCALE),		\
	.datasheet_name = name,					\
}

static const struct iio_chan_spec pm822_gpadc_channels[] = {
	PM822_ADC_CHANNEL(PM822_CHAN_VBAT, 5600, "vbat"),
	PM822_ADC_CHANNEL(PM822_CHAN_VSYS, 5600, "vsys"),
	PM822_ADC_CHANNEL(PM822_CHAN_VBBAT, 5600, "vbbat"),
	PM822_ADC_CHANNEL(PM822_CHAN_GPADC0, 1400, "gpadc0"),
	PM822_ADC_CHANNEL(PM822_CHAN_GPADC1, 1400, "gpadc1"),
	{
		/* There are no raw values, as they depend on the bias current */
		.type = IIO_VOLTAGE,
		.indexed = 1,
		.channel = PM822_CHAN_GPADC2,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.datasheet_name = "gpadc2",
	},
	PM822_ADC_CHANNEL(PM822_CHAN_GPADC3, 1400, "gpadc3"),
	PM822_ADC_CHANNEL(PM822_CHAN_GPADC4, 1400, "gpadc4"),
};

static int pm822_gpadc_read(struct pm822_gpadc *gpadc, int chan, int *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(gpadc->map, pm822_gpadc_regs[chan], buf,
			       sizeof(buf));
	if (ret)
		return ret;

	*val = ((buf[0] & 0xff) << 4) | (buf[1] & 0x0f);

	return 0;
}

/* Voltage of the thermistor in mV, converted to what it is at the first bias */
static int pm822_gpadc_read_ntc(struct pm822_gpadc *gpadc, int *val, int *val2)
{
	unsigned int i, next;
	int ret, raw, mv;

	guard(mutex)(&gpadc->lock);

	for (i = 0; ; i++) {
		ret = pm822_gpadc_read(gpadc, PM822_CHAN_GPADC2, &raw);
		if (ret)
			return ret;

		mv = raw * PM822_GPADC_FULL_MV / PM822_GPADC_STEPS;
		next = gpadc->bias;
		if (mv > PM822_GPADC_BIAS_MAX_MV &&
		    next < ARRAY_SIZE(pm822_gpadc_biases) - 1)
			next++;
		else if (mv < PM822_GPADC_BIAS_MIN_MV && next > 0)
			next--;
		if (next == gpadc->bias)
			break;
		if (i == ARRAY_SIZE(pm822_gpadc_biases))
			return -EIO;

		ret = regmap_update_bits(gpadc->map, PM822_GPADC_BIAS3, 0x0f,
					 pm822_gpadc_biases[next].code);
		if (ret)
			return ret;
		gpadc->bias = next;
		fsleep(PM822_GPADC_BIAS_SETTLE_US);
	}

	*val = raw * PM822_GPADC_FULL_MV * pm822_gpadc_biases[0].ua;
	*val2 = PM822_GPADC_STEPS * pm822_gpadc_biases[gpadc->bias].ua;

	return IIO_VAL_FRACTIONAL;
}

static int pm822_gpadc_read_raw(struct iio_dev *indio_dev,
				struct iio_chan_spec const *chan,
				int *val, int *val2, long mask)
{
	struct pm822_gpadc *gpadc = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = pm822_gpadc_read(gpadc, chan->channel, val);
		if (ret)
			return ret;

		return IIO_VAL_INT;

	case IIO_CHAN_INFO_PROCESSED:
		return pm822_gpadc_read_ntc(gpadc, val, val2);

	case IIO_CHAN_INFO_SCALE:
		*val = chan->address;
		*val2 = PM822_GPADC_STEPS;
		return IIO_VAL_FRACTIONAL;

	default:
		return -EINVAL;
	}
}

static const struct iio_info pm822_gpadc_info = {
	.read_raw = pm822_gpadc_read_raw,
};

static int pm822_gpadc_hw_init(struct device *dev, struct regmap *map)
{
	u32 bias_ua;
	unsigned int bias_code;
	int ret;

	ret = regmap_update_bits(map, PM800_GPADC_MEAS_EN1,
				 PM822_GPADC_MEAS_EN1_VAL,
				 PM822_GPADC_MEAS_EN1_VAL);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, PM800_GPADC_MEAS_EN2,
				 PM822_GPADC_MEAS_EN2_VAL,
				 PM822_GPADC_MEAS_EN2_VAL);
	if (ret)
		return ret;

	ret = regmap_update_bits(map, PM800_GPADC_MISC_CONFIG2,
				 PM800_GPADC_MISC_GPFSM_EN |
				 PM822_GPADC_NON_STOP | PM822_GPADC_SLP_DUTY,
				 PM800_GPADC_MISC_GPFSM_EN |
				 PM822_GPADC_NON_STOP | PM822_GPADC_SLP_DUTY);
	if (ret)
		return ret;

	if (!device_property_read_u32(dev, "marvell,gpadc2-bias-ua", &bias_ua)) {
		/* The value is converted to this one, and it is lowered if cold */
		if (bias_ua != pm822_gpadc_biases[0].ua)
			return -EINVAL;

		ret = regmap_update_bits(map, PM822_GPADC_BIAS3, 0x0f,
					 pm822_gpadc_biases[0].code);
		if (ret)
			return ret;

		ret = regmap_update_bits(map, PM800_GP_BIAS_ENA1,
					 PM822_GPADC_BIAS_OUT2 |
					 PM800_GPADC_GP_BIAS_EN2,
					 PM822_GPADC_BIAS_OUT2 |
					 PM800_GPADC_GP_BIAS_EN2);
		if (ret)
			return ret;
	}

	if (!device_property_read_u32(dev, "marvell,gpadc3-bias-ua", &bias_ua)) {
		if (bias_ua == 31)
			bias_code = 0x06;
		else
			bias_code = clamp_val(bias_ua / 5, 0U, 0x0fU);

		ret = regmap_update_bits(map, PM822_GPADC_BIAS4, 0x0f,
					 bias_code);
		if (ret)
			return ret;

		ret = regmap_update_bits(map, PM800_GP_BIAS_ENA1,
					 PM822_GPADC_BIAS_OUT3 |
					 PM822_GPADC_GP_BIAS_EN3,
					 PM822_GPADC_BIAS_OUT3 |
					 PM822_GPADC_GP_BIAS_EN3);
		if (ret)
			return ret;

		usleep_range(10000, 15000);
	}

	return 0;
}

static int pm822_gpadc_probe(struct platform_device *pdev)
{
	struct pm80x_chip *chip = dev_get_drvdata(pdev->dev.parent);
	struct iio_dev *indio_dev;
	struct pm822_gpadc *gpadc;
	int ret;

	if (!chip || !chip->subchip || !chip->subchip->regmap_gpadc)
		return -ENODEV;

	indio_dev = devm_iio_device_alloc(&pdev->dev, sizeof(*gpadc));
	if (!indio_dev)
		return -ENOMEM;

	gpadc = iio_priv(indio_dev);
	gpadc->map = chip->subchip->regmap_gpadc;
	ret = devm_mutex_init(&pdev->dev, &gpadc->lock);
	if (ret)
		return ret;

	ret = pm822_gpadc_hw_init(&pdev->dev, gpadc->map);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to initialize GPADC\n");

	indio_dev->name = "88pm822-gpadc";
	indio_dev->info = &pm822_gpadc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = pm822_gpadc_channels;
	indio_dev->num_channels = ARRAY_SIZE(pm822_gpadc_channels);

	return devm_iio_device_register(&pdev->dev, indio_dev);
}

static const struct of_device_id pm822_gpadc_of_match[] = {
	{ .compatible = "marvell,88pm822-gpadc" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm822_gpadc_of_match);

static struct platform_driver pm822_gpadc_driver = {
	.driver = {
		.name = "88pm822-gpadc",
		.of_match_table = pm822_gpadc_of_match,
	},
	.probe = pm822_gpadc_probe,
};
module_platform_driver(pm822_gpadc_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Marvell 88PM822 GPADC IIO driver");
MODULE_ALIAS("platform:88pm822-gpadc");
