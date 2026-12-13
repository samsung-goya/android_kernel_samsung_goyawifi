// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell 88PM822 3.5mm Headset Jack & Inline Button Detection ASoC Component
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mfd/88pm80x.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#include <sound/jack.h>
#include <sound/soc.h>

#define PM822_REG_HEADSET_CNTRL		0x38
#define PM822_HEADSET_DET_EN		BIT(7)

#define PM822_REG_MIC_CNTRL		0x39
#define PM822_HEADSET_DET_STS		BIT(7)
#define PM822_MIC_DET_EN		BIT(0)

#define PM822_JACK_MASK			(SND_JACK_HEADSET | SND_JACK_BTN_0 | \
					 SND_JACK_BTN_1 | SND_JACK_BTN_2)

struct pm822_headset {
	struct device *dev;
	struct regmap *regmap;
	struct gpio_desc *com_det;
	struct regulator *micbias;
	struct iio_channel *adc;
	struct snd_soc_jack jack;
	struct mutex lock;
	struct delayed_work det_work;
	struct delayed_work btn_work;

	int irq_hs;
	int irq_mic;
	int irq_com;

	bool micbias_on;
	bool jack_ready;
	int jack_status;

	u32 mic_min_mv;
	u32 mic_max_mv;
	u32 btn_th_mv[3];
	u32 btn_release_mv;
};

static struct snd_soc_jack_pin pm822_headset_pins[] = {
	{
		.pin	= "Headphone",
		.mask	= SND_JACK_HEADPHONE,
	},
	{
		.pin	= "Headset Mic",
		.mask	= SND_JACK_MICROPHONE,
	},
};

static void pm822_hs_set_micbias(struct pm822_headset *hs, bool enable)
{
	if (!hs->micbias || hs->micbias_on == enable)
		return;

	if (enable) {
		if (!regulator_enable(hs->micbias))
			hs->micbias_on = true;
	} else {
		if (!regulator_disable(hs->micbias))
			hs->micbias_on = false;
	}
}

static bool pm822_hs_is_plugged(struct pm822_headset *hs)
{
	unsigned int val = 0;

	if (regmap_read(hs->regmap, PM822_REG_MIC_CNTRL, &val) < 0)
		return false;

	if (!(val & PM822_HEADSET_DET_STS))
		return false;

	if (hs->com_det && !gpiod_get_value_cansleep(hs->com_det))
		return false;

	return true;
}

static int pm822_hs_read_adc_mv(struct pm822_headset *hs, int *mv)
{
	int ret, sum = 0, sample, i;

	if (!hs->adc)
		return -ENODEV;

	for (i = 0; i < 3; i++) {
		ret = iio_read_channel_processed(hs->adc, &sample);
		if (ret < 0)
			return ret;
		sum += sample;
		if (i < 2)
			usleep_range(15000, 18000);
	}

	*mv = sum / 3;
	return 0;
}

static void pm822_hs_det_work(struct work_struct *work)
{
	struct pm822_headset *hs = container_of(to_delayed_work(work),
						struct pm822_headset, det_work);
	int status = 0;
	int mv = 0;

	mutex_lock(&hs->lock);

	if (!pm822_hs_is_plugged(hs)) {
		regmap_clear_bits(hs->regmap, PM822_REG_MIC_CNTRL,
				  PM822_MIC_DET_EN);
		pm822_hs_set_micbias(hs, false);
		status = 0;
	} else if (hs->adc) {
		pm822_hs_set_micbias(hs, true);
		msleep(80);

		if (!pm822_hs_is_plugged(hs)) {
			pm822_hs_set_micbias(hs, false);
			status = 0;
		} else if (!pm822_hs_read_adc_mv(hs, &mv) &&
			   mv >= hs->mic_min_mv && mv <= hs->mic_max_mv) {
			status = SND_JACK_HEADSET;
			regmap_set_bits(hs->regmap, PM822_REG_MIC_CNTRL,
					PM822_MIC_DET_EN);
		} else {
			status = SND_JACK_HEADPHONE;
			regmap_clear_bits(hs->regmap, PM822_REG_MIC_CNTRL,
					  PM822_MIC_DET_EN);
			pm822_hs_set_micbias(hs, false);
		}
	} else {
		status = SND_JACK_HEADPHONE;
	}

	if (hs->jack_ready && hs->jack_status != status) {
		hs->jack_status = status;
		snd_soc_jack_report(&hs->jack, status, PM822_JACK_MASK);
	}

	mutex_unlock(&hs->lock);
}

static void pm822_hs_btn_work(struct work_struct *work)
{
	struct pm822_headset *hs = container_of(to_delayed_work(work),
						struct pm822_headset, btn_work);
	int mv = 0, btn = 0;

	mutex_lock(&hs->lock);

	if (!hs->jack_ready || !(hs->jack_status & SND_JACK_MICROPHONE))
		goto out;

	if (!pm822_hs_is_plugged(hs)) {
		schedule_delayed_work(&hs->det_work, msecs_to_jiffies(50));
		goto out;
	}

	if (pm822_hs_read_adc_mv(hs, &mv) < 0)
		goto out;

	if (mv <= hs->btn_th_mv[0])
		btn = SND_JACK_BTN_0;
	else if (mv <= hs->btn_th_mv[1])
		btn = SND_JACK_BTN_1;
	else if (mv <= hs->btn_th_mv[2])
		btn = SND_JACK_BTN_2;
	else if (mv >= hs->btn_release_mv)
		btn = 0;
	else
		goto out;

	snd_soc_jack_report(&hs->jack, SND_JACK_HEADSET | btn, PM822_JACK_MASK);

out:
	mutex_unlock(&hs->lock);
}

static irqreturn_t pm822_hs_irq_handler(int irq, void *data)
{
	struct pm822_headset *hs = data;

	mod_delayed_work(system_wq, &hs->det_work, msecs_to_jiffies(100));
	return IRQ_HANDLED;
}

static irqreturn_t pm822_hs_mic_irq_handler(int irq, void *data)
{
	struct pm822_headset *hs = data;

	mod_delayed_work(system_wq, &hs->btn_work, msecs_to_jiffies(30));
	return IRQ_HANDLED;
}

static int pm822_headset_component_probe(struct snd_soc_component *comp)
{
	struct pm822_headset *hs = snd_soc_component_get_drvdata(comp);
	int ret;

	ret = snd_soc_card_jack_new_pins(comp->card, "Headset",
					 PM822_JACK_MASK, &hs->jack,
					 pm822_headset_pins,
					 ARRAY_SIZE(pm822_headset_pins));
	if (ret)
		return ret;

	snd_jack_set_key(hs->jack.jack, SND_JACK_BTN_0, KEY_MEDIA);
	snd_jack_set_key(hs->jack.jack, SND_JACK_BTN_1, KEY_VOLUMEUP);
	snd_jack_set_key(hs->jack.jack, SND_JACK_BTN_2, KEY_VOLUMEDOWN);

	mutex_lock(&hs->lock);
	hs->jack_ready = true;
	mutex_unlock(&hs->lock);

	schedule_delayed_work(&hs->det_work, msecs_to_jiffies(50));
	return 0;
}

static void pm822_headset_component_remove(struct snd_soc_component *comp)
{
	struct pm822_headset *hs = snd_soc_component_get_drvdata(comp);

	mutex_lock(&hs->lock);
	hs->jack_ready = false;
	mutex_unlock(&hs->lock);

	cancel_delayed_work_sync(&hs->btn_work);
	cancel_delayed_work_sync(&hs->det_work);
}

static const struct snd_soc_component_driver pm822_headset_component = {
	.name	= "88pm822-headset",
	.probe	= pm822_headset_component_probe,
	.remove	= pm822_headset_component_remove,
};

static int pm822_headset_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm822_headset *hs;
	int ret;

	hs = devm_kzalloc(dev, sizeof(*hs), GFP_KERNEL);
	if (!hs)
		return -ENOMEM;

	hs->dev = dev;
	mutex_init(&hs->lock);
	INIT_DELAYED_WORK(&hs->det_work, pm822_hs_det_work);
	INIT_DELAYED_WORK(&hs->btn_work, pm822_hs_btn_work);

	hs->regmap = dev_get_regmap(dev->parent, NULL);
	if (!hs->regmap)
		return dev_err_probe(dev, -ENODEV, "missing parent regmap\n");

	/* Default thresholds; override via DT for board-specific impedances. */
	hs->mic_min_mv = 342;
	hs->mic_max_mv = 1399;
	hs->btn_th_mv[0] = 60;
	hs->btn_th_mv[1] = 120;
	hs->btn_th_mv[2] = 280;
	hs->btn_release_mv = 320;

	of_property_read_u32(dev->of_node, "marvell,headset-mic-min-mv",
			     &hs->mic_min_mv);
	of_property_read_u32(dev->of_node, "marvell,headset-mic-max-mv",
			     &hs->mic_max_mv);
	of_property_read_u32_array(dev->of_node, "marvell,button-thresholds-mv",
				   hs->btn_th_mv, ARRAY_SIZE(hs->btn_th_mv));
	of_property_read_u32(dev->of_node, "marvell,button-release-mv",
			     &hs->btn_release_mv);

	hs->com_det = devm_gpiod_get_optional(dev, "com-det", GPIOD_IN);
	if (IS_ERR(hs->com_det))
		return dev_err_probe(dev, PTR_ERR(hs->com_det),
				     "failed to get com-det GPIO\n");

	hs->micbias = devm_regulator_get_optional(dev, "micbias");
	if (IS_ERR(hs->micbias)) {
		ret = PTR_ERR(hs->micbias);
		if (ret == -ENODEV)
			hs->micbias = NULL;
		else
			return dev_err_probe(dev, ret,
					     "failed to get micbias supply\n");
	}

	hs->adc = devm_iio_channel_get(dev, "mic-det");
	if (IS_ERR(hs->adc)) {
		ret = PTR_ERR(hs->adc);
		if (ret == -ENODEV)
			hs->adc = NULL;
		else
			return dev_err_probe(dev, ret,
					     "failed to get mic-det ADC\n");
	}

	ret = regmap_set_bits(hs->regmap, PM822_REG_HEADSET_CNTRL,
			      PM822_HEADSET_DET_EN);
	if (ret)
		return ret;

	hs->irq_hs = platform_get_irq_byname_optional(pdev, "headset");
	if (hs->irq_hs > 0) {
		ret = devm_request_threaded_irq(dev, hs->irq_hs, NULL,
						pm822_hs_irq_handler,
						IRQF_ONESHOT,
						"88pm822-headset", hs);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request headset IRQ\n");
	}

	hs->irq_mic = platform_get_irq_byname_optional(pdev, "mic");
	if (hs->irq_mic > 0) {
		ret = devm_request_threaded_irq(dev, hs->irq_mic, NULL,
						pm822_hs_mic_irq_handler,
						IRQF_ONESHOT,
						"88pm822-headset-mic", hs);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request mic IRQ\n");
	}

	if (hs->com_det) {
		hs->irq_com = gpiod_to_irq(hs->com_det);
		if (hs->irq_com > 0) {
			ret = devm_request_threaded_irq(dev, hs->irq_com, NULL,
							pm822_hs_irq_handler,
							IRQF_TRIGGER_RISING |
							IRQF_TRIGGER_FALLING |
							IRQF_ONESHOT,
							"88pm822-com-det", hs);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to request com-det IRQ\n");
		}
	}

	platform_set_drvdata(pdev, hs);

	return devm_snd_soc_register_component(dev, &pm822_headset_component,
					       NULL, 0);
}

static void pm822_headset_remove(struct platform_device *pdev)
{
	struct pm822_headset *hs = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&hs->btn_work);
	cancel_delayed_work_sync(&hs->det_work);
	regmap_clear_bits(hs->regmap, PM822_REG_MIC_CNTRL, PM822_MIC_DET_EN);
	pm822_hs_set_micbias(hs, false);
}

static const struct of_device_id pm822_headset_of_match[] = {
	{ .compatible = "marvell,88pm822-headset" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm822_headset_of_match);

static struct platform_driver pm822_headset_driver = {
	.probe	= pm822_headset_probe,
	.remove	= pm822_headset_remove,
	.driver	= {
		.name		= "88pm822-headset",
		.of_match_table	= pm822_headset_of_match,
	},
};
module_platform_driver(pm822_headset_driver);

MODULE_DESCRIPTION("Marvell 88PM822 Headset Jack & Button Detection driver");
MODULE_LICENSE("GPL");
