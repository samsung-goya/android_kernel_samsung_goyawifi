// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell 88PM805 ("Elba") ASoC Audio Codec Driver
 * with optional companion 88PM822 Class-D speaker amplifier integration.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mfd/88pm80x.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/* 88PM805 codec registers */
#define PM805_REG_ID			0x00
#define PM805_REG_MAIN_POWERUP		0x01
#define PM805_REG_AUTO_SEQ_STS1		0x0b
#define PM805_REG_ADC_SET1		0x10
#define PM805_REG_ADC_SET2		0x11
#define PM805_REG_ADC_GAIN1		0x12
#define PM805_REG_ADC_GAIN2		0x13
#define PM805_REG_DWS_SET		0x16
#define PM805_REG_PDM_SET1		0x20
#define PM805_REG_PDM_SET2		0x21
#define PM805_REG_HP_SET		0x26
#define PM805_REG_SAI1_SET1		0x30
#define PM805_REG_SAI1_SET2		0x31
#define PM805_REG_SAI1_SET3		0x32
#define PM805_REG_SRC_SET2		0x3c
#define PM805_REG_DIG_BLK_EN1		0x50
#define PM805_REG_DIG_BLK_EN2		0x51
#define PM805_REG_VOL_CH12_SEL		0x52
#define PM805_REG_VOL_CH34_SEL		0x53
#define PM805_REG_VOL_CTRL_PARAM	0x55
#define PM805_REG_VOL_CH1		0x56
#define PM805_REG_VOL_CH2		0x57
#define PM805_REG_VOL_CH3		0x58
#define PM805_REG_MIX_EQ_COEF2		0x5b
#define PM805_REG_MIX_EQ_COEF3		0x5c
#define PM805_REG_REF_GROUP_SET1	0x90
#define PM805_REG_ADC_ADV_SET2		0x92
#define PM805_REG_ADC_ADV_SET4		0x94

#define PM805_HP1_EN			BIT(0)
#define PM805_HP1_IN_SHIFT		1
#define PM805_HP2_EN			BIT(3)
#define PM805_HP2_IN_SHIFT		4

#define PM805_AUTO_SEQ_READY		BIT(0)
#define PM805_AUTO_SEQ_HP_UP		0x50
#define PM805_AUTO_SEQ_HP_DOWN		0xa0

/* Companion 88PM822 Class-D speaker amplifier registers (base page) */
#define PM822_REG_CLASSD_CTRL1		0x48
#define PM822_CLASSD_DIG_EN		BIT(1)
#define PM822_REG_CLASSD_DRV1		0x61
#define PM822_REG_CLASSD_DRV2		0x62

#define PM805_VOL_MIN_MUTE		1
#define PM805_VOL_OFFSET		92
#define PM805_VOL_MAX			91
#define PM805_MIC_GAIN_MAX		31

enum pm805_capture_src {
	PM805_CAP_MAIN_MIC = 0,
	PM805_CAP_SUB_MIC = 1,
	PM805_CAP_HEADSET_MIC = 2,
};

struct pm805_codec {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *pmic_regmap;
	struct regulator *micbias;
	struct mutex lock;

	bool powered;
	bool playback_active;
	bool capture_active;
	bool hp_on;
	bool micbias_on;

	bool spk_switch;
	bool hp_switch;
	unsigned int spk_vol;
	unsigned int hp_vol;
	unsigned int hp1_mux;
	unsigned int hp2_mux;
	unsigned int cap_src;
	unsigned int mic_gain;
	unsigned int rate;
};

static const u8 pm805_coef_1[] = { 4, 0x80, 0x00 };
static const u8 pm805_coef_2[] = { 13, 0x80, 0x00 };
static const u8 pm805_coef_3[] = {
	16, 0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00, 0x00,
	0x40, 0x00, 0x40, 0x00, 0x40, 0x00, 0x40, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x80, 0x00,
	0x80, 0x00, 0x80, 0x00, 0x80, 0x00, 0x80, 0x00
};

static int pm805_set_micbias(struct pm805_codec *priv, bool enable)
{
	int ret = 0;

	if (!priv->micbias || priv->micbias_on == enable)
		return 0;

	if (enable) {
		ret = regulator_enable(priv->micbias);
		if (!ret) {
			priv->micbias_on = true;
			msleep(100);
		}
	} else {
		ret = regulator_disable(priv->micbias);
		if (!ret)
			priv->micbias_on = false;
	}

	return ret;
}

static int pm805_set_hp_vol(struct pm805_codec *priv, unsigned int regval)
{
	int ret;

	ret = regmap_write(priv->regmap, PM805_REG_VOL_CH1, regval);
	if (ret)
		return ret;

	return regmap_write(priv->regmap, PM805_REG_VOL_CH2, regval);
}

static u8 pm805_hp_reg_val(struct pm805_codec *priv)
{
	u8 val = 0;

	if (priv->hp1_mux)
		val |= PM805_HP1_EN | ((priv->hp1_mux & 0x3) << PM805_HP1_IN_SHIFT);
	if (priv->hp2_mux)
		val |= PM805_HP2_EN | ((priv->hp2_mux & 0x3) << PM805_HP2_IN_SHIFT);

	return val;
}

static int pm805_hp_sequence(struct pm805_codec *priv, bool enable)
{
	unsigned int status = 0;
	unsigned int target = enable ? PM805_AUTO_SEQ_HP_UP : PM805_AUTO_SEQ_HP_DOWN;
	u8 hp_val = enable ? pm805_hp_reg_val(priv) : 0;
	int i, ret;

	if (enable && !hp_val)
		enable = false;

	if (priv->hp_on == enable)
		return 0;

	/* Attenuate to -91 dB and let the ramp settle before switching amps. */
	ret = pm805_set_hp_vol(priv, PM805_VOL_MIN_MUTE);
	if (ret)
		return ret;
	msleep(20);

	ret = regmap_write(priv->regmap, PM805_REG_HP_SET, hp_val);
	if (ret)
		return ret;

	priv->hp_on = enable;

	if (enable)
		msleep(100);

	for (i = 0; i < 20; i++) {
		ret = regmap_read(priv->regmap, PM805_REG_AUTO_SEQ_STS1, &status);
		if (ret)
			return ret;
		if ((status & target) == target)
			return 0;
		usleep_range(10000, 12000);
	}

	dev_warn(priv->dev, "headphone sequence %s timeout (status=0x%02x)\n",
		 enable ? "up" : "down", status);
	return 0;
}

static int pm805_apply_outputs(struct pm805_codec *priv)
{
	bool spk_on = priv->playback_active && priv->spk_switch;
	bool hp_on = priv->playback_active && priv->hp_switch;
	int ret;

	if (!spk_on) {
		ret = regmap_write(priv->regmap, PM805_REG_VOL_CH3,
				   PM805_VOL_MIN_MUTE);
		if (ret)
			return ret;
	}

	if (priv->pmic_regmap) {
		ret = regmap_update_bits(priv->pmic_regmap,
					 PM822_REG_CLASSD_CTRL1,
					 PM822_CLASSD_DIG_EN,
					 spk_on ? PM822_CLASSD_DIG_EN : 0);
		if (ret)
			return ret;
	}

	ret = pm805_hp_sequence(priv, hp_on);
	if (ret)
		return ret;

	if (priv->hp_on) {
		ret = pm805_set_hp_vol(priv, priv->hp_vol + PM805_VOL_OFFSET);
		if (ret)
			return ret;
	}

	if (spk_on) {
		ret = regmap_write(priv->regmap, PM805_REG_VOL_CH3,
				   priv->spk_vol + PM805_VOL_OFFSET);
		if (ret)
			return ret;
	}

	return 0;
}

static int pm805_sync_digital_blocks(struct pm805_codec *priv)
{
	bool p = priv->playback_active;
	bool c = priv->capture_active;
	unsigned int dig = (p || c) ? 0x0c : 0;
	unsigned int sai = (p || c) ? 0x01 : 0;
	int ret;

	if (p) {
		dig |= 0x01;
		sai |= 0x04;
	}
	if (c) {
		dig |= 0x02;
		sai |= 0x10;
	}

	ret = regmap_update_bits(priv->regmap, PM805_REG_DIG_BLK_EN1, 0x1f, dig);
	if (ret)
		return ret;

	return regmap_update_bits(priv->regmap, PM805_REG_DIG_BLK_EN2, 0x15, sai);
}

static int pm805_power_up(struct pm805_codec *priv)
{
	unsigned int ready = 0;
	unsigned int sai2_val;
	int i, ret;

	if (priv->powered)
		return 0;

	ret = regmap_update_bits(priv->regmap, PM805_REG_MAIN_POWERUP,
				 BIT(0), BIT(0));
	if (ret)
		return ret;
	usleep_range(2000, 3000);

	ret = regmap_update_bits(priv->regmap, PM805_REG_DIG_BLK_EN1,
				 0x1d, 0x0d);
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = regmap_read(priv->regmap, PM805_REG_AUTO_SEQ_STS1, &ready);
		if (ret)
			return ret;
		if (ready & PM805_AUTO_SEQ_READY)
			break;
		usleep_range(10000, 12000);
	}
	if (!(ready & PM805_AUTO_SEQ_READY)) {
		dev_err(priv->dev, "codec power-up ready timeout (0x%02x)\n",
			ready);
		return -ETIMEDOUT;
	}

	/* SAI1 slave, I2S, 16-bit */
	ret = regmap_update_bits(priv->regmap, PM805_REG_SAI1_SET1, 0x3f, 0x0e);
	if (ret)
		return ret;

	sai2_val = (priv->rate == 48000) ? 0x51 : 0x49;
	ret = regmap_write(priv->regmap, PM805_REG_SAI1_SET2, sai2_val);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_SAI1_SET3, 0x2f, 0x04);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_REF_GROUP_SET1,
				 0x7f, 0x7e);
	if (ret)
		return ret;

	priv->powered = true;
	return 0;
}

static void pm805_power_down(struct pm805_codec *priv)
{
	if (!priv->powered)
		return;

	pm805_hp_sequence(priv, false);
	if (priv->pmic_regmap)
		regmap_update_bits(priv->pmic_regmap, PM822_REG_CLASSD_CTRL1,
				   PM822_CLASSD_DIG_EN, 0);

	regmap_write(priv->regmap, PM805_REG_HP_SET, 0);
	regmap_update_bits(priv->regmap, PM805_REG_REF_GROUP_SET1, 0x7f, 0);
	regmap_update_bits(priv->regmap, PM805_REG_DWS_SET, 0x7f, 0);
	regmap_update_bits(priv->regmap, PM805_REG_ADC_ADV_SET4, 0x07, 0x02);
	pm805_set_micbias(priv, false);
	regmap_update_bits(priv->regmap, PM805_REG_PDM_SET1, 0xc7, 0);
	regmap_update_bits(priv->regmap, PM805_REG_PDM_SET2, 0x7f, 0);
	regmap_update_bits(priv->regmap, PM805_REG_DIG_BLK_EN2, 0x15, 0);
	regmap_update_bits(priv->regmap, PM805_REG_DIG_BLK_EN1, 0x1f, 0);
	regmap_update_bits(priv->regmap, PM805_REG_SAI1_SET1, BIT(0), 0);
	regmap_update_bits(priv->regmap, PM805_REG_MAIN_POWERUP, BIT(0), 0);

	priv->powered = false;
}

static int pm805_prepare_playback(struct pm805_codec *priv)
{
	int ret;

	ret = regmap_write(priv->regmap, PM805_REG_VOL_CH12_SEL, 0xee);
	if (ret)
		return ret;

	ret = pm805_set_hp_vol(priv, PM805_VOL_MIN_MUTE);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_VOL_CH34_SEL,
				 0xf0, 0xf0);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_MIX_EQ_COEF2,
				 0x1f, 0x01);
	if (ret)
		return ret;

	ret = regmap_raw_write(priv->regmap, PM805_REG_MIX_EQ_COEF3,
			       pm805_coef_1, sizeof(pm805_coef_1));
	if (ret)
		return ret;

	ret = regmap_raw_write(priv->regmap, PM805_REG_MIX_EQ_COEF3,
			       pm805_coef_2, sizeof(pm805_coef_2));
	if (ret)
		return ret;

	ret = regmap_raw_write(priv->regmap, PM805_REG_MIX_EQ_COEF3,
			       pm805_coef_3, sizeof(pm805_coef_3));
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_VOL_CTRL_PARAM,
				 0xf0, 0x20);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_PDM_SET2, 0x7f, 0x41);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_PDM_SET1, 0xc7, 0xc1);
	if (ret)
		return ret;

	ret = regmap_write(priv->regmap, PM805_REG_VOL_CH3, PM805_VOL_MIN_MUTE);
	if (ret)
		return ret;

	if (priv->pmic_regmap) {
		ret = regmap_update_bits(priv->pmic_regmap,
					 PM822_REG_CLASSD_DRV1, 0x0c, 0x0c);
		if (ret)
			return ret;

		ret = regmap_update_bits(priv->pmic_regmap,
					 PM822_REG_CLASSD_DRV2, 0x60, 0x20);
		if (ret)
			return ret;

		ret = regmap_update_bits(priv->pmic_regmap,
					 PM822_REG_CLASSD_CTRL1, 0xf6, 0xf0);
		if (ret)
			return ret;
		msleep(20);
	}

	priv->playback_active = true;
	ret = pm805_sync_digital_blocks(priv);
	if (ret)
		return ret;

	return pm805_apply_outputs(priv);
}

static int pm805_prepare_capture(struct pm805_codec *priv)
{
	unsigned int adc_set2, dws, adv4, gain_reg, src2;
	int ret;

	if (priv->cap_src == PM805_CAP_HEADSET_MIC) {
		ret = pm805_set_micbias(priv, true);
		if (ret)
			return ret;
	}

	adc_set2 = (priv->cap_src == PM805_CAP_HEADSET_MIC) ? 0x01 : 0x00;
	dws = (priv->cap_src == PM805_CAP_SUB_MIC) ? 0x10 :
	      ((priv->cap_src == PM805_CAP_HEADSET_MIC) ? 0x09 : 0x01);
	adv4 = (priv->cap_src == PM805_CAP_HEADSET_MIC) ? 0x01 : 0x03;
	gain_reg = (priv->cap_src == PM805_CAP_SUB_MIC) ?
		   PM805_REG_ADC_GAIN2 : PM805_REG_ADC_GAIN1;
	src2 = (priv->cap_src == PM805_CAP_SUB_MIC) ? 0x11 : 0x00;

	ret = regmap_update_bits(priv->regmap, PM805_REG_ADC_SET2, 0x0f,
				 adc_set2);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_DWS_SET, 0x7f, dws);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_ADC_SET1, 0x1f, 0x14);
	if (ret)
		return ret;

	ret = regmap_write(priv->regmap, PM805_REG_ADC_ADV_SET2, 0x56);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, PM805_REG_ADC_ADV_SET4,
				 0x0f, adv4);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->regmap, gain_reg, 0x1f,
				 PM805_MIC_GAIN_MAX - priv->mic_gain);
	if (ret)
		return ret;

	ret = regmap_write(priv->regmap, PM805_REG_SRC_SET2, src2);
	if (ret)
		return ret;

	priv->capture_active = true;
	return pm805_sync_digital_blocks(priv);
}

static int pm805_dai_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct pm805_codec *priv = snd_soc_component_get_drvdata(dai->component);
	unsigned int rate = params_rate(params);

	if (rate != 44100 && rate != 48000)
		return -EINVAL;

	if (params_width(params) != 16)
		return -EINVAL;

	mutex_lock(&priv->lock);
	priv->rate = rate;
	mutex_unlock(&priv->lock);

	return 0;
}

static int pm805_dai_prepare(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct pm805_codec *priv = snd_soc_component_get_drvdata(dai->component);
	int ret;

	mutex_lock(&priv->lock);

	ret = pm805_power_up(priv);
	if (ret)
		goto out;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		ret = pm805_prepare_playback(priv);
	else
		ret = pm805_prepare_capture(priv);

out:
	mutex_unlock(&priv->lock);
	/* Let the ADC/SRC DC-blocking filter settle while SSP1 is clocking. */
	if (!ret && substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		msleep(500);
	return ret;
}

static void pm805_dai_shutdown(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct pm805_codec *priv = snd_soc_component_get_drvdata(dai->component);

	mutex_lock(&priv->lock);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		priv->playback_active = false;
		pm805_apply_outputs(priv);
		regmap_update_bits(priv->regmap, PM805_REG_PDM_SET1, 0xc7, 0);
		regmap_update_bits(priv->regmap, PM805_REG_PDM_SET2, 0x7f, 0);
	} else {
		priv->capture_active = false;
		regmap_update_bits(priv->regmap, PM805_REG_DWS_SET, 0x7f, 0);
		regmap_update_bits(priv->regmap, PM805_REG_ADC_ADV_SET4,
				   0x07, 0x02);
		pm805_set_micbias(priv, false);
	}

	if (!priv->playback_active && !priv->capture_active)
		pm805_power_down(priv);
	else
		pm805_sync_digital_blocks(priv);

	mutex_unlock(&priv->lock);
}

static int pm805_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BC_FC)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops pm805_dai_ops = {
	.hw_params	= pm805_dai_hw_params,
	.prepare	= pm805_dai_prepare,
	.shutdown	= pm805_dai_shutdown,
	.set_fmt	= pm805_dai_set_fmt,
};

static struct snd_soc_dai_driver pm805_dai = {
	.name = "88pm805-i2s",
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name	= "Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &pm805_dai_ops,
	.symmetric_rate = 1,
};

/* ALSA Mixer Controls */
static const DECLARE_TLV_DB_SCALE(pm805_vol_tlv, -4550, 50, 0);

static int pm805_spk_sw_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->spk_switch;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_spk_sw_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	bool val = !!ucontrol->value.integer.value[0];
	int ret = 0, changed;

	mutex_lock(&priv->lock);
	changed = (priv->spk_switch != val);
	priv->spk_switch = val;
	if (changed && priv->playback_active)
		ret = pm805_apply_outputs(priv);
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static int pm805_hp_sw_get(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->hp_switch;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_hp_sw_put(struct snd_kcontrol *kcontrol,
			   struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	bool val = !!ucontrol->value.integer.value[0];
	int ret = 0, changed;

	mutex_lock(&priv->lock);
	changed = (priv->hp_switch != val);
	priv->hp_switch = val;
	if (changed && priv->playback_active)
		ret = pm805_apply_outputs(priv);
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static int pm805_spk_vol_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->spk_vol;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_spk_vol_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	long val = ucontrol->value.integer.value[0];
	int ret = 0, changed;

	if (val < 0 || val > PM805_VOL_MAX)
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = (priv->spk_vol != val);
	priv->spk_vol = val;
	if (changed && priv->playback_active && priv->spk_switch)
		ret = regmap_write(priv->regmap, PM805_REG_VOL_CH3,
				   priv->spk_vol + PM805_VOL_OFFSET);
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static int pm805_hp_vol_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->hp_vol;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_hp_vol_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	long val = ucontrol->value.integer.value[0];
	int ret = 0, changed;

	if (val < 0 || val > PM805_VOL_MAX)
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = (priv->hp_vol != val);
	priv->hp_vol = val;
	if (changed && priv->hp_on)
		ret = pm805_set_hp_vol(priv, priv->hp_vol + PM805_VOL_OFFSET);
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static int pm805_mic_gain_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->mic_gain;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_mic_gain_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	long val = ucontrol->value.integer.value[0];
	int ret = 0, changed;

	if (val < 0 || val > PM805_MIC_GAIN_MAX)
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = (priv->mic_gain != val);
	priv->mic_gain = val;
	if (changed && priv->capture_active) {
		unsigned int reg = (priv->cap_src == PM805_CAP_SUB_MIC) ?
				   PM805_REG_ADC_GAIN2 : PM805_REG_ADC_GAIN1;

		ret = regmap_update_bits(priv->regmap, reg, 0x1f,
					 PM805_MIC_GAIN_MAX - priv->mic_gain);
	}
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static const char * const pm805_hp_mux_texts[] = { "Mute", "SDM1", "SDM2" };

static SOC_ENUM_SINGLE_VIRT_DECL(pm805_hp1_mux_enum, pm805_hp_mux_texts);
static SOC_ENUM_SINGLE_VIRT_DECL(pm805_hp2_mux_enum, pm805_hp_mux_texts);

static int pm805_hp1_mux_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.enumerated.item[0] = priv->hp1_mux;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_hp1_mux_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	unsigned int val = ucontrol->value.enumerated.item[0];
	int ret = 0, changed;

	if (val >= ARRAY_SIZE(pm805_hp_mux_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = (priv->hp1_mux != val);
	priv->hp1_mux = val;
	if (changed && priv->hp_on)
		ret = regmap_write(priv->regmap, PM805_REG_HP_SET,
				   pm805_hp_reg_val(priv));
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static int pm805_hp2_mux_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.enumerated.item[0] = priv->hp2_mux;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_hp2_mux_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	unsigned int val = ucontrol->value.enumerated.item[0];
	int ret = 0, changed;

	if (val >= ARRAY_SIZE(pm805_hp_mux_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = (priv->hp2_mux != val);
	priv->hp2_mux = val;
	if (changed && priv->hp_on)
		ret = regmap_write(priv->regmap, PM805_REG_HP_SET,
				   pm805_hp_reg_val(priv));
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static const char * const pm805_cap_src_texts[] = {
	"Main Mic", "Sub Mic", "Headset Mic"
};

static SOC_ENUM_SINGLE_VIRT_DECL(pm805_cap_src_enum, pm805_cap_src_texts);

static int pm805_cap_src_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);

	mutex_lock(&priv->lock);
	ucontrol->value.enumerated.item[0] = priv->cap_src;
	mutex_unlock(&priv->lock);
	return 0;
}

static int pm805_cap_src_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *comp = snd_kcontrol_chip(kcontrol);
	struct pm805_codec *priv = snd_soc_component_get_drvdata(comp);
	unsigned int val = ucontrol->value.enumerated.item[0];
	int ret = 0, changed;

	if (val >= ARRAY_SIZE(pm805_cap_src_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = (priv->cap_src != val);
	priv->cap_src = val;
	if (changed && priv->capture_active)
		ret = pm805_prepare_capture(priv);
	mutex_unlock(&priv->lock);

	return ret ? ret : changed;
}

static const struct snd_kcontrol_new pm805_controls[] = {
	SOC_SINGLE_BOOL_EXT("Speaker Playback Switch", 0,
			    pm805_spk_sw_get, pm805_spk_sw_put),
	SOC_SINGLE_EXT_TLV("Speaker Playback Volume", SND_SOC_NOPM, 0,
			   PM805_VOL_MAX, 0,
			   pm805_spk_vol_get, pm805_spk_vol_put,
			   pm805_vol_tlv),
	SOC_SINGLE_BOOL_EXT("Headphone Playback Switch", 0,
			    pm805_hp_sw_get, pm805_hp_sw_put),
	SOC_SINGLE_EXT_TLV("Headphone Playback Volume", SND_SOC_NOPM, 0,
			   PM805_VOL_MAX, 0,
			   pm805_hp_vol_get, pm805_hp_vol_put,
			   pm805_vol_tlv),
	SOC_ENUM_EXT("HP1 Input Mux", pm805_hp1_mux_enum,
		     pm805_hp1_mux_get, pm805_hp1_mux_put),
	SOC_ENUM_EXT("HP2 Input Mux", pm805_hp2_mux_enum,
		     pm805_hp2_mux_get, pm805_hp2_mux_put),
	SOC_ENUM_EXT("Capture Source", pm805_cap_src_enum,
		     pm805_cap_src_get, pm805_cap_src_put),
	SOC_SINGLE_EXT("Mic Capture Volume", SND_SOC_NOPM, 0,
		       PM805_MIC_GAIN_MAX, 0,
		       pm805_mic_gain_get, pm805_mic_gain_put),
};

static const struct snd_soc_dapm_widget pm805_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("SAI1 RX", "Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_OUT("SAI1 TX", "Capture", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_DAC("DAC", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_ADC("ADC", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("SPK"),
	SND_SOC_DAPM_OUTPUT("HP"),
	SND_SOC_DAPM_INPUT("AMIC1"),
	SND_SOC_DAPM_INPUT("AMIC2"),
	SND_SOC_DAPM_INPUT("EXTMIC"),
};

static const struct snd_soc_dapm_route pm805_dapm_routes[] = {
	{ "DAC", NULL, "SAI1 RX" },
	{ "SPK", NULL, "DAC" },
	{ "HP", NULL, "DAC" },
	{ "ADC", NULL, "AMIC1" },
	{ "ADC", NULL, "AMIC2" },
	{ "ADC", NULL, "EXTMIC" },
	{ "SAI1 TX", NULL, "ADC" },
};

static const struct snd_soc_component_driver pm805_component_driver = {
	.controls		= pm805_controls,
	.num_controls		= ARRAY_SIZE(pm805_controls),
	.dapm_widgets		= pm805_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(pm805_dapm_widgets),
	.dapm_routes		= pm805_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(pm805_dapm_routes),
	.endianness		= 1,
};

static void pm805_put_device(void *data)
{
	put_device(data);
}

static int pm805_codec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm805_codec *priv;
	struct device_node *pmic_np;
	unsigned int id = 0;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);

	priv->regmap = dev_get_regmap(dev->parent, NULL);
	if (!priv->regmap)
		return dev_err_probe(dev, -ENODEV, "missing parent regmap\n");

	ret = regmap_read(priv->regmap, PM805_REG_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read codec ID\n");

	/* Optional companion PMIC (e.g., 88PM822) for integrated Class-D amp. */
	pmic_np = of_parse_phandle(dev->of_node, "marvell,pmic", 0);
	if (pmic_np) {
		struct i2c_client *pmic_client;

		pmic_client = of_find_i2c_device_by_node(pmic_np);
		of_node_put(pmic_np);
		if (!pmic_client)
			return -EPROBE_DEFER;

		ret = devm_add_action_or_reset(dev, pm805_put_device,
					       &pmic_client->dev);
		if (ret)
			return ret;

		priv->pmic_regmap = dev_get_regmap(&pmic_client->dev, NULL);
		if (!priv->pmic_regmap)
			return -EPROBE_DEFER;
	}

	priv->micbias = devm_regulator_get_optional(dev, "micbias");
	if (IS_ERR(priv->micbias)) {
		ret = PTR_ERR(priv->micbias);
		if (ret == -ENODEV)
			priv->micbias = NULL;
		else
			return dev_err_probe(dev, ret,
					     "failed to get micbias supply\n");
	}

	/* Chip-generic defaults; board-specific routing belongs in ALSA UCM2. */
	priv->spk_switch = true;
	priv->hp_switch = false;
	priv->spk_vol = 75;
	priv->hp_vol = 55;
	priv->hp1_mux = 1; /* SDM1 */
	priv->hp2_mux = 2; /* SDM2 */
	priv->cap_src = PM805_CAP_MAIN_MIC;
	priv->mic_gain = 18;
	priv->rate = 44100;

	platform_set_drvdata(pdev, priv);

	dev_info(dev, "88PM805 audio codec (id=0x%02x) registered\n", id);

	return devm_snd_soc_register_component(dev, &pm805_component_driver,
					       &pm805_dai, 1);
}

static void pm805_codec_remove(struct platform_device *pdev)
{
	struct pm805_codec *priv = platform_get_drvdata(pdev);

	mutex_lock(&priv->lock);
	pm805_power_down(priv);
	mutex_unlock(&priv->lock);
}

static const struct of_device_id pm805_codec_of_match[] = {
	{ .compatible = "marvell,88pm805-codec" },
	{ }
};
MODULE_DEVICE_TABLE(of, pm805_codec_of_match);

static struct platform_driver pm805_codec_driver = {
	.probe	= pm805_codec_probe,
	.remove	= pm805_codec_remove,
	.driver	= {
		.name		= "88pm80x-codec",
		.of_match_table	= pm805_codec_of_match,
	},
};
module_platform_driver(pm805_codec_driver);

MODULE_DESCRIPTION("Marvell 88PM805 ASoC Audio Codec driver");
MODULE_LICENSE("GPL");
