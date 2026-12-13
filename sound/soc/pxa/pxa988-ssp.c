// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986/PXA1088 SSP1 HiFi I2S + ASRAM/SQU TDMA ASoC driver
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dmaengine.h>
#include <linux/genalloc.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#include <sound/core.h>
#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define SSP_SSCR0		0x00
#define SSP_SSCR1		0x04
#define SSP_SSSR		0x08
#define SSP_SSDR		0x10
#define SSP_SSPSP		0x2c
#define SSP_SSTSA		0x30
#define SSP_SSRSA		0x34

#define SSCR0_SSE		BIT(7)
#define SSCR0_I2S_MASTER	0x41d0003f

#define SSCR1_I2S_BASE		0x00801dc0
#define SSCR1_RSRE		BIT(20)
#define SSCR1_TSRE		BIT(21)

#define SSSR_RNE		BIT(3)
#define SSSR_ROR		BIT(7)

#define SSPSP_I2S_STEREO	0x02100004
#define SSP_TDM_SLOTS_STEREO	0x03

/* Two 16 KiB ring buffers fit in 42.5 KiB ASRAM with room for SQU descriptors. */
#define PXA988_SSP_BUF_BYTES	16384

struct pxa988_ssp_stream {
	struct dma_chan *chan;
	void *buf;
	dma_addr_t buf_addr;
};

struct pxa988_ssp {
	struct device *dev;
	void __iomem *base;
	phys_addr_t phys_base;
	struct clk *apbc_clk;
	struct clk *isccr_clk;
	struct clk *squ_clk;
	struct reset_control *rst;
	struct gen_pool *asram_pool;
	struct pxa988_ssp_stream stream[2];
	spinlock_t lock;
	unsigned int active_streams;
	unsigned int running_mask;
	unsigned int configured_rate;
};

static const struct snd_pcm_hardware pxa988_ssp_pcm_hw = {
	.info			= SNDRV_PCM_INFO_INTERLEAVED,
	.formats		= SNDRV_PCM_FMTBIT_S16_LE,
	.rates			= SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
	.rate_min		= 44100,
	.rate_max		= 48000,
	.channels_min		= 2,
	.channels_max		= 2,
	.buffer_bytes_max	= PXA988_SSP_BUF_BYTES,
	.period_bytes_min	= 1024,
	.period_bytes_max	= 4096,
	.periods_min		= 2,
	.periods_max		= 16,
	.fifo_size		= 32,
};

static int pxa988_ssp_dai_startup(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct pxa988_ssp *priv = snd_soc_dai_get_drvdata(dai);
	int ret;

	if (priv->active_streams == 0) {
		ret = clk_prepare_enable(priv->squ_clk);
		if (ret)
			return ret;

		ret = clk_prepare_enable(priv->apbc_clk);
		if (ret)
			goto err_squ;

		if (priv->rst) {
			reset_control_assert(priv->rst);
			udelay(10);
			reset_control_deassert(priv->rst);
			udelay(10);
		}

		ret = clk_prepare_enable(priv->isccr_clk);
		if (ret)
			goto err_apbc;
	}

	priv->active_streams++;
	return 0;

err_apbc:
	clk_disable_unprepare(priv->apbc_clk);
err_squ:
	clk_disable_unprepare(priv->squ_clk);
	return ret;
}

static void pxa988_ssp_dai_shutdown(struct snd_pcm_substream *substream,
				    struct snd_soc_dai *dai)
{
	struct pxa988_ssp *priv = snd_soc_dai_get_drvdata(dai);
	unsigned long flags;

	if (priv->active_streams == 0)
		return;

	priv->active_streams--;
	if (priv->active_streams == 0) {
		spin_lock_irqsave(&priv->lock, flags);
		writel_relaxed(SSCR1_I2S_BASE, priv->base + SSP_SSCR1);
		writel_relaxed(readl_relaxed(priv->base + SSP_SSCR0) & ~SSCR0_SSE,
			       priv->base + SSP_SSCR0);
		spin_unlock_irqrestore(&priv->lock, flags);

		clk_disable_unprepare(priv->isccr_clk);
		clk_disable_unprepare(priv->apbc_clk);
		clk_disable_unprepare(priv->squ_clk);
		priv->configured_rate = 0;
	}
}

static int pxa988_ssp_dai_hw_params(struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params,
				    struct snd_soc_dai *dai)
{
	struct pxa988_ssp *priv = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned long bclk, rounded;
	unsigned long flags;
	int ret;

	if (params_format(params) != SNDRV_PCM_FORMAT_S16_LE ||
	    params_channels(params) != 2)
		return -EINVAL;

	if (priv->configured_rate && priv->configured_rate != rate)
		return -EBUSY;

	if (!priv->configured_rate) {
		bclk = (unsigned long)rate * 32;
		rounded = clk_round_rate(priv->isccr_clk, bclk);
		ret = clk_set_rate(priv->isccr_clk, rounded);
		if (ret)
			return ret;

		spin_lock_irqsave(&priv->lock, flags);
		writel_relaxed(SSCR0_I2S_MASTER, priv->base + SSP_SSCR0);
		writel_relaxed(SSCR1_I2S_BASE, priv->base + SSP_SSCR1);
		writel_relaxed(SSPSP_I2S_STEREO, priv->base + SSP_SSPSP);
		writel_relaxed(SSP_TDM_SLOTS_STEREO, priv->base + SSP_SSTSA);
		writel_relaxed(SSP_TDM_SLOTS_STEREO, priv->base + SSP_SSRSA);
		writel_relaxed(readl_relaxed(priv->base + SSP_SSSR),
			       priv->base + SSP_SSSR);
		spin_unlock_irqrestore(&priv->lock, flags);

		priv->configured_rate = rate;
	}

	return 0;
}

static int pxa988_ssp_dai_prepare(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct pxa988_ssp *priv = snd_soc_dai_get_drvdata(dai);
	unsigned long flags;

	/*
	 * Enable SSP clocks during capture prepare so the codec's ADC/SRC
	 * settles before DMA begins capturing samples.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		spin_lock_irqsave(&priv->lock, flags);
		writel_relaxed(readl_relaxed(priv->base + SSP_SSCR0) | SSCR0_SSE,
			       priv->base + SSP_SSCR0);
		spin_unlock_irqrestore(&priv->lock, flags);
	}

	return 0;
}

static int pxa988_ssp_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_INV_MASK) != SND_SOC_DAIFMT_NB_NF)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;

	return 0;
}

static const struct snd_soc_dai_ops pxa988_ssp_dai_ops = {
	.startup	= pxa988_ssp_dai_startup,
	.shutdown	= pxa988_ssp_dai_shutdown,
	.hw_params	= pxa988_ssp_dai_hw_params,
	.prepare	= pxa988_ssp_dai_prepare,
	.set_fmt	= pxa988_ssp_dai_set_fmt,
};

static struct snd_soc_dai_driver pxa988_ssp_dai = {
	.name = "pxa988-ssp-dai",
	.playback = {
		.stream_name	= "SSP Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name	= "SSP Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_44100 | SNDRV_PCM_RATE_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	},
	.ops = &pxa988_ssp_dai_ops,
	.symmetric_rate = 1,
};

static int pxa988_ssp_pcm_new(struct snd_soc_component *component,
			      struct snd_soc_pcm_runtime *rtd)
{
	struct pxa988_ssp *priv = snd_soc_component_get_drvdata(component);
	struct snd_pcm *pcm = rtd->pcm;
	int dir;

	for (dir = 0; dir < 2; dir++) {
		struct snd_pcm_substream *sub = pcm->streams[dir].substream;

		if (!sub)
			continue;

		sub->dma_buffer.dev.type = SNDRV_DMA_TYPE_UNKNOWN;
		sub->dma_buffer.dev.dev = priv->dev;
		sub->dma_buffer.area = priv->stream[dir].buf;
		sub->dma_buffer.addr = priv->stream[dir].buf_addr;
		sub->dma_buffer.bytes = PXA988_SSP_BUF_BYTES;
	}

	return 0;
}

static int pxa988_ssp_pcm_open(struct snd_soc_component *component,
			       struct snd_pcm_substream *substream)
{
	struct pxa988_ssp *priv = snd_soc_component_get_drvdata(component);
	int ret;

	snd_soc_set_runtime_hwparams(substream, &pxa988_ssp_pcm_hw);

	ret = snd_pcm_hw_constraint_integer(substream->runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;

	return snd_dmaengine_pcm_open(substream,
				      priv->stream[substream->stream].chan);
}

static int pxa988_ssp_pcm_close(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	return snd_dmaengine_pcm_close(substream);
}

static int pxa988_ssp_pcm_hw_params(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params)
{
	struct pxa988_ssp *priv = snd_soc_component_get_drvdata(component);
	struct dma_slave_config cfg = {};
	int ret;

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		cfg.direction = DMA_MEM_TO_DEV;
		cfg.dst_addr = priv->phys_base + SSP_SSDR;
		cfg.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		cfg.dst_maxburst = 4;
	} else {
		cfg.direction = DMA_DEV_TO_MEM;
		cfg.src_addr = priv->phys_base + SSP_SSDR;
		cfg.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		cfg.src_maxburst = 4;
	}

	ret = dmaengine_slave_config(priv->stream[substream->stream].chan, &cfg);
	if (ret)
		return ret;

	snd_pcm_set_runtime_buffer(substream, &substream->dma_buffer);
	substream->runtime->dma_bytes = params_buffer_bytes(params);

	return 0;
}

static int pxa988_ssp_pcm_hw_free(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream)
{
	snd_pcm_set_runtime_buffer(substream, NULL);
	return 0;
}

static int pxa988_ssp_pcm_trigger(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream, int cmd)
{
	struct pxa988_ssp *priv = snd_soc_component_get_drvdata(component);
	unsigned long flags;
	unsigned int mask;
	u32 sscr1;
	int ret = 0;

	spin_lock_irqsave(&priv->lock, flags);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
			int i;

			for (i = 0; i < 32 &&
			     (readl_relaxed(priv->base + SSP_SSSR) & SSSR_RNE);
			     i++)
				readl_relaxed(priv->base + SSP_SSDR);
			writel_relaxed(SSSR_ROR, priv->base + SSP_SSSR);
		}

		ret = snd_dmaengine_pcm_trigger(substream, cmd);
		if (ret)
			goto out_unlock;

		mask = priv->running_mask | BIT(substream->stream);
		WRITE_ONCE(priv->running_mask, mask);

		sscr1 = SSCR1_I2S_BASE;
		if (mask & BIT(SNDRV_PCM_STREAM_PLAYBACK))
			sscr1 |= SSCR1_TSRE;
		if (mask & BIT(SNDRV_PCM_STREAM_CAPTURE))
			sscr1 |= SSCR1_RSRE;
		writel_relaxed(sscr1, priv->base + SSP_SSCR1);
		writel_relaxed(readl_relaxed(priv->base + SSP_SSCR0) | SSCR0_SSE,
			       priv->base + SSP_SSCR0);
		break;

	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		mask = priv->running_mask & ~BIT(substream->stream);
		WRITE_ONCE(priv->running_mask, mask);

		sscr1 = SSCR1_I2S_BASE;
		if (mask & BIT(SNDRV_PCM_STREAM_PLAYBACK))
			sscr1 |= SSCR1_TSRE;
		if (mask & BIT(SNDRV_PCM_STREAM_CAPTURE))
			sscr1 |= SSCR1_RSRE;
		writel_relaxed(sscr1, priv->base + SSP_SSCR1);

		ret = snd_dmaengine_pcm_trigger(substream, cmd);
		break;

	default:
		ret = -EINVAL;
		break;
	}

out_unlock:
	spin_unlock_irqrestore(&priv->lock, flags);
	return ret;
}

static snd_pcm_uframes_t
pxa988_ssp_pcm_pointer(struct snd_soc_component *component,
		       struct snd_pcm_substream *substream)
{
	struct pxa988_ssp *priv = snd_soc_component_get_drvdata(component);

	if (!(READ_ONCE(priv->running_mask) & BIT(substream->stream)))
		return 0;

	return snd_dmaengine_pcm_pointer(substream);
}

static int pxa988_ssp_pcm_sync_stop(struct snd_soc_component *component,
				    struct snd_pcm_substream *substream)
{
	struct pxa988_ssp *priv = snd_soc_component_get_drvdata(component);
	unsigned long flags;
	int ret;

	ret = snd_dmaengine_pcm_sync_stop(substream);

	spin_lock_irqsave(&priv->lock, flags);
	if (!priv->running_mask)
		writel_relaxed(readl_relaxed(priv->base + SSP_SSCR0) & ~SSCR0_SSE,
			       priv->base + SSP_SSCR0);
	spin_unlock_irqrestore(&priv->lock, flags);

	return ret;
}

static const struct snd_soc_component_driver pxa988_ssp_component = {
	.name		= "pxa988-ssp",
	.pcm_new	= pxa988_ssp_pcm_new,
	.open		= pxa988_ssp_pcm_open,
	.close		= pxa988_ssp_pcm_close,
	.hw_params	= pxa988_ssp_pcm_hw_params,
	.hw_free	= pxa988_ssp_pcm_hw_free,
	.trigger	= pxa988_ssp_pcm_trigger,
	.pointer	= pxa988_ssp_pcm_pointer,
	.sync_stop	= pxa988_ssp_pcm_sync_stop,
};

static void pxa988_ssp_release_dma(void *data)
{
	dma_release_channel(data);
}

static void pxa988_ssp_release_asram(void *data)
{
	struct pxa988_ssp *priv = data;
	int dir;

	for (dir = 0; dir < 2; dir++) {
		if (priv->stream[dir].buf) {
			gen_pool_free(priv->asram_pool,
				      (unsigned long)priv->stream[dir].buf,
				      PXA988_SSP_BUF_BYTES);
			priv->stream[dir].buf = NULL;
		}
	}
}

static int pxa988_ssp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pxa988_ssp *priv;
	struct resource *res;
	int dir, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	spin_lock_init(&priv->lock);

	priv->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	priv->phys_base = res->start;

	priv->apbc_clk = devm_clk_get(dev, "apbc");
	if (IS_ERR(priv->apbc_clk))
		return dev_err_probe(dev, PTR_ERR(priv->apbc_clk),
				     "failed to get apbc clock\n");

	priv->isccr_clk = devm_clk_get(dev, "isccr");
	if (IS_ERR(priv->isccr_clk))
		return dev_err_probe(dev, PTR_ERR(priv->isccr_clk),
				     "failed to get isccr clock\n");

	priv->squ_clk = devm_clk_get(dev, "squ");
	if (IS_ERR(priv->squ_clk))
		return dev_err_probe(dev, PTR_ERR(priv->squ_clk),
				     "failed to get squ clock\n");

	priv->rst = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(priv->rst))
		return dev_err_probe(dev, PTR_ERR(priv->rst),
				     "failed to get reset control\n");

	priv->asram_pool = of_gen_pool_get(dev->of_node, "asram", 0);
	if (!priv->asram_pool)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "asram pool not available\n");

	ret = devm_add_action_or_reset(dev, pxa988_ssp_release_asram, priv);
	if (ret)
		return ret;

	for (dir = 0; dir < 2; dir++) {
		const char *name = (dir == SNDRV_PCM_STREAM_PLAYBACK) ? "tx" : "rx";
		struct pxa988_ssp_stream *st = &priv->stream[dir];

		st->chan = dma_request_chan(dev, name);
		if (IS_ERR(st->chan))
			return dev_err_probe(dev, PTR_ERR(st->chan),
					     "failed to request %s DMA channel\n",
					     name);

		ret = devm_add_action_or_reset(dev, pxa988_ssp_release_dma,
					       st->chan);
		if (ret)
			return ret;

		st->buf = gen_pool_dma_alloc(priv->asram_pool,
					     PXA988_SSP_BUF_BYTES,
					     &st->buf_addr);
		if (!st->buf)
			return -ENOMEM;

		memset(st->buf, 0, PXA988_SSP_BUF_BYTES);
	}

	platform_set_drvdata(pdev, priv);

	return devm_snd_soc_register_component(dev, &pxa988_ssp_component,
					       &pxa988_ssp_dai, 1);
}

static const struct of_device_id pxa988_ssp_of_match[] = {
	{ .compatible = "marvell,pxa988-ssp-dai" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa988_ssp_of_match);

static struct platform_driver pxa988_ssp_driver = {
	.probe = pxa988_ssp_probe,
	.driver = {
		.name = "pxa988-ssp-dai",
		.of_match_table = pxa988_ssp_of_match,
	},
};
module_platform_driver(pxa988_ssp_driver);

MODULE_DESCRIPTION("Marvell PXA988 SSP HiFi I2S ASoC driver");
MODULE_LICENSE("GPL");
