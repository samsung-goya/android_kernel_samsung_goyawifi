// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988 DROTS thermal sensor driver
 *
 * Copyright (C) 2012 Marvell International Ltd.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel_stat.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reset.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#include "pxa988_thermal_est.h"

#define PXA988_TS_CTRL			0x20
#define PXA988_TS_READ			0x24
#define PXA988_TS_CLR			0x28
#define PXA988_TS_THD			0x2c
#define PXA988_TS_DUR			0x30

/* PXA988_TS_CTRL */
#define TS_CTRL_HW_AUTO_EN		BIT(29)
#define TS_CTRL_OVER_RANGE_RST_EN	BIT(28)
#define TS_CTRL_HIGH_INT_MASK		BIT(26)
#define TS_CTRL_WARNING_MASK		BIT(25)
#define TS_CTRL_ON_INT_MASK		BIT(18)
#define TS_CTRL_TSEN_TEMP_ON		BIT(3)
#define TS_CTRL_RST_N_TSEN		BIT(2)
#define TS_CTRL_TSEN_LOW_RANGE		BIT(1)
#define TS_CTRL_TSEN_CHOP_EN		BIT(0)

/* PXA988_TS_READ */
#define TS_READ_RST_FLAG		BIT(12)
#define TS_READ_WARNING_INT		BIT(9)
#define TS_READ_TS_ON			BIT(4)
#define TS_READ_OUT_DATA_MASK		GENMASK(3, 0)

/* PXA988_TS_CLR */
#define TS_CLR_ON_INT			BIT(4)
#define TS_CLR_OVER_RANGE_INT		BIT(3)
#define TS_CLR_HIGH_INT			BIT(2)
#define TS_CLR_WARNING_INT		BIT(1)
#define TS_CLR_RST_FLAG			BIT(0)
#define TS_CLR_ALL_INTS			(TS_CLR_ON_INT | TS_CLR_OVER_RANGE_INT | \
					 TS_CLR_HIGH_INT | TS_CLR_WARNING_INT)

/* PXA988_TS_THD */
#define TS_THD_HIGH_MASK		GENMASK(7, 4)
#define TS_THD_WARNING_MASK		GENMASK(3, 0)

#define PXA988_TEMP_BASE_MC		80000
#define PXA988_TEMP_STEP_MC		2500
#define PXA988_TEMP_MAX_CODE		15
#define PXA988_GLITCH_INIT_MC		110000
#define PXA988_GLITCH_DELTA_MC		20000
#define PXA988_DUR_2S_TICKS		64000
#define PXA988_POLL_INTERVAL_US		20000
#define PXA988_POLL_TIMEOUT_US		500000

struct pxa988_thermal_priv {
	struct device *dev;
	void __iomem *base;
	struct clk *clk;
	struct reset_control *rst;
	struct thermal_zone_device *tzd;
	struct thermal_zone_device *board_tz;
	struct thermal_zone_device *amb_tz;
	const char *board_tz_name;
	const char *amb_tz_name;
	struct delayed_work ref_work;
	struct pxa988_thermal_est est;
	u64 prev_busy_ns;
	u64 prev_total_ns;
	bool have_cpu_stat;
	struct mutex lock;	/* Protects register access and estimator state */
	int last_temp;
	bool have_last_temp;
};

static u8 pxa988_gray_decode(u8 gray)
{
	u8 bin = gray & 0xf;

	bin ^= bin >> 2;
	bin ^= bin >> 1;
	return bin & 0xf;
}

static u8 pxa988_gray_encode(u8 bin)
{
	return (bin ^ (bin >> 1)) & 0xf;
}

static int pxa988_code_to_temp(u32 reg)
{
	u8 gray = FIELD_GET(TS_READ_OUT_DATA_MASK, reg);

	return pxa988_gray_decode(gray) * PXA988_TEMP_STEP_MC + PXA988_TEMP_BASE_MC;
}

static u8 pxa988_temp_to_gray(int temp_mc)
{
	int bin;

	if (temp_mc <= PXA988_TEMP_BASE_MC)
		return 0;

	bin = DIV_ROUND_UP(temp_mc - PXA988_TEMP_BASE_MC, PXA988_TEMP_STEP_MC);
	bin = clamp(bin, 0, PXA988_TEMP_MAX_CODE);
	return pxa988_gray_encode(bin);
}

static void pxa988_thermal_hw_init(struct pxa988_thermal_priv *priv)
{
	u32 reg;

	reg = readl(priv->base + PXA988_TS_READ);
	if (reg & TS_READ_RST_FLAG) {
		writel(TS_CLR_RST_FLAG, priv->base + PXA988_TS_CLR);
		dev_warn(priv->dev, "thermal reset flag set on boot (0x%08x)\n", reg);
	}

	writel(TS_CLR_ALL_INTS, priv->base + PXA988_TS_CLR);
	writel(PXA988_DUR_2S_TICKS, priv->base + PXA988_TS_DUR);

	/*
	 * Never set TS_CTRL_OVER_RANGE_RST_EN or TS_CTRL_HW_AUTO_EN on
	 * PXA988/PXA986: EMEI-251 causes a false over-range reading after
	 * reset/clock-on, which would immediately trigger a hardware reset.
	 */
	reg = readl(priv->base + PXA988_TS_CTRL);
	reg &= ~(TS_CTRL_HW_AUTO_EN | TS_CTRL_OVER_RANGE_RST_EN |
		 TS_CTRL_TSEN_LOW_RANGE | TS_CTRL_ON_INT_MASK |
		 TS_CTRL_WARNING_MASK | TS_CTRL_HIGH_INT_MASK |
		 TS_CTRL_RST_N_TSEN | TS_CTRL_TSEN_TEMP_ON);
	reg |= TS_CTRL_TSEN_CHOP_EN;
	writel(reg, priv->base + PXA988_TS_CTRL);

	reg |= TS_CTRL_RST_N_TSEN;
	writel(reg, priv->base + PXA988_TS_CTRL);

	reg |= TS_CTRL_TSEN_TEMP_ON;
	writel(reg, priv->base + PXA988_TS_CTRL);
}

static void pxa988_thermal_reset(struct pxa988_thermal_priv *priv)
{
	u32 reg;

	reg = readl(priv->base + PXA988_TS_CTRL);
	reg &= ~(TS_CTRL_RST_N_TSEN | TS_CTRL_TSEN_TEMP_ON);
	writel(reg, priv->base + PXA988_TS_CTRL);

	msleep(20);

	reg |= TS_CTRL_RST_N_TSEN | TS_CTRL_TSEN_TEMP_ON;
	writel(reg, priv->base + PXA988_TS_CTRL);
}

static int pxa988_sample_range(struct pxa988_thermal_priv *priv,
			       bool low_range, u32 *out_reg)
{
	u32 ctrl;

	ctrl = readl(priv->base + PXA988_TS_CTRL);
	ctrl &= ~(TS_CTRL_HW_AUTO_EN | TS_CTRL_OVER_RANGE_RST_EN |
		  TS_CTRL_TSEN_LOW_RANGE | TS_CTRL_TSEN_TEMP_ON);
	ctrl |= TS_CTRL_RST_N_TSEN | TS_CTRL_TSEN_CHOP_EN;
	if (low_range)
		ctrl |= TS_CTRL_TSEN_LOW_RANGE;

	writel(ctrl, priv->base + PXA988_TS_CTRL);
	usleep_range(5000, 6000);

	ctrl |= TS_CTRL_TSEN_TEMP_ON;
	writel(ctrl, priv->base + PXA988_TS_CTRL);
	usleep_range(10000, 12000);

	return readl_poll_timeout(priv->base + PXA988_TS_READ, *out_reg,
				  *out_reg & TS_READ_TS_ON,
				  10000, PXA988_POLL_TIMEOUT_US);
}

static void pxa988_restore_high_range(struct pxa988_thermal_priv *priv)
{
	u32 ctrl;

	ctrl = readl(priv->base + PXA988_TS_CTRL);
	ctrl &= ~(TS_CTRL_HW_AUTO_EN | TS_CTRL_OVER_RANGE_RST_EN |
		  TS_CTRL_TSEN_LOW_RANGE | TS_CTRL_TSEN_TEMP_ON);
	ctrl |= TS_CTRL_RST_N_TSEN | TS_CTRL_TSEN_CHOP_EN;
	writel(ctrl, priv->base + PXA988_TS_CTRL);
	usleep_range(5000, 6000);

	ctrl |= TS_CTRL_TSEN_TEMP_ON;
	writel(ctrl, priv->base + PXA988_TS_CTRL);
}

static int pxa988_read_low_bin(struct pxa988_thermal_priv *priv)
{
	u32 reg;
	int ret, low_bin;

	ret = pxa988_sample_range(priv, true, &reg);
	low_bin = ret ? -1 : pxa988_gray_decode(FIELD_GET(TS_READ_OUT_DATA_MASK, reg));

	/* Always leave hardware in high-range mode for threshold IRQs */
	pxa988_restore_high_range(priv);

	return low_bin;
}

static unsigned int pxa988_sample_cpu_util_pm(struct pxa988_thermal_priv *priv)
{
	u64 busy_ns = 0, total_ns = 0;
	u64 d_busy, d_total;
	unsigned int cpu;

	for_each_online_cpu(cpu) {
		const struct kernel_cpustat *kcs = &kcpustat_cpu(cpu);
		u64 user = kcs->cpustat[CPUTIME_USER];
		u64 nice = kcs->cpustat[CPUTIME_NICE];
		u64 sys = kcs->cpustat[CPUTIME_SYSTEM];
		u64 irq = kcs->cpustat[CPUTIME_IRQ];
		u64 softirq = kcs->cpustat[CPUTIME_SOFTIRQ];
		u64 idle = kcs->cpustat[CPUTIME_IDLE];
		u64 iowait = kcs->cpustat[CPUTIME_IOWAIT];
		u64 b = user + nice + sys + irq + softirq;

		busy_ns += b;
		total_ns += b + idle + iowait;
	}

	if (!priv->have_cpu_stat) {
		priv->prev_busy_ns = busy_ns;
		priv->prev_total_ns = total_ns;
		priv->have_cpu_stat = true;
		return 0;
	}

	d_busy = busy_ns - priv->prev_busy_ns;
	d_total = total_ns - priv->prev_total_ns;
	priv->prev_busy_ns = busy_ns;
	priv->prev_total_ns = total_ns;

	if (!d_total)
		return 0;

	return (unsigned int)min_t(u64, 1000, div64_u64(d_busy * 1000, d_total));
}

static unsigned int pxa988_sample_freq_ratio_pm(void)
{
	unsigned int cur_khz = cpufreq_quick_get(0);
	unsigned int max_khz = cpufreq_quick_get_max(0);

	if (!cur_khz || !max_khz)
		return 1000;

	return min_t(unsigned int, 1000, (cur_khz * 1000U) / max_khz);
}

static void pxa988_ref_lookup_work(struct work_struct *work)
{
	struct pxa988_thermal_priv *priv =
		container_of(work, struct pxa988_thermal_priv, ref_work.work);
	struct thermal_zone_device *tz;
	bool pending = false;

	/*
	 * Resolve optional reference zones from workqueue context so we never
	 * acquire thermal_list_lock inside .get_temp() callbacks.
	 */
	if (priv->board_tz_name && !READ_ONCE(priv->board_tz)) {
		tz = thermal_zone_get_zone_by_name(priv->board_tz_name);
		if (!IS_ERR(tz))
			WRITE_ONCE(priv->board_tz, tz);
		else
			pending = true;
	}

	if (priv->amb_tz_name && !READ_ONCE(priv->amb_tz)) {
		tz = thermal_zone_get_zone_by_name(priv->amb_tz_name);
		if (!IS_ERR(tz))
			WRITE_ONCE(priv->amb_tz, tz);
		else
			pending = true;
	}

	if (pending)
		schedule_delayed_work(&priv->ref_work, msecs_to_jiffies(1000));
}

static void pxa988_cancel_ref_work(void *data)
{
	struct pxa988_thermal_priv *priv = data;

	cancel_delayed_work_sync(&priv->ref_work);
}

static bool pxa988_read_ref_zone(struct thermal_zone_device *tz, int *temp_mc)
{
	if (!tz)
		return false;

	return !thermal_zone_get_temp(tz, temp_mc);
}

static int pxa988_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct pxa988_thermal_priv *priv = thermal_zone_device_priv(tz);
	u32 reg;
	int val, high_bin, low_bin = -1, ret;
	int board_mc = 0, amb_mc = 0;
	bool has_board = false, has_amb = false;
	unsigned int util_pm = 0, freq_pm = 1000;

	/* Read already-resolved reference zones outside priv->lock */
	has_board = pxa988_read_ref_zone(READ_ONCE(priv->board_tz), &board_mc);
	has_amb = pxa988_read_ref_zone(READ_ONCE(priv->amb_tz), &amb_mc);

	mutex_lock(&priv->lock);

	ret = pxa988_sample_range(priv, false, &reg);
	if (ret) {
		pxa988_restore_high_range(priv);
		mutex_unlock(&priv->lock);
		return ret;
	}

	high_bin = pxa988_gray_decode(FIELD_GET(TS_READ_OUT_DATA_MASK, reg));
	val = pxa988_code_to_temp(reg);

	/*
	 * Workaround for EMEI-251 silicon erratum: after reset/clock-gate,
	 * the first reading can report a false high temperature.
	 */
	if (!priv->have_last_temp) {
		if (val >= PXA988_GLITCH_INIT_MC) {
			pxa988_thermal_reset(priv);
			high_bin = 0;
			val = PXA988_TEMP_BASE_MC;
		} else {
			priv->last_temp = val;
			priv->have_last_temp = true;
		}
	} else if (abs(val - max(priv->last_temp, PXA988_TEMP_BASE_MC)) >
		   PXA988_GLITCH_DELTA_MC && high_bin >= 1) {
		pxa988_thermal_reset(priv);
		val = priv->last_temp;
		*temp = val;
		mutex_unlock(&priv->lock);
		return 0;
	}
	priv->last_temp = val;

	/*
	 * When high-range saturates at code 0 (<= 80 C), briefly query
	 * low-range mode and fuse with optional board/ambient thermistors.
	 */
	if (high_bin == 0) {
		low_bin = pxa988_read_low_bin(priv);
		util_pm = pxa988_sample_cpu_util_pm(priv);
		freq_pm = pxa988_sample_freq_ratio_pm();
		val = pxa988_thermal_est_update(&priv->est, high_bin, low_bin,
						has_board, board_mc,
						has_amb, amb_mc,
						util_pm, freq_pm);
	} else {
		val = pxa988_thermal_est_update(&priv->est, high_bin, -1,
						has_board, board_mc,
						has_amb, amb_mc,
						util_pm, freq_pm);
	}

	priv->last_temp = val;
	*temp = val;
	mutex_unlock(&priv->lock);

	return 0;
}

static int pxa988_thermal_set_trips(struct thermal_zone_device *tz, int low, int high)
{
	struct pxa988_thermal_priv *priv = thermal_zone_device_priv(tz);
	u32 ctrl, thd;

	mutex_lock(&priv->lock);

	ctrl = readl(priv->base + PXA988_TS_CTRL);
	thd = readl(priv->base + PXA988_TS_THD);

	if (high == INT_MAX) {
		ctrl &= ~TS_CTRL_WARNING_MASK;
	} else {
		thd &= ~TS_THD_WARNING_MASK;
		thd |= FIELD_PREP(TS_THD_WARNING_MASK, pxa988_temp_to_gray(high));
		ctrl |= TS_CTRL_WARNING_MASK;
	}

	if (low > PXA988_TEMP_BASE_MC)
		ctrl |= TS_CTRL_ON_INT_MASK;
	else
		ctrl &= ~TS_CTRL_ON_INT_MASK;

	writel(thd, priv->base + PXA988_TS_THD);
	writel(TS_CLR_ALL_INTS, priv->base + PXA988_TS_CLR);
	writel(ctrl, priv->base + PXA988_TS_CTRL);

	mutex_unlock(&priv->lock);

	return 0;
}

static const struct thermal_zone_device_ops pxa988_thermal_ops = {
	.get_temp = pxa988_thermal_get_temp,
	.set_trips = pxa988_thermal_set_trips,
};

static irqreturn_t pxa988_thermal_irq_thread(int irq, void *data)
{
	struct pxa988_thermal_priv *priv = data;
	u32 ctrl, read_val;

	mutex_lock(&priv->lock);
	read_val = readl(priv->base + PXA988_TS_READ);
	if (read_val & TS_READ_WARNING_INT) {
		ctrl = readl(priv->base + PXA988_TS_CTRL);
		ctrl &= ~TS_CTRL_WARNING_MASK;
		writel(ctrl, priv->base + PXA988_TS_CTRL);
	}
	writel(TS_CLR_ALL_INTS, priv->base + PXA988_TS_CLR);
	mutex_unlock(&priv->lock);

	if (priv->tzd)
		thermal_zone_device_update(priv->tzd, THERMAL_EVENT_UNSPECIFIED);

	return IRQ_HANDLED;
}

static int pxa988_thermal_probe(struct platform_device *pdev)
{
	struct pxa988_thermal_priv *priv;
	int irq, ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;
	mutex_init(&priv->lock);
	INIT_DELAYED_WORK(&priv->ref_work, pxa988_ref_lookup_work);
	pxa988_thermal_est_init(&priv->est);

	of_property_read_string(pdev->dev.of_node, "marvell,board-thermal-zone",
				&priv->board_tz_name);
	of_property_read_string(pdev->dev.of_node, "marvell,ambient-thermal-zone",
				&priv->amb_tz_name);

	ret = devm_add_action_or_reset(&pdev->dev, pxa988_cancel_ref_work, priv);
	if (ret)
		return ret;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->clk = devm_clk_get_enabled(&pdev->dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(priv->clk),
				     "failed to get/enable thermal clock\n");

	priv->rst = devm_reset_control_get_optional_exclusive(&pdev->dev, NULL);
	if (IS_ERR(priv->rst))
		return dev_err_probe(&pdev->dev, PTR_ERR(priv->rst),
				     "failed to get thermal reset\n");

	ret = reset_control_deassert(priv->rst);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to deassert thermal reset\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	platform_set_drvdata(pdev, priv);
	pxa988_thermal_hw_init(priv);

	ret = devm_request_threaded_irq(&pdev->dev, irq, NULL,
					pxa988_thermal_irq_thread,
					IRQF_ONESHOT, dev_name(&pdev->dev),
					priv);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "failed to request thermal IRQ\n");

	priv->tzd = devm_thermal_of_zone_register(&pdev->dev, 0, priv,
						  &pxa988_thermal_ops);
	if (IS_ERR(priv->tzd))
		return dev_err_probe(&pdev->dev, PTR_ERR(priv->tzd),
				     "failed to register thermal zone\n");

	if (priv->board_tz_name || priv->amb_tz_name)
		schedule_delayed_work(&priv->ref_work, msecs_to_jiffies(500));

	return 0;
}

static int pxa988_thermal_suspend(struct device *dev)
{
	struct pxa988_thermal_priv *priv = dev_get_drvdata(dev);

	clk_disable_unprepare(priv->clk);
	return 0;
}

static int pxa988_thermal_resume(struct device *dev)
{
	struct pxa988_thermal_priv *priv = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	ret = reset_control_deassert(priv->rst);
	if (ret) {
		clk_disable_unprepare(priv->clk);
		return ret;
	}

	mutex_lock(&priv->lock);
	pxa988_thermal_hw_init(priv);
	mutex_unlock(&priv->lock);

	if (priv->tzd)
		thermal_zone_device_update(priv->tzd, THERMAL_EVENT_UNSPECIFIED);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pxa988_thermal_pm_ops,
				pxa988_thermal_suspend, pxa988_thermal_resume);

static const struct of_device_id pxa988_thermal_of_match[] = {
	{ .compatible = "marvell,pxa988-thermal" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa988_thermal_of_match);

static struct platform_driver pxa988_thermal_driver = {
	.probe = pxa988_thermal_probe,
	.driver = {
		.name = "pxa988-thermal",
		.of_match_table = pxa988_thermal_of_match,
		.pm = pm_sleep_ptr(&pxa988_thermal_pm_ops),
	},
};
module_platform_driver(pxa988_thermal_driver);

MODULE_DESCRIPTION("Marvell PXA988 DROTS thermal sensor driver");
MODULE_LICENSE("GPL");
