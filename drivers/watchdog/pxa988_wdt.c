// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 Watchdog & Reboot Driver
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/reboot.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/watchdog.h>

#define TMR_WMER		0x0064
#define TMR_WMR			0x0068
#define TMR_WVR			0x006c
#define TMR_WSR			0x0070
#define TMR_WCR			0x0098
#define TMR_WFAR		0x009c
#define TMR_WSAR		0x00a0

#define TMR_WFAR_KEY		0xbaba
#define TMR_WSAR_KEY		0xeb10
#define TMR_WMER_EN		BIT(0)
#define TMR_WMER_RST_EN		BIT(1)

#define MPMU_WDTPCR		0x0200
#define MPMU_APRR		0x1020
#define MPMU_APRR_WDTR		BIT(4)

#define REG_RTC_BR0		0x0014
#define REBOOT_MAGIC_RECO	0x7265636f	/* "reco" */

#define WDT_RATE_HZ		256
#define WDT_MAX_TIMEOUT		(0xffff / WDT_RATE_HZ)
#define WDT_DEFAULT_TIMEOUT	60
#define WDT_REBOOT_TICKS	0x20		/* ~125 ms */

struct pxa988_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	void __iomem *rtc_base;
	struct regmap *mpmu;
	struct notifier_block reboot_nb;
	spinlock_t lock;
};

static inline void pxa988_wdt_unlock(struct pxa988_wdt *wdt)
{
	writel_relaxed(TMR_WFAR_KEY, wdt->base + TMR_WFAR);
	writel_relaxed(TMR_WSAR_KEY, wdt->base + TMR_WSAR);
}

static void pxa988_wdt_enable_clk(struct pxa988_wdt *wdt)
{
	if (!wdt->mpmu)
		return;

	/* Release WDT from APB reset and enable WDT functional clock */
	regmap_write(wdt->mpmu, MPMU_WDTPCR, 0x7);
	udelay(10);
	regmap_write(wdt->mpmu, MPMU_WDTPCR, 0x3);
	udelay(10);
}

static int pxa988_wdt_start(struct watchdog_device *wdd)
{
	struct pxa988_wdt *wdt = watchdog_get_drvdata(wdd);
	unsigned long flags;
	u32 ticks = wdd->timeout * WDT_RATE_HZ;

	pxa988_wdt_enable_clk(wdt);

	spin_lock_irqsave(&wdt->lock, flags);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x1, wdt->base + TMR_WCR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x0, wdt->base + TMR_WSR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(ticks, wdt->base + TMR_WMR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(TMR_WMER_EN | TMR_WMER_RST_EN, wdt->base + TMR_WMER);

	if (wdt->mpmu)
		regmap_set_bits(wdt->mpmu, MPMU_APRR, MPMU_APRR_WDTR);

	spin_unlock_irqrestore(&wdt->lock, flags);

	return 0;
}

static int pxa988_wdt_stop(struct watchdog_device *wdd)
{
	struct pxa988_wdt *wdt = watchdog_get_drvdata(wdd);
	unsigned long flags;

	spin_lock_irqsave(&wdt->lock, flags);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x1, wdt->base + TMR_WCR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x0, wdt->base + TMR_WMER);

	spin_unlock_irqrestore(&wdt->lock, flags);

	return 0;
}

static int pxa988_wdt_ping(struct watchdog_device *wdd)
{
	struct pxa988_wdt *wdt = watchdog_get_drvdata(wdd);
	unsigned long flags;

	spin_lock_irqsave(&wdt->lock, flags);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x1, wdt->base + TMR_WCR);

	spin_unlock_irqrestore(&wdt->lock, flags);

	return 0;
}

static int pxa988_wdt_set_timeout(struct watchdog_device *wdd,
				  unsigned int timeout)
{
	struct pxa988_wdt *wdt = watchdog_get_drvdata(wdd);
	unsigned long flags;
	u32 ticks = timeout * WDT_RATE_HZ;

	spin_lock_irqsave(&wdt->lock, flags);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x1, wdt->base + TMR_WCR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(ticks, wdt->base + TMR_WMR);

	spin_unlock_irqrestore(&wdt->lock, flags);

	wdd->timeout = timeout;

	return 0;
}

static unsigned int pxa988_wdt_get_timeleft(struct watchdog_device *wdd)
{
	struct pxa988_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 count, match;

	pxa988_wdt_unlock(wdt);
	count = readl_relaxed(wdt->base + TMR_WVR);

	pxa988_wdt_unlock(wdt);
	match = readl_relaxed(wdt->base + TMR_WMR);

	if (match <= count)
		return 0;

	return (match - count) / WDT_RATE_HZ;
}

static int pxa988_wdt_restart(struct watchdog_device *wdd,
			      unsigned long action, void *data)
{
	struct pxa988_wdt *wdt = watchdog_get_drvdata(wdd);

	pxa988_wdt_enable_clk(wdt);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x1, wdt->base + TMR_WCR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(TMR_WMER_EN | TMR_WMER_RST_EN, wdt->base + TMR_WMER);

	if (wdt->mpmu)
		regmap_set_bits(wdt->mpmu, MPMU_APRR, MPMU_APRR_WDTR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(0x0, wdt->base + TMR_WSR);

	pxa988_wdt_unlock(wdt);
	writel_relaxed(WDT_REBOOT_TICKS, wdt->base + TMR_WMR);

	mdelay(1000);

	return 0;
}

static int pxa988_wdt_reboot_notify(struct notifier_block *nb,
				    unsigned long action, void *data)
{
	struct pxa988_wdt *wdt = container_of(nb, struct pxa988_wdt, reboot_nb);
	const char *cmd = data;
	int i;

	if (wdt->rtc_base && cmd && !strcmp(cmd, "recovery")) {
		for (i = 0; i < 10; i++) {
			writel_relaxed(REBOOT_MAGIC_RECO,
				       wdt->rtc_base + REG_RTC_BR0);
			if (readl_relaxed(wdt->rtc_base + REG_RTC_BR0) ==
			    REBOOT_MAGIC_RECO)
				break;
		}
	}

	return NOTIFY_DONE;
}

static const struct watchdog_info pxa988_wdt_info = {
	.options = WDIOF_SETTIMEOUT | WDIOF_MAGICCLOSE | WDIOF_KEEPALIVEPING,
	.identity = "Marvell PXA988 Watchdog",
};

static const struct watchdog_ops pxa988_wdt_ops = {
	.owner = THIS_MODULE,
	.start = pxa988_wdt_start,
	.stop = pxa988_wdt_stop,
	.ping = pxa988_wdt_ping,
	.set_timeout = pxa988_wdt_set_timeout,
	.get_timeleft = pxa988_wdt_get_timeleft,
	.restart = pxa988_wdt_restart,
};

static int pxa988_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *rtc_np;
	struct pxa988_wdt *wdt;
	int ret;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	wdt->mpmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "marvell,mpmu");
	if (IS_ERR(wdt->mpmu))
		return dev_err_probe(dev, PTR_ERR(wdt->mpmu),
				     "Failed to look up MPMU syscon\n");

	rtc_np = of_parse_phandle(dev->of_node, "marvell,rtc", 0);
	if (rtc_np) {
		wdt->rtc_base = of_iomap(rtc_np, 0);
		of_node_put(rtc_np);
	}

	spin_lock_init(&wdt->lock);

	wdt->wdd.info = &pxa988_wdt_info;
	wdt->wdd.ops = &pxa988_wdt_ops;
	wdt->wdd.min_timeout = 1;
	wdt->wdd.max_timeout = WDT_MAX_TIMEOUT;
	wdt->wdd.timeout = WDT_DEFAULT_TIMEOUT;
	wdt->wdd.parent = dev;

	platform_set_drvdata(pdev, wdt);
	watchdog_set_drvdata(&wdt->wdd, wdt);
	watchdog_set_restart_priority(&wdt->wdd, 128);
	watchdog_init_timeout(&wdt->wdd, 0, dev);

	pxa988_wdt_enable_clk(wdt);

	/*
	 * Arm at probe: the core keeps pinging until userspace opens
	 * /dev/watchdog, so a hard CPU/bus hang resets the board.
	 */
	if (of_property_read_bool(dev->of_node, "marvell,always-on")) {
		pxa988_wdt_start(&wdt->wdd);
		set_bit(WDOG_HW_RUNNING, &wdt->wdd.status);
	} else {
		pxa988_wdt_stop(&wdt->wdd);
	}

	wdt->reboot_nb.notifier_call = pxa988_wdt_reboot_notify;
	ret = devm_register_reboot_notifier(dev, &wdt->reboot_nb);
	if (ret)
		return ret;

	return devm_watchdog_register_device(dev, &wdt->wdd);
}

static int pxa988_wdt_suspend(struct device *dev)
{
	struct pxa988_wdt *wdt = dev_get_drvdata(dev);

	if (watchdog_active(&wdt->wdd) || watchdog_hw_running(&wdt->wdd))
		pxa988_wdt_stop(&wdt->wdd);

	return 0;
}

static int pxa988_wdt_resume(struct device *dev)
{
	struct pxa988_wdt *wdt = dev_get_drvdata(dev);

	if (watchdog_active(&wdt->wdd) || watchdog_hw_running(&wdt->wdd))
		pxa988_wdt_start(&wdt->wdd);

	return 0;
}

static DEFINE_NOIRQ_DEV_PM_OPS(pxa988_wdt_pm_ops,
			       pxa988_wdt_suspend, pxa988_wdt_resume);

static const struct of_device_id pxa988_wdt_of_match[] = {
	{ .compatible = "marvell,pxa988-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa988_wdt_of_match);

static struct platform_driver pxa988_wdt_driver = {
	.probe = pxa988_wdt_probe,
	.driver = {
		.name = "pxa988-wdt",
		.of_match_table = pxa988_wdt_of_match,
		.pm = pm_sleep_ptr(&pxa988_wdt_pm_ops),
	},
};
module_platform_driver(pxa988_wdt_driver);

MODULE_DESCRIPTION("Marvell PXA988/PXA986 Watchdog and Reboot Driver");
MODULE_LICENSE("GPL");
