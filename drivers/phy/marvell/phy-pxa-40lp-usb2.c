// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell PXA988/PXA986 40nm LP USB 2.0 PHY driver
 *
 * Based on Marvell vendor phy-mv-usb2.c for 40nm LP UTMI+ PHY.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

/* 40LP UTMI+ PHY registers */
#define PXA_40LP_PHY_PLL0		0x04
#define PXA_40LP_PHY_PLL1		0x08
#define PXA_40LP_PHY_TX0		0x10
#define PXA_40LP_PHY_TX1		0x14
#define PXA_40LP_PHY_TX2		0x18
#define PXA_40LP_PHY_RX0		0x20
#define PXA_40LP_PHY_RX1		0x24
#define PXA_40LP_PHY_RX2		0x28
#define PXA_40LP_PHY_ANA0		0x30
#define PXA_40LP_PHY_ANA1		0x34
#define PXA_40LP_PHY_DIG0		0x3c
#define PXA_40LP_PHY_DIG1		0x40
#define PXA_40LP_PHY_CHARGE0		0x58
#define PXA_40LP_PHY_OTG		0x5c
#define PXA_40LP_PHY_CTRL		0x104

/* PLL0 (26 MHz reference clock -> 480 MHz) */
#define PLL0_PLLVDD18(x)		(((x) & 0x3) << 14)
#define PLL0_REFDIV(x)			(((x) & 0x1f) << 9)
#define PLL0_FBDIV(x)			(((x) & 0x1ff) << 0)

/* PLL1 */
#define PLL1_PLL_READY			BIT(15)
#define PLL1_CONTROL_BY_PIN		BIT(14)
#define PLL1_PU_PLL			BIT(13)
#define PLL1_LOCK_BYPASS		BIT(12)
#define PLL1_ICP(x)			(((x) & 0x7) << 8)
#define PLL1_KVCO(x)			(((x) & 0x7) << 4)
#define PLL1_VCOCAL_START		BIT(2)
#define PLL1_PLLCAL12(x)		(((x) & 0x3) << 0)

/* TX0 / TX1 / TX2 */
#define TX0_RCAL_START			BIT(13)
#define TX0_IMPCAL_VTH(x)		(((x) & 0x7) << 8)
#define TX0_EXT_HS_RCAL(x)		(((x) & 0xf) << 4)
#define TX0_EXT_FS_RCAL(x)		(((x) & 0xf) << 0)

#define TX1_TXVDD15(x)			(((x) & 0x3) << 10)
#define TX1_TXVDD12(x)			(((x) & 0x3) << 8)
#define TX1_LOWVDD_EN			BIT(7)
#define TX1_AMP(x)			(((x) & 0x7) << 4)
#define TX1_CK60_PHSEL(x)		(((x) & 0xf) << 0)

#define TX2_DRV_SLEWRATE(x)		(((x) & 0x3) << 10)
#define TX2_IMP_CAL_DLY(x)		(((x) & 0x3) << 8)
#define TX2_FSDRV_EN(x)			(((x) & 0xf) << 4)
#define TX2_HSDRV_EN(x)			(((x) & 0xf) << 0)

/* RX0 / RX1 / RX2 */
#define RX0_PHASE_FREEZE_DLY		BIT(15)
#define RX0_ACQ_LENGTH(x)		(((x) & 0x3) << 12)
#define RX0_SQ_LENGTH(x)		(((x) & 0x3) << 10)
#define RX0_DISCON_THRESH(x)		(((x) & 0x3) << 8)
#define RX0_SQ_THRESH(x)		(((x) & 0xf) << 4)
#define RX0_INTPI(x)			(((x) & 0x3) << 0)

#define RX1_EARLY_VOS_ON_EN		BIT(13)
#define RX1_RXDATA_BLOCK_EN		BIT(12)
#define RX1_EDGE_DET_EN			BIT(11)
#define RX1_RXDATA_BLOCK_LENGTH(x)	(((x) & 0x3) << 6)
#define RX1_EDGE_DET_SEL(x)		(((x) & 0x3) << 4)
#define RX1_S2TO3_DLY_SEL(x)		(((x) & 0x3) << 0)

#define RX2_USQ_FILTER			BIT(8)
#define RX2_RXVDD18(x)			(((x) & 0x3) << 2)
#define RX2_RXVDD12(x)			(((x) & 0x3) << 0)

/* ANA0 / ANA1 */
#define ANA0_BG_VSEL(x)			(((x) & 0x3) << 8)
#define ANA0_TOPVDD18(x)		(((x) & 0x3) << 4)

#define ANA1_PU_ANA			BIT(14)
#define ANA1_SEL_LPFR			BIT(12)
#define ANA1_V2I(x)			(((x) & 0x7) << 8)
#define ANA1_R_ROTATE_SEL		BIT(7)

/* DIG0 / DIG1 */
#define DIG0_FS_EOP_MODE		BIT(13)
#define DIG0_FORCE_END_EN		BIT(10)
#define DIG0_SYNCDET_WINDOW_EN		BIT(8)
#define DIG0_CLK_SUSPEND_EN		BIT(7)
#define DIG0_FIFO_FILL_NUM(x)		(((x) & 0xf) << 0)

#define DIG1_FS_RX_ERROR_MODE2		BIT(15)
#define DIG1_FS_RX_ERROR_MODE1		BIT(14)
#define DIG1_FS_RX_ERROR_MODE		BIT(13)
#define DIG1_ARC_DPDM_MODE		BIT(10)

/* OTG */
#define OTG_PU				BIT(3)

/* PHY_CTRL (0x104) */
#define PHY_CTRL_PU_PLL			BIT(1)
#define PHY_CTRL_PU			BIT(0)
#define PHY_CTRL_DEFAULT		0x10901003

struct pxa_40lp_usb_phy {
	struct device		*dev;
	void __iomem		*base;
	struct clk		*clk;
	struct regulator	*supply;
};

static int pxa_40lp_usb_phy_init(struct phy *phy)
{
	struct pxa_40lp_usb_phy *priv = phy_get_drvdata(phy);
	void __iomem *base = priv->base;
	u16 val16;
	u32 val32;
	int ret;

	if (priv->supply) {
		ret = regulator_enable(priv->supply);
		if (ret) {
			dev_err(priv->dev, "failed to enable phy supply: %d\n",
				ret);
			return ret;
		}
	}

	ret = clk_prepare_enable(priv->clk);
	if (ret) {
		dev_err(priv->dev, "failed to enable usb clock: %d\n", ret);
		goto err_supply;
	}

	/* Power up PHY and PLL via PHY_CTRL */
	val32 = readl(base + PXA_40LP_PHY_CTRL);
	writel(val32 | PHY_CTRL_DEFAULT, base + PXA_40LP_PHY_CTRL);

	/* Program 26 MHz reference clock PLL dividers */
	writew(PLL0_PLLVDD18(0x1) | PLL0_REFDIV(0xd) | PLL0_FBDIV(0xf0),
	       base + PXA_40LP_PHY_PLL0);
	writew(PLL1_PU_PLL | PLL1_LOCK_BYPASS | PLL1_ICP(0x1) |
	       PLL1_KVCO(0x3) | PLL1_PLLCAL12(0x3),
	       base + PXA_40LP_PHY_PLL1);

	/* TX / RX / Analog / Digital tuning */
	writew(TX0_IMPCAL_VTH(0x1) | TX0_EXT_HS_RCAL(0x8) |
	       TX0_EXT_FS_RCAL(0x8),
	       base + PXA_40LP_PHY_TX0);
	writew(TX1_TXVDD15(0x1) | TX1_TXVDD12(0x3) | TX1_LOWVDD_EN |
	       TX1_AMP(0x5) | TX1_CK60_PHSEL(0x4),
	       base + PXA_40LP_PHY_TX1);
	writew(TX2_DRV_SLEWRATE(0x2) | TX2_IMP_CAL_DLY(0x2) |
	       TX2_FSDRV_EN(0xf) | TX2_HSDRV_EN(0xf),
	       base + PXA_40LP_PHY_TX2);

	writew(RX0_PHASE_FREEZE_DLY | RX0_ACQ_LENGTH(0x2) |
	       RX0_SQ_LENGTH(0x2) | RX0_DISCON_THRESH(0x2) |
	       RX0_SQ_THRESH(0xc) | RX0_INTPI(0x1),
	       base + PXA_40LP_PHY_RX0);
	writew(RX1_EARLY_VOS_ON_EN | RX1_RXDATA_BLOCK_EN | RX1_EDGE_DET_EN |
	       RX1_RXDATA_BLOCK_LENGTH(0x2) | RX1_EDGE_DET_SEL(0x1) |
	       RX1_S2TO3_DLY_SEL(0x2),
	       base + PXA_40LP_PHY_RX1);
	writew(RX2_USQ_FILTER | RX2_RXVDD18(0x1) | RX2_RXVDD12(0x1),
	       base + PXA_40LP_PHY_RX2);

	writew(ANA0_BG_VSEL(0x1) | ANA0_TOPVDD18(0x1),
	       base + PXA_40LP_PHY_ANA0);
	writew(ANA1_PU_ANA | ANA1_SEL_LPFR | ANA1_V2I(0x6) | ANA1_R_ROTATE_SEL,
	       base + PXA_40LP_PHY_ANA1);

	writew(DIG0_FS_EOP_MODE | DIG0_FORCE_END_EN | DIG0_SYNCDET_WINDOW_EN |
	       DIG0_CLK_SUSPEND_EN | DIG0_FIFO_FILL_NUM(0x6),
	       base + PXA_40LP_PHY_DIG0);
	writew(DIG1_FS_RX_ERROR_MODE2 | DIG1_FS_RX_ERROR_MODE1 |
	       DIG1_FS_RX_ERROR_MODE | DIG1_ARC_DPDM_MODE,
	       base + PXA_40LP_PHY_DIG1);

	/* Clear charger detect override and power up OTG analog */
	writew(0x0, base + PXA_40LP_PHY_CHARGE0);
	writew(OTG_PU, base + PXA_40LP_PHY_OTG);

	/* Start VCO calibration and wait for PLL lock */
	usleep_range(200, 300);
	val16 = readw(base + PXA_40LP_PHY_PLL1);
	writew(val16 | PLL1_VCOCAL_START, base + PXA_40LP_PHY_PLL1);

	usleep_range(400, 500);
	ret = readw_poll_timeout(base + PXA_40LP_PHY_PLL1, val16,
				 val16 & PLL1_PLL_READY, 1000, 100000);
	if (ret) {
		dev_err(priv->dev, "USB PHY PLL lock timeout\n");
		goto err_clk;
	}

	/* Trigger impedance calibration */
	val16 = readw(base + PXA_40LP_PHY_TX0);
	writew(val16 | TX0_RCAL_START, base + PXA_40LP_PHY_TX0);
	usleep_range(40, 80);
	writew(val16 & ~TX0_RCAL_START, base + PXA_40LP_PHY_TX0);
	usleep_range(400, 500);

	return 0;

err_clk:
	clk_disable_unprepare(priv->clk);
err_supply:
	if (priv->supply)
		regulator_disable(priv->supply);
	return ret;
}

static int pxa_40lp_usb_phy_exit(struct phy *phy)
{
	struct pxa_40lp_usb_phy *priv = phy_get_drvdata(phy);
	void __iomem *base = priv->base;
	u16 val16;
	u32 val32;

	val16 = readw(base + PXA_40LP_PHY_PLL1);
	val16 &= ~(PLL1_CONTROL_BY_PIN | PLL1_PU_PLL);
	writew(val16, base + PXA_40LP_PHY_PLL1);

	val16 = readw(base + PXA_40LP_PHY_ANA1);
	val16 &= ~ANA1_PU_ANA;
	writew(val16, base + PXA_40LP_PHY_ANA1);

	val16 = readw(base + PXA_40LP_PHY_OTG);
	val16 &= ~OTG_PU;
	writew(val16, base + PXA_40LP_PHY_OTG);

	val32 = readl(base + PXA_40LP_PHY_CTRL);
	val32 &= ~(PHY_CTRL_PU_PLL | PHY_CTRL_PU);
	writel(val32, base + PXA_40LP_PHY_CTRL);

	clk_disable_unprepare(priv->clk);
	if (priv->supply)
		regulator_disable(priv->supply);

	return 0;
}

static const struct phy_ops pxa_40lp_usb_phy_ops = {
	.init	= pxa_40lp_usb_phy_init,
	.exit	= pxa_40lp_usb_phy_exit,
	.owner	= THIS_MODULE,
};

static int pxa_40lp_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pxa_40lp_usb_phy *priv;
	struct phy_provider *provider;
	struct phy *phy;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get usb clock\n");

	priv->supply = devm_regulator_get_optional(dev, "phy");
	if (IS_ERR(priv->supply)) {
		if (PTR_ERR(priv->supply) == -ENODEV)
			priv->supply = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(priv->supply),
					     "failed to get phy supply\n");
	}

	phy = devm_phy_create(dev, dev->of_node, &pxa_40lp_usb_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id pxa_40lp_usb_phy_of_match[] = {
	{ .compatible = "marvell,pxa988-usb-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, pxa_40lp_usb_phy_of_match);

static struct platform_driver pxa_40lp_usb_phy_driver = {
	.probe	= pxa_40lp_usb_phy_probe,
	.driver	= {
		.name		= "pxa-40lp-usb2-phy",
		.of_match_table	= pxa_40lp_usb_phy_of_match,
	},
};
module_platform_driver(pxa_40lp_usb_phy_driver);

MODULE_DESCRIPTION("Marvell PXA988 40nm LP USB 2.0 PHY driver");
MODULE_LICENSE("GPL");
