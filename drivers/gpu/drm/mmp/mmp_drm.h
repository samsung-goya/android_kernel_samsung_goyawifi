/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Marvell MMP/PXA Display Controller and MIPI DSI DRM/KMS driver
 */

#ifndef __MMP_DRM_H__
#define __MMP_DRM_H__

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include <drm/drm_bridge.h>
#include <drm/drm_crtc.h>
#include <drm/drm_device.h>
#include <drm/drm_encoder.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_plane.h>

/*
 * MMP LCD Controller (Panel Path 0) Registers (base 0xd420b000)
 */
#define LCD_SPU_DMA_START_ADDR_Y0	0x00c0
#define LCD_SPU_DMA_START_ADDR_U0	0x00c4
#define LCD_SPU_DMA_START_ADDR_V0	0x00c8
#define LCD_SPU_DMA_PITCH_YC		0x00e0
#define LCD_SPU_DMA_PITCH_UV		0x00e4
#define LCD_SPUT_DMA_OVSA_HPXL_VLN	0x00e8
#define LCD_SPU_DMA_HPXL_VLN		0x00ec
#define LCD_SPU_DZM_HPXL_VLN		0x00f0

#define LCD_CFG_GRA_START_ADDR0		0x00f4
#define LCD_CFG_GRA_START_ADDR1		0x00f8
#define LCD_CFG_GRA_PITCH		0x00fc
#define LCD_SPU_GRA_OVSA_HPXL_VLN	0x0100
#define LCD_SPU_GRA_HPXL_VLN		0x0104
#define LCD_SPU_GZM_HPXL_VLN		0x0108

#define LCD_SPUT_V_H_TOTAL		0x0114
#define LCD_SPU_V_H_ACTIVE		0x0118
#define LCD_SPU_H_PORCH			0x011c
#define LCD_SPU_V_PORCH			0x0120
#define LCD_SPU_BLANKCOLOR		0x0124
#define LCD_PN_SEPXLCNT			0x013c

#define LCD_SPU_DMA_CTRL0		0x0190
#define  CFG_GAMMA_ENA			BIT(30)
#define  CFG_ARBFAST_ENA		BIT(27)
#define  CFG_DMAFORMAT_MASK		GENMASK(23, 20)
#define  CFG_DMAFORMAT(fmt)		((fmt) << 20)
#define  CFG_GRAFORMAT_MASK		GENMASK(19, 16)
#define  CFG_GRAFORMAT(fmt)		((fmt) << 16)
#define  CFG_GRA_HSMOOTH		BIT(14)
#define  CFG_GRA_SWAPRB			BIT(12)
#define  CFG_GRA_SWAPUV			BIT(11)
#define  CFG_GRA_SWAPYU			BIT(10)
#define  CFG_YUV2RGB_GRA		BIT(9)
#define  CFG_GRA_ENA			BIT(8)
#define  CFG_GRA_FMT_MASK		(CFG_GRAFORMAT_MASK | CFG_GRA_SWAPRB | \
					 CFG_GRA_SWAPUV | CFG_GRA_SWAPYU | \
					 CFG_YUV2RGB_GRA)
#define  CFG_DMA_HSMOOTH		BIT(6)
#define  CFG_DMA_SWAPRB			BIT(4)
#define  CFG_DMA_SWAPUV			BIT(3)
#define  CFG_DMA_SWAPYU			BIT(2)
#define  CFG_YUV2RGB_DMA		BIT(1)
#define  CFG_DMA_ENA			BIT(0)
#define  CFG_DMA_FMT_MASK		(CFG_DMAFORMAT_MASK | CFG_DMA_SWAPRB | \
					 CFG_DMA_SWAPUV | CFG_DMA_SWAPYU | \
					 CFG_YUV2RGB_DMA)

#define  MMP_FMT_RGB565			0x0
#define  MMP_FMT_RGB1555		0x1
#define  MMP_FMT_RGB888PACK		0x2
#define  MMP_FMT_RGB888UNPACK		0x3
#define  MMP_FMT_RGBA888		0x4
#define  MMP_FMT_YUV422PACK		0x5
#define  MMP_FMT_YUV422PLANAR		0x6
#define  MMP_FMT_YUV420PLANAR		0x7
#define  MMP_FMT_YUV420SEMIPLANAR	0xc

#define LCD_SPU_DMA_CTRL1		0x0194
#define  CFG_VSYNC_INV			BIT(27)
/* how the video and graphics layers mix; takes effect at once, not at vsync */
#define  CFG_ALPHA_MODE_GRA		(0x1 << 16)
#define  CFG_ALPHA_MODE_CFG		(0x2 << 16)
#define  CFG_ALPHA(video)		((video) << 8)
#define  LCD_DMA_CTRL1_DEFAULT		(0x20300081 | CFG_VSYNC_INV)

#define LCD_SPU_SRAM_CTRL		0x0198
#define  CFG_SRAM_WRITE			(0x2 << 14)
#define  CFG_SRAM_GAMMA(channel)	((channel) << 8)	/* R, G, B */

#define LCD_SPU_SRAM_WRDAT		0x019c

#define LCD_SPU_SRAM_PARA1		0x01a4
#define  CFG_CSB_256x8			BIT(13)	/* gamma table can be written */
#define  CFG_PDWN256x8			BIT(5)	/* gamma table is powered down */

#define LCD_CFG_SCLK_DIV		0x01a8
#define  SCLK_SOURCE_SELECT_MASK	GENMASK(31, 30)
#define  SCLK_SOURCE_AXI		(0x0 << 30)
#define  SCLK_SOURCE_DISP1		(0x1 << 30)
#define  SCLK_SOURCE_DISP2		(0x2 << 30)
#define  SCLK_SOURCE_DSI_PLL		(0x3 << 30)
#define  SCLK_DISABLE			BIT(28)
#define  DSI1_BITCLK_DIV_SHIFT		8
#define  DSI1_BITCLK_DIV_MASK		GENMASK(11, 8)
#define  CLK_INT_DIV_MASK		GENMASK(7, 0)

#define LCD_SPU_DUMB_CTRL		0x01b8
#define  CFG_DUMBMODE_MASK		GENMASK(31, 28)
#define  CFG_DUMBMODE_RGB888		(0x2 << 28)
#define  CFG_INV_VSYNC			BIT(3)
#define  CFG_INV_HSYNC			BIT(2)
#define  CFG_DUMB_ENA			BIT(0)

#define SPU_IOPAD_CONTROL		0x01bc
#define  CFG_CSC_BT709			BIT(9)
#define  CFG_BOUNDARY_1KB		BIT(5)
#define  CFG_CYC_BURST_LEN16		BIT(4)

#define LCD_AFA_ALL2ONE			0x01e8
/* halve the video layer's width ahead of its scaler */
#define  CFG_PN_DMA_HALF_WIDTH		BIT(20)

#define SPU_IRQ_ENA			0x01c0
#define SPU_IRQ_ISR			0x01c4
#define  GRA_FRAME_IRQ0_ENA		BIT(27)
#define  VSYNC_IRQ_ENA			BIT(23)
#define  DUMB_FRAMEDONE_ENA		BIT(22)

#define LCD_TOP_CTRL			0x01dc
#define  LCD_TOP_CTRL_DEFAULT		0x0000fff0

#define TIMING_MASTER_CONTROL		0x01f4
#define  MASTER_ENH_PN			BIT(4)
#define  MASTER_ENV_PN			BIT(6)
#define  DSI_START_SEL_PN_MASK		GENMASK(9, 8)

/*
 * MMP MIPI DSI Host Registers (base 0xd420b800)
 */
#define DSI_CTRL_0			0x000
#define  DSI_CTRL_0_SOFT_RST		BIT(31)
#define  DSI_CTRL_0_SOFT_RST_REG	BIT(30)
#define  DSI_CTRL_0_CLR_PHY_FIFO	BIT(29)
#define  DSI_CTRL_0_RST_TXLP		BIT(28)
#define  DSI_CTRL_0_RST_CPU		BIT(27)
#define  DSI_CTRL_0_RST_CPN		BIT(26)
#define  DSI_CTRL_0_RST_VPN2		BIT(25)
#define  DSI_CTRL_0_RST_VPN1		BIT(24)
#define  DSI_CTRL_0_PHY_RST		BIT(23)
#define  DSI_CTRL_0_LCD1_TX_EN		BIT(8)
#define  DSI_CTRL_0_LCD1_SLV		BIT(4)
#define  DSI_CTRL_0_LCD1_EN		BIT(0)

#define DSI_CTRL_1			0x004
#define  DSI_CTRL_1_EOTP		BIT(8)
#define  DSI_CTRL_1_LCD2_VCH_MASK	GENMASK(3, 2)
#define  DSI_CTRL_1_LCD2_VCH_SHIFT	2
#define  DSI_CTRL_1_LCD1_VCH_MASK	GENMASK(1, 0)
#define  DSI_CTRL_1_LCD1_VCH_SHIFT	0

#define DSI_IRQ_ST			0x010
#define DSI_IRQ_MASK			0x014
#define  DSI_IRQ_RX_ERR			BIT(25)
#define  DSI_IRQ_RX_PKT			BIT(2)
#define  DSI_IRQ_CPU_TX_DONE		BIT(0)

#define DSI_CPU_CMD_0			0x020
#define  DSI_CPU_CMD_REQ		BIT(31)
#define  DSI_CPU_CMD_SP			BIT(30)
#define  DSI_CPU_CMD_TURN		BIT(29)
#define  DSI_CPU_CMD_TXLP		BIT(27)
#define  DSI_CPU_CMD_WC_MASK		GENMASK(7, 0)

#define DSI_CPU_CMD_1			0x024
#define  DSI_CPU_CMD_1_TXLP_LPDT_SHIFT	20
#define  DSI_CPU_CMD_1_TXLP_LPDT_MASK	GENMASK(23, 20)

#define DSI_CPU_CMD_3			0x02c
#define  DSI_CPU_DAT_REQ		BIT(31)
#define  DSI_CPU_DAT_RW			BIT(30)
#define  DSI_CPU_DAT_ADDR_SHIFT		16

#define DSI_CPU_WDAT_0			0x030

#define DSI_RX_PKT_ST_0			0x060
#define  DSI_RX_PKT0_VLD		BIT(31)
#define  DSI_RX_PKT0_PTR_MASK		GENMASK(21, 16)
#define  DSI_RX_PKT0_PTR_SHIFT		16

#define DSI_RX_PKT_HDR_0		0x064

#define DSI_RX_PKT_CTRL			0x070
#define  DSI_RX_PKT_RD_REQ		BIT(31)
#define  DSI_RX_PKT_RD_PTR_SHIFT	16
#define  DSI_RX_PKT_RD_PTR_MASK		GENMASK(21, 16)
#define  DSI_RX_PKT_RD_DATA_MASK	GENMASK(7, 0)

#define DSI_RX_PKT_CTRL_1		0x074
#define  DSI_RX_PKT_BCNT_MASK		GENMASK(7, 0)

#define DSI_PHY_CTRL_1			0x084
#define  DSI_PHY_CTRL_1_CONT_CLK	BIT(0)

#define DSI_PHY_CTRL_2			0x088
#define  DSI_PHY_CTRL_2_LANE_EN_SHIFT	4
#define  DSI_PHY_CTRL_2_LANE_EN_MASK	GENMASK(7, 4)
#define  DSI_PHY_CTRL_2_LANE_TURN_MASK	GENMASK(3, 0)

#define DSI_PHY_RCOMP_0			0x0b0
#define  DSI_DPHY_BG_VREF_EN		BIT(9)

#define DSI_PHY_TIME_0			0x0c0
#define DSI_PHY_TIME_1			0x0c4
#define DSI_PHY_TIME_2			0x0c8
#define DSI_PHY_TIME_3			0x0cc

#define DSI_LCD1_CTRL_0			0x100
#define DSI_LCD1_CTRL_1			0x104
#define  DSI_LCD1_VSYNC_RST_EN		BIT(31)
#define  DSI_LCD1_HLP_PKT_EN		BIT(22)
#define  DSI_LCD1_HFP_PKT_EN		BIT(20)
#define  DSI_LCD1_HACT_PKT_EN		BIT(19)
#define  DSI_LCD1_HBP_PKT_EN		BIT(18)
#define  DSI_LCD1_HSE_PKT_EN		BIT(17)
#define  DSI_LCD1_HSA_PKT_EN		BIT(16)
#define  DSI_LCD1_BURST_MODE_SHIFT	2
#define  DSI_LCD1_BURST_SYNC_PULSE	0
#define  DSI_LCD1_BURST_SYNC_EVENT	1
#define  DSI_LCD1_BURST_BURST		2
#define  DSI_LCD1_INPUT_FMT_RGB565	0
#define  DSI_LCD1_INPUT_FMT_RGB666P	1
#define  DSI_LCD1_INPUT_FMT_RGB666U	2
#define  DSI_LCD1_INPUT_FMT_RGB888	3

#define DSI_LCD1_TIMING_0		0x110
#define DSI_LCD1_TIMING_1		0x114
#define DSI_LCD1_TIMING_2		0x118
#define DSI_LCD1_TIMING_3		0x11c
#define DSI_LCD1_WC_0			0x120
#define DSI_LCD1_WC_1			0x124
#define DSI_LCD1_WC_2			0x128
#define DSI_LCD1_SLOT_CNT0		0x130
#define DSI_LCD1_SLOT_CNT1		0x134

#define MMP_GAMMA_SIZE			256

struct mmp_dsi;

struct mmp_plane {
	struct drm_plane base;
	bool is_video;
};

struct mmp_drm {
	struct drm_device drm;
	struct device *dev;
	void __iomem *regs;
	int irq;

	struct clk *axi_clk;
	struct clk *disp_clk;

	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct mmp_plane primary;
	struct mmp_plane overlay;

	struct mmp_dsi *dsi;
	struct drm_pending_vblank_event *event;
	/* These are written together with the event. */
	u32 dma_ctrl1;
	bool gamma_changed;
	bool gamma_on;
	u8 gamma[3][MMP_GAMMA_SIZE];
	unsigned long dsi_bitclk_hz;
};

static inline struct mmp_drm *to_mmp_drm(struct drm_device *drm)
{
	return container_of(drm, struct mmp_drm, drm);
}

static inline struct mmp_plane *to_mmp_plane(struct drm_plane *plane)
{
	return container_of(plane, struct mmp_plane, base);
}

int mmp_plane_init(struct mmp_drm *mmp, struct mmp_plane *mplane,
		   enum drm_plane_type type);
int mmp_crtc_init(struct mmp_drm *mmp);
irqreturn_t mmp_crtc_irq_handler(int irq, void *data);

bool mmp_dsi_is_attached(struct mmp_dsi *dsi);
void mmp_dsi_get_link_params(struct mmp_dsi *dsi, unsigned int *lanes,
			     unsigned int *bpp);
struct drm_bridge *mmp_dsi_get_bridge(struct mmp_dsi *dsi);
void mmp_dsi_set_bitclk(struct mmp_dsi *dsi, unsigned long bitclk_hz);

extern struct platform_driver mmp_dsi_driver;

#endif /* __MMP_DRM_H__ */
