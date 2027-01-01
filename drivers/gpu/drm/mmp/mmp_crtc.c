// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell MMP/PXA Display Controller CRTC support
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/math64.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_vblank.h>

#include "mmp_drm.h"

/* The order of the two layers and how they are blended */
static u32 mmp_crtc_dma_ctrl1(struct mmp_drm *mmp)
{
	const struct drm_plane_state *gra = mmp->primary.base.state;
	const struct drm_plane_state *vid = mmp->overlay.base.state;

	if (!gra->fb || gra->zpos <= vid->zpos)
		return LCD_DMA_CTRL1_DEFAULT | CFG_ALPHA_MODE_CFG | CFG_ALPHA(255);

	if (gra->fb->format->has_alpha &&
	    gra->pixel_blend_mode == DRM_MODE_BLEND_COVERAGE)
		return LCD_DMA_CTRL1_DEFAULT | CFG_ALPHA_MODE_GRA;

	return LCD_DMA_CTRL1_DEFAULT | CFG_ALPHA_MODE_CFG | CFG_ALPHA(0);
}

/* Takes over the table of a new state. Returns true if it is another one. */
static bool mmp_crtc_set_gamma(struct mmp_drm *mmp,
			       const struct drm_crtc_state *state)
{
	const struct drm_color_lut *lut;
	bool changed = mmp->gamma_on != !!state->gamma_lut;
	unsigned int i, c;

	mmp->gamma_on = !!state->gamma_lut;
	if (!mmp->gamma_on)
		return changed;

	lut = state->gamma_lut->data;
	for (i = 0; i < MMP_GAMMA_SIZE; i++) {
		const u8 rgb[3] = {
			drm_color_lut_extract(lut[i].red, 8),
			drm_color_lut_extract(lut[i].green, 8),
			drm_color_lut_extract(lut[i].blue, 8),
		};

		for (c = 0; c < 3; c++) {
			changed |= mmp->gamma[c][i] != rgb[c];
			mmp->gamma[c][i] = rgb[c];
		}
	}

	return changed;
}

/* The display must not show anything meanwhile. */
static void mmp_crtc_load_gamma(struct mmp_drm *mmp)
{
	unsigned int i, c;
	u32 ctrl0, para1;

	mmp->gamma_changed = false;

	ctrl0 = readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL0) & ~CFG_GAMMA_ENA;
	writel(ctrl0, mmp->regs + LCD_SPU_DMA_CTRL0);
	if (!mmp->gamma_on)
		return;

	para1 = readl_relaxed(mmp->regs + LCD_SPU_SRAM_PARA1);
	para1 &= ~(CFG_CSB_256x8 | CFG_PDWN256x8);
	writel(para1 | CFG_CSB_256x8, mmp->regs + LCD_SPU_SRAM_PARA1);

	for (i = 0; i < MMP_GAMMA_SIZE; i++) {
		for (c = 0; c < 3; c++) {
			writel_relaxed(mmp->gamma[c][i],
				       mmp->regs + LCD_SPU_SRAM_WRDAT);
			writel_relaxed(CFG_SRAM_WRITE | CFG_SRAM_GAMMA(c) | i,
				       mmp->regs + LCD_SPU_SRAM_CTRL);
		}
	}

	writel(para1, mmp->regs + LCD_SPU_SRAM_PARA1);
	writel(ctrl0 | CFG_GAMMA_ENA, mmp->regs + LCD_SPU_DMA_CTRL0);
}

/* Writes what does not wait for the next vsync by itself */
static void mmp_crtc_write_unlatched(struct mmp_drm *mmp)
{
	writel(mmp->dma_ctrl1, mmp->regs + LCD_SPU_DMA_CTRL1);
	if (mmp->gamma_changed)
		mmp_crtc_load_gamma(mmp);
}

static void mmp_crtc_write_irq_ena(struct mmp_drm *mmp, u32 val)
{
	unsigned int retry;

	writel(val, mmp->regs + SPU_IRQ_ENA);
	for (retry = 0; retry < 1000; retry++) {
		if (readl_relaxed(mmp->regs + SPU_IRQ_ENA) == val)
			break;
		writel(val, mmp->regs + SPU_IRQ_ENA);
	}
}

static int mmp_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct mmp_drm *mmp = to_mmp_drm(crtc->dev);
	u32 val;

	/* Write-0-to-clear pending frame-done status before enabling IRQ */
	writel(~DUMB_FRAMEDONE_ENA, mmp->regs + SPU_IRQ_ISR);

	val = readl_relaxed(mmp->regs + SPU_IRQ_ENA);
	val |= DUMB_FRAMEDONE_ENA;
	mmp_crtc_write_irq_ena(mmp, val);

	return 0;
}

static void mmp_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct mmp_drm *mmp = to_mmp_drm(crtc->dev);
	u32 val;

	val = readl_relaxed(mmp->regs + SPU_IRQ_ENA);
	val &= ~DUMB_FRAMEDONE_ENA;
	mmp_crtc_write_irq_ena(mmp, val);
}

irqreturn_t mmp_crtc_irq_handler(int irq, void *data)
{
	struct mmp_drm *mmp = data;
	u32 isr, ena, active;
	unsigned long flags;

	isr = readl_relaxed(mmp->regs + SPU_IRQ_ISR);
	ena = readl_relaxed(mmp->regs + SPU_IRQ_ENA);
	active = isr & ena;
	if (!active)
		return IRQ_NONE;

	/* PXA988/MMP LCD ISR is write-0-to-clear */
	writel(~active, mmp->regs + SPU_IRQ_ISR);

	if (active & DUMB_FRAMEDONE_ENA) {
		drm_crtc_handle_vblank(&mmp->crtc);

		spin_lock_irqsave(&mmp->drm.event_lock, flags);
		if (mmp->event) {
			mmp_crtc_write_unlatched(mmp);
			drm_crtc_send_vblank_event(&mmp->crtc, mmp->event);
			mmp->event = NULL;
			drm_crtc_vblank_put(&mmp->crtc);
		}
		spin_unlock_irqrestore(&mmp->drm.event_lock, flags);
	}

	return IRQ_HANDLED;
}

static void mmp_crtc_configure_sclk(struct mmp_drm *mmp,
				    const struct drm_display_mode *mode,
				    unsigned int lanes, unsigned int bpp)
{
	unsigned long disp_rate;
	u64 target_bitclk;
	u32 bitclk_div, pclk_div, pclk2bclk, sclk_val;

	disp_rate = clk_get_rate(mmp->disp_clk);
	if (!disp_rate)
		disp_rate = 624000000UL;

	if (mmp->dsi && lanes > 0) {
		/*
		 * DSI bit clock = (htotal * vtotal * vrefresh * bpp) / lanes.
		 * Use mode->clock (in kHz) when available; derive nominal
		 * refresh rate from the mode timings so DSI and LVDS bridge
		 * pixel clocks stay locked to ~60 Hz.
		 */
		u64 pixclk_hz = (u64)mode->htotal * mode->vtotal *
				drm_mode_vrefresh(mode);

		if (!pixclk_hz)
			pixclk_hz = (u64)mode->clock * 1000;

		target_bitclk = div_u64(pixclk_hz * bpp, lanes);
		if (!target_bitclk)
			target_bitclk = 312000000ULL;

		bitclk_div = DIV_ROUND_CLOSEST_ULL(disp_rate, target_bitclk);
		bitclk_div = clamp_t(u32, bitclk_div, 1, 15);

		pclk2bclk = (lanes > 2) ? 2 : 1;
		pclk_div = (bitclk_div * 8) / pclk2bclk;
		pclk_div = clamp_t(u32, pclk_div, 1, 255);

		sclk_val = SCLK_SOURCE_DISP1 | BIT(12) |
			   (bitclk_div << DSI1_BITCLK_DIV_SHIFT) |
			   pclk_div;
		writel(sclk_val, mmp->regs + LCD_CFG_SCLK_DIV);

		mmp->dsi_bitclk_hz = disp_rate / bitclk_div;
		mmp_dsi_set_bitclk(mmp->dsi, mmp->dsi_bitclk_hz);
	} else {
		u32 div = DIV_ROUND_CLOSEST_ULL(disp_rate,
						(u64)mode->clock * 1000);

		div = clamp_t(u32, div, 2, 255);
		sclk_val = SCLK_SOURCE_DISP1 | div;
		writel(sclk_val, mmp->regs + LCD_CFG_SCLK_DIV);
	}
}

static void mmp_crtc_atomic_enable(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct mmp_drm *mmp = to_mmp_drm(crtc->dev);
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	unsigned int lanes = 4, bpp = 24;
	u32 hfp, hbp, vfp, vbp;
	u32 h_porch, total_x, total_y, vsync_ctrl;
	u32 val;
	int ret;

	ret = clk_prepare_enable(mmp->axi_clk);
	if (ret) {
		dev_err(mmp->dev, "failed to enable disp_axi clock: %d\n", ret);
		return;
	}

	ret = clk_prepare_enable(mmp->disp_clk);
	if (ret) {
		dev_err(mmp->dev, "failed to enable disp1 clock: %d\n", ret);
		clk_disable_unprepare(mmp->axi_clk);
		return;
	}

	if (mmp->dsi)
		mmp_dsi_get_link_params(mmp->dsi, &lanes, &bpp);

	/* LCD global control must be configured before other registers */
	val = readl_relaxed(mmp->regs + LCD_TOP_CTRL);
	val |= LCD_TOP_CTRL_DEFAULT;
	writel_relaxed(val, mmp->regs + LCD_TOP_CTRL);

	writel_relaxed(CFG_CYC_BURST_LEN16, mmp->regs + SPU_IOPAD_CONTROL);
	writel_relaxed(0, mmp->regs + LCD_SPU_BLANKCOLOR);
	writel_relaxed(0, mmp->regs + LCD_CFG_GRA_START_ADDR1);
	writel_relaxed(mmp_crtc_dma_ctrl1(mmp), mmp->regs + LCD_SPU_DMA_CTRL1);

	val = readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL0);
	val |= CFG_ARBFAST_ENA | CFG_GRA_HSMOOTH;
	writel_relaxed(val, mmp->regs + LCD_SPU_DMA_CTRL0);

	/* The table may be lost while the display is off. */
	mmp_crtc_set_gamma(mmp, crtc->state);
	mmp_crtc_load_gamma(mmp);

	mmp_crtc_configure_sclk(mmp, mode, lanes, bpp);

	hfp = mode->hsync_start - mode->hdisplay;
	hbp = mode->htotal - mode->hsync_end;
	vfp = mode->vsync_start - mode->vdisplay;
	vbp = mode->vtotal - mode->vsync_end;

	writel_relaxed((mode->vdisplay << 16) | mode->hdisplay,
		       mmp->regs + LCD_SPU_V_H_ACTIVE);

	if (mmp->dsi && lanes > 0) {
		u32 vec = ((lanes <= 2) ? 1 : 2) * 10 * (bpp / 8) / lanes;
		u32 scaled_hfp = (mode->hdisplay + hfp) * vec / 10 -
				 mode->hdisplay;
		u32 scaled_hbp = hbp * vec / 10;

		h_porch = (scaled_hbp << 16) | scaled_hfp;
		total_x = mode->htotal * vec / 10;
		vsync_ctrl = 0x01330133;

		/* DSI drives panel timing in master mode */
		val = readl_relaxed(mmp->regs + TIMING_MASTER_CONTROL);
		val &= ~(MASTER_ENH_PN | MASTER_ENV_PN | DSI_START_SEL_PN_MASK);
		val |= MASTER_ENH_PN | MASTER_ENV_PN;
		writel_relaxed(val, mmp->regs + TIMING_MASTER_CONTROL);
	} else {
		h_porch = (hbp << 16) | hfp;
		total_x = mode->htotal;
		vsync_ctrl = (hbp << 16) | hbp;
	}

	total_y = mode->vtotal;

	writel_relaxed(h_porch, mmp->regs + LCD_SPU_H_PORCH);
	writel_relaxed((vbp << 16) | vfp, mmp->regs + LCD_SPU_V_PORCH);
	writel_relaxed((total_y << 16) | total_x,
		       mmp->regs + LCD_SPUT_V_H_TOTAL);
	writel_relaxed(vsync_ctrl, mmp->regs + LCD_PN_SEPXLCNT);

	val = CFG_DUMB_ENA;
	if (!(mode->flags & DRM_MODE_FLAG_PVSYNC))
		val |= CFG_INV_VSYNC;
	if (!(mode->flags & DRM_MODE_FLAG_PHSYNC))
		val |= CFG_INV_HSYNC;
	writel(val, mmp->regs + LCD_SPU_DUMB_CTRL);

	drm_crtc_vblank_on(crtc);
}

static void mmp_crtc_atomic_disable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	struct mmp_drm *mmp = to_mmp_drm(crtc->dev);
	unsigned long flags;
	u32 val;

	drm_crtc_vblank_off(crtc);

	val = readl_relaxed(mmp->regs + LCD_SPU_DUMB_CTRL);
	val &= ~CFG_DUMB_ENA;
	writel(val, mmp->regs + LCD_SPU_DUMB_CTRL);

	val = readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL0);
	val &= ~(CFG_GRA_ENA | CFG_DMA_ENA);
	writel(val, mmp->regs + LCD_SPU_DMA_CTRL0);

	mmp_crtc_write_irq_ena(mmp, 0);

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	if (mmp->event) {
		drm_crtc_send_vblank_event(crtc, mmp->event);
		mmp->event = NULL;
		drm_crtc_vblank_put(crtc);
	}
	if (crtc->state->event && !crtc->state->active) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	clk_disable_unprepare(mmp->disp_clk);
	clk_disable_unprepare(mmp->axi_clk);
}

static int mmp_crtc_atomic_check(struct drm_crtc *crtc,
				 struct drm_atomic_commit *state)
{
	const struct drm_crtc_state *crtc_state =
		drm_atomic_get_new_crtc_state(state, crtc);

	if (crtc_state->gamma_lut &&
	    drm_color_lut_size(crtc_state->gamma_lut) != MMP_GAMMA_SIZE)
		return -EINVAL;

	return 0;
}

static void mmp_crtc_atomic_begin(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct mmp_drm *mmp = to_mmp_drm(crtc->dev);
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	unsigned int us;

	/*
	 * Userspace may turn the gamma table on or off because the new picture
	 * has the same effect or lost it, so these must change together. A new
	 * table instead of another is part of a fade, which must not stutter.
	 */
	if (readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL1) ==
	    mmp_crtc_dma_ctrl1(mmp) &&
	    mmp->gamma_on == !!crtc->state->gamma_lut)
		return;

	/*
	 * The planes change at the next vsync, but the blending and the gamma
	 * table change at once, so the interrupt at the end of the frame does
	 * that. Program the planes after the blanking period, or they would be
	 * a frame ahead of it.
	 */
	drm_crtc_wait_one_vblank(crtc);
	us = DIV_ROUND_UP((mode->vtotal - mode->vdisplay) * mode->htotal * 1000,
			  mode->clock);
	usleep_range(us, us + 100);
}

static void mmp_crtc_atomic_flush(struct drm_crtc *crtc,
				  struct drm_atomic_commit *state)
{
	struct mmp_drm *mmp = to_mmp_drm(crtc->dev);
	struct drm_pending_vblank_event *event = crtc->state->event;
	unsigned long flags;

	spin_lock_irqsave(&crtc->dev->event_lock, flags);
	mmp->dma_ctrl1 = mmp_crtc_dma_ctrl1(mmp);
	if (crtc->state->color_mgmt_changed)
		mmp->gamma_changed |= mmp_crtc_set_gamma(mmp, crtc->state);
	if (!event)
		mmp_crtc_write_unlatched(mmp);
	spin_unlock_irqrestore(&crtc->dev->event_lock, flags);

	if (!event)
		return;

	crtc->state->event = NULL;

	if (drm_crtc_vblank_get(crtc) == 0) {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		mmp->event = event;
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	} else {
		spin_lock_irqsave(&crtc->dev->event_lock, flags);
		mmp_crtc_write_unlatched(mmp);
		drm_crtc_send_vblank_event(crtc, event);
		spin_unlock_irqrestore(&crtc->dev->event_lock, flags);
	}
}

static const struct drm_crtc_helper_funcs mmp_crtc_helper_funcs = {
	.atomic_check = mmp_crtc_atomic_check,
	.atomic_enable = mmp_crtc_atomic_enable,
	.atomic_disable = mmp_crtc_atomic_disable,
	.atomic_begin = mmp_crtc_atomic_begin,
	.atomic_flush = mmp_crtc_atomic_flush,
};

static const struct drm_crtc_funcs mmp_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.destroy = drm_crtc_cleanup,
	.reset = drm_atomic_helper_crtc_reset,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = mmp_crtc_enable_vblank,
	.disable_vblank = mmp_crtc_disable_vblank,
};

int mmp_crtc_init(struct mmp_drm *mmp)
{
	int ret;

	ret = mmp_plane_init(mmp, &mmp->primary, DRM_PLANE_TYPE_PRIMARY);
	if (ret)
		return ret;

	ret = mmp_plane_init(mmp, &mmp->overlay, DRM_PLANE_TYPE_OVERLAY);
	if (ret)
		return ret;

	ret = drm_crtc_init_with_planes(&mmp->drm, &mmp->crtc,
					&mmp->primary.base, NULL,
					&mmp_crtc_funcs, "mmp-pn");
	if (ret)
		return ret;

	drm_crtc_helper_add(&mmp->crtc, &mmp_crtc_helper_funcs);

	ret = drm_mode_crtc_set_gamma_size(&mmp->crtc, MMP_GAMMA_SIZE);
	if (ret)
		return ret;

	drm_crtc_enable_color_mgmt(&mmp->crtc, 0, false, MMP_GAMMA_SIZE);
	return 0;
}
