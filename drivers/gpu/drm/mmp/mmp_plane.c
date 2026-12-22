// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell MMP/PXA Display Controller plane support
 */

#include <linux/io.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_plane_helper.h>

#include "mmp_drm.h"

static const u32 mmp_primary_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_ABGR8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_BGR565,
};

/*
 * Planar only. With packed formats the video layer shows the last 1 KiB of
 * every 4 KiB it fetches as a frozen pixel, and NV12 comes out solid green.
 * No register setting found so far avoids either.
 */
static const u32 mmp_overlay_formats[] = {
	DRM_FORMAT_YUV420,
	DRM_FORMAT_YVU420,
};

static u32 mmp_plane_fmt_bits(u32 fourcc, bool is_video)
{
	u32 hw_fmt = MMP_FMT_RGBA888;
	bool swaprb = false;
	bool swapuv = false;
	bool csc = false;
	u32 val;

	switch (fourcc) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		hw_fmt = MMP_FMT_RGBA888;
		swaprb = true;
		break;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		hw_fmt = MMP_FMT_RGBA888;
		break;
	case DRM_FORMAT_RGB565:
		hw_fmt = MMP_FMT_RGB565;
		swaprb = true;
		break;
	case DRM_FORMAT_BGR565:
		hw_fmt = MMP_FMT_RGB565;
		break;
	case DRM_FORMAT_YUV420:
		hw_fmt = MMP_FMT_YUV420PLANAR;
		csc = true;
		break;
	case DRM_FORMAT_YVU420:
		hw_fmt = MMP_FMT_YUV420PLANAR;
		swapuv = true;
		csc = true;
		break;
	default:
		break;
	}

	if (is_video) {
		val = CFG_DMAFORMAT(hw_fmt);
		if (swaprb)
			val |= CFG_DMA_SWAPRB;
		if (swapuv)
			val |= CFG_DMA_SWAPUV;
		if (csc)
			val |= CFG_YUV2RGB_DMA;
	} else {
		val = CFG_GRAFORMAT(hw_fmt);
		if (swaprb)
			val |= CFG_GRA_SWAPRB;
		if (swapuv)
			val |= CFG_GRA_SWAPUV;
		if (csc)
			val |= CFG_YUV2RGB_GRA;
	}

	return val;
}

static int mmp_plane_atomic_check(struct drm_plane *plane,
				  struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct mmp_plane *mplane = to_mmp_plane(plane);
	struct drm_crtc_state *crtc_state;
	int min_scale = DRM_PLANE_NO_SCALING;
	int max_scale = DRM_PLANE_NO_SCALING;

	if (!new_state->crtc || !new_state->fb)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (!crtc_state)
		return -EINVAL;

	/*
	 * The video layer has a scaler; the graphics layer is used 1:1.
	 * Scales are source/destination in 16.16. From 2:1 horizontally the
	 * layer also needs the first zoom stage, which halves the width, so
	 * downscaling stops short of 4:1.
	 */
	if (mplane->is_video) {
		min_scale = DRM_PLANE_NO_SCALING / 8;
		max_scale = 4 * DRM_PLANE_NO_SCALING - 1;
	}

	return drm_atomic_helper_check_plane_state(new_state, crtc_state,
						   min_scale, max_scale,
						   mplane->is_video, true);
}

static void mmp_plane_hw_disable(struct mmp_plane *mplane)
{
	struct mmp_drm *mmp = to_mmp_drm(mplane->base.dev);
	u32 ctrl0;

	ctrl0 = readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL0);
	ctrl0 &= ~(mplane->is_video ? CFG_DMA_ENA : CFG_GRA_ENA);
	writel(ctrl0, mmp->regs + LCD_SPU_DMA_CTRL0);
}

static void mmp_plane_atomic_update(struct drm_plane *plane,
				    struct drm_atomic_commit *state)
{
	struct drm_plane_state *new_state =
		drm_atomic_get_new_plane_state(state, plane);
	struct mmp_plane *mplane = to_mmp_plane(plane);
	struct mmp_drm *mmp = to_mmp_drm(plane->dev);
	struct drm_framebuffer *fb = new_state->fb;
	u32 src_w, src_h, dst_w, dst_h, dst_x, dst_y;
	dma_addr_t paddr;
	u32 ctrl0;

	if (!fb)
		return;

	/* Clipped away entirely: stop the DMA instead of leaving it on screen */
	if (!new_state->visible) {
		if (new_state->crtc->state->active)
			mmp_plane_hw_disable(mplane);
		return;
	}

	src_w = drm_rect_width(&new_state->src) >> 16;
	src_h = drm_rect_height(&new_state->src) >> 16;
	dst_w = drm_rect_width(&new_state->dst);
	dst_h = drm_rect_height(&new_state->dst);
	dst_x = new_state->dst.x1;
	dst_y = new_state->dst.y1;

	paddr = drm_fb_dma_get_gem_addr(fb, new_state, 0);

	if (mplane->is_video) {
		writel_relaxed(lower_32_bits(paddr),
			       mmp->regs + LCD_SPU_DMA_START_ADDR_Y0);
		if (fb->format->num_planes > 1) {
			dma_addr_t uaddr = drm_fb_dma_get_gem_addr(fb, new_state, 1);

			writel_relaxed(lower_32_bits(uaddr),
				       mmp->regs + LCD_SPU_DMA_START_ADDR_U0);
		}
		if (fb->format->num_planes > 2) {
			dma_addr_t vaddr = drm_fb_dma_get_gem_addr(fb, new_state, 2);

			writel_relaxed(lower_32_bits(vaddr),
				       mmp->regs + LCD_SPU_DMA_START_ADDR_V0);
		}

		writel_relaxed(fb->pitches[0] & 0xffff,
			       mmp->regs + LCD_SPU_DMA_PITCH_YC);
		writel_relaxed(((fb->pitches[2] & 0xffff) << 16) |
			       (fb->pitches[1] & 0xffff),
			       mmp->regs + LCD_SPU_DMA_PITCH_UV);
		writel_relaxed((dst_y << 16) | dst_x,
			       mmp->regs + LCD_SPUT_DMA_OVSA_HPXL_VLN);
		writel_relaxed((src_h << 16) | src_w,
			       mmp->regs + LCD_SPU_DMA_HPXL_VLN);
		writel_relaxed((dst_h << 16) | dst_w,
			       mmp->regs + LCD_SPU_DZM_HPXL_VLN);

		ctrl0 = readl_relaxed(mmp->regs + LCD_AFA_ALL2ONE);
		ctrl0 &= ~CFG_PN_DMA_HALF_WIDTH;
		if (src_w / 2 >= dst_w)
			ctrl0 |= CFG_PN_DMA_HALF_WIDTH;
		writel_relaxed(ctrl0, mmp->regs + LCD_AFA_ALL2ONE);

		ctrl0 = readl_relaxed(mmp->regs + SPU_IOPAD_CONTROL);
		ctrl0 &= ~CFG_CSC_BT709;
		if (new_state->color_encoding == DRM_COLOR_YCBCR_BT709)
			ctrl0 |= CFG_CSC_BT709;
		writel_relaxed(ctrl0, mmp->regs + SPU_IOPAD_CONTROL);

		ctrl0 = readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL0);
		ctrl0 &= ~CFG_DMA_FMT_MASK;
		ctrl0 |= mmp_plane_fmt_bits(fb->format->format, true) |
			 CFG_DMA_ENA;
		writel(ctrl0, mmp->regs + LCD_SPU_DMA_CTRL0);
	} else {
		writel_relaxed(lower_32_bits(paddr),
			       mmp->regs + LCD_CFG_GRA_START_ADDR0);
		writel_relaxed(fb->pitches[0] & 0xffff,
			       mmp->regs + LCD_CFG_GRA_PITCH);
		writel_relaxed((dst_y << 16) | dst_x,
			       mmp->regs + LCD_SPU_GRA_OVSA_HPXL_VLN);
		writel_relaxed((src_h << 16) | src_w,
			       mmp->regs + LCD_SPU_GRA_HPXL_VLN);
		writel_relaxed((dst_h << 16) | dst_w,
			       mmp->regs + LCD_SPU_GZM_HPXL_VLN);

		ctrl0 = readl_relaxed(mmp->regs + LCD_SPU_DMA_CTRL0);
		ctrl0 &= ~CFG_GRA_FMT_MASK;
		ctrl0 |= mmp_plane_fmt_bits(fb->format->format, false) |
			 CFG_GRA_ENA;
		writel(ctrl0, mmp->regs + LCD_SPU_DMA_CTRL0);
	}
}

static void mmp_plane_atomic_disable(struct drm_plane *plane,
				     struct drm_atomic_commit *state)
{
	struct drm_plane_state *old_state =
		drm_atomic_get_old_plane_state(state, plane);

	/* plane->state->crtc is already NULL here; a CRTC that is off has its
	 * clocks gated and has already stopped both DMA layers.
	 */
	if (!old_state->crtc || !old_state->crtc->state->active)
		return;

	mmp_plane_hw_disable(to_mmp_plane(plane));
}

static const struct drm_plane_helper_funcs mmp_plane_helper_funcs = {
	.atomic_check = mmp_plane_atomic_check,
	.atomic_update = mmp_plane_atomic_update,
	.atomic_disable = mmp_plane_atomic_disable,
	.get_scanout_buffer = drm_fb_dma_get_scanout_buffer,
};

static const struct drm_plane_funcs mmp_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

int mmp_plane_init(struct mmp_drm *mmp, struct mmp_plane *mplane,
		   enum drm_plane_type type)
{
	const u32 *formats;
	unsigned int num_formats;
	int ret;

	mplane->is_video = (type == DRM_PLANE_TYPE_OVERLAY);
	if (mplane->is_video) {
		formats = mmp_overlay_formats;
		num_formats = ARRAY_SIZE(mmp_overlay_formats);
	} else {
		formats = mmp_primary_formats;
		num_formats = ARRAY_SIZE(mmp_primary_formats);
	}

	ret = drm_universal_plane_init(&mmp->drm, &mplane->base,
				       BIT(0), &mmp_plane_funcs,
				       formats, num_formats,
				       NULL, type, NULL);
	if (ret)
		return ret;

	drm_plane_helper_add(&mplane->base, &mmp_plane_helper_funcs);

	/* The video layer is on top unless userspace says otherwise */
	ret = drm_plane_create_zpos_property(&mplane->base, mplane->is_video,
					     0, 1);
	if (ret)
		return ret;

	if (mplane->is_video)
		return drm_plane_create_color_properties(&mplane->base,
				BIT(DRM_COLOR_YCBCR_BT601) |
				BIT(DRM_COLOR_YCBCR_BT709),
				BIT(DRM_COLOR_YCBCR_LIMITED_RANGE),
				DRM_COLOR_YCBCR_BT601,
				DRM_COLOR_YCBCR_LIMITED_RANGE);

	/*
	 * The hardware multiplies by alpha itself. It uses alpha only where
	 * the video layer is below; anywhere else pixels are shown as opaque.
	 */
	return drm_plane_create_blend_mode_property(&mplane->base,
				BIT(DRM_MODE_BLEND_PIXEL_NONE) |
				BIT(DRM_MODE_BLEND_COVERAGE));
}
