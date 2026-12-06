// SPDX-License-Identifier: GPL-2.0-only
/*
 * Marvell MMP/PXA MIPI DSI host and DRM bridge driver
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>

#include <video/mipi_display.h>

#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_of.h>

#include "mmp_drm.h"

#define MMP_DSI_ESC_CLK_T_NS		19 /* ~52 MHz dsi_phy_slow_clk */
#define MMP_DSI_MAX_DATA_BYTES		256

struct mmp_dsi {
	struct device *dev;
	void __iomem *regs;
	struct clk *phy_slow_clk;

	struct mipi_dsi_host host;
	struct drm_bridge bridge;
	struct drm_bridge *next_bridge;

	struct mutex xfer_lock; /* serializes DSI command transfers */
	unsigned int lanes;
	unsigned int channel;
	enum mipi_dsi_pixel_format format;
	unsigned long mode_flags;
	unsigned long bitclk_hz;
	struct drm_display_mode mode;
	bool attached;
	bool boot_active;
};

static inline struct mmp_dsi *host_to_mmp_dsi(struct mipi_dsi_host *host)
{
	return container_of(host, struct mmp_dsi, host);
}

static inline struct mmp_dsi *bridge_to_mmp_dsi(struct drm_bridge *bridge)
{
	return container_of(bridge, struct mmp_dsi, bridge);
}

static u32 mmp_dsi_lane_mask(unsigned int lanes)
{
	return (1U << clamp_t(unsigned int, lanes, 1, 4)) - 1;
}

static unsigned int mmp_dsi_format_bpp(enum mipi_dsi_pixel_format format,
				       u32 *rgb_type)
{
	switch (format) {
	case MIPI_DSI_FMT_RGB565:
		if (rgb_type)
			*rgb_type = DSI_LCD1_INPUT_FMT_RGB565;
		return 16;
	case MIPI_DSI_FMT_RGB666_PACKED:
		if (rgb_type)
			*rgb_type = DSI_LCD1_INPUT_FMT_RGB666P;
		return 18;
	case MIPI_DSI_FMT_RGB666:
		if (rgb_type)
			*rgb_type = DSI_LCD1_INPUT_FMT_RGB666U;
		return 24;
	case MIPI_DSI_FMT_RGB888:
	default:
		if (rgb_type)
			*rgb_type = DSI_LCD1_INPUT_FMT_RGB888;
		return 24;
	}
}

bool mmp_dsi_is_attached(struct mmp_dsi *dsi)
{
	return dsi && dsi->attached;
}

void mmp_dsi_get_link_params(struct mmp_dsi *dsi, unsigned int *lanes,
			     unsigned int *bpp)
{
	if (lanes)
		*lanes = dsi->lanes ? dsi->lanes : 4;
	if (bpp)
		*bpp = mmp_dsi_format_bpp(dsi->format, NULL);
}

struct drm_bridge *mmp_dsi_get_bridge(struct mmp_dsi *dsi)
{
	return &dsi->bridge;
}

void mmp_dsi_set_bitclk(struct mmp_dsi *dsi, unsigned long bitclk_hz)
{
	dsi->bitclk_hz = bitclk_hz;
}

static u16 mmp_dsi_crc16(const u8 *data, size_t len)
{
	u16 crc = 0xffff;
	size_t i;
	int bit;

	for (i = 0; i < len; i++) {
		u8 byte = data[i];

		for (bit = 0; bit < 8; bit++) {
			if ((crc ^ byte) & 1)
				crc = (crc >> 1) ^ 0x8408;
			else
				crc >>= 1;
			byte >>= 1;
		}
	}

	return crc;
}

static void mmp_dsi_reset(struct mmp_dsi *dsi, bool hold)
{
	u32 rst = DSI_CTRL_0_SOFT_RST | DSI_CTRL_0_SOFT_RST_REG;

	writel(0, dsi->regs + DSI_CTRL_0);
	writel(rst, dsi->regs + DSI_CTRL_0);

	if (!hold) {
		usleep_range(1000, 1500);
		writel(0, dsi->regs + DSI_CTRL_0);
	}
}

static void mmp_dsi_set_cclk(struct mmp_dsi *dsi, bool en)
{
	writel(en ? DSI_PHY_CTRL_1_CONT_CLK : 0, dsi->regs + DSI_PHY_CTRL_1);
}

static void mmp_dsi_lanes_enable(struct mmp_dsi *dsi, bool en)
{
	u32 reg;

	reg = readl_relaxed(dsi->regs + DSI_PHY_CTRL_2);
	reg &= ~DSI_PHY_CTRL_2_LANE_EN_MASK;
	if (en)
		reg |= mmp_dsi_lane_mask(dsi->lanes) <<
		       DSI_PHY_CTRL_2_LANE_EN_SHIFT;
	writel(reg, dsi->regs + DSI_PHY_CTRL_2);
}

static void mmp_dsi_set_lp_mode(struct mmp_dsi *dsi)
{
	u32 reg;

	/* Enable data lane 0 for LPDT command mode */
	reg = readl_relaxed(dsi->regs + DSI_PHY_CTRL_2);
	reg |= 2 << DSI_PHY_CTRL_2_LANE_EN_SHIFT;
	writel(reg, dsi->regs + DSI_PHY_CTRL_2);

	reg &= ~DSI_PHY_CTRL_2_LANE_EN_MASK;
	reg |= 1 << DSI_PHY_CTRL_2_LANE_EN_SHIFT;
	writel(reg, dsi->regs + DSI_PHY_CTRL_2);

	reg = readl_relaxed(dsi->regs + DSI_CPU_CMD_1);
	reg &= ~DSI_CPU_CMD_1_TXLP_LPDT_MASK;
	reg |= 1 << DSI_CPU_CMD_1_TXLP_LPDT_SHIFT;
	writel(reg, dsi->regs + DSI_CPU_CMD_1);
}

static void mmp_dsi_set_dphy_timing(struct mmp_dsi *dsi)
{
	unsigned long hsclk_mhz = (dsi->bitclk_hz ? dsi->bitclk_hz : 312000000UL) / 1000000UL;
	int ui, lpx_clk, lpx_time, ta_get, ta_go, wakeup;
	int hs_prep, hs_zero, hs_trail, hs_exit;
	int ck_zero, ck_trail, ck_exit;
	u32 reg;

	if (!hsclk_mhz)
		hsclk_mhz = 312;

	ui = 1000 / hsclk_mhz + 1;

	lpx_clk = 50 / MMP_DSI_ESC_CLK_T_NS;
	lpx_time = (lpx_clk + 1) * MMP_DSI_ESC_CLK_T_NS;

	ta_get = lpx_time * 5 / MMP_DSI_ESC_CLK_T_NS - 1;
	ta_go = lpx_time * 4 / MMP_DSI_ESC_CLK_T_NS - 1;
	wakeup = 1000000 / MMP_DSI_ESC_CLK_T_NS + 1;

	hs_prep = (40 + 4 * ui) / MMP_DSI_ESC_CLK_T_NS + 1;

	/* Hardware adds 3-byte clocks (24 UI) automatically */
	hs_zero = 145 + 10 * ui - (hs_prep + 1) * MMP_DSI_ESC_CLK_T_NS;
	hs_zero = (hs_zero - 24 * ui) / MMP_DSI_ESC_CLK_T_NS + 6;
	if (hs_zero < 6)
		hs_zero = 6;

	hs_trail = max(8 * ui, 60 + 4 * ui) / MMP_DSI_ESC_CLK_T_NS + 3;
	if (hs_trail < 7)
		hs_trail = 7;

	hs_exit = 100 / MMP_DSI_ESC_CLK_T_NS + 1;

	ck_zero = (300 - (hs_prep + 1) * MMP_DSI_ESC_CLK_T_NS) /
		  MMP_DSI_ESC_CLK_T_NS + 1;
	if (ck_zero < 0)
		ck_zero = 0;

	ck_trail = 60 / MMP_DSI_ESC_CLK_T_NS + 1;
	ck_exit = hs_exit;

	/* Enable D-PHY bandgap reference */
	reg = readl_relaxed(dsi->regs + DSI_PHY_RCOMP_0);
	reg |= DSI_DPHY_BG_VREF_EN;
	writel_relaxed(reg, dsi->regs + DSI_PHY_RCOMP_0);

	writel_relaxed((hs_exit << 24) | (hs_trail << 16) |
		       (hs_zero << 8) | hs_prep,
		       dsi->regs + DSI_PHY_TIME_0);
	writel_relaxed((ta_get << 24) | (ta_go << 16) | (wakeup & 0xffff),
		       dsi->regs + DSI_PHY_TIME_1);
	writel_relaxed((ck_exit << 24) | (ck_trail << 16) |
		       (ck_zero << 8) | lpx_clk,
		       dsi->regs + DSI_PHY_TIME_2);
	writel((lpx_clk << 8) | 0x3c, dsi->regs + DSI_PHY_TIME_3);
}

static void mmp_dsi_set_video_mode(struct mmp_dsi *dsi)
{
	const struct drm_display_mode *mode = &dsi->mode;
	u32 rgb_type, bpp, burst_mode;
	u32 hfp_px, hbp_px, hsw_px, vbp_ln, vsw_ln;
	u32 hact_b, hfp_b, hbp_b, hsync_b, httl_b;
	u32 hact, hfp, hbp, hsync, httl;
	u32 hsa_wc, hbp_wc, hact_wc, hfp_wc, hlp_wc;
	u32 reg;
	const u32 hss_bcnt = 4, hse_bcnt = 4, lgp_overhead = 6;

	bpp = mmp_dsi_format_bpp(dsi->format, &rgb_type);

	if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_BURST)
		burst_mode = DSI_LCD1_BURST_BURST;
	else if (dsi->mode_flags & MIPI_DSI_MODE_VIDEO_SYNC_PULSE)
		burst_mode = DSI_LCD1_BURST_SYNC_PULSE;
	else
		burst_mode = DSI_LCD1_BURST_SYNC_EVENT;

	hfp_px = mode->hsync_start - mode->hdisplay;
	hsw_px = mode->hsync_end - mode->hsync_start;
	hbp_px = mode->htotal - mode->hsync_end;
	vsw_ln = mode->vsync_end - mode->vsync_start;
	vbp_ln = mode->vtotal - mode->vsync_end;

	hact_b = (mode->hdisplay * bpp) >> 3;
	hfp_b = (hfp_px * bpp) >> 3;
	hbp_b = (hbp_px * bpp) >> 3;
	hsync_b = (hsw_px * bpp) >> 3;
	httl_b = hact_b + hsync_b + hfp_b + hbp_b;

	hact = hact_b / dsi->lanes;
	hfp = hfp_b / dsi->lanes;
	hbp = hbp_b / dsi->lanes;
	hsync = hsync_b / dsi->lanes;
	httl = hact + hfp + hbp + hsync;

	if (burst_mode == DSI_LCD1_BURST_SYNC_PULSE) {
		hsa_wc = hsync_b > (hss_bcnt + lgp_overhead) ?
			 (hsync_b - hss_bcnt - lgp_overhead) : 0;
		hbp_wc = hbp_b > (hse_bcnt + lgp_overhead) ?
			 (hbp_b - hse_bcnt - lgp_overhead) : 0;
		hlp_wc = httl_b - hsync_b - hse_bcnt - lgp_overhead;
	} else {
		hsa_wc = 0;
		hbp_wc = (hsync_b + hbp_b) > (hss_bcnt + lgp_overhead) ?
			 (hsync_b + hbp_b - hss_bcnt - lgp_overhead) : 0;
		hlp_wc = httl_b - hss_bcnt - lgp_overhead;
	}

	hfp_wc = hfp_b > (2 * lgp_overhead) ? (hfp_b - 2 * lgp_overhead) : 0;
	hact_wc = hact_b;

	/* Enable all configured DSI data lanes */
	writel_relaxed(mmp_dsi_lane_mask(dsi->lanes) <<
		       DSI_PHY_CTRL_2_LANE_EN_SHIFT,
		       dsi->regs + DSI_PHY_CTRL_2);
	writel_relaxed(mmp_dsi_lane_mask(dsi->lanes) <<
		       DSI_CPU_CMD_1_TXLP_LPDT_SHIFT,
		       dsi->regs + DSI_CPU_CMD_1);

	/* Video timing registers */
	writel_relaxed((hact << 16) | httl, dsi->regs + DSI_LCD1_TIMING_0);
	writel_relaxed((hsync << 16) | hbp, dsi->regs + DSI_LCD1_TIMING_1);
	writel_relaxed((mode->vdisplay << 16) | mode->vtotal,
		       dsi->regs + DSI_LCD1_TIMING_2);
	writel_relaxed((vsw_ln << 16) | vbp_ln, dsi->regs + DSI_LCD1_TIMING_3);

	/* Word count registers */
	writel_relaxed((hbp_wc << 16) | hsa_wc, dsi->regs + DSI_LCD1_WC_0);
	writel_relaxed((hfp_wc << 16) | hact_wc, dsi->regs + DSI_LCD1_WC_1);
	writel_relaxed(hlp_wc, dsi->regs + DSI_LCD1_WC_2);

	reg = rgb_type |
	      (burst_mode << DSI_LCD1_BURST_MODE_SHIFT) |
	      DSI_LCD1_VSYNC_RST_EN;
	if (!(dsi->mode_flags & MIPI_DSI_MODE_VIDEO_NO_HBP))
		reg |= DSI_LCD1_HBP_PKT_EN;
	if (burst_mode == DSI_LCD1_BURST_SYNC_PULSE) {
		if (!(dsi->mode_flags & MIPI_DSI_MODE_VIDEO_NO_HSA))
			reg |= DSI_LCD1_HSA_PKT_EN;
		reg |= DSI_LCD1_HSE_PKT_EN;
	}
	writel_relaxed(reg, dsi->regs + DSI_LCD1_CTRL_1);

	/* Configure virtual channel and EoTp */
	reg = readl_relaxed(dsi->regs + DSI_CTRL_1);
	reg &= ~(DSI_CTRL_1_LCD2_VCH_MASK | DSI_CTRL_1_LCD1_VCH_MASK |
		 DSI_CTRL_1_EOTP);
	reg |= (dsi->channel & 0x3) << DSI_CTRL_1_LCD1_VCH_SHIFT;
	reg |= 1 << DSI_CTRL_1_LCD2_VCH_SHIFT;
	if (!(dsi->mode_flags & MIPI_DSI_MODE_NO_EOT_PACKET))
		reg |= DSI_CTRL_1_EOTP;
	writel_relaxed(reg, dsi->regs + DSI_CTRL_1);

	/* Enable LCD1 video stream in master timing mode */
	writel(DSI_CTRL_0_LCD1_TX_EN | DSI_CTRL_0_LCD1_EN,
	       dsi->regs + DSI_CTRL_0);

	writel((mode->vdisplay << 16) | mode->vtotal,
	       dsi->regs + DSI_LCD1_TIMING_2);
}

static int mmp_dsi_write_fifo(struct mmp_dsi *dsi, const u8 *buf, size_t count)
{
	u32 val, cmd3;
	size_t i;
	int ret;

	for (i = 0; i < count; i += 4) {
		val = buf[i];
		if (i + 1 < count)
			val |= (u32)buf[i + 1] << 8;
		if (i + 2 < count)
			val |= (u32)buf[i + 2] << 16;
		if (i + 3 < count)
			val |= (u32)buf[i + 3] << 24;

		writel_relaxed(val, dsi->regs + DSI_CPU_WDAT_0);
		cmd3 = DSI_CPU_DAT_REQ | DSI_CPU_DAT_RW |
		       (i << DSI_CPU_DAT_ADDR_SHIFT);
		writel(cmd3, dsi->regs + DSI_CPU_CMD_3);

		ret = readl_poll_timeout_atomic(dsi->regs + DSI_CPU_CMD_3, val,
						!(val & DSI_CPU_DAT_REQ),
						1, 10000);
		if (ret)
			return ret;
	}

	return 0;
}

static ssize_t mmp_dsi_host_transfer(struct mipi_dsi_host *host,
				     const struct mipi_dsi_msg *msg)
{
	struct mmp_dsi *dsi = host_to_mmp_dsi(host);
	struct mipi_dsi_packet pkt;
	u8 buf[MMP_DSI_MAX_DATA_BYTES];
	bool is_lp = !!(msg->flags & MIPI_DSI_MSG_USE_LPM);
	bool is_short, turnaround;
	size_t count;
	u32 cmd0, val;
	int ret;

	ret = mipi_dsi_create_packet(&pkt, msg);
	if (ret)
		return ret;

	is_short = !mipi_dsi_packet_format_is_long(msg->type);
	turnaround = !!(msg->rx_buf && msg->rx_len);

	if (is_short) {
		count = 4;
		memcpy(buf, pkt.header, 4);
	} else {
		u16 crc;

		count = 4 + pkt.payload_length + 2;
		if (count > sizeof(buf))
			return -EINVAL;

		memcpy(buf, pkt.header, 4);
		memcpy(buf + 4, pkt.payload, pkt.payload_length);
		crc = mmp_dsi_crc16(pkt.payload, pkt.payload_length);
		buf[4 + pkt.payload_length] = crc & 0xff;
		buf[5 + pkt.payload_length] = (crc >> 8) & 0xff;
	}

	mutex_lock(&dsi->xfer_lock);

	ret = mmp_dsi_write_fifo(dsi, buf, count);
	if (ret) {
		dev_err(dsi->dev, "DSI FIFO write timeout\n");
		goto out_unlock;
	}

	cmd0 = DSI_CPU_CMD_REQ |
	       (is_short ? DSI_CPU_CMD_SP : 0) |
	       (turnaround ? DSI_CPU_CMD_TURN : 0) |
	       (is_lp ? DSI_CPU_CMD_TXLP : 0) |
	       ((is_lp ? count : count - 2) & DSI_CPU_CMD_WC_MASK);
	writel(cmd0, dsi->regs + DSI_CPU_CMD_0);

	ret = readl_poll_timeout(dsi->regs + DSI_CPU_CMD_0, val,
				 !(val & DSI_CPU_CMD_REQ), 10, 50000);
	if (ret) {
		dev_err(dsi->dev, "DSI command TX timeout\n");
		goto out_unlock;
	}

	if (turnaround) {
		u32 pkt_st, ptr, bcnt, i;
		u8 rx[MMP_DSI_MAX_DATA_BYTES];
		size_t copy_len;

		ret = readl_poll_timeout(dsi->regs + DSI_IRQ_ST, val,
					 val & DSI_IRQ_RX_PKT, 10, 50000);
		if (ret) {
			dev_err(dsi->dev, "DSI RX timeout\n");
			goto out_unlock;
		}

		pkt_st = readl_relaxed(dsi->regs + DSI_RX_PKT_ST_0);
		ptr = (pkt_st & DSI_RX_PKT0_PTR_MASK) >> DSI_RX_PKT0_PTR_SHIFT;
		bcnt = readl_relaxed(dsi->regs + DSI_RX_PKT_CTRL_1) &
		       DSI_RX_PKT_BCNT_MASK;
		bcnt = min_t(u32, bcnt, sizeof(rx));

		for (i = 0; i < bcnt; i++) {
			u32 rx_ctrl = readl_relaxed(dsi->regs + DSI_RX_PKT_CTRL);

			rx_ctrl &= ~DSI_RX_PKT_RD_PTR_MASK;
			rx_ctrl |= DSI_RX_PKT_RD_REQ |
				   (((ptr + i) & 0x3f) << DSI_RX_PKT_RD_PTR_SHIFT);
			writel(rx_ctrl, dsi->regs + DSI_RX_PKT_CTRL);

			ret = readl_poll_timeout_atomic(dsi->regs + DSI_RX_PKT_CTRL,
							val,
							!(val & DSI_RX_PKT_RD_REQ),
							1, 10000);
			if (ret)
				goto out_unlock;
			rx[i] = val & DSI_RX_PKT_RD_DATA_MASK;
		}

		switch (rx[0]) {
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_1BYTE:
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_1BYTE:
			copy_len = min_t(size_t, msg->rx_len, 1);
			memcpy(msg->rx_buf, &rx[1], copy_len);
			ret = copy_len;
			break;
		case MIPI_DSI_RX_GENERIC_SHORT_READ_RESPONSE_2BYTE:
		case MIPI_DSI_RX_DCS_SHORT_READ_RESPONSE_2BYTE:
			copy_len = min_t(size_t, msg->rx_len, 2);
			memcpy(msg->rx_buf, &rx[1], copy_len);
			ret = copy_len;
			break;
		case MIPI_DSI_RX_GENERIC_LONG_READ_RESPONSE:
		case MIPI_DSI_RX_DCS_LONG_READ_RESPONSE:
			copy_len = min_t(size_t, msg->rx_len,
					 rx[1] | (rx[2] << 8));
			if (bcnt >= 4 + copy_len)
				memcpy(msg->rx_buf, &rx[4], copy_len);
			ret = copy_len;
			break;
		default:
			ret = -EIO;
			break;
		}
	} else {
		ret = msg->tx_len;
	}

out_unlock:
	mutex_unlock(&dsi->xfer_lock);
	return ret;
}

static int mmp_dsi_bind(struct device *dev, struct device *master, void *data)
{
	struct mmp_dsi *dsi = dev_get_drvdata(dev);
	struct drm_device *drm = data;
	struct mmp_drm *mmp = to_mmp_drm(drm);

	mmp->dsi = dsi;
	return 0;
}

static void mmp_dsi_unbind(struct device *dev, struct device *master,
			   void *data)
{
	struct drm_device *drm = data;
	struct mmp_drm *mmp = to_mmp_drm(drm);

	mmp->dsi = NULL;
}

static const struct component_ops mmp_dsi_component_ops = {
	.bind = mmp_dsi_bind,
	.unbind = mmp_dsi_unbind,
};

static int mmp_dsi_host_attach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mmp_dsi *dsi = host_to_mmp_dsi(host);

	if (device->lanes < 1 || device->lanes > 4) {
		dev_err(dsi->dev, "unsupported DSI lane count: %u\n",
			device->lanes);
		return -EINVAL;
	}

	dsi->lanes = device->lanes;
	dsi->channel = device->channel;
	dsi->format = device->format;
	dsi->mode_flags = device->mode_flags;

	dsi->next_bridge = devm_drm_of_get_bridge(dsi->dev, dsi->dev->of_node,
						  1, 0);
	if (IS_ERR(dsi->next_bridge)) {
		int ret = PTR_ERR(dsi->next_bridge);

		dsi->next_bridge = NULL;
		return ret;
	}

	dsi->attached = true;
	return 0;
}

static int mmp_dsi_host_detach(struct mipi_dsi_host *host,
			       struct mipi_dsi_device *device)
{
	struct mmp_dsi *dsi = host_to_mmp_dsi(host);

	dsi->attached = false;
	return 0;
}

static const struct mipi_dsi_host_ops mmp_dsi_host_ops = {
	.attach = mmp_dsi_host_attach,
	.detach = mmp_dsi_host_detach,
	.transfer = mmp_dsi_host_transfer,
};

static int mmp_dsi_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct mmp_dsi *dsi = bridge_to_mmp_dsi(bridge);

	if (!dsi->next_bridge)
		return -ENODEV;

	return drm_bridge_attach(encoder, dsi->next_bridge, bridge, flags);
}

static void mmp_dsi_bridge_mode_set(struct drm_bridge *bridge,
				    const struct drm_display_mode *mode,
				    const struct drm_display_mode *adjusted_mode)
{
	struct mmp_dsi *dsi = bridge_to_mmp_dsi(bridge);

	drm_mode_copy(&dsi->mode, adjusted_mode);
}

static void mmp_dsi_bridge_atomic_pre_enable(struct drm_bridge *bridge,
					     struct drm_atomic_commit *state)
{
	struct mmp_dsi *dsi = bridge_to_mmp_dsi(bridge);
	int ret;

	ret = clk_prepare_enable(dsi->phy_slow_clk);
	if (ret) {
		dev_err(dsi->dev, "failed to enable dsi_phy_slow clock: %d\n",
			ret);
		return;
	}

	if (dsi->boot_active)
		return;

	mmp_dsi_reset(dsi, true);
	usleep_range(1000, 1500);

	mmp_dsi_set_cclk(dsi, false);
	mmp_dsi_reset(dsi, false);
	mmp_dsi_set_cclk(dsi, true);

	mmp_dsi_set_dphy_timing(dsi);
	mmp_dsi_set_lp_mode(dsi);
	msleep(32);
}

static void mmp_dsi_bridge_atomic_enable(struct drm_bridge *bridge,
					 struct drm_atomic_commit *state)
{
	struct mmp_dsi *dsi = bridge_to_mmp_dsi(bridge);

	if (dsi->boot_active) {
		dsi->boot_active = false;
		return;
	}

	/* Put all lanes into LP-11 stop state before starting HS video */
	mmp_dsi_lanes_enable(dsi, false);
	mmp_dsi_lanes_enable(dsi, true);
	usleep_range(1000, 1500);

	mmp_dsi_set_video_mode(dsi);
}

static void mmp_dsi_bridge_atomic_disable(struct drm_bridge *bridge,
					  struct drm_atomic_commit *state)
{
	struct mmp_dsi *dsi = bridge_to_mmp_dsi(bridge);
	u32 val;

	val = readl_relaxed(dsi->regs + DSI_CTRL_0);
	val &= ~(DSI_CTRL_0_LCD1_EN | DSI_CTRL_0_LCD1_TX_EN);
	writel(val, dsi->regs + DSI_CTRL_0);

	mmp_dsi_lanes_enable(dsi, false);
}

static void mmp_dsi_bridge_atomic_post_disable(struct drm_bridge *bridge,
					       struct drm_atomic_commit *state)
{
	struct mmp_dsi *dsi = bridge_to_mmp_dsi(bridge);

	mmp_dsi_set_cclk(dsi, false);
	mmp_dsi_reset(dsi, true);
	clk_disable_unprepare(dsi->phy_slow_clk);
}

static const struct drm_bridge_funcs mmp_dsi_bridge_funcs = {
	.attach = mmp_dsi_bridge_attach,
	.mode_set = mmp_dsi_bridge_mode_set,
	.atomic_pre_enable = mmp_dsi_bridge_atomic_pre_enable,
	.atomic_enable = mmp_dsi_bridge_atomic_enable,
	.atomic_disable = mmp_dsi_bridge_atomic_disable,
	.atomic_post_disable = mmp_dsi_bridge_atomic_post_disable,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
};

static int mmp_dsi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mmp_dsi *dsi;
	int ret;

	dsi = devm_drm_bridge_alloc(dev, struct mmp_dsi, bridge,
				    &mmp_dsi_bridge_funcs);
	if (IS_ERR(dsi))
		return PTR_ERR(dsi);

	dsi->dev = dev;
	mutex_init(&dsi->xfer_lock);

	dsi->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dsi->regs))
		return PTR_ERR(dsi->regs);

	dsi->phy_slow_clk = devm_clk_get(dev, "phy_slow");
	if (IS_ERR(dsi->phy_slow_clk))
		return dev_err_probe(dev, PTR_ERR(dsi->phy_slow_clk),
				     "failed to get phy_slow clock\n");

	dsi->host.dev = dev;
	dsi->host.ops = &mmp_dsi_host_ops;

	if ((readl_relaxed(dsi->regs + DSI_CTRL_0) &
	     (DSI_CTRL_0_LCD1_EN | DSI_CTRL_0_LCD1_TX_EN)) ==
	    (DSI_CTRL_0_LCD1_EN | DSI_CTRL_0_LCD1_TX_EN))
		dsi->boot_active = true;

	dsi->bridge.of_node = dev->of_node;
	dsi->bridge.type = DRM_MODE_CONNECTOR_DSI;
	drm_bridge_add(&dsi->bridge);

	platform_set_drvdata(pdev, dsi);

	ret = mipi_dsi_host_register(&dsi->host);
	if (ret) {
		drm_bridge_remove(&dsi->bridge);
		return dev_err_probe(dev, ret,
				     "failed to register MIPI DSI host\n");
	}

	ret = component_add(dev, &mmp_dsi_component_ops);
	if (ret) {
		mipi_dsi_host_unregister(&dsi->host);
		drm_bridge_remove(&dsi->bridge);
		return ret;
	}

	return 0;
}

static void mmp_dsi_remove(struct platform_device *pdev)
{
	struct mmp_dsi *dsi = platform_get_drvdata(pdev);

	component_del(&pdev->dev, &mmp_dsi_component_ops);
	mipi_dsi_host_unregister(&dsi->host);
	drm_bridge_remove(&dsi->bridge);
}

static const struct of_device_id mmp_dsi_of_match[] = {
	{ .compatible = "marvell,pxa988-dsi" },
	{ }
};
MODULE_DEVICE_TABLE(of, mmp_dsi_of_match);

struct platform_driver mmp_dsi_driver = {
	.probe = mmp_dsi_probe,
	.remove = mmp_dsi_remove,
	.driver = {
		.name = "mmp-dsi",
		.of_match_table = mmp_dsi_of_match,
	},
};
