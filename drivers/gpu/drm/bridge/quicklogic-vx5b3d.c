// SPDX-License-Identifier: GPL-2.0-only
/*
 * QuickLogic VX5B3D MIPI-DSI to LVDS bridge and PWM controller driver
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/pwm.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>

/* QuickLogic I2C / DSI generic CSR framing */
#define VX5B3D_I2C_CTRL_GEN		0x09
#define VX5B3D_DSI_GEN_LWRITE		0x29
#define VX5B3D_DSI_GEN_READ2		0x24
#define VX5B3D_VENDOR_ID_1		0x05
#define VX5B3D_VENDOR_ID_2		0x01
#define VX5B3D_CMD_CSR_WRITE		0x40
#define VX5B3D_CMD_CSR_OFFSET		0x41

/* Key CSR addresses */
#define VX5B3D_REG_PWM_OUT_EN		0x138
#define VX5B3D_REG_PLL_LOCK		0x154
#define VX5B3D_REG_SYS_RESET		0x158
#define VX5B3D_REG_PWM_CTRL		0x15c
#define VX5B3D_REG_PWM_PERIOD		0x160
#define VX5B3D_REG_PWM_DUTY		0x164
#define VX5B3D_REG_LVDS_TX_CTRL		0x604
#define VX5B3D_REG_PLL_CTRL0		0x700

#define VX5B3D_PWM_PERIOD_VAL		2040
#define VX5B3D_PWM_DEFAULT_PERIOD_NS	158730 /* ~6.3 kHz */
#define VX5B3D_PWM_OUT_EN_VAL		0x3fff0000
#define VX5B3D_PWM_CTRL_ENABLE		0x5
#define VX5B3D_PWM_CTRL_DISABLE		0x0
#define VX5B3D_LVDS_TX_ENABLE		0x3fffffe0
#define VX5B3D_LVDS_TX_DISABLE		0x3fffffff

struct vx5b3d {
	struct drm_bridge bridge;
	struct drm_bridge *panel_bridge;
	struct device *dev;
	struct i2c_client *client;
	struct mipi_dsi_device *dsi;

	struct clk *vcxo;
	struct regulator *vdd12;
	struct regulator *vdd18;
	struct regulator *vdd33;
	struct gpio_desc *reset_gpio;

	struct mutex lock; /* serializes CSR I2C/DSI transactions */
	ktime_t last_pwm_update;
	bool boot_active;
	bool bridge_enabled;
	bool pwm_enabled;
	u32 pwm_duty;
};

static struct vx5b3d *bridge_to_vx5b3d(struct drm_bridge *bridge)
{
	return container_of(bridge, struct vx5b3d, bridge);
}

static int vx5b3d_i2c_write32_locked(struct vx5b3d *ctx, u16 reg, u32 val)
{
	u8 buf[11] = {
		VX5B3D_I2C_CTRL_GEN,
		VX5B3D_DSI_GEN_LWRITE,
		VX5B3D_VENDOR_ID_1,
		VX5B3D_VENDOR_ID_2,
		VX5B3D_CMD_CSR_WRITE,
		reg & 0xff,
		(reg >> 8) & 0xff,
		val & 0xff,
		(val >> 8) & 0xff,
		(val >> 16) & 0xff,
		(val >> 24) & 0xff,
	};
	int ret;

	ret = i2c_master_send(ctx->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;
	if (ret != sizeof(buf))
		return -EIO;

	usleep_range(10, 20);
	return 0;
}

static int vx5b3d_i2c_write32(struct vx5b3d *ctx, u16 reg, u32 val)
{
	int ret;

	mutex_lock(&ctx->lock);
	ret = vx5b3d_i2c_write32_locked(ctx, reg, val);
	mutex_unlock(&ctx->lock);

	return ret;
}

static int vx5b3d_i2c_read32_locked(struct vx5b3d *ctx, u16 reg, u32 *val)
{
	u8 offset_buf[9] = {
		VX5B3D_I2C_CTRL_GEN,
		VX5B3D_DSI_GEN_LWRITE,
		VX5B3D_VENDOR_ID_1,
		VX5B3D_VENDOR_ID_2,
		VX5B3D_CMD_CSR_OFFSET,
		reg & 0xff,
		(reg >> 8) & 0xff,
		4,
		0,
	};
	u8 read_req[4] = {
		VX5B3D_I2C_CTRL_GEN,
		VX5B3D_DSI_GEN_READ2,
		VX5B3D_VENDOR_ID_1,
		VX5B3D_VENDOR_ID_2,
	};
	u8 rx[4];
	struct i2c_msg msgs[3] = {
		{
			.addr = ctx->client->addr,
			.flags = 0,
			.len = sizeof(offset_buf),
			.buf = offset_buf,
		},
		{
			.addr = ctx->client->addr,
			.flags = 0,
			.len = sizeof(read_req),
			.buf = read_req,
		},
		{
			.addr = ctx->client->addr,
			.flags = I2C_M_RD,
			.len = sizeof(rx),
			.buf = rx,
		},
	};
	int ret;

	ret = i2c_transfer(ctx->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	*val = rx[0] | (rx[1] << 8) | (rx[2] << 16) | ((u32)rx[3] << 24);
	return 0;
}

static int vx5b3d_i2c_read32(struct vx5b3d *ctx, u16 reg, u32 *val)
{
	int ret;

	mutex_lock(&ctx->lock);
	ret = vx5b3d_i2c_read32_locked(ctx, reg, val);
	mutex_unlock(&ctx->lock);

	return ret;
}

static int vx5b3d_csr_write32_locked(struct vx5b3d *ctx, u16 reg, u32 val)
{
	if (ctx->client)
		return vx5b3d_i2c_write32_locked(ctx, reg, val);

	if (ctx->dsi) {
		u8 payload[9] = {
			VX5B3D_VENDOR_ID_1,
			VX5B3D_VENDOR_ID_2,
			VX5B3D_CMD_CSR_WRITE,
			reg & 0xff,
			(reg >> 8) & 0xff,
			val & 0xff,
			(val >> 8) & 0xff,
			(val >> 16) & 0xff,
			(val >> 24) & 0xff,
		};
		ssize_t ret;

		ret = mipi_dsi_generic_write(ctx->dsi, payload, sizeof(payload));
		if (ret < 0)
			return ret;
		udelay(1);
		return 0;
	}

	return -ENODEV;
}

static int vx5b3d_program_csrs(struct vx5b3d *ctx)
{
	static const struct {
		u16 reg;
		u32 val;
	} pll_seq1[] = {
		{ 0x700, 0x6c900040 },
		{ 0x704, 0x0003040a }, /* 48.05 MHz LVDS pixel clock */
		{ 0x70c, 0x00004604 },
		{ 0x710, 0x054d000b },
		{ 0x714, 0x00000020 },
		{ 0x718, 0x00000102 },
		{ 0x71c, 0x00a8002f },
		{ 0x720, 0x00000000 },
		{ VX5B3D_REG_PLL_LOCK, 0x00000000 },
		{ VX5B3D_REG_PLL_LOCK, 0x80000000 },
	}, pll_seq2[] = {
		{ 0x700, 0x6c900840 },
		{ 0x70c, 0x00005e56 },
		{ 0x718, 0x00000202 },
		{ VX5B3D_REG_PLL_LOCK, 0x00000000 },
		{ VX5B3D_REG_PLL_LOCK, 0x80000000 },
	}, main_seq[] = {
		{ 0x37c, 0x00001063 },
		{ 0x380, 0x82a86030 },
		{ 0x384, 0x2861408b },
		{ 0x388, 0x00130285 },
		{ 0x38c, 0x10630009 },
		{ 0x394, 0x400b82a8 },
		{ 0x600, 0x016cc78c },
		{ VX5B3D_REG_LVDS_TX_CTRL, VX5B3D_LVDS_TX_DISABLE },
		{ 0x608, 0x00000d8c },
		{ VX5B3D_REG_PLL_LOCK, 0x00000000 },
		{ VX5B3D_REG_PLL_LOCK, 0x80000000 },
		{ 0x120, 0x00000005 },
		{ 0x124, 0x1892c400 },
		{ 0x128, 0x00102806 },
		{ 0x12c, 0x00000062 },
		{ 0x130, 0x00003c18 },
		{ 0x134, 0x00000015 },
		{ VX5B3D_REG_PWM_OUT_EN, 0x00ff8000 },
		{ 0x13c, 0x00000000 },
		{ 0x114, 0x000c6302 },
		{ 0x140, 0x00010000 },
		{ 0x174, 0x00000000 },
		{ 0x404, 0x55550822 },
		{ 0x418, 0x555502ff },
		{ 0x410, 0x05e50300 },
		{ 0x20c, 0x00000124 },
		{ 0x21c, 0x00000000 },
		{ 0x224, 0x00000007 },
		{ 0x228, 0x00050001 },
		{ 0x22c, 0x0000ff03 },
		{ 0x230, 0x00000001 },
		{ 0x234, 0xca033e10 },
		{ 0x238, 0x00000060 },
		{ 0x23c, 0x82e86030 },
		{ 0x244, 0x001e0285 },
		{ 0x258, 0x00060062 },
		{ 0x400, 0x00000000 },
		{ VX5B3D_REG_SYS_RESET, 0x00000000 },
		{ VX5B3D_REG_SYS_RESET, 0x00000001 },
	};
	unsigned int i;
	int ret;

	mutex_lock(&ctx->lock);

	for (i = 0; i < ARRAY_SIZE(pll_seq1); i++) {
		ret = vx5b3d_csr_write32_locked(ctx, pll_seq1[i].reg,
						pll_seq1[i].val);
		if (ret)
			goto out_unlock;
	}
	usleep_range(1000, 2000);

	for (i = 0; i < ARRAY_SIZE(pll_seq2); i++) {
		ret = vx5b3d_csr_write32_locked(ctx, pll_seq2[i].reg,
						pll_seq2[i].val);
		if (ret)
			goto out_unlock;
	}
	usleep_range(1000, 2000);

	for (i = 0; i < ARRAY_SIZE(main_seq); i++) {
		ret = vx5b3d_csr_write32_locked(ctx, main_seq[i].reg,
						main_seq[i].val);
		if (ret)
			goto out_unlock;
	}

out_unlock:
	mutex_unlock(&ctx->lock);
	if (!ret)
		usleep_range(10000, 12000);

	return ret;
}

#if IS_ENABLED(CONFIG_PWM)
static int vx5b3d_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			    const struct pwm_state *state)
{
	struct vx5b3d *ctx = *(struct vx5b3d **)pwmchip_get_drvdata(chip);
	u32 duty = 0;
	int ret = 0;

	if (state->polarity != PWM_POLARITY_NORMAL)
		return -EINVAL;

	if (state->enabled && state->period > 0 && state->duty_cycle > 0) {
		u64 tmp = mul_u64_u32_div(state->duty_cycle,
					  VX5B3D_PWM_PERIOD_VAL,
					  state->period);
		duty = min_t(u64, tmp, VX5B3D_PWM_PERIOD_VAL);
	}

	mutex_lock(&ctx->lock);
	if (ctx->last_pwm_update) {
		s64 elapsed_us = ktime_us_delta(ktime_get(),
						ctx->last_pwm_update);

		if (elapsed_us >= 0 && elapsed_us < 17000) {
			unsigned long wait_us = 17000 - elapsed_us;

			usleep_range(wait_us, wait_us + 1000);
		}
	}

	if (state->enabled && duty > 0) {
		if (!ctx->pwm_enabled) {
			ret |= vx5b3d_i2c_write32_locked(ctx,
							 VX5B3D_REG_PWM_PERIOD,
							 VX5B3D_PWM_PERIOD_VAL);
			ret |= vx5b3d_i2c_write32_locked(ctx,
							 VX5B3D_REG_PWM_OUT_EN,
							 VX5B3D_PWM_OUT_EN_VAL);
		}
		if (!ctx->pwm_enabled || ctx->pwm_duty != duty)
			ret |= vx5b3d_i2c_write32_locked(ctx,
							 VX5B3D_REG_PWM_DUTY,
							 duty);
		if (!ctx->pwm_enabled)
			ret |= vx5b3d_i2c_write32_locked(ctx,
							 VX5B3D_REG_PWM_CTRL,
							 VX5B3D_PWM_CTRL_ENABLE);
		ctx->pwm_enabled = true;
	} else {
		if (ctx->pwm_enabled || ctx->pwm_duty != 0) {
			ret |= vx5b3d_i2c_write32_locked(ctx,
							 VX5B3D_REG_PWM_DUTY,
							 0);
			ret |= vx5b3d_i2c_write32_locked(ctx,
							 VX5B3D_REG_PWM_CTRL,
							 VX5B3D_PWM_CTRL_DISABLE);
		}
		ctx->pwm_enabled = false;
	}
	ctx->pwm_duty = duty;
	ctx->last_pwm_update = ktime_get();
	mutex_unlock(&ctx->lock);
	if (ret)
		dev_err_ratelimited(ctx->dev, "pwm_apply failed: %d\n", ret);

	return ret;
}

static int vx5b3d_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
				struct pwm_state *state)
{
	struct vx5b3d *ctx = *(struct vx5b3d **)pwmchip_get_drvdata(chip);
	u32 period_reg = VX5B3D_PWM_PERIOD_VAL;
	u32 duty_reg = 0;
	u32 ctrl_reg = 0;
	int ret;

	mutex_lock(&ctx->lock);
	ret = vx5b3d_i2c_read32_locked(ctx, VX5B3D_REG_PWM_PERIOD, &period_reg);
	if (!ret)
		ret = vx5b3d_i2c_read32_locked(ctx, VX5B3D_REG_PWM_DUTY,
					       &duty_reg);
	if (!ret)
		ret = vx5b3d_i2c_read32_locked(ctx, VX5B3D_REG_PWM_CTRL,
					       &ctrl_reg);
	mutex_unlock(&ctx->lock);

	state->polarity = PWM_POLARITY_NORMAL;
	state->period = VX5B3D_PWM_DEFAULT_PERIOD_NS;

	if (ret || period_reg == 0) {
		state->enabled = false;
		state->duty_cycle = 0;
		return 0;
	}

	state->enabled = (ctrl_reg & VX5B3D_PWM_CTRL_ENABLE) && duty_reg > 0;
	state->duty_cycle = mul_u64_u32_div(min(duty_reg, period_reg),
					    VX5B3D_PWM_DEFAULT_PERIOD_NS,
					    period_reg);
	return 0;
}

static const struct pwm_ops vx5b3d_pwm_ops = {
	.apply = vx5b3d_pwm_apply,
	.get_state = vx5b3d_pwm_get_state,
};

static int vx5b3d_pwm_init(struct vx5b3d *ctx)
{
	struct pwm_chip *chip;

	chip = devm_pwmchip_alloc(ctx->dev, 1, sizeof(ctx));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	*(struct vx5b3d **)pwmchip_get_drvdata(chip) = ctx;
	chip->ops = &vx5b3d_pwm_ops;

	return devm_pwmchip_add(ctx->dev, chip);
}
#else
static int vx5b3d_pwm_init(struct vx5b3d *ctx)
{
	return 0;
}
#endif

static int vx5b3d_attach(struct drm_bridge *bridge,
			 struct drm_encoder *encoder,
			 enum drm_bridge_attach_flags flags)
{
	struct vx5b3d *ctx = bridge_to_vx5b3d(bridge);

	if (!ctx->panel_bridge) {
		ctx->panel_bridge = devm_drm_of_get_bridge(ctx->dev,
							   ctx->dev->of_node,
							   1, 0);
		if (IS_ERR(ctx->panel_bridge)) {
			int ret = PTR_ERR(ctx->panel_bridge);

			ctx->panel_bridge = NULL;
			if (ret == -ENODEV)
				return 0;
			return ret;
		}
	}

	return drm_bridge_attach(encoder, ctx->panel_bridge,
				 &ctx->bridge, flags);
}

static void vx5b3d_detach(struct drm_bridge *bridge)
{
	struct vx5b3d *ctx = bridge_to_vx5b3d(bridge);

	ctx->dsi = NULL;
}

static void vx5b3d_atomic_pre_enable(struct drm_bridge *bridge,
				     struct drm_atomic_commit *state)
{
	struct vx5b3d *ctx = bridge_to_vx5b3d(bridge);
	int ret;

	ret = clk_prepare_enable(ctx->vcxo);
	if (ret) {
		dev_err(ctx->dev, "failed to enable vcxo clock: %d\n", ret);
		return;
	}

	if (ctx->vdd12) {
		ret = regulator_enable(ctx->vdd12);
		if (ret) {
			dev_err(ctx->dev, "failed to enable vdd12: %d\n", ret);
			goto err_clk;
		}
	}

	if (ctx->vdd18) {
		ret = regulator_enable(ctx->vdd18);
		if (ret) {
			dev_err(ctx->dev, "failed to enable vdd18: %d\n", ret);
			goto err_vdd12;
		}
	}

	if (ctx->vdd33) {
		ret = regulator_enable(ctx->vdd33);
		if (ret) {
			dev_err(ctx->dev, "failed to enable vdd33: %d\n", ret);
			goto err_vdd18;
		}
	}

	usleep_range(10000, 12000);

	if (ctx->boot_active) {
		ctx->bridge_enabled = true;
		return;
	}

	if (ctx->reset_gpio) {
		gpiod_direction_output(ctx->reset_gpio, 1);
		usleep_range(20, 40);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		msleep(32);
	}

	ret = vx5b3d_program_csrs(ctx);
	if (ret)
		dev_err(ctx->dev, "CSR programming failed: %d\n", ret);

	ctx->bridge_enabled = true;
	return;

err_vdd18:
	if (ctx->vdd18)
		regulator_disable(ctx->vdd18);
err_vdd12:
	if (ctx->vdd12)
		regulator_disable(ctx->vdd12);
err_clk:
	clk_disable_unprepare(ctx->vcxo);
}

static void vx5b3d_atomic_enable(struct drm_bridge *bridge,
				 struct drm_atomic_commit *state)
{
	struct vx5b3d *ctx = bridge_to_vx5b3d(bridge);

	if (ctx->boot_active) {
		ctx->boot_active = false;
		return;
	}

	mutex_lock(&ctx->lock);
	vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_PWM_PERIOD,
				  VX5B3D_PWM_PERIOD_VAL);
	vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_LVDS_TX_CTRL,
				  VX5B3D_LVDS_TX_ENABLE);
	mutex_unlock(&ctx->lock);

	msleep(110);

	mutex_lock(&ctx->lock);
	vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_PWM_OUT_EN,
				  VX5B3D_PWM_OUT_EN_VAL);
	if (ctx->pwm_enabled && ctx->pwm_duty > 0) {
		vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_PWM_DUTY,
					  ctx->pwm_duty);
		vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_PWM_CTRL,
					  VX5B3D_PWM_CTRL_ENABLE);
	}
	{
		u32 pll0 = 0, lvds = 0;

		vx5b3d_i2c_read32_locked(ctx, VX5B3D_REG_PLL_CTRL0, &pll0);
		vx5b3d_i2c_read32_locked(ctx, VX5B3D_REG_LVDS_TX_CTRL, &lvds);
		dev_dbg(ctx->dev, "VX5B3D enabled (pll0=0x%08x lvds_tx=0x%08x)\n",
			pll0, lvds);
	}
	mutex_unlock(&ctx->lock);
}

static void vx5b3d_atomic_disable(struct drm_bridge *bridge,
				  struct drm_atomic_commit *state)
{
	struct vx5b3d *ctx = bridge_to_vx5b3d(bridge);

	mutex_lock(&ctx->lock);
	vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_PWM_DUTY, 0);
	vx5b3d_i2c_write32_locked(ctx, VX5B3D_REG_PWM_CTRL,
				  VX5B3D_PWM_CTRL_DISABLE);
	mutex_unlock(&ctx->lock);

	msleep(100);

	vx5b3d_i2c_write32(ctx, VX5B3D_REG_LVDS_TX_CTRL,
			   VX5B3D_LVDS_TX_DISABLE);
	msleep(30);
}

static void vx5b3d_atomic_post_disable(struct drm_bridge *bridge,
				       struct drm_atomic_commit *state)
{
	struct vx5b3d *ctx = bridge_to_vx5b3d(bridge);

	if (!ctx->bridge_enabled)
		return;

	if (ctx->reset_gpio) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		usleep_range(20, 40);
	}

	if (ctx->vdd33)
		regulator_disable(ctx->vdd33);
	if (ctx->vdd18)
		regulator_disable(ctx->vdd18);
	if (ctx->vdd12)
		regulator_disable(ctx->vdd12);

	clk_disable_unprepare(ctx->vcxo);
	msleep(350);

	ctx->bridge_enabled = false;
}

static enum drm_mode_status
vx5b3d_mode_valid(struct drm_bridge *bridge,
		  const struct drm_display_info *info,
		  const struct drm_display_mode *mode)
{
	if (mode->clock < 20000 || mode->clock > 85000)
		return MODE_CLOCK_RANGE;

	return MODE_OK;
}

static u32 *
vx5b3d_atomic_get_input_bus_fmts(struct drm_bridge *bridge,
				 struct drm_bridge_state *bridge_state,
				 struct drm_crtc_state *crtc_state,
				 struct drm_connector_state *conn_state,
				 u32 output_fmt,
				 unsigned int *num_input_fmts)
{
	u32 *input_fmts;

	*num_input_fmts = 0;

	input_fmts = kcalloc(1, sizeof(*input_fmts), GFP_KERNEL);
	if (!input_fmts)
		return NULL;

	input_fmts[0] = MEDIA_BUS_FMT_RGB888_1X24;
	*num_input_fmts = 1;

	return input_fmts;
}

static const struct drm_bridge_funcs vx5b3d_bridge_funcs = {
	.attach			= vx5b3d_attach,
	.detach			= vx5b3d_detach,
	.atomic_pre_enable	= vx5b3d_atomic_pre_enable,
	.atomic_enable		= vx5b3d_atomic_enable,
	.atomic_disable		= vx5b3d_atomic_disable,
	.atomic_post_disable	= vx5b3d_atomic_post_disable,
	.mode_valid		= vx5b3d_mode_valid,
	.atomic_duplicate_state	= drm_atomic_helper_bridge_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_bridge_destroy_state,
	.atomic_create_state	= drm_atomic_helper_bridge_create_state,
	.atomic_get_input_bus_fmts = vx5b3d_atomic_get_input_bus_fmts,
};

static int vx5b3d_host_attach(struct vx5b3d *ctx)
{
	struct device *dev = ctx->dev;
	struct device_node *host_node;
	struct mipi_dsi_host *host;
	struct mipi_dsi_device *dsi;
	const struct mipi_dsi_device_info info = {
		.type = "vx5b3d",
		.channel = 0,
		.node = NULL,
	};
	int ret;

	host_node = of_graph_get_remote_node(dev->of_node, 0, 0);
	if (!host_node)
		return 0;

	host = of_find_mipi_dsi_host_by_node(host_node);
	of_node_put(host_node);
	if (!host)
		return -EPROBE_DEFER;

	dsi = devm_mipi_dsi_device_register_full(dev, host, &info);
	if (IS_ERR(dsi))
		return PTR_ERR(dsi);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_HSE |
			  MIPI_DSI_MODE_NO_EOT_PACKET | MIPI_DSI_MODE_LPM;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	return 0;
}

static int vx5b3d_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct vx5b3d *ctx;
	u32 pll0 = 0, pwm_period = 0;
	int ret;

	ctx = devm_drm_bridge_alloc(dev, struct vx5b3d, bridge,
				    &vx5b3d_bridge_funcs);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dev = dev;
	ctx->client = client;
	mutex_init(&ctx->lock);

	ctx->vcxo = devm_clk_get_optional(dev, "vcxo");
	if (IS_ERR(ctx->vcxo))
		return dev_err_probe(dev, PTR_ERR(ctx->vcxo),
				     "failed to get vcxo clock\n");

	ctx->vdd12 = devm_regulator_get_optional(dev, "vdd12");
	if (IS_ERR(ctx->vdd12)) {
		if (PTR_ERR(ctx->vdd12) == -ENODEV)
			ctx->vdd12 = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(ctx->vdd12),
					     "failed to get vdd12 regulator\n");
	}

	ctx->vdd18 = devm_regulator_get_optional(dev, "vdd18");
	if (IS_ERR(ctx->vdd18)) {
		if (PTR_ERR(ctx->vdd18) == -ENODEV)
			ctx->vdd18 = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(ctx->vdd18),
					     "failed to get vdd18 regulator\n");
	}

	ctx->vdd33 = devm_regulator_get_optional(dev, "vdd33");
	if (IS_ERR(ctx->vdd33)) {
		if (PTR_ERR(ctx->vdd33) == -ENODEV)
			ctx->vdd33 = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(ctx->vdd33),
					     "failed to get vdd33 regulator\n");
	}

	/*
	 * Do not toggle reset during probe so an active bootloader framebuffer
	 * remains undisturbed until the DRM bridge atomic enable sequence runs.
	 */
	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset GPIO\n");

	if (!vx5b3d_i2c_read32(ctx, VX5B3D_REG_PLL_CTRL0, &pll0) &&
	    !vx5b3d_i2c_read32(ctx, VX5B3D_REG_PWM_PERIOD, &pwm_period)) {
		u32 lvds_tx = 0;

		if (!vx5b3d_i2c_read32(ctx, VX5B3D_REG_LVDS_TX_CTRL, &lvds_tx) &&
		    pll0 != 0 && lvds_tx == VX5B3D_LVDS_TX_ENABLE)
			ctx->boot_active = true;
		dev_info(dev, "QuickLogic VX5B3D detected (pll0=0x%08x pwm_period=%u%s)\n",
			 pll0, pwm_period,
			 ctx->boot_active ? " handoff" : "");
	}

	ret = vx5b3d_pwm_init(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register PWM chip\n");

	i2c_set_clientdata(client, ctx);

	ctx->bridge.of_node = dev->of_node;
	ctx->bridge.pre_enable_prev_first = true;
	ctx->bridge.type = DRM_MODE_CONNECTOR_LVDS;
	drm_bridge_add(&ctx->bridge);

	ret = vx5b3d_host_attach(ctx);
	if (ret) {
		drm_bridge_remove(&ctx->bridge);
		return dev_err_probe(dev, ret, "failed to attach DSI host\n");
	}

	return 0;
}

static void vx5b3d_remove(struct i2c_client *client)
{
	struct vx5b3d *ctx = i2c_get_clientdata(client);

	drm_bridge_remove(&ctx->bridge);
}

static const struct of_device_id vx5b3d_of_match[] = {
	{ .compatible = "quicklogic,vx5b3d" },
	{ }
};
MODULE_DEVICE_TABLE(of, vx5b3d_of_match);

static const struct i2c_device_id vx5b3d_id[] = {
	{ "vx5b3d" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, vx5b3d_id);

static struct i2c_driver vx5b3d_driver = {
	.probe = vx5b3d_probe,
	.remove = vx5b3d_remove,
	.id_table = vx5b3d_id,
	.driver = {
		.name = "quicklogic-vx5b3d",
		.of_match_table = vx5b3d_of_match,
	},
};
module_i2c_driver(vx5b3d_driver);

MODULE_DESCRIPTION("QuickLogic VX5B3D MIPI-DSI to LVDS bridge and PWM driver");
MODULE_LICENSE("GPL");
