// SPDX-License-Identifier: GPL-2.0-only
/*
 * V4L2 subdev driver for Siliconfile SR200PC20M 2MP YUV camera sensor.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-subdev.h>

#include "sr200pc20m-regs.h"

#define SR200PC20M_REG_PAGE		0x03
#define SR200PC20M_REG_CHIP_ID		0x04
#define SR200PC20M_REG_SLEEP		0x01
#define SR200PC20M_SLEEP_ON		0x31
#define SR200PC20M_REG_DELAY		0xff
#define SR200PC20M_CHIP_ID		0xb4

struct sr200pc20m_mode {
	u32 width;
	u32 height;
	const u16 *regs;
	size_t num_regs;
};

static const struct sr200pc20m_mode sr200pc20m_modes[] = {
	{
		.width = 640,
		.height = 480,
		.regs = sr200pc20m_vga_regs,
		.num_regs = ARRAY_SIZE(sr200pc20m_vga_regs),
	},
	{
		.width = 1600,
		.height = 1200,
		.regs = sr200pc20m_uxga_regs,
		.num_regs = ARRAY_SIZE(sr200pc20m_uxga_regs),
	},
};

static const char * const sr200pc20m_supply_names[] = {
	"vddio",
	"vdda",
};

struct sr200pc20m {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *mclk;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(sr200pc20m_supply_names)];
	struct mutex lock; /* protects power_count, mode, applied_mode, initialized */
	int power_count;
	bool initialized;
	const struct sr200pc20m_mode *mode;
	const struct sr200pc20m_mode *applied_mode;
};

static inline struct sr200pc20m *to_sr200pc20m(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sr200pc20m, sd);
}

static int sr200pc20m_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	return i2c_smbus_write_byte_data(client, reg, val);
}

static int sr200pc20m_write_array(struct i2c_client *client,
				  const u16 *regs, size_t count)
{
	size_t i;
	int ret;

	for (i = 0; i < count; i++) {
		u8 reg = regs[i] >> 8;
		u8 val = regs[i] & 0xff;

		if (reg == SR200PC20M_REG_DELAY) {
			if (val)
				msleep(val * 10);
			continue;
		}

		ret = sr200pc20m_write_reg(client, reg, val);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int sr200pc20m_read_id(struct i2c_client *client, u8 *id)
{
	int ret;

	ret = sr200pc20m_write_reg(client, SR200PC20M_REG_PAGE, 0x00);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_read_byte_data(client, SR200PC20M_REG_CHIP_ID);
	if (ret < 0)
		return ret;

	*id = ret & 0xff;
	return 0;
}

static int sr200pc20m_power_on(struct sr200pc20m *sensor)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(sensor->supplies),
				    sensor->supplies);
	if (ret)
		return ret;

	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(sensor->enable_gpio, 1);
	usleep_range(1000, 1500);

	ret = clk_prepare_enable(sensor->mclk);
	if (ret) {
		gpiod_set_value_cansleep(sensor->enable_gpio, 0);
		regulator_bulk_disable(ARRAY_SIZE(sensor->supplies),
				       sensor->supplies);
		return ret;
	}

	msleep(40);

	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(sensor->reset_gpio, 0);
	usleep_range(5000, 6000);

	return 0;
}

static void sr200pc20m_power_off(struct sr200pc20m *sensor)
{
	gpiod_set_value_cansleep(sensor->reset_gpio, 1);
	usleep_range(1000, 1500);

	clk_disable_unprepare(sensor->mclk);
	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(sensor->enable_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(sensor->supplies), sensor->supplies);
	sensor->initialized = false;
	sensor->applied_mode = NULL;
}

static int sr200pc20m_s_power(struct v4l2_subdev *sd, int on)
{
	struct sr200pc20m *sensor = to_sr200pc20m(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);

	if (on) {
		if (sensor->power_count == 0) {
			ret = sr200pc20m_power_on(sensor);
			if (ret)
				goto out;
		}
		sensor->power_count++;
	} else {
		if (sensor->power_count > 0 && --sensor->power_count == 0)
			sr200pc20m_power_off(sensor);
	}

out:
	mutex_unlock(&sensor->lock);
	return ret;
}

static int sr200pc20m_reset(struct v4l2_subdev *sd, u32 val)
{
	return 0;
}

static int sr200pc20m_init(struct v4l2_subdev *sd, u32 val)
{
	struct sr200pc20m *sensor = to_sr200pc20m(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (!sensor->initialized) {
		ret = sr200pc20m_write_array(sensor->client,
					     sr200pc20m_init_regs,
					     ARRAY_SIZE(sr200pc20m_init_regs));
		if (!ret) {
			sensor->initialized = true;
			sensor->applied_mode = NULL;
		}
	}
	mutex_unlock(&sensor->lock);

	return ret;
}

static int sr200pc20m_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct sr200pc20m *sensor = to_sr200pc20m(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (!enable) {
		if (sensor->power_count > 0) {
			ret = sr200pc20m_write_reg(sensor->client,
						   SR200PC20M_REG_PAGE, 0x00);
			if (!ret)
				ret = sr200pc20m_write_reg(sensor->client,
							   SR200PC20M_REG_SLEEP,
							   SR200PC20M_SLEEP_ON);
		}
		sensor->applied_mode = NULL;
		goto out;
	}

	if (!sensor->initialized) {
		ret = sr200pc20m_write_array(sensor->client,
					     sr200pc20m_init_regs,
					     ARRAY_SIZE(sr200pc20m_init_regs));
		if (ret)
			goto out;
		sensor->initialized = true;
		sensor->applied_mode = NULL;
	}

	if (sensor->applied_mode != sensor->mode) {
		ret = sr200pc20m_write_array(sensor->client, sensor->mode->regs,
					     sensor->mode->num_regs);
		if (!ret)
			sensor->applied_mode = sensor->mode;
	}
out:
	mutex_unlock(&sensor->lock);
	return ret;
}

static int sr200pc20m_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *sd_state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_UYVY8_2X8;
	return 0;
}

static int sr200pc20m_enum_frame_size(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *sd_state,
				      struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(sr200pc20m_modes))
		return -EINVAL;

	if (fse->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fse->min_width = sr200pc20m_modes[fse->index].width;
	fse->max_width = sr200pc20m_modes[fse->index].width;
	fse->min_height = sr200pc20m_modes[fse->index].height;
	fse->max_height = sr200pc20m_modes[fse->index].height;

	return 0;
}

static int sr200pc20m_enum_frame_interval(struct v4l2_subdev *sd,
					  struct v4l2_subdev_state *sd_state,
					  struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->index > 0)
		return -EINVAL;

	if (fie->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fie->interval.numerator = 1;
	fie->interval.denominator = (fie->width > 640) ? 15 : 30;
	return 0;
}

static const struct sr200pc20m_mode *sr200pc20m_find_mode(u32 w, u32 h)
{
	const struct sr200pc20m_mode *best = &sr200pc20m_modes[0];
	unsigned int best_diff = UINT_MAX;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(sr200pc20m_modes); i++) {
		unsigned int diff = abs((int)sr200pc20m_modes[i].width - (int)w) +
				    abs((int)sr200pc20m_modes[i].height - (int)h);

		if (diff < best_diff) {
			best_diff = diff;
			best = &sr200pc20m_modes[i];
		}
	}

	return best;
}

static int sr200pc20m_get_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_format *format)
{
	struct sr200pc20m *sensor = to_sr200pc20m(sd);

	if (format->which == V4L2_SUBDEV_FORMAT_TRY && sd_state && sd_state->sd) {
		struct v4l2_mbus_framefmt *try_fmt;

		try_fmt = v4l2_subdev_state_get_format(sd_state, format->pad);
		format->format = *try_fmt;
		return 0;
	}

	mutex_lock(&sensor->lock);
	format->format.width = sensor->mode->width;
	format->format.height = sensor->mode->height;
	format->format.code = MEDIA_BUS_FMT_UYVY8_2X8;
	format->format.field = V4L2_FIELD_NONE;
	format->format.colorspace = V4L2_COLORSPACE_JPEG;
	mutex_unlock(&sensor->lock);

	return 0;
}

static int sr200pc20m_set_fmt(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *sd_state,
			      struct v4l2_subdev_format *format)
{
	struct sr200pc20m *sensor = to_sr200pc20m(sd);
	const struct sr200pc20m_mode *mode;

	mode = sr200pc20m_find_mode(format->format.width,
				    format->format.height);

	format->format.width = mode->width;
	format->format.height = mode->height;
	format->format.code = MEDIA_BUS_FMT_UYVY8_2X8;
	format->format.field = V4L2_FIELD_NONE;
	format->format.colorspace = V4L2_COLORSPACE_JPEG;

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		if (sd_state && sd_state->sd) {
			struct v4l2_mbus_framefmt *try_fmt;

			try_fmt = v4l2_subdev_state_get_format(sd_state,
							       format->pad);
			*try_fmt = format->format;
		}
		return 0;
	}

	mutex_lock(&sensor->lock);
	sensor->mode = mode;
	if (sensor->power_count > 0) {
		int ret = 0;

		if (!sensor->initialized) {
			ret = sr200pc20m_write_array(sensor->client,
						     sr200pc20m_init_regs,
						     ARRAY_SIZE(sr200pc20m_init_regs));
			if (!ret) {
				sensor->initialized = true;
				sensor->applied_mode = NULL;
			}
		}
		if (!ret && sensor->applied_mode != mode) {
			ret = sr200pc20m_write_array(sensor->client,
						     mode->regs,
						     mode->num_regs);
			if (!ret)
				sensor->applied_mode = mode;
		}
		mutex_unlock(&sensor->lock);
		return ret;
	}
	mutex_unlock(&sensor->lock);

	return 0;
}

static const struct v4l2_subdev_core_ops sr200pc20m_core_ops = {
	.s_power = sr200pc20m_s_power,
	.reset = sr200pc20m_reset,
	.init = sr200pc20m_init,
};

static const struct v4l2_subdev_video_ops sr200pc20m_video_ops = {
	.s_stream = sr200pc20m_s_stream,
};

static const struct v4l2_subdev_pad_ops sr200pc20m_pad_ops = {
	.enum_mbus_code = sr200pc20m_enum_mbus_code,
	.enum_frame_size = sr200pc20m_enum_frame_size,
	.enum_frame_interval = sr200pc20m_enum_frame_interval,
	.get_fmt = sr200pc20m_get_fmt,
	.set_fmt = sr200pc20m_set_fmt,
};

static const struct v4l2_subdev_ops sr200pc20m_subdev_ops = {
	.core = &sr200pc20m_core_ops,
	.video = &sr200pc20m_video_ops,
	.pad = &sr200pc20m_pad_ops,
};

static const struct media_entity_operations sr200pc20m_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static int sr200pc20m_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sr200pc20m *sensor;
	size_t i;
	u8 id = 0;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->client = client;
	sensor->mode = &sr200pc20m_modes[0];
	mutex_init(&sensor->lock);

	for (i = 0; i < ARRAY_SIZE(sr200pc20m_supply_names); i++)
		sensor->supplies[i].supply = sr200pc20m_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(sensor->supplies),
				      sensor->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	sensor->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(sensor->mclk))
		return dev_err_probe(dev, PTR_ERR(sensor->mclk),
				     "failed to get mclk\n");

	sensor->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(sensor->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->enable_gpio),
				     "failed to get enable gpio\n");

	sensor->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sensor->reset_gpio),
				     "failed to get reset gpio\n");

	ret = sr200pc20m_power_on(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on sensor\n");

	ret = sr200pc20m_read_id(client, &id);
	sr200pc20m_power_off(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip id\n");

	if (id != SR200PC20M_CHIP_ID) {
		dev_err(dev, "unexpected chip id 0x%02x (expected 0x%02x)\n",
			id, SR200PC20M_CHIP_ID);
		return -ENODEV;
	}

	dev_info(dev, "Siliconfile SR200PC20M detected (ID 0x%02x)\n", id);

	v4l2_i2c_subdev_init(&sensor->sd, client, &sr200pc20m_subdev_ops);
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->sd.entity.ops = &sr200pc20m_entity_ops;

	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		return ret;

	ret = v4l2_async_register_subdev(&sensor->sd);
	if (ret) {
		media_entity_cleanup(&sensor->sd.entity);
		return ret;
	}

	return 0;
}

static void sr200pc20m_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sr200pc20m *sensor = to_sr200pc20m(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	mutex_destroy(&sensor->lock);
}

static const struct of_device_id sr200pc20m_of_match[] = {
	{ .compatible = "siliconfile,sr200pc20m" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sr200pc20m_of_match);

static struct i2c_driver sr200pc20m_i2c_driver = {
	.driver = {
		.name = "sr200pc20m",
		.of_match_table = sr200pc20m_of_match,
	},
	.probe = sr200pc20m_probe,
	.remove = sr200pc20m_remove,
};
module_i2c_driver(sr200pc20m_i2c_driver);

MODULE_DESCRIPTION("Siliconfile SR200PC20M camera sensor driver");
MODULE_LICENSE("GPL");
