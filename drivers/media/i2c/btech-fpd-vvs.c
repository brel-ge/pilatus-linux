// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Copyright (C) 2011-2016 Freescale Semiconductor, Inc. All Rights Reserved.
 * Copyright 2018-2019 NXP
 * Copyright 2026 Bruetsch Technology AG
 *
 * VVCAM sensor stub for the Brütsch camera units behind the DS90UB954 FPD-Link III
 * deserializer. The deserializer re-sends each unit's CSI-2 stream on the lanes the
 * receiver endpoint names, so one device tree node serves every unit; the modes
 * below describe what each unit's sensor puts out.
 *
 * camerad owns the units: it powers them, programs the sensor and its exposure, and
 * starts the stream. This driver only describes the stream to the ISP and never
 * talks to the hardware.
 */

#include <linux/clk.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/slab.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "vvsensor.h"

#define BTECH_FPD_VVS_NAME "btech-fpd-vvs"
#define BTECH_FPD_VVS_DEFAULT_MCLK 24000000UL
#define BTECH_FPD_VVS_CSI_MAX_PIXEL_CLK 100000000UL
#define Q10(x) ((x) * (1 << SENSOR_FIX_FRACBITS))

/* The mode index is what the ISP's Sensor0_Entry.cfg selects; keep it stable. */
enum btech_fpd_vvs_mode_index {
	/* moRZescope handpiece, OAH0428 bridge with the OCHTA10. */
	BTECH_FPD_VVS_OCHTA10_400 = 0,
	/* moRZescope handpiece, OAH0428 bridge with the OCHFA10. */
	BTECH_FPD_VVS_OCHFA10_720 = 1,
	/* Eiger unit with the OCHSA10. */
	BTECH_FPD_VVS_OCHSA10_640 = 2,
};

struct btech_fpd_vvs_mode {
	u32 code;
	struct vvcam_mode_info_s info;
};

#define BTECH_FPD_VVS_AE_INFO(fps, frame_lines, line_ns, max_lines, max_gain)  \
	{                                                                        \
		.def_frm_len_lines = (frame_lines),                              \
		.curr_frm_len_lines = (frame_lines),                             \
		.one_line_exp_time_ns = (line_ns),                               \
		.max_integration_line = (max_lines),                             \
		.min_integration_line = 4,                                       \
		.max_again = Q10(max_gain),                                      \
		.min_again = Q10(1),                                             \
		.max_dgain = Q10(1),                                             \
		.min_dgain = Q10(1),                                             \
		.start_exposure = Q10(22),                                       \
		.gain_step = 1,                                                  \
		.cur_fps = Q10(fps),                                             \
		.max_fps = Q10(fps),                                             \
		.min_fps = Q10(fps),                                             \
		.min_afps = Q10(fps),                                            \
		.int_update_delay_frm = 1,                                       \
		.gain_update_delay_frm = 1,                                      \
	}

#define BTECH_FPD_VVS_MODE(idx, mbus_code, w, h, pattern, ae)                  \
	{                                                                        \
		.code = (mbus_code),                                             \
		.info = {                                                        \
			.index = (idx),                                          \
			.size = {                                                \
				.bounds_width = (w),                             \
				.bounds_height = (h),                            \
				.width = (w),                                    \
				.height = (h),                                   \
			},                                                       \
			.hdr_mode = SENSOR_MODE_LINEAR,                          \
			.bit_width = 10,                                         \
			.bayer_pattern = (pattern),                              \
			.ae_info = ae,                                           \
			.mipi_info = { .mipi_lane = 1 },                         \
		},                                                               \
	}

/*
 * The ISP's own exposure control has nothing to drive, as camerad owns the sensors,
 * so the exposure limits only have to be plausible.
 */
static struct btech_fpd_vvs_mode btech_fpd_vvs_modes[] = {
	BTECH_FPD_VVS_MODE(BTECH_FPD_VVS_OCHTA10_400, MEDIA_BUS_FMT_SGRBG10_1X10,
			   400, 400, BAYER_GRBG,
			   BTECH_FPD_VVS_AE_INFO(30, 0x02dc, 45537, 0x01ca, 3)),
	BTECH_FPD_VVS_MODE(BTECH_FPD_VVS_OCHFA10_720, MEDIA_BUS_FMT_SBGGR10_1X10,
			   720, 720, BAYER_BGGR,
			   BTECH_FPD_VVS_AE_INFO(30, 0x02dc, 45537, 0x02d6, 3)),
	/* VTS 0x380 at 60 frames per second. */
	BTECH_FPD_VVS_MODE(BTECH_FPD_VVS_OCHSA10_640, MEDIA_BUS_FMT_SBGGR10_1X10,
			   640, 480, BAYER_BGGR,
			   BTECH_FPD_VVS_AE_INFO(60, 0x0380, 18601, 0x0378, 10)),
};

struct btech_fpd_vvs {
	struct i2c_client *i2c_client;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *sensor_clk;
	unsigned long xclk_freq;

	/* Protects everything below. */
	struct mutex lock;
	const struct btech_fpd_vvs_mode *mode;
	struct v4l2_mbus_framefmt fmt;
	bool on;
};

static inline struct btech_fpd_vvs *to_btech_fpd_vvs(struct v4l2_subdev *sd)
{
	return container_of(sd, struct btech_fpd_vvs, sd);
}

static void btech_fpd_vvs_select_mode(struct btech_fpd_vvs *sensor,
				      const struct btech_fpd_vvs_mode *mode)
{
	sensor->mode = mode;
	sensor->fmt.code = mode->code;
	sensor->fmt.width = mode->info.size.width;
	sensor->fmt.height = mode->info.size.height;
}

/* Whole frames per second; the modes run at a fixed rate. */
static u32 btech_fpd_vvs_fps(const struct btech_fpd_vvs_mode *mode)
{
	return mode->info.ae_info.max_fps >> SENSOR_FIX_FRACBITS;
}

static const struct btech_fpd_vvs_mode *
btech_fpd_vvs_find_mode(u32 width, u32 height, u32 code)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(btech_fpd_vvs_modes); i++) {
		const struct btech_fpd_vvs_mode *mode = &btech_fpd_vvs_modes[i];

		if (mode->info.size.width == width &&
		    mode->info.size.height == height &&
		    (!code || mode->code == code))
			return mode;
	}

	return NULL;
}

static int btech_fpd_vvs_s_power(struct v4l2_subdev *sd, int on)
{
	struct btech_fpd_vvs *sensor = to_btech_fpd_vvs(sd);
	int ret = 0;

	mutex_lock(&sensor->lock);
	if (on && !sensor->on) {
		ret = clk_prepare_enable(sensor->sensor_clk);
		if (!ret)
			sensor->on = true;
	} else if (!on && sensor->on) {
		clk_disable_unprepare(sensor->sensor_clk);
		sensor->on = false;
	}
	mutex_unlock(&sensor->lock);

	return ret;
}

/* camerad starts and stops the stream on the camera unit. */
static int btech_fpd_vvs_s_stream(struct v4l2_subdev *sd, int enable)
{
	return 0;
}

static int btech_fpd_vvs_set_fmt(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *format)
{
	struct btech_fpd_vvs *sensor = to_btech_fpd_vvs(sd);
	struct v4l2_mbus_framefmt *fmt = &format->format;
	const struct btech_fpd_vvs_mode *mode;

	if (format->pad)
		return -EINVAL;

	mode = btech_fpd_vvs_find_mode(fmt->width, fmt->height, 0);
	if (!mode)
		return -EINVAL;

	fmt->code = mode->code;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->field = V4L2_FIELD_NONE;

	if (format->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_state_get_format(sd_state, 0) = *fmt;
		return 0;
	}

	mutex_lock(&sensor->lock);
	btech_fpd_vvs_select_mode(sensor, mode);
	mutex_unlock(&sensor->lock);

	return 0;
}

static int btech_fpd_vvs_get_fmt(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *format)
{
	struct btech_fpd_vvs *sensor = to_btech_fpd_vvs(sd);

	if (format->pad)
		return -EINVAL;

	mutex_lock(&sensor->lock);
	if (format->which == V4L2_SUBDEV_FORMAT_TRY)
		format->format = *v4l2_subdev_state_get_format(sd_state, 0);
	else
		format->format = sensor->fmt;
	mutex_unlock(&sensor->lock);

	return 0;
}

static int btech_fpd_vvs_enum_mbus_code(struct v4l2_subdev *sd,
					struct v4l2_subdev_state *sd_state,
					struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad || code->index >= ARRAY_SIZE(btech_fpd_vvs_modes))
		return -EINVAL;

	code->code = btech_fpd_vvs_modes[code->index].code;
	return 0;
}

static int btech_fpd_vvs_enum_frame_size(struct v4l2_subdev *sd,
					 struct v4l2_subdev_state *sd_state,
					 struct v4l2_subdev_frame_size_enum *fse)
{
	const struct vvcam_mode_info_s *info;

	if (fse->pad || fse->index >= ARRAY_SIZE(btech_fpd_vvs_modes))
		return -EINVAL;

	info = &btech_fpd_vvs_modes[fse->index].info;
	fse->min_width = info->size.width;
	fse->max_width = info->size.width;
	fse->min_height = info->size.height;
	fse->max_height = info->size.height;
	return 0;
}

static int
btech_fpd_vvs_enum_frame_interval(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_interval_enum *fie)
{
	const struct btech_fpd_vvs_mode *mode;

	if (fie->pad || fie->index)
		return -EINVAL;

	mode = btech_fpd_vvs_find_mode(fie->width, fie->height, fie->code);
	if (!mode)
		return -EINVAL;

	fie->interval.numerator = 1;
	fie->interval.denominator = btech_fpd_vvs_fps(mode);
	return 0;
}

static int btech_fpd_vvs_vv_querycap(struct btech_fpd_vvs *sensor, void *args)
{
	struct device *dev = &sensor->i2c_client->dev;
	struct v4l2_capability *cap = args;
	const char *csi_id;

	strscpy(cap->driver, BTECH_FPD_VVS_NAME, sizeof(cap->driver));

	if (!of_property_read_string(dev->of_node, "isp-bus-info", &csi_id))
		strscpy(cap->bus_info, csi_id, sizeof(cap->bus_info));
	else
		strscpy(cap->bus_info, "csi0", sizeof(cap->bus_info));

	cap->bus_info[VVCAM_CAP_BUS_INFO_I2C_ADAPTER_NR_POS] =
		sensor->i2c_client->adapter ?
			(__u8)sensor->i2c_client->adapter->nr :
			0xff;

	return 0;
}

static int btech_fpd_vvs_vv_querymode(void *args)
{
	struct vvcam_mode_info_array_s array = { 0 };
	int i;

	array.count = ARRAY_SIZE(btech_fpd_vvs_modes);
	for (i = 0; i < ARRAY_SIZE(btech_fpd_vvs_modes); i++)
		array.modes[i] = btech_fpd_vvs_modes[i].info;

	return copy_to_user(args, &array, sizeof(array)) ? -EIO : 0;
}

static int btech_fpd_vvs_vv_get_sensormode(struct btech_fpd_vvs *sensor,
					   void *args)
{
	struct vvcam_mode_info_s info;

	mutex_lock(&sensor->lock);
	info = sensor->mode->info;
	mutex_unlock(&sensor->lock);

	return copy_to_user(args, &info, sizeof(info)) ? -EIO : 0;
}

static int btech_fpd_vvs_vv_set_sensormode(struct btech_fpd_vvs *sensor,
					   void *args)
{
	struct vvcam_mode_info_s info;

	if (copy_from_user(&info, args, sizeof(info)))
		return -EIO;

	if (info.index >= ARRAY_SIZE(btech_fpd_vvs_modes))
		return -EINVAL;

	mutex_lock(&sensor->lock);
	btech_fpd_vvs_select_mode(sensor, &btech_fpd_vvs_modes[info.index]);
	mutex_unlock(&sensor->lock);

	dev_info(&sensor->i2c_client->dev, "mode %u: %ux%u\n", info.index,
		 sensor->fmt.width, sensor->fmt.height);
	return 0;
}

static int btech_fpd_vvs_vv_get_clk(struct btech_fpd_vvs *sensor, void *args)
{
	struct vvcam_clk_s clk = {
		.status = sensor->on,
		.sensor_mclk = sensor->xclk_freq,
		.csi_max_pixel_clk = BTECH_FPD_VVS_CSI_MAX_PIXEL_CLK,
	};

	return copy_to_user(args, &clk, sizeof(clk)) ? -EIO : 0;
}

static int btech_fpd_vvs_put_u32(void *args, u32 value)
{
	return copy_to_user(args, &value, sizeof(value)) ? -EIO : 0;
}

static long btech_fpd_vvs_priv_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
				     void *arg)
{
	struct btech_fpd_vvs *sensor = to_btech_fpd_vvs(sd);
	u32 value;

	switch (cmd) {
	case VIDIOC_QUERYCAP:
		return btech_fpd_vvs_vv_querycap(sensor, arg);
	case VVSENSORIOC_G_CLK:
		return btech_fpd_vvs_vv_get_clk(sensor, arg);
	case VVSENSORIOC_QUERY:
		return btech_fpd_vvs_vv_querymode(arg);
	case VVSENSORIOC_G_SENSOR_MODE:
		return btech_fpd_vvs_vv_get_sensormode(sensor, arg);
	case VVSENSORIOC_S_SENSOR_MODE:
		return btech_fpd_vvs_vv_set_sensormode(sensor, arg);
	case VVSENSORIOC_G_RESERVE_ID:
		return btech_fpd_vvs_put_u32(arg, 0);
	case VVSENSORIOC_G_FPS:
		return btech_fpd_vvs_put_u32(arg,
					     sensor->mode->info.ae_info.cur_fps);
	case VVSENSORIOC_S_FPS:
		if (copy_from_user(&value, arg, sizeof(value)))
			return -EIO;
		return value == sensor->mode->info.ae_info.cur_fps ? 0 :
								     -EINVAL;
	case VVSENSORIOC_S_POWER:
		if (copy_from_user(&value, arg, sizeof(value)))
			return -EIO;
		return btech_fpd_vvs_s_power(sd, value);
	case VVSENSORIOC_G_POWER:
		return btech_fpd_vvs_put_u32(arg, sensor->on);
	case VVSENSORIOC_S_STREAM:
	case VVSENSORIOC_S_CLK:
	case VVSENSORIOC_S_INIT:
	case VVSENSORIOC_S_WB:
	case VVSENSORIOC_S_BLC:
	case VVSENSORIOC_RESET:
	case VVSENSORIOC_S_LONG_EXP:
	case VVSENSORIOC_S_VSEXP:
	case VVSENSORIOC_S_VSGAIN:
	case VVSENSORIOC_S_HDR_RADIO:
	case VVSENSORIOC_G_EXPAND_CURVE:
	case VVSENSORIOC_S_TEST_PATTERN:
	case VVSENSORIOC_G_LENS:
		return 0;
	default:
		/* Exposure, gain and register access: camerad owns the sensor. */
		return -ENOTTY;
	}
}

static const struct v4l2_subdev_video_ops btech_fpd_vvs_video_ops = {
	.s_stream = btech_fpd_vvs_s_stream,
};

static const struct v4l2_subdev_pad_ops btech_fpd_vvs_pad_ops = {
	.enum_mbus_code = btech_fpd_vvs_enum_mbus_code,
	.enum_frame_size = btech_fpd_vvs_enum_frame_size,
	.enum_frame_interval = btech_fpd_vvs_enum_frame_interval,
	.get_fmt = btech_fpd_vvs_get_fmt,
	.set_fmt = btech_fpd_vvs_set_fmt,
};

static const struct v4l2_subdev_core_ops btech_fpd_vvs_core_ops = {
	.s_power = btech_fpd_vvs_s_power,
	.ioctl = btech_fpd_vvs_priv_ioctl,
};

static const struct v4l2_subdev_ops btech_fpd_vvs_subdev_ops = {
	.core = &btech_fpd_vvs_core_ops,
	.video = &btech_fpd_vvs_video_ops,
	.pad = &btech_fpd_vvs_pad_ops,
};

static int btech_fpd_vvs_link_setup(struct media_entity *entity,
				    const struct media_pad *local,
				    const struct media_pad *remote, u32 flags)
{
	return 0;
}

static const struct media_entity_operations btech_fpd_vvs_media_ops = {
	.link_setup = btech_fpd_vvs_link_setup,
};

/* The deserializer sends on every lane the receiver endpoint is set up for. */
static int btech_fpd_vvs_parse_lanes(struct device *dev)
{
	struct v4l2_fwnode_endpoint ep = { 0 };
	struct fwnode_handle *endpoint;
	int ret;
	int i;

	endpoint = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!endpoint) {
		dev_err(dev, "endpoint node not found\n");
		return -EINVAL;
	}

	ret = v4l2_fwnode_endpoint_parse(endpoint, &ep);
	fwnode_handle_put(endpoint);
	if (ret) {
		dev_err(dev, "could not parse endpoint\n");
		return ret;
	}

	if (ep.bus.mipi_csi2.num_data_lanes)
		for (i = 0; i < ARRAY_SIZE(btech_fpd_vvs_modes); i++)
			btech_fpd_vvs_modes[i].info.mipi_info.mipi_lane =
				ep.bus.mipi_csi2.num_data_lanes;

	return 0;
}

static int btech_fpd_vvs_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct btech_fpd_vvs *sensor;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->i2c_client = client;
	mutex_init(&sensor->lock);

	sensor->sensor_clk = devm_clk_get(dev, "csi_mclk");
	if (IS_ERR(sensor->sensor_clk)) {
		ret = dev_err_probe(dev, PTR_ERR(sensor->sensor_clk),
				    "csi_mclk missing\n");
		goto err_mutex;
	}
	sensor->xclk_freq = clk_get_rate(sensor->sensor_clk);
	if (!sensor->xclk_freq)
		sensor->xclk_freq = BTECH_FPD_VVS_DEFAULT_MCLK;

	ret = btech_fpd_vvs_parse_lanes(dev);
	if (ret)
		goto err_mutex;

	sensor->fmt.colorspace = V4L2_COLORSPACE_RAW;
	sensor->fmt.ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	sensor->fmt.quantization = V4L2_QUANTIZATION_FULL_RANGE;
	sensor->fmt.xfer_func = V4L2_XFER_FUNC_NONE;
	sensor->fmt.field = V4L2_FIELD_NONE;
	btech_fpd_vvs_select_mode(sensor, &btech_fpd_vvs_modes[0]);

	v4l2_i2c_subdev_init(&sensor->sd, client, &btech_fpd_vvs_subdev_ops);
	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.ops = &btech_fpd_vvs_media_ops;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_mutex;

	ret = btech_fpd_vvs_s_power(&sensor->sd, 1);
	if (ret)
		goto err_entity;

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret) {
		dev_err(dev, "async register failed: %d\n", ret);
		goto err_power;
	}

	dev_info(dev, "%zu modes on %u CSI-2 lanes\n",
		 ARRAY_SIZE(btech_fpd_vvs_modes),
		 btech_fpd_vvs_modes[0].info.mipi_info.mipi_lane);
	return 0;

err_power:
	btech_fpd_vvs_s_power(&sensor->sd, 0);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_mutex:
	mutex_destroy(&sensor->lock);
	return ret;
}

static void btech_fpd_vvs_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct btech_fpd_vvs *sensor = to_btech_fpd_vvs(sd);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
	btech_fpd_vvs_s_power(sd, 0);
	mutex_destroy(&sensor->lock);
}

static const struct i2c_device_id btech_fpd_vvs_id[] = {
	{ BTECH_FPD_VVS_NAME },
	{}
};
MODULE_DEVICE_TABLE(i2c, btech_fpd_vvs_id);

static const struct of_device_id btech_fpd_vvs_dt_ids[] = {
	{ .compatible = "btech,fpd-vvs" },
	{}
};
MODULE_DEVICE_TABLE(of, btech_fpd_vvs_dt_ids);

static struct i2c_driver btech_fpd_vvs_i2c_driver = {
	.driver = {
		.name = BTECH_FPD_VVS_NAME,
		.of_match_table = btech_fpd_vvs_dt_ids,
	},
	.id_table = btech_fpd_vvs_id,
	.probe = btech_fpd_vvs_probe,
	.remove = btech_fpd_vvs_remove,
};

module_i2c_driver(btech_fpd_vvs_i2c_driver);

MODULE_AUTHOR("Bruetsch Technology AG");
MODULE_DESCRIPTION("VVCAM sensor stub for the FPD-Link camera units");
MODULE_LICENSE("GPL");
