// SPDX-License-Identifier: GPL-2.0-only
/*
 * Toshiba CK71 image sensor driver
 *
 * Infrared camera of the Microsoft Lumia 950 and 950 XL, for the iris of the
 * eye: monochrome, RAW10 over one lane, from a 9.6 MHz clock. It has no name
 * of its own on the bus: it answers with model 0x0861 and follows SMIA. The
 * register tables come from the calibration file of the module. Their generator
 * is kernels/k6/gen-camera-tables.py in the cityman notes.
 *
 * The shutter rolls: a line starts to collect light when the line before it has
 * started, and all of them do only between the last start and the first read of
 * a frame. An exposure as long as the frame, and a light on only during the
 * vertical blanking, give an image without a trace of movement: V4L2_CID_VBLANK
 * sets how long that is.
 *
 * It has to be fast, somebody is waiting for the phone to unlock:
 * - the sensor is powered for as long as its node is open, and a while after:
 *   the caller opens it at once, and sets the links meanwhile;
 * - it can start before the rest of the pipeline. The first frame is exposed for
 *   30 ms and more before a bit of it goes out: enough to power the receiver,
 *   as a rule. When it is not, the sensor starts over;
 * - it can read fewer rows, from the first one: the eyes are in the upper part
 *   of the image. The rest of the buffer is left as it was. This can change
 *   between two frames of a stream, which a format cannot.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define CK71_XCLK_HZ			9600000
#define CK71_PROBE_TRIES		3
#define CK71_READY_MS			2000
#define CK71_RECEIVER_US		200

#define CK71_REG_MODEL			CCI_REG16(0x0000)
#define CK71_MODEL			0x0861

#define CK71_REG_MODE_SELECT		CCI_REG8(0x0100)
#define CK71_REG_GROUP_HOLD		CCI_REG8(0x0104)
/* Integration time in lines, then the analogue gain */
#define CK71_REG_EXPOSURE_GAIN		CCI_REG32(0x0202)
#define CK71_REG_VTS			CCI_REG16(0x0340)
#define CK71_REG_Y_OUTPUT_SIZE		CCI_REG16(0x034e)
#define CK71_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define CK71_EXPOSURE_MIN		1
#define CK71_EXPOSURE_MARGIN		6
/* gain = code / 56: 1x to 8x */
#define CK71_GAIN_MIN			56
#define CK71_GAIN_MAX			448

#define CK71_NATIVE_WIDTH		1928
#define CK71_NATIVE_HEIGHT		1088
#define CK71_WIDTH			1920
#define CK71_HEIGHT			1088

#define CK71_ROWS_MIN			64

#define CK71_HTS			2100
#define CK71_LINE_NS			29966
#define CK71_VBLANK_MIN			28
#define CK71_VTS_MAX			32767

#define CK71_MBUS_CODE			MEDIA_BUS_FMT_Y10_1X10
/* 9.6 MHz * 146 / 2: 700.8 Mbps on the only lane */
#define CK71_LINK_FREQ			350400000ULL
#define CK71_PIXEL_RATE			70080000ULL

/* Rows to read out, from the first one */
#define CK71_CID_ROWS			(V4L2_CID_USER_BASE + 0x1f00)
/* Start to expose now: the stream is about to be enabled */
#define CK71_CID_START			(V4L2_CID_USER_BASE + 0x1f01)

struct cam_reg {
	u16 addr;
	u8 val;
};

/* Common setup of the module */
static const struct cam_reg ck71_init_regs[] = {
	{ 0x3000, 0x5b }, { 0x3001, 0x1f }, { 0x3002, 0x0f }, { 0x3039, 0x1c },
	{ 0x303a, 0x1c }, { 0x303c, 0x03 }, { 0x303d, 0x03 }, { 0x3053, 0xc0 },
	{ 0x306b, 0x08 }, { 0x3096, 0x9a }, { 0x3097, 0x79 }, { 0x30a0, 0x82 },
	{ 0x30ab, 0x30 }, { 0x30cf, 0x70 }, { 0x30d2, 0x30 }, { 0x30d6, 0x06 },
	{ 0x30db, 0x01 }, { 0x314e, 0x6c }, { 0x314f, 0x66 }, { 0x3150, 0x66 },
	{ 0x3151, 0x60 }, { 0x3152, 0x0f }, { 0x315b, 0x11 }, { 0x315c, 0x11 },
	{ 0x3169, 0x77 }, { 0x316a, 0x77 }, { 0x3170, 0x44 }, { 0x3171, 0x44 },
	{ 0x3173, 0x30 }, { 0x31dc, 0xf0 }, { 0x3200, 0x12 }, { 0x3205, 0x80 },
	{ 0x3284, 0x06 }, { 0x3285, 0x03 }, { 0x3286, 0x02 }, { 0x328a, 0x03 },
	{ 0x328b, 0x02 }, { 0x3290, 0xa0 }, { 0x32a8, 0x04 }, { 0x32b3, 0x10 },
	{ 0x32b4, 0x1f }, { 0x32b7, 0x3b }, { 0x32bb, 0x0f }, { 0x32bc, 0x0f },
	{ 0x32be, 0x04 }, { 0x32bf, 0x0f }, { 0x32c0, 0x0f }, { 0x32f7, 0x03 },
	{ 0x3307, 0x38 }, { 0x3308, 0x37 }, { 0x3309, 0x0d }, { 0x342a, 0x20 },
	{ 0x342b, 0x11 }, { 0x3439, 0x11 }, { 0x0801, 0x40 }, { 0x0805, 0x38 },
	{ 0x0210, 0x01 }, { 0x0211, 0x00 }, { 0x0212, 0x01 }, { 0x0213, 0x02 },
	{ 0x0214, 0x01 }, { 0x0215, 0x01 }, { 0x0216, 0x01 }, { 0x0217, 0x03 },
	{ 0x323a, 0x80 }, { 0x323e, 0x02 }, { 0x323f, 0x00 }, { 0x3251, 0x6e },
	{ 0x3252, 0xa5 }, { 0x3253, 0x78 }, { 0x3254, 0x95 }, { 0x3255, 0x82 },
	{ 0x3256, 0x49 }, { 0x3257, 0x72 }, { 0x3258, 0x57 }, { 0x3259, 0x1e },
	{ 0x325a, 0x1e }, { 0x325b, 0x14 }, { 0x325c, 0x14 }, { 0x325d, 0x28 },
	{ 0x325e, 0x28 }, { 0x325f, 0x3c }, { 0x3260, 0x3c }, { 0x3271, 0xc0 },
	{ 0x3272, 0x00 }, { 0x3273, 0x40 }, { 0x3237, 0x00 },
};

/* The only mode of the module */
static const struct cam_reg ck71_mode_1920x1088_regs[] = {
	{ 0x0130, 0x09 }, { 0x0131, 0x9a }, { 0x0111, 0x00 }, { 0x0112, 0x0a },
	{ 0x0113, 0x0a }, { 0x0114, 0x00 }, { 0x0300, 0x00 }, { 0x0301, 0x02 },
	{ 0x0302, 0x00 }, { 0x0303, 0x0a }, { 0x0304, 0x00 }, { 0x0305, 0x01 },
	{ 0x0306, 0x00 }, { 0x0307, 0x92 }, { 0x0308, 0x00 }, { 0x0309, 0x08 },
	{ 0x030a, 0x00 }, { 0x030b, 0x01 }, { 0x034c, 0x07 }, { 0x034d, 0x80 },
	{ 0x034e, 0x04 }, { 0x034f, 0x40 }, { 0x0342, 0x08 }, { 0x0343, 0x34 },
	{ 0x0a06, 0x01 }, { 0x0a0a, 0x00 }, { 0x0820, 0x02 }, { 0x0821, 0xbc },
	{ 0x0822, 0xcc }, { 0x0823, 0xcc },
};

static const s64 ck71_link_freqs[] = {
	CK71_LINK_FREQ,
};

static const char * const ck71_test_patterns[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey",
	"PN9",
};

static const char * const ck71_supply_names[] = {
	"vana",		/* 2.8 V, analogue */
	"vio",		/* 1.8 V, interface */
	"vdig",		/* 1.2 V, core */
};

static const struct v4l2_rect ck71_crop = {
	.left = (CK71_NATIVE_WIDTH - CK71_WIDTH) / 2,
	.top = 0,
	.width = CK71_WIDTH,
	.height = CK71_HEIGHT,
};

struct ck71 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ck71_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct {
		/* Written together, between the same two frames */
		struct v4l2_ctrl *vblank;
		struct v4l2_ctrl *exposure;
		struct v4l2_ctrl *gain;
		struct v4l2_ctrl *rows;
	};
	struct v4l2_ctrl *pattern;

	/* Under the lock of the controls */
	bool framed;
	bool started;
	ktime_t first_line;	/* of the first frame, on its way out */
	ktime_t idle;		/* after a stop: the last frame is over */
};

static inline struct ck71 *to_ck71(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ck71, sd);
}

/* Consecutive registers go in one transfer */
static int ck71_write_table(struct ck71 *cam, const struct cam_reg *regs,
			    unsigned int num)
{
	u8 buf[8];
	unsigned int i, n;
	int ret;

	for (i = 0; i < num; i += n) {
		for (n = 0; n < ARRAY_SIZE(buf) && i + n < num; n++) {
			if (regs[i + n].addr != regs[i].addr + n)
				break;
			buf[n] = regs[i + n].val;
		}

		ret = regmap_bulk_write(cam->regmap, regs[i].addr, buf, n);
		if (ret) {
			dev_err(cam->dev, "write %#06x failed: %d\n",
				regs[i].addr, ret);
			return ret;
		}
	}

	return 0;
}

static int ck71_power_on(struct ck71 *cam)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(cam->supplies), cam->supplies);
	if (ret) {
		dev_err(cam->dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	usleep_range(1000, 1200);
	ret = clk_prepare_enable(cam->xclk);
	if (ret) {
		dev_err(cam->dev, "failed to enable the clock: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(cam->supplies), cam->supplies);
		return ret;
	}

	usleep_range(1000, 1200);
	gpiod_set_value_cansleep(cam->reset, 0);
	usleep_range(3000, 3500);

	return 0;
}

static void ck71_power_off(struct ck71 *cam)
{
	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1200);
	clk_disable_unprepare(cam->xclk);
	regulator_bulk_disable(ARRAY_SIZE(cam->supplies), cam->supplies);
}

static int ck71_runtime_resume(struct device *dev)
{
	struct ck71 *cam = to_ck71(dev_get_drvdata(dev));
	int ret;

	ret = ck71_power_on(cam);
	if (ret)
		return ret;

	ret = ck71_write_table(cam, ck71_init_regs, ARRAY_SIZE(ck71_init_regs));
	if (!ret)
		ret = ck71_write_table(cam, ck71_mode_1920x1088_regs,
				       ARRAY_SIZE(ck71_mode_1920x1088_regs));
	if (ret)
		ck71_power_off(cam);

	return ret;
}

static int ck71_runtime_suspend(struct device *dev)
{
	struct ck71 *cam = to_ck71(dev_get_drvdata(dev));

	ck71_power_off(cam);
	cam->framed = false;
	cam->started = false;
	cam->idle = 0;

	return 0;
}

static u32 ck71_frame_lines(struct ck71 *cam)
{
	return cam->rows->val + cam->vblank->val;
}

static u32 ck71_exposure_lines(struct ck71 *cam)
{
	return min_t(u32, cam->exposure->val,
		     ck71_frame_lines(cam) - CK71_EXPOSURE_MARGIN);
}

/*
 * The hold keeps the values until all of them are in, and the second frame
 * after the one that is being read has them, whenever they are written.
 */
static int ck71_write_frame(struct ck71 *cam)
{
	int ret = 0;

	cci_write(cam->regmap, CK71_REG_GROUP_HOLD, 1, &ret);
	cci_write(cam->regmap, CK71_REG_Y_OUTPUT_SIZE, cam->rows->val, &ret);
	cci_write(cam->regmap, CK71_REG_VTS, ck71_frame_lines(cam), &ret);
	cci_write(cam->regmap, CK71_REG_EXPOSURE_GAIN,
		  ck71_exposure_lines(cam) << 16 | cam->gain->val, &ret);
	/* Never leave the hold on, whatever happened before */
	cci_write(cam->regmap, CK71_REG_GROUP_HOLD, 0, NULL);
	cam->framed = !ret;

	return ret;
}

static ktime_t ck71_after_lines(ktime_t from, u32 lines)
{
	return ktime_add_ns(from, (u64)CK71_LINE_NS * lines);
}

/*
 * The sensor stops at the end of a frame. Told to start before that, it goes on
 * as if nothing had happened, and so does its clock lane: a receiver that comes
 * up in the meantime never locks on it.
 */
static int ck71_start(struct ck71 *cam)
{
	s64 busy;
	int ret = 0;

	if (cam->started)
		return 0;

	busy = ktime_us_delta(cam->idle, ktime_get());
	if (busy > 0)
		fsleep(busy);

	/* A control is written when it changes, and the power may be newer */
	if (!cam->framed)
		ret = ck71_write_frame(cam);
	if (cam->pattern->val)
		cci_write(cam->regmap, CK71_REG_TEST_PATTERN,
			  cam->pattern->val, &ret);
	cci_write(cam->regmap, CK71_REG_MODE_SELECT, 1, &ret);

	cam->started = !ret;
	cam->first_line = ck71_after_lines(ktime_get(),
					   ck71_exposure_lines(cam));

	return ret;
}

static int ck71_stop(struct ck71 *cam)
{
	const ktime_t now = ktime_get();
	int ret;

	ret = cci_write(cam->regmap, CK71_REG_MODE_SELECT, 0, NULL);
	cam->started = false;
	cam->idle = ck71_after_lines(ktime_after(now, cam->first_line) ?
				     now : cam->first_line,
				     CK71_HEIGHT + CK71_VBLANK_MIN);

	return ret;
}

static int ck71_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ck71 *cam = container_of(ctrl->handler, struct ck71, ctrls);
	int ret = 0;

	/* What is set before the power is written by ck71_start() */
	if (!pm_runtime_get_if_active(cam->dev))
		return ctrl->id == CK71_CID_START ? -EIO : 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		ret = ck71_write_frame(cam);
		break;
	case CK71_CID_START:
		ret = ck71_start(cam);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(cam->regmap, CK71_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(cam->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ck71_ctrl_ops = {
	.s_ctrl = ck71_set_ctrl,
};

static const struct v4l2_ctrl_config ck71_ctrl_rows = {
	.ops = &ck71_ctrl_ops,
	.id = CK71_CID_ROWS,
	.name = "Rows Read Out",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.min = CK71_ROWS_MIN,
	.max = CK71_HEIGHT,
	.step = 2,
	.def = CK71_HEIGHT,
};

static const struct v4l2_ctrl_config ck71_ctrl_start = {
	.ops = &ck71_ctrl_ops,
	.id = CK71_CID_START,
	.name = "Start Ahead of the Stream",
	.type = V4L2_CTRL_TYPE_BUTTON,
};

static int ck71_init_controls(struct ck71 *cam)
{
	const struct v4l2_ctrl_ops *ops = &ck71_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &cam->ctrls;
	struct v4l2_fwnode_device_properties props;
	const u32 hblank = CK71_HTS - CK71_WIDTH;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 11);

	ctrl = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(ck71_link_freqs) - 1, 0,
				      ck71_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE, CK71_PIXEL_RATE,
			  CK71_PIXEL_RATE, 1, CK71_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK, hblank, hblank, 1,
				 hblank);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* The exposure is also cut to the length of the frame, when written */
	cam->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					CK71_VBLANK_MIN,
					CK71_VTS_MAX - CK71_HEIGHT, 1,
					CK71_VBLANK_MIN);
	cam->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					  CK71_EXPOSURE_MIN,
					  CK71_VTS_MAX - CK71_EXPOSURE_MARGIN,
					  1, CK71_HEIGHT + CK71_VBLANK_MIN -
					  CK71_EXPOSURE_MARGIN);
	cam->gain = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN,
				      CK71_GAIN_MIN, CK71_GAIN_MAX, 1,
				      CK71_GAIN_MIN);
	cam->rows = v4l2_ctrl_new_custom(hdl, &ck71_ctrl_rows, NULL);
	v4l2_ctrl_new_custom(hdl, &ck71_ctrl_start, NULL);

	cam->pattern = v4l2_ctrl_new_std_menu_items(hdl, ops,
						    V4L2_CID_TEST_PATTERN,
						    ARRAY_SIZE(ck71_test_patterns) - 1,
						    0, 0, ck71_test_patterns);

	ret = v4l2_fwnode_device_parse(cam->dev, &props);
	if (ret)
		goto err;

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		goto err;
	}

	v4l2_ctrl_cluster(4, &cam->vblank);

	cam->sd.ctrl_handler = hdl;
	return 0;

err:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int ck71_get(struct ck71 *cam)
{
	int ret = pm_runtime_resume_and_get(cam->dev);

	/* Or the runtime PM would refuse every try after this one */
	if (ret)
		pm_runtime_set_suspended(cam->dev);

	return ret;
}

static int ck71_enable_streams(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state, u32 pad,
			       u64 streams_mask)
{
	struct ck71 *cam = to_ck71(sd);
	int ret;

	ret = ck71_get(cam);
	if (ret)
		return ret;

	/*
	 * It may be on its way already. The receiver has to see the clock lane
	 * start: when it comes too late for that, start over.
	 */
	if (cam->started &&
	    ktime_us_delta(cam->first_line, ktime_get()) < CK71_RECEIVER_US) {
		dev_dbg(cam->dev, "late receiver, starting over\n");
		ck71_stop(cam);
	}

	ret = ck71_start(cam);
	if (ret)
		pm_runtime_put_autosuspend(cam->dev);

	return ret;
}

static int ck71_disable_streams(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct ck71 *cam = to_ck71(sd);
	int ret;

	ret = ck71_stop(cam);
	pm_runtime_put_autosuspend(cam->dev);

	return ret;
}

static void ck71_fill_fmt(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = CK71_WIDTH;
	fmt->height = CK71_HEIGHT;
	fmt->code = CK71_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ck71_enum_mbus_code(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = CK71_MBUS_CODE;
	return 0;
}

static int ck71_enum_frame_size(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != CK71_MBUS_CODE)
		return -EINVAL;

	fse->min_width = CK71_WIDTH;
	fse->max_width = CK71_WIDTH;
	fse->min_height = CK71_HEIGHT;
	fse->max_height = CK71_HEIGHT;

	return 0;
}

static int ck71_set_fmt(struct v4l2_subdev *sd,
			struct v4l2_subdev_state *state,
			struct v4l2_subdev_format *fmt)
{
	ck71_fill_fmt(&fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;

	return 0;
}

static int ck71_get_selection(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = CK71_NATIVE_WIDTH;
		sel->r.height = CK71_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r = ck71_crop;
		return 0;
	}

	return -EINVAL;
}

static int ck71_init_state(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state)
{
	ck71_fill_fmt(v4l2_subdev_state_get_format(state, 0));
	*v4l2_subdev_state_get_crop(state, 0) = ck71_crop;

	return 0;
}

static const struct v4l2_subdev_video_ops ck71_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ck71_pad_ops = {
	.enum_mbus_code = ck71_enum_mbus_code,
	.enum_frame_size = ck71_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ck71_set_fmt,
	.get_selection = ck71_get_selection,
	.enable_streams = ck71_enable_streams,
	.disable_streams = ck71_disable_streams,
};

static const struct v4l2_subdev_ops ck71_subdev_ops = {
	.video = &ck71_video_ops,
	.pad = &ck71_pad_ops,
};

static int ck71_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return ck71_get(to_ck71(sd));
}

static int ck71_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct ck71 *cam = to_ck71(sd);

	/* Started for a stream that did not come */
	mutex_lock(cam->ctrls.lock);
	if (cam->started && !v4l2_subdev_is_streaming(sd))
		ck71_stop(cam);
	mutex_unlock(cam->ctrls.lock);

	pm_runtime_put_autosuspend(cam->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops ck71_internal_ops = {
	.init_state = ck71_init_state,
	.open = ck71_open,
	.close = ck71_close,
};

static int ck71_check_hwcfg(struct ck71 *cam)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(cam->dev), NULL);
	if (!ep)
		return dev_err_probe(cam->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(cam->dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 1)
		ret = dev_err_probe(cam->dev, -EINVAL,
				    "only one data lane is supported\n");
	else
		ret = v4l2_link_freq_to_bitmap(cam->dev, bus_cfg.link_frequencies,
					       bus_cfg.nr_of_link_frequencies,
					       ck71_link_freqs,
					       ARRAY_SIZE(ck71_link_freqs),
					       &freq_bitmap);

	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int ck71_identify(struct ck71 *cam)
{
	u64 id;
	int ret;

	ret = cci_read(cam->regmap, CK71_REG_MODEL, &id, NULL);
	if (ret)
		return dev_err_probe(cam->dev, ret, "failed to read the model\n");

	if (id != CK71_MODEL)
		return dev_err_probe(cam->dev, -ENODEV,
				     "unexpected model %#llx\n", id);

	return 0;
}

static int ck71_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ck71 *cam;
	unsigned long rate;
	unsigned int i;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->dev = dev;

	v4l2_i2c_subdev_init(&cam->sd, client, &ck71_subdev_ops);
	cam->sd.internal_ops = &ck71_internal_ops;

	ret = ck71_check_hwcfg(cam);
	if (ret)
		return ret;

	cam->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(cam->regmap))
		return dev_err_probe(dev, PTR_ERR(cam->regmap), "regmap\n");

	cam->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(cam->xclk))
		return dev_err_probe(dev, PTR_ERR(cam->xclk), "no clock\n");

	rate = clk_get_rate(cam->xclk);
	if (rate != CK71_XCLK_HZ)
		return dev_err_probe(dev, -EINVAL,
				     "clock at %lu Hz, need %u Hz\n", rate,
				     CK71_XCLK_HZ);

	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cam->reset))
		return dev_err_probe(dev, PTR_ERR(cam->reset), "reset gpio\n");

	for (i = 0; i < ARRAY_SIZE(ck71_supply_names); i++)
		cam->supplies[i].supply = ck71_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(cam->supplies),
				      cam->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	/* Without its sensor the camera is gone until the next start: ask again */
	for (i = 0; i < CK71_PROBE_TRIES; i++) {
		if (i)
			msleep(50);

		ret = ck71_power_on(cam);
		if (ret)
			return ret;

		ret = ck71_identify(cam);
		ck71_power_off(cam);
		if (!ret)
			break;
	}
	if (ret)
		return ret;

	ret = ck71_init_controls(cam);
	if (ret)
		return ret;

	cam->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	cam->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	cam->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&cam->sd.entity, 1, &cam->pad);
	if (ret)
		goto err_ctrls;

	cam->sd.state_lock = cam->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&cam->sd);
	if (ret)
		goto err_entity;

	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, CK71_READY_MS);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&cam->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(&cam->sd);
err_entity:
	media_entity_cleanup(&cam->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&cam->ctrls);
	return ret;
}

static void ck71_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ck71 *cam = to_ck71(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&cam->ctrls);

	pm_runtime_dont_use_autosuspend(cam->dev);
	pm_runtime_disable(cam->dev);
	if (!pm_runtime_status_suspended(cam->dev))
		ck71_power_off(cam);
	pm_runtime_set_suspended(cam->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ck71_pm_ops, ck71_runtime_suspend,
				 ck71_runtime_resume, NULL);

static const struct of_device_id ck71_of_match[] = {
	{ .compatible = "toshiba,ck71" },
	{ }
};
MODULE_DEVICE_TABLE(of, ck71_of_match);

static struct i2c_driver ck71_driver = {
	.driver = {
		.name = "ck71",
		.of_match_table = ck71_of_match,
		.pm = pm_ptr(&ck71_pm_ops),
	},
	.probe = ck71_probe,
	.remove = ck71_remove,
};
module_i2c_driver(ck71_driver);

MODULE_DESCRIPTION("Toshiba CK71 image sensor driver");
MODULE_LICENSE("GPL");
