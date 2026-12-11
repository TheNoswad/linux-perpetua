// SPDX-License-Identifier: GPL-2.0
/*
 * Sony IMX386 image sensor driver
 *
 * Based on the imx355 driver, Copyright (C) 2018 Intel Corporation.
 *
 * One mode: 1920x1080 at about 61 frames per second, 2x2 binned from a
 * 3840x2160 crop of the 4032x3024 pixel array, RAW10 on two lanes. The
 * register settings are those the Pixel 6 camera stack programs.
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
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>

#define IMX386_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX386_MODE_STANDBY		0x00
#define IMX386_MODE_STREAMING		0x01

#define IMX386_REG_SW_RESET		CCI_REG8(0x0103)

#define IMX386_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX386_CHIP_ID			0x0386

/* External clock frequency in MHz, 8.8 fixed point */
#define IMX386_REG_EXTCLK_FREQ		CCI_REG16(0x0136)

/* Output PLL: link frequency = INCK / OP_PREDIV * OP_MPY / 2 */
#define IMX386_PLL_OP_PREDIV		12
#define IMX386_PLL_OP_MPY		370

#define IMX386_NUM_LANES		2

/* V_TIMING internal */
#define IMX386_REG_FLL			CCI_REG16(0x0340)
#define IMX386_FLL_MAX			0xffff

/* Exposure control */
#define IMX386_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX386_EXPOSURE_MIN		1
#define IMX386_EXPOSURE_STEP		1
#define IMX386_EXPOSURE_DEFAULT		0x0436
#define IMX386_EXPOSURE_OFFSET		10

/* Analog gain control: gain = 512 / (512 - code), 9 bits, up to 16x */
#define IMX386_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX386_ANA_GAIN_MIN		0
#define IMX386_ANA_GAIN_MAX		480
#define IMX386_ANA_GAIN_STEP		1
#define IMX386_ANA_GAIN_DEFAULT		0

/* Digital gain control */
#define IMX386_REG_DPGA_USE_GLOBAL_GAIN	CCI_REG8(0x3070)
#define IMX386_REG_DIG_GAIN_GLOBAL	CCI_REG16(0x020e)
#define IMX386_DGTL_GAIN_MIN		256
#define IMX386_DGTL_GAIN_MAX		4095
#define IMX386_DGTL_GAIN_STEP		1
#define IMX386_DGTL_GAIN_DEFAULT	256

/* Test Pattern Control */
#define IMX386_REG_TEST_PATTERN		CCI_REG16(0x0600)

/* Flip Control */
#define IMX386_REG_ORIENTATION		CCI_REG8(0x0101)

/*
 * Embedded data: when on, the sensor sends a short line ahead of every
 * frame on the image's virtual channel.
 */
#define IMX386_REG_EBD_CTRL		CCI_REG8(0x4041)

#define IMX386_PIXEL_ARRAY_WIDTH	4032
#define IMX386_PIXEL_ARRAY_HEIGHT	3024

struct imx386_mode {
	u32 width;
	u32 height;
	struct v4l2_rect crop;

	/* Frame length in lines, default and minimum */
	u32 fll_def;
	u32 fll_min;

	/* Line length in pixels */
	u32 llp;

	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
};

struct imx386_clk_params {
	u32 ext_clk;
	u16 extclk_freq;
};

static const struct imx386_clk_params imx386_clk_params[] = {
	{ .ext_clk = 24000000, .extclk_freq = 0x1800 },
	{ .ext_clk = 24576000, .extclk_freq = 0x1893 },
};

struct imx386 {
	struct device *dev;
	struct clk *clk;
	struct regmap *regmap;

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *hflip;

	const struct imx386_clk_params *clk_params;
	s64 link_freq_menu;

	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
};

/* The interface supply comes up first, then the sensor supplies. */
#define IMX386_NUM_IO_SUPPLIES		1

static const struct regulator_bulk_data imx386_supplies[] = {
	{ .supply = "dovdd" },
	{ .supply = "avdd" },
	{ .supply = "dvdd" },
};

static const struct cci_reg_sequence imx386_global_regs[] = {
	{ CCI_REG8(0x3a7d), 0x00 },
	{ CCI_REG8(0x3a7e), 0x02 },
	{ CCI_REG8(0x3a7f), 0x05 },
	{ CCI_REG8(0x3100), 0x00 },
	{ CCI_REG8(0x3101), 0x40 },
	{ CCI_REG8(0x3102), 0x00 },
	{ CCI_REG8(0x3103), 0x10 },
	{ CCI_REG8(0x3104), 0x01 },
	{ CCI_REG8(0x3105), 0xe8 },
	{ CCI_REG8(0x3106), 0x01 },
	{ CCI_REG8(0x3107), 0xf0 },
	{ CCI_REG8(0x3150), 0x04 },
	{ CCI_REG8(0x3151), 0x03 },
	{ CCI_REG8(0x3152), 0x02 },
	{ CCI_REG8(0x3153), 0x01 },
	{ CCI_REG8(0x5a86), 0x00 },
	{ CCI_REG8(0x5a87), 0x82 },
	{ CCI_REG8(0x5d1a), 0x00 },
	{ CCI_REG8(0x5d95), 0x02 },
	{ CCI_REG8(0x5e1b), 0x00 },
	{ CCI_REG8(0x5f5a), 0x00 },
	{ CCI_REG8(0x5f5b), 0x04 },
	{ CCI_REG8(0x682c), 0x31 },
	{ CCI_REG8(0x6831), 0x31 },
	{ CCI_REG8(0x6835), 0x0e },
	{ CCI_REG8(0x6836), 0x31 },
	{ CCI_REG8(0x6838), 0x30 },
	{ CCI_REG8(0x683a), 0x06 },
	{ CCI_REG8(0x683b), 0x33 },
	{ CCI_REG8(0x683d), 0x30 },
	{ CCI_REG8(0x6842), 0x31 },
	{ CCI_REG8(0x6844), 0x31 },
	{ CCI_REG8(0x6847), 0x31 },
	{ CCI_REG8(0x6849), 0x31 },
	{ CCI_REG8(0x684d), 0x0e },
	{ CCI_REG8(0x684e), 0x32 },
	{ CCI_REG8(0x6850), 0x31 },
	{ CCI_REG8(0x6852), 0x06 },
	{ CCI_REG8(0x6853), 0x33 },
	{ CCI_REG8(0x6855), 0x31 },
	{ CCI_REG8(0x685a), 0x32 },
	{ CCI_REG8(0x685c), 0x33 },
	{ CCI_REG8(0x685f), 0x31 },
	{ CCI_REG8(0x6861), 0x33 },
	{ CCI_REG8(0x6865), 0x0d },
	{ CCI_REG8(0x6866), 0x33 },
	{ CCI_REG8(0x6868), 0x31 },
	{ CCI_REG8(0x686b), 0x34 },
	{ CCI_REG8(0x686d), 0x31 },
	{ CCI_REG8(0x6872), 0x32 },
	{ CCI_REG8(0x6877), 0x33 },
	{ CCI_REG8(0x7ff0), 0x01 },
	{ CCI_REG8(0x7ff4), 0x08 },
	{ CCI_REG8(0x7ff5), 0x3c },
	{ CCI_REG8(0x7ffa), 0x01 },
	{ CCI_REG8(0x7ffd), 0x00 },
	{ CCI_REG8(0x831e), 0x00 },
	{ CCI_REG8(0x831f), 0x00 },
	{ CCI_REG8(0x9301), 0xbd },
	{ CCI_REG8(0x9b94), 0x03 },
	{ CCI_REG8(0x9b95), 0x00 },
	{ CCI_REG8(0x9b96), 0x08 },
	{ CCI_REG8(0x9b97), 0x00 },
	{ CCI_REG8(0x9b98), 0x0a },
	{ CCI_REG8(0x9b99), 0x00 },
	{ CCI_REG8(0x9ba7), 0x18 },
	{ CCI_REG8(0x9ba8), 0x18 },
	{ CCI_REG8(0x9d04), 0x08 },
	{ CCI_REG8(0x9d50), 0x8c },
	{ CCI_REG8(0x9d51), 0x64 },
	{ CCI_REG8(0x9d52), 0x50 },
	{ CCI_REG8(0x9e31), 0x04 },
	{ CCI_REG8(0x9e32), 0x04 },
	{ CCI_REG8(0x9e33), 0x04 },
	{ CCI_REG8(0x9e34), 0x04 },
	{ CCI_REG8(0xa200), 0x00 },
	{ CCI_REG8(0xa201), 0x0a },
	{ CCI_REG8(0xa202), 0x00 },
	{ CCI_REG8(0xa203), 0x0a },
	{ CCI_REG8(0xa204), 0x00 },
	{ CCI_REG8(0xa205), 0x0a },
	{ CCI_REG8(0xa206), 0x01 },
	{ CCI_REG8(0xa207), 0xc0 },
	{ CCI_REG8(0xa208), 0x00 },
	{ CCI_REG8(0xa209), 0xc0 },
	{ CCI_REG8(0xa20c), 0x00 },
	{ CCI_REG8(0xa20d), 0x0a },
	{ CCI_REG8(0xa20e), 0x00 },
	{ CCI_REG8(0xa20f), 0x0a },
	{ CCI_REG8(0xa210), 0x00 },
	{ CCI_REG8(0xa211), 0x0a },
	{ CCI_REG8(0xa212), 0x01 },
	{ CCI_REG8(0xa213), 0xc0 },
	{ CCI_REG8(0xa214), 0x00 },
	{ CCI_REG8(0xa215), 0xc0 },
	{ CCI_REG8(0xa300), 0x00 },
	{ CCI_REG8(0xa301), 0x0a },
	{ CCI_REG8(0xa302), 0x00 },
	{ CCI_REG8(0xa303), 0x0a },
	{ CCI_REG8(0xa304), 0x00 },
	{ CCI_REG8(0xa305), 0x0a },
	{ CCI_REG8(0xa306), 0x01 },
	{ CCI_REG8(0xa307), 0xc0 },
	{ CCI_REG8(0xa308), 0x00 },
	{ CCI_REG8(0xa309), 0xc0 },
	{ CCI_REG8(0xa30c), 0x00 },
	{ CCI_REG8(0xa30d), 0x0a },
	{ CCI_REG8(0xa30e), 0x00 },
	{ CCI_REG8(0xa30f), 0x0a },
	{ CCI_REG8(0xa310), 0x00 },
	{ CCI_REG8(0xa311), 0x0a },
	{ CCI_REG8(0xa312), 0x01 },
	{ CCI_REG8(0xa313), 0xc0 },
	{ CCI_REG8(0xa314), 0x00 },
	{ CCI_REG8(0xa315), 0xc0 },
	{ CCI_REG8(0xbc19), 0x01 },
	{ CCI_REG8(0xbc1c), 0x0a },
	{ CCI_REG8(0x300b), 0x01 },
	{ IMX386_REG_EBD_CTRL, 0x00 },
};

static const struct cci_reg_sequence mode_1920x1080_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0301), 0x06 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x03 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x38 },
	{ CCI_REG8(0x0309), 0x0a },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x0c },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x72 },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x0342), 0x08 },
	{ CCI_REG8(0x0343), 0xd0 },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0x60 },
	{ CCI_REG8(0x0346), 0x01 },
	{ CCI_REG8(0x0347), 0xac },
	{ CCI_REG8(0x0348), 0x0f },
	{ CCI_REG8(0x0349), 0x5f },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0x1b },
	{ CCI_REG8(0x0385), 0x01 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x300d), 0x00 },
	{ CCI_REG8(0x302e), 0x00 },
	{ CCI_REG8(0x0401), 0x00 },
	{ CCI_REG8(0x0404), 0x00 },
	{ CCI_REG8(0x0405), 0x10 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0x80 },
	{ CCI_REG8(0x040e), 0x04 },
	{ CCI_REG8(0x040f), 0x38 },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x80 },
	{ CCI_REG8(0x034e), 0x04 },
	{ CCI_REG8(0x034f), 0x38 },
	{ CCI_REG8(0x0114), 0x01 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x0902), 0x02 },
	{ CCI_REG8(0x3030), 0x00 },
	{ CCI_REG8(0x3031), 0x01 },
	{ CCI_REG8(0x3032), 0x00 },
	{ CCI_REG8(0x3047), 0x01 },
	{ CCI_REG8(0x3049), 0x00 },
	{ CCI_REG8(0x30e6), 0x00 },
	{ CCI_REG8(0x30e7), 0x00 },
	{ CCI_REG8(0x4e25), 0x80 },
	{ CCI_REG8(0x663a), 0x01 },
	{ CCI_REG8(0x9311), 0x3f },
	{ CCI_REG8(0xa0cd), 0x0a },
	{ CCI_REG8(0xa0ce), 0x0a },
	{ CCI_REG8(0xa0cf), 0x0a },
};

static const char * const imx386_test_pattern_menu[] = {
	"Disabled",
	"Solid Colour",
	"Eight Vertical Colour Bars",
	"Colour Bars With Fade to Grey",
	"Pseudorandom Sequence (PN9)",
};

static const struct imx386_mode supported_modes[] = {
	{
		.width = 1920,
		.height = 1080,
		.crop = {
			.left = 96,
			.top = 428,
			.width = 3840,
			.height = 2160,
		},
		.fll_def = 1152,
		.fll_min = 1152,
		.llp = 2256,
		.regs = mode_1920x1080_regs,
		.num_regs = ARRAY_SIZE(mode_1920x1080_regs),
	},
};

static inline struct imx386 *to_imx386(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx386, sd);
}

/* The Bayer order follows the flips. */
static u32 imx386_get_format_code(struct imx386 *imx386)
{
	static const u32 codes[2][2] = {
		{ MEDIA_BUS_FMT_SRGGB10_1X10, MEDIA_BUS_FMT_SGRBG10_1X10, },
		{ MEDIA_BUS_FMT_SGBRG10_1X10, MEDIA_BUS_FMT_SBGGR10_1X10, },
	};

	return codes[imx386->vflip->val][imx386->hflip->val];
}

static int imx386_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx386 *imx386 = container_of(ctrl->handler, struct imx386,
					     ctrl_handler);
	const struct v4l2_mbus_framefmt *format;
	struct v4l2_subdev_state *state;
	s64 max;
	int ret;

	state = v4l2_subdev_get_locked_active_state(&imx386->sd);
	format = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		/* Keep the exposure within the new frame length. */
		max = format->height + ctrl->val - IMX386_EXPOSURE_OFFSET;
		__v4l2_ctrl_modify_range(imx386->exposure,
					 imx386->exposure->minimum,
					 max, imx386->exposure->step, max);
	}

	/* Controls reach the sensor only while it is powered. */
	if (!pm_runtime_get_if_in_use(imx386->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_ANALOGUE_GAIN:
		ret = cci_write(imx386->regmap, IMX386_REG_ANALOG_GAIN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		ret = cci_write(imx386->regmap, IMX386_REG_DIG_GAIN_GLOBAL,
				ctrl->val, NULL);
		break;
	case V4L2_CID_EXPOSURE:
		ret = cci_write(imx386->regmap, IMX386_REG_EXPOSURE,
				ctrl->val, NULL);
		break;
	case V4L2_CID_VBLANK:
		ret = cci_write(imx386->regmap, IMX386_REG_FLL,
				format->height + ctrl->val, NULL);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = cci_write(imx386->regmap, IMX386_REG_TEST_PATTERN,
				ctrl->val, NULL);
		break;
	case V4L2_CID_HFLIP:
	case V4L2_CID_VFLIP:
		ret = cci_write(imx386->regmap, IMX386_REG_ORIENTATION,
				imx386->hflip->val | imx386->vflip->val << 1,
				NULL);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(imx386->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx386_ctrl_ops = {
	.s_ctrl = imx386_set_ctrl,
};

static int imx386_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	struct imx386 *imx386 = to_imx386(sd);

	if (code->index > 0)
		return -EINVAL;

	code->code = imx386_get_format_code(imx386);

	return 0;
}

static int imx386_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	struct imx386 *imx386 = to_imx386(sd);

	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != imx386_get_format_code(imx386))
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = supported_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static void imx386_update_pad_format(struct imx386 *imx386,
				     const struct imx386_mode *mode,
				     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = imx386_get_format_code(imx386);
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx386_set_pad_format(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *sd_state,
				 struct v4l2_subdev_format *fmt)
{
	struct imx386 *imx386 = to_imx386(sd);
	const struct imx386_mode *mode;
	s64 hblank;

	mode = v4l2_find_nearest_size(supported_modes,
				      ARRAY_SIZE(supported_modes),
				      width, height,
				      fmt->format.width, fmt->format.height);
	imx386_update_pad_format(imx386, mode, &fmt->format);
	*v4l2_subdev_state_get_format(sd_state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(sd_state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		__v4l2_ctrl_modify_range(imx386->vblank,
					 mode->fll_min - mode->height,
					 IMX386_FLL_MAX - mode->height, 1,
					 mode->fll_def - mode->height);
		__v4l2_ctrl_s_ctrl(imx386->vblank,
				   mode->fll_def - mode->height);

		/* The line length is fixed: the frame rate follows vblank. */
		hblank = mode->llp - mode->width;
		__v4l2_ctrl_modify_range(imx386->hblank, hblank, hblank, 1,
					 hblank);
	}

	return 0;
}

static int imx386_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *sd_state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(sd_state, 0);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = IMX386_PIXEL_ARRAY_WIDTH;
		sel->r.height = IMX386_PIXEL_ARRAY_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int imx386_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *sd_state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = supported_modes[0].width,
			.height = supported_modes[0].height,
		},
	};

	return imx386_set_pad_format(sd, sd_state, &fmt);
}

static int imx386_start_streaming(struct imx386 *imx386,
				  struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *fmt;
	const struct imx386_mode *mode;
	int ret;

	/* The sensor does not answer on I2C for a while after a reset. */
	ret = cci_write(imx386->regmap, IMX386_REG_SW_RESET, 0x01, NULL);
	if (ret)
		return ret;
	usleep_range(12000, 13000);

	cci_write(imx386->regmap, IMX386_REG_EXTCLK_FREQ,
		  imx386->clk_params->extclk_freq, &ret);
	cci_multi_reg_write(imx386->regmap, imx386_global_regs,
			    ARRAY_SIZE(imx386_global_regs), &ret);

	fmt = v4l2_subdev_state_get_format(state, 0);
	mode = v4l2_find_nearest_size(supported_modes,
				      ARRAY_SIZE(supported_modes),
				      width, height, fmt->width, fmt->height);
	cci_multi_reg_write(imx386->regmap, mode->regs, mode->num_regs, &ret);

	/* Digital gain applies to all colours */
	cci_write(imx386->regmap, IMX386_REG_DPGA_USE_GLOBAL_GAIN, 1, &ret);
	if (ret)
		return ret;

	ret = __v4l2_ctrl_handler_setup(imx386->sd.ctrl_handler);
	if (ret)
		return ret;

	return cci_write(imx386->regmap, IMX386_REG_MODE_SELECT,
			 IMX386_MODE_STREAMING, NULL);
}

static int imx386_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct imx386 *imx386 = to_imx386(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (enable) {
		ret = pm_runtime_resume_and_get(imx386->dev);
		if (ret < 0)
			goto out_unlock;

		ret = imx386_start_streaming(imx386, state);
		if (ret) {
			pm_runtime_put_autosuspend(imx386->dev);
			goto out_unlock;
		}
	} else {
		cci_write(imx386->regmap, IMX386_REG_MODE_SELECT,
			  IMX386_MODE_STANDBY, NULL);
		pm_runtime_put_autosuspend(imx386->dev);
	}

	/* The flips change the Bayer order: not while streaming. */
	__v4l2_ctrl_grab(imx386->vflip, enable);
	__v4l2_ctrl_grab(imx386->hflip, enable);

out_unlock:
	v4l2_subdev_unlock_state(state);

	return ret;
}

static int imx386_identify_module(struct imx386 *imx386)
{
	u64 val;
	int ret;

	ret = cci_read(imx386->regmap, IMX386_REG_CHIP_ID, &val, NULL);
	if (ret)
		return ret;

	if (val != IMX386_CHIP_ID) {
		dev_err(imx386->dev, "chip id mismatch: %x != %llx\n",
			IMX386_CHIP_ID, val);
		return -EIO;
	}

	return 0;
}

static const struct v4l2_subdev_core_ops imx386_subdev_core_ops = {
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops imx386_video_ops = {
	.s_stream = imx386_set_stream,
};

static const struct v4l2_subdev_pad_ops imx386_pad_ops = {
	.enum_mbus_code = imx386_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx386_set_pad_format,
	.enum_frame_size = imx386_enum_frame_size,
	.get_selection = imx386_get_selection,
};

static const struct v4l2_subdev_ops imx386_subdev_ops = {
	.core = &imx386_subdev_core_ops,
	.video = &imx386_video_ops,
	.pad = &imx386_pad_ops,
};

static const struct media_entity_operations imx386_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

static const struct v4l2_subdev_internal_ops imx386_internal_ops = {
	.init_state = imx386_init_state,
};

static int imx386_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx386 *imx386 = to_imx386(sd);

	gpiod_set_value_cansleep(imx386->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(imx386->clk);
	usleep_range(1000, 2000);
	regulator_bulk_disable(ARRAY_SIZE(imx386_supplies) -
			       IMX386_NUM_IO_SUPPLIES,
			       imx386->supplies + IMX386_NUM_IO_SUPPLIES);
	usleep_range(3000, 4000);
	regulator_bulk_disable(IMX386_NUM_IO_SUPPLIES, imx386->supplies);

	return 0;
}

/*
 * The order of the Pixel 6 camera stack: the interface supply, 3 ms later
 * the analog and core supplies, then the clock, then reset released.
 */
static int imx386_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx386 *imx386 = to_imx386(sd);
	int ret;

	ret = regulator_bulk_enable(IMX386_NUM_IO_SUPPLIES, imx386->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable dovdd\n");
	usleep_range(3000, 4000);

	ret = regulator_bulk_enable(ARRAY_SIZE(imx386_supplies) -
				    IMX386_NUM_IO_SUPPLIES,
				    imx386->supplies + IMX386_NUM_IO_SUPPLIES);
	if (ret) {
		dev_err_probe(dev, ret, "failed to enable avdd and dvdd\n");
		goto error_disable_io;
	}
	usleep_range(1000, 2000);

	ret = clk_prepare_enable(imx386->clk);
	if (ret) {
		dev_err_probe(dev, ret, "failed to enable the clock\n");
		goto error_disable_regulators;
	}
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(imx386->reset_gpio, 0);
	usleep_range(10000, 11000);

	return 0;

error_disable_regulators:
	regulator_bulk_disable(ARRAY_SIZE(imx386_supplies) -
			       IMX386_NUM_IO_SUPPLIES,
			       imx386->supplies + IMX386_NUM_IO_SUPPLIES);
error_disable_io:
	regulator_bulk_disable(IMX386_NUM_IO_SUPPLIES, imx386->supplies);
	return ret;
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx386_pm_ops, imx386_power_off,
				 imx386_power_on, NULL);

static int imx386_init_controls(struct imx386 *imx386)
{
	const struct imx386_mode *mode = &supported_modes[0];
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *ctrl_hdlr;
	s64 exposure_max;
	s64 hblank;
	u64 pixel_rate;
	int ret;

	ctrl_hdlr = &imx386->ctrl_handler;
	ret = v4l2_ctrl_handler_init(ctrl_hdlr, 12);
	if (ret)
		return ret;

	imx386->link_freq = v4l2_ctrl_new_int_menu(ctrl_hdlr, &imx386_ctrl_ops,
						   V4L2_CID_LINK_FREQ, 0, 0,
						   &imx386->link_freq_menu);
	if (imx386->link_freq)
		imx386->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* pixel rate = link frequency * 2 * lanes / bits per sample */
	pixel_rate = imx386->link_freq_menu * 2 * IMX386_NUM_LANES;
	do_div(pixel_rate, 10);
	v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  pixel_rate, pixel_rate, 1, pixel_rate);

	imx386->vblank = v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->fll_min - mode->height,
					   IMX386_FLL_MAX - mode->height, 1,
					   mode->fll_def - mode->height);

	hblank = mode->llp - mode->width;
	imx386->hblank = v4l2_ctrl_new_std(ctrl_hdlr, NULL, V4L2_CID_HBLANK,
					   hblank, hblank, 1, hblank);
	if (imx386->hblank)
		imx386->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	exposure_max = mode->fll_def - IMX386_EXPOSURE_OFFSET;
	imx386->exposure = v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX386_EXPOSURE_MIN, exposure_max,
					     IMX386_EXPOSURE_STEP,
					     IMX386_EXPOSURE_DEFAULT);

	imx386->hflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops,
					  V4L2_CID_HFLIP, 0, 1, 1, 0);
	if (imx386->hflip)
		imx386->hflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;
	imx386->vflip = v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops,
					  V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (imx386->vflip)
		imx386->vflip->flags |= V4L2_CTRL_FLAG_MODIFY_LAYOUT;

	v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX386_ANA_GAIN_MIN, IMX386_ANA_GAIN_MAX,
			  IMX386_ANA_GAIN_STEP, IMX386_ANA_GAIN_DEFAULT);

	v4l2_ctrl_new_std(ctrl_hdlr, &imx386_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX386_DGTL_GAIN_MIN, IMX386_DGTL_GAIN_MAX,
			  IMX386_DGTL_GAIN_STEP, IMX386_DGTL_GAIN_DEFAULT);

	v4l2_ctrl_new_std_menu_items(ctrl_hdlr, &imx386_ctrl_ops,
				     V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx386_test_pattern_menu) - 1,
				     0, 0, imx386_test_pattern_menu);
	if (ctrl_hdlr->error) {
		ret = ctrl_hdlr->error;
		goto error;
	}

	ret = v4l2_fwnode_device_parse(imx386->dev, &props);
	if (ret)
		goto error;

	ret = v4l2_ctrl_new_fwnode_properties(ctrl_hdlr, &imx386_ctrl_ops,
					      &props);
	if (ret)
		goto error;

	imx386->sd.ctrl_handler = ctrl_hdlr;

	return 0;

error:
	v4l2_ctrl_handler_free(ctrl_hdlr);

	return ret;
}

static int imx386_parse_endpoint(struct imx386 *imx386)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY
	};
	struct device *dev = imx386->dev;
	struct fwnode_handle *ep;
	unsigned long link_freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!ep)
		return dev_err_probe(dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "cannot parse the endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX386_NUM_LANES) {
		ret = dev_err_probe(dev, -EINVAL, "%u data lanes, need %u\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes,
				    IMX386_NUM_LANES);
		goto out;
	}

	imx386->link_freq_menu = div_u64((u64)imx386->clk_params->ext_clk *
					 IMX386_PLL_OP_MPY,
					 IMX386_PLL_OP_PREDIV * 2);
	ret = v4l2_link_freq_to_bitmap(dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       &imx386->link_freq_menu, 1,
				       &link_freq_bitmap);

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int imx386_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx386 *imx386;
	unsigned long freq;
	unsigned int i;
	int ret;

	imx386 = devm_kzalloc(dev, sizeof(*imx386), GFP_KERNEL);
	if (!imx386)
		return -ENOMEM;

	imx386->dev = dev;

	imx386->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(imx386->regmap))
		return dev_err_probe(dev, PTR_ERR(imx386->regmap),
				     "cannot initialise I2C\n");

	imx386->clk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(imx386->clk))
		return dev_err_probe(dev, PTR_ERR(imx386->clk),
				     "failed to get the clock\n");

	freq = clk_get_rate(imx386->clk);
	for (i = 0; i < ARRAY_SIZE(imx386_clk_params); i++) {
		if (freq == imx386_clk_params[i].ext_clk) {
			imx386->clk_params = &imx386_clk_params[i];
			break;
		}
	}
	if (!imx386->clk_params)
		return dev_err_probe(dev, -EINVAL,
				     "external clock %lu is not supported\n",
				     freq);

	ret = devm_regulator_bulk_get_const(dev, ARRAY_SIZE(imx386_supplies),
					    imx386_supplies,
					    &imx386->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "could not get regulators\n");

	imx386->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						     GPIOD_OUT_HIGH);
	if (IS_ERR(imx386->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(imx386->reset_gpio),
				     "failed to get the reset GPIO\n");

	ret = imx386_parse_endpoint(imx386);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&imx386->sd, client, &imx386_subdev_ops);

	ret = imx386_power_on(dev);
	if (ret)
		return ret;

	ret = imx386_identify_module(imx386);
	if (ret) {
		dev_err_probe(dev, ret, "failed to find the sensor\n");
		goto error_power_off;
	}

	ret = imx386_init_controls(imx386);
	if (ret) {
		dev_err_probe(dev, ret, "failed to init controls\n");
		goto error_power_off;
	}

	imx386->sd.internal_ops = &imx386_internal_ops;
	imx386->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
			    V4L2_SUBDEV_FL_HAS_EVENTS;
	imx386->sd.entity.ops = &imx386_subdev_entity_ops;
	imx386->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	imx386->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&imx386->sd.entity, 1, &imx386->pad);
	if (ret)
		goto error_handler_free;

	imx386->sd.state_lock = imx386->ctrl_handler.lock;
	ret = v4l2_subdev_init_finalize(&imx386->sd);
	if (ret < 0) {
		dev_err_probe(dev, ret, "subdev init error\n");
		goto error_media_entity_free;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&imx386->sd);
	if (ret < 0)
		goto error_subdev_cleanup_runtime_pm;

	pm_runtime_idle(dev);

	return 0;

error_subdev_cleanup_runtime_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_dont_use_autosuspend(dev);
	v4l2_subdev_cleanup(&imx386->sd);
error_media_entity_free:
	media_entity_cleanup(&imx386->sd.entity);
error_handler_free:
	v4l2_ctrl_handler_free(imx386->sd.ctrl_handler);
error_power_off:
	imx386_power_off(dev);

	return ret;
}

static void imx386_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx386 *imx386 = to_imx386(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);

	pm_runtime_disable(imx386->dev);
	if (!pm_runtime_status_suspended(imx386->dev)) {
		imx386_power_off(imx386->dev);
		pm_runtime_set_suspended(imx386->dev);
	}
	pm_runtime_dont_use_autosuspend(imx386->dev);
}

static const struct of_device_id imx386_of_match[] = {
	{ .compatible = "sony,imx386" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, imx386_of_match);

static struct i2c_driver imx386_i2c_driver = {
	.driver = {
		.name = "imx386",
		.of_match_table = imx386_of_match,
		.pm = pm_ptr(&imx386_pm_ops),
	},
	.probe = imx386_probe,
	.remove = imx386_remove,
};
module_i2c_driver(imx386_i2c_driver);

MODULE_DESCRIPTION("Sony IMX386 sensor driver");
MODULE_LICENSE("GPL");
