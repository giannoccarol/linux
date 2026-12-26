// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX230 21 MP image sensor driver
 *
 * Only the RAW10 modes over four lanes of the rear module of the Microsoft
 * Lumia 950 and 950 XL, from a 9.6 MHz clock. The mode tables come from the
 * calibration file of that module, the common setup from the public talkman
 * camera port of Himanshu Raj (hraj9258). The generator of the tables is
 * kernels/k6/gen-camera-tables.py in the cityman notes.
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

#define IMX230_XCLK_HZ			9600000
#define IMX230_PROBE_TRIES		3
#define IMX230_LANES			4

#define IMX230_REG_CHIP_ID		CCI_REG16(0x0016)
#define IMX230_CHIP_ID			0x0230

#define IMX230_REG_MODE_SELECT		CCI_REG8(0x0100)
#define IMX230_REG_SOFT_RESET		CCI_REG8(0x0103)
#define IMX230_REG_GROUP_HOLD		CCI_REG8(0x0104)
#define IMX230_REG_EXPOSURE		CCI_REG16(0x0202)
#define IMX230_REG_ANALOG_GAIN		CCI_REG16(0x0204)
#define IMX230_REG_VTS			CCI_REG16(0x0340)
#define IMX230_REG_TEST_PATTERN		CCI_REG16(0x0600)

#define IMX230_EXPOSURE_MIN		4
#define IMX230_EXPOSURE_MARGIN		8
/* gain = 512 / (512 - code): 1x to 8x */
#define IMX230_GAIN_MAX			448
#define IMX230_VTS_MAX			0xffff

#define IMX230_NATIVE_WIDTH		5344
#define IMX230_NATIVE_HEIGHT		4016

#define IMX230_MBUS_CODE		MEDIA_BUS_FMT_SRGGB10_1X10
/* 1190.4 Mbps per lane in every mode */
#define IMX230_LINK_FREQ		595200000ULL
#define IMX230_PIXEL_RATE		476160000ULL
#define IMX230_HTS			6024

struct cam_reg {
	u16 addr;
	u8 val;
};

/* Common setup of the module */
static const struct cam_reg imx230_init_regs[] = {
	{ 0x0136, 0x09 }, { 0x0137, 0x99 }, { 0x69bb, 0x01 }, { 0x69c4, 0x01 },
	{ 0x69c6, 0x01 }, { 0x7300, 0x00 }, { 0x4890, 0x01 }, { 0x4800, 0x0e },
	{ 0x69bc, 0x05 }, { 0x69bd, 0x05 }, { 0x69c1, 0x00 }, { 0x6153, 0x01 },
	{ 0x6156, 0x01 }, { 0x3198, 0x0f }, { 0x31a0, 0x04 }, { 0x31a1, 0x03 },
	{ 0x31a2, 0x02 }, { 0x31a3, 0x01 }, { 0x8858, 0x00 }, { 0x6b42, 0x40 },
	{ 0x6b46, 0x00 }, { 0x6b47, 0x4b }, { 0x6b4a, 0x00 }, { 0x6b4b, 0x4b },
	{ 0x6b4e, 0x00 }, { 0x6b4f, 0x4b }, { 0x6b44, 0x00 }, { 0x6b45, 0x8c },
	{ 0x6b48, 0x00 }, { 0x6b49, 0x8c }, { 0x6b4c, 0x00 }, { 0x6b4d, 0x8c },
	{ 0x31e4, 0x02 }, { 0x6953, 0x01 }, { 0x99c6, 0x6e }, { 0x99c7, 0x6e },
	{ 0x99c8, 0x6e }, { 0x9ab0, 0x20 }, { 0x9ab1, 0x20 }, { 0x9ab2, 0x20 },
	{ 0x9ac6, 0x6e }, { 0x9ac7, 0x6e }, { 0x9ac8, 0x6e }, { 0x31a8, 0x18 },
	{ 0x822c, 0x01 }, { 0x9503, 0x07 }, { 0x9504, 0x07 }, { 0x9505, 0x07 },
	{ 0x9506, 0x00 }, { 0x9507, 0x00 }, { 0x9508, 0x00 }, { 0x9009, 0x1a },
	{ 0xb040, 0x90 }, { 0xb041, 0x14 }, { 0xb042, 0x6b }, { 0xb043, 0x43 },
	{ 0xb044, 0x63 }, { 0xb045, 0x2a }, { 0xb046, 0x68 }, { 0xb047, 0x06 },
	{ 0xb048, 0x68 }, { 0xb049, 0x07 }, { 0xb04a, 0x68 }, { 0xb04b, 0x04 },
	{ 0xb04c, 0x68 }, { 0xb04d, 0x05 }, { 0xb04e, 0x68 }, { 0xb04f, 0x16 },
	{ 0xb050, 0x68 }, { 0xb051, 0x17 }, { 0xb052, 0x68 }, { 0xb053, 0x74 },
	{ 0xb054, 0x68 }, { 0xb055, 0x75 }, { 0xb056, 0x68 }, { 0xb057, 0x76 },
	{ 0xb058, 0x68 }, { 0xb059, 0x77 }, { 0xb05a, 0x68 }, { 0xb05b, 0x7a },
	{ 0xb05c, 0x68 }, { 0xb05d, 0x7b }, { 0xb05e, 0x68 }, { 0xb05f, 0x0a },
	{ 0xb060, 0x68 }, { 0xb061, 0x0b }, { 0xb062, 0x68 }, { 0xb063, 0x08 },
	{ 0xb064, 0x68 }, { 0xb065, 0x09 }, { 0xb066, 0x68 }, { 0xb067, 0x0e },
	{ 0xb068, 0x68 }, { 0xb069, 0x0f }, { 0xb06a, 0x68 }, { 0xb06b, 0x0c },
	{ 0xb06c, 0x68 }, { 0xb06d, 0x0d }, { 0xb06e, 0x68 }, { 0xb06f, 0x13 },
	{ 0xb070, 0x68 }, { 0xb071, 0x12 }, { 0xb072, 0x90 }, { 0xb073, 0x0e },
	{ 0xb074, 0x69 }, { 0xb075, 0x16 }, { 0xb076, 0x69 }, { 0xb077, 0x17 },
	{ 0x4fa0, 0x00 }, { 0x4fa1, 0x00 }, { 0x4fa2, 0x00 }, { 0x4fa3, 0x83 },
	{ 0x4d1e, 0x01 }, { 0x4d1f, 0xff }, { 0x6962, 0x3a }, { 0x69cd, 0x3a },
	{ 0x9258, 0x00 }, { 0x9906, 0x00 }, { 0x9907, 0x28 }, { 0x9976, 0x0a },
	{ 0x99b0, 0x20 }, { 0x99b1, 0x20 }, { 0x99b2, 0x20 }, { 0x9a1f, 0x0a },
	{ 0x9b01, 0x08 }, { 0x9b03, 0x1b }, { 0x9b05, 0x20 }, { 0x9b07, 0x28 },
	{ 0x9b08, 0x01 }, { 0x9b09, 0x33 }, { 0x9b0a, 0x01 }, { 0x9b0b, 0x40 },
	{ 0x9b13, 0x10 }, { 0x9b15, 0x1d }, { 0x9b17, 0x20 }, { 0x9b25, 0x60 },
	{ 0x9b27, 0x60 }, { 0x9b29, 0x60 }, { 0x9b2b, 0x40 }, { 0x9b2d, 0x40 },
	{ 0x9b2f, 0x40 }, { 0x9b37, 0x80 }, { 0x9b39, 0x80 }, { 0x9b3b, 0x80 },
	{ 0x9b5d, 0x08 }, { 0x9b5e, 0x0e }, { 0x9b60, 0x08 }, { 0x9b61, 0x0e },
	{ 0x9b76, 0x0a }, { 0x9bb0, 0x20 }, { 0x9bb1, 0x20 }, { 0x9bb2, 0x20 },
	{ 0x9bc6, 0x6e }, { 0x9bc7, 0x6e }, { 0x9bc8, 0x6e }, { 0x9bcc, 0x20 },
	{ 0x9bcd, 0x20 }, { 0x9bce, 0x20 }, { 0x9c01, 0x10 }, { 0x9c03, 0x1d },
	{ 0x9c05, 0x20 }, { 0x9c13, 0x10 }, { 0x9c15, 0x10 }, { 0x9c17, 0x10 },
	{ 0x9c19, 0x04 }, { 0x9c1b, 0x67 }, { 0x9c1d, 0x80 }, { 0x9c1f, 0x0a },
	{ 0x9c21, 0x29 }, { 0x9c23, 0x32 }, { 0x9c27, 0x56 }, { 0x9c29, 0x60 },
	{ 0x9c39, 0x67 }, { 0x9c3b, 0x80 }, { 0x9c3d, 0x80 }, { 0x9c3f, 0x80 },
	{ 0x9c41, 0x80 }, { 0x9c55, 0xc8 }, { 0x9c57, 0xc8 }, { 0x9c59, 0xc8 },
	{ 0x9c87, 0x48 }, { 0x9c89, 0x48 }, { 0x9c8b, 0x48 }, { 0x9cb0, 0x20 },
	{ 0x9cb1, 0x20 }, { 0x9cb2, 0x20 }, { 0x9cc6, 0x6e }, { 0x9cc7, 0x6e },
	{ 0x9cc8, 0x6e }, { 0x9d13, 0x10 }, { 0x9d15, 0x10 }, { 0x9d17, 0x10 },
	{ 0x9d19, 0x04 }, { 0x9d1b, 0x67 }, { 0x9d1f, 0x0a }, { 0x9d21, 0x29 },
	{ 0x9d23, 0x32 }, { 0x9d55, 0xc8 }, { 0x9d57, 0xc8 }, { 0x9d59, 0xc8 },
	{ 0x9d91, 0x20 }, { 0x9d93, 0x20 }, { 0x9d95, 0x20 }, { 0x9e01, 0x10 },
	{ 0x9e03, 0x1d }, { 0x9e13, 0x10 }, { 0x9e15, 0x10 }, { 0x9e17, 0x10 },
	{ 0x9e19, 0x04 }, { 0x9e1b, 0x67 }, { 0x9e1d, 0x80 }, { 0x9e1f, 0x0a },
	{ 0x9e21, 0x29 }, { 0x9e23, 0x32 }, { 0x9e25, 0x30 }, { 0x9e27, 0x56 },
	{ 0x9e29, 0x60 }, { 0x9e39, 0x67 }, { 0x9e3b, 0x80 }, { 0x9e3d, 0x80 },
	{ 0x9e3f, 0x80 }, { 0x9e41, 0x80 }, { 0x9e55, 0xc8 }, { 0x9e57, 0xc8 },
	{ 0x9e59, 0xc8 }, { 0x9e91, 0x20 }, { 0x9e93, 0x20 }, { 0x9e95, 0x20 },
	{ 0x9f8f, 0xa0 }, { 0xa027, 0x67 }, { 0xa029, 0x80 }, { 0xa02d, 0x67 },
	{ 0xa02f, 0x80 }, { 0xa031, 0x80 }, { 0xa033, 0x80 }, { 0xa035, 0x80 },
	{ 0xa037, 0x80 }, { 0xa039, 0x80 }, { 0xa03b, 0x80 }, { 0xa067, 0x20 },
	{ 0xa068, 0x20 }, { 0xa069, 0x20 }, { 0xa071, 0x48 }, { 0xa073, 0x48 },
	{ 0xa075, 0x48 }, { 0xa08f, 0xa0 }, { 0xa091, 0x3a }, { 0xa093, 0x3a },
	{ 0xa095, 0x0a }, { 0xa097, 0x0a }, { 0xa099, 0x0a }, { 0x9098, 0x1a },
	{ 0x9099, 0x04 }, { 0x909a, 0x20 }, { 0x909b, 0x20 }, { 0x909c, 0x13 },
	{ 0x909d, 0x13 }, { 0xa716, 0x13 }, { 0xa801, 0x08 }, { 0xa803, 0x0c },
	{ 0xa805, 0x10 }, { 0xa806, 0x00 }, { 0xa807, 0x18 }, { 0xa808, 0x00 },
	{ 0xa809, 0x20 }, { 0xa80a, 0x00 }, { 0xa80b, 0x30 }, { 0xa80c, 0x00 },
	{ 0xa80d, 0x40 }, { 0xa80e, 0x00 }, { 0xa80f, 0x60 }, { 0xa810, 0x00 },
	{ 0xa811, 0x80 }, { 0xa812, 0x00 }, { 0xa813, 0xc0 }, { 0xa814, 0x01 },
	{ 0xa815, 0x00 }, { 0xa816, 0x01 }, { 0xa817, 0x80 }, { 0xa818, 0x02 },
	{ 0xa819, 0x00 }, { 0xa81a, 0x03 }, { 0xa81b, 0x00 }, { 0xa81c, 0x03 },
	{ 0xa81d, 0xac }, { 0xa838, 0x03 }, { 0xa83c, 0x28 }, { 0xa83d, 0x5f },
	{ 0xa881, 0x08 }, { 0xa883, 0x0c }, { 0xa885, 0x10 }, { 0xa886, 0x00 },
	{ 0xa887, 0x18 }, { 0xa888, 0x00 }, { 0xa889, 0x20 }, { 0xa88a, 0x00 },
	{ 0xa88b, 0x30 }, { 0xa88c, 0x00 }, { 0xa88d, 0x40 }, { 0xa88e, 0x00 },
	{ 0xa88f, 0x60 }, { 0xa890, 0x00 }, { 0xa891, 0x80 }, { 0xa892, 0x00 },
	{ 0xa893, 0xc0 }, { 0xa894, 0x01 }, { 0xa895, 0x00 }, { 0xa896, 0x01 },
	{ 0xa897, 0x80 }, { 0xa898, 0x02 }, { 0xa899, 0x00 }, { 0xa89a, 0x03 },
	{ 0xa89b, 0x00 }, { 0xa89c, 0x03 }, { 0xa89d, 0xac }, { 0xa8b8, 0x03 },
	{ 0xa8bb, 0x13 }, { 0xa8bc, 0x28 }, { 0xa8bd, 0x25 }, { 0xa8be, 0x1d },
	{ 0xa8c0, 0x3a }, { 0xa8c1, 0xe0 }, { 0xb24f, 0x80 }, { 0xd000, 0xda },
	{ 0xd001, 0xda }, { 0xd002, 0x7b }, { 0xd003, 0x00 }, { 0xd004, 0x55 },
	{ 0xd005, 0x34 }, { 0xd006, 0x21 }, { 0xd007, 0x00 }, { 0xd008, 0x1c },
	{ 0xd009, 0x80 }, { 0xd00a, 0xfe }, { 0xd00b, 0xc5 }, { 0xd00c, 0x55 },
	{ 0xd00d, 0xdc }, { 0xd00e, 0xb6 }, { 0xd00f, 0x00 }, { 0xd010, 0x31 },
	{ 0xd011, 0x02 }, { 0xd012, 0x4a }, { 0xd013, 0x0e }, { 0x5869, 0x01 },
	{ 0x3a21, 0x00 }, { 0x3000, 0x74 }, { 0x3006, 0x01 }, { 0x3007, 0x02 },
	{ 0x31e0, 0x03 }, { 0x31e1, 0xff }, { 0x3a22, 0x20 }, { 0x3a27, 0x01 },
	{ 0x3a28, 0x01 }, { 0x3a29, 0x00 }, { 0x3a2a, 0x01 }, { 0x3a2b, 0x01 },
	{ 0x3a2c, 0x01 }, { 0x3a2d, 0x00 }, { 0x3a2e, 0x00 }, { 0x3a37, 0x00 },
	{ 0x6914, 0x01 }, { 0x3050, 0x00 }, { 0x6902, 0x00 }, { 0x6915, 0x01 },
	{ 0x3a39, 0x00 }, { 0x507f, 0x01 }, { 0x3011, 0x00 }, { 0x3000, 0x64 },
	{ 0x3013, 0x00 }, { 0x3121, 0x01 }, { 0x3001, 0x01 }, { 0x3123, 0x01 },
	{ 0x0220, 0x00 }, { 0x0221, 0x11 }, { 0x3004, 0x00 }, { 0x30a2, 0x00 },
	{ 0x0222, 0x08 }, { 0x4f61, 0x70 }, { 0x4f65, 0x70 }, { 0x4f79, 0x70 },
	{ 0x4f7d, 0x70 }, { 0x0105, 0x01 }, { 0x0106, 0x01 }, { 0x0138, 0x01 },
	{ 0x0b00, 0x00 }, { 0x0b02, 0x00 }, { 0x0b05, 0x01 }, { 0x0b0a, 0x00 },
	{ 0x0b06, 0x01 },
};

/* Full field of view, 4:3 */
static const struct cam_reg imx230_mode_5344x3744_regs[] = {
	{ 0x0111, 0x02 }, { 0x0112, 0x0a }, { 0x0113, 0x0a }, { 0x0114, 0x03 },
	{ 0x0820, 0x12 }, { 0x0821, 0x99 }, { 0x0310, 0x01 }, { 0x0300, 0x00 },
	{ 0x0301, 0x05 }, { 0x0302, 0x00 }, { 0x0303, 0x02 }, { 0x0304, 0x00 },
	{ 0x0305, 0x01 }, { 0x0306, 0x00 }, { 0x0307, 0x7c }, { 0x0308, 0x00 },
	{ 0x0309, 0x0a }, { 0x030a, 0x00 }, { 0x030b, 0x01 }, { 0x030c, 0x00 },
	{ 0x030d, 0x01 }, { 0x030e, 0x00 }, { 0x030f, 0x7c }, { 0x034c, 0x14 },
	{ 0x034d, 0xe0 }, { 0x034e, 0x0e }, { 0x034f, 0xa0 }, { 0x0342, 0x17 },
	{ 0x0343, 0x88 }, { 0x0344, 0x00 }, { 0x0345, 0x00 }, { 0x0346, 0x00 },
	{ 0x0347, 0x88 }, { 0x0348, 0x14 }, { 0x0349, 0xdf }, { 0x034a, 0x0f },
	{ 0x034b, 0x27 }, { 0x0401, 0x00 }, { 0x0402, 0x00 }, { 0x0403, 0x00 },
	{ 0x0408, 0x00 }, { 0x0409, 0x00 }, { 0x040a, 0x00 }, { 0x040b, 0x00 },
	{ 0x040c, 0x14 }, { 0x040d, 0xe0 }, { 0x040e, 0x0e }, { 0x040f, 0xa0 },
	{ 0x0900, 0x00 }, { 0x0901, 0x11 }, { 0x0902, 0x00 }, { 0x0220, 0x00 },
	{ 0x3a21, 0x00 }, { 0x3006, 0x01 }, { 0x31e0, 0x03 }, { 0x3a22, 0x20 },
	{ 0x3a23, 0x14 }, { 0x3a24, 0xe0 }, { 0x3a25, 0x0e }, { 0x3a26, 0xa0 },
	{ 0x3a2f, 0x00 }, { 0x3a30, 0x00 }, { 0x3a31, 0x00 }, { 0x3a32, 0x88 },
	{ 0x3a33, 0x14 }, { 0x3a34, 0xdf }, { 0x3a35, 0x0f }, { 0x3a36, 0x27 },
	{ 0x6914, 0x01 }, { 0x3a38, 0x00 }, { 0x3a39, 0x00 }, { 0x3123, 0x01 },
	{ 0x3013, 0x00 },
};

/* Full width, 16:9 */
static const struct cam_reg imx230_mode_5344x3008_regs[] = {
	{ 0x0111, 0x02 }, { 0x0112, 0x0a }, { 0x0113, 0x0a }, { 0x0114, 0x03 },
	{ 0x0820, 0x12 }, { 0x0821, 0x99 }, { 0x0310, 0x01 }, { 0x0300, 0x00 },
	{ 0x0301, 0x05 }, { 0x0302, 0x00 }, { 0x0303, 0x02 }, { 0x0304, 0x00 },
	{ 0x0305, 0x01 }, { 0x0306, 0x00 }, { 0x0307, 0x7c }, { 0x0308, 0x00 },
	{ 0x0309, 0x0a }, { 0x030a, 0x00 }, { 0x030b, 0x01 }, { 0x030c, 0x00 },
	{ 0x030d, 0x01 }, { 0x030e, 0x00 }, { 0x030f, 0x7c }, { 0x034c, 0x14 },
	{ 0x034d, 0xe0 }, { 0x034e, 0x0b }, { 0x034f, 0xc0 }, { 0x0342, 0x17 },
	{ 0x0343, 0x88 }, { 0x0344, 0x00 }, { 0x0345, 0x00 }, { 0x0346, 0x01 },
	{ 0x0347, 0xf8 }, { 0x0348, 0x14 }, { 0x0349, 0xdf }, { 0x034a, 0x0d },
	{ 0x034b, 0xb7 }, { 0x0401, 0x00 }, { 0x0402, 0x00 }, { 0x0403, 0x00 },
	{ 0x0408, 0x00 }, { 0x0409, 0x00 }, { 0x040a, 0x00 }, { 0x040b, 0x00 },
	{ 0x040c, 0x14 }, { 0x040d, 0xe0 }, { 0x040e, 0x0b }, { 0x040f, 0xc0 },
	{ 0x0900, 0x00 }, { 0x0901, 0x11 }, { 0x0902, 0x00 }, { 0x0220, 0x00 },
	{ 0x3a21, 0x00 }, { 0x3006, 0x01 }, { 0x31e0, 0x03 }, { 0x3a22, 0x20 },
	{ 0x3a23, 0x14 }, { 0x3a24, 0xe0 }, { 0x3a25, 0x0b }, { 0x3a26, 0xc0 },
	{ 0x3a2f, 0x00 }, { 0x3a30, 0x00 }, { 0x3a31, 0x01 }, { 0x3a32, 0xf8 },
	{ 0x3a33, 0x14 }, { 0x3a34, 0xdf }, { 0x3a35, 0x0d }, { 0x3a36, 0xb7 },
	{ 0x6914, 0x01 }, { 0x3a38, 0x00 }, { 0x3a39, 0x00 }, { 0x3123, 0x01 },
	{ 0x3013, 0x00 },
};

/* Full field of view, 2x2 binning */
static const struct cam_reg imx230_mode_2672x1872_regs[] = {
	{ 0x0111, 0x02 }, { 0x0112, 0x0a }, { 0x0113, 0x0a }, { 0x0114, 0x03 },
	{ 0x0820, 0x12 }, { 0x0821, 0x99 }, { 0x0310, 0x01 }, { 0x0300, 0x00 },
	{ 0x0301, 0x05 }, { 0x0302, 0x00 }, { 0x0303, 0x02 }, { 0x0304, 0x00 },
	{ 0x0305, 0x01 }, { 0x0306, 0x00 }, { 0x0307, 0x7c }, { 0x0308, 0x00 },
	{ 0x0309, 0x0a }, { 0x030a, 0x00 }, { 0x030b, 0x01 }, { 0x030c, 0x00 },
	{ 0x030d, 0x01 }, { 0x030e, 0x00 }, { 0x030f, 0x7c }, { 0x034c, 0x0a },
	{ 0x034d, 0x70 }, { 0x034e, 0x07 }, { 0x034f, 0x50 }, { 0x0342, 0x17 },
	{ 0x0343, 0x88 }, { 0x0344, 0x00 }, { 0x0345, 0x00 }, { 0x0346, 0x00 },
	{ 0x0347, 0x88 }, { 0x0348, 0x14 }, { 0x0349, 0xdf }, { 0x034a, 0x0f },
	{ 0x034b, 0x27 }, { 0x0401, 0x00 }, { 0x0402, 0x00 }, { 0x0403, 0x00 },
	{ 0x0408, 0x00 }, { 0x0409, 0x00 }, { 0x040a, 0x00 }, { 0x040b, 0x00 },
	{ 0x040c, 0x0a }, { 0x040d, 0x70 }, { 0x040e, 0x07 }, { 0x040f, 0x50 },
	{ 0x0900, 0x01 }, { 0x0901, 0x22 }, { 0x0902, 0x00 }, { 0x0220, 0x00 },
	{ 0x3a21, 0x00 }, { 0x3006, 0x01 }, { 0x31e0, 0x03 }, { 0x3a22, 0x20 },
	{ 0x3a23, 0x14 }, { 0x3a24, 0xe0 }, { 0x3a25, 0x07 }, { 0x3a26, 0x50 },
	{ 0x3a2f, 0x00 }, { 0x3a30, 0x00 }, { 0x3a31, 0x00 }, { 0x3a32, 0x88 },
	{ 0x3a33, 0x14 }, { 0x3a34, 0xdf }, { 0x3a35, 0x0f }, { 0x3a36, 0x27 },
	{ 0x6914, 0x01 }, { 0x3a38, 0x01 }, { 0x3a39, 0x00 }, { 0x3123, 0x01 },
	{ 0x3013, 0x00 },
};

struct imx230_mode {
	u32 width;
	u32 height;
	u32 vts_def;
	u32 vts_min;
	struct v4l2_rect crop;
	const struct cam_reg *regs;
	unsigned int num_regs;
};

/*
 * The binned mode also has to work with a shorter frame than its default: 208
 * lines of blanking as in the full mode.
 */
static const struct imx230_mode imx230_modes[] = {
	{
		.width = 5344, .height = 3744,
		.vts_def = 3952, .vts_min = 3952,	/* 20 fps */
		.crop = { 0, 136, 5344, 3744 },
		.regs = imx230_mode_5344x3744_regs,
		.num_regs = ARRAY_SIZE(imx230_mode_5344x3744_regs),
	}, {
		.width = 5344, .height = 3008,
		.vts_def = 3293, .vts_min = 3216,	/* 24 fps */
		.crop = { 0, 504, 5344, 3008 },
		.regs = imx230_mode_5344x3008_regs,
		.num_regs = ARRAY_SIZE(imx230_mode_5344x3008_regs),
	}, {
		.width = 2672, .height = 1872,
		.vts_def = 2634, .vts_min = 2080,	/* 30 fps, up to 38 */
		.crop = { 0, 136, 5344, 3744 },
		.regs = imx230_mode_2672x1872_regs,
		.num_regs = ARRAY_SIZE(imx230_mode_2672x1872_regs),
	},
};

static const s64 imx230_link_freqs[] = {
	IMX230_LINK_FREQ,
};

static const char * const imx230_test_patterns[] = {
	"Disabled",
	"Solid colour",
	"Colour bars",
	"Fade to grey colour bars",
	"PN9",
};

static const char * const imx230_supply_names[] = {
	"vio",		/* digital I/O, 1.8 V */
	"vana",		/* analog, 2.85 V */
	"vdig",		/* digital core, 1.15 V */
};

struct imx230 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[ARRAY_SIZE(imx230_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct {
		/* Written together, between the same two frames */
		struct v4l2_ctrl *exposure;
		struct v4l2_ctrl *gain;
	};

	const struct imx230_mode *mode;
};

static inline struct imx230 *to_imx230(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx230, sd);
}

/* Consecutive registers go in one transfer */
static int imx230_write_table(struct imx230 *cam, const struct cam_reg *regs,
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

static int imx230_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx230 *cam = to_imx230(sd);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(cam->supplies), cam->supplies);
	if (ret) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	usleep_range(1000, 1500);
	ret = clk_prepare_enable(cam->xclk);
	if (ret) {
		dev_err(dev, "failed to enable the clock: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(cam->supplies), cam->supplies);
		return ret;
	}

	usleep_range(5000, 5500);
	gpiod_set_value_cansleep(cam->reset, 0);
	usleep_range(30000, 31000);

	return 0;
}

static int imx230_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx230 *cam = to_imx230(sd);

	gpiod_set_value_cansleep(cam->reset, 1);
	usleep_range(1000, 1500);
	clk_disable_unprepare(cam->xclk);
	regulator_bulk_disable(ARRAY_SIZE(cam->supplies), cam->supplies);

	return 0;
}

static int imx230_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx230 *cam = container_of(ctrl->handler, struct imx230, ctrls);
	const struct imx230_mode *mode = cam->mode;
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = mode->height + ctrl->val - IMX230_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(cam->exposure,
					       cam->exposure->minimum, max, 1,
					       min(cam->exposure->default_value, max));
		if (ret)
			return ret;
	}

	if (!pm_runtime_get_if_active(cam->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(cam->regmap, IMX230_REG_GROUP_HOLD, 1, &ret);
		cci_write(cam->regmap, IMX230_REG_EXPOSURE, cam->exposure->val,
			  &ret);
		cci_write(cam->regmap, IMX230_REG_ANALOG_GAIN, cam->gain->val,
			  &ret);
		/* Never leave the hold on, whatever happened before */
		cci_write(cam->regmap, IMX230_REG_GROUP_HOLD, 0, NULL);
		break;
	case V4L2_CID_VBLANK:
		cci_write(cam->regmap, IMX230_REG_VTS, mode->height + ctrl->val,
			  &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(cam->regmap, IMX230_REG_TEST_PATTERN, ctrl->val, &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(cam->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx230_ctrl_ops = {
	.s_ctrl = imx230_set_ctrl,
};

static void imx230_update_mode_ctrls(struct imx230 *cam)
{
	const struct imx230_mode *mode = cam->mode;
	s64 exp_max = mode->vts_def - IMX230_EXPOSURE_MARGIN;
	u32 vblank = mode->vts_def - mode->height;
	u32 hblank = IMX230_HTS - mode->width;

	__v4l2_ctrl_modify_range(cam->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(cam->vblank, mode->vts_min - mode->height,
				 IMX230_VTS_MAX - mode->height, 1, vblank);
	__v4l2_ctrl_s_ctrl(cam->vblank, vblank);
	__v4l2_ctrl_modify_range(cam->exposure, IMX230_EXPOSURE_MIN, exp_max, 1,
				 exp_max);
}

static int imx230_init_controls(struct imx230 *cam)
{
	const struct v4l2_ctrl_ops *ops = &imx230_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &cam->ctrls;
	const struct imx230_mode *mode = cam->mode;
	struct v4l2_fwnode_device_properties props;
	s64 exp_max = mode->vts_def - IMX230_EXPOSURE_MARGIN;
	u32 vblank = mode->vts_def - mode->height;
	u32 hblank = IMX230_HTS - mode->width;
	struct v4l2_ctrl *ctrl;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(imx230_link_freqs) - 1, 0,
				      imx230_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_PIXEL_RATE, IMX230_PIXEL_RATE,
			  IMX230_PIXEL_RATE, 1, IMX230_PIXEL_RATE);

	cam->hblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_HBLANK, hblank,
					hblank, 1, hblank);
	if (cam->hblank)
		cam->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	cam->vblank = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_VBLANK,
					mode->vts_min - mode->height,
					IMX230_VTS_MAX - mode->height, 1, vblank);

	cam->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE,
					  IMX230_EXPOSURE_MIN, exp_max, 1,
					  exp_max);
	cam->gain = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_ANALOGUE_GAIN, 0,
				      IMX230_GAIN_MAX, 1, 0);

	v4l2_ctrl_new_std_menu_items(hdl, ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx230_test_patterns) - 1, 0, 0,
				     imx230_test_patterns);

	ret = v4l2_fwnode_device_parse(cam->dev, &props);
	if (ret)
		goto err;

	v4l2_ctrl_new_fwnode_properties(hdl, ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		goto err;
	}

	v4l2_ctrl_cluster(2, &cam->exposure);

	cam->sd.ctrl_handler = hdl;
	return 0;

err:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int imx230_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				u64 streams_mask)
{
	struct imx230 *cam = to_imx230(sd);
	int ret;

	ret = pm_runtime_resume_and_get(cam->dev);
	if (ret)
		return ret;

	ret = cci_write(cam->regmap, IMX230_REG_SOFT_RESET, 1, NULL);
	if (ret)
		goto err;
	usleep_range(20000, 21000);

	/* External clock and vendor timing, 16 bits each */
	cci_write(cam->regmap, CCI_REG16(0x0130), 0x0280, &ret);
	cci_write(cam->regmap, CCI_REG16(0x0132), 0x0133, &ret);
	cci_write(cam->regmap, CCI_REG16(0x0134), 0x01cd, &ret);
	cci_write(cam->regmap, CCI_REG16(0x0136), 0x0999, &ret);
	if (ret)
		goto err;

	ret = imx230_write_table(cam, imx230_init_regs,
				 ARRAY_SIZE(imx230_init_regs));
	if (ret)
		goto err;

	ret = imx230_write_table(cam, cam->mode->regs, cam->mode->num_regs);
	if (ret)
		goto err;

	/*
	 * The order of the lanes on the wires is the receiver's business: with
	 * both sides reordering them every packet header fails its ECC.
	 */
	cci_write(cam->regmap, CCI_REG32(0x50b8), 0x00010203, &ret);
	/* The mode tables do not set the digital gains: 1x on every channel */
	cci_write(cam->regmap, CCI_REG64(0x020e), 0x0100010001000100ULL, &ret);
	if (ret)
		goto err;

	ret = __v4l2_ctrl_handler_setup(&cam->ctrls);
	if (ret)
		goto err;

	ret = cci_write(cam->regmap, IMX230_REG_MODE_SELECT, 1, NULL);
	if (ret)
		goto err;

	return 0;

err:
	pm_runtime_put_autosuspend(cam->dev);
	return ret;
}

static int imx230_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx230 *cam = to_imx230(sd);
	int ret = 0;

	ret = cci_write(cam->regmap, IMX230_REG_MODE_SELECT, 0, NULL);
	pm_runtime_put_autosuspend(cam->dev);

	return ret;
}

static void imx230_fill_fmt(const struct imx230_mode *mode,
			    struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = IMX230_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx230_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = IMX230_MBUS_CODE;
	return 0;
}

static int imx230_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				 struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(imx230_modes) ||
	    fse->code != IMX230_MBUS_CODE)
		return -EINVAL;

	fse->min_width = imx230_modes[fse->index].width;
	fse->max_width = fse->min_width;
	fse->min_height = imx230_modes[fse->index].height;
	fse->max_height = fse->min_height;

	return 0;
}

static int imx230_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			 struct v4l2_subdev_format *fmt)
{
	struct imx230 *cam = to_imx230(sd);
	const struct imx230_mode *mode;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	mode = v4l2_find_nearest_size(imx230_modes, ARRAY_SIZE(imx230_modes),
				      width, height, fmt->format.width,
				      fmt->format.height);

	imx230_fill_fmt(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		cam->mode = mode;
		imx230_update_mode_ctrls(cam);
	}

	return 0;
}

static int imx230_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
			       struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, 0);
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX230_NATIVE_WIDTH;
		sel->r.height = IMX230_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		/* The first mode covers all that the driver can read out */
		sel->r = imx230_modes[0].crop;
		return 0;
	}

	return -EINVAL;
}

static int imx230_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	imx230_fill_fmt(&imx230_modes[0], v4l2_subdev_state_get_format(state, 0));
	*v4l2_subdev_state_get_crop(state, 0) = imx230_modes[0].crop;

	return 0;
}

static const struct v4l2_subdev_video_ops imx230_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx230_pad_ops = {
	.enum_mbus_code = imx230_enum_mbus_code,
	.enum_frame_size = imx230_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx230_set_fmt,
	.get_selection = imx230_get_selection,
	.enable_streams = imx230_enable_streams,
	.disable_streams = imx230_disable_streams,
};

static const struct v4l2_subdev_ops imx230_subdev_ops = {
	.video = &imx230_video_ops,
	.pad = &imx230_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx230_internal_ops = {
	.init_state = imx230_init_state,
};

static int imx230_check_hwcfg(struct imx230 *cam)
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

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != IMX230_LANES)
		ret = dev_err_probe(cam->dev, -EINVAL,
				    "only %d data lanes are supported\n",
				    IMX230_LANES);
	else
		ret = v4l2_link_freq_to_bitmap(cam->dev, bus_cfg.link_frequencies,
					       bus_cfg.nr_of_link_frequencies,
					       imx230_link_freqs,
					       ARRAY_SIZE(imx230_link_freqs),
					       &freq_bitmap);

	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int imx230_identify(struct imx230 *cam)
{
	u64 id;
	int ret;

	ret = cci_read(cam->regmap, IMX230_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(cam->dev, ret, "failed to read the chip id\n");

	if (id != IMX230_CHIP_ID)
		return dev_err_probe(cam->dev, -ENODEV,
				     "unexpected chip id %#llx\n", id);

	return 0;
}

static void imx230_unlink_lens(void *link)
{
	device_link_del(link);
}

/* The lens controller of the module is powered whenever the sensor is */
static int imx230_link_lens(struct device *dev)
{
	struct device_node *np;
	struct i2c_client *lens;
	struct device_link *link;

	np = of_parse_phandle(dev->of_node, "lens-focus", 0);
	if (!np)
		return 0;

	lens = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!lens)
		return -EPROBE_DEFER;

	link = device_link_add(dev, &lens->dev,
			       DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
	put_device(&lens->dev);
	if (!link)
		return -EINVAL;

	return devm_add_action_or_reset(dev, imx230_unlink_lens, link);
}

static int imx230_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx230 *cam;
	unsigned long rate;
	unsigned int i;
	int ret;

	cam = devm_kzalloc(dev, sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->dev = dev;
	cam->mode = &imx230_modes[0];

	v4l2_i2c_subdev_init(&cam->sd, client, &imx230_subdev_ops);
	cam->sd.internal_ops = &imx230_internal_ops;

	ret = imx230_check_hwcfg(cam);
	if (ret)
		return ret;

	cam->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(cam->regmap))
		return dev_err_probe(dev, PTR_ERR(cam->regmap), "regmap\n");

	cam->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(cam->xclk))
		return dev_err_probe(dev, PTR_ERR(cam->xclk), "no clock\n");

	rate = clk_get_rate(cam->xclk);
	if (rate != IMX230_XCLK_HZ)
		return dev_err_probe(dev, -EINVAL,
				     "clock at %lu Hz, need %u Hz\n", rate,
				     IMX230_XCLK_HZ);

	cam->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(cam->reset))
		return dev_err_probe(dev, PTR_ERR(cam->reset), "reset gpio\n");

	for (i = 0; i < ARRAY_SIZE(imx230_supply_names); i++)
		cam->supplies[i].supply = imx230_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(cam->supplies),
				      cam->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	ret = imx230_link_lens(dev);
	if (ret)
		return dev_err_probe(dev, ret, "lens controller\n");

	/* Without its sensor the camera is gone until the next start: ask again */
	for (i = 0; i < IMX230_PROBE_TRIES; i++) {
		ret = imx230_power_on(dev);
		if (ret)
			return ret;

		ret = imx230_identify(cam);
		if (!ret)
			break;

		imx230_power_off(dev);
		msleep(50);
	}
	if (ret)
		return ret;

	ret = imx230_init_controls(cam);
	if (ret)
		goto err_power_off;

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

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&cam->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&cam->sd);
err_entity:
	media_entity_cleanup(&cam->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&cam->ctrls);
err_power_off:
	imx230_power_off(dev);
	return ret;
}

static void imx230_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx230 *cam = to_imx230(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&cam->ctrls);

	pm_runtime_disable(cam->dev);
	if (!pm_runtime_status_suspended(cam->dev))
		imx230_power_off(cam->dev);
	pm_runtime_set_suspended(cam->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx230_pm_ops, imx230_power_off, imx230_power_on,
				 NULL);

static const struct of_device_id imx230_of_match[] = {
	{ .compatible = "sony,imx230" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx230_of_match);

static struct i2c_driver imx230_driver = {
	.driver = {
		.name = "imx230",
		.of_match_table = imx230_of_match,
		.pm = pm_ptr(&imx230_pm_ops),
	},
	.probe = imx230_probe,
	.remove = imx230_remove,
};
module_i2c_driver(imx230_driver);

MODULE_DESCRIPTION("Sony IMX230 image sensor driver");
MODULE_LICENSE("GPL");
