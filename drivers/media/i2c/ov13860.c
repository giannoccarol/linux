// SPDX-License-Identifier: GPL-2.0
/*
 * OmniVision OV13860 13 MP RAW10 image sensor driver
 *
 * The register tables were taken from the vendor sensor library of the
 * OnePlus 2, the only known user of the part.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gcd.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>

#define OV13860_XVCLK_HZ		24000000
#define OV13860_LANES			4
#define OV13860_BPP			10

#define OV13860_REG_CHIP_ID		CCI_REG24(0x300a)
#define OV13860_CHIP_ID			0x013860

#define OV13860_REG_MODE_SELECT		CCI_REG8(0x0100)
#define OV13860_MODE_STANDBY		0x00
#define OV13860_MODE_STREAMING		0x01

#define OV13860_REG_EXPOSURE		CCI_REG16(0x3501)
#define OV13860_EXPOSURE_MIN		4
#define OV13860_EXPOSURE_MARGIN		32

#define OV13860_REG_GAIN		CCI_REG16(0x350a)
/* 4.4 fixed point: 0x10 is 1x, the vendor table stops at 0xf8 (15.5x) */
#define OV13860_GAIN_MIN		0x10
#define OV13860_GAIN_MAX		0xf8
#define OV13860_GAIN_DEFAULT		0x10

#define OV13860_REG_VTS			CCI_REG16(0x380e)
#define OV13860_VTS_MAX			0x7fff

#define OV13860_REG_GROUP		CCI_REG8(0x3208)

#define OV13860_NATIVE_WIDTH		4256
#define OV13860_NATIVE_HEIGHT		3152
#define OV13860_ACTIVE_LEFT		20
#define OV13860_ACTIVE_TOP		12
#define OV13860_ACTIVE_WIDTH		4224
#define OV13860_ACTIVE_HEIGHT		3120

#define OV13860_LINK_FREQ_600MHZ	600000000ULL
#define OV13860_LINK_FREQ_300MHZ	300000000ULL

/* Pixel clocks of the vendor modes, the unit of HTS */
#define OV13860_PIXEL_RATE_480MHZ	480000000ULL
#define OV13860_PIXEL_RATE_240MHZ	240000000ULL

#define OV13860_REG_DELAY		0xffff

struct ov13860_reg {
	u16 addr;
	u8 val;
};

/* Global setup from the vendor sensor library (793 writes). */
static const struct ov13860_reg ov13860_init_regs[] = {
	{ 0x0302, 0x32 },
	{ 0x0303, 0x00 },
	{ 0x030e, 0x02 },
	{ 0x030f, 0x03 },
	{ 0x0312, 0x03 },
	{ 0x0313, 0x03 },
	{ 0x031e, 0x01 },
	{ 0x3010, 0x01 },
	{ 0x3012, 0x41 },
	{ 0x340c, 0xff },
	{ 0x340d, 0xff },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x88 },
	{ 0x3503, 0x00 },
	{ 0x3507, 0x00 },
	{ 0x3508, 0x00 },
	{ 0x3509, 0x12 },
	{ 0x350a, 0x00 },
	{ 0x350b, 0xff },
	{ 0x350f, 0x10 },
	{ 0x3541, 0x02 },
	{ 0x3542, 0x00 },
	{ 0x3543, 0x00 },
	{ 0x3547, 0x00 },
	{ 0x3548, 0x00 },
	{ 0x3549, 0x12 },
	{ 0x354b, 0x10 },
	{ 0x354f, 0x10 },
	{ 0x3600, 0x41 },
	{ 0x3601, 0xd4 },
	{ 0x3603, 0x97 },
	{ 0x3604, 0x08 },
	{ 0x360a, 0x35 },
	{ 0x360c, 0xa0 },
	{ 0x360d, 0x53 },
	{ 0x3618, 0x0c },
	{ 0x3620, 0x55 },
	{ 0x3622, 0x8c },
	{ 0x3623, 0x30 },
	{ 0x3628, 0xc1 },
	{ 0x3660, 0xc0 },
	{ 0x3662, 0x00 },
	{ 0x3663, 0x00 },
	{ 0x3664, 0x04 },
	{ 0x366b, 0x00 },
	{ 0x3701, 0x20 },
	{ 0x3702, 0x20 },
	{ 0x3703, 0x2b },
	{ 0x3704, 0x56 },
	{ 0x3705, 0x07 },
	{ 0x3706, 0x3f },
	{ 0x3708, 0x3c },
	{ 0x3709, 0x18 },
	{ 0x370a, 0x23 },
	{ 0x370e, 0x32 },
	{ 0x3710, 0x10 },
	{ 0x3712, 0x12 },
	{ 0x3714, 0x00 },
	{ 0x3717, 0x00 },
	{ 0x3719, 0x03 },
	{ 0x3720, 0x18 },
	{ 0x3721, 0x10 },
	{ 0x3726, 0x22 },
	{ 0x3727, 0x44 },
	{ 0x3728, 0x40 },
	{ 0x3729, 0x00 },
	{ 0x372a, 0x20 },
	{ 0x372b, 0x00 },
	{ 0x372e, 0x2b },
	{ 0x372f, 0xa0 },
	{ 0x3730, 0x00 },
	{ 0x3731, 0x00 },
	{ 0x3732, 0x00 },
	{ 0x3733, 0x00 },
	{ 0x3734, 0x01 },
	{ 0x3735, 0x70 },
	{ 0x3736, 0x00 },
	{ 0x3737, 0xf0 },
	{ 0x373c, 0x00 },
	{ 0x373d, 0x10 },
	{ 0x373e, 0x01 },
	{ 0x373f, 0x16 },
	{ 0x3740, 0x01 },
	{ 0x3741, 0x1b },
	{ 0x3742, 0x01 },
	{ 0x3743, 0x17 },
	{ 0x3749, 0x11 },
	{ 0x3744, 0x02 },
	{ 0x3745, 0x37 },
	{ 0x3746, 0x02 },
	{ 0x3747, 0x33 },
	{ 0x3748, 0x50 },
	{ 0x374a, 0xd8 },
	{ 0x3760, 0xd1 },
	{ 0x3761, 0x31 },
	{ 0x3762, 0x53 },
	{ 0x3763, 0x14 },
	{ 0x3767, 0x24 },
	{ 0x3768, 0x0c },
	{ 0x3769, 0x24 },
	{ 0x376c, 0x43 },
	{ 0x376d, 0x01 },
	{ 0x376e, 0x53 },
	{ 0x378c, 0x1f },
	{ 0x378d, 0x13 },
	{ 0x378f, 0x88 },
	{ 0x3790, 0x5a },
	{ 0x3791, 0x5a },
	{ 0x3792, 0x21 },
	{ 0x3794, 0x71 },
	{ 0x3796, 0x01 },
	{ 0x379f, 0x3e },
	{ 0x37a0, 0x44 },
	{ 0x37a1, 0x00 },
	{ 0x37a2, 0x44 },
	{ 0x37a3, 0x41 },
	{ 0x37a4, 0x88 },
	{ 0x37a5, 0xa9 },
	{ 0x37b3, 0xdc },
	{ 0x37b4, 0x0e },
	{ 0x37b7, 0x84 },
	{ 0x37b8, 0x02 },
	{ 0x37b9, 0x08 },
	{ 0x3842, 0x00 },
	{ 0x3800, 0x00 },
	{ 0x3801, 0x14 },
	{ 0x3802, 0x00 },
	{ 0x3803, 0x0c },
	{ 0x3804, 0x10 },
	{ 0x3805, 0x8b },
	{ 0x3806, 0x0c },
	{ 0x3807, 0x43 },
	{ 0x3808, 0x10 },
	{ 0x3809, 0x80 },
	{ 0x380a, 0x0c },
	{ 0x380b, 0x30 },
	{ 0x380c, 0x11 },
	{ 0x380d, 0xd0 },
	{ 0x380e, 0x0d },
	{ 0x380f, 0xa8 },
	{ 0x3810, 0x00 },
	{ 0x3811, 0x04 },
	{ 0x3813, 0x04 },
	{ 0x3814, 0x11 },
	{ 0x3815, 0x11 },
	{ 0x3820, 0x44 },
	{ 0x3821, 0x00 },
	{ 0x382a, 0x04 },
	{ 0x3835, 0x04 },
	{ 0x3836, 0x0c },
	{ 0x3837, 0x02 },
	{ 0x382f, 0x84 },
	{ 0x383c, 0x88 },
	{ 0x383d, 0xff },
	{ 0x3845, 0x10 },
	{ 0x3d85, 0x16 },
	{ 0x3d8c, 0x79 },
	{ 0x3d8d, 0x7f },
	{ 0x4000, 0x57 },
	{ 0x4008, 0x00 },
	{ 0x4009, 0x13 },
	{ 0x400f, 0x80 },
	{ 0x4011, 0xfb },
	{ 0x4017, 0x08 },
	{ 0x401a, 0x0e },
	{ 0x4019, 0x18 },
	{ 0x4020, 0x08 },
	{ 0x4022, 0x08 },
	{ 0x4024, 0x08 },
	{ 0x4026, 0x08 },
	{ 0x4028, 0x08 },
	{ 0x402a, 0x08 },
	{ 0x402c, 0x08 },
	{ 0x402e, 0x08 },
	{ 0x4030, 0x08 },
	{ 0x4032, 0x08 },
	{ 0x4034, 0x08 },
	{ 0x4036, 0x08 },
	{ 0x4038, 0x08 },
	{ 0x403a, 0x08 },
	{ 0x403c, 0x08 },
	{ 0x403e, 0x08 },
	{ 0x4051, 0x03 },
	{ 0x4052, 0x00 },
	{ 0x4053, 0x80 },
	{ 0x4054, 0x00 },
	{ 0x4055, 0x80 },
	{ 0x4056, 0x00 },
	{ 0x4057, 0x80 },
	{ 0x4058, 0x00 },
	{ 0x4059, 0x80 },
	{ 0x4066, 0x04 },
	{ 0x4202, 0x00 },
	{ 0x4203, 0x00 },
	{ 0x4d00, 0x05 },
	{ 0x4d01, 0x03 },
	{ 0x4d02, 0xca },
	{ 0x4d03, 0xd7 },
	{ 0x4d04, 0xae },
	{ 0x4d05, 0x13 },
	{ 0x4813, 0x10 },
	{ 0x4815, 0x40 },
	{ 0x4837, 0x0d },
	{ 0x486e, 0x03 },
	{ 0x4b01, 0x80 },
	{ 0x4b06, 0x00 },
	{ 0x4c01, 0xdf },
	{ 0x5000, 0x99 },
	{ 0x5001, 0x40 },
	{ 0x5002, 0x04 },
	{ 0x5003, 0x00 },
	{ 0x5004, 0x80 },
	{ 0x5005, 0x00 },
	{ 0x501d, 0x00 },
	{ 0x501f, 0x06 },
	{ 0x5021, 0x00 },
	{ 0x5022, 0x13 },
	{ 0x5058, 0x00 },
	{ 0x5200, 0x00 },
	{ 0x5201, 0x80 },
	{ 0x5204, 0x01 },
	{ 0x5205, 0x00 },
	{ 0x5209, 0x40 },
	{ 0x520a, 0x00 },
	{ 0x520b, 0x04 },
	{ 0x520c, 0x01 },
	{ 0x520e, 0x34 },
	{ 0x5210, 0x10 },
	{ 0x5211, 0xa0 },
	{ 0x5280, 0x00 },
	{ 0x5292, 0x00 },
	{ 0x5c80, 0x00 },
	{ 0x5c81, 0x10 },
	{ 0x5c82, 0x09 },
	{ 0x5c83, 0x5f },
	{ 0x5d00, 0x00 },
	{ 0x4001, 0x60 },
	{ 0x560f, 0xfc },
	{ 0x5610, 0xf0 },
	{ 0x5611, 0x10 },
	{ 0x562f, 0xfc },
	{ 0x5630, 0xf0 },
	{ 0x5631, 0x10 },
	{ 0x564f, 0xfc },
	{ 0x5650, 0xf0 },
	{ 0x5651, 0x10 },
	{ 0x566f, 0xfc },
	{ 0x5670, 0xf0 },
	{ 0x5671, 0x10 },
	{ 0x3016, 0xf9 },
	{ 0x0100, 0x01 },
	{ OV13860_REG_DELAY, 2 },
	/* the vendor table waits here */
	{ OV13860_REG_DELAY, 6 },
	{ 0x3022, 0xf8 },
	{ 0x9000, 0x99 },
	{ 0x9001, 0xa0 },
	{ 0x9002, 0x01 },
	{ 0x9003, 0x09 },
	{ 0x9004, 0x60 },
	{ 0x9005, 0x00 },
	{ 0x9006, 0x47 },
	{ 0x9007, 0xd2 },
	{ 0x9008, 0x68 },
	{ 0x9009, 0x00 },
	{ 0x900a, 0x10 },
	{ 0x900b, 0x00 },
	{ 0x900c, 0x00 },
	{ 0x900d, 0x00 },
	{ 0x900e, 0x00 },
	{ 0x900f, 0x00 },
	{ 0x9080, 0x88 },
	{ 0x9081, 0x00 },
	{ 0x9082, 0x23 },
	{ 0x9083, 0xd1 },
	{ 0x9084, 0x60 },
	{ 0x9085, 0x00 },
	{ 0x9086, 0x80 },
	{ 0x9087, 0x00 },
	{ 0x9088, 0x3d },
	{ 0x9089, 0xd1 },
	{ 0x908a, 0x60 },
	{ 0x908b, 0x00 },
	{ 0x908c, 0x84 },
	{ 0x908d, 0xe0 },
	{ 0x908e, 0x80 },
	{ 0x908f, 0xac },
	{ 0x9090, 0x60 },
	{ 0x9091, 0x01 },
	{ 0x9092, 0x3e },
	{ 0x9093, 0x07 },
	{ 0x9094, 0x38 },
	{ 0x9095, 0x88 },
	{ 0x9096, 0xe0 },
	{ 0x9097, 0x5d },
	{ 0x9098, 0xd1 },
	{ 0x9099, 0x60 },
	{ 0x909a, 0x00 },
	{ 0x909b, 0x84 },
	{ 0x909c, 0xe0 },
	{ 0x909d, 0x40 },
	{ 0x909e, 0xac },
	{ 0x909f, 0x60 },
	{ 0x90a0, 0x01 },
	{ 0x90a1, 0x3e },
	{ 0x90a2, 0x07 },
	{ 0x90a3, 0x38 },
	{ 0x90a4, 0x88 },
	{ 0x90a5, 0xe0 },
	{ 0x90a6, 0x43 },
	{ 0x90a7, 0xd1 },
	{ 0x90a8, 0x60 },
	{ 0x90a9, 0x00 },
	{ 0x90aa, 0x80 },
	{ 0x90ab, 0x00 },
	{ 0x90ac, 0x80 },
	{ 0x90ad, 0xac },
	{ 0x90ae, 0x60 },
	{ 0x90af, 0x01 },
	{ 0x90b0, 0x38 },
	{ 0x90b1, 0xe0 },
	{ 0x90b2, 0x10 },
	{ 0x90b3, 0x80 },
	{ 0x90b4, 0xe0 },
	{ 0x90b5, 0x40 },
	{ 0x90b6, 0xac },
	{ 0x90b7, 0x60 },
	{ 0x90b8, 0x01 },
	{ 0x90b9, 0x84 },
	{ 0x90ba, 0xe0 },
	{ 0x90bb, 0x68 },
	{ 0x90bc, 0x0c },
	{ 0x90bd, 0x60 },
	{ 0x90be, 0x01 },
	{ 0x90bf, 0x38 },
	{ 0x90c0, 0xc0 },
	{ 0x90c1, 0x0f },
	{ 0x90c2, 0xd2 },
	{ 0x90c3, 0xce },
	{ 0x90c4, 0x6e },
	{ 0x90c5, 0xff },
	{ 0x90c6, 0x88 },
	{ 0x90c7, 0xe0 },
	{ 0x90c8, 0xdd },
	{ 0x90c9, 0xd1 },
	{ 0x90ca, 0x60 },
	{ 0x90cb, 0x00 },
	{ 0x90cc, 0x3e },
	{ 0x90cd, 0x07 },
	{ 0x90ce, 0x38 },
	{ 0x90cf, 0x80 },
	{ 0x90d0, 0xe0 },
	{ 0x90d1, 0x80 },
	{ 0x90d2, 0xac },
	{ 0x90d3, 0x60 },
	{ 0x90d4, 0x01 },
	{ 0x90d5, 0x88 },
	{ 0x90d6, 0xe0 },
	{ 0x90d7, 0xc3 },
	{ 0x90d8, 0xd1 },
	{ 0x90d9, 0x60 },
	{ 0x90da, 0x00 },
	{ 0x90db, 0x3e },
	{ 0x90dc, 0x07 },
	{ 0x90dd, 0x38 },
	{ 0x90de, 0x80 },
	{ 0x90df, 0xe0 },
	{ 0x90e0, 0x40 },
	{ 0x90e1, 0xac },
	{ 0x90e2, 0x60 },
	{ 0x90e3, 0x01 },
	{ 0x90e4, 0x84 },
	{ 0x90e5, 0xe0 },
	{ 0x90e6, 0xc4 },
	{ 0x90e7, 0x1c },
	{ 0x90e8, 0x60 },
	{ 0x90e9, 0x01 },
	{ 0x90ea, 0x34 },
	{ 0x90eb, 0xe7 },
	{ 0x90ec, 0xf3 },
	{ 0x90ed, 0x80 },
	{ 0x90ee, 0xe0 },
	{ 0x90ef, 0xc4 },
	{ 0x90f0, 0x1c },
	{ 0x90f1, 0x60 },
	{ 0x90f2, 0x01 },
	{ 0x90f3, 0x00 },
	{ 0x90f4, 0xa8 },
	{ 0x90f5, 0x84 },
	{ 0x90f6, 0xe0 },
	{ 0x90f7, 0x06 },
	{ 0x90f8, 0x1c },
	{ 0x90f9, 0x60 },
	{ 0x90fa, 0x01 },
	{ 0x90fb, 0x3e },
	{ 0x90fc, 0x07 },
	{ 0x90fd, 0x38 },
	{ 0x90fe, 0x84 },
	{ 0x90ff, 0xc0 },
	{ 0x9100, 0x86 },
	{ 0x9101, 0x1c },
	{ 0x9102, 0x60 },
	{ 0x9103, 0x01 },
	{ 0x9104, 0x3e },
	{ 0x9105, 0x06 },
	{ 0x9106, 0x30 },
	{ 0x9107, 0x6c },
	{ 0x9108, 0xe7 },
	{ 0x9109, 0x10 },
	{ 0x910a, 0x08 },
	{ 0x910b, 0xe6 },
	{ 0x910c, 0x3e },
	{ 0x910d, 0x07 },
	{ 0x910e, 0x3a },
	{ 0x910f, 0x88 },
	{ 0x9110, 0xe0 },
	{ 0x9111, 0x5d },
	{ 0x9112, 0xd1 },
	{ 0x9113, 0x60 },
	{ 0x9114, 0x00 },
	{ 0x9115, 0x84 },
	{ 0x9116, 0xe0 },
	{ 0x9117, 0x06 },
	{ 0x9118, 0x1c },
	{ 0x9119, 0x60 },
	{ 0x911a, 0x01 },
	{ 0x911b, 0x3e },
	{ 0x911c, 0x07 },
	{ 0x911d, 0x38 },
	{ 0x911e, 0x84 },
	{ 0x911f, 0xc0 },
	{ 0x9120, 0x86 },
	{ 0x9121, 0x1c },
	{ 0x9122, 0x60 },
	{ 0x9123, 0x01 },
	{ 0x9124, 0x3e },
	{ 0x9125, 0x06 },
	{ 0x9126, 0x30 },
	{ 0x9127, 0x6c },
	{ 0x9128, 0xe7 },
	{ 0x9129, 0x10 },
	{ 0x912a, 0x08 },
	{ 0x912b, 0xe6 },
	{ 0x912c, 0x3e },
	{ 0x912d, 0x07 },
	{ 0x912e, 0x3a },
	{ 0x912f, 0x88 },
	{ 0x9130, 0xe0 },
	{ 0x9131, 0x43 },
	{ 0x9132, 0xd1 },
	{ 0x9133, 0x60 },
	{ 0x9134, 0x00 },
	{ 0x9135, 0x88 },
	{ 0x9136, 0xc0 },
	{ 0x9137, 0xdd },
	{ 0x9138, 0xd1 },
	{ 0x9139, 0x60 },
	{ 0x913a, 0x00 },
	{ 0x913b, 0x88 },
	{ 0x913c, 0xe0 },
	{ 0x913d, 0xc3 },
	{ 0x913e, 0xd1 },
	{ 0x913f, 0x60 },
	{ 0x9140, 0x00 },
	{ 0x9141, 0xd2 },
	{ 0x9142, 0xce },
	{ 0x9143, 0x62 },
	{ 0x9144, 0xdf },
	{ 0x9145, 0x88 },
	{ 0x9146, 0xe0 },
	{ 0x9147, 0xdd },
	{ 0x9148, 0xd1 },
	{ 0x9149, 0x60 },
	{ 0x914a, 0x00 },
	{ 0x914b, 0x38 },
	{ 0x914c, 0xc0 },
	{ 0x914d, 0x0a },
	{ 0x914e, 0xd2 },
	{ 0x914f, 0xce },
	{ 0x9150, 0x62 },
	{ 0x9151, 0xb0 },
	{ 0x9152, 0x84 },
	{ 0x9153, 0xe0 },
	{ 0x9154, 0xb4 },
	{ 0x9155, 0x1c },
	{ 0x9156, 0x60 },
	{ 0x9157, 0x01 },
	{ 0x9158, 0x3e },
	{ 0x9159, 0x07 },
	{ 0x915a, 0x38 },
	{ 0x915b, 0x84 },
	{ 0x915c, 0xc0 },
	{ 0x915d, 0x74 },
	{ 0x915e, 0x1c },
	{ 0x915f, 0x60 },
	{ 0x9160, 0x01 },
	{ 0x9161, 0x3e },
	{ 0x9162, 0x06 },
	{ 0x9163, 0x30 },
	{ 0x9164, 0x6c },
	{ 0x9165, 0xe7 },
	{ 0x9166, 0x10 },
	{ 0x9167, 0x08 },
	{ 0x9168, 0xe6 },
	{ 0x9169, 0x3e },
	{ 0x916a, 0x07 },
	{ 0x916b, 0x3a },
	{ 0x916c, 0x88 },
	{ 0x916d, 0xe0 },
	{ 0x916e, 0x7d },
	{ 0x916f, 0xd1 },
	{ 0x9170, 0x60 },
	{ 0x9171, 0x00 },
	{ 0x9172, 0x84 },
	{ 0x9173, 0xe0 },
	{ 0x9174, 0x70 },
	{ 0x9175, 0x1c },
	{ 0x9176, 0x60 },
	{ 0x9177, 0x01 },
	{ 0x9178, 0x3e },
	{ 0x9179, 0x07 },
	{ 0x917a, 0x38 },
	{ 0x917b, 0x84 },
	{ 0x917c, 0xc0 },
	{ 0x917d, 0xf0 },
	{ 0x917e, 0x1c },
	{ 0x917f, 0x60 },
	{ 0x9180, 0x01 },
	{ 0x9181, 0x3e },
	{ 0x9182, 0x06 },
	{ 0x9183, 0x30 },
	{ 0x9184, 0x6c },
	{ 0x9185, 0xe7 },
	{ 0x9186, 0x10 },
	{ 0x9187, 0x08 },
	{ 0x9188, 0xe6 },
	{ 0x9189, 0x3e },
	{ 0x918a, 0x07 },
	{ 0x918b, 0x3a },
	{ 0x918c, 0x88 },
	{ 0x918d, 0xe0 },
	{ 0x918e, 0x1d },
	{ 0x918f, 0xd1 },
	{ 0x9190, 0x60 },
	{ 0x9191, 0x00 },
	{ 0x9192, 0x88 },
	{ 0x9193, 0xe0 },
	{ 0x9194, 0x9d },
	{ 0x9195, 0xd1 },
	{ 0x9196, 0x60 },
	{ 0x9197, 0x00 },
	{ 0x9198, 0x3e },
	{ 0x9199, 0x07 },
	{ 0x919a, 0x3a },
	{ 0x919b, 0x6c },
	{ 0x919c, 0xe7 },
	{ 0x919d, 0x80 },
	{ 0x919e, 0x30 },
	{ 0x919f, 0xe7 },
	{ 0x91a0, 0x03 },
	{ 0x91a1, 0x3e },
	{ 0x91a2, 0x07 },
	{ 0x91a3, 0x3a },
	{ 0x91a4, 0x88 },
	{ 0x91a5, 0xe0 },
	{ 0x91a6, 0x03 },
	{ 0x91a7, 0xd1 },
	{ 0x91a8, 0x60 },
	{ 0x91a9, 0x00 },
	{ 0x91aa, 0x88 },
	{ 0x91ab, 0xe0 },
	{ 0x91ac, 0x83 },
	{ 0x91ad, 0xd1 },
	{ 0x91ae, 0x60 },
	{ 0x91af, 0x00 },
	{ 0x91b0, 0x3e },
	{ 0x91b1, 0x07 },
	{ 0x91b2, 0x3a },
	{ 0x91b3, 0x6c },
	{ 0x91b4, 0xe7 },
	{ 0x91b5, 0x11 },
	{ 0x91b6, 0x80 },
	{ 0x91b7, 0xe0 },
	{ 0x91b8, 0x0c },
	{ 0x91b9, 0x1c },
	{ 0x91ba, 0x60 },
	{ 0x91bb, 0x01 },
	{ 0x91bc, 0x88 },
	{ 0x91bd, 0xe0 },
	{ 0x91be, 0x83 },
	{ 0x91bf, 0xd1 },
	{ 0x91c0, 0x60 },
	{ 0x91c1, 0x00 },
	{ 0x91c2, 0x3e },
	{ 0x91c3, 0x07 },
	{ 0x91c4, 0x38 },
	{ 0x91c5, 0x80 },
	{ 0x91c6, 0xe0 },
	{ 0x91c7, 0x8c },
	{ 0x91c8, 0x1c },
	{ 0x91c9, 0x60 },
	{ 0x91ca, 0x01 },
	{ 0x91cb, 0x88 },
	{ 0x91cc, 0xe0 },
	{ 0x91cd, 0x9d },
	{ 0x91ce, 0xd1 },
	{ 0x91cf, 0x60 },
	{ 0x91d0, 0x00 },
	{ 0x91d1, 0x3e },
	{ 0x91d2, 0x07 },
	{ 0x91d3, 0x3a },
	{ 0x91d4, 0x30 },
	{ 0x91d5, 0xe7 },
	{ 0x91d6, 0x03 },
	{ 0x91d7, 0x6c },
	{ 0x91d8, 0xe7 },
	{ 0x91d9, 0x12 },
	{ 0x91da, 0x3e },
	{ 0x91db, 0x07 },
	{ 0x91dc, 0x38 },
	{ 0x91dd, 0x80 },
	{ 0x91de, 0xe0 },
	{ 0x91df, 0x64 },
	{ 0x91e0, 0x1c },
	{ 0x91e1, 0x60 },
	{ 0x91e2, 0x01 },
	{ 0x91e3, 0x88 },
	{ 0x91e4, 0xe0 },
	{ 0x91e5, 0x9d },
	{ 0x91e6, 0xd1 },
	{ 0x91e7, 0x60 },
	{ 0x91e8, 0x00 },
	{ 0x91e9, 0x30 },
	{ 0x91ea, 0xe7 },
	{ 0x91eb, 0x03 },
	{ 0x91ec, 0x3e },
	{ 0x91ed, 0x07 },
	{ 0x91ee, 0x38 },
	{ 0x91ef, 0x80 },
	{ 0x91f0, 0xe0 },
	{ 0x91f1, 0xe4 },
	{ 0x91f2, 0x1c },
	{ 0x91f3, 0x60 },
	{ 0x91f4, 0x01 },
	{ 0x91f5, 0x88 },
	{ 0x91f6, 0xe0 },
	{ 0x91f7, 0xfd },
	{ 0x91f8, 0xd1 },
	{ 0x91f9, 0x60 },
	{ 0x91fa, 0x00 },
	{ 0x91fb, 0x6c },
	{ 0x91fc, 0xe7 },
	{ 0x91fd, 0x80 },
	{ 0x91fe, 0x94 },
	{ 0x91ff, 0xe7 },
	{ 0x9200, 0x7f },
	{ 0x9201, 0xff },
	{ 0x9202, 0x00 },
	{ 0x9203, 0x00 },
	{ 0x9204, 0x88 },
	{ 0x9205, 0xe0 },
	{ 0x9206, 0x7d },
	{ 0x9207, 0xd1 },
	{ 0x9208, 0x60 },
	{ 0x9209, 0x00 },
	{ 0x920a, 0x84 },
	{ 0x920b, 0xe0 },
	{ 0x920c, 0xc4 },
	{ 0x920d, 0x1c },
	{ 0x920e, 0x60 },
	{ 0x920f, 0x01 },
	{ 0x9210, 0x3e },
	{ 0x9211, 0x07 },
	{ 0x9212, 0x38 },
	{ 0x9213, 0x38 },
	{ 0x9214, 0xe7 },
	{ 0x9215, 0x0c },
	{ 0x9216, 0x80 },
	{ 0x9217, 0xe0 },
	{ 0x9218, 0xc4 },
	{ 0x9219, 0x1c },
	{ 0x921a, 0x60 },
	{ 0x921b, 0x01 },
	{ 0x921c, 0x88 },
	{ 0x921d, 0x00 },
	{ 0x921e, 0x23 },
	{ 0x921f, 0xd1 },
	{ 0x9220, 0x60 },
	{ 0x9221, 0x00 },
	{ 0x9222, 0x88 },
	{ 0x9223, 0xc0 },
	{ 0x9224, 0xdd },
	{ 0x9225, 0xd1 },
	{ 0x9226, 0x60 },
	{ 0x9227, 0x00 },
	{ 0x9228, 0x3e },
	{ 0x9229, 0x06 },
	{ 0x922a, 0x32 },
	{ 0x922b, 0x88 },
	{ 0x922c, 0xe0 },
	{ 0x922d, 0x9d },
	{ 0x922e, 0xd1 },
	{ 0x922f, 0x60 },
	{ 0x9230, 0x00 },
	{ 0x9231, 0x3e },
	{ 0x9232, 0x07 },
	{ 0x9233, 0x3a },
	{ 0x9234, 0x30 },
	{ 0x9235, 0xe7 },
	{ 0x9236, 0x02 },
	{ 0x9237, 0xd3 },
	{ 0x9238, 0x0e },
	{ 0x9239, 0x66 },
	{ 0x923a, 0x40 },
	{ 0x923b, 0x84 },
	{ 0x923c, 0xe0 },
	{ 0x923d, 0x3d },
	{ 0x923e, 0xd1 },
	{ 0x923f, 0x60 },
	{ 0x9240, 0x00 },
	{ 0x9241, 0x41 },
	{ 0x9242, 0x07 },
	{ 0x9243, 0x44 },
	{ 0x9244, 0x88 },
	{ 0x9245, 0xe0 },
	{ 0x9246, 0xa3 },
	{ 0x9247, 0xd1 },
	{ 0x9248, 0x60 },
	{ 0x9249, 0x00 },
	{ 0x924a, 0x00 },
	{ 0x924b, 0xf8 },
	{ 0x924c, 0x3e },
	{ 0x924d, 0x07 },
	{ 0x924e, 0x3a },
	{ 0x924f, 0x88 },
	{ 0x9250, 0xe0 },
	{ 0x9251, 0x23 },
	{ 0x9252, 0xd1 },
	{ 0x9253, 0x60 },
	{ 0x9254, 0x00 },
	{ 0x9255, 0x80 },
	{ 0x9256, 0xa0 },
	{ 0x9257, 0x3d },
	{ 0x9258, 0xd1 },
	{ 0x9259, 0x60 },
	{ 0x925a, 0x00 },
	{ 0x925b, 0x0c },
	{ 0x925c, 0x40 },
	{ 0x925d, 0x80 },
	{ 0x925e, 0x00 },
	{ 0x925f, 0x3d },
	{ 0x9260, 0xd1 },
	{ 0x9261, 0x60 },
	{ 0x9262, 0x00 },
	{ 0x9263, 0x88 },
	{ 0x9264, 0xc0 },
	{ 0x9265, 0xa3 },
	{ 0x9266, 0xd1 },
	{ 0x9267, 0x60 },
	{ 0x9268, 0x00 },
	{ 0x9269, 0x88 },
	{ 0x926a, 0xe0 },
	{ 0x926b, 0xfd },
	{ 0x926c, 0xd1 },
	{ 0x926d, 0x60 },
	{ 0x926e, 0x00 },
	{ 0x926f, 0xd3 },
	{ 0x9270, 0x8e },
	{ 0x9271, 0x66 },
	{ 0x9272, 0x17 },
	{ 0x9273, 0x84 },
	{ 0x9274, 0xe0 },
	{ 0x9275, 0xc4 },
	{ 0x9276, 0x1c },
	{ 0x9277, 0x60 },
	{ 0x9278, 0x01 },
	{ 0x9279, 0x34 },
	{ 0x927a, 0xe7 },
	{ 0x927b, 0xf3 },
	{ 0x927c, 0x80 },
	{ 0x927d, 0xe0 },
	{ 0x927e, 0xc4 },
	{ 0x927f, 0x1c },
	{ 0x9280, 0x60 },
	{ 0x9281, 0x01 },
	{ 0x9282, 0x0f },
	{ 0x9283, 0x39 },
	/* the vendor table waits here */
	{ OV13860_REG_DELAY, 6 },
	{ 0x3b90, 0x04 },
	{ 0x3b91, 0x3e },
	{ 0x3b92, 0x09 },
	{ 0x3b93, 0x00 },
	{ 0x3b8d, 0x01 },
	{ 0x0100, 0x00 },
	{ 0x3016, 0xf0 },
};

static const struct ov13860_reg ov13860_mode_4224x3120_regs[] = {
	{ 0x0303, 0x00 },
	{ 0x030f, 0x03 },
	{ 0x4837, 0x0d },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x88 },
	{ 0x370a, 0x23 },
	{ 0x372f, 0xa0 },
	{ 0x3808, 0x10 },
	{ 0x3809, 0x80 },
	{ 0x380a, 0x0c },
	{ 0x380b, 0x30 },
	{ 0x380e, 0x0d },
	{ 0x380f, 0xa8 },
	{ 0x3813, 0x04 },
	{ 0x3815, 0x11 },
	{ 0x3820, 0x44 },
	{ 0x383c, 0x88 },
	{ 0x3842, 0x00 },
	{ 0x4008, 0x00 },
	{ 0x4009, 0x13 },
	{ 0x4019, 0x18 },
	{ 0x4051, 0x03 },
	{ 0x4066, 0x04 },
	{ 0x5000, 0x99 },
	{ 0x5201, 0x80 },
	{ 0x5204, 0x01 },
	{ 0x5205, 0x00 },
};

/*
 * Not in the vendor library: its 3840x2160 table with a 4096 pixel wide
 * output and VTS 4386 (24 fps). A 4096 pixel line takes 8.5 us at
 * 1.2 Gbps per lane, inside the 9.5 us line, so VBLANK can go down to the
 * 3840x2160 frame length (30 fps).
 */
static const struct ov13860_reg ov13860_mode_4096x2160_regs[] = {
	{ 0x0303, 0x00 },
	{ 0x030f, 0x03 },
	{ 0x4837, 0x0d },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x88 },
	{ 0x370a, 0x23 },
	{ 0x372f, 0xa0 },
	{ 0x3808, 0x10 },
	{ 0x3809, 0x00 },
	{ 0x380a, 0x08 },
	{ 0x380b, 0x70 },
	{ 0x380e, 0x11 },
	{ 0x380f, 0x22 },
	{ 0x3813, 0x04 },
	{ 0x3815, 0x11 },
	{ 0x3820, 0x44 },
	{ 0x383c, 0x88 },
	{ 0x3842, 0x00 },
	{ 0x4008, 0x00 },
	{ 0x4009, 0x13 },
	{ 0x4019, 0x18 },
	{ 0x4051, 0x03 },
	{ 0x4066, 0x04 },
	{ 0x5000, 0x99 },
	{ 0x5201, 0x80 },
	{ 0x5204, 0x01 },
	{ 0x5205, 0x00 },
};

static const struct ov13860_reg ov13860_mode_3840x2160_regs[] = {
	{ 0x0303, 0x00 },
	{ 0x030f, 0x03 },
	{ 0x4837, 0x0d },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x88 },
	{ 0x370a, 0x23 },
	{ 0x372f, 0xa0 },
	{ 0x3808, 0x0f },
	{ 0x3809, 0x00 },
	{ 0x380a, 0x08 },
	{ 0x380b, 0x70 },
	{ 0x380e, 0x0d },
	{ 0x380f, 0xa8 },
	{ 0x3813, 0x04 },
	{ 0x3815, 0x11 },
	{ 0x3820, 0x44 },
	{ 0x383c, 0x88 },
	{ 0x3842, 0x00 },
	{ 0x4008, 0x00 },
	{ 0x4009, 0x13 },
	{ 0x4019, 0x18 },
	{ 0x4051, 0x03 },
	{ 0x4066, 0x04 },
	{ 0x5000, 0x99 },
	{ 0x5201, 0x80 },
	{ 0x5204, 0x01 },
	{ 0x5205, 0x00 },
};

static const struct ov13860_reg ov13860_mode_2112x1560_regs[] = {
	{ 0x0303, 0x01 },
	{ 0x030f, 0x07 },
	{ 0x4837, 0x1a },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x90 },
	{ 0x370a, 0x63 },
	{ 0x372f, 0x90 },
	{ 0x3808, 0x08 },
	{ 0x3809, 0x40 },
	{ 0x380a, 0x06 },
	{ 0x380b, 0x18 },
	{ 0x380e, 0x06 },
	{ 0x380f, 0xd8 },
	{ 0x3813, 0x02 },
	{ 0x3815, 0x31 },
	{ 0x3820, 0x46 },
	{ 0x383c, 0x48 },
	{ 0x3842, 0x40 },
	{ 0x4008, 0x02 },
	{ 0x4009, 0x09 },
	{ 0x4019, 0x0c },
	{ 0x4051, 0x01 },
	{ 0x4066, 0x02 },
	{ 0x5000, 0xd9 },
	{ 0x5201, 0x71 },
	{ 0x5204, 0x00 },
	{ 0x5205, 0x80 },
};

static const struct ov13860_reg ov13860_mode_1280x720_regs[] = {
	{ 0x0303, 0x01 },
	{ 0x030f, 0x03 },
	{ 0x4837, 0x1a },
	{ 0x3501, 0x03 },
	{ 0x3502, 0x4c },
	{ 0x370a, 0x63 },
	{ 0x372f, 0x90 },
	{ 0x3808, 0x05 },
	{ 0x3809, 0x00 },
	{ 0x380a, 0x02 },
	{ 0x380b, 0xd0 },
	{ 0x380e, 0x03 },
	{ 0x380f, 0x6c },
	{ 0x3813, 0x02 },
	{ 0x3815, 0x31 },
	{ 0x3820, 0x46 },
	{ 0x383c, 0x48 },
	{ 0x3842, 0x40 },
	{ 0x4008, 0x02 },
	{ 0x4009, 0x09 },
	{ 0x4019, 0x0c },
	{ 0x4051, 0x01 },
	{ 0x4066, 0x02 },
	{ 0x5000, 0xd9 },
	{ 0x5201, 0x71 },
	{ 0x5204, 0x00 },
	{ 0x5205, 0x80 },
};

static const struct ov13860_reg ov13860_mode_1920x1080_regs[] = {
	{ 0x0303, 0x01 },
	{ 0x030f, 0x07 },
	{ 0x4837, 0x1a },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x90 },
	{ 0x370a, 0x63 },
	{ 0x372f, 0x90 },
	{ 0x3808, 0x07 },
	{ 0x3809, 0x80 },
	{ 0x380a, 0x04 },
	{ 0x380b, 0x38 },
	{ 0x380e, 0x06 },
	{ 0x380f, 0xd8 },
	{ 0x3813, 0x02 },
	{ 0x3815, 0x31 },
	{ 0x3820, 0x46 },
	{ 0x383c, 0x48 },
	{ 0x3842, 0x40 },
	{ 0x4008, 0x02 },
	{ 0x4009, 0x09 },
	{ 0x4019, 0x0c },
	{ 0x4051, 0x01 },
	{ 0x4066, 0x02 },
	{ 0x5000, 0xd9 },
	{ 0x5201, 0x71 },
	{ 0x5204, 0x00 },
	{ 0x5205, 0x80 },
};

/*
 * Not in the vendor library: its 1920x1080 table with the 480 MHz pixel
 * clock of the 1280x720 120 fps table (0x030f = 0x03), which doubles the
 * frame rate at the same VTS. The link stays at 600 Mbps per lane: a
 * 1920 pixel line takes 8 us of the 9.5 us line period.
 */
static const struct ov13860_reg ov13860_mode_1920x1080_60fps_regs[] = {
	{ 0x0303, 0x01 },
	{ 0x030f, 0x03 },
	{ 0x4837, 0x1a },
	{ 0x3501, 0x0d },
	{ 0x3502, 0x90 },
	{ 0x370a, 0x63 },
	{ 0x372f, 0x90 },
	{ 0x3808, 0x07 },
	{ 0x3809, 0x80 },
	{ 0x380a, 0x04 },
	{ 0x380b, 0x38 },
	{ 0x380e, 0x06 },
	{ 0x380f, 0xd8 },
	{ 0x3813, 0x02 },
	{ 0x3815, 0x31 },
	{ 0x3820, 0x46 },
	{ 0x383c, 0x48 },
	{ 0x3842, 0x40 },
	{ 0x4008, 0x02 },
	{ 0x4009, 0x09 },
	{ 0x4019, 0x0c },
	{ 0x4051, 0x01 },
	{ 0x4066, 0x02 },
	{ 0x5000, 0xd9 },
	{ 0x5201, 0x71 },
	{ 0x5204, 0x00 },
	{ 0x5205, 0x80 },
};

struct ov13860_mode {
	u32 width;
	u32 height;
	u32 hts;
	u32 vts_def;
	u32 vts_min;
	u64 pixel_rate;
	unsigned int link_freq_index;
	struct v4l2_rect crop;
	const struct ov13860_reg *regs;
	unsigned int num_regs;
};

static const s64 ov13860_link_freqs[] = {
	OV13860_LINK_FREQ_600MHZ,
	OV13860_LINK_FREQ_300MHZ,
};

#define OV13860_MODE_VTS(w, h, hts_, vts_, vmin, pclk, lf, cl, ct, cw, ch, r) \
	{								\
		.width = w, .height = h, .hts = hts_, .vts_def = vts_,	\
		.vts_min = vmin, .pixel_rate = pclk, .link_freq_index = lf, \
		.crop = { .left = cl, .top = ct, .width = cw, .height = ch }, \
		.regs = r, .num_regs = ARRAY_SIZE(r),			\
	}

/* The vendor modes: the default frame length is also the shortest */
#define OV13860_MODE(w, h, hts_, vts_, pclk, lf, cl, ct, cw, ch, r)	\
	OV13860_MODE_VTS(w, h, hts_, vts_, vts_, pclk, lf, cl, ct, cw, ch, r)

/*
 * Sorted by size, largest first; the vendor's frame rates are 30 fps except
 * 720p (120 fps), 4096x2160 defaults to 24 fps and the second 1920x1080
 * runs at 60 fps. Setting the format picks the first mode of a size, setting
 * the frame interval may then pick a faster one of the same size. The pixel clock does not
 * follow the link frequency: the vendor 1280x720 mode runs the full-size
 * 480 MHz pixel clock over the 600 Mbps per lane link of the binned modes.
 */
static const struct ov13860_mode ov13860_modes[] = {
	OV13860_MODE(4224, 3120, 4560, 3496, OV13860_PIXEL_RATE_480MHZ, 0,
		     OV13860_ACTIVE_LEFT, OV13860_ACTIVE_TOP, 4224, 3120,
		     ov13860_mode_4224x3120_regs),
	OV13860_MODE_VTS(4096, 2160, 4560, 4386, 3496,
			 OV13860_PIXEL_RATE_480MHZ, 0,
			 OV13860_ACTIVE_LEFT + 64, OV13860_ACTIVE_TOP + 480, 4096, 2160,
			 ov13860_mode_4096x2160_regs),
	OV13860_MODE(3840, 2160, 4560, 3496, OV13860_PIXEL_RATE_480MHZ, 0,
		     OV13860_ACTIVE_LEFT + 192, OV13860_ACTIVE_TOP + 480, 3840, 2160,
		     ov13860_mode_3840x2160_regs),
	OV13860_MODE(2112, 1560, 4560, 1752, OV13860_PIXEL_RATE_240MHZ, 1,
		     OV13860_ACTIVE_LEFT, OV13860_ACTIVE_TOP, 4224, 3120,
		     ov13860_mode_2112x1560_regs),
	OV13860_MODE(1920, 1080, 4560, 1752, OV13860_PIXEL_RATE_240MHZ, 1,
		     OV13860_ACTIVE_LEFT + 192, OV13860_ACTIVE_TOP + 480, 3840, 2160,
		     ov13860_mode_1920x1080_regs),
	/* Same size as the one above: chosen through the frame interval */
	OV13860_MODE(1920, 1080, 4560, 1752, OV13860_PIXEL_RATE_480MHZ, 1,
		     OV13860_ACTIVE_LEFT + 192, OV13860_ACTIVE_TOP + 480, 3840, 2160,
		     ov13860_mode_1920x1080_60fps_regs),
	OV13860_MODE(1280, 720, 4560, 876, OV13860_PIXEL_RATE_480MHZ, 1,
		     OV13860_ACTIVE_LEFT + 832, OV13860_ACTIVE_TOP + 840, 2560, 1440,
		     ov13860_mode_1280x720_regs),
};

static const char * const ov13860_supply_names[] = {
	"dovdd",	/* digital I/O, 1.8 V */
	"avdd",		/* analog, 2.7 V */
	"dvdd",		/* digital core, 1.25 V */
};

struct ov13860 {
	struct device *dev;
	struct regmap *regmap;
	struct clk *xvclk;
	struct gpio_desc *reset;
	struct gpio_desc *powerdown;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ov13860_supply_names)];

	struct v4l2_subdev sd;
	struct media_pad pad;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;

	const struct ov13860_mode *mode;
	u64 link_freq_mask;
};

static inline struct ov13860 *to_ov13860(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ov13860, sd);
}

/* Only modes whose link frequency the board lists in its endpoint */
static bool ov13860_mode_usable(const struct ov13860 *ov,
				const struct ov13860_mode *mode)
{
	return ov->link_freq_mask & BIT(mode->link_freq_index);
}

static const struct ov13860_mode *
ov13860_find_mode(const struct ov13860 *ov, u32 width, u32 height)
{
	const struct ov13860_mode *best = NULL;
	u32 best_dist = U32_MAX;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov13860_modes); i++) {
		const struct ov13860_mode *m = &ov13860_modes[i];
		u32 dist;

		if (!ov13860_mode_usable(ov, m))
			continue;

		dist = abs((int)m->width - (int)width) +
		       abs((int)m->height - (int)height);
		if (dist < best_dist) {
			best = m;
			best_dist = dist;
		}
	}

	return best;
}

/* A usable mode of the same size comes earlier in the table */
static bool ov13860_size_listed(const struct ov13860 *ov, unsigned int index)
{
	const struct ov13860_mode *mode = &ov13860_modes[index];
	unsigned int i;

	for (i = 0; i < index; i++) {
		const struct ov13860_mode *m = &ov13860_modes[i];

		if (ov13860_mode_usable(ov, m) && m->width == mode->width &&
		    m->height == mode->height)
			return true;
	}

	return false;
}

/* The n-th distinct size */
static const struct ov13860_mode *
ov13860_nth_mode(const struct ov13860 *ov, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ov13860_modes); i++) {
		if (!ov13860_mode_usable(ov, &ov13860_modes[i]) ||
		    ov13860_size_listed(ov, i))
			continue;
		if (!n--)
			return &ov13860_modes[i];
	}

	return NULL;
}

static void ov13860_interval(const struct ov13860_mode *mode, u32 vts,
			     struct v4l2_fract *interval)
{
	u32 num = mode->hts * vts;
	u32 den = mode->pixel_rate;
	u32 div = gcd(num, den);

	interval->numerator = num / div;
	interval->denominator = den / div;
}

static int ov13860_write_table(struct ov13860 *ov, const struct ov13860_reg *regs,
			       unsigned int num)
{
	unsigned int i;
	int ret = 0;

	for (i = 0; i < num; i++) {
		if (regs[i].addr == OV13860_REG_DELAY) {
			usleep_range(regs[i].val * 1000, regs[i].val * 1000 + 500);
			continue;
		}
		cci_write(ov->regmap, CCI_REG8(regs[i].addr), regs[i].val, &ret);
		if (ret) {
			dev_err(ov->dev, "write %#06x failed: %d\n",
				regs[i].addr, ret);
			return ret;
		}
	}

	return 0;
}

static int ov13860_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov13860 *ov = to_ov13860(sd);
	int ret;

	gpiod_set_value_cansleep(ov->reset, 1);
	gpiod_set_value_cansleep(ov->powerdown, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(ov->supplies), ov->supplies);
	if (ret) {
		dev_err(dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	ret = clk_prepare_enable(ov->xvclk);
	if (ret) {
		dev_err(dev, "failed to enable xvclk: %d\n", ret);
		regulator_bulk_disable(ARRAY_SIZE(ov->supplies), ov->supplies);
		return ret;
	}

	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ov->powerdown, 0);
	usleep_range(1000, 1500);
	gpiod_set_value_cansleep(ov->reset, 0);
	/* 8192 xvclk cycles before the first SCCB transaction */
	usleep_range(10000, 11000);

	return 0;
}

static int ov13860_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct ov13860 *ov = to_ov13860(sd);

	gpiod_set_value_cansleep(ov->reset, 1);
	gpiod_set_value_cansleep(ov->powerdown, 1);
	clk_disable_unprepare(ov->xvclk);
	regulator_bulk_disable(ARRAY_SIZE(ov->supplies), ov->supplies);

	return 0;
}

static int ov13860_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ov13860 *ov = container_of(ctrl->handler, struct ov13860, ctrls);
	struct v4l2_subdev_state *state;
	const struct v4l2_mbus_framefmt *fmt;
	int ret = 0;

	state = v4l2_subdev_get_locked_active_state(&ov->sd);
	fmt = v4l2_subdev_state_get_format(state, 0);

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 max = fmt->height + ctrl->val - OV13860_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(ov->exposure, ov->exposure->minimum,
					 max, ov->exposure->step,
					 min(ov->exposure->default_value, max));
		ov13860_interval(ov->mode, fmt->height + ctrl->val,
				 v4l2_subdev_state_get_interval(state, 0));
	}

	if (!pm_runtime_get_if_active(ov->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		cci_write(ov->regmap, OV13860_REG_EXPOSURE, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(ov->regmap, OV13860_REG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_VBLANK:
		cci_write(ov->regmap, OV13860_REG_VTS, fmt->height + ctrl->val,
			  &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(ov->dev);

	return ret;
}

static const struct v4l2_ctrl_ops ov13860_ctrl_ops = {
	.s_ctrl = ov13860_set_ctrl,
};

static void ov13860_update_mode_ctrls(struct ov13860 *ov,
				      const struct ov13860_mode *mode)
{
	s64 vblank_def = mode->vts_def - mode->height;
	s64 exp_max = mode->vts_def - OV13860_EXPOSURE_MARGIN;
	u32 hblank = mode->hts - mode->width;

	__v4l2_ctrl_s_ctrl(ov->link_freq, mode->link_freq_index);
	__v4l2_ctrl_s_ctrl_int64(ov->pixel_rate, mode->pixel_rate);
	__v4l2_ctrl_modify_range(ov->hblank, hblank, hblank, 1, hblank);
	__v4l2_ctrl_modify_range(ov->vblank, mode->vts_min - mode->height,
				 OV13860_VTS_MAX - mode->height, 1, vblank_def);
	__v4l2_ctrl_s_ctrl(ov->vblank, vblank_def);
	__v4l2_ctrl_modify_range(ov->exposure, OV13860_EXPOSURE_MIN, exp_max,
				 1, exp_max);
	__v4l2_ctrl_s_ctrl(ov->exposure, exp_max);
}

static int ov13860_init_controls(struct ov13860 *ov)
{
	const struct ov13860_mode *mode = ov->mode;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl_handler *hdl = &ov->ctrls;
	s64 vblank_def = mode->vts_def - mode->height;
	u32 hblank = mode->hts - mode->width;
	int ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ov->link_freq = v4l2_ctrl_new_int_menu(hdl, &ov13860_ctrl_ops,
					       V4L2_CID_LINK_FREQ,
					       ARRAY_SIZE(ov13860_link_freqs) - 1,
					       mode->link_freq_index,
					       ov13860_link_freqs);
	if (ov->link_freq)
		ov->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov->pixel_rate = v4l2_ctrl_new_std(hdl, &ov13860_ctrl_ops,
					   V4L2_CID_PIXEL_RATE,
					   OV13860_PIXEL_RATE_240MHZ,
					   OV13860_PIXEL_RATE_480MHZ,
					   1, mode->pixel_rate);

	ov->hblank = v4l2_ctrl_new_std(hdl, &ov13860_ctrl_ops, V4L2_CID_HBLANK,
				       hblank, hblank, 1, hblank);
	if (ov->hblank)
		ov->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov->vblank = v4l2_ctrl_new_std(hdl, &ov13860_ctrl_ops, V4L2_CID_VBLANK,
				       mode->vts_min - mode->height,
				       OV13860_VTS_MAX - mode->height,
				       1, vblank_def);

	ov->exposure = v4l2_ctrl_new_std(hdl, &ov13860_ctrl_ops,
					 V4L2_CID_EXPOSURE, OV13860_EXPOSURE_MIN,
					 mode->vts_def - OV13860_EXPOSURE_MARGIN, 1,
					 mode->vts_def - OV13860_EXPOSURE_MARGIN);

	v4l2_ctrl_new_std(hdl, &ov13860_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  OV13860_GAIN_MIN, OV13860_GAIN_MAX, 1,
			  OV13860_GAIN_DEFAULT);

	ret = v4l2_fwnode_device_parse(ov->dev, &props);
	if (ret)
		goto err;

	v4l2_ctrl_new_fwnode_properties(hdl, &ov13860_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		goto err;
	}

	if (ov->pixel_rate)
		ov->pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	ov->sd.ctrl_handler = hdl;
	return 0;

err:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static int ov13860_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct ov13860 *ov = to_ov13860(sd);
	const struct ov13860_mode *mode = ov->mode;
	int ret;

	ret = pm_runtime_resume_and_get(ov->dev);
	if (ret)
		return ret;

	ret = ov13860_write_table(ov, ov13860_init_regs,
				  ARRAY_SIZE(ov13860_init_regs));
	if (ret)
		goto err;

	ret = ov13860_write_table(ov, mode->regs, mode->num_regs);
	if (ret)
		goto err;

	ret = __v4l2_ctrl_handler_setup(&ov->ctrls);
	if (ret)
		goto err;

	ret = cci_write(ov->regmap, OV13860_REG_MODE_SELECT,
			OV13860_MODE_STREAMING, NULL);
	if (ret)
		goto err;

	return 0;

err:
	pm_runtime_put_autosuspend(ov->dev);
	return ret;
}

static int ov13860_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct ov13860 *ov = to_ov13860(sd);
	int ret;

	ret = cci_write(ov->regmap, OV13860_REG_MODE_SELECT,
			OV13860_MODE_STANDBY, NULL);
	pm_runtime_put_autosuspend(ov->dev);

	return ret;
}

static void ov13860_fill_fmt(const struct ov13860_mode *mode,
			     struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int ov13860_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SBGGR10_1X10;
	return 0;
}

static int ov13860_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	const struct ov13860_mode *mode = ov13860_nth_mode(to_ov13860(sd),
							   fse->index);

	if (!mode || fse->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;

	fse->min_width = mode->width;
	fse->max_width = fse->min_width;
	fse->min_height = mode->height;
	fse->max_height = fse->min_height;

	return 0;
}

static int ov13860_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *state,
			   struct v4l2_subdev_format *fmt)
{
	struct ov13860 *ov = to_ov13860(sd);
	const struct ov13860_mode *mode;

	mode = ov13860_find_mode(ov, fmt->format.width, fmt->format.height);

	ov13860_fill_fmt(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, 0) = fmt->format;
	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;
	ov13860_interval(mode, mode->vts_def,
			 v4l2_subdev_state_get_interval(state, 0));

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		ov->mode = mode;
		ov13860_update_mode_ctrls(ov, mode);
	}

	return 0;
}

static int ov13860_enum_frame_interval(struct v4l2_subdev *sd,
				       struct v4l2_subdev_state *state,
				       struct v4l2_subdev_frame_interval_enum *fie)
{
	struct ov13860 *ov = to_ov13860(sd);
	unsigned int n = fie->index;
	unsigned int i;

	if (fie->code != MEDIA_BUS_FMT_SBGGR10_1X10)
		return -EINVAL;

	/* The shortest frame interval of each mode of that size */
	for (i = 0; i < ARRAY_SIZE(ov13860_modes); i++) {
		const struct ov13860_mode *m = &ov13860_modes[i];

		if (!ov13860_mode_usable(ov, m) || m->width != fie->width ||
		    m->height != fie->height)
			continue;
		if (!n--) {
			ov13860_interval(m, m->vts_min, &fie->interval);
			return 0;
		}
	}

	return -EINVAL;
}

/*
 * Pick the first mode of the current size that reaches the requested frame
 * rate, or the fastest one, and set VBLANK for the requested interval.
 */
static int ov13860_set_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval *fi)
{
	struct ov13860 *ov = to_ov13860(sd);
	const struct v4l2_mbus_framefmt *fmt;
	const struct ov13860_mode *mode = NULL;
	struct v4l2_fract *interval;
	u64 num = fi->interval.numerator;
	u64 den = fi->interval.denominator;
	u32 vts;
	unsigned int i;

	interval = v4l2_subdev_state_get_interval(state, 0);
	if (!num || !den) {
		fi->interval = *interval;
		return 0;
	}

	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	fmt = v4l2_subdev_state_get_format(state, 0);

	for (i = 0; i < ARRAY_SIZE(ov13860_modes); i++) {
		const struct ov13860_mode *m = &ov13860_modes[i];

		if (!ov13860_mode_usable(ov, m) || m->width != fmt->width ||
		    m->height != fmt->height)
			continue;

		/* hts * vts_min / pixel_rate <= num / den */
		if ((u64)m->hts * m->vts_min * den <= num * m->pixel_rate) {
			mode = m;
			break;
		}

		if (!mode || (u64)m->hts * m->vts_min * mode->pixel_rate <
			     (u64)mode->hts * mode->vts_min * m->pixel_rate)
			mode = m;
	}

	if (!mode)
		return -EINVAL;

	vts = clamp_t(u64, div64_u64(num * mode->pixel_rate + den * mode->hts / 2,
				     den * mode->hts),
		      mode->vts_min, OV13860_VTS_MAX);

	*v4l2_subdev_state_get_crop(state, 0) = mode->crop;
	ov13860_interval(mode, vts, interval);
	fi->interval = *interval;

	if (fi->which == V4L2_SUBDEV_FORMAT_ACTIVE) {
		ov->mode = mode;
		ov13860_update_mode_ctrls(ov, mode);
		__v4l2_ctrl_s_ctrl(ov->vblank, vts - mode->height);
	}

	return 0;
}

static int ov13860_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = OV13860_NATIVE_WIDTH;
		sel->r.height = OV13860_NATIVE_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sel->r.left = OV13860_ACTIVE_LEFT;
		sel->r.top = OV13860_ACTIVE_TOP;
		sel->r.width = OV13860_ACTIVE_WIDTH;
		sel->r.height = OV13860_ACTIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

static int ov13860_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = {
			.width = OV13860_ACTIVE_WIDTH,
			.height = OV13860_ACTIVE_HEIGHT,
		},
	};

	return ov13860_set_fmt(sd, state, &fmt);
}

static const struct v4l2_subdev_video_ops ov13860_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops ov13860_pad_ops = {
	.enum_mbus_code = ov13860_enum_mbus_code,
	.enum_frame_size = ov13860_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = ov13860_set_fmt,
	.get_selection = ov13860_get_selection,
	.enum_frame_interval = ov13860_enum_frame_interval,
	.get_frame_interval = v4l2_subdev_get_frame_interval,
	.set_frame_interval = ov13860_set_frame_interval,
	.enable_streams = ov13860_enable_streams,
	.disable_streams = ov13860_disable_streams,
};

static const struct v4l2_subdev_ops ov13860_subdev_ops = {
	.video = &ov13860_video_ops,
	.pad = &ov13860_pad_ops,
};

static const struct v4l2_subdev_internal_ops ov13860_internal_ops = {
	.init_state = ov13860_init_state,
};

static int ov13860_check_hwcfg(struct ov13860 *ov)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
	};
	struct fwnode_handle *ep;
	unsigned long freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(ov->dev), NULL);
	if (!ep)
		return dev_err_probe(ov->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(ov->dev, ret, "failed to parse endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != OV13860_LANES) {
		ret = dev_err_probe(ov->dev, -EINVAL,
				    "only %d data lanes are supported\n",
				    OV13860_LANES);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(ov->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       ov13860_link_freqs,
				       ARRAY_SIZE(ov13860_link_freqs),
				       &freq_bitmap);
	ov->link_freq_mask = freq_bitmap;

out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static int ov13860_identify(struct ov13860 *ov)
{
	u64 id;
	int ret;

	ret = cci_read(ov->regmap, OV13860_REG_CHIP_ID, &id, NULL);
	if (ret)
		return dev_err_probe(ov->dev, ret, "failed to read chip id\n");

	if (id != OV13860_CHIP_ID)
		return dev_err_probe(ov->dev, -ENODEV,
				     "unexpected chip id %#llx\n", id);

	return 0;
}

static int ov13860_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ov13860 *ov;
	unsigned long rate;
	unsigned int i;
	int ret;

	ov = devm_kzalloc(dev, sizeof(*ov), GFP_KERNEL);
	if (!ov)
		return -ENOMEM;

	ov->dev = dev;

	v4l2_i2c_subdev_init(&ov->sd, client, &ov13860_subdev_ops);
	ov->sd.internal_ops = &ov13860_internal_ops;

	ret = ov13860_check_hwcfg(ov);
	if (ret)
		return ret;

	ov->mode = ov13860_nth_mode(ov, 0);
	if (!ov->mode)
		return dev_err_probe(dev, -EINVAL,
				     "no mode for the endpoint link frequencies\n");

	ov->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(ov->regmap))
		return dev_err_probe(dev, PTR_ERR(ov->regmap), "regmap init\n");

	ov->xvclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(ov->xvclk))
		return dev_err_probe(dev, PTR_ERR(ov->xvclk), "no xvclk\n");

	rate = clk_get_rate(ov->xvclk);
	if (rate != OV13860_XVCLK_HZ)
		return dev_err_probe(dev, -EINVAL,
				     "xvclk is %lu Hz, need %u Hz\n", rate,
				     OV13860_XVCLK_HZ);

	ov->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ov->reset))
		return dev_err_probe(dev, PTR_ERR(ov->reset), "reset gpio\n");

	ov->powerdown = devm_gpiod_get_optional(dev, "powerdown",
						GPIOD_OUT_HIGH);
	if (IS_ERR(ov->powerdown))
		return dev_err_probe(dev, PTR_ERR(ov->powerdown),
				     "powerdown gpio\n");

	for (i = 0; i < ARRAY_SIZE(ov13860_supply_names); i++)
		ov->supplies[i].supply = ov13860_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ov->supplies),
				      ov->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	ret = ov13860_power_on(dev);
	if (ret)
		return ret;

	ret = ov13860_identify(ov);
	if (ret)
		goto err_power_off;

	ret = ov13860_init_controls(ov);
	if (ret)
		goto err_power_off;

	ov->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	ov->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ov->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&ov->sd.entity, 1, &ov->pad);
	if (ret)
		goto err_ctrls;

	ov->sd.state_lock = ov->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&ov->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev_sensor(&ov->sd);
	if (ret)
		goto err_pm;

	pm_runtime_idle(dev);
	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	v4l2_subdev_cleanup(&ov->sd);
err_entity:
	media_entity_cleanup(&ov->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&ov->ctrls);
err_power_off:
	ov13860_power_off(dev);
	return ret;
}

static void ov13860_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct ov13860 *ov = to_ov13860(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&ov->ctrls);

	pm_runtime_disable(ov->dev);
	if (!pm_runtime_status_suspended(ov->dev))
		ov13860_power_off(ov->dev);
	pm_runtime_set_suspended(ov->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(ov13860_pm_ops, ov13860_power_off,
				 ov13860_power_on, NULL);

static const struct of_device_id ov13860_of_match[] = {
	{ .compatible = "ovti,ov13860" },
	{ }
};
MODULE_DEVICE_TABLE(of, ov13860_of_match);

static struct i2c_driver ov13860_driver = {
	.driver = {
		.name = "ov13860",
		.of_match_table = ov13860_of_match,
		.pm = pm_ptr(&ov13860_pm_ops),
	},
	.probe = ov13860_probe,
	.remove = ov13860_remove,
};
module_i2c_driver(ov13860_driver);

MODULE_DESCRIPTION("OmniVision OV13860 image sensor driver");
MODULE_LICENSE("GPL");
