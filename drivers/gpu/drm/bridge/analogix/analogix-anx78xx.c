// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright(c) 2016, Analogix Semiconductor.
 *
 * Based on anx7808 driver obtained from chromeos with copyright:
 * Copyright(c) 2013, Google Inc.
 *
 * The training of the link, the video and the audio follow the order of the
 * SlimPort driver of Analogix for the ANX7816, as found in the kernel of the
 * LG G4.
 */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/types.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/workqueue.h>

#include <drm/display/drm_dp_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_bridge.h>
#include <drm/drm_crtc.h>
#include <drm/drm_edid.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "analogix-anx78xx.h"

#define I2C_NUM_ADDRESSES	5
#define I2C_IDX_TX_P0		0
#define I2C_IDX_TX_P1		1
#define I2C_IDX_TX_P2		2
#define I2C_IDX_RX_P0		3
#define I2C_IDX_RX_P1		4

/* The crystal of the boards that don't describe it */
#define ANX78XX_XTAL_HZ		27000000

/*
 * How often the link and the picture are looked at while there is one. The chip
 * has an interrupt line for this, which not every board connects.
 */
#define ANX78XX_POLL_MS		100

/* Every how many of those the sink is asked about its side of the link */
#define ANX78XX_POLLS_PER_LINK_CHECK	10

/* The training takes the chip some tens of milliseconds, with a good cable */
#define ANX78XX_TRAINING_MS	1500

/* How often a link rate is tried before a lower one takes its place */
#define ANX78XX_TRAINING_TRIES	4

/* Symbol errors, right after the training, that make a link useless */
#define ANX78XX_MAX_ERRORS	200

/* DPCD: symbol errors of the lane, 15 bits and one that tells if they count */
#define ANX78XX_DPCD_ERRORS_LANE0	0x210

/* How long the display is away for its modes to be read again */
#define ANX78XX_HPD_PULSE_MS	300

static const u8 anx7808_i2c_addresses[] = {
	[I2C_IDX_TX_P0] = 0x78,
	[I2C_IDX_TX_P1] = 0x7a,
	[I2C_IDX_TX_P2] = 0x72,
	[I2C_IDX_RX_P0] = 0x7e,
	[I2C_IDX_RX_P1] = 0x80,
};

static const u8 anx781x_i2c_addresses[] = {
	[I2C_IDX_TX_P0] = 0x70,
	[I2C_IDX_TX_P1] = 0x7a,
	[I2C_IDX_TX_P2] = 0x72,
	[I2C_IDX_RX_P0] = 0x7e,
	[I2C_IDX_RX_P1] = 0x80,
};

/* What the lane carries at each link rate, with 24 bits per pixel */
static const struct anx78xx_rate {
	u8 bw;
	int max_clock;	/* kHz */
} anx78xx_rates[] = {
	{ DP_LINK_BW_1_62, 53000 },
	{ DP_LINK_BW_2_7, 89000 },
	{ DP_LINK_BW_5_4, 180000 },
};

struct anx78xx_platform_data {
	struct regulator *dvdd10;
	struct clk *xtal;
	struct gpio_desc *gpiod_hpd;
	struct gpio_desc *gpiod_pd;
	struct gpio_desc *gpiod_reset;
};

enum anx78xx_link {
	ANX78XX_LINK_OFF,	/* There is no picture to send */
	ANX78XX_LINK_TRAIN,	/* To be trained */
	ANX78XX_LINK_TRAINING,	/* The chip is at it */
	ANX78XX_LINK_VIDEO,	/* Trained, waiting for the HDMI input */
	ANX78XX_LINK_STREAM,	/* Waiting for the output to be steady */
	ANX78XX_LINK_ON,
};

static const char * const anx78xx_link_names[] = {
	[ANX78XX_LINK_OFF] = "off",
	[ANX78XX_LINK_TRAIN] = "to be trained",
	[ANX78XX_LINK_TRAINING] = "training",
	[ANX78XX_LINK_VIDEO] = "waiting for the HDMI input",
	[ANX78XX_LINK_STREAM] = "waiting for the stream",
	[ANX78XX_LINK_ON] = "on",
};

struct anx78xx {
	struct drm_dp_aux aux;
	struct drm_bridge bridge;
	struct i2c_client *client;
	struct anx78xx_platform_data pdata;

	/*
	 * I2C Slave addresses of ANX7814 are mapped as TX_P0, TX_P1, TX_P2,
	 * RX_P0 and RX_P1.
	 */
	struct i2c_client *i2c_dummy[I2C_NUM_ADDRESSES];
	struct regmap *map[I2C_NUM_ADDRESSES];

	struct typec_mux_dev *mux;
	struct workqueue_struct *wq;
	struct delayed_work work;

	/* What the port says of the sink, from its own thread */
	bool hpd;
	atomic_t hpd_lost;
	atomic_t hpd_irq;

	/* Everything below, and the registers */
	struct mutex lock;

	u16 chipid;		/* 0: the chip doesn't answer */
	bool attached;
	bool powered;
	bool enabled;		/* The display has a picture for us */

	bool sink;		/* It answers over AUX, dpcd is valid */
	bool connected;		/* ... and there is a screen */
	bool notified;		/* As last told to the display */
	unsigned int tries;
	unsigned long away;	/* Until then there is no display, in jiffies */
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	const struct drm_edid *drm_edid;

	enum anx78xx_link link;
	unsigned int failures;
	unsigned int polls;
	unsigned long deadline;
	u8 max_bw;		/* Lowered when the training fails */
	int clock;		/* Of the pixels, kHz */
	u8 avi[HDMI_AVI_INFOFRAME_SIZE];
	unsigned int audio_seen;
	bool audio;
};

static inline struct anx78xx *bridge_to_anx78xx(struct drm_bridge *bridge)
{
	return container_of(bridge, struct anx78xx, bridge);
}

static int anx78xx_set_bits(struct regmap *map, u8 reg, u8 mask)
{
	return regmap_update_bits(map, reg, mask, mask);
}

static int anx78xx_clear_bits(struct regmap *map, u8 reg, u8 mask)
{
	return regmap_update_bits(map, reg, mask, 0);
}

/* The events of a status register, which writing them back clears */
static unsigned int anx78xx_take_events(struct regmap *map, u8 reg)
{
	unsigned int events;

	if (regmap_read(map, reg, &events))
		return 0;
	if (events)
		regmap_write(map, reg, events);

	return events;
}

static ssize_t anx78xx_aux_transfer(struct drm_dp_aux *aux,
				    struct drm_dp_aux_msg *msg)
{
	struct anx78xx *anx78xx = container_of(aux, struct anx78xx, aux);

	if (!anx78xx->powered)
		return -EIO;

	return anx_dp_aux_transfer(anx78xx->map[I2C_IDX_TX_P0], msg);
}

static int anx78xx_set_hpd(struct anx78xx *anx78xx)
{
	int err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_RX_P0],
				 SP_TMDS_CTRL_BASE + 7, SP_PD_RT);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P2], SP_VID_CTRL3_REG,
			       SP_HPD_OUT);
	if (err)
		return err;

	return 0;
}

static int anx78xx_clear_hpd(struct anx78xx *anx78xx)
{
	int err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2], SP_VID_CTRL3_REG,
				 SP_HPD_OUT);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0],
			       SP_TMDS_CTRL_BASE + 7, SP_PD_RT);
	if (err)
		return err;

	return 0;
}

static const struct reg_sequence tmds_phy_initialization[] = {
	{ SP_TMDS_CTRL_BASE +  1, 0x90 },
	{ SP_TMDS_CTRL_BASE +  2, 0xa9 },
	{ SP_TMDS_CTRL_BASE +  6, 0x92 },
	{ SP_TMDS_CTRL_BASE +  7, 0x80 },
	{ SP_TMDS_CTRL_BASE + 20, 0xf2 },
	{ SP_TMDS_CTRL_BASE + 22, 0xc4 },
	{ SP_TMDS_CTRL_BASE + 23, 0x18 },
};

static int anx78xx_rx_initialization(struct anx78xx *anx78xx)
{
	int err;

	err = regmap_write(anx78xx->map[I2C_IDX_RX_P0], SP_HDMI_MUTE_CTRL_REG,
			   SP_AUD_MUTE | SP_VID_MUTE);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0], SP_CHIP_CTRL_REG,
			       SP_MAN_HDMI5V_DET | SP_PLLLOCK_CKDT_EN |
			       SP_DIGITAL_CKDT_EN);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0],
			       SP_SOFTWARE_RESET1_REG, SP_HDCP_MAN_RST |
			       SP_SW_MAN_RST | SP_TMDS_RST | SP_VIDEO_RST);
	if (err)
		return err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_RX_P0],
				 SP_SOFTWARE_RESET1_REG, SP_HDCP_MAN_RST |
				 SP_SW_MAN_RST | SP_TMDS_RST | SP_VIDEO_RST);
	if (err)
		return err;

	/* Sync detect change, GP set mute */
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0],
			       SP_AUD_EXCEPTION_ENABLE_BASE + 1, BIT(5) |
			       BIT(6));
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0],
			       SP_AUD_EXCEPTION_ENABLE_BASE + 3,
			       SP_AEC_EN21);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0], SP_AUDVID_CTRL_REG,
			       SP_AVC_EN | SP_AAC_OE | SP_AAC_EN);
	if (err)
		return err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_RX_P0],
				 SP_SYSTEM_POWER_DOWN1_REG, SP_PWDN_CTRL);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_RX_P0],
			       SP_VID_DATA_RANGE_CTRL_REG, SP_R2Y_INPUT_LIMIT);
	if (err)
		return err;

	/* Enable DDC stretch */
	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0],
			   SP_DP_EXTRA_I2C_DEV_ADDR_REG, SP_I2C_EXTRA_ADDR);
	if (err)
		return err;

	/* TMDS phy initialization */
	err = regmap_multi_reg_write(anx78xx->map[I2C_IDX_RX_P0],
				     tmds_phy_initialization,
				     ARRAY_SIZE(tmds_phy_initialization));
	if (err)
		return err;

	err = anx78xx_clear_hpd(anx78xx);
	if (err)
		return err;

	return 0;
}

static const u8 dp_tx_output_precise_tune_bits[20] = {
	0x01, 0x03, 0x07, 0x7f, 0x71, 0x6b, 0x7f,
	0x73, 0x7f, 0x7f, 0x00, 0x00, 0x00, 0x00,
	0x0c, 0x42, 0x1e, 0x3e, 0x72, 0x7e,
};

static int anx78xx_link_phy_initialization(struct anx78xx *anx78xx)
{
	int err;

	/*
	 * REVISIT : It is writing to a RESERVED bits in Analog Control 0
	 * register.
	 */
	err = regmap_write(anx78xx->map[I2C_IDX_TX_P2], SP_ANALOG_CTRL0_REG,
			   0x02);
	if (err)
		return err;

	/*
	 * Write DP TX output emphasis precise tune bits.
	 */
	err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P1],
				SP_DP_TX_LT_CTRL0_REG,
				dp_tx_output_precise_tune_bits,
				ARRAY_SIZE(dp_tx_output_precise_tune_bits));

	if (err)
		return err;

	return 0;
}

static int anx78xx_xtal_clk_sel(struct anx78xx *anx78xx)
{
	unsigned long rate = clk_get_rate(anx78xx->pdata.xtal) ?: ANX78XX_XTAL_HZ;
	unsigned int xtal = rate / 100000;
	unsigned int value, freq;
	int err;

	switch (xtal) {
	case 192:
		freq = SP_XTAL_FRQ_19M2;
		break;
	case 240:
		freq = SP_XTAL_FRQ_24M;
		break;
	case 250:
		freq = SP_XTAL_FRQ_25M;
		break;
	case 260:
		freq = SP_XTAL_FRQ_26M;
		break;
	case 270:
		freq = SP_XTAL_FRQ_27M;
		break;
	case 384:
		freq = SP_XTAL_FRQ_38M4;
		break;
	case 520:
		freq = SP_XTAL_FRQ_52M;
		break;
	default:
		return dev_err_probe(&anx78xx->client->dev, -EINVAL,
				     "No setting for a crystal of %lu Hz\n", rate);
	}

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P2], SP_ANALOG_DEBUG2_REG,
			   SP_ANALOG_DEBUG2_DEFAULT | freq |
			   SP_POWERON_TIME_1P5MS);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_DP_AUX_CH_CTRL3_REG,
			   xtal & SP_WAIT_COUNTER_7_0_MASK);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_DP_AUX_CH_CTRL4_REG,
			   ((xtal & 0xff00) >> 2) | (xtal / 10));
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0],
			   SP_I2C_GEN_10US_TIMER0_REG, xtal & 0xff);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0],
			   SP_I2C_GEN_10US_TIMER1_REG, (xtal & 0xff00) >> 8);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_AUX_MISC_CTRL_REG,
			   xtal / 10 - 1);
	if (err)
		return err;

	err = regmap_read(anx78xx->map[I2C_IDX_RX_P0],
			  SP_HDMI_US_TIMER_CTRL_REG,
			  &value);
	if (err)
		return err;

	return regmap_write(anx78xx->map[I2C_IDX_RX_P0],
			    SP_HDMI_US_TIMER_CTRL_REG,
			    (value & SP_MS_TIMER_MARGIN_10_8_MASK) |
			    ((((xtal / 10) >> 1) - 2) << 3));
}

static const struct reg_sequence otp_key_protect[] = {
	{ SP_OTP_KEY_PROTECT1_REG, SP_OTP_PSW1 },
	{ SP_OTP_KEY_PROTECT2_REG, SP_OTP_PSW2 },
	{ SP_OTP_KEY_PROTECT3_REG, SP_OTP_PSW3 },
};

static int anx78xx_tx_initialization(struct anx78xx *anx78xx)
{
	int err;

	/* Set terminal resistor to 50 ohm */
	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_DP_AUX_CH_CTRL2_REG,
			   0x30);
	if (err)
		return err;

	/* Enable aux double diff output */
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_AUX_CH_CTRL2_REG, 0x08);
	if (err)
		return err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P0],
				 SP_DP_HDCP_CTRL_REG, SP_AUTO_EN |
				 SP_AUTO_START);
	if (err)
		return err;

	err = regmap_multi_reg_write(anx78xx->map[I2C_IDX_TX_P0],
				     otp_key_protect,
				     ARRAY_SIZE(otp_key_protect));
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_HDCP_KEY_COMMAND_REG, SP_DISABLE_SYNC_HDCP);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P2], SP_VID_CTRL8_REG,
			   SP_VID_VRES_TH);
	if (err)
		return err;

	/*
	 * DP HDCP auto authentication wait timer (when downstream starts to
	 * auth, DP side will wait for this period then do auth automatically)
	 */
	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_HDCP_AUTO_TIMER_REG,
			   0x00);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_HDCP_CTRL_REG, SP_LINK_POLLING);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_LINK_DEBUG_CTRL_REG, SP_M_VID_DEBUG);
	if (err)
		return err;

	err = anx78xx_xtal_clk_sel(anx78xx);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_AUX_DEFER_CTRL_REG,
			   SP_DEFER_CTRL_EN | 0x0c);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_POLLING_CTRL_REG,
			       SP_AUTO_POLLING_DISABLE);
	if (err)
		return err;

	/*
	 * Short the link integrity check timer to speed up bstatus
	 * polling for HDCP CTS item 1A-07
	 */
	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0],
			   SP_HDCP_LINK_CHECK_TIMER_REG, 0x1d);
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_MISC_CTRL_REG, SP_EQ_TRAINING_LOOP);
	if (err)
		return err;

	/* Power down the main link by default */
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_ANALOG_POWER_DOWN_REG, SP_CH0_PD);
	if (err)
		return err;

	err = anx78xx_link_phy_initialization(anx78xx);
	if (err)
		return err;

	/* Gen m_clk with downspreading */
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_DP_M_CALCULATION_CTRL_REG, SP_M_GEN_CLK_SEL);
	if (err)
		return err;

	return 0;
}

static void anx78xx_poweroff(struct anx78xx *anx78xx)
{
	struct anx78xx_platform_data *pdata = &anx78xx->pdata;

	if (!anx78xx->powered)
		return;

	anx78xx->powered = false;

	gpiod_set_value_cansleep(pdata->gpiod_reset, 1);
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(pdata->gpiod_pd, 1);
	usleep_range(1000, 2000);

	clk_disable_unprepare(pdata->xtal);
	regulator_disable(pdata->dvdd10);
}

static int anx78xx_poweron(struct anx78xx *anx78xx)
{
	struct anx78xx_platform_data *pdata = &anx78xx->pdata;
	unsigned int value;
	int err;

	if (anx78xx->powered)
		return 0;

	err = regulator_enable(pdata->dvdd10);
	if (err)
		return err;

	err = clk_prepare_enable(pdata->xtal);
	if (err) {
		regulator_disable(pdata->dvdd10);
		return err;
	}
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(pdata->gpiod_reset, 1);
	usleep_range(1000, 2000);

	gpiod_set_value_cansleep(pdata->gpiod_pd, 0);
	usleep_range(3000, 4000);

	gpiod_set_value_cansleep(pdata->gpiod_reset, 0);

	anx78xx->powered = true;

	/* It takes some tens of milliseconds to answer */
	read_poll_timeout(regmap_read, err, !err, 1000, 200000, false,
			  anx78xx->map[I2C_IDX_TX_P2], SP_DEVICE_IDL_REG, &value);

	/* Power on registers module */
	if (!err)
		err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P2],
				       SP_POWERDOWN_CTRL_REG,
				       SP_HDCP_PD | SP_AUDIO_PD | SP_VIDEO_PD | SP_LINK_PD);
	if (!err)
		err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2],
					 SP_POWERDOWN_CTRL_REG,
					 SP_REGISTER_PD | SP_TOTAL_PD);
	if (err)
		anx78xx_poweroff(anx78xx);

	return err;
}

static int anx78xx_start(struct anx78xx *anx78xx)
{
	int err;

	/* The content is not protected: the HDCP blocks stay off */
	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2],
				 SP_POWERDOWN_CTRL_REG,
				 SP_VIDEO_PD | SP_LINK_PD);
	if (err)
		return err;

	/* The microcontroller of the chip has no part in this */
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P1], SP_OCM_CTRL3_REG,
			       SP_OCM_RST);
	if (err)
		return err;

	err = anx78xx_rx_initialization(anx78xx);
	if (err)
		return err;

	err = anx78xx_tx_initialization(anx78xx);
	if (err)
		return err;

	/*
	 * The hot plug detect of the sink comes over the Type-C port, if there
	 * is one: the transmitter takes it as high.
	 */
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0], SP_DP_DEBUG1_REG,
			       SP_FORCE_HPD);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0],
			   SP_DP_SYSTEM_CTRL_BASE + 3,
			   SP_HPD_FORCE | SP_HPD_CTRL | SP_STRM_VALID);
	if (err)
		return err;

	err = regmap_write(anx78xx->map[I2C_IDX_TX_P0], SP_DP_LANE0_LT_CTRL_REG, 0);
	if (err)
		return err;

	/* The sink takes this long to answer */
	msleep(200);

	return 0;
}

static u8 anx78xx_sink_bw(struct anx78xx *anx78xx)
{
	return min(anx78xx->max_bw,
		   anx78xx->sink ? anx78xx->dpcd[DP_MAX_LINK_RATE] : DP_LINK_BW_5_4);
}

static int anx78xx_max_clock(struct anx78xx *anx78xx)
{
	u8 bw = anx78xx_sink_bw(anx78xx);
	int clock = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(anx78xx_rates); i++) {
		if (anx78xx_rates[i].bw <= bw)
			clock = anx78xx_rates[i].max_clock;
	}

	return clock;
}

/* The lowest link rate for a picture: it is the easiest on the cable */
static u8 anx78xx_link_bw(int clock)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(anx78xx_rates) - 1; i++) {
		if (clock <= anx78xx_rates[i].max_clock)
			break;
	}

	return anx78xx_rates[i].bw;
}

static void anx78xx_reset_aux(struct anx78xx *anx78xx)
{
	anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P2], SP_RESET_CTRL2_REG,
			 SP_AUX_RST);
	anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2], SP_RESET_CTRL2_REG,
			   SP_AUX_RST);
}

static void anx78xx_forget_sink(struct anx78xx *anx78xx)
{
	anx78xx->sink = false;
	anx78xx->connected = false;
	anx78xx->tries = 0;
	anx78xx->max_bw = DP_LINK_BW_5_4;
	anx78xx->away = 0;
	drm_edid_free(anx78xx->drm_edid);
	anx78xx->drm_edid = NULL;
}

/*
 * Follow the sink: power, capabilities, and whether there is a screen behind
 * it. Returns when to look again, in ms, or zero.
 */
static unsigned int anx78xx_update_sink(struct anx78xx *anx78xx)
{
	struct device *dev = &anx78xx->client->dev;
	const bool hpd = READ_ONCE(anx78xx->hpd);
	int err;

	if (atomic_xchg(&anx78xx->hpd_lost, 0) || !hpd)
		anx78xx_forget_sink(anx78xx);

	if (!hpd && !anx78xx->enabled) {
		anx78xx_poweroff(anx78xx);
		return 0;
	}

	if (!anx78xx->powered) {
		err = anx78xx_poweron(anx78xx);
		if (!err)
			err = anx78xx_start(anx78xx);
		if (err) {
			dev_err(dev, "Failed to start: %d\n", err);
			anx78xx_poweroff(anx78xx);
			return 0;
		}
	}

	if (!hpd)
		return 0;

	if (atomic_xchg(&anx78xx->hpd_irq, 0) && anx78xx->sink) {
		u8 events;

		/* It has something to say: a new screen, or a poor link */
		if (!drm_dp_dpcd_read_byte(&anx78xx->aux,
					   DP_DEVICE_SERVICE_IRQ_VECTOR, &events) &&
		    events)
			drm_dp_dpcd_write_byte(&anx78xx->aux,
					       DP_DEVICE_SERVICE_IRQ_VECTOR, events);
		anx78xx->polls = 0;
		if (drm_dp_is_branch(anx78xx->dpcd))
			anx78xx->sink = false;
	}

	if (!anx78xx->sink) {
		err = drm_dp_dpcd_read_data(&anx78xx->aux, DP_DPCD_REV,
					    anx78xx->dpcd, sizeof(anx78xx->dpcd));
		if (err || !anx78xx->dpcd[DP_DPCD_REV]) {
			anx78xx_reset_aux(anx78xx);
			if (++anx78xx->tries == 20)
				dev_warn(dev, "The sink doesn't answer: %d\n", err);
			return anx78xx->tries < 20 ? 50 : 2000;
		}

		dev_dbg(dev, "Sink: DPCD %02x, link rate %02x, %u lanes\n",
			anx78xx->dpcd[DP_DPCD_REV],
			anx78xx->dpcd[DP_MAX_LINK_RATE],
			anx78xx->dpcd[DP_MAX_LANE_COUNT] & DP_MAX_LANE_COUNT_MASK);
		anx78xx->sink = true;
		anx78xx->tries = 0;
	}

	/* An adapter can be there with nothing plugged into it */
	if (!anx78xx->connected || !anx78xx->polls) {
		int count = drm_dp_is_branch(anx78xx->dpcd) ?
			    drm_dp_read_sink_count(&anx78xx->aux) : 1;

		if (count >= 0)
			anx78xx->connected = count;
		if (!anx78xx->connected) {
			drm_edid_free(anx78xx->drm_edid);
			anx78xx->drm_edid = NULL;
			return 1000;
		}
	}

	return 0;
}

static void anx78xx_mute(struct anx78xx *anx78xx)
{
	anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P2], SP_VID_CTRL1_REG,
			 SP_VIDEO_MUTE);
	anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P0], SP_DP_AUDIO_CTRL_REG,
			   SP_AUD_EN);
	anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P0], SP_PACKET_SEND_CTRL_REG,
			   SP_AUD_IF_EN);
	regmap_write(anx78xx->map[I2C_IDX_RX_P0], SP_HDMI_MUTE_CTRL_REG,
		     SP_AUD_MUTE | SP_VID_MUTE);
	anx78xx->audio = false;
	anx78xx->audio_seen = 0;
}

/* Returns -EAGAIN if the PLL of the link has to settle first */
static int anx78xx_dp_link_training(struct anx78xx *anx78xx)
{
	struct regmap *tx = anx78xx->map[I2C_IDX_TX_P0];
	const u8 bw = min(anx78xx_link_bw(anx78xx->clock), anx78xx_sink_bw(anx78xx));
	const bool enhanced = drm_dp_enhanced_frame_cap(anx78xx->dpcd);
	const bool spread = anx78xx->dpcd[DP_MAX_DOWNSPREAD] & DP_MAX_DOWNSPREAD_0_5;
	unsigned int value;
	u8 lanes;
	int err;

	anx78xx_mute(anx78xx);

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2], SP_VID_CTRL1_REG,
				 SP_VIDEO_EN);
	if (err)
		return err;

	err = regmap_read(tx, SP_DP_DEBUG1_REG, &value);
	if (err)
		return err;
	if (!(value & SP_DEBUG_PLL_LOCK)) {
		anx78xx_set_bits(tx, SP_DP_PLL_CTRL_REG, SP_PLL_RST);
		anx78xx_clear_bits(tx, SP_DP_PLL_CTRL_REG, SP_PLL_RST);
		return -EAGAIN;
	}

	/* The training starts from the lowest levels */
	err = regmap_write(tx, SP_DP_LANE0_LT_CTRL_REG, 0);
	if (err)
		return err;

	/* Clear channel x SERDES power down */
	err = anx78xx_clear_bits(tx, SP_DP_ANALOG_POWER_DOWN_REG, SP_CH0_PD);
	if (err)
		return err;

	/* Spread the clock if the sink can follow it: 4000 ppm */
	err = regmap_write(tx, SP_DP_DOWNSPREAD_CTRL1_REG, 0);
	if (!err && spread) {
		err = regmap_write(tx, SP_DP_DOWNSPREAD_CTRL1_REG,
				   SP_SSC_DEPTH_4000PPM);
		if (!err)
			err = regmap_write(tx, SP_DP_DOWNSPREAD_CTRL1_REG,
					   SP_SSC_EN | SP_SSC_DEPTH_4000PPM);
	}
	if (err)
		return err;

	err = drm_dp_dpcd_write_byte(&anx78xx->aux, DP_DOWNSPREAD_CTRL,
				     spread ? DP_SPREAD_AMP_0_5 : 0);
	if (err)
		return err;

	err = regmap_write(tx, SP_DP_MAIN_LINK_BW_SET_REG, bw);
	if (err)
		return err;

	err = regmap_update_bits(tx, SP_DP_SYSTEM_CTRL_BASE + 4, SP_ENHANCED_MODE,
				 enhanced ? SP_ENHANCED_MODE : 0);
	if (err)
		return err;

	/* The chip tells the sink of the rate and of its one lane */
	err = drm_dp_dpcd_read_byte(&anx78xx->aux, DP_LANE_COUNT_SET, &lanes);
	if (err)
		return err;
	lanes &= ~DP_LANE_COUNT_ENHANCED_FRAME_EN;
	if (enhanced)
		lanes |= DP_LANE_COUNT_ENHANCED_FRAME_EN;
	err = drm_dp_dpcd_write_byte(&anx78xx->aux, DP_LANE_COUNT_SET, lanes);
	if (err)
		return err;

	drm_dp_link_power_up(&anx78xx->aux, anx78xx->dpcd[DP_DPCD_REV]);

	/* Start training on the source */
	regmap_write(anx78xx->map[I2C_IDX_TX_P2], SP_DP_INT_STATUS1_REG,
		     SP_TRAINING_FINISH);

	return regmap_write(tx, SP_DP_LT_CTRL_REG, SP_LT_EN);
}

/* Symbol errors since the last call, zero if the sink doesn't count them */
static unsigned int anx78xx_link_errors(struct anx78xx *anx78xx)
{
	u8 errors[2];

	/* The first ones are from before */
	drm_dp_dpcd_read_data(&anx78xx->aux, ANX78XX_DPCD_ERRORS_LANE0,
			      errors, sizeof(errors));
	usleep_range(5000, 6000);
	if (drm_dp_dpcd_read_data(&anx78xx->aux, ANX78XX_DPCD_ERRORS_LANE0,
				  errors, sizeof(errors)) ||
	    !(errors[1] & BIT(7)))
		return 0;

	return (errors[1] & 0x7f) << 8 | errors[0];
}

/* Returns -EAGAIN while the chip is still at it */
static int anx78xx_check_training(struct anx78xx *anx78xx)
{
	struct device *dev = &anx78xx->client->dev;
	struct regmap *tx = anx78xx->map[I2C_IDX_TX_P0];
	const u8 wanted = min(anx78xx_link_bw(anx78xx->clock), anx78xx_sink_bw(anx78xx));
	unsigned int value, levels, bw, errors;
	u8 status;
	int err;

	err = regmap_read(anx78xx->map[I2C_IDX_TX_P2], SP_DP_INT_STATUS1_REG,
			  &value);
	if (err)
		return err;
	if (!(value & SP_TRAINING_FINISH))
		return time_after(jiffies, anx78xx->deadline) ? -ETIMEDOUT : -EAGAIN;
	regmap_write(anx78xx->map[I2C_IDX_TX_P2], SP_DP_INT_STATUS1_REG, value);

	err = regmap_read(tx, SP_DP_LT_CTRL_REG, &value);
	if (err)
		return err;
	if (value & SP_LT_ERROR_TYPE_MASK) {
		dev_dbg(dev, "Training error %u\n",
			(value & SP_LT_ERROR_TYPE_MASK) >> 4);
		return -EIO;
	}

	err = drm_dp_dpcd_read_byte(&anx78xx->aux, DP_LANE0_1_STATUS, &status);
	if (err)
		return err;
	if ((status & DP_CHANNEL_EQ_BITS) != DP_CHANNEL_EQ_BITS) {
		dev_dbg(dev, "Status of the lane: %02x\n", status);
		return -EIO;
	}

	err = regmap_read(tx, SP_DP_LANE0_LT_CTRL_REG, &levels);
	if (!err)
		err = regmap_read(tx, SP_DP_MAIN_LINK_BW_SET_REG, &bw);
	if (err)
		return err;

	/* With a few errors, some more pre-emphasis can do */
	errors = anx78xx_link_errors(anx78xx);
	if (errors && !(levels & SP_MAX_PRE_REACH)) {
		regmap_write(tx, SP_DP_LANE0_LT_CTRL_REG, levels + SP_PRE_EMP_LEVEL1);
		errors = anx78xx_link_errors(anx78xx);
		if (errors)
			regmap_write(tx, SP_DP_LANE0_LT_CTRL_REG, levels);
	}

	bw &= SP_LINK_BW_SET_MASK;
	dev_dbg(dev, "Link rate %02x, levels %02x, %u errors\n", bw, levels, errors);

	return bw != wanted || errors > ANX78XX_MAX_ERRORS ? -EIO : 0;
}

static void anx78xx_training_failed(struct anx78xx *anx78xx)
{
	struct device *dev = &anx78xx->client->dev;
	const u8 bw = min(anx78xx_link_bw(anx78xx->clock), anx78xx_sink_bw(anx78xx));
	unsigned int i;

	anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P2], SP_RESET_CTRL2_REG,
			 SP_SERDES_FIFO_RST);
	msleep(20);
	anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2], SP_RESET_CTRL2_REG,
			   SP_SERDES_FIFO_RST);

	anx78xx->link = ANX78XX_LINK_TRAIN;
	if (++anx78xx->failures != ANX78XX_TRAINING_TRIES)
		return;

	for (i = ARRAY_SIZE(anx78xx_rates); i--;) {
		if (anx78xx_rates[i].bw < bw)
			break;
	}
	if (i >= ARRAY_SIZE(anx78xx_rates)) {
		dev_warn(dev, "The link can't be trained\n");
		return;
	}

	/*
	 * This picture needs the rate that fails. Let the display have another
	 * look at the modes, now without those.
	 */
	dev_warn(dev, "No link at rate %02x, down to %02x\n", bw, anx78xx_rates[i].bw);
	anx78xx->max_bw = anx78xx_rates[i].bw;
	anx78xx->away = (jiffies + msecs_to_jiffies(ANX78XX_HPD_PULSE_MS)) ?: 1;
}

static bool anx78xx_input_present(struct anx78xx *anx78xx)
{
	unsigned int value;

	return !regmap_read(anx78xx->map[I2C_IDX_RX_P0], SP_SYSTEM_STATUS_REG,
			    &value) &&
	       (value & SP_TMDS_CLOCK_DET) && (value & SP_TMDS_DE_DET);
}

/* Clock of the HDMI input, as measured by the chip, in kHz */
static unsigned int anx78xx_input_clock(struct anx78xx *anx78xx)
{
	u8 count[2];

	if (regmap_bulk_read(anx78xx->map[I2C_IDX_RX_P0],
			     SP_PCLK_HIGHRES_CNT_BASE + 1, count, sizeof(count)))
		return 0;

	return ((count[1] << 8 | count[0]) *
		(clk_get_rate(anx78xx->pdata.xtal) ?: ANX78XX_XTAL_HZ) / 1000) >> 12;
}

/* The packet of the HDMI input doesn't go through on its own */
static int anx78xx_send_video_infoframe(struct anx78xx *anx78xx)
{
	const u8 header[] = { HDMI_INFOFRAME_TYPE_AVI, 2, HDMI_AVI_INFOFRAME_SIZE };
	int err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P0],
				 SP_PACKET_SEND_CTRL_REG, SP_AVI_IF_EN);
	if (err)
		return err;

	err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P2],
				SP_INFOFRAME_AVI_DB1_REG, header, sizeof(header));
	if (err)
		return err;

	/* The chip makes the checksum itself */
	err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P2],
				SP_INFOFRAME_AVI_DB1_REG + sizeof(header),
				anx78xx->avi, sizeof(anx78xx->avi));
	if (err)
		return err;

	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
			       SP_PACKET_SEND_CTRL_REG, SP_AVI_IF_UD);
	if (err)
		return err;

	return anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
				SP_PACKET_SEND_CTRL_REG, SP_AVI_IF_EN);
}

static int anx78xx_config_video(struct anx78xx *anx78xx)
{
	struct regmap *tx = anx78xx->map[I2C_IDX_TX_P2];
	static const u8 no_blue_screen[3];
	unsigned int depth;
	int err;

	err = anx78xx_clear_bits(tx, SP_VID_CTRL1_REG, SP_VIDEO_EN);
	if (err)
		return err;

	err = anx78xx_send_video_infoframe(anx78xx);
	if (err)
		return err;

	/* RGB in, RGB out, 8 bits per colour */
	err = anx78xx_clear_bits(tx, SP_VID_CTRL5_REG,
				 SP_RANGE_Y2R | SP_CSPACE_Y2R | SP_CSC_STD_SEL);
	if (err)
		return err;

	err = anx78xx_clear_bits(tx, SP_VID_CTRL6_REG,
				 SP_VIDEO_PROCESS_EN | SP_UP_SAMPLE);
	if (err)
		return err;

	err = regmap_update_bits(tx, SP_VID_CTRL2_REG,
				 SP_IN_BPC_MASK | SP_IN_COLOR_F_MASK,
				 SP_IN_BPC_8BIT << SP_IN_BPC_SHIFT);
	if (err)
		return err;

	/* How the pixels come out of the receiver */
	err = regmap_read(anx78xx->map[I2C_IDX_RX_P0], SP_VIDEO_STATUS_REG, &depth);
	if (err)
		return err;
	depth = (depth & SP_COLOR_DEPTH_MASK) >> SP_COLOR_DEPTH_SHIFT;
	err = regmap_write(tx, SP_BIT_CTRL_SPECIFIC_REG, SP_ENABLE_BIT_CTRL |
			   (depth == SP_COLOR_DEPTH_MODE_LEGACY ? 0 : 1) <<
				   SP_BIT_CTRL_SELECT_SHIFT);
	if (err)
		return err;

	err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P0],
				SP_HDCP_VID0_BLUE_SCREEN_REG, no_blue_screen,
				sizeof(no_blue_screen));
	if (err)
		return err;

	return anx78xx_set_bits(tx, SP_VID_CTRL1_REG, SP_VIDEO_EN);
}

static bool anx78xx_stream_steady(struct anx78xx *anx78xx)
{
	struct regmap *tx = anx78xx->map[I2C_IDX_TX_P0];
	unsigned int value;

	/* Set again right away if the clock still changes */
	anx78xx_take_events(tx, SP_DP_SYSTEM_CTRL_BASE + 2);
	if (regmap_read(tx, SP_DP_SYSTEM_CTRL_BASE + 2, &value) ||
	    (value & SP_CHA_STA))
		return false;

	anx78xx_take_events(tx, SP_DP_SYSTEM_CTRL_BASE + 3);
	return !regmap_read(tx, SP_DP_SYSTEM_CTRL_BASE + 3, &value) &&
	       (value & SP_STRM_VALID);
}

/* The sound comes with the picture, but takes its own way through the chip */
static int anx78xx_config_audio(struct anx78xx *anx78xx)
{
	struct regmap *rx = anx78xx->map[I2C_IDX_RX_P0];
	const u8 header[] = { HDMI_INFOFRAME_TYPE_AUDIO, 1, HDMI_AUDIO_INFOFRAME_SIZE };
	u8 status[SP_AUD_CH_STATUS_REG_NUM - 1], frame[HDMI_AUDIO_INFOFRAME_SIZE];
	unsigned int layout;
	int err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2],
				 SP_POWERDOWN_CTRL_REG, SP_AUDIO_PD);
	if (err)
		return err;

	/* The chip works out the ratio of the clocks from here */
	regmap_write(anx78xx->map[I2C_IDX_TX_P1], SP_AUD_INTERFACE_CTRL4_REG, 0x05);
	regmap_write(anx78xx->map[I2C_IDX_TX_P1], SP_AUD_INTERFACE_CTRL5_REG, 0x00);
	regmap_write(anx78xx->map[I2C_IDX_TX_P1], SP_AUD_INTERFACE_CTRL6_REG, 0x00);
	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P1],
				 SP_AUD_INTERFACE_CTRL0_REG,
				 SP_AUD_INTERFACE_DISABLE);
	if (err)
		return err;
	err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P1],
			       SP_AUD_INTERFACE_CTRL2_REG, SP_M_AUD_ADJUST_ST);
	if (err)
		return err;

	err = regmap_read(rx, SP_HDMI_STATUS_REG, &layout);
	if (err)
		return err;
	err = regmap_update_bits(anx78xx->map[I2C_IDX_TX_P2],
				 SP_AUD_CH_STATUS_BASE + 5,
				 SP_I2S_CHANNEL_NUM_MASK | SP_AUDIO_LAYOUT,
				 layout & SP_HDMI_AUD_LAYOUT ?
				 SP_I2S_CH_NUM_8 | SP_AUDIO_LAYOUT : 0);
	if (err)
		return err;

	err = regmap_bulk_read(rx, SP_AUD_SPDIF_CH_STATUS_BASE, status, sizeof(status));
	if (!err)
		err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P2],
					SP_AUD_CH_STATUS_BASE, status, sizeof(status));
	if (err)
		return err;

	err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P0],
				 SP_DP_AUDIO_CTRL_REG, SP_AUD_EN);
	if (!err)
		err = anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P0],
					 SP_PACKET_SEND_CTRL_REG, SP_AUD_IF_EN);
	if (!err)
		err = regmap_bulk_read(anx78xx->map[I2C_IDX_RX_P1],
				       SP_AUD_INFOFRAME_DATA_BASE, frame, sizeof(frame));
	if (!err)
		err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P2],
					SP_INFOFRAME_AUD_DB1_REG, header, sizeof(header));
	if (!err)
		err = regmap_bulk_write(anx78xx->map[I2C_IDX_TX_P2],
					SP_INFOFRAME_AUD_DB1_REG + sizeof(header),
					frame, sizeof(frame));
	if (!err)
		err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
				       SP_PACKET_SEND_CTRL_REG, SP_AUD_IF_UP);
	if (!err)
		err = anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
				       SP_PACKET_SEND_CTRL_REG, SP_AUD_IF_EN);
	if (err)
		return err;

	anx78xx_clear_bits(rx, SP_HDMI_MUTE_CTRL_REG, SP_AUD_MUTE);

	return anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
				SP_DP_AUDIO_CTRL_REG, SP_AUD_EN);
}

static void anx78xx_check_audio(struct anx78xx *anx78xx)
{
	struct regmap *rx = anx78xx->map[I2C_IDX_RX_P0];
	bool changed = anx78xx_take_events(rx, SP_INT_STATUS1_REG + 1) & SP_AUDIO_SAMPLE_CHG;
	bool packets = anx78xx_take_events(rx, SP_INT_STATUS1_REG + 4) & SP_AUDIO_RCV;
	bool clock = anx78xx_take_events(rx, SP_INT_STATUS6_REG) & SP_CTS_RCV;

	/* The sampling rate is in the packets: they have to settle again */
	if (changed) {
		anx78xx->audio = false;
		anx78xx->audio_seen = 0;
		return;
	}

	if (anx78xx->audio || !packets || !clock)
		return;

	if (++anx78xx->audio_seen < 3)
		return;

	if (anx78xx_config_audio(anx78xx))
		dev_warn(&anx78xx->client->dev, "No sound\n");
	anx78xx->audio = true;
}

/* False if the link has to be trained again */
static bool anx78xx_link_good(struct anx78xx *anx78xx)
{
	unsigned int value, tries;
	u8 status[3];

	if (regmap_read(anx78xx->map[I2C_IDX_TX_P0], SP_DP_DEBUG1_REG, &value) ||
	    !(value & SP_DEBUG_PLL_LOCK))
		return false;

	if (anx78xx->polls++ % ANX78XX_POLLS_PER_LINK_CHECK)
		return true;

	for (tries = 0; tries < 3; tries++) {
		if (!drm_dp_dpcd_read_data(&anx78xx->aux, DP_LANE0_1_STATUS,
					   status, sizeof(status)))
			return (status[0] & DP_CHANNEL_EQ_BITS) == DP_CHANNEL_EQ_BITS &&
			       (status[2] & DP_INTERLANE_ALIGN_DONE);
		anx78xx_reset_aux(anx78xx);
	}

	/* Some sinks are too busy at times. If it is gone, the port knows. */
	return true;
}

/* Returns when to look again, in ms, or zero */
static unsigned int anx78xx_update_link(struct anx78xx *anx78xx)
{
	int err;

	if (!anx78xx->enabled) {
		if (anx78xx->link != ANX78XX_LINK_OFF && anx78xx->powered) {
			anx78xx_mute(anx78xx);
			anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2],
					   SP_VID_CTRL1_REG, SP_VIDEO_EN);
			anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P2],
					 SP_POWERDOWN_CTRL_REG, SP_AUDIO_PD);
			/* Power down the main link */
			anx78xx_set_bits(anx78xx->map[I2C_IDX_TX_P0],
					 SP_DP_ANALOG_POWER_DOWN_REG, SP_CH0_PD);
			anx78xx_clear_hpd(anx78xx);
		}
		anx78xx->link = ANX78XX_LINK_OFF;
		return 0;
	}

	if (anx78xx->link == ANX78XX_LINK_OFF) {
		/* Have the receiver ready for the picture */
		anx78xx_set_hpd(anx78xx);
		anx78xx->link = ANX78XX_LINK_TRAIN;
		anx78xx->failures = 0;
	}

	if (!anx78xx->connected || anx78xx->away)
		return 0;

	switch (anx78xx->link) {
	case ANX78XX_LINK_OFF:
		break;

	case ANX78XX_LINK_TRAIN:
		/* Not much hope is left: every now and then is enough */
		if (anx78xx->failures > ANX78XX_TRAINING_TRIES &&
		    !anx78xx->polls++)
			return 2000;
		anx78xx->polls = 0;

		err = anx78xx_dp_link_training(anx78xx);
		if (err == -EAGAIN)
			return 20;
		if (err) {
			anx78xx_reset_aux(anx78xx);
			anx78xx_training_failed(anx78xx);
			return ANX78XX_POLL_MS;
		}
		anx78xx->link = ANX78XX_LINK_TRAINING;
		anx78xx->deadline = jiffies + msecs_to_jiffies(ANX78XX_TRAINING_MS);
		return 20;

	case ANX78XX_LINK_TRAINING:
		err = anx78xx_check_training(anx78xx);
		if (err == -EAGAIN)
			return 20;
		if (err) {
			anx78xx_training_failed(anx78xx);
			return 20;
		}
		anx78xx->link = ANX78XX_LINK_VIDEO;
		fallthrough;

	case ANX78XX_LINK_VIDEO:
		if (!anx78xx_input_present(anx78xx))
			break;
		if (anx78xx_config_video(anx78xx))
			break;
		anx78xx->link = ANX78XX_LINK_STREAM;
		return 20;

	case ANX78XX_LINK_STREAM:
		if (!anx78xx_stream_steady(anx78xx)) {
			if (!anx78xx_input_present(anx78xx))
				anx78xx->link = ANX78XX_LINK_VIDEO;
			break;
		}
		anx78xx_take_events(anx78xx->map[I2C_IDX_RX_P0], SP_INT_STATUS1_REG);
		anx78xx_clear_bits(anx78xx->map[I2C_IDX_RX_P0],
				   SP_HDMI_MUTE_CTRL_REG, SP_VID_MUTE);
		anx78xx_clear_bits(anx78xx->map[I2C_IDX_TX_P2],
				   SP_VID_CTRL1_REG, SP_VIDEO_MUTE);
		anx78xx->link = ANX78XX_LINK_ON;
		anx78xx->failures = 0;
		anx78xx->polls = 1;
		dev_dbg(&anx78xx->client->dev, "On: %u kHz\n",
			anx78xx_input_clock(anx78xx));
		break;

	case ANX78XX_LINK_ON:
		if (!anx78xx_link_good(anx78xx)) {
			dev_dbg(&anx78xx->client->dev, "The link is lost\n");
			anx78xx->link = ANX78XX_LINK_TRAIN;
			anx78xx->polls = 0;
			return 20;
		}
		if ((anx78xx_take_events(anx78xx->map[I2C_IDX_RX_P0],
					 SP_INT_STATUS1_REG) &
		     (SP_CKDT_CHG | SP_SCDT_CHG)) ||
		    !anx78xx_input_present(anx78xx)) {
			dev_dbg(&anx78xx->client->dev, "The input has changed\n");
			anx78xx_mute(anx78xx);
			anx78xx->link = ANX78XX_LINK_VIDEO;
			break;
		}
		anx78xx_check_audio(anx78xx);
		break;
	}

	return ANX78XX_POLL_MS;
}

static void anx78xx_kick(struct anx78xx *anx78xx)
{
	mod_delayed_work(anx78xx->wq, &anx78xx->work, 0);
}

static void anx78xx_work(struct work_struct *work)
{
	struct anx78xx *anx78xx = container_of(to_delayed_work(work),
					       struct anx78xx, work);
	unsigned int sink, link, delay;
	bool connected, notify;

	mutex_lock(&anx78xx->lock);

	if (!anx78xx->attached) {
		mutex_unlock(&anx78xx->lock);
		return;
	}

	sink = anx78xx_update_sink(anx78xx);

	if (anx78xx->away && time_after_eq(jiffies, anx78xx->away)) {
		anx78xx->away = 0;
		anx78xx->failures = 0;
	}

	link = anx78xx->powered ? anx78xx_update_link(anx78xx) : 0;

	connected = anx78xx->connected && !anx78xx->away;
	notify = connected != anx78xx->notified;
	anx78xx->notified = connected;

	delay = sink && link ? min(sink, link) : sink ?: link;
	if (anx78xx->away)
		delay = ANX78XX_HPD_PULSE_MS + 10;
	if (delay)
		queue_delayed_work(anx78xx->wq, &anx78xx->work,
				   msecs_to_jiffies(delay));

	mutex_unlock(&anx78xx->lock);

	if (notify)
		drm_bridge_hpd_notify(&anx78xx->bridge, connected ?
				      connector_status_connected :
				      connector_status_disconnected);
}

static void anx78xx_set_port_hpd(struct anx78xx *anx78xx, bool hpd)
{
	if (!hpd)
		atomic_set(&anx78xx->hpd_lost, 1);
	WRITE_ONCE(anx78xx->hpd, hpd);
	anx78xx_kick(anx78xx);
}

static int anx78xx_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct anx78xx *anx78xx = typec_mux_get_drvdata(mux);
	const struct typec_displayport_data *dp = state->data;

	if (state->mode < TYPEC_STATE_MODAL || !dp) {
		if (READ_ONCE(anx78xx->hpd))
			anx78xx_set_port_hpd(anx78xx, false);
		return 0;
	}

	if (dp->status & DP_STATUS_IRQ_HPD)
		atomic_set(&anx78xx->hpd_irq, 1);
	anx78xx_set_port_hpd(anx78xx, dp->status & DP_STATUS_HPD_STATE);

	return 0;
}

static irqreturn_t anx78xx_hpd_threaded_handler(int irq, void *data)
{
	struct anx78xx *anx78xx = data;

	anx78xx_set_port_hpd(anx78xx,
			     gpiod_get_value_cansleep(anx78xx->pdata.gpiod_hpd) > 0);

	return IRQ_HANDLED;
}

static int anx78xx_bridge_attach(struct drm_bridge *bridge,
				 struct drm_encoder *encoder,
				 enum drm_bridge_attach_flags flags)
{
	struct anx78xx *anx78xx = bridge_to_anx78xx(bridge);
	int err;

	if (!(flags & DRM_BRIDGE_ATTACH_NO_CONNECTOR))
		return -EINVAL;

	/* Register aux channel */
	anx78xx->aux.name = "DP-AUX";
	anx78xx->aux.dev = &anx78xx->client->dev;
	anx78xx->aux.drm_dev = bridge->dev;
	anx78xx->aux.transfer = anx78xx_aux_transfer;

	err = drm_dp_aux_register(&anx78xx->aux);
	if (err < 0) {
		DRM_ERROR("Failed to register aux channel: %d\n", err);
		return err;
	}

	mutex_lock(&anx78xx->lock);
	anx78xx->attached = anx78xx->chipid;
	mutex_unlock(&anx78xx->lock);

	/* The sink may be there already */
	anx78xx_kick(anx78xx);

	return 0;
}

static void anx78xx_bridge_detach(struct drm_bridge *bridge)
{
	struct anx78xx *anx78xx = bridge_to_anx78xx(bridge);

	mutex_lock(&anx78xx->lock);
	anx78xx->attached = false;
	anx78xx->notified = false;
	mutex_unlock(&anx78xx->lock);
	cancel_delayed_work_sync(&anx78xx->work);

	mutex_lock(&anx78xx->lock);
	anx78xx->link = ANX78XX_LINK_OFF;
	anx78xx->enabled = false;
	anx78xx_forget_sink(anx78xx);
	anx78xx_poweroff(anx78xx);
	mutex_unlock(&anx78xx->lock);

	drm_dp_aux_unregister(&anx78xx->aux);
}

static enum drm_connector_status
anx78xx_bridge_detect(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct anx78xx *anx78xx = bridge_to_anx78xx(bridge);
	bool connected;

	mutex_lock(&anx78xx->lock);
	connected = anx78xx->connected && !anx78xx->away;
	mutex_unlock(&anx78xx->lock);

	return connected ? connector_status_connected : connector_status_disconnected;
}

static const struct drm_edid *
anx78xx_bridge_edid_read(struct drm_bridge *bridge, struct drm_connector *connector)
{
	struct anx78xx *anx78xx = bridge_to_anx78xx(bridge);
	const struct drm_edid *drm_edid;

	mutex_lock(&anx78xx->lock);
	/* The training has the AUX channel for itself */
	if (!anx78xx->drm_edid && anx78xx->connected && anx78xx->powered &&
	    anx78xx->link != ANX78XX_LINK_TRAINING)
		anx78xx->drm_edid = drm_edid_read_ddc(connector, &anx78xx->aux.ddc);
	drm_edid = drm_edid_dup(anx78xx->drm_edid);
	mutex_unlock(&anx78xx->lock);

	return drm_edid;
}

static enum drm_mode_status
anx78xx_bridge_mode_valid(struct drm_bridge *bridge,
			  const struct drm_display_info *info,
			  const struct drm_display_mode *mode)
{
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		return MODE_NO_INTERLACE;

	/* There is one lane */
	if (mode->clock > anx78xx_max_clock(bridge_to_anx78xx(bridge)))
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static void anx78xx_bridge_disable(struct drm_bridge *bridge,
				   struct drm_atomic_commit *commit)
{
	struct anx78xx *anx78xx = bridge_to_anx78xx(bridge);

	mutex_lock(&anx78xx->lock);
	anx78xx->enabled = false;
	/* The picture is about to go: don't show what comes in its place */
	if (anx78xx->powered)
		anx78xx_mute(anx78xx);
	mutex_unlock(&anx78xx->lock);

	anx78xx_kick(anx78xx);
}

static void anx78xx_bridge_enable(struct drm_bridge *bridge,
				  struct drm_atomic_commit *commit)
{
	struct anx78xx *anx78xx = bridge_to_anx78xx(bridge);
	u8 frame[HDMI_INFOFRAME_SIZE(AVI)] = {};
	struct drm_connector_state *conn_state;
	struct drm_connector *connector;
	struct drm_crtc_state *crtc_state;

	connector = drm_atomic_get_new_connector_for_encoder(commit, bridge->encoder);
	if (WARN_ON(!connector))
		return;

	conn_state = drm_atomic_get_new_connector_state(commit, connector);
	if (WARN_ON(!conn_state))
		return;

	crtc_state = drm_atomic_get_new_crtc_state(commit, conn_state->crtc);
	if (WARN_ON(!crtc_state))
		return;

	/* The packet that the picture comes with */
	if (conn_state->hdmi.infoframes.avi.set)
		hdmi_avi_infoframe_pack_only(&conn_state->hdmi.infoframes.avi.data.avi,
					     frame, sizeof(frame));

	mutex_lock(&anx78xx->lock);
	memcpy(anx78xx->avi, frame + HDMI_INFOFRAME_HEADER_SIZE, sizeof(anx78xx->avi));
	anx78xx->clock = crtc_state->adjusted_mode.clock;
	anx78xx->enabled = true;
	mutex_unlock(&anx78xx->lock);

	anx78xx_kick(anx78xx);
}

static int anx78xx_status_show(struct seq_file *s, void *unused)
{
	struct anx78xx *anx78xx = s->private;
	unsigned int value;

	mutex_lock(&anx78xx->lock);

	seq_printf(s, "chip: %04x, %s\n", anx78xx->chipid,
		   anx78xx->powered ? "powered" : "off");
	seq_printf(s, "port: %s, sink: %s, screen: %s\n",
		   anx78xx->hpd ? "plugged" : "empty",
		   anx78xx->sink ? "answers" : "none",
		   anx78xx->connected ? "yes" : "no");
	seq_printf(s, "link: %s, %u failures, up to %02x\n",
		   anx78xx_link_names[anx78xx->link], anx78xx->failures,
		   anx78xx_sink_bw(anx78xx));
	seq_printf(s, "picture: %s, %d kHz, sound: %s\n",
		   anx78xx->enabled ? "yes" : "no", anx78xx->clock,
		   anx78xx->audio ? "yes" : "no");

	if (anx78xx->powered) {
		if (!regmap_read(anx78xx->map[I2C_IDX_RX_P0], SP_SYSTEM_STATUS_REG,
				 &value))
			seq_printf(s, "input: clock %s, data %s, %u kHz\n",
				   value & SP_TMDS_CLOCK_DET ? "yes" : "no",
				   value & SP_TMDS_DE_DET ? "yes" : "no",
				   anx78xx_input_clock(anx78xx));
		if (!regmap_read(anx78xx->map[I2C_IDX_TX_P0], SP_DP_DEBUG1_REG, &value))
			seq_printf(s, "PLL: %s\n",
				   value & SP_DEBUG_PLL_LOCK ? "locked" : "not locked");
	}

	mutex_unlock(&anx78xx->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(anx78xx_status);

static void anx78xx_bridge_debugfs_init(struct drm_bridge *bridge, struct dentry *root)
{
	debugfs_create_file("anx78xx", 0444, root, bridge_to_anx78xx(bridge),
			    &anx78xx_status_fops);
}

static const struct drm_bridge_funcs anx78xx_bridge_funcs = {
	.atomic_create_state = drm_atomic_helper_bridge_create_state,
	.atomic_destroy_state = drm_atomic_helper_bridge_destroy_state,
	.atomic_duplicate_state = drm_atomic_helper_bridge_duplicate_state,
	.attach = anx78xx_bridge_attach,
	.detach = anx78xx_bridge_detach,
	.detect = anx78xx_bridge_detect,
	.edid_read = anx78xx_bridge_edid_read,
	.mode_valid = anx78xx_bridge_mode_valid,
	.atomic_disable = anx78xx_bridge_disable,
	.atomic_enable = anx78xx_bridge_enable,
	.debugfs_init = anx78xx_bridge_debugfs_init,
};

static int anx78xx_init_pdata(struct anx78xx *anx78xx)
{
	struct anx78xx_platform_data *pdata = &anx78xx->pdata;
	struct device *dev = &anx78xx->client->dev;

	/* 1.0V digital core power regulator  */
	pdata->dvdd10 = devm_regulator_get(dev, "dvdd10");
	if (IS_ERR(pdata->dvdd10))
		return dev_err_probe(dev, PTR_ERR(pdata->dvdd10),
				     "DVDD10 regulator not found\n");

	/* In place of a crystal of its own */
	pdata->xtal = devm_clk_get_optional(dev, "xtal");
	if (IS_ERR(pdata->xtal))
		return dev_err_probe(dev, PTR_ERR(pdata->xtal),
				     "Failed to get the clock\n");

	/* GPIO for HPD, when it doesn't come from a Type-C port */
	pdata->gpiod_hpd = devm_gpiod_get_optional(dev, "hpd", GPIOD_IN);
	if (IS_ERR(pdata->gpiod_hpd))
		return PTR_ERR(pdata->gpiod_hpd);

	/* GPIO for chip power down */
	pdata->gpiod_pd = devm_gpiod_get(dev, "pd", GPIOD_OUT_HIGH);
	if (IS_ERR(pdata->gpiod_pd))
		return PTR_ERR(pdata->gpiod_pd);

	/* GPIO for chip reset */
	pdata->gpiod_reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);

	return PTR_ERR_OR_ZERO(pdata->gpiod_reset);
}

static void unregister_i2c_dummy_clients(void *data)
{
	struct anx78xx *anx78xx = data;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(anx78xx->i2c_dummy); i++)
		i2c_unregister_device(anx78xx->i2c_dummy[i]);
}

static const struct regmap_config anx78xx_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
};

/* Map slave addresses of ANX7814, one of which is that of the device */
static int anx78xx_init_maps(struct anx78xx *anx78xx)
{
	struct device *dev = &anx78xx->client->dev;
	const u8 *addresses = device_get_match_data(dev);
	unsigned int i;
	int err;

	err = devm_add_action(dev, unregister_i2c_dummy_clients, anx78xx);
	if (err)
		return err;

	for (i = 0; i < I2C_NUM_ADDRESSES; i++) {
		struct i2c_client *client = anx78xx->client;
		const u16 address = addresses[i] >> 1;

		if (address != client->addr) {
			client = i2c_new_dummy_device(client->adapter, address);
			if (IS_ERR(client))
				return dev_err_probe(dev, PTR_ERR(client),
						     "Failed to reserve I2C address %02x\n",
						     address);
			anx78xx->i2c_dummy[i] = client;
		}

		anx78xx->map[i] = devm_regmap_init_i2c(client, &anx78xx_regmap_config);
		if (IS_ERR(anx78xx->map[i]))
			return PTR_ERR(anx78xx->map[i]);
	}

	return 0;
}

static const u16 anx78xx_chipid_list[] = {
	0x7808,
	0x7812,
	0x7814,
	0x7816,
	0x7818,
};

/* Look for supported chip ID */
static int anx78xx_identify(struct anx78xx *anx78xx)
{
	struct device *dev = &anx78xx->client->dev;
	unsigned int i, version;
	u8 id[2];
	int err;

	err = anx78xx_poweron(anx78xx);
	if (err)
		return err;

	err = regmap_bulk_read(anx78xx->map[I2C_IDX_TX_P2], SP_DEVICE_IDL_REG,
			       id, sizeof(id));
	if (!err)
		err = regmap_read(anx78xx->map[I2C_IDX_TX_P2],
				  SP_DEVICE_VERSION_REG, &version);
	anx78xx_poweroff(anx78xx);
	if (err)
		return err;

	for (i = 0; i < ARRAY_SIZE(anx78xx_chipid_list); i++) {
		if ((id[0] | id[1] << 8) == anx78xx_chipid_list[i]) {
			anx78xx->chipid = anx78xx_chipid_list[i];
			dev_info(dev, "Found ANX%x (ver. %u) SlimPort Transmitter\n",
				 anx78xx->chipid, version);
			return 0;
		}
	}

	dev_err(dev, "ANX%02x%02x (ver. %u) not supported by this driver\n",
		id[1], id[0], version);

	return -ENODEV;
}

static void anx78xx_destroy_wq(void *data)
{
	destroy_workqueue(data);
}

static void anx78xx_unregister_mux(void *data)
{
	typec_mux_unregister(data);
}

static int anx78xx_i2c_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct anx78xx *anx78xx;
	int err;

	anx78xx = devm_drm_bridge_alloc(dev, struct anx78xx, bridge,
					&anx78xx_bridge_funcs);
	if (IS_ERR(anx78xx))
		return PTR_ERR(anx78xx);

	mutex_init(&anx78xx->lock);
	INIT_DELAYED_WORK(&anx78xx->work, anx78xx_work);
	anx78xx->max_bw = DP_LINK_BW_5_4;
	anx78xx->client = client;
	i2c_set_clientdata(client, anx78xx);

	err = anx78xx_init_pdata(anx78xx);
	if (err)
		return err;

	err = anx78xx_init_maps(anx78xx);
	if (err)
		return err;

	/*
	 * The rest of the display waits for this bridge. It must not go
	 * without because of a chip that doesn't answer: that one only never
	 * has a sink.
	 */
	err = anx78xx_identify(anx78xx);
	if (err)
		dev_err(dev, "No external display: %d\n", err);

	anx78xx->wq = alloc_ordered_workqueue("anx78xx", WQ_FREEZABLE);
	if (!anx78xx->wq)
		return -ENOMEM;
	err = devm_add_action_or_reset(dev, anx78xx_destroy_wq, anx78xx->wq);
	if (err)
		return err;

	if (anx78xx->pdata.gpiod_hpd) {
		err = devm_request_threaded_irq(dev, gpiod_to_irq(anx78xx->pdata.gpiod_hpd),
						NULL, anx78xx_hpd_threaded_handler,
						IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"anx78xx-hpd", anx78xx);
		if (err)
			return dev_err_probe(dev, err, "Failed to request the HPD IRQ\n");
		anx78xx->hpd = gpiod_get_value_cansleep(anx78xx->pdata.gpiod_hpd) > 0;
	}

	if (device_property_present(dev, "mode-switch")) {
		const struct typec_mux_desc desc = {
			.fwnode = dev_fwnode(dev),
			.set = anx78xx_mux_set,
			.drvdata = anx78xx,
		};

		anx78xx->mux = typec_mux_register(dev, &desc);
		if (IS_ERR(anx78xx->mux))
			return dev_err_probe(dev, PTR_ERR(anx78xx->mux),
					     "Failed to register the Type-C mux\n");
		err = devm_add_action_or_reset(dev, anx78xx_unregister_mux, anx78xx->mux);
		if (err)
			return err;
	}

	anx78xx->bridge.of_node = dev->of_node;
	anx78xx->bridge.ops = DRM_BRIDGE_OP_DETECT | DRM_BRIDGE_OP_EDID |
			      DRM_BRIDGE_OP_HPD;
	/* It takes HDMI: that is what the source has to send */
	anx78xx->bridge.type = DRM_MODE_CONNECTOR_HDMIA;
	drm_bridge_add(&anx78xx->bridge);

	return 0;
}

static void anx78xx_i2c_remove(struct i2c_client *client)
{
	struct anx78xx *anx78xx = i2c_get_clientdata(client);

	drm_bridge_remove(&anx78xx->bridge);
	cancel_delayed_work_sync(&anx78xx->work);
	anx78xx_poweroff(anx78xx);
	drm_edid_free(anx78xx->drm_edid);
}

static const struct of_device_id anx78xx_match_table[] = {
	{ .compatible = "analogix,anx7808", .data = anx7808_i2c_addresses },
	{ .compatible = "analogix,anx7812", .data = anx781x_i2c_addresses },
	{ .compatible = "analogix,anx7814", .data = anx781x_i2c_addresses },
	{ .compatible = "analogix,anx7816", .data = anx781x_i2c_addresses },
	{ .compatible = "analogix,anx7818", .data = anx781x_i2c_addresses },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(of, anx78xx_match_table);

static struct i2c_driver anx78xx_driver = {
	.driver = {
		   .name = "anx7814",
		   .of_match_table = anx78xx_match_table,
		  },
	.probe = anx78xx_i2c_probe,
	.remove = anx78xx_i2c_remove,
};
module_i2c_driver(anx78xx_driver);

MODULE_DESCRIPTION("ANX78xx SlimPort Transmitter driver");
MODULE_AUTHOR("Enric Balletbo i Serra <enric.balletbo@collabora.com>");
MODULE_LICENSE("GPL v2");
