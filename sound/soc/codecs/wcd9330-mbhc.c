// SPDX-License-Identifier: GPL-2.0-only
/*
 * Headset detection of the WCD9330 (MBHC): tells headphones from a headset
 * with a microphone, and reads the buttons of the headset.
 *
 * The register sequences and the values are those of the 3.10 kernel,
 * sound/soc/codecs/wcd9xxx-mbhc.c and sound/soc/msm/msm8994.c:
 * Copyright (c) 2012-2015, The Linux Foundation. All rights reserved.
 *
 * A converter reads the voltage of the microphone contact, with a long
 * measurement (DCE) or a short one (STA). To tell what is plugged in, a small
 * current goes into the contact: headphones have it on ground, a microphone
 * takes it to some hundred millivolts, a contact with nothing on it to the
 * top. Once a headset is in, the converter runs by itself from the oscillator
 * of the codec: it interrupts when a button pulls the contact down, and when
 * the button is released.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/log2.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include "wcd9330.h"
#include "wcd9330-mbhc.h"

/* Bits of the first interrupt register */
#define MBHC_IRQ_RELEASE		BIT(4)
#define MBHC_IRQ_PRESS			BIT(5)
#define MBHC_IRQ_JACK			BIT(TOMTOM_IRQ_MBHC_JACK_SWITCH % 8)

/* Settings of the converter and the times they give, at 9.6 MHz */
#define MBHC_N_READY			68
#define MBHC_N_POLL			3
#define MBHC_N_BOUNCE			23
#define MBHC_N_CIC			47
#define MBHC_N_STA			4
#define MBHC_N_MEAS			3
#define MBHC_N_AVG			4
#define MBHC_GAIN			9
#define MBHC_SCALE			11
#define MBHC_SCALE_CURRENT		9
#define MBHC_T_READY_US			1780
#define MBHC_T_DCE_US			10030
#define MBHC_T_STA_US			320
#define MBHC_T_BIAS_MS			50

/* Input of the converter: the microphone contact, or the bias itself */
#define MBHC_MUX_ON			0x80
#define MBHC_MUX_BIAS			0x02
#define MBHC_MUX_MIC			0x04

/* The headset supply when the bias is off and the headphones play */
#define MBHC_VDDIO_MV			1800

/* Detection: every 100 ms, for 5 s after something was plugged in */
#define MBHC_READINGS			4
#define MBHC_RETRY_MS			100
#define MBHC_DETECT_MS			5000
/* Something is in, whatever it is: take it for headphones after this many */
#define MBHC_ATTEMPTS			5

/* Buttons: a short press is told from a plug on its way out when it ends */
#define MBHC_LONG_PRESS_MS		400
#define MBHC_RELEASE_CHECK_MS		25
#define MBHC_RELEASE_SETTLE_MS		50
#define MBHC_STATUS_HELD		0x0c

/* How mbhc_measure() runs */
#define MBHC_WITH_BIAS			BIT(0)
#define MBHC_SEE_RELEASE		BIT(1)

struct mbhc_range {
	int no_mic, high;
	int invalid_low, invalid_high;
};

/* Voltages of the contact, in mV, with the current and with the bias */
static const struct mbhc_range mbhc_with_current = { 5, 500, 160, 265 };
static const struct mbhc_range mbhc_with_bias = { 30, 2400, 20, 80 };

static const struct {
	int low, high;
} mbhc_buttons[] = {
	{ -50, 90 }, { 130, 220 }, { 235, 335 }, { 375, 655 },
};

/* The contact is above this with no button pressed */
#define MBHC_BUTTONS_TOP_MV		690
#define MBHC_DELTA_STA_MV		100
#define MBHC_DELTA_DCE_MV		50

#define MBHC_BUTTON_MASK		(SND_JACK_BTN_0 | SND_JACK_BTN_1 | \
					 SND_JACK_BTN_2 | SND_JACK_BTN_3)

static void mbhc_set(struct wcd9330_mbhc *m, unsigned int reg,
		     unsigned int mask, unsigned int val)
{
	regmap_update_bits(m->regmap, reg, mask, val);
}

static unsigned int mbhc_get(struct wcd9330_mbhc *m, unsigned int reg)
{
	unsigned int val = 0;

	regmap_read(m->regmap, reg, &val);
	return val;
}

static s16 mbhc_result(struct wcd9330_mbhc *m, bool dce)
{
	unsigned int lsb = dce ? TOMTOM_A_CDC_MBHC_B4_STATUS :
				 TOMTOM_A_CDC_MBHC_B2_STATUS;

	return mbhc_get(m, lsb + 1) << 8 | mbhc_get(m, lsb);
}

static void mbhc_mask_irqs(struct wcd9330_mbhc *m, unsigned int masked)
{
	m->irqs = (MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE) & ~masked;
	mbhc_set(m, TOMTOM_A_INTR_MASK0, MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE,
		 masked);
}

static bool mbhc_removed(struct wcd9330_mbhc *m)
{
	/*
	 * 3.10 tomtom_mbhc_ins_rem_status: bit 4. The generic code has bit 2,
	 * which isn't for this codec.
	 */
	return !(mbhc_get(m, TOMTOM_A_MBHC_INSERT_DET_STATUS) & BIT(4));
}

/* Watch for something to be plugged in, or to be removed */
static void mbhc_watch_jack(struct wcd9330_mbhc *m, bool insertion)
{
	mbhc_set(m, TOMTOM_A_MBHC_INSERT_DETECT, 0x01, 0x00);
	regmap_write(m->regmap, TOMTOM_A_MBHC_INSERT_DETECT,
		     (m->insert_inverted ? 0x6c : 0x68) | insertion << 1);
	mbhc_set(m, TOMTOM_A_MBHC_INSERT_DETECT, 0x01, 0x01);
}

/* With nothing in, the bias and the right channel are held to ground */
static void mbhc_ground(struct wcd9330_mbhc *m, bool on)
{
	mbhc_set(m, TOMTOM_A_MICB_2_CTL, 0x01, on);
	mbhc_set(m, TOMTOM_A_MBHC_HPH, 0x01, on);
}

/* One measurement of the contact, in the units of the converter */
static s16 mbhc_measure(struct wcd9330_mbhc *m, bool dce, unsigned int how)
{
	unsigned int start = dce ? 0x04 : 0x02;
	unsigned int irqs = m->irqs;
	bool bias = false;
	s16 result;

	/* Its end raises the same interrupt as a button */
	mbhc_mask_irqs(m, ~(irqs & ~MBHC_IRQ_PRESS) &
			  (MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE));
	if (!(how & MBHC_SEE_RELEASE))
		mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x02, 0x00);

	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x02, 0x00);
	if (how & MBHC_WITH_BIAS)
		regmap_update_bits_check(m->regmap, TOMTOM_A_CDC_MBHC_B1_CTL,
					 0x04, 0x04, &bias);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x08);
	regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_EN_CTL, start);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x00);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x02, 0x02);
	usleep_range(MBHC_T_READY_US, MBHC_T_READY_US + 50);
	regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_EN_CTL, start);
	if (dce)
		usleep_range(MBHC_T_DCE_US, MBHC_T_DCE_US + 50);
	else
		usleep_range(MBHC_T_STA_US, MBHC_T_STA_US + 50);
	result = mbhc_result(m, dce);
	if (!dce) {
		mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x08);
		regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_EN_CTL, 0x00);
	}

	if (bias)
		mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x04, 0x00);
	if (!(how & MBHC_SEE_RELEASE))
		mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x02, 0x02);
	regmap_write(m->regmap, TOMTOM_A_INTR_CLEAR0, MBHC_IRQ_PRESS);
	mbhc_mask_irqs(m, ~irqs & (MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE));
	return result;
}

/* What the converter reads with the contact on ground. It drifts. */
static void mbhc_measure_zero(struct wcd9330_mbhc *m, s16 *sta, s16 *dce,
			      unsigned int how)
{
	unsigned int ctl = mbhc_get(m, TOMTOM_A_MICB_2_CTL);
	unsigned int source = mbhc_get(m, TOMTOM_A_MICB_2_MBHC);
	bool connected = false;
	s16 value;

	mbhc_set(m, TOMTOM_A_MICB_2_CTL, 0x81, 0x01);
	mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x80, 0x00);
	regmap_update_bits_check(m->regmap, TOMTOM_A_MAD_ANA_CTRL, 0x10, 0x00,
				 &connected);
	usleep_range(1000, 2000);
	if (sta) {
		value = mbhc_measure(m, false, how | MBHC_WITH_BIAS);
		if (value)
			*sta = value;
	}
	value = mbhc_measure(m, true, how | MBHC_WITH_BIAS);
	if (value)
		*dce = value;

	if (connected)
		mbhc_set(m, TOMTOM_A_MAD_ANA_CTRL, 0x10, 0x10);
	regmap_write(m->regmap, TOMTOM_A_MICB_2_MBHC, source);
	/* A recording may have ended meanwhile: the bias is as it wants it */
	mbhc_set(m, TOMTOM_A_MICB_2_CTL, 0x81, m->bias_on << 7 | (ctl & 0x01));
}

/* From a reading to mV, for a source that reads "top" at top_mv */
static int mbhc_to_mv(s16 value, s16 zero, s16 top, int top_mv)
{
	return top == zero ? 0 : (value - zero) * top_mv / (top - zero);
}

/* The voltages scale with the supply of the headset */
static int mbhc_supply_steps(int mv)
{
	return DIV_ROUND_UP(mv * 44, 2875);
}

static int mbhc_scale(struct wcd9330_mbhc *m, int mv)
{
	if (!m->vddio)
		return mv;
	return mv * mbhc_supply_steps(MBHC_VDDIO_MV) /
	       mbhc_supply_steps(m->bias_mv);
}

/* From mV with the bias on to a reading, for a threshold */
static s16 mbhc_threshold(struct wcd9330_mbhc *m, bool dce, int mv)
{
	s16 zero = dce ? m->dce_zero : m->sta_zero;
	s16 top = dce ? m->dce_bias : m->sta_bias;

	return zero + (top - zero) * mbhc_scale(m, mv) / m->bias_mv;
}

static void mbhc_write_threshold(struct wcd9330_mbhc *m, unsigned int reg,
				 u16 value)
{
	regmap_write(m->regmap, reg, value & 0xff);
	regmap_write(m->regmap, reg + 1, value >> 8);
}

/* The button ends when the contact is above this */
static void mbhc_set_release(struct wcd9330_mbhc *m, int sta_mv, int dce_mv)
{
	mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B3_CTL,
			     mbhc_threshold(m, false, sta_mv));
	mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B9_CTL,
			     mbhc_threshold(m, true, dce_mv));
}

static void mbhc_set_thresholds(struct wcd9330_mbhc *m)
{
	mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B1_CTL,
			     mbhc_threshold(m, false, mbhc_with_bias.high));
	if (m->state == MBHC_RECOVERING)
		return;

	mbhc_set_release(m, MBHC_BUTTONS_TOP_MV + MBHC_DELTA_STA_MV,
			 MBHC_BUTTONS_TOP_MV + MBHC_DELTA_DCE_MV);
	mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B5_CTL,
			     mbhc_threshold(m, true, MBHC_BUTTONS_TOP_MV +
						     MBHC_DELTA_DCE_MV));
	mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B11_CTL, 0x8000);
}

static bool mbhc_polling(struct wcd9330_mbhc *m)
{
	return m->buttons && (mbhc_get(m, TOMTOM_A_CDC_MBHC_EN_CTL) & 0x01);
}

static void mbhc_pause(struct wcd9330_mbhc *m)
{
	if (m->buttons)
		mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x08);
}

static void mbhc_poll(struct wcd9330_mbhc *m)
{
	if (!m->buttons)
		return;

	regmap_write(m->regmap, TOMTOM_A_MBHC_SCALING_MUX_1,
		     MBHC_MUX_ON | MBHC_MUX_MIC);
	if (m->state == MBHC_PRESSED) {
		/*
		 * Interrupted with a button down: thresholds at the top, so
		 * the release comes at once and starts everything again
		 */
		m->state = MBHC_RECOVERING;
		mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B1_CTL, 0x7fff);
		mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B3_CTL, 0x7fff);
		mbhc_write_threshold(m, TOMTOM_A_CDC_MBHC_VOLT_B5_CTL, 0x7fff);
	}
	regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_EN_CTL, 0x01);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x00);
	regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_EN_CTL, 0x01);
}

/*
 * The clock of the codec moves between the MCLK and the oscillator, which run
 * at the same rate. Called with the lock held.
 */
void wcd9330_mbhc_clock_changing(struct wcd9330_mbhc *m)
{
	m->clock_paused = mbhc_polling(m);
	if (m->clock_paused)
		mbhc_pause(m);
}

void wcd9330_mbhc_clock_changed(struct wcd9330_mbhc *m)
{
	if (!m->clock_paused)
		return;

	m->clock_paused = false;
	mbhc_set_thresholds(m);
	mbhc_poll(m);
}

/*
 * With the headphones playing and nobody recording, the headset gets 1.8 V all
 * the time: the bias coming and going with each reading would be heard.
 */
static void mbhc_switch_supply(struct wcd9330_mbhc *m, bool vddio, bool restart)
{
	int steps = mbhc_supply_steps(vddio ? MBHC_VDDIO_MV : m->bias_mv) - 4;
	bool bias = false;

	if (vddio == m->vddio || (vddio && !m->buttons))
		return;

	if (restart)
		mbhc_pause(m);
	if (vddio) {
		regmap_update_bits_check(m->regmap, TOMTOM_A_CDC_MBHC_B1_CTL,
					 0x04, 0x04, &bias);
		usleep_range(10000, 10100);
	}
	mbhc_set(m, TOMTOM_A_MICB_CFILT_2_VAL, 0xfc, steps << 2);
	usleep_range(10000, 10100);
	m->vddio = vddio;
	mbhc_set_thresholds(m);
	mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x90, vddio ? 0x80 : 0x00);
	if (bias)
		mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x04, 0x00);
	if (restart)
		mbhc_poll(m);
}

/* What the rest of the codec does with the headset */
void wcd9330_mbhc_event(struct wcd9330_mbhc *m, enum wcd9330_mbhc_event event)
{
	mutex_lock(m->lock);
	switch (event) {
	case WCD9330_HPH_STARTING:
		/* One for each channel */
		m->hph_on++;
		if (!m->bias_on)
			mbhc_switch_supply(m, true, true);
		break;
	case WCD9330_HPH_STOPPED:
		if (m->hph_on && !--m->hph_on)
			mbhc_switch_supply(m, false, true);
		break;
	case WCD9330_BIAS_STARTING:
		m->bias_on = true;
		mbhc_switch_supply(m, false, true);
		if (m->buttons)
			mbhc_set(m, TOMTOM_A_TX_7_MBHC_TEST_CTL, 0x40, 0x40);
		break;
	case WCD9330_BIAS_STARTED:
		if (mbhc_polling(m)) {
			mbhc_pause(m);
			mbhc_poll(m);
		}
		break;
	case WCD9330_BIAS_STOPPING:
		m->bias_on = false;
		break;
	case WCD9330_BIAS_STOPPED:
		if (m->hph_on)
			mbhc_switch_supply(m, true, true);
		if (!m->buttons)
			mbhc_set(m, TOMTOM_A_TX_7_MBHC_TEST_CTL, 0x40, 0x00);
		break;
	case WCD9330_FILTER_STARTING:
	case WCD9330_FILTER_STOPPED: {
		/* The filter of the bias: quick for the readings only */
		bool polling = mbhc_polling(m);

		if (polling)
			mbhc_pause(m);
		mbhc_set(m, TOMTOM_A_MICB_CFILT_2_CTL, 0x40,
			 event == WCD9330_FILTER_STARTING ? 0x40 : 0x00);
		if (polling)
			mbhc_poll(m);
		break;
	}
	}
	mutex_unlock(m->lock);
}

static void mbhc_configure(struct wcd9330_mbhc *m)
{
	static const u8 filter[8] = { 62, 124 };
	struct regmap *rm = m->regmap;
	int i;

	regmap_write(rm, TOMTOM_A_CDC_MBHC_TIMER_B1_CTL, MBHC_N_READY);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_TIMER_B2_CTL, MBHC_N_POLL);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_TIMER_B3_CTL, MBHC_N_BOUNCE);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_TIMER_B6_CTL, MBHC_N_CIC);

	for (i = 0; i < ARRAY_SIZE(filter); i++) {
		mbhc_set(m, TOMTOM_A_CDC_MBHC_FIR_B1_CFG, 0x07, i);
		regmap_write(rm, TOMTOM_A_CDC_MBHC_FIR_B2_CFG, filter[i]);
	}
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B2_CTL, 0x07, 1);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_TIMER_B4_CTL, 0x7f,
		 MBHC_N_STA << 4 | MBHC_N_MEAS);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_TIMER_B5_CTL, MBHC_N_AVG);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0xf8, 0x80 | MBHC_SCALE << 3);
	/* The bias of the headset is the second */
	mbhc_set(m, TOMTOM_A_MICB_4_MBHC, 0x03, 1);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x02, 0x02);
	mbhc_set(m, TOMTOM_A_MBHC_SCALING_MUX_2, 0xf0, 0xf0);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B2_CTL, 0x78, MBHC_GAIN << 3);
	mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x04, 0x04);
}

static void mbhc_reset_converter(struct wcd9330_mbhc *m)
{
	regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x0a);
	regmap_write(m->regmap, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x02);
}

/* The two ends of the converter: ground, and the bias of the microphone */
static int mbhc_calibrate(struct wcd9330_mbhc *m)
{
	struct regmap *rm = m->regmap;
	unsigned int filter, ctl, mad, b1;

	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x02, 0x00);
	filter = mbhc_get(m, TOMTOM_A_MICB_CFILT_2_CTL);
	mbhc_set(m, TOMTOM_A_MICB_CFILT_2_CTL, 0x41, 0x00);
	mbhc_set(m, TOMTOM_A_MICB_2_CTL, 0x01, 0x00);
	mbhc_set(m, TOMTOM_A_LDO_H_MODE_1, 0x60, 0x60);
	regmap_write(rm, TOMTOM_A_TX_7_MBHC_TEST_CTL, 0x78);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x04, 0x04);

	/* Ground */
	ctl = mbhc_get(m, TOMTOM_A_MICB_2_CTL);
	mbhc_set(m, TOMTOM_A_MICB_2_CTL, 0x01, 0x01);
	mad = mbhc_get(m, TOMTOM_A_MAD_ANA_CTRL);
	mbhc_set(m, TOMTOM_A_MAD_ANA_CTRL, 0x10, 0x00);
	regmap_write(rm, TOMTOM_A_MBHC_SCALING_MUX_1, MBHC_MUX_ON | MBHC_MUX_BIAS);
	msleep(MBHC_T_BIAS_MS);

	mbhc_reset_converter(m);
	m->dce_zero = mbhc_measure(m, true, MBHC_SEE_RELEASE);

	b1 = mbhc_get(m, TOMTOM_A_CDC_MBHC_B1_CTL);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x78, MBHC_SCALE_CURRENT << 3);
	mbhc_reset_converter(m);
	m->dce_zero_current = mbhc_measure(m, true, MBHC_SEE_RELEASE);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_B1_CTL, b1);

	mbhc_reset_converter(m);
	m->sta_zero = mbhc_measure(m, false, MBHC_SEE_RELEASE);
	regmap_write(rm, TOMTOM_A_MICB_2_CTL, ctl);
	regmap_write(rm, TOMTOM_A_MAD_ANA_CTRL, mad);

	/* Bias */
	mbhc_reset_converter(m);
	msleep(MBHC_T_BIAS_MS);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_EN_CTL, 0x04);
	usleep_range(MBHC_T_DCE_US, MBHC_T_DCE_US + 100);
	m->dce_bias = mbhc_result(m, true);

	regmap_write(rm, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x0a);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_EN_CTL, 0x02);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x02);
	msleep(MBHC_T_BIAS_MS);
	regmap_write(rm, TOMTOM_A_CDC_MBHC_EN_CTL, 0x02);
	usleep_range(MBHC_T_STA_US, MBHC_T_STA_US + 100);
	m->sta_bias = mbhc_result(m, false);

	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x04, 0x00);
	regmap_write(rm, TOMTOM_A_MICB_CFILT_2_CTL, filter | 0x01);
	regmap_write(rm, TOMTOM_A_MBHC_SCALING_MUX_1, MBHC_MUX_ON | MBHC_MUX_MIC);
	usleep_range(100, 110);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x02, 0x02);
	regmap_write(rm, TOMTOM_A_INTR_CLEAR0, MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE);

	dev_dbg(m->dev, "converter: 0 V %d/%d/%d, %d mV %d/%d\n", m->dce_zero,
		m->sta_zero, m->dce_zero_current, m->bias_mv, m->dce_bias,
		m->sta_bias);

	if (m->dce_bias <= m->dce_zero || m->sta_bias <= m->sta_zero)
		return -EIO;
	return 0;
}

/* 20 uA into the microphone contact, in place of the bias */
static void mbhc_current_source(struct wcd9330_mbhc *m, bool on)
{
	if (on) {
		mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x78,
			 MBHC_SCALE_CURRENT << 3);
		mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x01, 0x00);
		mbhc_set(m, TOMTOM_A_CDC_MBHC_INT_CTL, 0x01, 0x00);
		mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0xf0, 0xf0);
		mbhc_set(m, TOMTOM_A_MAD_ANA_CTRL, 0x10, 0x00);
	} else {
		mbhc_set(m, TOMTOM_A_MAD_ANA_CTRL, 0x10, 0x10);
		mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x60, 0x20);
		mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x90, 0x00);
		mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x78, MBHC_SCALE << 3);
	}
}

/* Headphones between the left channel and ground */
static bool mbhc_left_loaded(struct wcd9330_mbhc *m)
{
	unsigned int hph = mbhc_get(m, TOMTOM_A_MBHC_HPH);
	bool loaded;

	mbhc_set(m, TOMTOM_A_MBHC_HPH, 0x12, 0x02);
	usleep_range(1000, 1100);
	loaded = mbhc_get(m, TOMTOM_A_RX_HPH_L_STATUS) & 0x01;
	regmap_write(m->regmap, TOMTOM_A_MBHC_HPH, hph);
	return loaded;
}

static void mbhc_converter_on(struct wcd9330_mbhc *m)
{
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x02, 0x02);
	regmap_write(m->regmap, TOMTOM_A_MBHC_SCALING_MUX_1,
		     MBHC_MUX_ON | MBHC_MUX_MIC);
	mbhc_set(m, TOMTOM_A_TX_7_MBHC_EN, 0x80, 0x80);
	mbhc_set(m, TOMTOM_A_TX_7_MBHC_EN, 0x1f, 0x1c);
	mbhc_set(m, TOMTOM_A_TX_7_MBHC_TEST_CTL, 0x40, 0x40);
	mbhc_set(m, TOMTOM_A_TX_7_MBHC_EN, 0x80, 0x00);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x08);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x00);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x02, 0x02);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x08);
}

static void mbhc_converter_off(struct wcd9330_mbhc *m)
{
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x02, 0x02);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_B1_CTL, 0x06, 0x00);
	mbhc_switch_supply(m, false, false);
	usleep_range(255, 305);
	mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x0a, 0x08);
	regmap_write(m->regmap, TOMTOM_A_MBHC_SCALING_MUX_1, 0x00);
	mbhc_set(m, TOMTOM_A_MICB_2_MBHC, 0x90, 0x00);
}

/*
 * Four readings of the contact with the current: the third with the right
 * channel on ground, for the headsets that have microphone and ground the
 * other way round. With try_bias the second one is with the bias, for the
 * microphones that take no current below a voltage of their own.
 */
static enum wcd9330_plug mbhc_find_plug(struct wcd9330_mbhc *m, bool try_bias)
{
	enum wcd9330_plug type[MBHC_READINGS], plug;
	int mv[MBHC_READINGS], low = INT_MAX, high = INT_MIN;
	s16 value[MBHC_READINGS];
	int i, loaded = 0, open = 0;
	unsigned int filter;

	filter = mbhc_get(m, TOMTOM_A_MICB_CFILT_2_CTL);
	mbhc_current_source(m, true);
	for (i = 0; i < MBHC_READINGS; i++) {
		bool bias = i == 1 && try_bias, swap = i == 2;

		loaded += mbhc_left_loaded(m);
		if (!i) {
			mbhc_set(m, TOMTOM_A_MICB_CFILT_2_CTL, 0x70, 0x00);
			mbhc_converter_on(m);
		}
		if (swap) {
			mbhc_set(m, TOMTOM_A_MBHC_HPH, 0x01, 0x01);
			usleep_range(5000, 5100);
		}
		if (bias)
			mbhc_current_source(m, false);
		value[i] = mbhc_measure(m, true,
					i && try_bias ? MBHC_WITH_BIAS : 0);
		if (bias)
			mbhc_current_source(m, true);
		if (!i) {
			regmap_write(m->regmap, TOMTOM_A_MICB_CFILT_2_CTL, filter);
			mbhc_set(m, TOMTOM_A_MBHC_HPH, 0x13, 0x00);
		}
		if (swap)
			mbhc_set(m, TOMTOM_A_MBHC_HPH, 0x01, 0x00);
	}

	/* The zero of now, for these readings and for the buttons later */
	mbhc_measure_zero(m, NULL, &m->dce_zero_current, 0);
	mbhc_current_source(m, false);
	mbhc_measure_zero(m, &m->sta_zero, &m->dce_zero, 0);

	for (i = 0; i < MBHC_READINGS; i++) {
		bool bias = i == 1 && try_bias;
		const struct mbhc_range *range =
			bias ? &mbhc_with_bias : &mbhc_with_current;

		mv[i] = bias ? mbhc_to_mv(value[i], m->dce_zero, m->dce_bias,
					  m->bias_mv) :
			       mbhc_to_mv(value[i], m->dce_zero_current,
					  m->dce_bias, MBHC_VDDIO_MV);
		type[i] = mv[i] < range->no_mic ? WCD9330_PLUG_HEADPHONE :
			  mv[i] < range->high ? WCD9330_PLUG_HEADSET :
						WCD9330_PLUG_OPEN;
		open += type[i] == WCD9330_PLUG_OPEN;
		if (!bias && i != 2) {
			low = min(low, mv[i]);
			high = max(high, mv[i]);
		}
	}
	dev_dbg(m->dev, "contact at %d %d %d %d mV%s, left loaded %d of %d\n",
		mv[0], mv[1], mv[2], mv[3], try_bias ? " (second with bias)" : "",
		loaded, MBHC_READINGS);

	for (i = 0; i < MBHC_READINGS; i++) {
		const struct mbhc_range *range = i == 1 && try_bias ?
			&mbhc_with_bias : &mbhc_with_current;

		if (mv[i] >= range->invalid_low && mv[i] <= range->invalid_high)
			return WCD9330_PLUG_INVALID;
	}

	/* A plug on its way in gives readings of all sorts */
	plug = type[0];
	if (type[3] != plug || (!try_bias && type[1] != plug) ||
	    high - low > (open == MBHC_READINGS || try_bias ? 80 : 12))
		return WCD9330_PLUG_INVALID;
	if (plug != WCD9330_PLUG_HEADSET && type[2] != plug)
		return WCD9330_PLUG_INVALID;

	m->mic_needs_bias = false;
	if (try_bias && plug == WCD9330_PLUG_OPEN &&
	    type[1] == WCD9330_PLUG_HEADSET) {
		plug = WCD9330_PLUG_HEADSET;
		m->mic_needs_bias = true;
	} else if (plug == WCD9330_PLUG_HEADSET) {
		if (type[2] == WCD9330_PLUG_HEADPHONE)
			return WCD9330_PLUG_SWAPPED;
		if (type[2] != WCD9330_PLUG_HEADSET && !try_bias)
			return WCD9330_PLUG_INVALID;
	}

	/* The amplifier drives the left channel while it plays */
	if (!m->hph_on && ((loaded && loaded != MBHC_READINGS) ||
			   (!loaded && plug != WCD9330_PLUG_OPEN)))
		return WCD9330_PLUG_INVALID;
	return plug;
}

static void mbhc_watch_buttons(struct wcd9330_mbhc *m, bool on)
{
	if (on == m->buttons)
		return;

	if (!on) {
		if (!m->offline) {
			mbhc_mask_irqs(m, MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE);
			mbhc_pause(m);
		}
		m->buttons = false;
		m->state = MBHC_IDLE;
		wcd9330_enable_rco(m->wcd, false);
		return;
	}

	if (wcd9330_enable_rco(m->wcd, true)) {
		dev_warn(m->dev, "no oscillator: the headset has no buttons\n");
		return;
	}
	m->state = MBHC_IDLE;
	m->buttons = true;
	if (!m->bias_on)
		mbhc_set(m, TOMTOM_A_MICB_CFILT_2_CTL, 0x40, 0x00);
	mbhc_set_thresholds(m);
	if (m->hph_on && !m->bias_on)
		mbhc_switch_supply(m, true, false);
	regmap_write(m->regmap, TOMTOM_A_INTR_CLEAR0,
		     MBHC_IRQ_PRESS | MBHC_IRQ_RELEASE);
	mbhc_mask_irqs(m, 0);
	mbhc_poll(m);
}

static void mbhc_report(struct wcd9330_mbhc *m, int status, int mask)
{
	if (m->jack)
		snd_soc_jack_report(m->jack, status, mask);
}

static void mbhc_detect_work(struct work_struct *work)
{
	struct wcd9330_mbhc *m = container_of(to_delayed_work(work),
					      struct wcd9330_mbhc, detect_work);
	enum wcd9330_plug plug = WCD9330_PLUG_INVALID;
	int report = m->plugged;
	bool again;

	mutex_lock(m->lock);
	if (wcd9330_enable_mclk_locked(m->wcd, true))
		goto unlock;
	if (mbhc_removed(m)) {
		/* The interrupt is on its way */
		wcd9330_enable_mclk_locked(m->wcd, false);
		goto unlock;
	}
	if (m->plugged == SND_JACK_HEADSET) {
		mbhc_watch_buttons(m, true);
		wcd9330_enable_mclk_locked(m->wcd, false);
		goto unlock;
	}

	/* Three open contacts in a row, then 4, 8, 16... */
	plug = mbhc_find_plug(m, m->open > 2 && is_power_of_2(m->open));
	m->attempts++;
	m->open = plug == WCD9330_PLUG_OPEN ? m->open + 1 : 0;

	switch (plug) {
	case WCD9330_PLUG_HEADSET:
		report = SND_JACK_HEADSET;
		break;
	case WCD9330_PLUG_HEADPHONE:
	case WCD9330_PLUG_OPEN:
		/* Or a headset not all the way in: look again */
		if (!report)
			report = SND_JACK_HEADPHONE;
		break;
	default:
		if (!report && m->attempts >= MBHC_ATTEMPTS)
			report = SND_JACK_HEADPHONE;
		break;
	}
	if (plug == WCD9330_PLUG_HEADSET) {
		/* The buttons, once the sound has moved to the headset */
		again = !m->mic_needs_bias;
	} else {
		again = time_before(jiffies, m->detect_until);
	}
	if (plug != WCD9330_PLUG_HEADSET || m->mic_needs_bias)
		mbhc_converter_off(m);
	wcd9330_enable_mclk_locked(m->wcd, false);
	mutex_unlock(m->lock);

	if (report != m->plugged) {
		dev_dbg(m->dev, "%s after %d attempts\n",
			report == SND_JACK_HEADSET ? "headset" : "headphones",
			m->attempts);
		m->plugged = report;
		mbhc_report(m, report, SND_JACK_HEADSET);
	}
	if (again) {
		pm_wakeup_event(m->dev, 2 * MBHC_RETRY_MS);
		queue_delayed_work(system_freezable_wq, &m->detect_work,
				   msecs_to_jiffies(MBHC_RETRY_MS));
	}
	return;

unlock:
	mutex_unlock(m->lock);
}

/* Something was plugged in, or removed */
static void mbhc_jack_changed(struct wcd9330_mbhc *m)
{
	bool removed;

	cancel_delayed_work_sync(&m->detect_work);

	mutex_lock(m->lock);
	if (wcd9330_enable_mclk_locked(m->wcd, true)) {
		mutex_unlock(m->lock);
		return;
	}
	usleep_range(TOMTOM_SWCH_DEBOUNCE_US, TOMTOM_SWCH_DEBOUNCE_US + 1000);
	removed = mbhc_removed(m);
	if (removed) {
		mbhc_watch_buttons(m, false);
		mbhc_converter_off(m);
		/* Back to the start, for the next plug */
		mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x08);
		mbhc_set(m, TOMTOM_A_CDC_MBHC_CLK_CTL, 0x08, 0x00);
	}
	mbhc_ground(m, removed);
	mbhc_watch_jack(m, removed);
	regmap_write(m->regmap, TOMTOM_A_INTR_CLEAR2, MBHC_IRQ_JACK);
	wcd9330_enable_mclk_locked(m->wcd, false);
	mutex_unlock(m->lock);

	dev_dbg(m->dev, "plug %s\n", removed ? "out" : "in");
	if (removed) {
		cancel_delayed_work_sync(&m->press_work);
		m->button = 0;
		m->plugged = 0;
		mbhc_report(m, 0, SND_JACK_HEADSET | MBHC_BUTTON_MASK);
	} else if (!m->plugged) {
		m->attempts = 0;
		m->open = 0;
		m->detect_until = jiffies + msecs_to_jiffies(MBHC_DETECT_MS);
		pm_wakeup_event(m->dev, 2 * MBHC_RETRY_MS);
		queue_delayed_work(system_freezable_wq, &m->detect_work, 0);
	}
}

static int mbhc_find_button(struct wcd9330_mbhc *m, s16 value)
{
	int mv = mbhc_to_mv(value, m->dce_zero, m->dce_bias, m->bias_mv);
	int i;

	/* As if the bias was on */
	if (m->vddio)
		mv = mv * mbhc_supply_steps(m->bias_mv) /
		     mbhc_supply_steps(MBHC_VDDIO_MV);
	for (i = 0; i < ARRAY_SIZE(mbhc_buttons); i++)
		if (mv >= mbhc_buttons[i].low && mv <= mbhc_buttons[i].high)
			break;
	dev_dbg(m->dev, "button at %d mV: %d\n", mv, i);
	return i < ARRAY_SIZE(mbhc_buttons) ? i : -1;
}

static void mbhc_press_work(struct work_struct *work)
{
	struct wcd9330_mbhc *m = container_of(to_delayed_work(work),
					      struct wcd9330_mbhc, press_work);

	mbhc_report(m, m->button, m->button);
}

static void mbhc_button_pressed(struct wcd9330_mbhc *m)
{
	s16 first, second = 0;
	bool held;
	int button;

	mutex_lock(m->lock);
	if (!m->buttons || m->state == MBHC_RECOVERING)
		goto unlock;

	m->state = MBHC_PRESSED;
	first = mbhc_result(m, true);
	held = (mbhc_get(m, TOMTOM_A_CDC_MBHC_B1_STATUS) & 0x3e) ==
	       MBHC_STATUS_HELD;
	/* Too short to be true, unless it is what woke the phone */
	if (!held && time_after(jiffies, m->resumed + HZ))
		goto unlock;

	if (held)
		second = mbhc_measure(m, true, MBHC_WITH_BIAS | MBHC_SEE_RELEASE);
	mbhc_measure_zero(m, &m->sta_zero, &m->dce_zero, MBHC_SEE_RELEASE);

	button = mbhc_find_button(m, first);
	if (button < 0 || (held && button != mbhc_find_button(m, second)))
		goto unlock;

	/* Catch the release as soon as the voltage goes up */
	mbhc_set_release(m, mbhc_buttons[button].high + MBHC_DELTA_DCE_MV,
			 mbhc_buttons[button].high + MBHC_DELTA_DCE_MV);
	m->button = SND_JACK_BTN_0 >> button;
	pm_wakeup_event(m->dev, 2 * MBHC_LONG_PRESS_MS);
	queue_delayed_work(system_freezable_wq, &m->press_work,
			   msecs_to_jiffies(MBHC_LONG_PRESS_MS));
unlock:
	mutex_unlock(m->lock);
}

/* A plug on its way out goes through the voltages of the buttons too */
static bool mbhc_still_in(struct wcd9330_mbhc *m)
{
	unsigned long end = jiffies + msecs_to_jiffies(MBHC_RELEASE_CHECK_MS);
	bool dce = false;
	s16 value;

	do {
		usleep_range(1000, 1100);
		value = mbhc_measure(m, dce, MBHC_WITH_BIAS);
		if (value < mbhc_threshold(m, dce, MBHC_BUTTONS_TOP_MV +
				(dce ? MBHC_DELTA_DCE_MV : MBHC_DELTA_STA_MV)) ||
		    value > mbhc_threshold(m, dce, mbhc_with_bias.high))
			return false;
		dce = true;
	} while (time_before(jiffies, end));

	return !mbhc_removed(m);
}

static void mbhc_button_released(struct wcd9330_mbhc *m)
{
	bool brief = cancel_delayed_work_sync(&m->press_work);
	int button;

	mutex_lock(m->lock);
	if (!m->buttons) {
		mutex_unlock(m->lock);
		return;
	}
	m->state = MBHC_RELEASED;
	button = m->button;
	m->button = 0;
	if (button && brief && !mbhc_still_in(m))
		button = 0;
	mbhc_set_thresholds(m);
	mutex_unlock(m->lock);

	if (button && brief)
		mbhc_report(m, button, button);
	if (button)
		mbhc_report(m, 0, button);
	if (!button || !brief)
		msleep(MBHC_RELEASE_SETTLE_MS);

	mutex_lock(m->lock);
	mbhc_poll(m);
	mutex_unlock(m->lock);
}

/* From the interrupt thread, with the lock free */
bool wcd9330_mbhc_irq(struct wcd9330_mbhc *m)
{
	unsigned int status, jack;

	mutex_lock(m->lock);
	status = mbhc_get(m, TOMTOM_A_INTR_STATUS0) & m->irqs;
	jack = mbhc_get(m, TOMTOM_A_INTR_STATUS2) & MBHC_IRQ_JACK;
	if (status)
		regmap_write(m->regmap, TOMTOM_A_INTR_CLEAR0, status);
	mutex_unlock(m->lock);

	if (jack) {
		mbhc_jack_changed(m);
		return true;
	}
	if (status & MBHC_IRQ_PRESS)
		mbhc_button_pressed(m);
	if (status & MBHC_IRQ_RELEASE)
		mbhc_button_released(m);
	return status;
}

int wcd9330_mbhc_start(struct wcd9330_mbhc *m, struct snd_soc_jack *jack)
{
	int i, ret;

	/* Again, for a card that comes back */
	if (m->jack)
		wcd9330_mbhc_stop(m);

	mutex_lock(m->lock);
	ret = wcd9330_enable_mclk_locked(m->wcd, true);
	if (ret) {
		mutex_unlock(m->lock);
		return ret;
	}
	for (i = TOMTOM_A_INTR_MASK0; i <= TOMTOM_A_INTR_MASK3; i++)
		regmap_write(m->regmap, i, 0xff);
	m->irqs = 0;
	mbhc_configure(m);
	ret = mbhc_calibrate(m);
	if (ret)
		dev_warn(m->dev, "headset detection: converter reads %d..%d, %d..%d\n",
			 m->dce_zero, m->dce_bias, m->sta_zero, m->sta_bias);
	mbhc_converter_off(m);
	/* 10 kOhm on the left channel, for the switch of the jack */
	mbhc_set(m, TOMTOM_A_RX_HPH_OCP_CTL, BIT(1), BIT(1));
	m->plugged = 0;
	m->jack = jack;
	wcd9330_enable_mclk_locked(m->wcd, false);
	mbhc_set(m, TOMTOM_A_INTR_MASK2, MBHC_IRQ_JACK, 0);
	mutex_unlock(m->lock);

	/* What is in already */
	if (m->irq > 0)
		disable_irq(m->irq);
	mbhc_jack_changed(m);
	if (m->irq > 0)
		enable_irq(m->irq);
	return 0;
}

/* The jack goes away with the sound card */
void wcd9330_mbhc_stop(struct wcd9330_mbhc *m)
{
	if (m->irq > 0)
		disable_irq(m->irq);
	cancel_delayed_work_sync(&m->detect_work);
	cancel_delayed_work_sync(&m->press_work);
	mutex_lock(m->lock);
	mbhc_watch_buttons(m, false);
	m->vddio = false;
	m->button = 0;
	m->plugged = 0;
	m->jack = NULL;
	mutex_unlock(m->lock);
	if (m->irq > 0)
		enable_irq(m->irq);
}

void wcd9330_mbhc_init(struct wcd9330_mbhc *m)
{
	INIT_DELAYED_WORK(&m->detect_work, mbhc_detect_work);
	INIT_DELAYED_WORK(&m->press_work, mbhc_press_work);
	device_init_wakeup(m->dev, true);
	m->resumed = jiffies - 2 * HZ;
}
