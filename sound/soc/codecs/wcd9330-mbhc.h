/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __WCD9330_MBHC_H__
#define __WCD9330_MBHC_H__

#include <linux/mutex.h>
#include <linux/types.h>
#include <linux/workqueue.h>

struct device;
struct regmap;
struct snd_soc_jack;
struct wcd9330_codec;

enum wcd9330_plug {
	WCD9330_PLUG_INVALID,
	WCD9330_PLUG_HEADPHONE,
	WCD9330_PLUG_HEADSET,
	/* Nothing on the microphone contact, or a microphone that needs bias */
	WCD9330_PLUG_OPEN,
	/* Microphone and ground the other way round */
	WCD9330_PLUG_SWAPPED,
};

enum wcd9330_mbhc_state {
	MBHC_IDLE,
	MBHC_PRESSED,
	MBHC_RELEASED,
	MBHC_RECOVERING,
};

enum wcd9330_mbhc_event {
	WCD9330_HPH_STARTING,
	WCD9330_HPH_STOPPED,
	WCD9330_BIAS_STARTING,
	WCD9330_BIAS_STARTED,
	WCD9330_BIAS_STOPPING,
	WCD9330_BIAS_STOPPED,
	WCD9330_FILTER_STARTING,
	WCD9330_FILTER_STOPPED,
};

struct wcd9330_mbhc {
	struct device *dev;
	struct wcd9330_codec *wcd;
	struct regmap *regmap;
	/* That of the clocks of the codec, held for all of the fields below */
	struct mutex *lock;
	struct snd_soc_jack *jack;
	int irq;
	int bias_mv;
	bool insert_inverted;

	/* Readings of the converter: contact on ground, and at bias_mv */
	s16 dce_zero;
	s16 dce_zero_current;
	s16 dce_bias;
	s16 sta_zero;
	s16 sta_bias;

	struct delayed_work detect_work;
	unsigned long detect_until;
	int attempts;
	int open;
	/* SND_JACK_* as reported */
	int plugged;
	bool mic_needs_bias;

	/* The converter watches the buttons */
	bool buttons;
	bool clock_paused;
	enum wcd9330_mbhc_state state;
	unsigned int irqs;
	struct delayed_work press_work;
	unsigned long resumed;
	/* SND_JACK_BTN_* that is down */
	int button;

	/* Channels of the headphones that play, the bias is on for a recording */
	int hph_on;
	bool bias_on;
	/* 1.8 V in place of the bias */
	bool vddio;
	/* The bus is down, and the codec with it */
	bool offline;
};

void wcd9330_mbhc_init(struct wcd9330_mbhc *m);
int wcd9330_mbhc_start(struct wcd9330_mbhc *m, struct snd_soc_jack *jack);
void wcd9330_mbhc_stop(struct wcd9330_mbhc *m);
bool wcd9330_mbhc_irq(struct wcd9330_mbhc *m);
void wcd9330_mbhc_event(struct wcd9330_mbhc *m, enum wcd9330_mbhc_event event);
void wcd9330_mbhc_clock_changing(struct wcd9330_mbhc *m);
void wcd9330_mbhc_clock_changed(struct wcd9330_mbhc *m);

/* wcd9330.c: the clocks, with the lock held */
int wcd9330_enable_mclk_locked(struct wcd9330_codec *wcd, bool enable);
int wcd9330_enable_rco(struct wcd9330_codec *wcd, bool enable);

#endif
