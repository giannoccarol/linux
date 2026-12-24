/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_H
#define _Q6_VOICE_H

enum q6voice_path_type {
	Q6VOICE_PATH_VOICE	= 0,
	/* TODO: Q6VOICE_PATH_VOIP	= 1, */
	/* TODO: Q6VOICE_PATH_VOLTE	= 2, */
	/* TODO: Q6VOICE_PATH_VOICE2	= 3, */
	/* TODO: Q6VOICE_PATH_QCHAT	= 4, */
	/* TODO: Q6VOICE_PATH_VOWLAN	= 5, */
	/* TODO: Q6VOICE_PATH_VOICEMMODE1	= 6, */
	/* TODO: Q6VOICE_PATH_VOICEMMODE2	= 7, */
	Q6VOICE_PATH_COUNT
};

/* Largest column description the calibration registration commands take */
#define Q6VOICE_COL_INFO_MAX	324

struct q6voice;

struct q6voice *q6voice_create(struct device *dev);
int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture);
int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture);

int q6voice_set_cal(struct q6voice *v, const void *data, size_t size);
int q6voice_set_rx_vol_step(struct q6voice *v, enum q6voice_path_type path,
			    unsigned int step);
int q6voice_get_rx_vol_step(struct q6voice *v);
int q6voice_set_tx_mute(struct q6voice *v, enum q6voice_path_type path,
			bool mute);
bool q6voice_get_tx_mute(struct q6voice *v);

/* Modem subscription whose voice session the next call attaches to */
enum q6voice_subscription {
	Q6VOICE_SUB_PRIMARY = 0,
	Q6VOICE_SUB_SECONDARY,
	Q6VOICE_SUB_COUNT
};
void q6voice_set_subscription(struct q6voice *v, enum q6voice_subscription sub);
enum q6voice_subscription q6voice_get_subscription(struct q6voice *v);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture);
void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index);

#endif /*_Q6_VOICE_H */
