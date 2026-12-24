/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVS_H
#define _Q6_CVS_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path,
					      const char *name);
int q6cvs_register_cal(struct q6voice_session *cvs, u32 handle, u64 addr,
		       u32 size, const void *col, u32 col_size);
int q6cvs_deregister_cal(struct q6voice_session *cvs);
int q6cvs_set_tx_mute(struct q6voice_session *cvs, bool mute, u16 ramp_ms);

#endif /*_Q6_CVS_H */
