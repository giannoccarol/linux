/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology, u32 rx_topology);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);

int q6cvp_register_dev_cfg(struct q6voice_session *cvp, u32 handle, u64 addr,
			   u32 size);
int q6cvp_register_cal(struct q6voice_session *cvp, u32 handle, u64 addr,
		       u32 size, const void *col, u32 col_size);
int q6cvp_register_vol_cal(struct q6voice_session *cvp, u32 handle, u64 addr,
			   u32 size, const void *col, u32 col_size);
int q6cvp_deregister_dev_cfg(struct q6voice_session *cvp);
int q6cvp_deregister_cal(struct q6voice_session *cvp);
int q6cvp_deregister_vol_cal(struct q6voice_session *cvp);
int q6cvp_set_rx_vol_step(struct q6voice_session *cvp, u32 step, u16 ramp_ms);

#endif /*_Q6_CVP_H */
