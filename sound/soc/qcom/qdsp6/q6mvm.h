/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_MVM_H
#define _Q6_MVM_H

#include "q6voice.h"

struct q6voice_session;

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path,
					      const char *name);

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp,
		 bool state);
int q6mvm_start(struct q6voice_session *mvm, bool state);
int q6mvm_map_memory(struct q6voice_session *mvm, void *table,
		     phys_addr_t table_phys, phys_addr_t phys, size_t size,
		     u32 *handle);
int q6mvm_unmap_memory(struct q6voice_session *mvm, u32 handle);

#endif /*_Q6_MVM_H */
