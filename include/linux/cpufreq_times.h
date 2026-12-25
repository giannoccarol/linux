/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * CPU time of every uid at every CPU frequency.
 *
 * Copyright (C) 2018 Google, Inc.
 */

#ifndef _LINUX_CPUFREQ_TIMES_H
#define _LINUX_CPUFREQ_TIMES_H

#include <linux/types.h>

struct cpufreq_policy;
struct task_struct;

#ifdef CONFIG_CPU_FREQ_TIMES
void cpufreq_acct_update_power(struct task_struct *p, u64 cputime);
void cpufreq_times_create_policy(struct cpufreq_policy *policy);
void cpufreq_times_record_transition(struct cpufreq_policy *policy,
				     unsigned int new_freq);
#else
static inline void cpufreq_acct_update_power(struct task_struct *p, u64 cputime) {}
static inline void cpufreq_times_create_policy(struct cpufreq_policy *policy) {}
static inline void cpufreq_times_record_transition(struct cpufreq_policy *policy,
						   unsigned int new_freq) {}
#endif /* CONFIG_CPU_FREQ_TIMES */

#endif /* _LINUX_CPUFREQ_TIMES_H */
