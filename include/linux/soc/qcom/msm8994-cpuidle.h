/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_SOC_QCOM_MSM8994_CPUIDLE_H
#define __LINUX_SOC_QCOM_MSM8994_CPUIDLE_H

#include <linux/kconfig.h>
#include <linux/types.h>

/**
 * struct msm8994_cluster_clk_ops - the clock of a cluster that goes off
 * @park: move the cluster to a source that stays on by itself and switch its
 *	  PLL off. Called by the last CPU on its way down. The cluster stays up
 *	  if this returns false
 * @unpark: the way back, called by the first CPU that comes up
 *
 * Both are called with interrupts off and a raw spinlock held.
 */
struct msm8994_cluster_clk_ops {
	bool (*park)(void *data);
	void (*unpark)(void *data);
};

#if IS_ENABLED(CONFIG_ARM_MSM8994_CPUIDLE)
bool msm8994_cluster_hold(unsigned int cpu);
void msm8994_cluster_release(unsigned int cpu);
void msm8994_cluster_set_clk(unsigned int cpu,
			     const struct msm8994_cluster_clk_ops *ops,
			     void *data);
#else
static inline bool msm8994_cluster_hold(unsigned int cpu) { return false; }
static inline void msm8994_cluster_release(unsigned int cpu) { }
static inline void
msm8994_cluster_set_clk(unsigned int cpu,
			const struct msm8994_cluster_clk_ops *ops, void *data)
{ }
#endif

#endif /* __LINUX_SOC_QCOM_MSM8994_CPUIDLE_H */
