// SPDX-License-Identifier: GPL-2.0-only
/*
 * CPU and cluster idle states of the MSM8994
 *
 * The PSCI firmware in front of this chip's TrustZone knows the CPUs and
 * nothing above them: it has no OS initiated mode, ignores the affinity level
 * of a power state and programs the power controllers (SAW) of the CPUs only.
 * It hands bits 8 to 15 of the power state over to TrustZone though, which
 * takes them as what is to become of the L2 cache of the cluster.
 *
 * What happens to a cluster is therefore the kernel's business, as it was in
 * the vendor kernel. The last CPU of a cluster to go down sets the cluster's
 * SAW up for a power collapse and tells TrustZone to clean the L2 cache; the
 * first one to come back sets the SAW up for clock gating again. TrustZone
 * keeps a count of its own of the CPUs that are down. For it to agree with
 * the kernel's, CPUs have to get there in the order in which they made up
 * their mind: each takes a hardware mutex before it lets go of the cluster's
 * lock, and TrustZone frees the mutex.
 *
 * TrustZone counts the CPUs that are unplugged with those that are idle, and
 * frees the mutex for them too: they go the same way. The PSCI firmware asks it
 * to leave the L2 cache on though when a CPU is unplugged. A cluster without
 * any CPU left stays on for good, and all that needs both clusters off with it.
 *
 * Without L2 cache the A53s keep their rail, which the interconnect between
 * the clusters (CCI) shares. The SAW of the A57s switches theirs off. When it
 * switches it on again it sets the voltage too, the one it was last told: that
 * has to follow every change that is made to the rail in the meantime.
 *
 * In suspend-to-idle the last cluster to go off takes the CCI with it, and the
 * rail that is left. The SAW of the CCI tells the RPM, the processor that owns
 * the rails, clocks and buses all of the chip shares, which then puts into
 * effect what was asked of it for when the CPUs are asleep. With the crystal
 * off too the interrupt controller wakes nobody any more. The MPM does then,
 * which the RPM has to be told to set up before: it is the power domain of this
 * device.
 *
 * Copyright (c) 2012-2015, The Linux Foundation. All rights reserved.
 */

#define pr_fmt(fmt) "cpuidle-msm8994: " fmt

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpu_cooling.h>
#include <linux/cpuhotplug.h>
#include <linux/cpuidle.h>
#include <linux/cpumask.h>
#include <linux/cpu_pm.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/psci.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/smp.h>
#include <linux/soc/qcom/msm8994-cpuidle.h>
#include <linux/timex.h>
#include <linux/unaligned.h>

#include <clocksource/arm_arch_timer.h>

#include <asm/cputype.h>
#include <asm/smp_plat.h>
#include <asm/suspend.h>

#include "dt_idle_states.h"

#define SAW_ID			0x04
#define SAW_CFG			0x08
#define SAW_SPM_STS		0x0c
#define SAW_PMIC_STS		0x14
#define  PMIC_STS_DATA		GENMASK(7, 0)
#define  PMIC_STS_STATE	GENMASK(17, 16)
#define SAW_RST			0x18
#define SAW_VCTL		0x1c
#define SAW_AVS_CTL		0x20
#define SAW_AVS_LIMIT		0x24
#define SAW_AVS_DLY		0x28
#define SAW_AVS_HYST		0x2c
#define SAW_SPM_CTL		0x30
#define  SPM_CTL_EN		BIT(0)
#define  SPM_CTL_START_ADDR	GENMASK(12, 4)
#define  SPM_CTL_PC_MODE	BIT(16)
#define  SPM_CTL_NOTIFY_RPM	BIT(17)
#define SAW_SPM_DLY		0x34
#define SAW_PMIC_DATA(n)	(0x40 + 4 * (n))
#define SAW_SEQ(n)		(0x400 + 4 * (n))
#define SAW_VERSION		0xfd0

/* The PMIC's buck converters behind the SAWs count their voltage in these */
#define RAIL_MIN_UV		80000
#define RAIL_STEP_UV		5000

/* How the SAW of a cluster takes the requests of its CPUs */
#define Q2S_IGNORE_QCHANNEL	BIT(1)
#define Q2S_LEGACY		BIT(2)

/* Power state of a CPU in power collapse, and what TrustZone does with L2 */
#define PSCI_CPU_PC		0x00010003
#define PSCI_L2_FLAG		GENMASK(15, 8)
#define  L2_ON			0
#define  L2_OFF			1

/* The CPUs' owner IDs of the hardware mutex start here */
#define HANDOFF_ID(cpu)		(128 + (cpu))

/* How often an unplugged CPU tries to go off, 10 us apart */
#define CPU_OFF_TRIES		100

#define NR_CLUSTERS		2

enum { SAW_L2_0, SAW_L2_1, SAW_CCI, NR_SAWS };

/* What a SAW runs: the programs end with 0x0f */
struct msm8994_saw_desc {
	u32 ctl;
	u32 dly;
	u32 pmic_data[2];
	u8 wfi[4];
	u8 pc[48];
};

static const struct msm8994_saw_desc msm8994_saw_descs[NR_SAWS] = {
	[SAW_L2_0] = {
		.ctl = 0x8,
		.dly = 0x3c100c1c,
		.wfi = { 0x03, 0x2f, 0x1b, 0x0f },
		.pc = { 0x08, 0x00, 0x30, 0x50, 0x18, 0x7b, 0x48, 0x26, 0x6b,
			0x16, 0x6b, 0xc0, 0xe2, 0xd2, 0x5b, 0x18, 0x03, 0x2f,
			0x1b, 0x18, 0x7b, 0xd2, 0x2b, 0xe2, 0x3b, 0xc0, 0x16,
			0x6b, 0x26, 0x6b, 0x48, 0x18, 0x00, 0x30, 0x50, 0x08,
			0x0f },
	},
	[SAW_L2_1] = {
		.ctl = 0x8,
		.dly = 0x3c100c30,
		/* The rail of the A57s off and on */
		.pmic_data = { 0x00030000, 0x02030080 },
		.wfi = { 0x03, 0x2f, 0x1b, 0x0f },
		.pc = { 0x08, 0x00, 0x30, 0x50, 0x18, 0x7b, 0x48, 0x26, 0x6b,
			0x16, 0x6b, 0xc0, 0xe2, 0xd2, 0x5b, 0x18, 0xb0, 0x01,
			0x03, 0x2f, 0x1b, 0x11, 0xb0, 0x3f, 0x3f, 0x3f, 0x3f,
			0x18, 0x7b, 0xd2, 0x2b, 0xe2, 0x3b, 0xc0, 0x16, 0x6b,
			0x26, 0x6b, 0x48, 0x18, 0x00, 0x30, 0x50, 0x08, 0x0f },
	},
	[SAW_CCI] = {
		.dly = 0x3c100c00,
		/* The rail of the A53s and the CCI off and on */
		.pmic_data = { 0x00030000, 0x02030080 },
		.wfi = { 0x00, 0x03, 0x00, 0x0f },
		.pc = { 0x00, 0x60, 0x70, 0x50, 0x01, 0x03, 0x11, 0x3f, 0x3f,
			0x3f, 0x3f, 0x50, 0x00, 0x60, 0x70, 0x0f },
	},
};

struct msm8994_saw {
	const struct msm8994_saw_desc *desc;
	void __iomem *base;
	void __iomem *q2s;

	/* The rail that it switches, and the CPUs on it */
	struct notifier_block rail_nb;
	const struct cpumask *rail_cpus;
	bool rail_known;		/* The voltage: not before it changes */
	bool rail_held;
};

/* The shortest sleep that saves energy without the L2 cache of a cluster */
static const u32 msm8994_l2_off_min_us[NR_CLUSTERS] = { 4400, 5800 };

struct msm8994_cluster {
	raw_spinlock_t lock;
	struct cpumask cpus;
	struct cpumask down;		/* On their way down, or there */
	struct msm8994_saw saw;
	unsigned int hold;		/* The L2 cache has to stay on */
	bool l2_off;
	const struct msm8994_cluster_clk_ops *clk;
	void *clk_data;

	unsigned long count;
	cycles_t since;
	u64 cycles;
};

/* What is left when all clusters are off. Its lock nests in that of a cluster */
static struct {
	raw_spinlock_t lock;
	unsigned long down;
	struct msm8994_saw saw;
	struct device *dev;
	struct clk *xo;
	bool off;

	unsigned long count;
	cycles_t since;
	u64 cycles;
} msm8994_system = {
	.lock = __RAW_SPIN_LOCK_UNLOCKED(msm8994_system.lock),
};

static struct msm8994_cluster msm8994_clusters[NR_CLUSTERS] = {
	[0] = { .lock = __RAW_SPIN_LOCK_UNLOCKED(msm8994_clusters[0].lock) },
	[1] = { .lock = __RAW_SPIN_LOCK_UNLOCKED(msm8994_clusters[1].lock) },
};

static void __iomem *msm8994_handoff;
static bool msm8994_ready;

static unsigned int l2_off = GENMASK(NR_CLUSTERS - 1, 0);
module_param(l2_off, uint, 0644);
MODULE_PARM_DESC(l2_off, "Clusters that may switch their L2 cache off, a bit each");

static unsigned int l2_off_min_us;
module_param(l2_off_min_us, uint, 0644);
MODULE_PARM_DESC(l2_off_min_us, "Shortest sleep to switch an L2 cache off for, if above what it takes to be worth it");

/* What goes off in suspend-to-idle besides the clusters */
enum { SYSTEM_ON, SYSTEM_OFF_XO_ON, SYSTEM_OFF };

static unsigned int system_off = SYSTEM_OFF;

static int msm8994_system_off_set(const char *val,
				  const struct kernel_param *kp)
{
	unsigned int old = system_off;
	int ret;

	ret = param_set_uint_minmax(val, kp, SYSTEM_ON, SYSTEM_OFF);
	if (ret || !msm8994_system.xo)
		return ret;

	/* The one who writes this keeps the system from going to sleep */
	if (old != SYSTEM_OFF && system_off == SYSTEM_OFF)
		clk_disable_unprepare(msm8994_system.xo);
	else if (old == SYSTEM_OFF && system_off != SYSTEM_OFF)
		ret = clk_prepare_enable(msm8994_system.xo);

	return ret;
}

static const struct kernel_param_ops msm8994_system_off_ops = {
	.set = msm8994_system_off_set,
	.get = param_get_uint,
};
module_param_cb(system_off, &msm8994_system_off_ops, &system_off, 0644);
MODULE_PARM_DESC(system_off, "In suspend-to-idle switch the CCI and its rail off too (1), and the crystal (2)");

static struct msm8994_cluster *msm8994_cluster_of(unsigned int cpu)
{
	return &msm8994_clusters[MPIDR_AFFINITY_LEVEL(cpu_logical_map(cpu), 1)];
}

static void msm8994_saw_set_mode(struct msm8994_saw *saw, bool collapse,
				 bool notify_rpm)
{
	u32 ctl = saw->desc->ctl;
	u32 q2s = Q2S_IGNORE_QCHANNEL;

	if (collapse) {
		ctl |= SPM_CTL_EN | SPM_CTL_PC_MODE |
		       FIELD_PREP(SPM_CTL_START_ADDR, sizeof(saw->desc->wfi));
		if (notify_rpm)
			ctl |= SPM_CTL_NOTIFY_RPM;
		q2s |= Q2S_LEGACY;
	} else if (saw->q2s) {
		/* Gates the clock. The CCI does without, as it always has */
		ctl |= SPM_CTL_EN;
	}

	writel_relaxed(ctl, saw->base + SAW_SPM_CTL);
	wmb();
	readl_relaxed(saw->base + SAW_SPM_STS);
	if (saw->q2s)
		writel_relaxed(q2s, saw->q2s);
	/* All of it has to be there before the CPU stops */
	mb();
}

static void msm8994_system_down(unsigned int cluster, bool s2idle)
{
	raw_spin_lock(&msm8994_system.lock);

	msm8994_system.down |= BIT(cluster);
	/* Last of all the interrupt controller: only this CPU is left */
	if (s2idle && READ_ONCE(system_off) != SYSTEM_ON &&
	    READ_ONCE(msm8994_system.saw.rail_known) &&
	    msm8994_system.down == GENMASK(NR_CLUSTERS - 1, 0) &&
	    !cpu_cluster_pm_enter()) {
		msm8994_saw_set_mode(&msm8994_system.saw, true, true);
		dev_pm_genpd_suspend(msm8994_system.dev);
		msm8994_system.off = true;
		msm8994_system.count++;
		msm8994_system.since = get_cycles();
	}

	raw_spin_unlock(&msm8994_system.lock);
}

static void msm8994_system_up(unsigned int cluster)
{
	raw_spin_lock(&msm8994_system.lock);

	if (msm8994_system.off) {
		msm8994_system.off = false;
		msm8994_system.cycles += get_cycles() - msm8994_system.since;
		dev_pm_genpd_resume(msm8994_system.dev);
		msm8994_saw_set_mode(&msm8994_system.saw, false, false);
		cpu_cluster_pm_exit();
	}
	msm8994_system.down &= ~BIT(cluster);

	raw_spin_unlock(&msm8994_system.lock);
}

/* The first timer of the CPUs of a cluster, all of them idle */
static bool msm8994_cluster_sleep_is_long(struct msm8994_cluster *c)
{
	ktime_t next = KTIME_MAX;
	unsigned int min_us = max(msm8994_l2_off_min_us[c - msm8994_clusters],
				  READ_ONCE(l2_off_min_us));
	int cpu;

	for_each_cpu_and(cpu, &c->cpus, cpu_online_mask) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);

		next = min(next, READ_ONCE(dev->next_hrtimer));
	}

	return ktime_us_delta(next, ktime_get()) >= min_us;
}

static bool msm8994_cluster_may_go_off(struct msm8994_cluster *c, bool s2idle)
{
	if (c->hold || !(READ_ONCE(l2_off) & BIT(c - msm8994_clusters)))
		return false;

	if (c->saw.rail_cpus && !READ_ONCE(c->saw.rail_known))
		return false;

	if (cpus_peek_for_pending_ipi(&c->cpus))
		return false;

	return s2idle || msm8994_cluster_sleep_is_long(c);
}

static void msm8994_cluster_down(struct msm8994_cluster *c, unsigned int cpu,
				 bool s2idle)
{
	raw_spin_lock(&c->lock);

	cpumask_set_cpu(cpu, &c->down);
	if (cpumask_equal(&c->down, &c->cpus) &&
	    msm8994_cluster_may_go_off(c, s2idle) &&
	    (!c->clk || c->clk->park(c->clk_data))) {
		msm8994_saw_set_mode(&c->saw, true, false);
		c->l2_off = true;
		c->count++;
		c->since = get_cycles();
		msm8994_system_down(c - msm8994_clusters, s2idle);
	}

	raw_spin_unlock(&c->lock);
}

static void msm8994_cluster_up(struct msm8994_cluster *c, unsigned int cpu)
{
	raw_spin_lock(&c->lock);

	if (c->l2_off) {
		msm8994_system_up(c - msm8994_clusters);
		c->l2_off = false;
		c->cycles += get_cycles() - c->since;
		if (c->clk)
			c->clk->unpark(c->clk_data);
		msm8994_saw_set_mode(&c->saw, false, false);
	}
	cpumask_clear_cpu(cpu, &c->down);

	raw_spin_unlock(&c->lock);
}

/* The next CPU to get to TrustZone is this one. With the cluster's lock held */
static void msm8994_handoff_take(unsigned int cpu)
{
	u32 id = HANDOFF_ID(cpu);

	do {
		writel_relaxed(id, msm8994_handoff);
		/* Only the first one to write to it gets it */
		mb();
	} while (readl_relaxed(msm8994_handoff) != id);
}

/* Had the firmware refused, nobody else would */
static void msm8994_handoff_drop(unsigned int cpu)
{
	if (readl_relaxed(msm8994_handoff) == HANDOFF_ID(cpu))
		writel_relaxed(0, msm8994_handoff);
}

/* The context of the CPU is saved: comes back only if it could not go down */
static int msm8994_collapse(unsigned long unused)
{
	unsigned int cpu = smp_processor_id();
	struct msm8994_cluster *c = msm8994_cluster_of(cpu);
	u32 state = PSCI_CPU_PC;
	int ret;

	raw_spin_lock(&c->lock);
	if (c->l2_off && cpumask_equal(&c->down, &c->cpus))
		state |= FIELD_PREP(PSCI_L2_FLAG, L2_OFF);
	msm8994_handoff_take(cpu);
	raw_spin_unlock(&c->lock);

	ret = psci_ops.cpu_suspend(state, __pa_symbol(cpu_resume));
	msm8994_handoff_drop(cpu);

	return ret;
}

static __cpuidle int msm8994_suspend(unsigned long unused)
{
	return cpu_suspend(unused, msm8994_collapse);
}

static __cpuidle int msm8994_enter_cpu(struct cpuidle_device *dev,
				       struct cpuidle_driver *drv, int idx)
{
	return CPU_PM_CPU_IDLE_ENTER_PARAM_RCU(msm8994_suspend, idx, 0);
}

static __cpuidle int __msm8994_enter_cluster(struct cpuidle_device *dev,
					     int idx, bool s2idle)
{
	struct msm8994_cluster *c = msm8994_cluster_of(dev->cpu);
	int ret;

	ret = cpu_pm_enter();
	if (ret)
		return -1;

	msm8994_cluster_down(c, dev->cpu, s2idle);
	ret = msm8994_suspend(0);
	msm8994_cluster_up(c, dev->cpu);

	cpu_pm_exit();

	return ret ? -1 : idx;
}

static __cpuidle int msm8994_enter_cluster(struct cpuidle_device *dev,
					   struct cpuidle_driver *drv, int idx)
{
	return __msm8994_enter_cluster(dev, idx, false);
}

static __cpuidle int msm8994_enter_cluster_s2idle(struct cpuidle_device *dev,
						  struct cpuidle_driver *drv,
						  int idx)
{
	return __msm8994_enter_cluster(dev, idx, true);
}

static int (*msm8994_psci_cpu_off)(u32 state);

/* The last thing that a CPU does when it is unplugged */
static int msm8994_cpu_off(u32 state)
{
	unsigned int cpu = smp_processor_id();
	struct msm8994_cluster *c = msm8994_cluster_of(cpu);
	int ret, i;

	for (i = 0; i < CPU_OFF_TRIES; i++) {
		raw_spin_lock(&c->lock);
		cpumask_set_cpu(cpu, &c->down);
		msm8994_handoff_take(cpu);
		raw_spin_unlock(&c->lock);

		ret = msm8994_psci_cpu_off(state);
		msm8994_handoff_drop(cpu);

		/* TrustZone saw to an interrupt of its own instead */
		udelay(10);
	}

	return ret;
}

static void msm8994_cluster_wake(void *unused)
{
}

/**
 * msm8994_cluster_hold() - keep the cluster of a CPU from going off
 * @cpu: any CPU of the cluster
 *
 * For who changes something that a cluster depends on, such as its clock. The
 * cluster is up when this returns. Its CPUs may still go down.
 *
 * Return: false if this driver is not the one that switches the cluster off,
 * and there is nothing to release.
 */
bool msm8994_cluster_hold(unsigned int cpu)
{
	struct msm8994_cluster *c = msm8994_cluster_of(cpu);
	unsigned long flags;
	bool off;

	/* Pairs with the release in msm8994_cpuidle_probe() */
	if (!smp_load_acquire(&msm8994_ready))
		return false;

	raw_spin_lock_irqsave(&c->lock, flags);
	c->hold++;
	off = c->l2_off;
	raw_spin_unlock_irqrestore(&c->lock, flags);

	if (off)
		smp_call_function_any(&c->cpus, msm8994_cluster_wake, NULL, 1);

	return true;
}
EXPORT_SYMBOL_GPL(msm8994_cluster_hold);

/**
 * msm8994_cluster_release() - undo msm8994_cluster_hold()
 * @cpu: any CPU of the cluster
 */
void msm8994_cluster_release(unsigned int cpu)
{
	struct msm8994_cluster *c = msm8994_cluster_of(cpu);
	unsigned long flags;

	raw_spin_lock_irqsave(&c->lock, flags);
	c->hold--;
	raw_spin_unlock_irqrestore(&c->lock, flags);
}
EXPORT_SYMBOL_GPL(msm8994_cluster_release);

/*
 * Before a CPU is plugged in again. Its cluster is up from here on, and does
 * not go off before that CPU has been there and went down itself.
 */
static int msm8994_cpu_prepare(unsigned int cpu)
{
	struct msm8994_cluster *c = msm8994_cluster_of(cpu);
	unsigned long flags;

	msm8994_cluster_hold(cpu);
	raw_spin_lock_irqsave(&c->lock, flags);
	cpumask_clear_cpu(cpu, &c->down);
	raw_spin_unlock_irqrestore(&c->lock, flags);
	msm8994_cluster_release(cpu);

	return 0;
}

/**
 * msm8994_cluster_set_clk() - register the clock of a cluster
 * @cpu: any CPU of the cluster
 * @ops: what to do with the clock when the cluster goes off
 * @data: for @ops
 */
void msm8994_cluster_set_clk(unsigned int cpu,
			     const struct msm8994_cluster_clk_ops *ops,
			     void *data)
{
	struct msm8994_cluster *c = msm8994_cluster_of(cpu);
	unsigned long flags;
	bool held;

	/* Parked by one and brought back by the other would not do */
	held = msm8994_cluster_hold(cpu);
	raw_spin_lock_irqsave(&c->lock, flags);
	c->clk = ops;
	c->clk_data = data;
	raw_spin_unlock_irqrestore(&c->lock, flags);
	if (held)
		msm8994_cluster_release(cpu);
}
EXPORT_SYMBOL_GPL(msm8994_cluster_set_clk);

static const struct of_device_id msm8994_idle_state_match[] = {
	{ .compatible = "qcom,msm8994-idle-state-cpu",
	  .data = msm8994_enter_cpu },
	{ .compatible = "qcom,msm8994-idle-state-cluster",
	  .data = msm8994_enter_cluster },
	{ }
};

static int msm8994_cpuidle_init_cpu(struct device *dev, int cpu)
{
	struct cpuidle_driver *drv;
	int i, ret;

	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!drv)
		return -ENOMEM;

	drv->name = "msm8994_idle";
	drv->owner = THIS_MODULE;
	drv->cpumask = (struct cpumask *)cpumask_of(cpu);
	drv->states[0].enter = msm8994_enter_cpu;
	drv->states[0].exit_latency = 1;
	drv->states[0].target_residency = 1;
	drv->states[0].power_usage = UINT_MAX;
	strscpy(drv->states[0].name, "WFI");
	strscpy(drv->states[0].desc, "ARM WFI");

	ret = dt_init_idle_driver(drv, msm8994_idle_state_match, 1);
	if (ret <= 0)
		return ret ? : -ENODEV;

	for (i = 1; i < drv->state_count; i++)
		if (drv->states[i].enter == msm8994_enter_cluster)
			drv->states[i].enter_s2idle =
						msm8994_enter_cluster_s2idle;

	ret = cpuidle_register(drv, NULL);
	if (ret)
		return ret;

	cpuidle_cooling_register(drv);

	return 0;
}

struct msm8994_saw_vctl {
	struct msm8994_saw *saw;
	u32 vctl;
};

/* Sets the voltage at once too: it is the one that the rail has already */
static void msm8994_saw_set_vctl(void *data)
{
	struct msm8994_saw_vctl *v = data;
	struct msm8994_saw *saw = v->saw;
	u32 sts;
	int ret;

	/* Its state machine has to be back at the start to take it */
	writel_relaxed(1, saw->base + SAW_RST);
	writel_relaxed(v->vctl, saw->base + SAW_VCTL);
	writel(v->vctl, saw->base + SAW_PMIC_DATA(3));

	/*
	 * Nor may the cluster go off while the SAW still talks to the PMIC: it
	 * would not come back.
	 */
	ret = read_poll_timeout_atomic(readl, sts,
				       (sts & (PMIC_STS_STATE | PMIC_STS_DATA)) ==
				       v->vctl, 1, 100, true,
				       saw->base + SAW_PMIC_STS);
	WRITE_ONCE(saw->rail_known, !ret);
}

/*
 * The cluster stays up from before the voltage changes until its SAW knows the
 * new one: in between it would come back with the old one.
 */
static int msm8994_rail_notify(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	struct msm8994_saw *saw = container_of(nb, struct msm8994_saw, rail_nb);
	unsigned int cpu = cpumask_first(saw->rail_cpus);
	struct msm8994_saw_vctl v = { .saw = saw };

	switch (event) {
	case REGULATOR_EVENT_PRE_VOLTAGE_CHANGE:
		saw->rail_held = msm8994_cluster_hold(cpu);
		break;
	case REGULATOR_EVENT_VOLTAGE_CHANGE:
	case REGULATOR_EVENT_ABORT_VOLTAGE_CHANGE:
		v.vctl = ((unsigned long)data - RAIL_MIN_UV) / RAIL_STEP_UV;
		/* A SAW takes it while a CPU below it runs */
		if (smp_call_function_any(saw->rail_cpus, msm8994_saw_set_vctl,
					  &v, 1))
			WRITE_ONCE(saw->rail_known, false);
		if (saw->rail_held) {
			saw->rail_held = false;
			msm8994_cluster_release(cpu);
		}
		break;
	default:
		return NOTIFY_DONE;
	}

	return NOTIFY_OK;
}

static u32 msm8994_saw_seq(const struct msm8994_saw_desc *desc, unsigned int n)
{
	u8 seq[sizeof(desc->wfi) + sizeof(desc->pc)];

	memcpy(seq, desc->wfi, sizeof(desc->wfi));
	memcpy(seq + sizeof(desc->wfi), desc->pc, sizeof(desc->pc));

	return n < sizeof(seq) / 4 ? get_unaligned_le32(seq + 4 * n) : 0;
}

static int msm8994_saw_init(struct device *dev, struct msm8994_saw *saw,
			    const struct msm8994_saw_desc *desc)
{
	unsigned int i, entries = readl_relaxed(saw->base + SAW_ID) >> 24;

	dev_dbg(dev, "SAW %d: version %#x id %#x, was ctl %#x sts %#x cfg %#x dly %#x avs %#x q2s %#x\n",
		(int)(desc - msm8994_saw_descs),
		readl(saw->base + SAW_VERSION), readl(saw->base + SAW_ID),
		readl(saw->base + SAW_SPM_CTL), readl(saw->base + SAW_SPM_STS),
		readl(saw->base + SAW_CFG), readl(saw->base + SAW_SPM_DLY),
		readl(saw->base + SAW_AVS_CTL), saw->q2s ? readl(saw->q2s) : 0);

	saw->desc = desc;

	/* Off while its program changes */
	writel(desc->ctl, saw->base + SAW_SPM_CTL);
	writel(1, saw->base + SAW_CFG);
	writel(0, saw->base + SAW_AVS_CTL);
	writel(0, saw->base + SAW_AVS_HYST);
	writel(0, saw->base + SAW_AVS_LIMIT);
	writel(0, saw->base + SAW_AVS_DLY);
	writel(desc->dly, saw->base + SAW_SPM_DLY);
	for (i = 0; i < ARRAY_SIZE(desc->pmic_data); i++)
		writel(desc->pmic_data[i], saw->base + SAW_PMIC_DATA(i));
	for (i = 0; i < entries; i++)
		writel(msm8994_saw_seq(desc, i), saw->base + SAW_SEQ(i));

	/* A program that is not there as a whole would never end */
	for (i = 0; msm8994_saw_seq(desc, i); i++)
		if (i >= entries ||
		    readl(saw->base + SAW_SEQ(i)) != msm8994_saw_seq(desc, i))
			return -EIO;

	msm8994_saw_set_mode(saw, false, false);

	return 0;
}

static int msm8994_cpuidle_show(struct seq_file *m, void *unused)
{
	int i;

	for (i = 0; i < NR_CLUSTERS; i++) {
		struct msm8994_cluster *c = &msm8994_clusters[i];

		seq_printf(m, "cluster%d off %lu times, %llu ms, ctl %#x sts %#x\n",
			   i, c->count,
			   div_u64(c->cycles, arch_timer_get_rate() / 1000),
			   readl(c->saw.base + SAW_SPM_CTL),
			   readl(c->saw.base + SAW_SPM_STS));
	}
	seq_printf(m, "system off %lu times, %llu ms, ctl %#x sts %#x\n",
		   msm8994_system.count,
		   div_u64(msm8994_system.cycles, arch_timer_get_rate() / 1000),
		   readl(msm8994_system.saw.base + SAW_SPM_CTL),
		   readl(msm8994_system.saw.base + SAW_SPM_STS));

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(msm8994_cpuidle);

/* For registers in blocks that other drivers have claimed */
static void __iomem *msm8994_cpuidle_map(struct platform_device *pdev,
					 unsigned int index)
{
	struct resource *res = platform_get_resource(pdev, IORESOURCE_MEM,
						     index);

	return res ? devm_ioremap(&pdev->dev, res->start, resource_size(res)) :
		     NULL;
}

static int msm8994_cpuidle_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct regulator *rails[NR_CLUSTERS];
	struct clk *xo;
	int cpu, i, ret;

	/* Its power domain goes with the last CPU, not with the devices */
	dev_pm_syscore_device(dev, true);
	msm8994_system.dev = dev;

	if (!psci_ops.cpu_suspend)
		return -EOPNOTSUPP;

	rails[0] = devm_regulator_get(dev, "vdd-apc0");
	rails[1] = devm_regulator_get(dev, "vdd-apc1");
	for (i = 0; i < NR_CLUSTERS; i++)
		if (IS_ERR(rails[i]))
			return dev_err_probe(dev, PTR_ERR(rails[i]),
					     "rail %d\n", i);

	/* On when the CPUs are asleep too */
	xo = devm_clk_get(dev, "xo");
	if (IS_ERR(xo))
		return dev_err_probe(dev, PTR_ERR(xo), "xo\n");
	if (system_off != SYSTEM_OFF) {
		ret = clk_prepare_enable(xo);
		if (ret)
			return ret;
	}
	msm8994_system.xo = xo;

	msm8994_handoff = msm8994_cpuidle_map(pdev, 0);
	if (!msm8994_handoff)
		return -ENOMEM;

	for_each_possible_cpu(cpu)
		cpumask_set_cpu(cpu, &msm8994_cluster_of(cpu)->cpus);

	for (i = 0; i < NR_SAWS; i++) {
		struct msm8994_saw *saw = i < NR_CLUSTERS ?
				&msm8994_clusters[i].saw : &msm8994_system.saw;

		saw->base = devm_platform_ioremap_resource(pdev, 1 + i);
		if (IS_ERR(saw->base))
			return PTR_ERR(saw->base);
		if (i < NR_CLUSTERS) {
			saw->q2s = msm8994_cpuidle_map(pdev, 1 + NR_SAWS + i);
			if (!saw->q2s)
				return -ENOMEM;
		}

		ret = msm8994_saw_init(dev, saw, &msm8994_saw_descs[i]);
		if (ret)
			return dev_err_probe(dev, ret, "SAW %d\n", i);
	}

	/* Before the first CPU can go down. Pairs with msm8994_cluster_hold() */
	smp_store_release(&msm8994_ready, true);

	cpus_read_lock();
	ret = cpuhp_setup_state_nocalls_cpuslocked(CPUHP_BP_PREPARE_DYN,
						   "cpuidle/msm8994:prepare",
						   msm8994_cpu_prepare, NULL);
	if (ret >= 0) {
		msm8994_psci_cpu_off = psci_ops.cpu_off;
		psci_ops.cpu_off = msm8994_cpu_off;
	}
	cpus_read_unlock();
	if (ret < 0)
		return dev_err_probe(dev, ret, "hotplug\n");

	for (i = 0; i < NR_CLUSTERS; i++) {
		/* The one of the A53s goes off with the CCI only */
		struct msm8994_saw *saw = i ? &msm8994_clusters[i].saw :
					      &msm8994_system.saw;

		saw->rail_cpus = &msm8994_clusters[i].cpus;
		saw->rail_nb.notifier_call = msm8994_rail_notify;
		ret = devm_regulator_register_notifier(rails[i], &saw->rail_nb);
		if (ret)
			return dev_err_probe(dev, ret, "rail %d\n", i);
	}

	for_each_present_cpu(cpu) {
		ret = msm8994_cpuidle_init_cpu(dev, cpu);
		if (ret)
			return dev_err_probe(dev, ret, "CPU%d\n", cpu);
	}

	debugfs_create_file("msm8994-cpuidle", 0400, NULL, NULL,
			    &msm8994_cpuidle_fops);

	return 0;
}

static const struct of_device_id msm8994_cpuidle_match[] = {
	{ .compatible = "qcom,msm8994-cpuidle" },
	{ }
};

static struct platform_driver msm8994_cpuidle_driver = {
	.probe = msm8994_cpuidle_probe,
	.driver = {
		.name = "msm8994-cpuidle",
		.of_match_table = msm8994_cpuidle_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(msm8994_cpuidle_driver);
