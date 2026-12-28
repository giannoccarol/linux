// SPDX-License-Identifier: GPL-2.0-only
/*
 * MSM8994 CPU cluster clocks
 *
 * Each cluster has two variable rate PLLs (VCO 1209.6 - 1996.8 MHz) and two
 * muxes in its APCS global block.  The low frequency mux takes either PLL's
 * main output through its post-divider (2 or 4), the high frequency mux
 * either PLL's early output undivided, or the low frequency mux.
 *
 * A PLL cannot be relocked while the cluster runs from it, and parking the
 * cluster on a fixed source while it relocks would need a rate that is safe
 * at whatever voltage the cluster has at the time.  So, as the vendor driver
 * does, a rate change programs and locks the PLL that is not in use and
 * moves the muxes over to it; the old PLL is then switched off.  Each
 * cluster is therefore a single clock here, with the board's XO as parent.
 *
 * While the big cluster is off, L2 cache and rail included, it is parked on
 * the APCS aux clock and its PLL is off too: that is what its CPUs start from
 * when the rail comes back.
 *
 * The CCI has one alpha PLL (VCO 500 - 1000 MHz) and a mux and divider
 * register that only TZ can write.  The high frequency mux takes the PLL's
 * early output, its main output through a fixed post-divider of 2, or the
 * low frequency mux (XO or the APCS aux clock).  A rate change that needs a
 * new VCO rate parks the CCI on the aux clock while the PLL relocks, on XO if
 * the aux clock is not described.
 *
 * Copyright (c) 2014-2015, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/cpumask.h>
#include <linux/delay.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/regmap.h>
#include <linux/smp.h>
#include <linux/soc/qcom/msm8994-cpuidle.h>

#define PLL_VCO_MIN		1209600000UL
#define PLL_VCO_MAX		1996800000UL

/* Each cluster's PLL1 sits 0x40 above its PLL0 */
#define PLL_OFFSET(n)		((n) * 0x40)
#define PLL_MODE(n)		(PLL_OFFSET(n) + 0x00)
#define  PLL_OUTCTRL		BIT(0)
#define  PLL_BYPASSNL		BIT(1)
#define  PLL_RESET_N		BIT(2)
#define  PLL_APC_PDN		BIT(24)
#define  PLL_LOCK_DET		BIT(31)
#define PLL_L_VAL(n)		(PLL_OFFSET(n) + 0x04)
#define  PLL_L_VAL_MASK		GENMASK(9, 0)
#define PLL_ALPHA(n)		(PLL_OFFSET(n) + 0x08)
#define PLL_USER_CTL(n)		(PLL_OFFSET(n) + 0x10)
#define  PLL_MAIN_OUT		BIT(0)
#define  PLL_EARLY_OUT		BIT(3)
#define  PLL_POST_DIV		GENMASK(9, 8)
#define  PLL_POST_DIV_2		1
#define  PLL_POST_DIV_4		3
#define  PLL_PRE_DIV		BIT(12)
#define  PLL_MN_EN		BIT(24)
#define PLL_CONFIG_CTL(n)	(PLL_OFFSET(n) + 0x14)
#define PLL_TEST_CTL_LO(n)	(PLL_OFFSET(n) + 0x20)
#define PLL_TEST_CTL_HI(n)	(PLL_OFFSET(n) + 0x24)

/* MSM8994 v2 settings */
#define PLL_CONFIG_CTL_VAL	0x004d6968
#define PLL_TEST_CTL_LO_VAL	0x80000000
#define PLL_TEST_CTL_HI_VAL	0x00000001

/* In the cluster's APCS global block */
#define MUX_REG			0x54
#define  MUX_LF			GENMASK(2, 1)
#define  MUX_LF_PLL1_DIV	1
#define  MUX_LF_PLL0_DIV	2
#define  MUX_LF_AUX		3
#define  MUX_HF			GENMASK(4, 3)
#define  MUX_HF_LF		0
#define  MUX_HF_PLL1		1
#define  MUX_HF_PLL0		3

/* CCI PLL */
#define CCI_PLL_MODE		0x00
#define CCI_PLL_L_VAL		0x04
#define CCI_PLL_ALPHA		0x08
#define CCI_PLL_ALPHA_U		0x0c
#define CCI_PLL_USER_CTL	0x10
#define  CCI_PLL_OUTPUTS	GENMASK(3, 0)
#define  CCI_PLL_OUT_MAIN_EARLY	0x9
#define  CCI_PLL_POST_DIV	GENMASK(11, 8)
#define  CCI_PLL_POST_DIV_2	1
#define  CCI_PLL_VCO		GENMASK(21, 20)
#define  CCI_PLL_VCO_500_1000	2
#define  CCI_PLL_ALPHA_EN	BIT(24)
#define CCI_PLL_LOCK_TIMEOUT_US	200

/* CCI mux and divider, in the register at CCI_MUX_OFFSET of the CCI block */
#define CCI_MUX_OFFSET		0x11c
#define  CCI_MUX_LF		GENMASK(2, 1)
#define  CCI_MUX_LF_XO		0
#define  CCI_MUX_LF_AUX		1
#define  CCI_MUX_HF		GENMASK(4, 3)
#define  CCI_MUX_HF_LF		1
#define  CCI_MUX_HF_MAIN	2
#define  CCI_MUX_HF_EARLY	3
#define  CCI_MUX_DIV		GENMASK(6, 5)
#define  CCI_MUX_DIV_1		0
#define  CCI_MUX_DIV_2		1

/*
 * Memory accelerator settings of a cluster, secure registers in its APCS
 * global block: one set up to @low_max Hz, where the rail may be below
 * 0.9 V, and one above.
 */
struct cpu_8994_mem_acc {
	u32 reg[4];
	u32 low[4];
	u32 high[4];
	unsigned long low_max;
};

static const struct cpu_8994_mem_acc cpu_8994_a57_mem_acc = {
	.reg = { 0xf900f084, 0xf900f088, 0xf900f08c, 0xf900f090 },
	.low = { 0x02, 0x02, 0x02, 0x0b },
	.high = { 0x06, 0x06, 0x06, 0x0b },
	.low_max = 633600000,
};

struct cpu_8994_cluster {
	struct clk_hw hw;
	struct regmap *pll;
	struct regmap *glb;
	u32 user_ctl;		/* of the PLL in use at boot */
	struct cpumask cpus;
	struct pm_qos_request qos;
	const struct cpu_8994_mem_acc *mem_acc;
	bool mem_acc_low;
	struct clk *aux;
	u32 parked_mux;
	int parked_pll;
};

#define to_cluster(_hw) container_of(_hw, struct cpu_8994_cluster, hw)

static unsigned int cpu_8994_post_div(u32 user_ctl)
{
	switch (FIELD_GET(PLL_POST_DIV, user_ctl)) {
	case PLL_POST_DIV_2:
		return 2;
	case PLL_POST_DIV_4:
		return 4;
	default:
		return 1;
	}
}

/* The PLL the cluster runs from and its divider, or -ENODEV for neither */
static int cpu_8994_cur_pll(struct cpu_8994_cluster *c, unsigned int *div)
{
	u32 mux, user;
	int n;

	regmap_read(c->glb, MUX_REG, &mux);

	switch (FIELD_GET(MUX_HF, mux)) {
	case MUX_HF_PLL0:
		*div = 1;
		return 0;
	case MUX_HF_PLL1:
		*div = 1;
		return 1;
	case MUX_HF_LF:
		break;
	default:
		return -ENODEV;
	}

	switch (FIELD_GET(MUX_LF, mux)) {
	case MUX_LF_PLL0_DIV:
		n = 0;
		break;
	case MUX_LF_PLL1_DIV:
		n = 1;
		break;
	default:
		return -ENODEV;
	}

	regmap_read(c->pll, PLL_USER_CTL(n), &user);
	*div = cpu_8994_post_div(user);
	return n;
}

static unsigned long cpu_8994_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct cpu_8994_cluster *c = to_cluster(hw);
	unsigned int div;
	u32 l;
	int n;

	n = cpu_8994_cur_pll(c, &div);
	if (n < 0)
		return parent_rate;

	regmap_read(c->pll, PLL_L_VAL(n), &l);
	return (l & PLL_L_VAL_MASK) * parent_rate / div;
}

/* The L value and post-divider for a rate, and the rate they give */
static unsigned long cpu_8994_config(unsigned long rate, unsigned long xo,
				     u32 *l, unsigned int *div)
{
	unsigned int d;

	for (d = 1; d <= 4; d *= 2) {
		unsigned long vco = rate * d;

		if (vco + xo / 2 < PLL_VCO_MIN || vco > PLL_VCO_MAX)
			continue;

		*l = DIV_ROUND_CLOSEST(vco, xo);
		*div = d;
		return *l * xo / d;
	}

	return 0;
}

static int cpu_8994_determine_rate(struct clk_hw *hw,
				   struct clk_rate_request *req)
{
	unsigned long rate;
	unsigned int div;
	u32 l;

	rate = cpu_8994_config(req->rate, req->best_parent_rate, &l, &div);
	if (!rate)
		return -EINVAL;

	req->rate = rate;
	return 0;
}

static void cpu_8994_pll_disable(struct cpu_8994_cluster *c, unsigned int n)
{
	regmap_clear_bits(c->pll, PLL_MODE(n), PLL_OUTCTRL);
	udelay(1);
	regmap_clear_bits(c->pll, PLL_MODE(n), PLL_RESET_N | PLL_BYPASSNL);
}

static bool cpu_8994_pll_locked(struct cpu_8994_cluster *c, unsigned int n)
{
	u32 mode;

	regmap_read(c->pll, PLL_MODE(n), &mode);
	return mode & PLL_LOCK_DET;
}

static int cpu_8994_pll_enable(struct cpu_8994_cluster *c, unsigned int n,
			       u32 l, unsigned int div)
{
	u32 user = c->user_ctl, mode;
	int ret;

	cpu_8994_pll_disable(c, n);

	user &= ~(PLL_POST_DIV | PLL_PRE_DIV | PLL_MN_EN);
	user |= PLL_MAIN_OUT | PLL_EARLY_OUT;
	user |= FIELD_PREP(PLL_POST_DIV,
			   div == 4 ? PLL_POST_DIV_4 : PLL_POST_DIV_2);
	regmap_write(c->pll, PLL_USER_CTL(n), user);

	regmap_clear_bits(c->pll, PLL_MODE(n), PLL_APC_PDN);
	regmap_write(c->pll, PLL_ALPHA(n), 0);
	regmap_write(c->pll, PLL_CONFIG_CTL(n), PLL_CONFIG_CTL_VAL);
	regmap_write(c->pll, PLL_TEST_CTL_LO(n), PLL_TEST_CTL_LO_VAL);
	regmap_write(c->pll, PLL_TEST_CTL_HI(n), PLL_TEST_CTL_HI_VAL);
	regmap_write(c->pll, PLL_L_VAL(n), l);

	/* At least 5 us between leaving bypass and leaving reset */
	regmap_set_bits(c->pll, PLL_MODE(n), PLL_BYPASSNL);
	usleep_range(10, 20);
	regmap_set_bits(c->pll, PLL_MODE(n), PLL_RESET_N);

	/*
	 * The lock detector can report a transient lock about 16 us out of
	 * reset: wait past it, and check the lock twice, as the vendor
	 * driver does.
	 */
	fsleep(200);
	ret = regmap_read_poll_timeout(c->pll, PLL_MODE(n), mode,
				       mode & PLL_LOCK_DET, 1, 2000);
	if (!ret) {
		udelay(1);
		if (!cpu_8994_pll_locked(c, n))
			ret = -ETIMEDOUT;
	}
	if (ret) {
		pr_err("%s: PLL%u did not lock for L=%u\n",
		       clk_hw_get_name(&c->hw), n, l);
		cpu_8994_pll_disable(c, n);
		return ret;
	}

	regmap_set_bits(c->pll, PLL_MODE(n), PLL_OUTCTRL);
	udelay(1);

	return 0;
}

static int cpu_8994_set_mem_acc(struct cpu_8994_cluster *c, bool low)
{
	const struct cpu_8994_mem_acc *acc = c->mem_acc;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(acc->reg); i++) {
		ret = qcom_scm_io_writel(acc->reg[i],
					 low ? acc->low[i] : acc->high[i]);
		if (ret)
			return ret;
	}
	c->mem_acc_low = low;

	return 0;
}

static int cpu_8994_switch(struct cpu_8994_cluster *c, u32 l,
			   unsigned int div, unsigned long rate)
{
	bool low = c->mem_acc && rate <= c->mem_acc->low_max;
	unsigned int old_div;
	int old, new, ret;
	u32 mux;

	old = cpu_8994_cur_pll(c, &old_div);
	new = old == 0 ? 1 : 0;

	ret = cpu_8994_pll_enable(c, new, l, div);
	if (ret)
		return ret;

	/* Up: the rail has been raised already, the clock goes up next */
	if (c->mem_acc && !low && c->mem_acc_low) {
		ret = cpu_8994_set_mem_acc(c, false);
		if (ret) {
			cpu_8994_pll_disable(c, new);
			return ret;
		}
	}

	if (div == 1) {
		regmap_update_bits(c->glb, MUX_REG, MUX_HF,
				   FIELD_PREP(MUX_HF, new ? MUX_HF_PLL1 :
							    MUX_HF_PLL0));
		/*
		 * Nothing runs from the low frequency mux now, but a mux gets
		 * off a clock only while that runs, and this one is on one of
		 * the PLLs. Both do now.
		 */
		if (c->aux) {
			udelay(1);
			regmap_update_bits(c->glb, MUX_REG, MUX_LF,
					   FIELD_PREP(MUX_LF, MUX_LF_AUX));
		}
	} else {
		/*
		 * The low frequency mux first: while the high frequency mux
		 * is on a PLL nothing runs from it, and while it is on the
		 * low frequency mux this is the switch itself.
		 */
		regmap_update_bits(c->glb, MUX_REG, MUX_LF,
				   FIELD_PREP(MUX_LF, new ? MUX_LF_PLL1_DIV :
							    MUX_LF_PLL0_DIV));
		regmap_read(c->glb, MUX_REG, &mux);
		if (FIELD_GET(MUX_HF, mux) != MUX_HF_LF) {
			udelay(1);
			regmap_update_bits(c->glb, MUX_REG, MUX_HF,
					   FIELD_PREP(MUX_HF, MUX_HF_LF));
		}
	}
	udelay(5);

	if (old >= 0)
		cpu_8994_pll_disable(c, old);

	/* Down: the clock is down, the rail is lowered next */
	if (c->mem_acc && low && !c->mem_acc_low)
		return cpu_8994_set_mem_acc(c, true);

	return 0;
}

/*
 * The last CPU of the cluster is on its way down. One of the two muxes changes
 * over: with the high frequency mux on a PLL the other one is on the aux clock
 * since the rate was set. As the firmware left them it may be on a PLL that is
 * off: the cluster stays up then until the rate has changed.
 */
static bool cpu_8994_park(void *data)
{
	struct cpu_8994_cluster *c = data;
	unsigned int div;

	c->parked_pll = cpu_8994_cur_pll(c, &div);
	if (c->parked_pll < 0)
		return false;

	regmap_read(c->glb, MUX_REG, &c->parked_mux);
	if (FIELD_GET(MUX_HF, c->parked_mux) == MUX_HF_LF)
		regmap_update_bits(c->glb, MUX_REG, MUX_LF,
				   FIELD_PREP(MUX_LF, MUX_LF_AUX));
	else if (FIELD_GET(MUX_LF, c->parked_mux) == MUX_LF_AUX)
		regmap_update_bits(c->glb, MUX_REG, MUX_HF,
				   FIELD_PREP(MUX_HF, MUX_HF_LF));
	else
		return false;
	udelay(5);

	cpu_8994_pll_disable(c, c->parked_pll);

	return true;
}

/* The first one is back */
static void cpu_8994_unpark(void *data)
{
	struct cpu_8994_cluster *c = data;
	unsigned int n = c->parked_pll;
	int i;

	regmap_set_bits(c->pll, PLL_MODE(n), PLL_BYPASSNL);
	udelay(10);
	regmap_set_bits(c->pll, PLL_MODE(n), PLL_RESET_N);
	/* As in cpu_8994_pll_enable() */
	udelay(200);
	for (i = 0; i < 2000 && !cpu_8994_pll_locked(c, n); i++)
		udelay(1);
	udelay(1);
	if (!cpu_8994_pll_locked(c, n))
		panic("%s: PLL%u did not lock again\n",
		      clk_hw_get_name(&c->hw), n);
	regmap_set_bits(c->pll, PLL_MODE(n), PLL_OUTCTRL);
	udelay(1);

	if (FIELD_GET(MUX_HF, c->parked_mux) == MUX_HF_LF)
		regmap_update_bits(c->glb, MUX_REG, MUX_LF,
				   c->parked_mux & MUX_LF);
	else
		regmap_update_bits(c->glb, MUX_REG, MUX_HF,
				   c->parked_mux & MUX_HF);
	udelay(5);
}

static const struct msm8994_cluster_clk_ops cpu_8994_park_ops = {
	.park = cpu_8994_park,
	.unpark = cpu_8994_unpark,
};

static void cpu_8994_wake(void *unused)
{
}

static int cpu_8994_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct cpu_8994_cluster *c = to_cluster(hw);
	unsigned int cpu = cpumask_first(&c->cpus);
	unsigned int div;
	int ret;
	u32 l;

	if (cpu_8994_config(rate, parent_rate, &l, &div) != rate)
		return -EINVAL;

	/* The cluster has to be there, its CPUs may sleep */
	if (msm8994_cluster_hold(cpu)) {
		ret = cpu_8994_switch(c, l, div, rate);
		msm8994_cluster_release(cpu);
		return ret;
	}

	/* Keep the cluster's cores out of power collapse across the switch */
	cpu_latency_qos_add_request(&c->qos, 0);
	on_each_cpu_mask(&c->cpus, cpu_8994_wake, NULL, true);

	ret = cpu_8994_switch(c, l, div, rate);

	cpu_latency_qos_remove_request(&c->qos);

	return ret;
}

static const struct clk_ops cpu_8994_ops = {
	.recalc_rate = cpu_8994_recalc_rate,
	.determine_rate = cpu_8994_determine_rate,
	.set_rate = cpu_8994_set_rate,
};

struct cpu_8994_cci {
	struct clk_hw hw;
	struct regmap *pll;
	phys_addr_t mux;
	struct clk *aux;
};

#define to_cci(_hw) container_of(_hw, struct cpu_8994_cci, hw)

/* VCO 19.2 MHz * (L + alpha / 2^32), from the early or the main output */
static const struct cpu_8994_cci_rate {
	unsigned long rate;
	u32 l;
	u32 alpha;
	u32 hf;
} cpu_8994_cci_rates[] = {
	{ 300000000, 31, 0x40000000, CCI_MUX_HF_MAIN },
	{ 384000000, 40, 0, CCI_MUX_HF_MAIN },
	{ 537600000, 28, 0, CCI_MUX_HF_EARLY },
	{ 600000000, 31, 0x40000000, CCI_MUX_HF_EARLY },
	{ 729600000, 38, 0, CCI_MUX_HF_EARLY },
	{ 787200000, 41, 0, CCI_MUX_HF_EARLY },
};

static int cpu_8994_cci_mux_read(struct cpu_8994_cci *cci, u32 *val)
{
	return qcom_scm_io_readl(cci->mux, val);
}

static int cpu_8994_cci_mux_write(struct cpu_8994_cci *cci, u32 mask, u32 val)
{
	u32 mux;
	int ret;

	ret = qcom_scm_io_readl(cci->mux, &mux);
	if (ret)
		return ret;
	if ((mux & mask) == val)
		return 0;
	mux = (mux & ~mask) | val;
	ret = qcom_scm_io_writel(cci->mux, mux);
	udelay(5);

	return ret;
}

static unsigned long cpu_8994_cci_vco(struct cpu_8994_cci *cci,
				      unsigned long xo)
{
	u32 l, alo, ahi, user;
	u64 alpha = 0;

	regmap_read(cci->pll, CCI_PLL_L_VAL, &l);
	regmap_read(cci->pll, CCI_PLL_USER_CTL, &user);
	if (user & CCI_PLL_ALPHA_EN) {
		regmap_read(cci->pll, CCI_PLL_ALPHA, &alo);
		regmap_read(cci->pll, CCI_PLL_ALPHA_U, &ahi);
		/* 40-bit alpha; the top 32 bits are the fraction */
		alpha = ((u64)(ahi & 0xff) << 32 | alo) >> 8;
	}

	return xo * l + ((xo * alpha) >> 32);
}

static unsigned long cpu_8994_cci_recalc_rate(struct clk_hw *hw,
					      unsigned long parent_rate)
{
	struct cpu_8994_cci *cci = to_cci(hw);
	unsigned long rate;
	u32 mux, user;

	if (cpu_8994_cci_mux_read(cci, &mux))
		return 0;

	switch (FIELD_GET(CCI_MUX_HF, mux)) {
	case CCI_MUX_HF_EARLY:
		rate = cpu_8994_cci_vco(cci, parent_rate);
		break;
	case CCI_MUX_HF_MAIN:
		regmap_read(cci->pll, CCI_PLL_USER_CTL, &user);
		rate = cpu_8994_cci_vco(cci, parent_rate) /
		       cpu_8994_post_div(user);
		break;
	default:
		if (FIELD_GET(CCI_MUX_LF, mux) == CCI_MUX_LF_XO)
			rate = parent_rate;
		else
			rate = clk_get_rate(cci->aux);
		break;
	}

	return rate / (FIELD_GET(CCI_MUX_DIV, mux) + 1);
}

static const struct cpu_8994_cci_rate *cpu_8994_cci_find(unsigned long rate)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cpu_8994_cci_rates); i++)
		if (cpu_8994_cci_rates[i].rate >= rate)
			return &cpu_8994_cci_rates[i];

	return &cpu_8994_cci_rates[ARRAY_SIZE(cpu_8994_cci_rates) - 1];
}

static int cpu_8994_cci_determine_rate(struct clk_hw *hw,
				       struct clk_rate_request *req)
{
	req->rate = cpu_8994_cci_find(req->rate)->rate;

	return 0;
}

static bool cpu_8994_cci_vco_is(struct cpu_8994_cci *cci,
				const struct cpu_8994_cci_rate *r)
{
	u32 mode, l, alo, ahi, user;

	regmap_read(cci->pll, CCI_PLL_MODE, &mode);
	regmap_read(cci->pll, CCI_PLL_L_VAL, &l);
	regmap_read(cci->pll, CCI_PLL_ALPHA, &alo);
	regmap_read(cci->pll, CCI_PLL_ALPHA_U, &ahi);
	regmap_read(cci->pll, CCI_PLL_USER_CTL, &user);

	if (!(mode & PLL_LOCK_DET) || !(mode & PLL_OUTCTRL) || l != r->l)
		return false;
	if ((user & CCI_PLL_OUTPUTS) != CCI_PLL_OUT_MAIN_EARLY ||
	    FIELD_GET(CCI_PLL_POST_DIV, user) != CCI_PLL_POST_DIV_2)
		return false;
	if (!(user & CCI_PLL_ALPHA_EN))
		return !r->alpha;

	return alo == (r->alpha << 8) && (ahi & 0xff) == r->alpha >> 24;
}

static int cpu_8994_cci_relock(struct cpu_8994_cci *cci,
			       const struct cpu_8994_cci_rate *r)
{
	u32 user, mode;
	int ret;

	regmap_clear_bits(cci->pll, CCI_PLL_MODE, PLL_OUTCTRL);
	regmap_clear_bits(cci->pll, CCI_PLL_MODE, PLL_RESET_N | PLL_BYPASSNL);

	regmap_write(cci->pll, CCI_PLL_L_VAL, r->l);
	regmap_write(cci->pll, CCI_PLL_ALPHA, r->alpha << 8);
	regmap_write(cci->pll, CCI_PLL_ALPHA_U, r->alpha >> 24);

	regmap_read(cci->pll, CCI_PLL_USER_CTL, &user);
	user &= ~(CCI_PLL_OUTPUTS | CCI_PLL_POST_DIV | CCI_PLL_VCO |
		  CCI_PLL_ALPHA_EN);
	user |= CCI_PLL_OUT_MAIN_EARLY |
		FIELD_PREP(CCI_PLL_POST_DIV, CCI_PLL_POST_DIV_2) |
		FIELD_PREP(CCI_PLL_VCO, CCI_PLL_VCO_500_1000);
	if (r->alpha)
		user |= CCI_PLL_ALPHA_EN;
	regmap_write(cci->pll, CCI_PLL_USER_CTL, user);

	regmap_set_bits(cci->pll, CCI_PLL_MODE, PLL_BYPASSNL);
	udelay(5);
	regmap_set_bits(cci->pll, CCI_PLL_MODE, PLL_RESET_N);

	ret = regmap_read_poll_timeout_atomic(cci->pll, CCI_PLL_MODE, mode,
					      mode & PLL_LOCK_DET, 1,
					      CCI_PLL_LOCK_TIMEOUT_US);
	if (ret)
		return ret;

	regmap_set_bits(cci->pll, CCI_PLL_MODE, PLL_OUTCTRL);

	return 0;
}

/*
 * Whatever the CPUs fetch and write back goes through the CCI. XO is 15 to 40
 * times slower than what they count on, for as long as the PLL takes to lock and
 * longer if something else gets this CPU: use the aux clock, as the vendor driver
 * does. The rail is good for the higher of the old and the new rate. If the aux
 * clock is above both, half of it is not.
 */
static int cpu_8994_cci_park(struct cpu_8994_cci *cci, unsigned long rate)
{
	u32 lf = CCI_MUX_LF_XO, div = CCI_MUX_DIV_1;
	int ret;

	if (cci->aux) {
		lf = CCI_MUX_LF_AUX;
		if (max(rate, clk_hw_get_rate(&cci->hw)) <
		    clk_get_rate(cci->aux))
			div = CCI_MUX_DIV_2;
	}

	/* The low frequency mux first, then the divider and the switch */
	ret = cpu_8994_cci_mux_write(cci, CCI_MUX_LF,
				     FIELD_PREP(CCI_MUX_LF, lf));
	if (ret)
		return ret;
	ret = cpu_8994_cci_mux_write(cci, CCI_MUX_DIV,
				     FIELD_PREP(CCI_MUX_DIV, div));
	if (ret)
		return ret;

	return cpu_8994_cci_mux_write(cci, CCI_MUX_HF,
				      FIELD_PREP(CCI_MUX_HF, CCI_MUX_HF_LF));
}

static int cpu_8994_cci_set_rate(struct clk_hw *hw, unsigned long rate,
				 unsigned long parent_rate)
{
	struct cpu_8994_cci *cci = to_cci(hw);
	const struct cpu_8994_cci_rate *r = cpu_8994_cci_find(rate);
	int ret;

	if (r->rate != rate)
		return -EINVAL;

	if (!cpu_8994_cci_vco_is(cci, r)) {
		ret = cpu_8994_cci_park(cci, rate);
		if (ret)
			return ret;

		ret = cpu_8994_cci_relock(cci, r);
		if (ret) {
			/*
			 * The clock core keeps this to itself and the rail goes
			 * down as if it had worked: stay where that is enough.
			 */
			pr_err("%s: PLL did not lock for L=%u\n",
			       clk_hw_get_name(hw), r->l);
			if (cci->aux)
				cpu_8994_cci_mux_write(cci, CCI_MUX_DIV,
						FIELD_PREP(CCI_MUX_DIV,
							   CCI_MUX_DIV_2));
			return ret;
		}
	}

	/* The divider last: undivided the aux clock may be too fast */
	ret = cpu_8994_cci_mux_write(cci, CCI_MUX_HF,
				     FIELD_PREP(CCI_MUX_HF, r->hf));
	if (ret)
		return ret;

	return cpu_8994_cci_mux_write(cci, CCI_MUX_DIV,
				      FIELD_PREP(CCI_MUX_DIV, CCI_MUX_DIV_1));
}

static const struct clk_ops cpu_8994_cci_ops = {
	.recalc_rate = cpu_8994_cci_recalc_rate,
	.determine_rate = cpu_8994_cci_determine_rate,
	.set_rate = cpu_8994_cci_set_rate,
};

static const struct regmap_config cpu_8994_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = 0xffc,
	.fast_io = true,
};

static const char * const cpu_8994_names[] = { "a53_clk", "a57_clk" };

/* The CPUs whose clock is the cluster clock with index @idx */
static void cpu_8994_get_cpus(struct device *dev, unsigned int idx,
			      struct cpumask *cpus)
{
	struct of_phandle_args args;
	unsigned int cpu;

	for_each_possible_cpu(cpu) {
		struct device_node *np = of_cpu_device_node_get(cpu);

		if (!np)
			continue;

		if (!of_parse_phandle_with_args(np, "clocks", "#clock-cells",
						0, &args)) {
			if (args.np == dev->of_node && args.args_count == 1 &&
			    args.args[0] == idx)
				cpumask_set_cpu(cpu, cpus);
			of_node_put(args.np);
		}
		of_node_put(np);
	}
}

/* The CCI clock, when the CCI PLL and CCI blocks are described */
static int cpu_8994_cci_register(struct platform_device *pdev,
				 const struct clk_parent_data *xo,
				 struct clk_hw_onecell_data *data)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "cci_clk",
		.parent_data = xo,
		.num_parents = 1,
		.ops = &cpu_8994_cci_ops,
		.flags = CLK_IS_CRITICAL | CLK_GET_RATE_NOCACHE,
	};
	struct cpu_8994_cci *cci;
	struct resource *res;
	void __iomem *base;
	int ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	if (!res)
		return 0;

	cci = devm_kzalloc(dev, sizeof(*cci), GFP_KERNEL);
	if (!cci)
		return -ENOMEM;
	cci->mux = res->start + CCI_MUX_OFFSET;

	base = devm_platform_ioremap_resource(pdev, 3);
	if (IS_ERR(base))
		return PTR_ERR(base);
	cci->pll = devm_regmap_init_mmio(dev, base, &cpu_8994_regmap_config);
	if (IS_ERR(cci->pll))
		return PTR_ERR(cci->pll);

	/* It has to run whenever the PLL relocks */
	cci->aux = devm_clk_get_optional_enabled(dev, "aux");
	if (IS_ERR(cci->aux))
		return dev_err_probe(dev, PTR_ERR(cci->aux), "no aux clock\n");

	cci->hw.init = &init;
	ret = devm_clk_hw_register(dev, &cci->hw);
	if (ret)
		return ret;

	data->hws[data->num++] = &cci->hw;
	dev_info(dev, "CCI at %lu Hz\n", clk_hw_get_rate(&cci->hw));

	return 0;
}

static int cpu_8994_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_parent_data xo = { .fw_name = "xo" };
	struct clk_hw_onecell_data *data;
	unsigned int i;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	data = devm_kzalloc(dev, struct_size(data, hws,
					     ARRAY_SIZE(cpu_8994_names) + 1),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num = ARRAY_SIZE(cpu_8994_names);

	for (i = 0; i < ARRAY_SIZE(cpu_8994_names); i++) {
		struct clk_init_data init = {
			.name = cpu_8994_names[i],
			.parent_data = &xo,
			.num_parents = 1,
			.ops = &cpu_8994_ops,
			.flags = CLK_IS_CRITICAL,
		};
		struct cpu_8994_cluster *c;
		void __iomem *base;
		unsigned int div;
		int n;

		c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
		if (!c)
			return -ENOMEM;

		base = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(base))
			return PTR_ERR(base);
		c->pll = devm_regmap_init_mmio(dev, base,
					       &cpu_8994_regmap_config);
		if (IS_ERR(c->pll))
			return PTR_ERR(c->pll);

		/*
		 * Cluster 0's muxes are in the APCS global block that also
		 * holds the IPC mailbox; cluster 1's block is ours alone.
		 */
		if (i == 0) {
			c->glb = syscon_regmap_lookup_by_phandle(dev->of_node,
								 "qcom,apcs");
		} else {
			base = devm_platform_ioremap_resource(pdev, 2);
			if (IS_ERR(base))
				return PTR_ERR(base);
			c->glb = devm_regmap_init_mmio(dev, base,
						       &cpu_8994_regmap_config);
		}
		if (IS_ERR(c->glb))
			return PTR_ERR(c->glb);

		n = cpu_8994_cur_pll(c, &div);
		if (n < 0)
			return dev_err_probe(dev, n, "%s is not on a PLL\n",
					     cpu_8994_names[i]);
		regmap_read(c->pll, PLL_USER_CTL(n), &c->user_ctl);
		cpu_8994_get_cpus(dev, i, &c->cpus);

		c->hw.init = &init;
		ret = devm_clk_hw_register(dev, &c->hw);
		if (ret)
			return ret;
		data->hws[i] = &c->hw;

		if (i == 1) {
			c->mem_acc = of_device_get_match_data(dev);
			if (c->mem_acc) {
				ret = cpu_8994_set_mem_acc(c,
						clk_hw_get_rate(&c->hw) <=
						c->mem_acc->low_max);
				if (ret)
					return dev_err_probe(dev, ret,
						"cannot set the mem-acc\n");
			}

			/* Something has to keep running to park on */
			c->aux = devm_clk_get_optional_enabled(dev, "aux");
			if (IS_ERR(c->aux))
				return dev_err_probe(dev, PTR_ERR(c->aux),
						     "no aux clock\n");
			if (c->aux)
				msm8994_cluster_set_clk(cpumask_first(&c->cpus),
							&cpu_8994_park_ops, c);
		}
	}

	ret = cpu_8994_cci_register(pdev, &xo, data);
	if (ret)
		return ret;

	/* The CPUs need their supplies until the very end of a suspend */
	dev_pm_syscore_device(dev, true);

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, data);
}

static const struct of_device_id cpu_8994_match[] = {
	/* The memory accelerator of the MSM8992 stays as the firmware set it */
	{ .compatible = "qcom,msm8992-cpucc" },
	{ .compatible = "qcom,msm8994-cpucc", .data = &cpu_8994_a57_mem_acc },
	{ }
};
MODULE_DEVICE_TABLE(of, cpu_8994_match);

static struct platform_driver cpu_8994_driver = {
	.probe = cpu_8994_probe,
	.driver = {
		.name = "qcom-msm8994-cpucc",
		.of_match_table = cpu_8994_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(cpu_8994_driver);

MODULE_DESCRIPTION("Qualcomm MSM8994 CPU clock driver");
MODULE_LICENSE("GPL");
