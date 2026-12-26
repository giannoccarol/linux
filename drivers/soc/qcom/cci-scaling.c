// SPDX-License-Identifier: GPL-2.0-only
/*
 * CCI clock scaling on MSM8994: the CCI runs at the higher of the rates
 * that the current frequencies of the CPU clusters map to, and votes on
 * the power domain of the rail it shares with a cluster for the level its
 * rate needs.
 *
 * Without that vote the rail goes as low as the cluster can bear, which is too
 * low for the CCI at the rate that the boot loader leaves it at: cpufreq waits
 * for this driver, and nobody can take it away again.
 */

#include <linux/clk.h>
#include <linux/cpufreq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#define CCI_MAX_CLUSTERS	2

struct cci_map {
	unsigned int cpu;
	unsigned int khz;	/* What the last transition went to */
	u32 *pairs;		/* CPU kHz, CCI kHz */
	int num;
};

struct cci_scaling {
	struct device *dev;
	struct clk *clk;
	u32 *levels;		/* CCI kHz, level */
	int num_levels;
	struct cci_map maps[CCI_MAX_CLUSTERS];
	int num_maps;
	unsigned long cur_khz;
	unsigned int cur_level;
	struct notifier_block nb;
	struct work_struct work;
	struct mutex lock;
};

static u32 cci_lookup(const u32 *pairs, int num, u32 key)
{
	int i;

	for (i = 0; i < num; i += 2)
		if (pairs[i] >= key)
			return pairs[i + 1];

	return pairs[num - 1];
}

static unsigned int cci_cluster_khz(const struct cci_map *map)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get(map->cpu);
	unsigned int khz = 0;

	if (!policy)
		return 0;
	if (!cpumask_empty(policy->cpus))
		khz = READ_ONCE(map->khz) ?: policy->cur;
	cpufreq_cpu_put(policy);

	return khz;
}

static int cci_scaling_update(struct cci_scaling *cs)
{
	unsigned long target = 0;
	unsigned int level, khz;
	int i, ret;

	for (i = 0; i < cs->num_maps; i++) {
		khz = cci_cluster_khz(&cs->maps[i]);
		if (khz)
			target = max_t(unsigned long, target,
				       cci_lookup(cs->maps[i].pairs,
						  cs->maps[i].num, khz));
	}
	guard(mutex)(&cs->lock);

	/*
	 * Before cpufreq has a frequency the cluster on this rail does not vote
	 * either: keep the rate, at a level that is enough for both.
	 */
	if (target) {
		level = cci_lookup(cs->levels, cs->num_levels, target);
	} else {
		target = cs->cur_khz;
		level = cs->levels[cs->num_levels - 1];
	}

	/*
	 * Up: the rail first, then the clock; down: the reverse.  A vote that
	 * fails leaves cur_level as it was and is tried again on the next
	 * transition.
	 */
	if (target > cs->cur_khz) {
		ret = dev_pm_genpd_set_performance_state(cs->dev, level);
		if (ret)
			return ret;
		cs->cur_level = level;
		ret = clk_set_rate(cs->clk, target * 1000);
		if (ret) {
			dev_err_ratelimited(cs->dev, "CCI to %lu kHz failed: %d\n",
					    target, ret);
			return ret;
		}
		cs->cur_khz = target;
		return 0;
	}

	if (target < cs->cur_khz) {
		ret = clk_set_rate(cs->clk, target * 1000);
		if (ret) {
			dev_err_ratelimited(cs->dev, "CCI to %lu kHz failed: %d\n",
					    target, ret);
			return ret;
		}
		cs->cur_khz = target;
	}

	if (level != cs->cur_level) {
		ret = dev_pm_genpd_set_performance_state(cs->dev, level);
		if (ret)
			return ret;
		cs->cur_level = level;
	}

	return 0;
}

static void cci_scaling_work(struct work_struct *work)
{
	cci_scaling_update(container_of(work, struct cci_scaling, work));
}

static int cci_scaling_notifier(struct notifier_block *nb, unsigned long event,
				void *data)
{
	struct cci_scaling *cs = container_of(nb, struct cci_scaling, nb);
	struct cpufreq_freqs *freqs = data;
	int i;

	if (event != CPUFREQ_POSTCHANGE)
		return NOTIFY_OK;

	/* The policy has the old frequency until all of these have run */
	for (i = 0; i < cs->num_maps; i++)
		if (cpumask_test_cpu(cs->maps[i].cpu,
				     freqs->policy->related_cpus))
			WRITE_ONCE(cs->maps[i].khz, freqs->new);
	queue_work(system_highpri_wq, &cs->work);

	return NOTIFY_OK;
}

static int cci_read_pairs(struct device *dev, const char *prop, u32 **pairs)
{
	int n = of_property_count_u32_elems(dev->of_node, prop);

	if (n < 2 || n % 2)
		return -EINVAL;
	*pairs = devm_kcalloc(dev, n, sizeof(u32), GFP_KERNEL);
	if (!*pairs)
		return -ENOMEM;
	of_property_read_u32_array(dev->of_node, prop, *pairs, n);

	return n;
}

static int cci_scaling_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cci_scaling *cs;
	char prop[32];
	u32 cpus[CCI_MAX_CLUSTERS];
	int i, n, ret;

	cs = devm_kzalloc(dev, sizeof(*cs), GFP_KERNEL);
	if (!cs)
		return -ENOMEM;
	cs->dev = dev;
	mutex_init(&cs->lock);
	INIT_WORK(&cs->work, cci_scaling_work);

	cs->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(cs->clk))
		return dev_err_probe(dev, PTR_ERR(cs->clk), "no CCI clock\n");

	cs->num_levels = cci_read_pairs(dev, "qcom,cci-levels", &cs->levels);
	if (cs->num_levels < 0)
		return dev_err_probe(dev, cs->num_levels, "bad qcom,cci-levels\n");

	n = of_property_count_u32_elems(dev->of_node, "qcom,cpus");
	if (n < 1 || n > CCI_MAX_CLUSTERS)
		return dev_err_probe(dev, -EINVAL, "bad qcom,cpus\n");
	of_property_read_u32_array(dev->of_node, "qcom,cpus", cpus, n);
	for (i = 0; i < n; i++) {
		snprintf(prop, sizeof(prop), "qcom,cpu%u-cci-map", cpus[i]);
		cs->maps[i].cpu = cpus[i];
		cs->maps[i].num = cci_read_pairs(dev, prop, &cs->maps[i].pairs);
		if (cs->maps[i].num < 0)
			return dev_err_probe(dev, cs->maps[i].num, "bad %s\n", prop);
	}
	cs->num_maps = n;

	/* The vote only counts while the device is resumed */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	cs->cur_khz = clk_get_rate(cs->clk) / 1000;

	ret = cci_scaling_update(cs);
	if (ret) {
		pm_runtime_put(dev);
		return dev_err_probe(dev, ret, "no vote for the rail\n");
	}

	cs->nb.notifier_call = cci_scaling_notifier;
	ret = cpufreq_register_notifier(&cs->nb, CPUFREQ_TRANSITION_NOTIFIER);
	if (ret) {
		pm_runtime_put(dev);
		return ret;
	}

	/* For what cpufreq did in the meantime, should it be there already */
	queue_work(system_highpri_wq, &cs->work);

	return 0;
}

static const struct of_device_id cci_scaling_of_match[] = {
	{ .compatible = "qcom,msm8994-cci-scaling" },
	{ }
};
MODULE_DEVICE_TABLE(of, cci_scaling_of_match);

static struct platform_driver cci_scaling_driver = {
	.probe = cci_scaling_probe,
	.driver = {
		.name = "qcom-cci-scaling",
		.of_match_table = cci_scaling_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(cci_scaling_driver);

MODULE_DESCRIPTION("Qualcomm MSM8994 CCI clock scaling");
MODULE_LICENSE("GPL");
