// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimum performance levels for power domains at low temperature: while
 * any listed thermal zone is at or below the trigger temperature, each
 * domain is held on at its floor level, until all zones are at or above
 * the release temperature.
 */

#include <linux/limits.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define COLD_FLOOR_POLL_MS	1000
/* Further than this from the trigger there is time */
#define COLD_FLOOR_FAR_MC	15000
#define COLD_FLOOR_POLL_FAR_MS	10000

struct cold_floor {
	struct device *dev;
	struct dev_pm_domain_list *pds;
	u32 *levels;
	struct thermal_zone_device **tzs;
	int num_tzs;
	u32 trigger;
	u32 release;
	bool active;
	struct delayed_work work;
};

static void cold_floor_release(struct cold_floor *cf, int num)
{
	int i;

	for (i = 0; i < num; i++) {
		dev_pm_genpd_set_performance_state(cf->pds->pd_devs[i], 0);
		pm_runtime_put(cf->pds->pd_devs[i]);
	}
}

static int cold_floor_hold(struct cold_floor *cf)
{
	struct device *pd;
	int i, ret;

	for (i = 0; i < cf->pds->num_pds; i++) {
		pd = cf->pds->pd_devs[i];
		ret = pm_runtime_resume_and_get(pd);
		if (ret)
			goto err;
		ret = dev_pm_genpd_set_performance_state(pd, cf->levels[i]);
		if (ret) {
			pm_runtime_put(pd);
			goto err;
		}
	}

	return 0;

err:
	cold_floor_release(cf, i);
	return ret;
}

static void cold_floor_work(struct work_struct *work)
{
	struct cold_floor *cf = container_of(to_delayed_work(work),
					     struct cold_floor, work);
	unsigned int delay_ms = COLD_FLOOR_POLL_MS;
	int i, temp, min = INT_MAX;

	for (i = 0; i < cf->num_tzs; i++)
		if (!thermal_zone_get_temp(cf->tzs[i], &temp) && temp < min)
			min = temp;

	if (min != INT_MAX) {
		if (!cf->active && min <= (int)cf->trigger) {
			if (!cold_floor_hold(cf)) {
				cf->active = true;
				dev_info(cf->dev, "floors on at %d mC\n", min);
			}
		} else if (cf->active && min >= (int)cf->release) {
			cold_floor_release(cf, cf->pds->num_pds);
			cf->active = false;
			dev_info(cf->dev, "floors off at %d mC\n", min);
		}
		if (min > (int)cf->release + COLD_FLOOR_FAR_MC)
			delay_ms = COLD_FLOOR_POLL_FAR_MS;
	}

	queue_delayed_work(system_freezable_power_efficient_wq, &cf->work,
			   msecs_to_jiffies(delay_ms));
}

static int cold_floor_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_attach_data pd_data = { 0 };
	const char **pd_names, **tz_names;
	struct cold_floor *cf;
	int i, n, ret;

	cf = devm_kzalloc(dev, sizeof(*cf), GFP_KERNEL);
	if (!cf)
		return -ENOMEM;
	cf->dev = dev;

	n = of_property_count_strings(dev->of_node, "power-domain-names");
	if (n <= 0)
		return dev_err_probe(dev, -EINVAL, "no power-domain-names\n");
	pd_names = devm_kcalloc(dev, n, sizeof(*pd_names), GFP_KERNEL);
	cf->levels = devm_kcalloc(dev, n, sizeof(*cf->levels), GFP_KERNEL);
	if (!pd_names || !cf->levels)
		return -ENOMEM;
	of_property_read_string_array(dev->of_node, "power-domain-names", pd_names, n);
	ret = of_property_read_u32_array(dev->of_node, "qcom,floor-levels", cf->levels, n);
	if (ret)
		return dev_err_probe(dev, ret, "need one floor level per power domain\n");

	pd_data.pd_names = pd_names;
	pd_data.num_pd_names = n;
	ret = devm_pm_domain_attach_list(dev, &pd_data, &cf->pds);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to attach power domains\n");

	cf->num_tzs = of_property_count_strings(dev->of_node, "qcom,thermal-zones");
	if (cf->num_tzs <= 0)
		return dev_err_probe(dev, -EINVAL, "no qcom,thermal-zones\n");
	tz_names = devm_kcalloc(dev, cf->num_tzs, sizeof(*tz_names), GFP_KERNEL);
	cf->tzs = devm_kcalloc(dev, cf->num_tzs, sizeof(*cf->tzs), GFP_KERNEL);
	if (!tz_names || !cf->tzs)
		return -ENOMEM;
	of_property_read_string_array(dev->of_node, "qcom,thermal-zones", tz_names,
				      cf->num_tzs);
	for (i = 0; i < cf->num_tzs; i++) {
		cf->tzs[i] = thermal_zone_get_zone_by_name(tz_names[i]);
		if (IS_ERR(cf->tzs[i]))
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "thermal zone %s not ready\n", tz_names[i]);
	}

	if (of_property_read_u32(dev->of_node, "qcom,trigger-millicelsius", &cf->trigger) ||
	    of_property_read_u32(dev->of_node, "qcom,release-millicelsius", &cf->release))
		return dev_err_probe(dev, -EINVAL, "missing trigger or release temperature\n");

	INIT_DELAYED_WORK(&cf->work, cold_floor_work);
	platform_set_drvdata(pdev, cf);
	queue_delayed_work(system_freezable_power_efficient_wq, &cf->work, 0);

	return 0;
}

static void cold_floor_remove(struct platform_device *pdev)
{
	struct cold_floor *cf = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&cf->work);
	if (cf->active)
		cold_floor_release(cf, cf->pds->num_pds);
}

static const struct of_device_id cold_floor_of_match[] = {
	{ .compatible = "qcom,cold-rail-floor" },
	{ }
};
MODULE_DEVICE_TABLE(of, cold_floor_of_match);

static struct platform_driver cold_floor_driver = {
	.probe = cold_floor_probe,
	.remove = cold_floor_remove,
	.driver = {
		.name = "qcom-cold-rail-floor",
		.of_match_table = cold_floor_of_match,
	},
};
module_platform_driver(cold_floor_driver);

MODULE_DESCRIPTION("Qualcomm power domain floors at low temperature");
MODULE_LICENSE("GPL");
