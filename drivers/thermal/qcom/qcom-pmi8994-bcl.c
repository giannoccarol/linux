// SPDX-License-Identifier: GPL-2.0-only
/*
 * Battery current limiter of the Qualcomm PMI8994
 *
 * The PMIC compares the current and the voltage of the battery with a limit
 * each, and interrupts when one is crossed. What a battery can give in one go
 * gets less with its charge, in the cold and with age. Hold the fast CPUs at a
 * low speed when it is about to be too much, and until there is room again:
 * else the voltage drops to where the PMIC turns the whole device off. The same
 * goes for the last part of the charge.
 */

#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/cpufreq.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/ratelimit.h>
#include <linux/regmap.h>
#include <linux/units.h>
#include <linux/workqueue.h>

#define BCL_MONITOR_CTL			0x46
#define BCL_MONITOR_EN			BIT(7)
/* These come twice, two registers apart, and are good when both agree */
#define BCL_VBAT			0x54
#define BCL_IBAT			0x55
#define BCL_VBAT_MIN			0x58
#define BCL_IBAT_MAX			0x59
#define BCL_COPY_OFFSET			2
/* Calibration */
#define BCL_V_GAIN			0x60
#define BCL_I_GAIN_RSENSE		0x61
#define BCL_I_OFFSET_RSENSE		0x62
#define BCL_I_GAIN_BATFET		0x63
#define BCL_I_OFFSET_BATFET		0x64
#define BCL_I_SENSE_SRC			0x65
#define BCL_I_SENSE_RSENSE		BIT(0)

#define BCL_VBAT_MIN_CLR		0x66
#define BCL_IBAT_MAX_CLR		0x67
#define BCL_CLR				BIT(7)
#define BCL_VBAT_TRIP			0x68
#define BCL_IBAT_TRIP			0x69

/* All values are signed bytes, in steps of 39 mV or 39 mA before calibration */
#define BCL_STEP			39000
#define BCL_I_OFFSET_STEP		1200
#define BCL_READ_TRIES			3

#define BCL_POLL_MIN_MS			100
#define BCL_POLL_MAX_MS			1000
#define BCL_LEVEL_PERIOD		(60 * HZ)

enum bcl_reason {
	BCL_CURRENT,
	BCL_VOLTAGE,
	BCL_LEVEL,
};

static const char * const bcl_units[] = {
	[BCL_CURRENT] = "mA",
	[BCL_VOLTAGE] = "mV",
	[BCL_LEVEL] = "%",
};

struct pmi8994_bcl;

/* One of the two comparators */
struct bcl_monitor {
	struct pmi8994_bcl *bcl;
	enum bcl_reason reason;
	u8 now;			/* registers */
	u8 worst;
	u8 clear;
	u8 trip;
	int irq;
	int limit;		/* as in the registers, the lower one of two */
	int safe;
	bool crossed;		/* the interrupt is off, and the poll work runs */
	unsigned int poll_ms;
	struct delayed_work poll;
};

struct pmi8994_bcl {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	u32 limits;		/* see bcl_start_monitor() */
	struct power_supply *battery;
	struct cpufreq_policy *policy;
	struct freq_qos_request max_freq;
	u32 limited_khz;
	u32 low_level;
	int v_gain;		/* percent */
	int i_gain;
	int i_offset;		/* uA */
	struct bcl_monitor monitors[2];
	struct delayed_work level;
	struct notifier_block battery_nb;
	struct mutex lock;	/* the reasons, and the state of the monitors */
	unsigned long reasons;
	struct ratelimit_state rs;
};

static int bcl_to_raw(struct bcl_monitor *mon, int micro)
{
	struct pmi8994_bcl *bcl = mon->bcl;

	if (mon->reason == BCL_VOLTAGE)
		return micro * 100 / bcl->v_gain / BCL_STEP;
	return (micro * 100 / bcl->i_gain - bcl->i_offset) / BCL_STEP;
}

static int bcl_to_milli(struct bcl_monitor *mon, int raw)
{
	struct pmi8994_bcl *bcl = mon->bcl;

	if (mon->reason == BCL_VOLTAGE)
		return raw * BCL_STEP / 100 * bcl->v_gain / MILLI;
	return (raw * BCL_STEP + bcl->i_offset) / 100 * bcl->i_gain / MILLI;
}

/* Current is positive when the battery gives it */
static bool bcl_is_crossed(struct bcl_monitor *mon, int raw)
{
	return mon->reason == BCL_VOLTAGE ? raw <= mon->limit : raw >= mon->limit;
}

static bool bcl_is_safe(struct bcl_monitor *mon, int raw)
{
	return mon->reason == BCL_VOLTAGE ? raw >= mon->safe : raw <= mon->safe;
}

static int bcl_read(struct pmi8994_bcl *bcl, u8 reg, int *raw)
{
	u8 val[BCL_COPY_OFFSET + 1];
	int i, ret;

	for (i = 0; i < BCL_READ_TRIES; i++) {
		ret = regmap_bulk_read(bcl->regmap, bcl->base + reg, val,
				       sizeof(val));
		if (ret)
			return ret;
		if (val[0] == val[BCL_COPY_OFFSET]) {
			*raw = (s8)val[0];
			return 0;
		}
	}

	return -EIO;
}

static void bcl_clear_worst(struct bcl_monitor *mon)
{
	regmap_write(mon->bcl->regmap, mon->bcl->base + mon->clear, BCL_CLR);
}

static void bcl_limit(struct pmi8994_bcl *bcl, enum bcl_reason reason, bool on,
		      int value)
{
	bool was_limited = bcl->reasons;

	lockdep_assert_held(&bcl->lock);

	__assign_bit(reason, &bcl->reasons, on);
	if (was_limited == !!bcl->reasons)
		return;

	freq_qos_update_request(&bcl->max_freq, on ? bcl->limited_khz :
				FREQ_QOS_MAX_DEFAULT_VALUE);
	if (!__ratelimit(&bcl->rs))
		return;
	if (on)
		dev_info(bcl->dev, "battery at %d %s, CPU%*pbl held at %lu MHz\n",
			 value, bcl_units[reason],
			 cpumask_pr_args(bcl->policy->related_cpus),
			 bcl->limited_khz / (HZ_PER_MHZ / HZ_PER_KHZ));
	else
		dev_info(bcl->dev, "battery at %d %s, CPU%*pbl free again\n",
			 value, bcl_units[reason],
			 cpumask_pr_args(bcl->policy->related_cpus));
}

static void bcl_poll_later(struct bcl_monitor *mon)
{
	queue_delayed_work(system_freezable_power_efficient_wq, &mon->poll,
			   msecs_to_jiffies(mon->poll_ms));
}

static void bcl_check(struct bcl_monitor *mon, int raw)
{
	if (mon->crossed || !bcl_is_crossed(mon, raw))
		return;

	mon->crossed = true;
	disable_irq_nosync(mon->irq);
	bcl_limit(mon->bcl, mon->reason, true, bcl_to_milli(mon, raw));
	mon->poll_ms = BCL_POLL_MIN_MS;
	bcl_poll_later(mon);
}

static irqreturn_t bcl_irq(int irq, void *data)
{
	struct bcl_monitor *mon = data;
	int raw;

	guard(mutex)(&mon->bcl->lock);

	/* The moment that it was about may be over */
	if (bcl_read(mon->bcl, mon->worst, &raw))
		raw = mon->limit;
	bcl_clear_worst(mon);
	bcl_check(mon, raw);

	return IRQ_HANDLED;
}

static void bcl_poll(struct work_struct *work)
{
	struct bcl_monitor *mon = container_of(to_delayed_work(work),
					       struct bcl_monitor, poll);
	int raw;

	guard(mutex)(&mon->bcl->lock);

	if (bcl_read(mon->bcl, mon->now, &raw) || !bcl_is_safe(mon, raw)) {
		/* An empty battery stays below for as long as it lasts */
		mon->poll_ms = min(2 * mon->poll_ms, BCL_POLL_MAX_MS);
		bcl_poll_later(mon);
		return;
	}

	mon->crossed = false;
	bcl_clear_worst(mon);
	bcl_limit(mon->bcl, mon->reason, false, bcl_to_milli(mon, raw));
	enable_irq(mon->irq);
}

static void bcl_level(struct work_struct *work)
{
	struct pmi8994_bcl *bcl = container_of(to_delayed_work(work),
					       struct pmi8994_bcl, level);
	union power_supply_propval level, status = {};
	bool low;

	if (!power_supply_get_property(bcl->battery, POWER_SUPPLY_PROP_CAPACITY,
				       &level)) {
		low = level.intval <= bcl->low_level;
		if (low)
			power_supply_get_property(bcl->battery,
						  POWER_SUPPLY_PROP_STATUS,
						  &status);
		if (status.intval == POWER_SUPPLY_STATUS_CHARGING)
			low = false;

		guard(mutex)(&bcl->lock);
		bcl_limit(bcl, BCL_LEVEL, low, level.intval);
	}

	queue_delayed_work(system_freezable_power_efficient_wq, &bcl->level,
			   BCL_LEVEL_PERIOD);
}

static int bcl_battery_event(struct notifier_block *nb, unsigned long event,
			     void *data)
{
	struct pmi8994_bcl *bcl = container_of(nb, struct pmi8994_bcl,
					       battery_nb);

	if (data == bcl->battery)
		mod_delayed_work(system_freezable_power_efficient_wq,
				 &bcl->level, 0);

	return NOTIFY_OK;
}

/* The gauge puts it there when it starts */
static int bcl_read_calibration(struct pmi8994_bcl *bcl)
{
	u8 cal[BCL_I_SENSE_SRC - BCL_V_GAIN + 1];
	bool rsense;
	int ret;

	ret = regmap_bulk_read(bcl->regmap, bcl->base + BCL_V_GAIN, cal,
			       sizeof(cal));
	if (ret)
		return ret;

	rsense = cal[BCL_I_SENSE_SRC - BCL_V_GAIN] & BCL_I_SENSE_RSENSE;
	/* A quarter of a percent each */
	bcl->v_gain = 100 + (s8)cal[0] / 4;
	bcl->i_gain = 100 + (s8)cal[(rsense ? BCL_I_GAIN_RSENSE :
				     BCL_I_GAIN_BATFET) - BCL_V_GAIN] / 4;
	bcl->i_offset = (s8)cal[(rsense ? BCL_I_OFFSET_RSENSE :
				 BCL_I_OFFSET_BATFET) - BCL_V_GAIN] *
			BCL_I_OFFSET_STEP;

	return 0;
}

static void bcl_stop(void *data)
{
	struct pmi8994_bcl *bcl = data;
	int i;

	for (i = 0; i < ARRAY_SIZE(bcl->monitors); i++)
		disable_delayed_work_sync(&bcl->monitors[i].poll);
	disable_delayed_work_sync(&bcl->level);
	freq_qos_remove_request(&bcl->max_freq);
}

static void bcl_put_policy(void *data)
{
	cpufreq_cpu_put(data);
}

static void bcl_unreg_notifier(void *data)
{
	power_supply_unreg_notifier(data);
}

static int bcl_get_policy(struct pmi8994_bcl *bcl)
{
	struct device_node *np;
	int cpu;

	np = of_parse_phandle(bcl->dev->of_node, "cpus", 0);
	if (!np)
		return dev_err_probe(bcl->dev, -EINVAL, "no CPU to limit\n");
	cpu = of_cpu_node_to_id(np);
	of_node_put(np);
	if (cpu < 0)
		return dev_err_probe(bcl->dev, cpu, "no such CPU\n");

	bcl->policy = cpufreq_cpu_get(cpu);
	if (!bcl->policy)
		return dev_err_probe(bcl->dev, -EPROBE_DEFER,
				     "CPU%d has no frequencies yet\n", cpu);

	return devm_add_action_or_reset(bcl->dev, bcl_put_policy, bcl->policy);
}

/*
 * There are two limits for the current. In a part of every cycle of the gauge
 * nothing measures it, and for that time a sequence of the PMIC lowers the
 * limit. It takes the two from spare registers.
 */
static int bcl_start_monitor(struct platform_device *pdev,
			     struct bcl_monitor *mon, const char *irq_name,
			     const char *limit_prop, const char *safe_prop)
{
	int i, raw, ret, n = mon->reason == BCL_CURRENT ? 2 : 1;
	struct pmi8994_bcl *bcl = mon->bcl;
	struct device *dev = bcl->dev;
	u32 limit[2], safe;

	ret = device_property_read_u32_array(dev, limit_prop, limit, n);
	if (!ret)
		ret = device_property_read_u32(dev, safe_prop, &safe);
	if (ret)
		return dev_err_probe(dev, ret, "no limits for %s\n", irq_name);

	mon->limit = S8_MAX;
	for (i = 0; i < n; i++) {
		raw = bcl_to_raw(mon, limit[i]);
		mon->limit = min(mon->limit, raw);
		if (n == 1)
			continue;
		ret = regmap_write(bcl->regmap, bcl->limits + i,
				   clamp(raw, 0, S8_MAX));
		if (ret)
			return ret;
	}
	mon->safe = bcl_to_raw(mon, safe);
	if (mon->limit <= 0 || mon->safe > S8_MAX ||
	    bcl_is_crossed(mon, mon->safe))
		return dev_err_probe(dev, -EINVAL, "bad limits for %s\n",
				     irq_name);

	mon->irq = platform_get_irq_byname(pdev, irq_name);
	if (mon->irq < 0)
		return mon->irq;

	ret = regmap_write(bcl->regmap, bcl->base + mon->trip, mon->limit);
	if (ret)
		return ret;
	bcl_clear_worst(mon);

	ret = devm_request_threaded_irq(dev, mon->irq, NULL, bcl_irq,
					IRQF_ONESHOT, irq_name, mon);
	if (ret)
		return dev_err_probe(dev, ret, "no interrupt for %s\n",
				     irq_name);

	/* No edge comes when it is beyond the limit from the start */
	guard(mutex)(&bcl->lock);
	if (!bcl_read(bcl, mon->now, &raw))
		bcl_check(mon, raw);

	return 0;
}

static int bcl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pmi8994_bcl *bcl;
	u32 limited_hz, reg[2];
	int i, ret;

	bcl = devm_kzalloc(dev, sizeof(*bcl), GFP_KERNEL);
	if (!bcl)
		return -ENOMEM;

	bcl->dev = dev;
	mutex_init(&bcl->lock);
	ratelimit_state_init(&bcl->rs, 60 * HZ, 6);
	INIT_DEFERRABLE_WORK(&bcl->level, bcl_level);
	bcl->monitors[BCL_CURRENT] = (struct bcl_monitor) {
		.now = BCL_IBAT,
		.worst = BCL_IBAT_MAX,
		.clear = BCL_IBAT_MAX_CLR,
		.trip = BCL_IBAT_TRIP,
	};
	bcl->monitors[BCL_VOLTAGE] = (struct bcl_monitor) {
		.now = BCL_VBAT,
		.worst = BCL_VBAT_MIN,
		.clear = BCL_VBAT_MIN_CLR,
		.trip = BCL_VBAT_TRIP,
	};
	for (i = 0; i < ARRAY_SIZE(bcl->monitors); i++) {
		bcl->monitors[i].bcl = bcl;
		bcl->monitors[i].reason = i;
		INIT_DELAYED_WORK(&bcl->monitors[i].poll, bcl_poll);
	}

	bcl->regmap = dev_get_regmap(dev->parent, NULL);
	if (!bcl->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = device_property_read_u32_array(dev, "reg", reg, 2);
	if (!ret)
		ret = device_property_read_u32(dev, "qcom,limited-hz",
					       &limited_hz);
	if (!ret)
		ret = device_property_read_u32(dev, "qcom,low-capacity-percent",
					       &bcl->low_level);
	if (ret)
		return dev_err_probe(dev, ret, "incomplete description\n");
	bcl->base = reg[0];
	bcl->limits = reg[1];
	bcl->limited_khz = limited_hz / HZ_PER_KHZ;

	bcl->battery = devm_power_supply_get_by_reference(dev, "power-supplies");
	if (IS_ERR(bcl->battery))
		return dev_err_probe(dev, PTR_ERR(bcl->battery), "no battery\n");
	if (!bcl->battery)
		return dev_err_probe(dev, -EPROBE_DEFER, "no gauge yet\n");

	ret = bcl_get_policy(bcl);
	if (ret)
		return ret;

	ret = bcl_read_calibration(bcl);
	if (!ret)
		ret = regmap_set_bits(bcl->regmap, bcl->base + BCL_MONITOR_CTL,
				      BCL_MONITOR_EN);
	if (ret)
		return dev_err_probe(dev, ret, "no access to the monitor\n");

	ret = freq_qos_add_request(&bcl->policy->constraints, &bcl->max_freq,
				   FREQ_QOS_MAX, FREQ_QOS_MAX_DEFAULT_VALUE);
	if (ret < 0)
		return dev_err_probe(dev, ret, "no limit for the CPUs\n");
	ret = devm_add_action_or_reset(dev, bcl_stop, bcl);
	if (ret)
		return ret;

	ret = bcl_start_monitor(pdev, &bcl->monitors[BCL_CURRENT], "high-ibat",
				"qcom,ibat-high-microamp",
				"qcom,ibat-safe-microamp");
	if (ret)
		return ret;
	ret = bcl_start_monitor(pdev, &bcl->monitors[BCL_VOLTAGE], "low-vbat",
				"qcom,vbat-low-microvolt",
				"qcom,vbat-safe-microvolt");
	if (ret)
		return ret;

	bcl->battery_nb.notifier_call = bcl_battery_event;
	ret = power_supply_reg_notifier(&bcl->battery_nb);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, bcl_unreg_notifier,
				       &bcl->battery_nb);
	if (ret)
		return ret;
	queue_delayed_work(system_freezable_power_efficient_wq, &bcl->level, 0);

	return 0;
}

static const struct of_device_id bcl_of_match[] = {
	{ .compatible = "qcom,pmi8994-bcl" },
	{ }
};
MODULE_DEVICE_TABLE(of, bcl_of_match);

static struct platform_driver bcl_driver = {
	.driver = {
		.name = "qcom-pmi8994-bcl",
		.of_match_table = bcl_of_match,
	},
	.probe = bcl_probe,
};
module_platform_driver(bcl_driver);

MODULE_DESCRIPTION("Qualcomm PMI8994 battery current limiter");
MODULE_LICENSE("GPL");
