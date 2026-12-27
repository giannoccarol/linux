// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PMI8994 haptics driver for ERM motors in direct mode
 *
 * Register layout from the qpnp-haptic driver in the vendor kernel.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define HAP_STATUS		0x0a
#define  HAP_STATUS_BUSY	BIT(1)
#define HAP_EN_CTL		0x46
#define  HAP_EN			BIT(7)
#define HAP_EN_CTL2		0x48
#define  HAP_BRAKE_EN		BIT(0)
#define HAP_ACT_TYPE		0x4c
#define  HAP_ACT_ERM		BIT(0)
#define HAP_WAV_SHAPE		0x4d
#define  HAP_WAV_SQUARE		BIT(0)
#define HAP_PLAY_MODE		0x4e
#define  HAP_PLAY_MODE_MASK	GENMASK(5, 4)
#define  HAP_PLAY_DIRECT	0
#define HAP_LRA_AUTO_RES	0x4f
#define HAP_VMAX		0x51
#define  HAP_VMAX_MASK		GENMASK(5, 1)
#define  HAP_VMAX_STEP_MV	116
#define  HAP_VMAX_MAX_MV	3596
#define HAP_ILIM		0x52
#define  HAP_ILIM_800MA		BIT(0)
#define HAP_SC_DEB		0x53
#define  HAP_SC_DEB_MASK	GENMASK(2, 0)
#define HAP_RATE_CFG1		0x54
#define HAP_RATE_CFG2		0x55
#define  HAP_RATE_CFG2_MASK	GENMASK(3, 0)
#define  HAP_RATE_STEP_US	5
#define HAP_INT_PWM		0x56
#define HAP_PWM_CAP		0x58
#define  HAP_PWM_FREQ_MASK	GENMASK(1, 0)
#define  HAP_PWM_FREQ_505KHZ	1
#define HAP_SC_CLR		0x59
#define HAP_BRAKE		0x5c
#define HAP_PLAY		0x70
#define  HAP_PLAY_EN		BIT(7)

/*
 * OnePlus 2 settings, as in its vendor device tree. Other motors give their
 * drive voltage and brake with qcom,vmax-microvolt and qcom,brake-pattern.
 */
#define HAP_VMAX_MV		3000
/* the lowest drive that still starts the motor from rest */
#define HAP_VMAX_MIN_MV		1392
#define HAP_PLAY_RATE_US	5263
#define HAP_SC_DEB_CYCLES	8
#define HAP_BRAKE_PATTERN	0xf4	/* 0, 1, 3, 3: two bits per step */
#define HAP_BRAKE_STEPS		4
/* play-rate cycles the brake may take before the module is disabled */
#define HAP_BRAKE_CYCLES	5

struct pmi8994_haptics {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct work_struct work;
	struct mutex lock;	/* serialises on/off sequences */
	u32 base;
	u16 want_magnitude;
	u32 vmax;
	u32 vmax_full;		/* drive at full magnitude, in steps */
	u32 brake;
	bool on;
};

static int hap_update(struct pmi8994_haptics *hap, u32 reg, u32 mask, u32 val)
{
	return regmap_update_bits(hap->regmap, hap->base + reg, mask, val);
}

static int hap_write(struct pmi8994_haptics *hap, u32 reg, u32 val)
{
	return regmap_write(hap->regmap, hap->base + reg, val);
}

/*
 * The play bit reads as 0 while the motor turns too: a read-modify-write would
 * leave out the write that stops it, and the brake with it.
 */
static int hap_play(struct pmi8994_haptics *hap, bool on)
{
	return hap_write(hap, HAP_PLAY, on ? HAP_PLAY_EN : 0);
}

static int pmi8994_haptics_set(struct pmi8994_haptics *hap, bool on)
{
	unsigned int status;
	int ret;

	if (on == hap->on)
		return 0;

	if (on) {
		ret = hap_update(hap, HAP_EN_CTL, HAP_EN, HAP_EN);
		if (ret)
			return ret;
		ret = hap_play(hap, true);
	} else {
		ret = hap_play(hap, false);
		if (ret)
			return ret;
		/* Let the brake pattern run out before cutting the drive */
		ret = regmap_read(hap->regmap, hap->base + HAP_STATUS, &status);
		if (!ret && (status & HAP_STATUS_BUSY))
			usleep_range(HAP_BRAKE_CYCLES * HAP_PLAY_RATE_US,
				     HAP_BRAKE_CYCLES * HAP_PLAY_RATE_US + 100);
		ret = hap_update(hap, HAP_EN_CTL, HAP_EN, 0);
	}
	if (ret)
		return ret;

	hap->on = on;
	return 0;
}

/* Full magnitude is the stock drive; lower ones scale down to the start voltage */
static u32 pmi8994_haptics_vmax(struct pmi8994_haptics *hap, u16 magnitude)
{
	const u32 hi = hap->vmax_full;
	const u32 lo = min(DIV_ROUND_UP(HAP_VMAX_MIN_MV, HAP_VMAX_STEP_MV), hi);

	return lo + DIV_ROUND_CLOSEST((hi - lo) * magnitude, U16_MAX);
}

static int pmi8994_haptics_set_vmax(struct pmi8994_haptics *hap, u32 vmax)
{
	int ret;

	if (vmax == hap->vmax)
		return 0;

	ret = hap_update(hap, HAP_VMAX, HAP_VMAX_MASK, FIELD_PREP(HAP_VMAX_MASK, vmax));
	if (ret)
		return ret;

	hap->vmax = vmax;
	return 0;
}

static void pmi8994_haptics_work(struct work_struct *work)
{
	struct pmi8994_haptics *hap = container_of(work, struct pmi8994_haptics, work);
	u16 magnitude = READ_ONCE(hap->want_magnitude);
	int ret = 0;

	mutex_lock(&hap->lock);
	if (magnitude)
		ret = pmi8994_haptics_set_vmax(hap, pmi8994_haptics_vmax(hap, magnitude));
	if (!ret)
		ret = pmi8994_haptics_set(hap, magnitude);
	mutex_unlock(&hap->lock);
	if (ret)
		dev_err(hap->dev, "failed to switch the motor: %d\n", ret);
}

static int pmi8994_haptics_play(struct input_dev *input, void *data,
				struct ff_effect *effect)
{
	struct pmi8994_haptics *hap = input_get_drvdata(input);

	WRITE_ONCE(hap->want_magnitude, max(effect->u.rumble.strong_magnitude,
					    effect->u.rumble.weak_magnitude));
	schedule_work(&hap->work);

	return 0;
}

static void pmi8994_haptics_stop(struct pmi8994_haptics *hap)
{
	cancel_work_sync(&hap->work);
	WRITE_ONCE(hap->want_magnitude, 0);
	mutex_lock(&hap->lock);
	pmi8994_haptics_set(hap, false);
	mutex_unlock(&hap->lock);
}

static void pmi8994_haptics_close(struct input_dev *input)
{
	pmi8994_haptics_stop(input_get_drvdata(input));
}

static irqreturn_t pmi8994_haptics_sc_irq(int irq, void *data)
{
	struct pmi8994_haptics *hap = data;

	dev_warn_ratelimited(hap->dev, "short circuit\n");
	hap_write(hap, HAP_SC_CLR, 1);

	return IRQ_HANDLED;
}

static int pmi8994_haptics_init(struct pmi8994_haptics *hap)
{
	u32 rate = HAP_PLAY_RATE_US / HAP_RATE_STEP_US;
	int ret;

	ret = hap_update(hap, HAP_ACT_TYPE, HAP_ACT_ERM, HAP_ACT_ERM);
	if (ret)
		return ret;
	/* Auto resonance is for LRA motors only */
	ret = hap_write(hap, HAP_LRA_AUTO_RES, 0);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_PLAY_MODE, HAP_PLAY_MODE_MASK,
			 FIELD_PREP(HAP_PLAY_MODE_MASK, HAP_PLAY_DIRECT));
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_VMAX, HAP_VMAX_MASK,
			 FIELD_PREP(HAP_VMAX_MASK, hap->vmax_full));
	if (ret)
		return ret;
	hap->vmax = hap->vmax_full;
	ret = hap_update(hap, HAP_ILIM, HAP_ILIM_800MA, HAP_ILIM_800MA);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_SC_DEB, HAP_SC_DEB_MASK,
			 fls(HAP_SC_DEB_CYCLES) - 1 - 2);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_INT_PWM, HAP_PWM_FREQ_MASK, HAP_PWM_FREQ_505KHZ);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_PWM_CAP, HAP_PWM_FREQ_MASK, HAP_PWM_FREQ_505KHZ);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_WAV_SHAPE, HAP_WAV_SQUARE, HAP_WAV_SQUARE);
	if (ret)
		return ret;
	ret = hap_write(hap, HAP_RATE_CFG1, rate & 0xff);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_RATE_CFG2, HAP_RATE_CFG2_MASK, rate >> 8);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_EN_CTL2, HAP_BRAKE_EN, HAP_BRAKE_EN);
	if (ret)
		return ret;
	ret = hap_write(hap, HAP_BRAKE, hap->brake);
	if (ret)
		return ret;

	/* Start from a stopped motor whatever the bootloader left */
	ret = hap_play(hap, false);
	if (ret)
		return ret;
	return hap_update(hap, HAP_EN_CTL, HAP_EN, 0);
}

static int pmi8994_haptics_parse(struct pmi8994_haptics *hap)
{
	u32 uv = HAP_VMAX_MV * 1000, brake[HAP_BRAKE_STEPS];
	int i;

	device_property_read_u32(hap->dev, "qcom,vmax-microvolt", &uv);
	if (uv < HAP_VMAX_STEP_MV * 1000 || uv > HAP_VMAX_MAX_MV * 1000)
		return -EINVAL;
	hap->vmax_full = uv / 1000 / HAP_VMAX_STEP_MV;

	hap->brake = HAP_BRAKE_PATTERN;
	if (device_property_read_u32_array(hap->dev, "qcom,brake-pattern",
					   brake, HAP_BRAKE_STEPS))
		return 0;
	hap->brake = 0;
	for (i = 0; i < HAP_BRAKE_STEPS; i++) {
		if (brake[i] > 3)
			return -EINVAL;
		hap->brake |= brake[i] << (2 * i);
	}
	return 0;
}

static int pmi8994_haptics_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pmi8994_haptics *hap;
	struct input_dev *input;
	int irq, ret;

	hap = devm_kzalloc(dev, sizeof(*hap), GFP_KERNEL);
	if (!hap)
		return -ENOMEM;

	hap->dev = dev;
	hap->regmap = dev_get_regmap(dev->parent, NULL);
	if (!hap->regmap)
		return -ENODEV;

	ret = device_property_read_u32(dev, "reg", &hap->base);
	if (ret)
		return dev_err_probe(dev, ret, "no base address\n");

	ret = pmi8994_haptics_parse(hap);
	if (ret)
		return dev_err_probe(dev, ret, "bad drive settings\n");

	ret = devm_mutex_init(dev, &hap->lock);
	if (ret)
		return ret;
	/* Freed after the input device, so the ff-memless timer is gone by then */
	ret = devm_work_autocancel(dev, &hap->work, pmi8994_haptics_work);
	if (ret)
		return ret;

	ret = pmi8994_haptics_init(hap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to configure\n");

	irq = platform_get_irq_byname(pdev, "short");
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, NULL, pmi8994_haptics_sc_irq,
					IRQF_ONESHOT, "pmi8994-haptics-sc", hap);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the short circuit irq\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	hap->input = input;
	input->name = "pmi8994_haptics";
	input->id.version = 1;
	input->close = pmi8994_haptics_close;
	input_set_drvdata(input, hap);
	input_set_capability(input, EV_FF, FF_RUMBLE);

	ret = input_ff_create_memless(input, NULL, pmi8994_haptics_play);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create the FF device\n");

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the input device\n");

	platform_set_drvdata(pdev, hap);
	return 0;
}

static int pmi8994_haptics_suspend(struct device *dev)
{
	pmi8994_haptics_stop(dev_get_drvdata(dev));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pmi8994_haptics_pm_ops, pmi8994_haptics_suspend, NULL);

static const struct of_device_id pmi8994_haptics_of_match[] = {
	{ .compatible = "qcom,pmi8994-haptics" },
	{ }
};
MODULE_DEVICE_TABLE(of, pmi8994_haptics_of_match);

static struct platform_driver pmi8994_haptics_driver = {
	.probe = pmi8994_haptics_probe,
	.driver = {
		.name = "qcom-pmi8994-haptics",
		.of_match_table = pmi8994_haptics_of_match,
		.pm = pm_sleep_ptr(&pmi8994_haptics_pm_ops),
	},
};
module_platform_driver(pmi8994_haptics_driver);

MODULE_DESCRIPTION("Qualcomm PMI8994 haptics driver");
MODULE_LICENSE("GPL");
