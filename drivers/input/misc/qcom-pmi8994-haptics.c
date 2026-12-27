// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PMI8994 haptics driver for ERM motors in direct mode
 *
 * Register layout from the qpnp-haptic driver in the vendor kernel.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/hrtimer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/sched.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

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
 * OnePlus 2 settings, as in its vendor device tree. Other motors give theirs
 * with qcom,vmax-microvolt, qcom,brake-pattern and qcom,wave-play-rate-us.
 *
 * An ERM motor takes tens of milliseconds to reach its speed, so a short pulse
 * at the rated voltage is barely felt and a long one starts and ends softly.
 * qcom,overdrive-microvolt is a higher drive for the time the motor needs to
 * spin up, given by qcom,spin-up-ms for the lowest and for the full magnitude,
 * and for the brake.
 *
 * The module looks at the play bit once in a play cycle, so that a pulse lasts a
 * whole number of them, and takes one for each step of the brake. The cycles are
 * short while the motor is driven, for pulses as long as they were asked, and as
 * long as qcom,wave-play-rate-us says while it brakes.
 */
#define HAP_VMAX_MV		3000
/* the lowest drive that still starts the motor from rest */
#define HAP_VMAX_START_MV	1392
/* the lowest drive that keeps the motor turning once it has spun up */
#define HAP_VMAX_HOLD_MV	1160
#define HAP_DRIVE_RATE_US	1000
#define HAP_BRAKE_RATE_US	5263
#define HAP_RATE_MAX_US		20475
#define HAP_SC_DEB_CYCLES	8
#define HAP_BRAKE_PATTERN	0xf4	/* 0, 1, 3, 3: two bits per step */
#define HAP_BRAKE_STEPS		4
#define HAP_SPIN_UP_MAX_MS	100

#define HAP_EFFECTS		16

enum hap_state {
	HAP_IDLE,
	HAP_DRIVING,
	HAP_BRAKING,
};

struct hap_effect {
	u16 magnitude;
	u16 length;		/* ms, 0 for no end */
	u16 delay;		/* ms */
};

struct hap_request {
	struct hap_effect effect;
	int id;
	bool playing;
	unsigned int pulse;	/* counts the starts */
	ktime_t from;		/* not before this */
};

struct pmi8994_haptics {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct kthread_worker *worker;
	struct kthread_work work;
	struct hrtimer timer;	/* the next step of the pulse */
	wait_queue_head_t idle;
	u32 base;
	u32 vmax_low;		/* drive at the lowest magnitude, in steps */
	u32 vmax_full;		/* drive at full magnitude, in steps */
	u32 vmax_over;		/* drive while spinning up and braking, in steps */
	u32 spin_up[2];		/* us, at the lowest and at full magnitude */
	u32 brake_rate;		/* us, of a step of the brake */
	u32 brake;

	/* from the input core, under input->event_lock */
	struct hap_effect effects[HAP_EFFECTS];
	struct hap_request request;
	u16 gain;

	/* the pulse under way, for the work only */
	enum hap_state state;
	unsigned int pulse;
	u16 magnitude;
	u32 vmax;
	ktime_t begin;		/* of the pulse */
	ktime_t spin_from;	/* of the motor, from rest */
	ktime_t brake_end;
};

static int hap_update(struct pmi8994_haptics *hap, u32 reg, u32 mask, u32 val)
{
	return regmap_update_bits(hap->regmap, hap->base + reg, mask, val);
}

static int hap_write(struct pmi8994_haptics *hap, u32 reg, u32 val)
{
	return regmap_write(hap->regmap, hap->base + reg, val);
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

static int pmi8994_haptics_set_rate(struct pmi8994_haptics *hap, u32 us)
{
	u32 rate = us / HAP_RATE_STEP_US;

	return hap_write(hap, HAP_RATE_CFG1, rate & 0xff) ?:
	       hap_update(hap, HAP_RATE_CFG2, HAP_RATE_CFG2_MASK, rate >> 8);
}

/*
 * The play bit reads as 0 while the motor turns too: a read-modify-write would
 * leave out the write that stops it, and the brake with it.
 */
static int pmi8994_haptics_play(struct pmi8994_haptics *hap, bool on)
{
	return hap_write(hap, HAP_PLAY, on ? HAP_PLAY_EN : 0);
}

static u32 hap_scale(u32 low, u32 full, u16 magnitude)
{
	return low + DIV_ROUND_CLOSEST_ULL((u64)(full - low) * magnitude, U16_MAX);
}

static ktime_t hap_spin_up(struct pmi8994_haptics *hap, u16 magnitude)
{
	return us_to_ktime(hap_scale(hap->spin_up[0], hap->spin_up[1], magnitude));
}

static int pmi8994_haptics_drive(struct pmi8994_haptics *hap, u16 magnitude, ktime_t now,
				 ktime_t *next)
{
	ktime_t spun;
	int ret;

	if (hap->state == HAP_IDLE)
		hap->spin_from = now;
	else if (magnitude > hap->magnitude)
		/* A faster one: only what is missing from the speed it already has */
		hap->spin_from = max(hap->spin_from,
				     ktime_sub(now, hap_spin_up(hap, hap->magnitude)));
	hap->magnitude = magnitude;

	spun = ktime_add(hap->spin_from, hap_spin_up(hap, magnitude));
	if (ktime_before(now, spun)) {
		*next = min(*next, spun);
		ret = pmi8994_haptics_set_vmax(hap, hap->vmax_over);
	} else {
		ret = pmi8994_haptics_set_vmax(hap, hap_scale(hap->vmax_low, hap->vmax_full,
							      magnitude));
	}
	if (ret || hap->state == HAP_DRIVING)
		return ret;

	ret = pmi8994_haptics_set_rate(hap, HAP_DRIVE_RATE_US) ?:
	      hap_update(hap, HAP_EN_CTL, HAP_EN, HAP_EN);
	if (ret)
		return ret;
	hap->state = HAP_DRIVING;
	return pmi8994_haptics_play(hap, true);
}

static int pmi8994_haptics_brake(struct pmi8994_haptics *hap, ktime_t now)
{
	const u32 brake = HAP_DRIVE_RATE_US + HAP_BRAKE_STEPS * hap->brake_rate;
	int ret;

	hap->state = HAP_BRAKING;
	/*
	 * The brake works at the drive voltage and starts when the play cycle under
	 * way is over, for as long as its pattern lasts. After a drive that was
	 * shorter it would turn the motor backwards.
	 */
	hap->brake_end = min(ktime_add_us(now, brake),
			     ktime_add(now, ktime_sub(now, hap->spin_from)));
	ret = pmi8994_haptics_set_vmax(hap, hap->vmax_over) ?:
	      pmi8994_haptics_set_rate(hap, hap->brake_rate);
	return pmi8994_haptics_play(hap, false) ?: ret;
}

/* Played to its end: from now on a change of the effect does not start it again */
static void pmi8994_haptics_finish(struct pmi8994_haptics *hap)
{
	guard(spinlock_irq)(&hap->input->event_lock);

	if (hap->request.pulse == hap->pulse)
		hap->request.playing = false;
}

static void pmi8994_haptics_work(struct kthread_work *work)
{
	struct pmi8994_haptics *hap = container_of(work, struct pmi8994_haptics, work);
	ktime_t now = ktime_get(), next = KTIME_MAX;
	struct hap_request req;
	bool drive;
	int ret = 0;

	scoped_guard(spinlock_irq, &hap->input->event_lock)
		req = hap->request;

	if (hap->state == HAP_BRAKING) {
		if (ktime_before(now, hap->brake_end)) {
			next = hap->brake_end;
			goto out;
		}
		hap->state = HAP_IDLE;
		ret = hap_update(hap, HAP_EN_CTL, HAP_EN, 0);
	}

	drive = req.playing;
	if (drive && ktime_before(now, req.from)) {
		next = req.from;
		drive = false;
	} else if (drive) {
		/* A pulse lasts its whole length, however late it starts */
		if (req.pulse != hap->pulse) {
			hap->pulse = req.pulse;
			hap->begin = now;
		}
		if (req.effect.length) {
			next = ktime_add_ms(hap->begin, req.effect.length);
			if (!ktime_before(now, next)) {
				next = KTIME_MAX;
				drive = false;
				pmi8994_haptics_finish(hap);
			}
		}
	}

	if (drive && req.effect.magnitude) {
		ret = pmi8994_haptics_drive(hap, req.effect.magnitude, now, &next);
	} else if (hap->state == HAP_DRIVING) {
		ret = pmi8994_haptics_brake(hap, now);
		next = hap->brake_end;
	}
out:
	if (ret)
		dev_err_ratelimited(hap->dev, "failed to drive the motor: %d\n", ret);
	if (next != KTIME_MAX)
		hrtimer_start(&hap->timer, next, HRTIMER_MODE_ABS);
	if (hap->state == HAP_IDLE)
		wake_up(&hap->idle);
}

static enum hrtimer_restart pmi8994_haptics_timer(struct hrtimer *timer)
{
	struct pmi8994_haptics *hap = container_of(timer, struct pmi8994_haptics, timer);

	kthread_queue_work(hap->worker, &hap->work);
	return HRTIMER_NORESTART;
}

static u16 hap_gain(struct pmi8994_haptics *hap, u16 magnitude)
{
	return DIV_ROUND_UP((u32)magnitude * hap->gain, U16_MAX);
}

static int pmi8994_haptics_upload(struct input_dev *input, struct ff_effect *effect,
				  struct ff_effect *old)
{
	struct pmi8994_haptics *hap = input_get_drvdata(input);
	struct hap_effect *e = &hap->effects[effect->id];

	guard(spinlock_irq)(&input->event_lock);

	e->magnitude = max(effect->u.rumble.strong_magnitude,
			   effect->u.rumble.weak_magnitude);
	e->length = effect->replay.length;
	e->delay = effect->replay.delay;

	/* An effect can change while it plays */
	if (old && hap->request.playing && hap->request.id == effect->id) {
		hap->request.effect = *e;
		hap->request.effect.magnitude = hap_gain(hap, e->magnitude);
		kthread_queue_work(hap->worker, &hap->work);
	}
	return 0;
}

/* The motor plays one effect at a time, the last one started */
static int pmi8994_haptics_playback(struct input_dev *input, int id, int value)
{
	struct pmi8994_haptics *hap = input_get_drvdata(input);
	struct hap_request *req = &hap->request;

	lockdep_assert_held(&input->event_lock);

	if (value > 0) {
		req->effect = hap->effects[id];
		req->effect.magnitude = hap_gain(hap, req->effect.magnitude);
		req->id = id;
		req->playing = true;
		req->pulse++;
		req->from = ktime_add_ms(ktime_get(), req->effect.delay);
	} else if (req->id == id) {
		req->playing = false;
	} else {
		return 0;
	}
	kthread_queue_work(hap->worker, &hap->work);
	return 0;
}

static void pmi8994_haptics_set_gain(struct input_dev *input, u16 gain)
{
	struct pmi8994_haptics *hap = input_get_drvdata(input);

	hap->gain = gain;
}

static void pmi8994_haptics_stop(struct pmi8994_haptics *hap)
{
	scoped_guard(spinlock_irq, &hap->input->event_lock)
		hap->request.playing = false;
	kthread_queue_work(hap->worker, &hap->work);
	kthread_flush_work(&hap->work);
	/* and the brake to its end */
	wait_event_timeout(hap->idle, READ_ONCE(hap->state) == HAP_IDLE, HZ / 5);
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
	ret = pmi8994_haptics_set_rate(hap, HAP_DRIVE_RATE_US);
	if (ret)
		return ret;
	ret = hap_update(hap, HAP_EN_CTL2, HAP_BRAKE_EN, HAP_BRAKE_EN);
	if (ret)
		return ret;
	ret = hap_write(hap, HAP_BRAKE, hap->brake);
	if (ret)
		return ret;

	/* Start from a stopped motor whatever the bootloader left */
	ret = pmi8994_haptics_play(hap, false);
	if (ret)
		return ret;
	return hap_update(hap, HAP_EN_CTL, HAP_EN, 0);
}

static int pmi8994_haptics_parse_vmax(struct pmi8994_haptics *hap, const char *name,
				      u32 mv, u32 *steps)
{
	u32 uv = mv * 1000;

	device_property_read_u32(hap->dev, name, &uv);
	if (uv < HAP_VMAX_STEP_MV * 1000 || uv > HAP_VMAX_MAX_MV * 1000)
		return -EINVAL;
	*steps = uv / 1000 / HAP_VMAX_STEP_MV;
	return 0;
}

static int pmi8994_haptics_parse(struct pmi8994_haptics *hap)
{
	u32 brake[HAP_BRAKE_STEPS], spin_up[2] = {}, low;
	int i, ret;

	ret = pmi8994_haptics_parse_vmax(hap, "qcom,vmax-microvolt", HAP_VMAX_MV,
					 &hap->vmax_full);
	if (ret)
		return ret;
	ret = pmi8994_haptics_parse_vmax(hap, "qcom,overdrive-microvolt",
					 hap->vmax_full * HAP_VMAX_STEP_MV, &hap->vmax_over);
	if (ret)
		return ret;

	device_property_read_u32_array(hap->dev, "qcom,spin-up-ms", spin_up, 2);
	if (spin_up[0] > spin_up[1] || spin_up[1] > HAP_SPIN_UP_MAX_MS)
		return -EINVAL;
	hap->spin_up[0] = spin_up[0] * USEC_PER_MSEC;
	hap->spin_up[1] = spin_up[1] * USEC_PER_MSEC;

	low = spin_up[0] ? HAP_VMAX_HOLD_MV : HAP_VMAX_START_MV;
	hap->vmax_low = min(DIV_ROUND_UP(low, HAP_VMAX_STEP_MV), hap->vmax_full);

	hap->brake_rate = HAP_BRAKE_RATE_US;
	device_property_read_u32(hap->dev, "qcom,wave-play-rate-us", &hap->brake_rate);
	if (hap->brake_rate < HAP_RATE_STEP_US || hap->brake_rate > HAP_RATE_MAX_US)
		return -EINVAL;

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

static void pmi8994_haptics_free_worker(void *data)
{
	struct pmi8994_haptics *hap = data;

	hrtimer_cancel(&hap->timer);
	kthread_destroy_worker(hap->worker);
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

	/* Freed after the input device, so nobody plays by then */
	init_waitqueue_head(&hap->idle);
	hrtimer_setup(&hap->timer, pmi8994_haptics_timer, CLOCK_MONOTONIC, HRTIMER_MODE_ABS);
	kthread_init_work(&hap->work, pmi8994_haptics_work);
	hap->worker = kthread_run_worker(0, "%s", dev_name(dev));
	if (IS_ERR(hap->worker))
		return PTR_ERR(hap->worker);
	ret = devm_add_action_or_reset(dev, pmi8994_haptics_free_worker, hap);
	if (ret)
		return ret;
	/* A few milliseconds more or less make a tap twice as strong or no tap at all */
	sched_set_fifo_low(hap->worker->task);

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
	input_set_capability(input, EV_FF, FF_GAIN);
	hap->gain = U16_MAX;

	ret = input_ff_create(input, HAP_EFFECTS);
	if (ret)
		return dev_err_probe(dev, ret, "failed to create the FF device\n");
	input->ff->upload = pmi8994_haptics_upload;
	input->ff->playback = pmi8994_haptics_playback;
	input->ff->set_gain = pmi8994_haptics_set_gain;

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
