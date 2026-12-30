// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PMI8994 flash LED driver
 *
 * The PMI8994 flash peripheral has two current sinks that can each run in
 * torch mode (up to 200 mA, fed from the boost-bypass regulator) or in flash
 * mode (up to 1 A, with a hardware safety timer).  It is an older block than
 * the one handled by leds-qcom-flash and has a different register map.
 *
 * The two sinks are exposed as one flash LED that drives both together.
 *
 * The LED can be one that people look into without seeing it, such as the
 * infrared light of an iris camera. The device tree then says how long it may
 * stay on and how much of the time, and the driver keeps to it whatever is
 * asked of it.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/hrtimer.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define FLASH_PERIPH_TYPE		0x04
#define FLASH_PERIPH_SUBTYPE		0x05
#define FLASH_SAFETY_TIMER		0x40
#define  FLASH_SAFETY_TIMER_MASK	GENMASK(6, 0)
#define FLASH_MAX_CURRENT		0x41
#define FLASH_LED_CURRENT(n)		(0x42 + (n))
#define  FLASH_CURRENT_MASK		GENMASK(6, 0)
#define FLASH_CLAMP_CURRENT		0x44
#define FLASH_MODULE_ENABLE_CTRL	0x46
#define  FLASH_MODULE_ENABLE_MASK	GENMASK(7, 5)
#define  FLASH_MODULE_ENABLE		BIT(7)
#define  FLASH_MODULE_CTRL_DEFAULT	(BIT(6) | BIT(5))
#define FLASH_STROBE_CTRL		0x47
#define  FLASH_STROBE_MASK		GENMASK(7, 6)
#define  FLASH_STROBE_LED(n)		BIT(7 - (n))
#define FLASH_TMR_CTRL			0x48
#define  FLASH_TMR_MASK			GENMASK(1, 0)
#define  FLASH_TMR_SAFETY		0
#define FLASH_HEADROOM			0x4a
#define  FLASH_HEADROOM_MASK		GENMASK(1, 0)
#define FLASH_STARTUP_DELAY		0x4b
#define  FLASH_STARTUP_DELAY_MASK	GENMASK(1, 0)
#define FLASH_MASK_ENABLE		0x4c
#define  FLASH_MASK_ENABLE_MASK		GENMASK(7, 5)
#define  FLASH_MASK_MODULE_MASK2	BIT(5)
#define FLASH_VREG_OK_FORCE		0x4f
#define  FLASH_VREG_OK_FORCE_MASK	GENMASK(7, 6)
#define  FLASH_HW_VREG_OK		BIT(6)
#define FLASH_FAULT_DETECT		0x51
#define  FLASH_FAULT_DETECT_EN		BIT(7)
#define FLASH_THERMAL_DERATE		0x52
#define  FLASH_THERMAL_DERATE_MASK	0xbf
#define FLASH_CURRENT_RAMP		0x54
#define  FLASH_CURRENT_RAMP_MASK	0xbf
#define FLASH_VPH_PWR_DROOP		0x5a
#define  FLASH_VPH_PWR_DROOP_MASK	0xf3
#define FLASH_HDRM_SNS_CTRL(n)		(0x5c + (n))
#define  FLASH_HDRM_SNS_MASK		(BIT(7) | BIT(0))
#define  FLASH_HDRM_SNS_ENABLE		(BIT(7) | BIT(0))
#define  FLASH_HDRM_SNS_DISABLE		BIT(0)
#define FLASH_SEC_ACCESS		0xd0
#define  FLASH_SEC_UNLOCK		0xa5
#define FLASH_TORCH			0xe4
#define  FLASH_TORCH_MASK		GENMASK(1, 0)
#define  FLASH_TORCH_ENABLE		0
#define  FLASH_TORCH_DISABLE		3

#define FLASH_TYPE_VAL			0x18

/* Both modes use 12.5 mA per step */
#define FLASH_STEP_UA			12500
#define TORCH_MAX_LEVEL			15	/* 200 mA */
#define FLASH_MAX_LEVEL			0x4f	/* ~1 A */
/* Of the safety timer. The driver ends shorter pulses, with a finer step */
#define FLASH_TIMEOUT_STEP_US		10000
#define FLASH_TIMEOUT_MAX_US		1280000
#define FLASH_PULSE_MIN_US		1000
#define FLASH_PULSE_STEP_US		100

#define FLASH_RAMP_UP_DELAY_US		1000
#define FLASH_RAMP_DN_DELAY_US		2160

#define NUM_SINKS			2

enum pmi8994_flash_mode {
	MODE_OFF,
	MODE_TORCH,
	MODE_FLASH,
};

struct pmi8994_flash {
	struct device *dev;
	struct regmap *regmap;
	u32 base;
	struct led_classdev_flash fled;
	struct regulator *torch_supply;
	struct mutex lock;
	enum pmi8994_flash_mode mode;
	u32 flash_current_ua;	/* per sink */
	u32 flash_timeout_us;
	u32 torch_timeout_us;	/* 0 for a torch that stays on */
	u32 max_duty;		/* percent of the time, 100 for no limit */
	struct hrtimer off_timer;
	struct work_struct off_work;
	bool timed_out;
	ktime_t on_at;
	ktime_t rest_until;
};

static inline struct pmi8994_flash *fled_to_flash(struct led_classdev_flash *f)
{
	return container_of(f, struct pmi8994_flash, fled);
}

static int flash_write(struct pmi8994_flash *flash, u16 reg, u8 mask, u8 val)
{
	return regmap_update_bits(flash->regmap, flash->base + reg, mask, val);
}

static int flash_set_torch_reg(struct pmi8994_flash *flash, u8 val)
{
	int ret;

	ret = regmap_write(flash->regmap, flash->base + FLASH_SEC_ACCESS,
			   FLASH_SEC_UNLOCK);
	if (ret)
		return ret;

	return flash_write(flash, FLASH_TORCH, FLASH_TORCH_MASK, val);
}

static int flash_set_hdrm_sns(struct pmi8994_flash *flash, bool on)
{
	int i, ret;

	for (i = 0; i < NUM_SINKS; i++) {
		ret = flash_write(flash, FLASH_HDRM_SNS_CTRL(i),
				  FLASH_HDRM_SNS_MASK,
				  on ? FLASH_HDRM_SNS_ENABLE :
				       FLASH_HDRM_SNS_DISABLE);
		if (ret)
			return ret;
	}

	return 0;
}

static int flash_set_current(struct pmi8994_flash *flash, u8 level)
{
	int i, ret;

	for (i = 0; i < NUM_SINKS; i++) {
		ret = flash_write(flash, FLASH_LED_CURRENT(i),
				  FLASH_CURRENT_MASK, level);
		if (ret)
			return ret;
	}

	return 0;
}

/* Called with flash->lock held. */
static int pmi8994_flash_off(struct pmi8994_flash *flash)
{
	enum pmi8994_flash_mode mode = flash->mode;
	ktime_t now;
	u64 on_us;
	int ret;

	if (mode == MODE_OFF)
		return 0;

	hrtimer_cancel(&flash->off_timer);

	ret = flash_write(flash, FLASH_STROBE_CTRL, FLASH_STROBE_MASK, 0);

	now = ktime_get();
	on_us = ktime_us_delta(now, flash->on_at);
	flash->rest_until = ktime_add_us(now, div_u64(on_us * (100 - flash->max_duty),
						      flash->max_duty));

	usleep_range(FLASH_RAMP_DN_DELAY_US, FLASH_RAMP_DN_DELAY_US + 100);
	ret |= flash_set_hdrm_sns(flash, false);

	if (mode == MODE_TORCH)
		ret |= flash_set_torch_reg(flash, FLASH_TORCH_DISABLE);

	ret |= flash_write(flash, FLASH_MODULE_ENABLE_CTRL,
			   FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_CTRL_DEFAULT);
	ret |= flash_set_current(flash, 0);

	if (mode == MODE_TORCH && flash->torch_supply)
		regulator_disable(flash->torch_supply);

	flash->mode = MODE_OFF;

	return ret ? -EIO : 0;
}

/* Called with flash->lock held, right before the light goes on. */
static void pmi8994_flash_lit(struct pmi8994_flash *flash,
			      enum pmi8994_flash_mode mode, u32 timeout_us)
{
	flash->mode = mode;
	flash->on_at = ktime_get();
	flash->timed_out = false;
	if (timeout_us)
		hrtimer_start(&flash->off_timer, us_to_ktime(timeout_us),
			      HRTIMER_MODE_REL);
}

static enum hrtimer_restart pmi8994_flash_timeout(struct hrtimer *timer)
{
	struct pmi8994_flash *flash = container_of(timer, struct pmi8994_flash,
						   off_timer);

	flash->timed_out = true;
	queue_work(system_highpri_wq, &flash->off_work);

	return HRTIMER_NORESTART;
}

static void pmi8994_flash_off_work(struct work_struct *work)
{
	struct pmi8994_flash *flash = container_of(work, struct pmi8994_flash,
						   off_work);

	mutex_lock(&flash->lock);
	/* Not if the light has been turned off and on again in the meantime */
	if (flash->timed_out) {
		if (flash->mode == MODE_TORCH)
			flash->fled.led_cdev.brightness = LED_OFF;
		pmi8994_flash_off(flash);
	}
	mutex_unlock(&flash->lock);
}

/* Called with flash->lock held. */
static int pmi8994_flash_torch_on(struct pmi8994_flash *flash, u8 level)
{
	int ret;

	/*
	 * The current sinks take a new level only as they are strobed on:
	 * writing the current registers of a lit torch changes nothing. Turn
	 * it off first, also when only the level changes.
	 */
	ret = pmi8994_flash_off(flash);
	if (ret)
		return ret;

	if (ktime_before(ktime_get(), flash->rest_until))
		return -EBUSY;

	if (flash->torch_supply) {
		ret = regulator_enable(flash->torch_supply);
		if (ret)
			return ret;
	}

	ret = flash_set_torch_reg(flash, FLASH_TORCH_ENABLE);
	if (ret)
		goto err;

	ret = flash_set_current(flash, level);
	if (ret)
		goto err;

	ret = flash_write(flash, FLASH_MAX_CURRENT, FLASH_CURRENT_MASK,
			  TORCH_MAX_LEVEL);
	if (ret)
		goto err;

	ret = flash_write(flash, FLASH_MODULE_ENABLE_CTRL,
			  FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_ENABLE);
	if (ret)
		goto err;

	ret = flash_set_hdrm_sns(flash, true);
	if (ret)
		goto err;

	pmi8994_flash_lit(flash, MODE_TORCH, flash->torch_timeout_us);
	ret = flash_write(flash, FLASH_STROBE_CTRL, FLASH_STROBE_MASK,
			  FLASH_STROBE_LED(0) | FLASH_STROBE_LED(1));
	if (ret)
		goto err_lit;

	return 0;

err:
	pmi8994_flash_lit(flash, MODE_TORCH, 0);
err_lit:
	pmi8994_flash_off(flash);
	return ret;
}

/* Called with flash->lock held. */
static int pmi8994_flash_strobe_on(struct pmi8994_flash *flash)
{
	u8 level, timer;
	int ret;

	ret = pmi8994_flash_off(flash);
	if (ret)
		return ret;

	if (ktime_before(ktime_get(), flash->rest_until))
		return -EBUSY;

	level = min_t(u32, flash->flash_current_ua / FLASH_STEP_UA,
		      FLASH_MAX_LEVEL);
	timer = DIV_ROUND_UP(flash->flash_timeout_us, FLASH_TIMEOUT_STEP_US) - 1;

	ret = flash_set_current(flash, level);
	ret |= flash_write(flash, FLASH_SAFETY_TIMER, FLASH_SAFETY_TIMER_MASK,
			   timer);
	ret |= flash_write(flash, FLASH_MAX_CURRENT, FLASH_CURRENT_MASK,
			   FLASH_MAX_LEVEL);
	ret |= flash_write(flash, FLASH_MODULE_ENABLE_CTRL,
			   FLASH_MODULE_ENABLE, FLASH_MODULE_ENABLE);
	if (ret)
		goto err;

	usleep_range(FLASH_RAMP_UP_DELAY_US, FLASH_RAMP_UP_DELAY_US + 100);

	ret = flash_set_hdrm_sns(flash, true);
	if (ret)
		goto err;

	pmi8994_flash_lit(flash, MODE_FLASH, flash->flash_timeout_us);
	ret = flash_write(flash, FLASH_STROBE_CTRL, FLASH_STROBE_MASK,
			  FLASH_STROBE_LED(0) | FLASH_STROBE_LED(1));
	if (ret)
		goto err_lit;

	return 0;

err:
	pmi8994_flash_lit(flash, MODE_FLASH, 0);
err_lit:
	pmi8994_flash_off(flash);
	return -EIO;
}

static int pmi8994_torch_brightness_set(struct led_classdev *cdev,
					enum led_brightness brightness)
{
	struct led_classdev_flash *fled = lcdev_to_flcdev(cdev);
	struct pmi8994_flash *flash = fled_to_flash(fled);
	int ret;

	mutex_lock(&flash->lock);
	if (brightness)
		ret = pmi8994_flash_torch_on(flash, brightness);
	else
		ret = pmi8994_flash_off(flash);
	mutex_unlock(&flash->lock);

	return ret;
}

static int pmi8994_flash_brightness_set(struct led_classdev_flash *fled,
					u32 brightness)
{
	struct pmi8994_flash *flash = fled_to_flash(fled);

	mutex_lock(&flash->lock);
	flash->flash_current_ua = brightness;
	mutex_unlock(&flash->lock);

	return 0;
}

static int pmi8994_flash_timeout_set(struct led_classdev_flash *fled,
				     u32 timeout)
{
	struct pmi8994_flash *flash = fled_to_flash(fled);

	mutex_lock(&flash->lock);
	flash->flash_timeout_us = timeout;
	mutex_unlock(&flash->lock);

	return 0;
}

static int pmi8994_flash_strobe_set(struct led_classdev_flash *fled,
				    bool state)
{
	struct pmi8994_flash *flash = fled_to_flash(fled);
	int ret;

	mutex_lock(&flash->lock);
	if (state)
		ret = pmi8994_flash_strobe_on(flash);
	else
		ret = pmi8994_flash_off(flash);
	mutex_unlock(&flash->lock);

	return ret;
}

static int pmi8994_flash_strobe_get(struct led_classdev_flash *fled,
				    bool *state)
{
	struct pmi8994_flash *flash = fled_to_flash(fled);
	unsigned int val;
	int ret;

	mutex_lock(&flash->lock);
	if (flash->mode != MODE_FLASH) {
		*state = false;
		mutex_unlock(&flash->lock);
		return 0;
	}

	/* The safety timer clears the strobe bits when it expires. */
	ret = regmap_read(flash->regmap, flash->base + FLASH_STROBE_CTRL, &val);
	*state = !ret && (val & FLASH_STROBE_MASK);
	mutex_unlock(&flash->lock);

	return ret;
}

static const struct led_flash_ops pmi8994_flash_ops = {
	.flash_brightness_set	= pmi8994_flash_brightness_set,
	.strobe_set		= pmi8994_flash_strobe_set,
	.strobe_get		= pmi8994_flash_strobe_get,
	.timeout_set		= pmi8994_flash_timeout_set,
};

static int pmi8994_flash_init_hw(struct pmi8994_flash *flash)
{
	int ret;

	/* Values from the vendor device tree for this PMIC. */
	ret = flash_write(flash, FLASH_MODULE_ENABLE_CTRL,
			  FLASH_MODULE_ENABLE_MASK, FLASH_MODULE_CTRL_DEFAULT);
	ret |= flash_write(flash, FLASH_STROBE_CTRL, FLASH_STROBE_MASK, 0);
	ret |= flash_set_torch_reg(flash, FLASH_TORCH_DISABLE);
	ret |= flash_set_current(flash, 0);
	ret |= flash_write(flash, FLASH_TMR_CTRL, FLASH_TMR_MASK,
			   FLASH_TMR_SAFETY);
	/* 500 mV headroom */
	ret |= flash_write(flash, FLASH_HEADROOM, FLASH_HEADROOM_MASK, 3);
	/* 128 us startup delay */
	ret |= flash_write(flash, FLASH_STARTUP_DELAY, FLASH_STARTUP_DELAY_MASK,
			   3);
	/* 200 mA clamp current */
	ret |= flash_write(flash, FLASH_CLAMP_CURRENT, FLASH_CURRENT_MASK,
			   200 * FLASH_MAX_LEVEL / 1000);
	/* The charger reports VREG_OK */
	ret |= flash_write(flash, FLASH_VREG_OK_FORCE, FLASH_VREG_OK_FORCE_MASK,
			   FLASH_HW_VREG_OK);
	ret |= flash_write(flash, FLASH_FAULT_DETECT, FLASH_FAULT_DETECT_EN,
			   FLASH_FAULT_DETECT_EN);
	ret |= flash_write(flash, FLASH_MASK_ENABLE, FLASH_MASK_ENABLE_MASK,
			   FLASH_MASK_MODULE_MASK2);
	/* Thermal derate on, 5 %/step, from 100 C */
	ret |= flash_write(flash, FLASH_THERMAL_DERATE,
			   FLASH_THERMAL_DERATE_MASK,
			   BIT(7) | (4 << 3) | ((100 - 80) / 10));
	/* Current ramp on, 6.7 us steps up and down */
	ret |= flash_write(flash, FLASH_CURRENT_RAMP, FLASH_CURRENT_RAMP_MASK,
			   BIT(7) | (5 << 3) | 5);
	/* VPH_PWR droop detection at 3.0 V, 10 us debounce */
	ret |= flash_write(flash, FLASH_VPH_PWR_DROOP, FLASH_VPH_PWR_DROOP_MASK,
			   BIT(7) | (((3000 - 2500) / 100) << 4) | 1);
	ret |= flash_set_hdrm_sns(flash, false);

	return ret ? -EIO : 0;
}

static int pmi8994_flash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct led_init_data init_data = {};
	struct fwnode_handle *child;
	struct pmi8994_flash *flash;
	struct led_classdev *lcdev;
	struct led_flash_setting *s;
	unsigned int val;
	u32 torch_max_ua = 200000, flash_max_ua = 1000000;
	u32 flash_timeout_max = FLASH_TIMEOUT_MAX_US;
	u32 max_duty = 100;
	int ret;

	flash = devm_kzalloc(dev, sizeof(*flash), GFP_KERNEL);
	if (!flash)
		return -ENOMEM;

	flash->dev = dev;
	mutex_init(&flash->lock);
	hrtimer_setup(&flash->off_timer, pmi8994_flash_timeout, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	INIT_WORK(&flash->off_work, pmi8994_flash_off_work);

	flash->regmap = dev_get_regmap(dev->parent, NULL);
	if (!flash->regmap)
		return dev_err_probe(dev, -ENODEV, "no parent regmap\n");

	ret = device_property_read_u32(dev, "reg", &flash->base);
	if (ret)
		return dev_err_probe(dev, ret, "no reg\n");

	ret = regmap_read(flash->regmap, flash->base + FLASH_PERIPH_TYPE, &val);
	if (ret)
		return ret;
	if (val != FLASH_TYPE_VAL)
		return dev_err_probe(dev, -ENODEV,
				     "not a flash peripheral (type %#x)\n", val);

	flash->torch_supply = devm_regulator_get_optional(dev, "torch");
	if (IS_ERR(flash->torch_supply)) {
		ret = PTR_ERR(flash->torch_supply);
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "torch supply\n");
		flash->torch_supply = NULL;
	}

	/*
	 * The torch runs from the boost bypass, set to its full 3.6 V where
	 * the board leaves that to its consumers.
	 */
	if (flash->torch_supply &&
	    regulator_is_supported_voltage(flash->torch_supply, 3600000,
					   3600000)) {
		ret = regulator_set_voltage(flash->torch_supply, 3600000,
					    3600000);
		if (ret)
			return dev_err_probe(dev, ret, "torch supply voltage\n");
	}

	child = device_get_next_child_node(dev, NULL);
	if (!child)
		return dev_err_probe(dev, -EINVAL, "no LED child node\n");

	fwnode_property_read_u32(child, "led-max-microamp", &torch_max_ua);
	fwnode_property_read_u32(child, "flash-max-microamp", &flash_max_ua);
	fwnode_property_read_u32(child, "flash-max-timeout-us",
				 &flash_timeout_max);
	fwnode_property_read_u32(child, "qcom,torch-max-timeout-us",
				 &flash->torch_timeout_us);
	fwnode_property_read_u32(child, "qcom,max-duty-percent", &max_duty);
	flash->max_duty = clamp_t(u32, max_duty, 1, 100);

	/* The properties are per sink; both sinks are driven together. */
	torch_max_ua = clamp_t(u32, torch_max_ua, FLASH_STEP_UA,
			       TORCH_MAX_LEVEL * FLASH_STEP_UA);
	flash_max_ua = clamp_t(u32, flash_max_ua, FLASH_STEP_UA,
			       FLASH_MAX_LEVEL * FLASH_STEP_UA);
	flash_timeout_max = clamp_t(u32, flash_timeout_max,
				    FLASH_TIMEOUT_STEP_US,
				    FLASH_TIMEOUT_MAX_US);

	ret = pmi8994_flash_init_hw(flash);
	if (ret) {
		fwnode_handle_put(child);
		return dev_err_probe(dev, ret, "hardware init failed\n");
	}

	lcdev = &flash->fled.led_cdev;
	lcdev->max_brightness = torch_max_ua / FLASH_STEP_UA;
	lcdev->brightness_set_blocking = pmi8994_torch_brightness_set;
	lcdev->flags |= LED_DEV_CAP_FLASH;

	flash->fled.ops = &pmi8994_flash_ops;

	s = &flash->fled.brightness;
	s->min = FLASH_STEP_UA;
	s->step = FLASH_STEP_UA;
	s->max = flash_max_ua;
	s->val = min_t(u32, flash_max_ua, 750000);
	flash->flash_current_ua = s->val;

	s = &flash->fled.timeout;
	s->min = FLASH_PULSE_MIN_US;
	s->step = FLASH_PULSE_STEP_US;
	s->max = flash_timeout_max;
	s->val = flash_timeout_max;
	flash->flash_timeout_us = s->val;

	init_data.fwnode = child;
	init_data.devicename = "pmi8994";
	init_data.default_label = "flash";

	ret = devm_led_classdev_flash_register_ext(dev, &flash->fled,
						   &init_data);
	fwnode_handle_put(child);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register LED\n");

	platform_set_drvdata(pdev, flash);

	return 0;
}

/* The PMIC keeps its state through a restart of the system */
static void pmi8994_flash_shutdown(struct platform_device *pdev)
{
	struct pmi8994_flash *flash = platform_get_drvdata(pdev);

	if (!flash)
		return;

	mutex_lock(&flash->lock);
	pmi8994_flash_off(flash);
	mutex_unlock(&flash->lock);
}

static void pmi8994_flash_remove(struct platform_device *pdev)
{
	struct pmi8994_flash *flash = platform_get_drvdata(pdev);

	mutex_lock(&flash->lock);
	pmi8994_flash_off(flash);
	mutex_unlock(&flash->lock);
	cancel_work_sync(&flash->off_work);
}

static const struct of_device_id pmi8994_flash_of_match[] = {
	{ .compatible = "qcom,pmi8994-flash-led" },
	{ }
};
MODULE_DEVICE_TABLE(of, pmi8994_flash_of_match);

static struct platform_driver pmi8994_flash_driver = {
	.driver = {
		.name = "leds-qcom-pmi8994-flash",
		.of_match_table = pmi8994_flash_of_match,
	},
	.probe = pmi8994_flash_probe,
	.remove = pmi8994_flash_remove,
	.shutdown = pmi8994_flash_shutdown,
};
module_platform_driver(pmi8994_flash_driver);

MODULE_DESCRIPTION("Qualcomm PMI8994 flash LED driver");
MODULE_LICENSE("GPL");
