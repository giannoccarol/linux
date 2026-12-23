// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rear camera flash of the Lumia 950 and 950 XL ("Hill"): an I2C controller
 * with three LED channels, on the camera control interface.
 *
 * The register map was recovered by Himanshu Raj (hraj9258) for the 3.10
 * kernel, github.com/hraj9258/android_kernel_mmo_msm8994, commit bb9466c.
 */

#include <linux/cleanup.h>
#include <linux/devm-helpers.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/led-class-flash.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define HILL_REG_ID		0x00
#define HILL_REG_CURRENT(n)	(0x02 + (n))	/* three channels */
#define HILL_REG_MODE		0x05
#define HILL_REG_DROOP		0x06
#define HILL_REG_TIMER		0x07
#define HILL_REG_ENABLE		0x08

#define HILL_ID			0x16

#define HILL_CHANNELS		3
#define HILL_CURRENT(level)	((level) << 5)
#define HILL_LEVEL_MAX		7

#define HILL_MODE_ON		0x00
#define HILL_MODE_OFF		0x04
#define HILL_MODE_NORMAL	0x19

#define HILL_ENABLE_STANDBY	0x03
#define HILL_ENABLE_TORCH	0x06

/*
 * The controller also has a flash mode of its own, brighter but for 124 ms at
 * most. A picture needs light for as long as the sensor exposes and reads all
 * of its rows: like the 3.10 kernel, light it with the highest level of the
 * steady light, which ends by itself should nobody turn it off.
 */
#define HILL_TIMEOUT_STEP_US	10000
#define HILL_TIMEOUT_MAX_US	1500000
#define HILL_TIMEOUT_DEFAULT_US	500000

struct hill {
	struct led_classdev_flash flash;
	struct regmap *regmap;
	struct regulator *vio;		/* pull-ups of the bus */
	struct mutex lock;		/* one light at a time */
	struct delayed_work timeout;	/* the end of a strobe */
	bool powered;
	bool strobe;
	u32 torch;			/* level of the steady light */
};

static struct hill *to_hill(struct led_classdev_flash *flash)
{
	return container_of(flash, struct hill, flash);
}

static int hill_power(struct hill *hill, bool on)
{
	int ret;

	if (hill->powered == on)
		return 0;

	ret = on ? regulator_enable(hill->vio) : regulator_disable(hill->vio);
	if (!ret)
		hill->powered = on;
	if (!ret && on)
		usleep_range(1000, 2000);

	return ret;
}

/* The enable register goes last: no light with an old current */
static int hill_light(struct hill *hill, u32 level)
{
	struct reg_sequence seq[] = {
		{ HILL_REG_CURRENT(0), HILL_CURRENT(level) },
		{ HILL_REG_CURRENT(1), HILL_CURRENT(level) },
		{ HILL_REG_CURRENT(2), HILL_CURRENT(level) },
		{ HILL_REG_MODE, HILL_MODE_NORMAL },
		{ HILL_REG_DROOP, 0 },
		{ HILL_REG_TIMER, 0 },
		{ HILL_REG_ENABLE, HILL_ENABLE_TORCH },
	};
	int ret;

	ret = hill_power(hill, true);
	if (ret)
		return ret;

	ret = regmap_write(hill->regmap, HILL_REG_MODE, HILL_MODE_ON);
	if (ret)
		return ret;

	return regmap_multi_reg_write(hill->regmap, seq, ARRAY_SIZE(seq));
}

static int hill_dark(struct hill *hill)
{
	int ret, err;

	if (!hill->powered)
		return 0;

	ret = regmap_write(hill->regmap, HILL_REG_ENABLE, HILL_ENABLE_STANDBY);
	err = regmap_write(hill->regmap, HILL_REG_MODE, HILL_MODE_OFF);
	if (ret || err)
		return ret ?: err;

	return hill_power(hill, false);
}

/* The light of a picture goes first, then back to the steady one */
static int hill_update(struct hill *hill)
{
	u32 level = hill->strobe ? hill->flash.brightness.val : hill->torch;

	return level ? hill_light(hill, level) : hill_dark(hill);
}

static int hill_torch_set(struct led_classdev *cdev, enum led_brightness level)
{
	struct hill *hill = to_hill(lcdev_to_flcdev(cdev));

	guard(mutex)(&hill->lock);

	hill->torch = level;

	return hill->strobe ? 0 : hill_update(hill);
}

static int hill_flash_brightness_set(struct led_classdev_flash *flash, u32 level)
{
	struct hill *hill = to_hill(flash);

	guard(mutex)(&hill->lock);

	return hill->strobe ? hill_update(hill) : 0;
}

static int hill_timeout_set(struct led_classdev_flash *flash, u32 timeout)
{
	/* Kept in flash->timeout.val, for the next strobe */
	return 0;
}

static void hill_timeout(struct work_struct *work)
{
	struct hill *hill = container_of(to_delayed_work(work), struct hill, timeout);

	guard(mutex)(&hill->lock);

	/* Strobed again while this waited for the lock */
	if (delayed_work_pending(&hill->timeout))
		return;

	hill->strobe = false;
	hill_update(hill);
}

/* A strobe during another one goes on from there */
static int hill_strobe_set(struct led_classdev_flash *flash, bool state)
{
	struct hill *hill = to_hill(flash);

	guard(mutex)(&hill->lock);

	if (state)
		mod_delayed_work(system_percpu_wq, &hill->timeout,
				 usecs_to_jiffies(flash->timeout.val));
	else if (hill->strobe)
		cancel_delayed_work(&hill->timeout);
	else
		return 0;

	hill->strobe = state;

	return hill_update(hill);
}

static int hill_strobe_get(struct led_classdev_flash *flash, bool *state)
{
	struct hill *hill = to_hill(flash);

	guard(mutex)(&hill->lock);

	*state = hill->strobe;

	return 0;
}

static const struct led_flash_ops hill_flash_ops = {
	.flash_brightness_set = hill_flash_brightness_set,
	.timeout_set = hill_timeout_set,
	.strobe_set = hill_strobe_set,
	.strobe_get = hill_strobe_get,
};

static const struct regmap_config hill_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x22,
};

static void hill_off(void *data)
{
	hill_dark(data);
}

static int hill_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct led_init_data init_data = {};
	struct led_classdev_flash *flash;
	struct gpio_desc *strobe;
	struct hill *hill;
	unsigned int id;
	int ret;

	hill = devm_kzalloc(dev, sizeof(*hill), GFP_KERNEL);
	if (!hill)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &hill->lock);
	if (ret)
		return ret;

	i2c_set_clientdata(client, hill);

	hill->regmap = devm_regmap_init_i2c(client, &hill_regmap_config);
	if (IS_ERR(hill->regmap))
		return dev_err_probe(dev, PTR_ERR(hill->regmap), "no regmap\n");

	hill->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(hill->vio))
		return dev_err_probe(dev, PTR_ERR(hill->vio), "no vio supply\n");

	/* The strobe line of the board: the light only needs it low */
	strobe = devm_gpiod_get_optional(dev, "strobe", GPIOD_OUT_LOW);
	if (IS_ERR(strobe))
		return dev_err_probe(dev, PTR_ERR(strobe), "no strobe GPIO\n");

	ret = hill_power(hill, true);
	if (ret)
		return dev_err_probe(dev, ret, "vio does not turn on\n");

	/* Other flash controllers exist: write nothing to an unknown one */
	ret = regmap_read(hill->regmap, HILL_REG_ID, &id);
	if (ret || id != HILL_ID) {
		hill_power(hill, false);
		if (ret)
			return dev_err_probe(dev, ret, "no answer\n");
		return dev_err_probe(dev, -ENODEV, "unknown controller %#x\n", id);
	}

	ret = hill_dark(hill);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, hill_off, hill);
	if (ret)
		return ret;
	ret = devm_delayed_work_autocancel(dev, &hill->timeout, hill_timeout);
	if (ret)
		return ret;

	flash = &hill->flash;
	flash->ops = &hill_flash_ops;
	flash->brightness.min = 1;
	flash->brightness.max = HILL_LEVEL_MAX;
	flash->brightness.step = 1;
	flash->brightness.val = HILL_LEVEL_MAX;
	flash->timeout.min = HILL_TIMEOUT_STEP_US;
	flash->timeout.max = HILL_TIMEOUT_MAX_US;
	flash->timeout.step = HILL_TIMEOUT_STEP_US;
	flash->timeout.val = HILL_TIMEOUT_DEFAULT_US;
	flash->led_cdev.max_brightness = HILL_LEVEL_MAX;
	flash->led_cdev.brightness_set_blocking = hill_torch_set;
	flash->led_cdev.flags |= LED_DEV_CAP_FLASH;

	init_data.fwnode = device_get_named_child_node(dev, "led");
	ret = devm_led_classdev_flash_register_ext(dev, flash, &init_data);
	fwnode_handle_put(init_data.fwnode);

	return ret;
}

/* A torch stays on while the system sleeps, the light of a picture does not */
static int hill_suspend(struct device *dev)
{
	struct hill *hill = dev_get_drvdata(dev);

	return hill_strobe_set(&hill->flash, false);
}

static DEFINE_SIMPLE_DEV_PM_OPS(hill_pm_ops, hill_suspend, NULL);

static const struct of_device_id hill_of_match[] = {
	{ .compatible = "microsoft,lumia-hill-flash" },
	{ }
};
MODULE_DEVICE_TABLE(of, hill_of_match);

static struct i2c_driver hill_driver = {
	.driver = {
		.name = "lumia-hill-flash",
		.of_match_table = hill_of_match,
		.pm = pm_sleep_ptr(&hill_pm_ops),
	},
	.probe = hill_probe,
};
module_i2c_driver(hill_driver);

MODULE_DESCRIPTION("Rear camera flash of the Lumia 950 and 950 XL");
MODULE_LICENSE("GPL");
