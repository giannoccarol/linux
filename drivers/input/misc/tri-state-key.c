// SPDX-License-Identifier: GPL-2.0-only
/*
 * Three-position slider read through two GPIOs, as on the OnePlus 2.
 *
 * The position is reported as a key press of the code for that position,
 * when the slider moves and when the input device is opened, and is readable
 * from the "position" attribute (1 = top, 2 = middle, 3 = bottom).
 *
 *               key1   key2
 *   top          0      1
 *   middle       1      1
 *   bottom       x      0
 */

#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/workqueue.h>

#define TRI_STATE_DEBOUNCE_MS	50

struct tri_state_key {
	struct device *dev;
	struct input_dev *input;
	struct gpio_desc *key1;
	struct gpio_desc *key2;
	struct delayed_work work;
	struct mutex lock;
	u32 codes[3];
	int position;
};

static int tri_state_read(struct tri_state_key *t)
{
	if (!gpiod_get_value_cansleep(t->key2))
		return 3;
	return gpiod_get_value_cansleep(t->key1) ? 2 : 1;
}

static void tri_state_report(struct tri_state_key *t, int position)
{
	u32 code = t->codes[position - 1];

	input_report_key(t->input, code, 1);
	input_sync(t->input);
	input_report_key(t->input, code, 0);
	input_sync(t->input);
}

static void tri_state_work(struct work_struct *work)
{
	struct tri_state_key *t = container_of(work, struct tri_state_key, work.work);
	int position;

	mutex_lock(&t->lock);
	position = tri_state_read(t);
	if (position != t->position) {
		t->position = position;
		tri_state_report(t, position);
		sysfs_notify(&t->dev->kobj, NULL, "position");
	}
	mutex_unlock(&t->lock);
}

static irqreturn_t tri_state_irq(int irq, void *data)
{
	struct tri_state_key *t = data;

	pm_wakeup_event(t->dev, TRI_STATE_DEBOUNCE_MS + 100);
	mod_delayed_work(system_wq, &t->work, msecs_to_jiffies(TRI_STATE_DEBOUNCE_MS));
	return IRQ_HANDLED;
}

static int tri_state_open(struct input_dev *input)
{
	struct tri_state_key *t = input_get_drvdata(input);

	/* whoever opens the device learns the position without a move */
	mutex_lock(&t->lock);
	t->position = tri_state_read(t);
	tri_state_report(t, t->position);
	mutex_unlock(&t->lock);
	return 0;
}

static ssize_t position_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct tri_state_key *t = dev_get_drvdata(dev);
	int position;

	mutex_lock(&t->lock);
	position = tri_state_read(t);
	mutex_unlock(&t->lock);
	return sysfs_emit(buf, "%d\n", position);
}
static DEVICE_ATTR_RO(position);

static struct attribute *tri_state_attrs[] = {
	&dev_attr_position.attr,
	NULL
};
ATTRIBUTE_GROUPS(tri_state);

static int tri_state_request_irq(struct tri_state_key *t, struct gpio_desc *gpio,
				 const char *name)
{
	int irq = gpiod_to_irq(gpio);
	int ret;

	if (irq < 0)
		return irq;
	ret = devm_request_irq(t->dev, irq, tri_state_irq,
			       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING, name, t);
	if (ret)
		return ret;
	/* a move while asleep still reaches the ringer mode */
	enable_irq_wake(irq);
	return 0;
}

static int tri_state_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tri_state_key *t;
	int i, ret;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;
	mutex_init(&t->lock);
	INIT_DELAYED_WORK(&t->work, tri_state_work);
	platform_set_drvdata(pdev, t);
	device_init_wakeup(dev, true);

	t->key1 = devm_gpiod_get(dev, "key1", GPIOD_IN);
	if (IS_ERR(t->key1))
		return dev_err_probe(dev, PTR_ERR(t->key1), "no key1 gpio\n");
	t->key2 = devm_gpiod_get(dev, "key2", GPIOD_IN);
	if (IS_ERR(t->key2))
		return dev_err_probe(dev, PTR_ERR(t->key2), "no key2 gpio\n");

	ret = device_property_read_u32_array(dev, "linux,codes", t->codes, 3);
	if (ret)
		return dev_err_probe(dev, ret, "no linux,codes\n");

	t->input = devm_input_allocate_device(dev);
	if (!t->input)
		return -ENOMEM;
	t->input->name = "tri-state-key";
	t->input->phys = "tri-state-key/input0";
	t->input->open = tri_state_open;
	input_set_drvdata(t->input, t);
	for (i = 0; i < 3; i++)
		input_set_capability(t->input, EV_KEY, t->codes[i]);

	t->position = tri_state_read(t);
	ret = input_register_device(t->input);
	if (ret)
		return ret;

	ret = tri_state_request_irq(t, t->key1, "tri-state-key1");
	if (!ret)
		ret = tri_state_request_irq(t, t->key2, "tri-state-key2");
	if (ret)
		return dev_err_probe(dev, ret, "requesting the IRQs failed\n");

	dev_dbg(dev, "slider in position %d\n", t->position);
	return 0;
}

static void tri_state_remove(struct platform_device *pdev)
{
	struct tri_state_key *t = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&t->work);
}

static const struct of_device_id tri_state_of_match[] = {
	{ .compatible = "oneplus,tri-state-key" },
	{ }
};
MODULE_DEVICE_TABLE(of, tri_state_of_match);

static struct platform_driver tri_state_driver = {
	.probe = tri_state_probe,
	.remove = tri_state_remove,
	.driver = {
		.name = "tri-state-key",
		.of_match_table = tri_state_of_match,
		.dev_groups = tri_state_groups,
	},
};
module_platform_driver(tri_state_driver);

MODULE_DESCRIPTION("OnePlus three-position slider on two GPIOs");
MODULE_LICENSE("GPL");
