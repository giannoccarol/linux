// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2025 André Apitzsch <git@apitzsch.eu>
 */

#include <linux/input.h>
#include <linux/property.h>
#include "rmi_driver.h"

struct f1a_data {
	struct input_dev *input;

	u32 *keymap;
	unsigned int num_keys;

	/*
	 * disabled: the keys report nothing (on-screen navigation instead);
	 * swapped: the first two keys exchange their codes
	 */
	bool disabled;
	bool swapped;
	unsigned long pressed;
};

static u32 rmi_f1a_keycode(struct f1a_data *f1a, int key)
{
	if (f1a->swapped && f1a->num_keys >= 2 && key < 2)
		key ^= 1;
	return f1a->keymap[key];
}

/* release what is held before the keys change meaning */
static void rmi_f1a_release_all(struct f1a_data *f1a)
{
	int key;

	for (key = 0; key < f1a->num_keys; key++)
		if (test_and_clear_bit(key, &f1a->pressed))
			input_report_key(f1a->input, rmi_f1a_keycode(f1a, key), 0);
	input_sync(f1a->input);
}

static int rmi_f1a_parse_device_properties(struct rmi_function *fn, struct f1a_data *f1a)
{
	static const char buttons_property[] = "linux,keycodes";
	struct device *dev = &fn->dev;
	u32 *buttonmap;
	int n_keys;
	int error;

	if (!device_property_present(dev, buttons_property))
		return 0;

	n_keys = device_property_count_u32(dev, buttons_property);
	if (n_keys <= 0) {
		error = n_keys < 0 ? n_keys : -EINVAL;
		dev_err(dev, "Invalid/malformed '%s' property: %d\n",
			buttons_property, error);
		return error;
	}

	buttonmap = devm_kmalloc_array(dev, n_keys, sizeof(*buttonmap),
				       GFP_KERNEL);
	if (!buttonmap)
		return -ENOMEM;

	error = device_property_read_u32_array(dev, buttons_property,
					       buttonmap, n_keys);
	if (error) {
		dev_err(dev, "Failed to parse '%s' property: %d\n",
			buttons_property, error);
		return error;
	}

	f1a->keymap = buttonmap;
	f1a->num_keys = n_keys;

	return 0;
}

static irqreturn_t rmi_f1a_attention(int irq, void *ctx)
{
	struct rmi_function *fn = ctx;
	struct f1a_data *f1a = dev_get_drvdata(&fn->dev);
	char button_bitmask;
	int key;
	int error;

	error = rmi_read_block(fn->rmi_dev, fn->fd.data_base_addr,
			       &button_bitmask, sizeof(button_bitmask));
	if (error) {
		dev_err(&fn->dev, "Failed to read object data. Code: %d.\n",
			error);
		return IRQ_RETVAL(error);
	}

	for (key = 0; key < f1a->num_keys; key++) {
		bool down = !f1a->disabled && (button_bitmask & BIT(key));

		if (down == test_bit(key, &f1a->pressed))
			continue;
		assign_bit(key, &f1a->pressed, down);
		input_report_key(f1a->input, rmi_f1a_keycode(f1a, key), down);
	}

	return IRQ_HANDLED;
}

static ssize_t rmi_f1a_bool_show(struct device *dev, char *buf, bool val)
{
	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t rmi_f1a_bool_store(struct device *dev, const char *buf,
				  size_t count, bool *val)
{
	struct f1a_data *f1a = dev_get_drvdata(dev);
	bool on;
	int error;

	error = kstrtobool(buf, &on);
	if (error)
		return error;

	if (*val != on) {
		rmi_f1a_release_all(f1a);
		*val = on;
	}

	return count;
}

static ssize_t disabled_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	return rmi_f1a_bool_show(dev, buf,
				 ((struct f1a_data *)dev_get_drvdata(dev))->disabled);
}

static ssize_t disabled_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	return rmi_f1a_bool_store(dev, buf, count,
				  &((struct f1a_data *)dev_get_drvdata(dev))->disabled);
}
static DEVICE_ATTR_RW(disabled);

static ssize_t swapped_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return rmi_f1a_bool_show(dev, buf,
				 ((struct f1a_data *)dev_get_drvdata(dev))->swapped);
}

static ssize_t swapped_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	return rmi_f1a_bool_store(dev, buf, count,
				  &((struct f1a_data *)dev_get_drvdata(dev))->swapped);
}
static DEVICE_ATTR_RW(swapped);

static struct attribute *rmi_f1a_attrs[] = {
	&dev_attr_disabled.attr,
	&dev_attr_swapped.attr,
	NULL,
};

static const struct attribute_group rmi_f1a_group = {
	.attrs = rmi_f1a_attrs,
};

static void rmi_f1a_remove_link(void *data)
{
	sysfs_remove_link(&((struct device *)data)->kobj, "rmi4-f1a");
}

static int rmi_f1a_config(struct rmi_function *fn)
{
	struct f1a_data *f1a = dev_get_drvdata(&fn->dev);
	struct rmi_driver *drv = fn->rmi_dev->driver;

	if (f1a->num_keys)
		drv->set_irq_bits(fn->rmi_dev, fn->irq_mask);

	return 0;
}

static int rmi_f1a_initialize(struct rmi_function *fn, struct f1a_data *f1a)
{
	int error;
	int i;

	error = rmi_f1a_parse_device_properties(fn, f1a);
	if (error)
		return error;

	for (i = 0; i < f1a->num_keys; i++)
		input_set_capability(f1a->input, EV_KEY, f1a->keymap[i]);

	f1a->input->keycode = f1a->keymap;
	f1a->input->keycodemax = f1a->num_keys;
	f1a->input->keycodesize = sizeof(f1a->keymap[0]);

	return 0;
}

static int rmi_f1a_probe(struct rmi_function *fn)
{
	struct rmi_device *rmi_dev = fn->rmi_dev;
	struct rmi_driver_data *drv_data = dev_get_drvdata(&rmi_dev->dev);
	struct f1a_data *f1a;
	int error;

	if (!drv_data->input) {
		dev_info(&fn->dev, "F1A: no input device found, ignoring\n");
		return -ENXIO;
	}

	f1a = devm_kzalloc(&fn->dev, sizeof(*f1a), GFP_KERNEL);
	if (!f1a)
		return -ENOMEM;

	f1a->input = drv_data->input;

	error = rmi_f1a_initialize(fn, f1a);
	if (error)
		return error;

	dev_set_drvdata(&fn->dev, f1a);

	if (f1a->num_keys) {
		struct device *xdev = rmi_dev->xport->dev;

		error = devm_device_add_group(&fn->dev, &rmi_f1a_group);
		if (error)
			return error;
		/* a stable path for the touch HAL */
		error = sysfs_create_link(&xdev->kobj, &fn->dev.kobj, "rmi4-f1a");
		if (error)
			return error;
		return devm_add_action_or_reset(&fn->dev, rmi_f1a_remove_link, xdev);
	}

	return 0;
}

struct rmi_function_handler rmi_f1a_handler = {
	.driver = {
		.name = "rmi4_f1a",
	},
	.func = 0x1a,
	.probe = rmi_f1a_probe,
	.config = rmi_f1a_config,
	.attention = rmi_f1a_attention,
};
