// SPDX-License-Identifier: GPL-2.0-only
/*
 * FPC1020/FPC1150 fingerprint sensor driven by a TrustZone app.
 *
 * The TZ app owns the sensor's SPI controller and talks to the sensor itself.
 * Linux powers and resets the sensor, keeps the controller's clocks on, and
 * passes the sensor's interrupt on to the vendor userspace, which waits for it
 * on a sysfs attribute.
 *
 * That userspace finds the sensor as an SPI device with "fpc1020" in its
 * modalias and opens fixed paths under /sys/bus/spi/devices/spi12.0, so the
 * driver registers a placeholder SPI controller (the "spi12" alias) that does
 * no transfers, with the sensor as its device 0.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#define FPC_RESET_HIGH1_US	100
#define FPC_RESET_LOW_US	1000
#define FPC_RESET_HIGH2_US	1250
#define FPC_WAKEUP_HOLD_MS	1000

struct fpc1020 {
	struct device *dev;
	struct spi_controller *ctlr;
	struct spi_device *spi;
	struct input_dev *input;

	struct clk *iface_clk;
	struct clk *core_clk;
	u32 spi_rate;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *enable_gpio;
	struct regulator_bulk_data supplies[2];
	int irq;

	struct mutex lock;
	bool clocks_enabled;
	bool wakeup_enabled;
	bool screen_on;
};

static struct fpc1020 *fpc_from_dev(struct device *dev)
{
	return spi_controller_get_devdata(to_spi_device(dev)->controller);
}

static int fpc_set_clocks(struct fpc1020 *fpc, bool enable)
{
	int ret = 0;

	mutex_lock(&fpc->lock);
	if (enable == fpc->clocks_enabled)
		goto out;

	if (enable) {
		ret = clk_set_rate(fpc->core_clk, fpc->spi_rate);
		if (ret)
			goto out;
		ret = clk_prepare_enable(fpc->core_clk);
		if (ret)
			goto out;
		ret = clk_prepare_enable(fpc->iface_clk);
		if (ret) {
			clk_disable_unprepare(fpc->core_clk);
			goto out;
		}
	} else {
		clk_disable_unprepare(fpc->iface_clk);
		clk_disable_unprepare(fpc->core_clk);
	}
	fpc->clocks_enabled = enable;
out:
	mutex_unlock(&fpc->lock);
	if (ret)
		dev_err(fpc->dev, "turning the SPI clocks %s failed: %d\n",
			enable ? "on" : "off", ret);
	return ret;
}

static void fpc_hw_reset(struct fpc1020 *fpc)
{
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(FPC_RESET_HIGH1_US, FPC_RESET_HIGH1_US + 100);
	gpiod_set_value_cansleep(fpc->reset_gpio, 1);
	usleep_range(FPC_RESET_LOW_US, FPC_RESET_LOW_US + 100);
	gpiod_set_value_cansleep(fpc->reset_gpio, 0);
	usleep_range(FPC_RESET_HIGH2_US, FPC_RESET_HIGH2_US + 100);
}

static ssize_t irq_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);

	return sysfs_emit(buf, "%d\n", gpiod_get_value_cansleep(fpc->irq_gpio));
}

static ssize_t irq_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_RW(irq);

static ssize_t clk_enable_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);
	int ret = 0;

	/* the clocks stay on: the app also touches the controller unannounced */
	if (buf[0] == '1')
		ret = fpc_set_clocks(fpc, true);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(clk_enable);

static ssize_t wakeup_enable_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);

	if (sysfs_streq(buf, "enable"))
		WRITE_ONCE(fpc->wakeup_enabled, true);
	else if (sysfs_streq(buf, "disable"))
		WRITE_ONCE(fpc->wakeup_enabled, false);
	else
		return -EINVAL;
	return count;
}
static DEVICE_ATTR_WO(wakeup_enable);

static ssize_t screen_state_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(fpc->screen_on));
}

static ssize_t screen_state_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on != READ_ONCE(fpc->screen_on)) {
		WRITE_ONCE(fpc->screen_on, on);
		sysfs_notify(&dev->kobj, NULL, "screen_state");
	}
	return count;
}
static DEVICE_ATTR_RW(screen_state);

static ssize_t report_home_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);

	if (sysfs_streq(buf, "down"))
		input_report_key(fpc->input, KEY_HOME, 1);
	else if (sysfs_streq(buf, "up"))
		input_report_key(fpc->input, KEY_HOME, 0);
	else
		return -EINVAL;
	input_sync(fpc->input);
	return count;
}
static DEVICE_ATTR_WO(report_home);

static ssize_t update_info_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	return count;
}
static DEVICE_ATTR_WO(update_info);

static ssize_t hw_reset_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fpc1020 *fpc = fpc_from_dev(dev);

	if (!sysfs_streq(buf, "reset"))
		return -EINVAL;
	fpc_hw_reset(fpc);
	return count;
}
static DEVICE_ATTR_WO(hw_reset);

static struct attribute *fpc_attrs[] = {
	&dev_attr_irq.attr,
	&dev_attr_clk_enable.attr,
	&dev_attr_wakeup_enable.attr,
	&dev_attr_screen_state.attr,
	&dev_attr_report_home.attr,
	&dev_attr_update_info.attr,
	&dev_attr_hw_reset.attr,
	NULL
};
ATTRIBUTE_GROUPS(fpc);

static irqreturn_t fpc_irq_handler(int irq, void *data)
{
	struct fpc1020 *fpc = data;

	if (READ_ONCE(fpc->wakeup_enabled))
		pm_wakeup_event(fpc->dev, FPC_WAKEUP_HOLD_MS);
	sysfs_notify(&fpc->spi->dev.kobj, NULL, dev_attr_irq.attr.name);
	return IRQ_HANDLED;
}

static int fpc_transfer_one(struct spi_controller *ctlr, struct spi_device *spi,
			    struct spi_transfer *xfer)
{
	return -EOPNOTSUPP;
}

static void fpc_disable_supplies(void *data)
{
	struct fpc1020 *fpc = data;

	regulator_bulk_disable(ARRAY_SIZE(fpc->supplies), fpc->supplies);
}

static void fpc_unregister_spi(void *data)
{
	spi_unregister_device(data);
}

static void fpc_clocks_off(void *data)
{
	fpc_set_clocks(data, false);
}

static int fpc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct fpc1020 *fpc;
	int ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*fpc));
	if (!ctlr)
		return -ENOMEM;
	fpc = spi_controller_get_devdata(ctlr);
	fpc->dev = dev;
	fpc->ctlr = ctlr;
	fpc->screen_on = true;
	mutex_init(&fpc->lock);

	fpc->iface_clk = devm_clk_get(dev, "iface");
	if (IS_ERR(fpc->iface_clk))
		return dev_err_probe(dev, PTR_ERR(fpc->iface_clk), "no iface clock\n");
	fpc->core_clk = devm_clk_get(dev, "core");
	if (IS_ERR(fpc->core_clk))
		return dev_err_probe(dev, PTR_ERR(fpc->core_clk), "no core clock\n");
	if (of_property_read_u32(dev->of_node, "spi-max-frequency", &fpc->spi_rate))
		fpc->spi_rate = 4800000;

	fpc->supplies[0].supply = "vdd-io";
	fpc->supplies[1].supply = "vdd-ana";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(fpc->supplies), fpc->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	fpc->enable_gpio = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(fpc->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->enable_gpio), "no enable gpio\n");
	fpc->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(fpc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->reset_gpio), "no reset gpio\n");
	fpc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(fpc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(fpc->irq_gpio), "no irq gpio\n");
	fpc->irq = gpiod_to_irq(fpc->irq_gpio);
	if (fpc->irq < 0)
		return fpc->irq;

	ret = regulator_bulk_enable(ARRAY_SIZE(fpc->supplies), fpc->supplies);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, fpc_disable_supplies, fpc);
	if (ret)
		return ret;
	gpiod_set_value_cansleep(fpc->enable_gpio, 1);
	ret = fpc_set_clocks(fpc, true);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(dev, fpc_clocks_off, fpc);
	if (ret)
		return ret;

	fpc->input = devm_input_allocate_device(dev);
	if (!fpc->input)
		return -ENOMEM;
	fpc->input->name = "fpc1020";
	input_set_capability(fpc->input, EV_KEY, KEY_HOME);
	ret = input_register_device(fpc->input);
	if (ret)
		return ret;

	ctlr->dev.of_node = dev->of_node;
	ctlr->num_chipselect = 1;
	ctlr->transfer_one = fpc_transfer_one;
	ret = devm_spi_register_controller(dev, ctlr);
	if (ret)
		return dev_err_probe(dev, ret, "registering the SPI controller failed\n");

	fpc->spi = spi_alloc_device(ctlr);
	if (!fpc->spi)
		return -ENOMEM;
	strscpy(fpc->spi->modalias, "fpc1020", sizeof(fpc->spi->modalias));
	fpc->spi->max_speed_hz = fpc->spi_rate;
	spi_set_chipselect(fpc->spi, 0, 0);
	fpc->spi->dev.groups = fpc_groups;
	ret = spi_add_device(fpc->spi);
	if (ret) {
		spi_dev_put(fpc->spi);
		return dev_err_probe(dev, ret, "adding the sensor device failed\n");
	}
	ret = devm_add_action_or_reset(dev, fpc_unregister_spi, fpc->spi);
	if (ret)
		return ret;

	fpc_hw_reset(fpc);

	device_init_wakeup(dev, true);
	ret = devm_request_threaded_irq(dev, fpc->irq, NULL, fpc_irq_handler,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"fpc1020", fpc);
	if (ret)
		return dev_err_probe(dev, ret, "requesting the IRQ failed\n");
	enable_irq_wake(fpc->irq);

	dev_info(dev, "sensor at %s\n", dev_name(&fpc->spi->dev));
	return 0;
}

static const struct of_device_id fpc_of_match[] = {
	{ .compatible = "fpc,fpc1020-tee" },
	{ }
};
MODULE_DEVICE_TABLE(of, fpc_of_match);

static struct platform_driver fpc_driver = {
	.probe = fpc_probe,
	.driver = {
		.name = "fpc1020-tee",
		.of_match_table = fpc_of_match,
	},
};
module_platform_driver(fpc_driver);

MODULE_DESCRIPTION("FPC1020/FPC1150 fingerprint sensor run by a TrustZone app");
MODULE_LICENSE("GPL");
