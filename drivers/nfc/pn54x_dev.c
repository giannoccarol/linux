// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP PN547/PN548 as a character device
 *
 * The NFC stack of Android runs the NCI protocol in user space and only wants
 * the raw frames: read() returns what the chip has to say, write() sends a
 * frame, one ioctl drives the enable and firmware pins. Same interface as the
 * pn544/nq-nci drivers of the vendor kernels.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define PN54X_MAX_FRAME		258
#define PN54X_SET_PWR		_IOW(0xE9, 0x01, unsigned int)

enum pn54x_power {
	PN54X_OFF,
	PN54X_ON,
	PN54X_FIRMWARE,
};

struct pn54x {
	struct i2c_client *client;
	struct miscdevice misc;
	struct gpio_desc *ven;
	struct gpio_desc *firmware;
	struct clk *clk;
	wait_queue_head_t wait;
	struct mutex lock;	/* bus transfers and power changes */
	atomic_t opened;
	bool clk_on;
	bool powered;
	bool irq_wake;
	/* the interrupt is level triggered: off from the handler to the read */
	spinlock_t irq_lock;
	bool irq_on;
	bool pending;
};

static void pn54x_arm(struct pn54x *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	pn->pending = false;
	if (!pn->irq_on) {
		pn->irq_on = true;
		enable_irq(pn->client->irq);
	}
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

static void pn54x_disarm(struct pn54x *pn)
{
	unsigned long flags;

	spin_lock_irqsave(&pn->irq_lock, flags);
	pn->pending = false;
	if (pn->irq_on) {
		pn->irq_on = false;
		disable_irq_nosync(pn->client->irq);
	}
	spin_unlock_irqrestore(&pn->irq_lock, flags);
}

static irqreturn_t pn54x_irq(int irq, void *data)
{
	struct pn54x *pn = data;

	if (device_may_wakeup(&pn->client->dev))
		pm_wakeup_event(&pn->client->dev, 500);

	spin_lock(&pn->irq_lock);
	if (pn->irq_on) {
		pn->irq_on = false;
		disable_irq_nosync(irq);
	}
	pn->pending = true;
	spin_unlock(&pn->irq_lock);
	wake_up(&pn->wait);

	return IRQ_HANDLED;
}

static ssize_t pn54x_read(struct file *file, char __user *buf, size_t count, loff_t *off)
{
	struct pn54x *pn = file->private_data;
	u8 frame[PN54X_MAX_FRAME];
	int ret;

	count = min(count, sizeof(frame));
	if (!count)
		return 0;

	if (!READ_ONCE(pn->pending)) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(pn->wait, READ_ONCE(pn->pending) ||
					       !READ_ONCE(pn->powered));
		if (ret)
			return ret;
	}

	mutex_lock(&pn->lock);
	if (!pn->powered) {
		mutex_unlock(&pn->lock);
		return -ENODEV;
	}
	ret = i2c_master_recv(pn->client, frame, count);
	/* a frame is read in pieces: the line stays high until the last one */
	pn54x_arm(pn);
	mutex_unlock(&pn->lock);

	if (ret < 0)
		return ret;
	return copy_to_user(buf, frame, ret) ? -EFAULT : ret;
}

static ssize_t pn54x_write(struct file *file, const char __user *buf, size_t count, loff_t *off)
{
	struct pn54x *pn = file->private_data;
	u8 frame[PN54X_MAX_FRAME];
	int ret, tries;

	if (!count || count > sizeof(frame))
		return -EINVAL;
	if (copy_from_user(frame, buf, count))
		return -EFAULT;

	mutex_lock(&pn->lock);
	if (!pn->powered) {
		mutex_unlock(&pn->lock);
		return -ENODEV;
	}
	/* in standby the chip wakes on its address and refuses the first try */
	for (tries = 0; tries < 3; tries++) {
		ret = i2c_master_send(pn->client, frame, count);
		if (ret >= 0)
			break;
		usleep_range(5000, 6000);
	}
	usleep_range(1000, 1100);
	mutex_unlock(&pn->lock);

	return ret;
}

static __poll_t pn54x_poll(struct file *file, poll_table *table)
{
	struct pn54x *pn = file->private_data;

	poll_wait(file, &pn->wait, table);
	return READ_ONCE(pn->pending) ? EPOLLIN | EPOLLRDNORM : 0;
}

static void pn54x_clock(struct pn54x *pn, bool on)
{
	int ret;

	if (pn->clk_on == on)
		return;
	if (!on) {
		clk_disable_unprepare(pn->clk);
	} else {
		ret = clk_prepare_enable(pn->clk);
		if (ret) {
			dev_err(&pn->client->dev, "reference clock: %d\n", ret);
			return;
		}
	}
	pn->clk_on = on;
}

static int pn54x_set_power(struct pn54x *pn, unsigned long mode)
{
	if (mode > PN54X_FIRMWARE)
		return -EINVAL;

	mutex_lock(&pn->lock);
	pn54x_disarm(pn);
	pn->powered = false;
	wake_up(&pn->wait);

	/* every change goes through a reset, a chip that hangs comes back */
	gpiod_set_value_cansleep(pn->ven, 0);
	msleep(mode == PN54X_FIRMWARE ? 100 : 50);
	gpiod_set_value_cansleep(pn->firmware, mode == PN54X_FIRMWARE);

	if (mode == PN54X_OFF) {
		pn54x_clock(pn, false);
	} else {
		pn54x_clock(pn, true);
		msleep(20);
		gpiod_set_value_cansleep(pn->ven, 1);
		msleep(20);
		pn->powered = true;
		pn54x_arm(pn);
	}
	mutex_unlock(&pn->lock);

	return 0;
}

static long pn54x_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	/* 32 and 64 bit callers use the size of their own type in the number */
	if (_IOC_TYPE(cmd) != _IOC_TYPE(PN54X_SET_PWR) || _IOC_NR(cmd) != _IOC_NR(PN54X_SET_PWR))
		return -ENOTTY;
	return pn54x_set_power(file->private_data, arg);
}

static int pn54x_open(struct inode *inode, struct file *file)
{
	struct pn54x *pn = container_of(file->private_data, struct pn54x, misc);

	if (atomic_cmpxchg(&pn->opened, 0, 1))
		return -EBUSY;
	file->private_data = pn;
	return 0;
}

static int pn54x_release(struct inode *inode, struct file *file)
{
	struct pn54x *pn = file->private_data;

	pn54x_set_power(pn, PN54X_OFF);
	atomic_set(&pn->opened, 0);
	return 0;
}

static const struct file_operations pn54x_fops = {
	.owner = THIS_MODULE,
	.open = pn54x_open,
	.release = pn54x_release,
	.read = pn54x_read,
	.write = pn54x_write,
	.poll = pn54x_poll,
	.unlocked_ioctl = pn54x_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int pn54x_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pn54x *pn;
	int ret;

	pn = devm_kzalloc(dev, sizeof(*pn), GFP_KERNEL);
	if (!pn)
		return -ENOMEM;

	pn->client = client;
	mutex_init(&pn->lock);
	spin_lock_init(&pn->irq_lock);
	init_waitqueue_head(&pn->wait);
	i2c_set_clientdata(client, pn);

	pn->ven = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(pn->ven))
		return dev_err_probe(dev, PTR_ERR(pn->ven), "enable gpio\n");
	pn->firmware = devm_gpiod_get_optional(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(pn->firmware))
		return dev_err_probe(dev, PTR_ERR(pn->firmware), "firmware gpio\n");
	pn->clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(pn->clk))
		return dev_err_probe(dev, PTR_ERR(pn->clk), "reference clock\n");

	ret = devm_request_irq(dev, client->irq, pn54x_irq,
			       IRQF_TRIGGER_HIGH | IRQF_NO_AUTOEN, "pn54x", pn);
	if (ret)
		return dev_err_probe(dev, ret, "interrupt\n");

	pn->misc.minor = MISC_DYNAMIC_MINOR;
	pn->misc.name = "pn54x";
	pn->misc.fops = &pn54x_fops;
	pn->misc.parent = dev;
	ret = misc_register(&pn->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc device\n");

	device_init_wakeup(dev, true);
	return 0;
}

static void pn54x_remove(struct i2c_client *client)
{
	struct pn54x *pn = i2c_get_clientdata(client);

	misc_deregister(&pn->misc);
	pn54x_set_power(pn, PN54X_OFF);
}

static int pn54x_suspend(struct device *dev)
{
	struct pn54x *pn = dev_get_drvdata(dev);

	if (device_may_wakeup(dev) && pn->powered && READ_ONCE(pn->irq_on))
		pn->irq_wake = !enable_irq_wake(pn->client->irq);
	return 0;
}

static int pn54x_resume(struct device *dev)
{
	struct pn54x *pn = dev_get_drvdata(dev);

	if (pn->irq_wake)
		disable_irq_wake(pn->client->irq);
	pn->irq_wake = false;
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pn54x_pm, pn54x_suspend, pn54x_resume);

static const struct of_device_id pn54x_of_match[] = {
	{ .compatible = "nxp,pn547" },
	{ }
};
MODULE_DEVICE_TABLE(of, pn54x_of_match);

static struct i2c_driver pn54x_driver = {
	.driver = {
		.name = "pn54x",
		.of_match_table = pn54x_of_match,
		.pm = pm_sleep_ptr(&pn54x_pm),
	},
	.probe = pn54x_probe,
	.remove = pn54x_remove,
};
module_i2c_driver(pn54x_driver);

MODULE_DESCRIPTION("NXP PN54x raw NCI character device");
MODULE_LICENSE("GPL");
