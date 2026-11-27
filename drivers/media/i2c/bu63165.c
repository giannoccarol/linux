// SPDX-License-Identifier: GPL-2.0-only
/*
 * ROHM BU63165GWL OIS/AF lens controller
 *
 * The BU63165 is a small DSP servo controller. It does nothing until its
 * program and coefficient memories are loaded, so at power-up the driver
 * sends a transaction list from firmware ("rohm/bu63165-<board>.bin"),
 * then the per-module servo calibration from the camera module EEPROM, and
 * then keeps the servo on with stabilisation off. Focus is one command,
 * F0 90 00 <pos hi> <pos lo>, with a 10-bit target.
 *
 * Firmware format: a sequence of { u8 len; u8 bytes[len]; }, each one an
 * I2C write as the module vendor's driver sent it. Writes longer than the
 * adapter allows are split: the first byte is a command and the remaining
 * bytes are a stream, so every piece repeats the command byte.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define BU63165_MAX_FOCUS	1023
#define BU63165_OIS_CAL_LEN	38
#define BU63165_PIECE_MAX	34

/* EEPROM byte offset (within the ois-cal cell) of each servo calibration word */
static const struct {
	u8 cmd, reg, off;
} bu63165_cal_map[] = {
	{ 0x82, 0x30, 0x00 }, { 0x82, 0x31, 0x02 }, { 0x82, 0x32, 0x04 },
	{ 0x84, 0x1e, 0x06 }, { 0x84, 0x9e, 0x08 }, { 0x82, 0x39, 0x0a },
	{ 0x82, 0x3b, 0x0c }, { 0x84, 0x06, 0x0e }, { 0x84, 0x86, 0x10 },
	{ 0x84, 0x6a, 0x1e }, { 0x84, 0x6b, 0x20 }, { 0x84, 0x46, 0x12 },
	{ 0x84, 0xc6, 0x14 }, { 0x84, 0x70, 0x22 }, { 0x84, 0x72, 0x24 },
	{ 0x84, 0x0f, 0x16 }, { 0x84, 0x8f, 0x18 },
};

static const char * const bu63165_supply_names[] = {
	"vdd",
	"vaf",
	"vio",
};

struct bu63165 {
	struct device *dev;
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct regulator_bulk_data supplies[ARRAY_SIZE(bu63165_supply_names)];
	struct gpio_desc *enable;
	struct clk *mclk;
	const char *fw_name;
	u8 cal[BU63165_OIS_CAL_LEN];
	bool have_cal;
	unsigned int max_write;
};

static inline struct bu63165 *to_bu63165(struct v4l2_subdev *sd)
{
	return container_of(sd, struct bu63165, sd);
}

static int bu63165_write(struct bu63165 *bu, const u8 *buf, unsigned int len)
{
	int ret = i2c_master_send(bu->client, buf, len);

	if (ret < 0)
		return ret;
	return ret == len ? 0 : -EIO;
}

/* Send one vendor transaction, split to the adapter's write limit */
static int bu63165_send(struct bu63165 *bu, const u8 *buf, unsigned int len)
{
	u8 piece[BU63165_PIECE_MAX];
	unsigned int chunk, pos;
	int ret;

	if (len <= bu->max_write)
		return bu63165_write(bu, buf, len);

	chunk = min_t(unsigned int, bu->max_write, sizeof(piece)) - 1;
	piece[0] = buf[0];
	for (pos = 1; pos < len; pos += chunk) {
		unsigned int n = min(chunk, len - pos);

		memcpy(piece + 1, buf + pos, n);
		ret = bu63165_write(bu, piece, n + 1);
		if (ret)
			return ret;
	}
	return 0;
}

static int bu63165_cmd4(struct bu63165 *bu, u8 cmd, u8 reg, u8 hi, u8 lo)
{
	u8 buf[4] = { cmd, reg, hi, lo };

	return bu63165_write(bu, buf, sizeof(buf));
}

static int bu63165_load(struct bu63165 *bu)
{
	const struct firmware *fw;
	unsigned int pos = 0, n = 0;
	int ret;

	ret = request_firmware(&fw, bu->fw_name, bu->dev);
	if (ret)
		return dev_err_probe(bu->dev, ret, "firmware %s\n", bu->fw_name);

	while (pos < fw->size) {
		unsigned int len = fw->data[pos++];

		if (!len || len > BU63165_PIECE_MAX || pos + len > fw->size) {
			dev_err(bu->dev, "bad firmware record at %u\n", pos - 1);
			ret = -EINVAL;
			break;
		}
		ret = bu63165_send(bu, fw->data + pos, len);
		/*
		 * The start command (0x8c) reboots the DSP into the loaded
		 * program, and the chip doesn't acknowledge it.
		 */
		if (ret && fw->data[pos] == 0x8c) {
			dev_dbg(bu->dev, "start command not acknowledged\n");
			ret = 0;
		}
		if (fw->data[pos] == 0x8c)
			usleep_range(20000, 21000);
		if (ret) {
			dev_err(bu->dev, "firmware record %u: %d\n", n, ret);
			break;
		}
		pos += len;
		n++;
	}
	release_firmware(fw);
	if (ret)
		return ret;

	dev_dbg(bu->dev, "sent %u firmware records\n", n);
	return 0;
}

static int bu63165_power_on(struct bu63165 *bu)
{
	unsigned int i;
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(bu->supplies), bu->supplies);
	if (ret)
		return ret;
	/* The DSP runs from the camera module's master clock */
	ret = clk_prepare_enable(bu->mclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(bu->supplies), bu->supplies);
		return ret;
	}
	gpiod_set_value_cansleep(bu->enable, 1);
	usleep_range(5000, 6000);

	ret = bu63165_load(bu);
	if (ret)
		goto err_off;

	if (bu->have_cal) {
		for (i = 0; i < ARRAY_SIZE(bu63165_cal_map) && !ret; i++)
			ret = bu63165_cmd4(bu, bu63165_cal_map[i].cmd,
					   bu63165_cal_map[i].reg,
					   bu->cal[bu63165_cal_map[i].off],
					   bu->cal[bu63165_cal_map[i].off + 1]);
		if (ret)
			goto err_off;
	}

	/* Servo on, stabilisation off */
	ret = bu63165_cmd4(bu, 0x84, 0x7f, 0x0c, 0x0c);
	if (ret)
		goto err_off;

	return 0;

err_off:
	gpiod_set_value_cansleep(bu->enable, 0);
	clk_disable_unprepare(bu->mclk);
	regulator_bulk_disable(ARRAY_SIZE(bu->supplies), bu->supplies);
	return ret;
}

static void bu63165_power_off(struct bu63165 *bu)
{
	/* Servo off so the lens settles before the supplies go */
	bu63165_cmd4(bu, 0x84, 0x7f, 0x00, 0x00);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(bu->enable, 0);
	clk_disable_unprepare(bu->mclk);
	regulator_bulk_disable(ARRAY_SIZE(bu->supplies), bu->supplies);
}

static int bu63165_set_focus(struct bu63165 *bu, u32 pos)
{
	u8 buf[5] = { 0xf0, 0x90, 0x00, pos >> 8, pos & 0xff };

	return bu63165_write(bu, buf, sizeof(buf));
}

static int bu63165_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct bu63165 *bu = container_of(ctrl->handler, struct bu63165, ctrls);
	int ret;

	if (!pm_runtime_get_if_in_use(bu->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_FOCUS_ABSOLUTE:
		ret = bu63165_set_focus(bu, ctrl->val);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(bu->dev);
	return ret;
}

static const struct v4l2_ctrl_ops bu63165_ctrl_ops = {
	.s_ctrl = bu63165_s_ctrl,
};

static int bu63165_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	bu63165_power_off(to_bu63165(sd));
	return 0;
}

static int bu63165_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct bu63165 *bu = to_bu63165(sd);
	int ret;

	ret = bu63165_power_on(bu);
	if (ret)
		return ret;

	return bu63165_set_focus(bu, bu->focus->val);
}

static int bu63165_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int bu63165_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);
	return 0;
}

static const struct v4l2_subdev_internal_ops bu63165_internal_ops = {
	.open = bu63165_open,
	.close = bu63165_close,
};

static const struct v4l2_subdev_ops bu63165_ops = { };

static int bu63165_read_cal(struct bu63165 *bu)
{
	struct nvmem_cell *cell;
	size_t len;
	void *buf;

	cell = devm_nvmem_cell_get(bu->dev, "ois-cal");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_info(bu->dev, "no OIS calibration, using firmware defaults\n");
		return 0;
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(bu->dev, PTR_ERR(buf), "reading ois-cal\n");
	if (len >= BU63165_OIS_CAL_LEN) {
		memcpy(bu->cal, buf, BU63165_OIS_CAL_LEN);
		bu->have_cal = true;
	}
	kfree(buf);
	return 0;
}

static int bu63165_probe(struct i2c_client *client)
{
	const struct i2c_adapter_quirks *q = client->adapter->quirks;
	struct device *dev = &client->dev;
	struct bu63165 *bu;
	unsigned int i;
	u32 initial;
	int ret;

	bu = devm_kzalloc(dev, sizeof(*bu), GFP_KERNEL);
	if (!bu)
		return -ENOMEM;
	bu->dev = dev;
	bu->client = client;

	bu->max_write = BU63165_PIECE_MAX;
	if (q && q->max_write_len)
		bu->max_write = min_t(unsigned int, q->max_write_len, bu->max_write);
	if (bu->max_write < 5)
		return dev_err_probe(dev, -EINVAL, "adapter write limit %u too small\n",
				     bu->max_write);

	bu->fw_name = "rohm/bu63165.bin";
	device_property_read_string(dev, "firmware-name", &bu->fw_name);

	for (i = 0; i < ARRAY_SIZE(bu->supplies); i++)
		bu->supplies[i].supply = bu63165_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(bu->supplies), bu->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "getting supplies\n");

	bu->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(bu->enable))
		return dev_err_probe(dev, PTR_ERR(bu->enable), "enable gpio\n");

	bu->mclk = devm_clk_get_optional(dev, "mclk");
	if (IS_ERR(bu->mclk))
		return dev_err_probe(dev, PTR_ERR(bu->mclk), "mclk\n");

	ret = bu63165_read_cal(bu);
	if (ret)
		return ret;

	initial = 0;
	device_property_read_u32(dev, "rohm,initial-position", &initial);

	v4l2_i2c_subdev_init(&bu->sd, client, &bu63165_ops);
	bu->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	bu->sd.internal_ops = &bu63165_internal_ops;

	v4l2_ctrl_handler_init(&bu->ctrls, 1);
	bu->focus = v4l2_ctrl_new_std(&bu->ctrls, &bu63165_ctrl_ops,
				      V4L2_CID_FOCUS_ABSOLUTE, 0,
				      BU63165_MAX_FOCUS, 1,
				      min_t(u32, initial, BU63165_MAX_FOCUS));
	if (bu->ctrls.error) {
		ret = bu->ctrls.error;
		goto err_ctrls;
	}
	bu->sd.ctrl_handler = &bu->ctrls;

	ret = media_entity_pads_init(&bu->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;
	bu->sd.entity.function = MEDIA_ENT_F_LENS;

	/* Powered only while the subdev is open: the download takes ~0.1 s */
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);

	ret = v4l2_async_register_subdev(&bu->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&bu->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&bu->ctrls);
	return ret;
}

static void bu63165_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct bu63165 *bu = to_bu63165(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&bu->ctrls);
	media_entity_cleanup(&sd->entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		bu63165_power_off(bu);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(bu63165_pm_ops, bu63165_runtime_suspend,
				 bu63165_runtime_resume, NULL);

static const struct of_device_id bu63165_of_match[] = {
	{ .compatible = "rohm,bu63165" },
	{ }
};
MODULE_DEVICE_TABLE(of, bu63165_of_match);

static struct i2c_driver bu63165_driver = {
	.driver = {
		.name = "bu63165",
		.of_match_table = bu63165_of_match,
		.pm = pm_ptr(&bu63165_pm_ops),
	},
	.probe = bu63165_probe,
	.remove = bu63165_remove,
};
module_i2c_driver(bu63165_driver);

MODULE_DESCRIPTION("ROHM BU63165GWL OIS/AF lens controller");
MODULE_LICENSE("GPL");
