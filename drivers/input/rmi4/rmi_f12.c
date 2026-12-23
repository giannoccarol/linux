// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2012-2016 Synaptics Incorporated
 */
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/pm_wakeup.h>
#include <drm/drm_panel.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/property.h>
#include <linux/workqueue.h>
#include <linux/rmi.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include "rmi_driver.h"
#include "rmi_2d_sensor.h"

enum rmi_f12_object_type {
	RMI_F12_OBJECT_NONE			= 0x00,
	RMI_F12_OBJECT_FINGER			= 0x01,
	RMI_F12_OBJECT_STYLUS			= 0x02,
	RMI_F12_OBJECT_PALM			= 0x03,
	RMI_F12_OBJECT_UNCLASSIFIED		= 0x04,
	RMI_F12_OBJECT_GLOVED_FINGER		= 0x06,
	RMI_F12_OBJECT_NARROW_OBJECT		= 0x07,
	RMI_F12_OBJECT_HAND_EDGE		= 0x08,
	RMI_F12_OBJECT_COVER			= 0x0A,
	RMI_F12_OBJECT_STYLUS_2			= 0x0B,
	RMI_F12_OBJECT_ERASER			= 0x0C,
	RMI_F12_OBJECT_SMALL_OBJECT		= 0x0D,
};

#define F12_DATA1_BYTES_PER_OBJ			8
#define RMI_F12_QUERY_RESOLUTION		29

struct f12_data {
	struct rmi_2d_sensor sensor;
	struct rmi_2d_sensor_platform_data sensor_pdata;
	bool has_dribble;

	u16 data_addr;

	struct rmi_register_descriptor query_reg_desc;
	struct rmi_register_descriptor control_reg_desc;
	struct rmi_register_descriptor data_reg_desc;

	/* F12 Data1 describes sensed objects */
	const struct rmi_register_desc_item *data1;
	u16 data1_offset;

	/* F12 Data5 describes finger ACM */
	const struct rmi_register_desc_item *data5;
	u16 data5_offset;

	/* F12 Data5 describes Pen */
	const struct rmi_register_desc_item *data6;
	u16 data6_offset;

	/* F12 Data9 reports relative data */
	const struct rmi_register_desc_item *data9;
	u16 data9_offset;

	const struct rmi_register_desc_item *data15;
	u16 data15_offset;

	/* F12 Data4 holds the detected wakeup gesture */
	const struct rmi_register_desc_item *data4;
	u16 data4_offset;

	/* Control 20 byte 2 bit 1 makes the controller report gestures only */
	struct mutex gesture_mutex;
	bool gesture;		/* gesture mode is on */
	bool panel_off;		/* the display is powered down */
	bool standby;		/* the display may be on, but nobody uses the touch */
	u32 gesture_threshold;	/* F01 wakeup threshold in gesture mode, 0: unchanged */
	u32 double_tap_ms;	/* longest time between the taps, 0: unchanged */
	bool needs_reconfig;	/* touch was reset on unblank, reconfig after panel_on */
	unsigned long gestures;	/* enabled gestures, BIT(id) */
	u16 f51_data;		/* custom F51 data: swipe direction */
	struct gpio_desc *reset_gpio;
	bool no_unblank_reset;	/* the controller runs on while the panel is off */
	struct drm_panel_follower panel_follower;
	struct work_struct reset_work;

	unsigned long irq_mask[];
};

static int rmi_f12_read_register_descs(struct rmi_function *fn,
				       struct f12_data *f12, u16 query_addr)
{
	struct {
		struct rmi_register_descriptor *desc;
		const char *name;
	} descriptors[] = {
		{ &f12->query_reg_desc, "Query" },
		{ &f12->control_reg_desc, "Control" },
		{ &f12->data_reg_desc, "Data" },
	};
	struct rmi_device *rmi_dev = fn->rmi_dev;
	int error;
	int i;

	for (i = 0; i < ARRAY_SIZE(descriptors); i++) {
		error = rmi_read_register_desc(rmi_dev, query_addr,
					       descriptors[i].desc);
		if (error) {
			dev_err(&fn->dev,
				"Failed to read the %s Register Descriptor: %d\n",
				descriptors[i].name, error);
			return error;
		}
		query_addr += 3;
	}

	return 0;
}

static int rmi_f12_read_sensor_tuning(struct f12_data *f12)
{
	const struct rmi_register_desc_item *item;
	struct rmi_2d_sensor *sensor = &f12->sensor;
	struct rmi_function *fn = sensor->fn;
	struct rmi_device *rmi_dev = fn->rmi_dev;
	int ret;
	int offset;
	u8 buf[15];
	int pitch_x = 0;
	int pitch_y = 0;
	int rx_receivers = 0;
	int tx_receivers = 0;
	u16 query_dpm_addr = 0;
	int dpm_resolution = 0;

	item = rmi_get_register_desc_item(&f12->control_reg_desc, 8);
	if (!item) {
		dev_err(&fn->dev,
			"F12 does not have the sensor tuning control register\n");
		return -ENODEV;
	}

	offset = rmi_register_desc_calc_reg_offset(&f12->control_reg_desc, 8);

	if (item->reg_size > sizeof(buf)) {
		dev_err(&fn->dev,
			"F12 control8 should be no bigger than %zd bytes, not: %u\n",
			sizeof(buf), item->reg_size);
		return -ENODEV;
	}

	ret = rmi_read_block(rmi_dev, fn->fd.control_base_addr + offset,
			     buf, item->reg_size);
	if (ret)
		return ret;

	offset = 0;
	if (rmi_register_desc_has_subpacket(item, 0)) {
		sensor->max_x = get_unaligned_le16(&buf[offset]);
		sensor->max_y = get_unaligned_le16(&buf[offset + 2]);
		offset += 4;
	}

	rmi_dbg(RMI_DEBUG_FN, &fn->dev, "%s: max_x: %d max_y: %d\n", __func__,
		sensor->max_x, sensor->max_y);

	if (rmi_register_desc_has_subpacket(item, 1)) {
		pitch_x = get_unaligned_le16(&buf[offset]);
		pitch_y = get_unaligned_le16(&buf[offset + 2]);
		offset += 4;
	}

	if (rmi_register_desc_has_subpacket(item, 2)) {
		/* Units 1/128 sensor pitch */
		rmi_dbg(RMI_DEBUG_FN, &fn->dev,
			"%s: Inactive Border xlo:%d xhi:%d ylo:%d yhi:%d\n",
			__func__,
			buf[offset], buf[offset + 1],
			buf[offset + 2], buf[offset + 3]);

		offset += 4;
	}

	/* When platform data are provided, we're done */
	if (sensor->x_mm && sensor->y_mm)
		return 0;

	/*
	 * Use the Query DPM feature when the resolution query register
	 * exists.
	 */
	if (rmi_get_register_desc_item(&f12->query_reg_desc,
				       RMI_F12_QUERY_RESOLUTION)) {
		offset = rmi_register_desc_calc_reg_offset(&f12->query_reg_desc,
							   RMI_F12_QUERY_RESOLUTION);
		query_dpm_addr = fn->fd.query_base_addr	+ offset;
		ret = rmi_read(fn->rmi_dev, query_dpm_addr, buf);
		if (ret) {
			dev_err(&fn->dev, "Failed to read DPM value: %d\n", ret);
			return ret;
		}
		dpm_resolution = buf[0];

		if (!sensor->x_mm)
			sensor->x_mm = sensor->max_x / dpm_resolution;
		if (!sensor->y_mm)
			sensor->y_mm = sensor->max_y / dpm_resolution;
	} else {
		if (rmi_register_desc_has_subpacket(item, 3)) {
			rx_receivers = buf[offset];
			tx_receivers = buf[offset + 1];
			offset += 2;
		}

		/* Skip over sensor flags */
		if (rmi_register_desc_has_subpacket(item, 4))
			offset += 1;

		if (!sensor->x_mm)
			sensor->x_mm = (pitch_x * rx_receivers) >> 12;
		if (!sensor->y_mm)
			sensor->y_mm = (pitch_y * tx_receivers) >> 12;
	}

	rmi_dbg(RMI_DEBUG_FN, &fn->dev, "%s: x_mm: %d y_mm: %d\n", __func__,
		sensor->x_mm, sensor->y_mm);

	return 0;
}

static void rmi_f12_process_objects(struct f12_data *f12, u8 *data1, u32 size)
{
	struct rmi_2d_sensor *sensor = &f12->sensor;
	u32 objects = min(f12->data1->num_subpackets, size / F12_DATA1_BYTES_PER_OBJ);
	int i;

	for (i = 0; i < objects; i++) {
		struct rmi_2d_sensor_abs_object *obj = &sensor->objs[i];

		obj->type = RMI_2D_OBJECT_NONE;
		obj->mt_tool = MT_TOOL_FINGER;

		switch (data1[0]) {
		case RMI_F12_OBJECT_FINGER:
			obj->type = RMI_2D_OBJECT_FINGER;
			break;
		case RMI_F12_OBJECT_STYLUS:
			obj->type = RMI_2D_OBJECT_STYLUS;
			obj->mt_tool = MT_TOOL_PEN;
			break;
		case RMI_F12_OBJECT_PALM:
			obj->type = RMI_2D_OBJECT_PALM;
			obj->mt_tool = MT_TOOL_PALM;
			break;
		case RMI_F12_OBJECT_UNCLASSIFIED:
			obj->type = RMI_2D_OBJECT_UNCLASSIFIED;
			break;
		}

		obj->x = get_unaligned_le16(&data1[1]);
		obj->y = get_unaligned_le16(&data1[3]);
		obj->z = data1[5];
		obj->wx = data1[6];
		obj->wy = data1[7];

		rmi_2d_sensor_abs_process(sensor, obj, i);

		data1 += F12_DATA1_BYTES_PER_OBJ;
	}

	if (sensor->kernel_tracking)
		input_mt_assign_slots(sensor->input,
				      sensor->tracking_slots,
				      sensor->tracking_pos,
				      sensor->nbr_fingers,
				      sensor->dmax);

	for (i = 0; i < objects; i++)
		rmi_2d_sensor_abs_report(sensor, &sensor->objs[i], i);
}

/*
 * Wakeup gestures of the S3320 gesture firmware, as the OnePlus driver
 * decodes them: the type at 0x0007, the V direction in its third byte and
 * the swipe direction in a custom F51 register. Each is reported with the
 * stock key code; double tap wakes the device.
 */
enum rmi_f12_gesture {
	F12_GESTURE_DOUBLE_TAP,
	F12_GESTURE_DRAW_V,		/* V */
	F12_GESTURE_DRAW_REVERSED_V,	/* ^ */
	F12_GESTURE_DRAW_RIGHT_V,	/* > */
	F12_GESTURE_DRAW_LEFT_V,	/* < */
	F12_GESTURE_DRAW_CIRCLE,
	F12_GESTURE_DOUBLE_SWIPE,	/* two fingers down */
	F12_GESTURE_RIGHT_SWIPE,
	F12_GESTURE_LEFT_SWIPE,
	F12_GESTURE_DOWN_SWIPE,
	F12_GESTURE_UP_SWIPE,
	F12_GESTURE_COUNT,
};

static const struct {
	const char *name;
	unsigned int keycode;
} rmi_f12_gestures[F12_GESTURE_COUNT] = {
	[F12_GESTURE_DOUBLE_TAP]	= { "double_tap", KEY_WAKEUP },
	[F12_GESTURE_DRAW_V]		= { "draw_v", 250 },
	[F12_GESTURE_DRAW_REVERSED_V]	= { "draw_reversed_v", 251 },
	[F12_GESTURE_DRAW_RIGHT_V]	= { "draw_right_v", 252 },
	[F12_GESTURE_DRAW_LEFT_V]	= { "draw_left_v", 253 },
	[F12_GESTURE_DRAW_CIRCLE]	= { "draw_circle", 254 },
	[F12_GESTURE_DOUBLE_SWIPE]	= { "double_swipe", 255 },
	[F12_GESTURE_RIGHT_SWIPE]	= { "right_swipe", 256 },
	[F12_GESTURE_LEFT_SWIPE]	= { "left_swipe", 257 },
	[F12_GESTURE_DOWN_SWIPE]	= { "down_swipe", 258 },
	[F12_GESTURE_UP_SWIPE]		= { "up_swipe", 259 },
};

#define F12_RESET_CMD		0x01	/* F01 command: device reset */
#define F12_RESET_DELAY_MS	100
#define F12_GESTURE_REG		0x0007
#define F12_TYPE_DOUBLE_TAP	0x03
#define F12_TYPE_SWIPE		0x07
#define F12_TYPE_CIRCLE		0x08
#define F12_TYPE_VEE		0x0a
#define F51_SWIPE_OFFSET	0x18

static int rmi_f12_decode_gesture(struct rmi_function *fn, struct f12_data *f12,
				  const u8 *buf)
{
	u8 swipe;

	switch (buf[0]) {
	case F12_TYPE_DOUBLE_TAP:
		return F12_GESTURE_DOUBLE_TAP;
	case F12_TYPE_CIRCLE:
		return F12_GESTURE_DRAW_CIRCLE;
	case F12_TYPE_VEE:
		switch (buf[2]) {
		case 0x01: return F12_GESTURE_DRAW_REVERSED_V;
		case 0x02: return F12_GESTURE_DRAW_V;
		case 0x04: return F12_GESTURE_DRAW_LEFT_V;
		case 0x08: return F12_GESTURE_DRAW_RIGHT_V;
		}
		break;
	case F12_TYPE_SWIPE:
		if (!f12->f51_data ||
		    rmi_read(fn->rmi_dev, f12->f51_data + F51_SWIPE_OFFSET, &swipe))
			break;
		switch (swipe) {
		case 0x41: return F12_GESTURE_RIGHT_SWIPE;
		case 0x42: return F12_GESTURE_LEFT_SWIPE;
		case 0x44: return F12_GESTURE_DOWN_SWIPE;
		case 0x48: return F12_GESTURE_UP_SWIPE;
		case 0x80: return F12_GESTURE_DOUBLE_SWIPE;
		}
		break;
	}

	return -EINVAL;
}

static int rmi_f12_write_gesture(struct rmi_function *fn, struct f12_data *f12,
				 bool on);

static irqreturn_t rmi_f12_gesture_attention(struct rmi_function *fn,
					     struct f12_data *f12)
{
	struct input_dev *input = f12->sensor.input;
	u16 addr = F12_GESTURE_REG;
	u8 buf[5];
	int ret, gesture;

	/* The register map depends on the firmware */
	if (f12->data4)
		addr = fn->fd.data_base_addr +
		       rmi_register_desc_calc_reg_offset(&f12->data_reg_desc, 4);

	ret = rmi_read_block(fn->rmi_dev, addr, buf, sizeof(buf));
	if (ret < 0) {
		dev_err(&fn->dev, "Failed to read gesture: %d\n", ret);
		return IRQ_RETVAL(ret);
	}

	gesture = rmi_f12_decode_gesture(fn, f12, buf);
	dev_dbg(&fn->dev, "gesture %d: %*ph\n", gesture, (int)sizeof(buf), buf);

	/*
	 * Data4 keeps the gesture until the controller leaves this mode, and
	 * the display may stay off after it (proximity check): pass through
	 * the normal mode to get ready for the next one.
	 */
	if (buf[0]) {
		mutex_lock(&f12->gesture_mutex);
		if (f12->gesture &&
		    (rmi_f12_write_gesture(fn, f12, false) ||
		     rmi_f12_write_gesture(fn, f12, true)))
			dev_warn(&fn->dev, "Failed to re-arm wakeup gestures\n");
		mutex_unlock(&f12->gesture_mutex);
	}

	if (gesture < 0 || !test_bit(gesture, &f12->gestures))
		return IRQ_HANDLED;

	pm_wakeup_dev_event(&fn->dev, 500, true);
	input_report_key(input, rmi_f12_gestures[gesture].keycode, 1);
	input_sync(input);
	input_report_key(input, rmi_f12_gestures[gesture].keycode, 0);
	input_sync(input);

	return IRQ_HANDLED;
}

static irqreturn_t rmi_f12_attention(int irq, void *ctx)
{
	struct rmi_function *fn = ctx;
	struct rmi_device *rmi_dev = fn->rmi_dev;
	struct rmi_driver_data *drvdata = dev_get_drvdata(&rmi_dev->dev);
	struct f12_data *f12 = dev_get_drvdata(&fn->dev);
	struct rmi_2d_sensor *sensor = &f12->sensor;
	u32 valid_bytes = sensor->pkt_size;
	int retval;

	if (f12->gesture)
		return rmi_f12_gesture_attention(fn, f12);

	if (drvdata->attn_data.data) {
		valid_bytes = min_t(u32, sensor->attn_size, drvdata->attn_data.size);
		memcpy(sensor->data_pkt, drvdata->attn_data.data, valid_bytes);
		drvdata->attn_data.data += valid_bytes;
		drvdata->attn_data.size -= valid_bytes;
	} else {
		retval = rmi_read_block(rmi_dev, f12->data_addr,
					sensor->data_pkt, sensor->pkt_size);
		if (retval < 0) {
			dev_err(&fn->dev, "Failed to read object data. Code: %d.\n",
				retval);
			return IRQ_RETVAL(retval);
		}
	}

	if (f12->data1)
		rmi_f12_process_objects(f12, &sensor->data_pkt[f12->data1_offset],
					valid_bytes);

	input_mt_sync_frame(sensor->input);

	return IRQ_HANDLED;
}

static int rmi_f12_update_dribble(struct rmi_function *fn, struct f12_data *f12)
{
	const struct rmi_register_desc_item *item;
	struct rmi_device *rmi_dev = fn->rmi_dev;
	u8 subpacket_offset = 0;
	u16 control_offset;
	u32 control_size;
	int error;
	u8 buf[3];

	item = rmi_get_register_desc_item(&f12->control_reg_desc, 20);
	if (!item)
		return 0;

	control_offset = rmi_register_desc_calc_reg_offset(&f12->control_reg_desc, 20);

	/*
	 * The byte containing the EnableDribble bit will be
	 * in either byte 0 or byte 2 of control 20. Depending
	 * on the existence of subpacket 0. If control 20 is
	 * larger then 3 bytes, just read the first 3.
	 */
	control_size = min(item->reg_size, 3U);

	error = rmi_read_block(rmi_dev, fn->fd.control_base_addr + control_offset,
			       buf, control_size);
	if (error)
		return error;

	if (rmi_register_desc_has_subpacket(item, 0))
		subpacket_offset += 1;

	switch (f12->sensor.dribble) {
	case RMI_REG_STATE_OFF:
		buf[subpacket_offset] &= ~BIT(2);
		break;
	case RMI_REG_STATE_ON:
		buf[subpacket_offset] |= BIT(2);
		break;
	case RMI_REG_STATE_DEFAULT:
	default:
		break;
	}

	error = rmi_write_block(rmi_dev, fn->fd.control_base_addr + control_offset,
				buf, control_size);
	if (error)
		return error;

	return 0;
}

static int rmi_f12_write_gesture(struct rmi_function *fn, struct f12_data *f12,
				 bool on)
{
	const struct rmi_register_desc_item *item;
	struct rmi_device *rmi_dev = fn->rmi_dev;
	u16 addr;
	u8 buf[3];
	int error;

	item = rmi_get_register_desc_item(&f12->control_reg_desc, 20);
	if (!item || item->reg_size < 3)
		return -ENODEV;

	addr = fn->fd.control_base_addr +
	       rmi_register_desc_calc_reg_offset(&f12->control_reg_desc, 20);

	error = rmi_read_block(rmi_dev, addr, buf, sizeof(buf));
	if (error)
		return error;

	if (on)
		buf[2] |= BIT(1);
	else
		buf[2] &= ~BIT(1);

	return rmi_write_block(rmi_dev, addr, buf, sizeof(buf));
}

/*
 * With the firmware threshold a light double tap often does not bring the
 * controller out of its doze: use a lower one while only gestures matter.
 */
static void rmi_f12_gesture_threshold(struct rmi_function *fn,
				      struct f12_data *f12, bool on)
{
	struct rmi_driver_data *drvdata = dev_get_drvdata(&fn->rmi_dev->dev);
	int error;

	if (!f12->gesture_threshold || !drvdata->f01_container)
		return;

	error = rmi_f01_set_wakeup_threshold(drvdata->f01_container,
					     on ? f12->gesture_threshold : 0);
	if (error)
		dev_warn(&fn->dev, "Failed to set the wakeup threshold: %d\n",
			 error);
}

/*
 * Control 18 holds the double tap zone (bytes 0 to 7), the longest time
 * between the taps in 10 ms units (byte 8) and their distance (byte 9). It
 * goes back to the firmware values at each reset.
 */
static void rmi_f12_double_tap_time(struct rmi_function *fn,
				    struct f12_data *f12)
{
	const struct rmi_register_desc_item *item;
	u8 buf[10];
	u16 addr;

	item = rmi_get_register_desc_item(&f12->control_reg_desc, 18);
	if (!f12->double_tap_ms || !item || item->reg_size < sizeof(buf))
		return;

	addr = fn->fd.control_base_addr +
	       rmi_register_desc_calc_reg_offset(&f12->control_reg_desc, 18);
	if (rmi_read_block(fn->rmi_dev, addr, buf, sizeof(buf)))
		return;

	buf[8] = min(f12->double_tap_ms / 10, 255U);
	if (rmi_write_block(fn->rmi_dev, addr, buf, sizeof(buf)))
		dev_warn(&fn->dev, "Failed to set the double tap time\n");
}

/* Gesture mode while the panel is off or idle and any gesture is enabled */
static int rmi_f12_update_gesture_mode(struct rmi_function *fn)
{
	struct f12_data *f12 = dev_get_drvdata(&fn->dev);
	struct rmi_driver_data *drvdata = dev_get_drvdata(&fn->rmi_dev->dev);
	bool on;
	int error = 0;
	int i;

	mutex_lock(&f12->gesture_mutex);
	on = (f12->panel_off || f12->standby) && f12->gestures;
	if (f12->gesture != on) {
		rmi_f12_gesture_threshold(fn, f12, on);
		if (on)
			rmi_f12_double_tap_time(fn, f12);
		error = rmi_f12_write_gesture(fn, f12, on);
		if (!error) {
			f12->gesture = on;
			drvdata->wake_gesture = on;
			/* lift any finger that was down when the mode changed */
			for (i = 0; i < f12->sensor.nbr_fingers; i++) {
				input_mt_slot(f12->sensor.input, i);
				input_mt_report_slot_inactive(f12->sensor.input);
			}
			input_mt_sync_frame(f12->sensor.input);
			input_sync(f12->sensor.input);
		}
	}
	mutex_unlock(&f12->gesture_mutex);

	return error;
}

struct rmi_f12_gesture_attr {
	struct device_attribute attr;
	int gesture;
};

static ssize_t rmi_f12_gesture_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct f12_data *f12 = dev_get_drvdata(dev);
	int g = container_of(attr, struct rmi_f12_gesture_attr, attr)->gesture;

	return sysfs_emit(buf, "%d\n", test_bit(g, &f12->gestures));
}

static ssize_t rmi_f12_gesture_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct rmi_function *fn = to_rmi_function(dev);
	struct f12_data *f12 = dev_get_drvdata(dev);
	int g = container_of(attr, struct rmi_f12_gesture_attr, attr)->gesture;
	bool on;
	int error;

	error = kstrtobool(buf, &on);
	if (error)
		return error;

	assign_bit(g, &f12->gestures, on);
	drm_panel_follower_set_wake(&f12->panel_follower, !!f12->gestures);
	error = rmi_f12_update_gesture_mode(fn);

	return error ?: count;
}

#define F12_GESTURE_ATTR(_id, _name)					\
	static struct rmi_f12_gesture_attr f12_attr_##_name = {		\
		.attr = __ATTR(_name, 0644, rmi_f12_gesture_show,	\
			       rmi_f12_gesture_store),			\
		.gesture = _id,						\
	}

F12_GESTURE_ATTR(F12_GESTURE_DOUBLE_TAP, double_tap);
F12_GESTURE_ATTR(F12_GESTURE_DRAW_V, draw_v);
F12_GESTURE_ATTR(F12_GESTURE_DRAW_REVERSED_V, draw_reversed_v);
F12_GESTURE_ATTR(F12_GESTURE_DRAW_RIGHT_V, draw_right_v);
F12_GESTURE_ATTR(F12_GESTURE_DRAW_LEFT_V, draw_left_v);
F12_GESTURE_ATTR(F12_GESTURE_DRAW_CIRCLE, draw_circle);
F12_GESTURE_ATTR(F12_GESTURE_DOUBLE_SWIPE, double_swipe);
F12_GESTURE_ATTR(F12_GESTURE_RIGHT_SWIPE, right_swipe);
F12_GESTURE_ATTR(F12_GESTURE_LEFT_SWIPE, left_swipe);
F12_GESTURE_ATTR(F12_GESTURE_DOWN_SWIPE, down_swipe);
F12_GESTURE_ATTR(F12_GESTURE_UP_SWIPE, up_swipe);

/*
 * With an always-on display the panel stays powered while nobody uses the
 * touch. User space writes 0 here for that time, to get the gestures only.
 */
static ssize_t interactive_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct f12_data *f12 = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", !f12->standby);
}

static ssize_t interactive_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct f12_data *f12 = dev_get_drvdata(dev);
	bool interactive;
	int error;

	error = kstrtobool(buf, &interactive);
	if (error)
		return error;

	f12->standby = !interactive;
	error = rmi_f12_update_gesture_mode(to_rmi_function(dev));

	return error ?: count;
}
static DEVICE_ATTR_RW(interactive);

static struct attribute *rmi_f12_gesture_attrs[] = {
	&dev_attr_interactive.attr,
	&f12_attr_double_tap.attr.attr,
	&f12_attr_draw_v.attr.attr,
	&f12_attr_draw_reversed_v.attr.attr,
	&f12_attr_draw_right_v.attr.attr,
	&f12_attr_draw_left_v.attr.attr,
	&f12_attr_draw_circle.attr.attr,
	&f12_attr_double_swipe.attr.attr,
	&f12_attr_right_swipe.attr.attr,
	&f12_attr_left_swipe.attr.attr,
	&f12_attr_down_swipe.attr.attr,
	&f12_attr_up_swipe.attr.attr,
	NULL,
};

static const struct attribute_group rmi_f12_gesture_group = {
	.name = "gestures",
	.attrs = rmi_f12_gesture_attrs,
};

/*
 * Reconfigure the controller after the panel finishes powering on. The
 * hardware reset itself was already issued in panel_preparing() before
 * the panel turned on (matching stock FB_EARLY_EVENT_BLANK), so resetting
 * here would disrupt the in-cell display's TE/VSYNC timing.
 */
static void rmi_f12_reset_work(struct work_struct *work)
{
	struct f12_data *f12 = container_of(work, struct f12_data, reset_work);
	struct rmi_device *rmi_dev = f12->sensor.fn->rmi_dev;
	int error;

	error = rmi_dev->driver->reset_handler(rmi_dev);
	if (error)
		dev_warn(&f12->sensor.fn->dev, "reconfigure after unblank failed: %d\n",
			 error);
}

static int rmi_f12_panel_preparing(struct drm_panel_follower *follower)
{
	struct f12_data *f12 = container_of(follower, struct f12_data, panel_follower);
	struct rmi_device *rmi_dev = f12->sensor.fn->rmi_dev;
	struct rmi_driver_data *drvdata = dev_get_drvdata(&rmi_dev->dev);
	int error;

	if (!f12->panel_off)
		return 0;

	f12->panel_off = false;
	error = rmi_f12_update_gesture_mode(f12->sensor.fn);

	/*
	 * A reset makes the controller calibrate again, and a finger that is
	 * already on the glass then becomes part of the baseline: the touch
	 * does not answer until the firmware notices. Where the panel does
	 * not need the reset, only use it if the gesture mode did not end.
	 */
	if (f12->no_unblank_reset && !error)
		return 0;

	/*
	 * Match stock synaptics_ts_resume() (FB_EARLY_EVENT_BLANK):
	 * leave gesture mode and pulse the touch reset line BEFORE the
	 * in-cell panel resets and powers on.
	 */
	if (f12->reset_gpio) {
		gpiod_set_value_cansleep(f12->reset_gpio, 1);
		usleep_range(5000, 6000);
		gpiod_set_value_cansleep(f12->reset_gpio, 0);
	} else if (drvdata->f01_container) {
		rmi_write(rmi_dev, drvdata->f01_container->fd.command_base_addr,
			  F12_RESET_CMD);
	}
	f12->needs_reconfig = true;

	return error;
}

/* The display drives gesture mode: on while the panel is powered down */
static int rmi_f12_panel_prepared(struct drm_panel_follower *follower)
{
	struct f12_data *f12 = container_of(follower, struct f12_data, panel_follower);

	/*
	 * Only after a real power cycle: adding the follower calls this at
	 * once for a panel that is already on, while the PDT scan still runs.
	 */
	if (f12->needs_reconfig) {
		f12->needs_reconfig = false;
		schedule_work(&f12->reset_work);
	}

	return 0;
}

static void rmi_f12_cancel_reset(void *data)
{
	cancel_work_sync(data);
}

static void rmi_f12_put_reset_gpio(void *data)
{
	gpiod_put(data);
}

static int rmi_f12_panel_unprepared(struct drm_panel_follower *follower)
{
	struct f12_data *f12 = container_of(follower, struct f12_data, panel_follower);

	cancel_work_sync(&f12->reset_work);
	f12->needs_reconfig = false;
	f12->panel_off = true;
	return rmi_f12_update_gesture_mode(f12->sensor.fn);
}

static const struct drm_panel_follower_funcs rmi_f12_panel_follower_funcs = {
	.panel_preparing = rmi_f12_panel_preparing,
	.panel_prepared = rmi_f12_panel_prepared,
	.panel_unprepared = rmi_f12_panel_unprepared,
};

static void rmi_f12_remove_panel_follower(void *data)
{
	drm_panel_remove_follower(data);
}

static void rmi_f12_remove_link(void *data)
{
	sysfs_remove_link(&((struct device *)data)->kobj, "rmi4-f12");
}

/* Custom F51 sits on page 4 of the S3320's register map */
static void rmi_f12_find_f51(struct rmi_function *fn, struct f12_data *f12)
{
	u8 pdt[6];
	u16 addr;

	for (addr = 0x04e9; addr >= 0x0400 + 6; addr -= 6) {
		if (rmi_read_block(fn->rmi_dev, addr, pdt, sizeof(pdt)) < 0 || !pdt[5])
			return;
		if (pdt[5] == 0x51) {
			f12->f51_data = 0x0400 | pdt[3];
			return;
		}
	}
}

static int rmi_f12_write_control_regs(struct rmi_function *fn)
{
	struct f12_data *f12 = dev_get_drvdata(&fn->dev);

	if (f12->has_dribble && f12->sensor.dribble != RMI_REG_STATE_DEFAULT)
		return rmi_f12_update_dribble(fn, f12);

	return 0;
}

static int rmi_f12_config(struct rmi_function *fn)
{
	struct rmi_driver *drv = fn->rmi_dev->driver;
	struct f12_data *f12 = dev_get_drvdata(&fn->dev);
	struct rmi_driver_data *drvdata = dev_get_drvdata(&fn->rmi_dev->dev);
	int irq_mask_size = BITS_TO_LONGS(drvdata->irq_count);
	unsigned long *abs_mask = f12->irq_mask;
	unsigned long *rel_mask = f12->irq_mask + irq_mask_size;
	struct rmi_2d_sensor *sensor;
	int ret;

	sensor = &f12->sensor;

	if (!sensor->report_abs)
		drv->clear_irq_bits(fn->rmi_dev, abs_mask);
	else
		drv->set_irq_bits(fn->rmi_dev, abs_mask);

	drv->clear_irq_bits(fn->rmi_dev, rel_mask);

	ret = rmi_f12_write_control_regs(fn);
	if (ret)
		dev_warn(&fn->dev,
			 "Failed to write F12 control registers: %d\n", ret);

	if (f12->gesture) {
		rmi_f12_gesture_threshold(fn, f12, true);
		rmi_f12_double_tap_time(fn, f12);
		if (rmi_f12_write_gesture(fn, f12, true))
			dev_warn(&fn->dev, "Failed to re-arm wakeup gestures\n");
	}

	return 0;
}

static int rmi_f12_probe(struct rmi_function *fn)
{
	struct f12_data *f12;
	int ret;
	struct rmi_device *rmi_dev = fn->rmi_dev;
	char buf;
	u16 query_addr = fn->fd.query_base_addr;
	const struct rmi_register_desc_item *item;
	struct rmi_2d_sensor *sensor;
	struct rmi_device_platform_data *pdata = rmi_get_platform_data(rmi_dev);
	struct rmi_driver_data *drvdata = dev_get_drvdata(&rmi_dev->dev);
	size_t data_offset = 0;
	size_t pkt_size;
	int irq_mask_size;
	int i;

	rmi_dbg(RMI_DEBUG_FN, &fn->dev, "%s\n", __func__);

	irq_mask_size = BITS_TO_LONGS(drvdata->irq_count);

	ret = rmi_read(fn->rmi_dev, query_addr, &buf);
	if (ret < 0) {
		dev_err(&fn->dev, "Failed to read general info register: %d\n",
			ret);
		return -ENODEV;
	}
	++query_addr;

	if (!(buf & BIT(0))) {
		dev_err(&fn->dev,
			"Behavior of F12 without register descriptors is undefined.\n");
		return -ENODEV;
	}

	f12 = devm_kzalloc(&fn->dev, struct_size(f12, irq_mask, irq_mask_size * 2),
			   GFP_KERNEL);
	if (!f12)
		return -ENOMEM;

	set_bit(fn->irq_pos, f12->irq_mask);
	set_bit(fn->irq_pos + 1, f12->irq_mask + irq_mask_size);

	f12->has_dribble = !!(buf & BIT(3));

	if (fn->dev.of_node) {
		ret = rmi_2d_sensor_of_probe(&fn->dev, &f12->sensor_pdata);
		if (ret)
			return ret;
	} else {
		f12->sensor_pdata = pdata->sensor_pdata;
	}

	ret = rmi_f12_read_register_descs(fn, f12, query_addr);
	if (ret)
		return ret;

	sensor = &f12->sensor;
	sensor->fn = fn;
	f12->data_addr = fn->fd.data_base_addr;
	pkt_size = rmi_register_desc_calc_size(&f12->data_reg_desc);
	if (pkt_size > SZ_1M) {
		dev_err(&fn->dev, "Invalid data packet size: %zu\n", pkt_size);
		return -EINVAL;
	}
	sensor->pkt_size = pkt_size;

	sensor->axis_align = f12->sensor_pdata.axis_align;

	sensor->x_mm = f12->sensor_pdata.x_mm;
	sensor->y_mm = f12->sensor_pdata.y_mm;
	sensor->dribble = f12->sensor_pdata.dribble;

	if (sensor->sensor_type == rmi_sensor_default)
		sensor->sensor_type = f12->sensor_pdata.sensor_type;

	rmi_dbg(RMI_DEBUG_FN, &fn->dev, "%s: data packet size: %u\n", __func__,
		sensor->pkt_size);
	sensor->data_pkt = devm_kmalloc(&fn->dev, sensor->pkt_size, GFP_KERNEL);
	if (!sensor->data_pkt)
		return -ENOMEM;

	dev_set_drvdata(&fn->dev, f12);

	ret = rmi_f12_read_sensor_tuning(f12);
	if (ret)
		return ret;

	/*
	 * Identify available data registers and calculate their offsets within
	 * the attention report. For HID devices, only Data1 and Data5 are
	 * included in the report; other registers may be described but are
	 * not transmitted in the attention packet and thus skipped here.
	 */
	for (i = 0; i < 16; i++) {
		item = rmi_get_register_desc_item(&f12->data_reg_desc, i);
		if (!item)
			continue;

		/* HID attention reports only contain Data1 and Data5 */
		if (drvdata->attn_data.data && i != 1 && i != 5)
			continue;

		if (data_offset > U16_MAX) {
			dev_err(&fn->dev, "Invalid offset for data%d: %zu\n",
				i, data_offset);
			return -EINVAL;
		}

		switch (i) {
		case 1:
			f12->data1 = item;
			f12->data1_offset = data_offset;

			if (item->num_subpackets > 255) {
				dev_err(&fn->dev,
					"Too many fingers declared: %d\n",
					item->num_subpackets);
				return -EINVAL;
			}

			sensor->nbr_fingers = item->num_subpackets;
			sensor->report_abs = 1;
			sensor->attn_size += item->reg_size;
			break;

		case 4:
			f12->data4 = item;
			f12->data4_offset = data_offset;
			break;

		case 5:
			f12->data5 = item;
			f12->data5_offset = data_offset;
			sensor->attn_size += item->reg_size;
			break;

		case 6:
			f12->data6 = item;
			f12->data6_offset = data_offset;
			break;

		case 9:
			f12->data9 = item;
			f12->data9_offset = data_offset;
			if (!sensor->report_abs)
				sensor->report_rel = 1;
			break;

		case 15:
			f12->data15 = item;
			f12->data15_offset = data_offset;
			break;
		}

		data_offset += item->reg_size;
	}

	/* allocate the in-kernel tracking buffers */
	sensor->tracking_pos = devm_kcalloc(&fn->dev, sensor->nbr_fingers,
					    sizeof(*sensor->tracking_pos),
					    GFP_KERNEL);
	if (!sensor->tracking_pos)
		return -ENOMEM;

	sensor->tracking_slots = devm_kcalloc(&fn->dev, sensor->nbr_fingers,
					      sizeof(*sensor->tracking_slots),
					      GFP_KERNEL);
	if (!sensor->tracking_slots)
		return -ENOMEM;

	sensor->objs = devm_kcalloc(&fn->dev, sensor->nbr_fingers,
				    sizeof(*sensor->objs), GFP_KERNEL);
	if (!sensor->objs)
		return -ENOMEM;

	ret = rmi_2d_sensor_configure_input(fn, sensor);
	if (ret)
		return ret;

	mutex_init(&f12->gesture_mutex);
	if (rmi_get_register_desc_item(&f12->control_reg_desc, 20)) {
		struct device *xdev = rmi_dev->xport->dev;

		for (i = 0; i < F12_GESTURE_COUNT; i++)
			input_set_capability(sensor->input, EV_KEY,
					     rmi_f12_gestures[i].keycode);
		device_init_wakeup(&fn->dev, true);
		device_property_read_u32(xdev, "syna,gesture-wakeup-threshold",
					 &f12->gesture_threshold);
		device_property_read_u32(xdev, "syna,double-tap-time-ms",
					 &f12->double_tap_ms);
		f12->no_unblank_reset =
			device_property_read_bool(xdev, "syna,no-unblank-reset");
		rmi_f12_find_f51(fn, f12);

		ret = devm_device_add_group(&fn->dev, &rmi_f12_gesture_group);
		if (ret)
			return ret;

		/* a stable path for the touch and power HALs */
		ret = sysfs_create_link(&xdev->kobj, &fn->dev.kobj, "rmi4-f12");
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(&fn->dev, rmi_f12_remove_link, xdev);
		if (ret)
			return ret;

		if (drm_is_panel_follower(xdev)) {
			f12->reset_gpio = gpiod_get_optional(xdev, "reset", GPIOD_OUT_LOW);
			if (IS_ERR(f12->reset_gpio))
				return PTR_ERR(f12->reset_gpio);
			if (f12->reset_gpio) {
				ret = devm_add_action_or_reset(&fn->dev,
							       rmi_f12_put_reset_gpio,
							       f12->reset_gpio);
				if (ret)
					return ret;
			}
			INIT_WORK(&f12->reset_work, rmi_f12_reset_work);
			ret = devm_add_action_or_reset(&fn->dev, rmi_f12_cancel_reset,
						       &f12->reset_work);
			if (ret)
				return ret;
			f12->panel_follower.funcs = &rmi_f12_panel_follower_funcs;
			ret = drm_panel_add_follower(xdev, &f12->panel_follower);
			if (ret)
				return ret;
			ret = devm_add_action_or_reset(&fn->dev,
						       rmi_f12_remove_panel_follower,
						       &f12->panel_follower);
			if (ret)
				return ret;
		}
		dev_info(&fn->dev, "wakeup gestures, swipes from F51 data %#x\n",
			 f12->f51_data);
	}

	return 0;
}

struct rmi_function_handler rmi_f12_handler = {
	.driver = {
		.name = "rmi4_f12",
	},
	.func = 0x12,
	.probe = rmi_f12_probe,
	.config = rmi_f12_config,
	.attention = rmi_f12_attention,
};
