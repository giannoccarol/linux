// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lens controller of the "Carrera" camera module (Lumia 950 and 950 XL)
 *
 * One chip moves the focus and steadies the image. It has 16-bit registers
 * of 8 bits each and does not advance the address by itself. A move writes
 * the high byte of the position first, then the two bytes that apply it.
 *
 * The image sensor holds a runtime PM link to this device, so the lens is
 * powered with the sensor and not while an application merely has it open.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#define CARRERA_REG_OIS_CTRL		CCI_REG8(0x0520)
#define CARRERA_OIS_STANDBY		0x01
#define CARRERA_OIS_RUN			0x02
#define CARRERA_REG_OIS_MODE		CCI_REG8(0x0521)
#define CARRERA_OIS_MODE_STILL		0x02
#define CARRERA_REG_OIS_READY		CCI_REG8(0x0524)
#define CARRERA_REG_OIS_GAIN		CCI_REG8(0x0525)
#define CARRERA_OIS_GAIN_STILL		0xe0

#define CARRERA_REG_FOCUS_HI		CCI_REG8(0x05f0)
#define CARRERA_REG_FOCUS_LO		CCI_REG8(0x05f1)
#define CARRERA_REG_FOCUS_APPLY		CCI_REG8(0x05f2)
#define CARRERA_REG_FOCUS_START		CCI_REG8(0x05f3)

/* Where the lens rests, and the range the modules are calibrated in */
#define CARRERA_FOCUS_PARK		626
#define CARRERA_FOCUS_MAX		1500
#define CARRERA_FOCUS_DEFAULT		909

static const char * const carrera_supply_names[] = {
	"vaf",
	"vana",
	"vio",
};

struct carrera {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *focus;
	struct regulator_bulk_data supplies[ARRAY_SIZE(carrera_supply_names)];
};

static inline struct carrera *to_carrera(struct v4l2_subdev *sd)
{
	return container_of(sd, struct carrera, sd);
}

static int carrera_set_focus(struct carrera *cl, u32 pos)
{
	int ret = 0;

	cci_write(cl->regmap, CARRERA_REG_FOCUS_HI, pos >> 8, &ret);
	cci_write(cl->regmap, CARRERA_REG_FOCUS_LO, pos & 0xff, &ret);
	cci_write(cl->regmap, CARRERA_REG_FOCUS_APPLY, 0x02, &ret);
	cci_write(cl->regmap, CARRERA_REG_FOCUS_START, 0x01, &ret);

	return ret;
}

/* The stabiliser takes one command at a time, and says when it is done */
static int carrera_ois_write(struct carrera *cl, u32 reg, u8 val)
{
	unsigned int i;
	u64 ready;
	int ret;

	ret = cci_write(cl->regmap, reg, val, NULL);
	if (ret)
		return ret;

	for (i = 0; i < 100; i++) {
		ret = cci_read(cl->regmap, CARRERA_REG_OIS_READY, &ready, NULL);
		if (!ret && ready)
			return 0;
		usleep_range(1000, 1500);
	}

	return ret ? ret : -ETIMEDOUT;
}

static int carrera_ois_start(struct carrera *cl)
{
	int ret;

	ret = carrera_ois_write(cl, CARRERA_REG_OIS_CTRL, CARRERA_OIS_STANDBY);
	if (!ret)
		ret = carrera_ois_write(cl, CARRERA_REG_OIS_GAIN,
					CARRERA_OIS_GAIN_STILL);
	if (!ret)
		ret = carrera_ois_write(cl, CARRERA_REG_OIS_MODE,
					CARRERA_OIS_MODE_STILL);
	if (!ret)
		ret = carrera_ois_write(cl, CARRERA_REG_OIS_CTRL,
					CARRERA_OIS_RUN);
	return ret;
}

static int carrera_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct carrera *cl = container_of(ctrl->handler, struct carrera, ctrls);
	int ret;

	if (!pm_runtime_get_if_in_use(cl->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_FOCUS_ABSOLUTE:
		ret = carrera_set_focus(cl, ctrl->val);
		break;
	default:
		ret = -EINVAL;
	}

	pm_runtime_put(cl->dev);
	return ret;
}

static const struct v4l2_ctrl_ops carrera_ctrl_ops = {
	.s_ctrl = carrera_s_ctrl,
};

static int carrera_runtime_suspend(struct device *dev)
{
	struct carrera *cl = to_carrera(dev_get_drvdata(dev));

	/* Lay the lens down before the supply goes, or it falls with a knock */
	carrera_set_focus(cl, CARRERA_FOCUS_PARK);
	usleep_range(20000, 21000);
	cci_write(cl->regmap, CARRERA_REG_OIS_CTRL, CARRERA_OIS_STANDBY, NULL);
	clk_disable_unprepare(cl->mclk);
	regulator_bulk_disable(ARRAY_SIZE(cl->supplies), cl->supplies);

	return 0;
}

static int carrera_runtime_resume(struct device *dev)
{
	struct carrera *cl = to_carrera(dev_get_drvdata(dev));
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(cl->supplies), cl->supplies);
	if (ret)
		return ret;

	ret = clk_prepare_enable(cl->mclk);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(cl->supplies), cl->supplies);
		return ret;
	}
	usleep_range(10000, 11000);

	/* An error would keep the sensor off too, and it works without focus */
	ret = carrera_set_focus(cl, cl->focus->val);
	if (ret) {
		dev_err(dev, "no answer from the lens controller: %d\n", ret);
		return 0;
	}

	/* Focus works without the stabiliser */
	ret = carrera_ois_start(cl);
	if (ret)
		dev_warn(dev, "the stabiliser did not start: %d\n", ret);

	return 0;
}

static const struct v4l2_subdev_ops carrera_ops = { };

static int carrera_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct carrera *cl;
	unsigned int i;
	int ret;

	cl = devm_kzalloc(dev, sizeof(*cl), GFP_KERNEL);
	if (!cl)
		return -ENOMEM;
	cl->dev = dev;

	cl->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(cl->regmap))
		return dev_err_probe(dev, PTR_ERR(cl->regmap), "regmap\n");

	for (i = 0; i < ARRAY_SIZE(cl->supplies); i++)
		cl->supplies[i].supply = carrera_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(cl->supplies),
				      cl->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "getting supplies\n");

	cl->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(cl->mclk))
		return dev_err_probe(dev, PTR_ERR(cl->mclk), "getting clock\n");

	v4l2_i2c_subdev_init(&cl->sd, client, &carrera_ops);
	cl->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;

	v4l2_ctrl_handler_init(&cl->ctrls, 1);
	cl->focus = v4l2_ctrl_new_std(&cl->ctrls, &carrera_ctrl_ops,
				      V4L2_CID_FOCUS_ABSOLUTE,
				      CARRERA_FOCUS_PARK, CARRERA_FOCUS_MAX, 1,
				      CARRERA_FOCUS_DEFAULT);
	if (cl->ctrls.error) {
		ret = cl->ctrls.error;
		goto err_ctrls;
	}
	cl->sd.ctrl_handler = &cl->ctrls;

	ret = media_entity_pads_init(&cl->sd.entity, 0, NULL);
	if (ret)
		goto err_ctrls;
	cl->sd.entity.function = MEDIA_ENT_F_LENS;

	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev(&cl->sd);
	if (ret)
		goto err_pm;

	return 0;

err_pm:
	pm_runtime_disable(dev);
	media_entity_cleanup(&cl->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&cl->ctrls);
	return ret;
}

static void carrera_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct carrera *cl = to_carrera(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&cl->ctrls);
	media_entity_cleanup(&sd->entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		carrera_runtime_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(carrera_pm_ops, carrera_runtime_suspend,
				 carrera_runtime_resume, NULL);

static const struct of_device_id carrera_of_match[] = {
	{ .compatible = "msft,carrera-lens" },
	{ }
};
MODULE_DEVICE_TABLE(of, carrera_of_match);

static struct i2c_driver carrera_driver = {
	.driver = {
		.name = "carrera-lens",
		.of_match_table = carrera_of_match,
		.pm = pm_ptr(&carrera_pm_ops),
	},
	.probe = carrera_probe,
	.remove = carrera_remove,
};
module_i2c_driver(carrera_driver);

MODULE_DESCRIPTION("Lens controller of the Carrera camera module");
MODULE_AUTHOR("Lorenzo Giannoccaro");
MODULE_LICENSE("GPL");
