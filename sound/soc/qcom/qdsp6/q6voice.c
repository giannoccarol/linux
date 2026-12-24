// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

/*
 * Calibration (q6voice_set_cal()): a header, then sections of a type, a size
 * and the data, each padded to 4 bytes. The tables are the DSP's own format;
 * the DSP keeps reading them during the call, as the modem changes network
 * and vocoder rate.
 */
#define Q6VOICE_CAL_MAGIC	0x434f5651	/* "QVOC" */

struct q6voice_cal_hdr {
	__le32 magic;
	__le32 tx_topology;	/* vocproc topologies, 0 for the default */
	__le32 rx_topology;
	__le32 count;		/* sections */
} __packed;

struct q6voice_cal_section {
	__le32 type;		/* enum q6voice_cal_type */
	__le32 size;
} __packed;

enum q6voice_cal_type {
	Q6VOICE_CAL_VOCPROC_COL = 1,	/* columns of the vocproc table */
	Q6VOICE_CAL_VOCPROC,		/* vocproc parameters, by network and rates */
	Q6VOICE_CAL_DEV_CFG,		/* vocproc device configuration */
	Q6VOICE_CAL_VOL_COL,		/* columns of the volume table */
	Q6VOICE_CAL_VOL,		/* vocproc parameters by volume step */
	Q6VOICE_CAL_STRM_COL,		/* columns of the stream table */
	Q6VOICE_CAL_STRM,		/* stream parameters, by network and rates */
	Q6VOICE_CAL_TYPES
};

struct q6voice_cal {
	u32 tx_topology, rx_topology;
	const void *data[Q6VOICE_CAL_TYPES];
	u32 size[Q6VOICE_CAL_TYPES];
	u8 blob[];
};

/* What one call registered, to undo when it ends */
enum q6voice_cal_reg {
	Q6VOICE_REG_STRM,
	Q6VOICE_REG_DEV_CFG,
	Q6VOICE_REG_VOCPROC,
	Q6VOICE_REG_VOL,
};

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	unsigned int started;

	/* the calibration tables of this call, mapped in the DSP */
	void *cal_buf;
	dma_addr_t cal_phys;
	size_t cal_size;
	u32 cal_handle;
	unsigned long cal_reg;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];

	/* Protect cal */
	struct mutex cal_lock;
	struct q6voice_cal *cal;
	/* RX volume step, -1 until set */
	int rx_vol_step;
	/* The other party doesn't hear us */
	bool tx_mute;
	/* subscription of the next call (enum q6voice_subscription) */
	int sub;
};

/*
 * The modem names the voice session of each subscription: the primary one
 * is "default modem voice", the secondary one is known by its voice system
 * id, as in the vendor driver.
 */
static const char * const q6voice_session_names[Q6VOICE_SUB_COUNT] = {
	[Q6VOICE_SUB_PRIMARY]	= "default modem voice",
	[Q6VOICE_SUB_SECONDARY]	= "10DC1000",
};

#define Q6VOICE_VOL_RAMP_MS	20
#define Q6VOICE_MUTE_RAMP_MS	20

/*
 * Copy the call's tables into memory the DSP maps: the memory table in the
 * first page, then each table on a page of its own.
 */
static const enum q6voice_cal_type q6voice_cal_tables[] = {
	Q6VOICE_CAL_VOCPROC, Q6VOICE_CAL_DEV_CFG, Q6VOICE_CAL_VOL,
	Q6VOICE_CAL_STRM,
};

static int q6voice_cal_map(struct q6voice_path *p, const struct q6voice_cal *cal,
			   size_t *offs)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct device *dev = p->v->dev;
	size_t size = SZ_4K;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(q6voice_cal_tables); i++) {
		offs[i] = size;
		size += ALIGN(cal->size[q6voice_cal_tables[i]], SZ_4K);
	}
	if (size == SZ_4K)
		return -ENODATA;

	rt->cal_buf = dma_alloc_coherent(dev, size, &rt->cal_phys, GFP_KERNEL);
	if (!rt->cal_buf)
		return -ENOMEM;
	rt->cal_size = size;

	for (i = 0; i < ARRAY_SIZE(q6voice_cal_tables); i++)
		memcpy(rt->cal_buf + offs[i], cal->data[q6voice_cal_tables[i]],
		       cal->size[q6voice_cal_tables[i]]);

	ret = q6mvm_map_memory(rt->sessions[Q6VOICE_SERVICE_MVM], rt->cal_buf,
			       rt->cal_phys, rt->cal_phys + SZ_4K,
			       size - SZ_4K, &rt->cal_handle);
	if (ret) {
		dma_free_coherent(dev, size, rt->cal_buf, rt->cal_phys);
		rt->cal_buf = NULL;
	}
	return ret;
}

/* Register the calibration of the call, in the order downstream does */
static void q6voice_cal_register(struct q6voice_path *p, const struct q6voice_cal *cal)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct q6voice_session *cvp = rt->sessions[Q6VOICE_SERVICE_CVP];
	struct q6voice_session *cvs = rt->sessions[Q6VOICE_SERVICE_CVS];
	struct device *dev = p->v->dev;
	size_t offs[ARRAY_SIZE(q6voice_cal_tables)];
	u64 phys;
	int ret;

	ret = q6voice_cal_map(p, cal, offs);
	if (ret) {
		if (ret != -ENODATA)
			dev_err(dev, "voice calibration not mapped: %d\n", ret);
		return;
	}
	phys = rt->cal_phys;

	if (cvs && cal->size[Q6VOICE_CAL_STRM]) {
		ret = q6cvs_register_cal(cvs, rt->cal_handle, phys + offs[3],
					 cal->size[Q6VOICE_CAL_STRM],
					 cal->data[Q6VOICE_CAL_STRM_COL],
					 cal->size[Q6VOICE_CAL_STRM_COL]);
		if (ret)
			dev_warn(dev, "stream calibration not registered: %d\n", ret);
		else
			__set_bit(Q6VOICE_REG_STRM, &rt->cal_reg);
	}

	if (cal->size[Q6VOICE_CAL_DEV_CFG]) {
		ret = q6cvp_register_dev_cfg(cvp, rt->cal_handle, phys + offs[1],
					     cal->size[Q6VOICE_CAL_DEV_CFG]);
		if (ret)
			dev_warn(dev, "device configuration not registered: %d\n", ret);
		else
			__set_bit(Q6VOICE_REG_DEV_CFG, &rt->cal_reg);
	}

	if (cal->size[Q6VOICE_CAL_VOCPROC]) {
		ret = q6cvp_register_cal(cvp, rt->cal_handle, phys + offs[0],
					 cal->size[Q6VOICE_CAL_VOCPROC],
					 cal->data[Q6VOICE_CAL_VOCPROC_COL],
					 cal->size[Q6VOICE_CAL_VOCPROC_COL]);
		if (ret)
			dev_warn(dev, "vocproc calibration not registered: %d\n", ret);
		else
			__set_bit(Q6VOICE_REG_VOCPROC, &rt->cal_reg);
	}

	if (cal->size[Q6VOICE_CAL_VOL]) {
		ret = q6cvp_register_vol_cal(cvp, rt->cal_handle, phys + offs[2],
					     cal->size[Q6VOICE_CAL_VOL],
					     cal->data[Q6VOICE_CAL_VOL_COL],
					     cal->size[Q6VOICE_CAL_VOL_COL]);
		if (ret)
			dev_warn(dev, "volume calibration not registered: %d\n", ret);
		else
			__set_bit(Q6VOICE_REG_VOL, &rt->cal_reg);
	}
}

static void q6voice_cal_unregister(struct q6voice_path *p)
{
	struct q6voice_path_runtime *rt = p->runtime;
	struct q6voice_session *cvp = rt->sessions[Q6VOICE_SERVICE_CVP];
	struct q6voice_session *cvs = rt->sessions[Q6VOICE_SERVICE_CVS];
	struct device *dev = p->v->dev;

	if (__test_and_clear_bit(Q6VOICE_REG_VOL, &rt->cal_reg))
		q6cvp_deregister_vol_cal(cvp);
	if (__test_and_clear_bit(Q6VOICE_REG_VOCPROC, &rt->cal_reg))
		q6cvp_deregister_cal(cvp);
	if (__test_and_clear_bit(Q6VOICE_REG_DEV_CFG, &rt->cal_reg))
		q6cvp_deregister_dev_cfg(cvp);
	if (__test_and_clear_bit(Q6VOICE_REG_STRM, &rt->cal_reg))
		q6cvs_deregister_cal(cvs);

	if (!rt->cal_buf)
		return;
	/* memory the DSP may still use is never given back */
	if (q6mvm_unmap_memory(rt->sessions[Q6VOICE_SERVICE_MVM], rt->cal_handle))
		dev_err(dev, "voice calibration not unmapped, leaking it\n");
	else
		dma_free_coherent(dev, rt->cal_size, rt->cal_buf, rt->cal_phys);
	rt->cal_buf = NULL;
}

static struct q6voice_session *q6voice_cvp_create(struct q6voice_path *p,
						  const struct q6voice_cal *cal)
{
	u16 tx = q6afe_get_port_id(p->tx_port), rx = q6afe_get_port_id(p->rx_port);
	struct q6voice_session *cvp;

	if (cal && (cal->tx_topology || cal->rx_topology)) {
		cvp = q6cvp_session_create(p->type, tx, rx, cal->tx_topology,
					   cal->rx_topology);
		if (!IS_ERR(cvp))
			return cvp;
		dev_warn(p->v->dev, "topologies %#x/%#x refused (%ld), using the defaults\n",
			 cal->tx_topology, cal->rx_topology, PTR_ERR(cvp));
	}

	return q6cvp_session_create(p->type, tx, rx, 0, 0);
}

static int q6voice_send_tx_mute(struct q6voice_path *p, u16 ramp_ms)
{
	struct q6voice_session *cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];

	return cvs ? q6cvs_set_tx_mute(cvs, p->v->tx_mute, ramp_ms) : -ENODEV;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvp;
	int ret;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type,
					   q6voice_session_names[READ_ONCE(p->v->sub)]);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		struct q6voice_session *cvs;

		guard(mutex)(&p->v->cal_lock);

		/* the modem's stream, for its calibration and the mute */
		if (!p->runtime->sessions[Q6VOICE_SERVICE_CVS]) {
			cvs = q6cvs_session_create(p->type,
						   q6voice_session_names[READ_ONCE(p->v->sub)]);
			if (IS_ERR(cvs))
				dev_warn(dev, "no stream session: %ld\n", PTR_ERR(cvs));
			else
				p->runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;
		}

		cvp = q6voice_cvp_create(p, p->v->cal);
		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;

		if (p->v->cal)
			q6voice_cal_register(p, p->v->cal);
	}

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto cvp_err;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto attach_err;
	}

	/* Before the voice starts: a call that moves to another device muted */
	ret = q6voice_send_tx_mute(p, 0);
	if (ret && p->v->tx_mute)
		dev_err(dev, "failed to mute the microphone: %d\n", ret);

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	if (p->v->rx_vol_step >= 0) {
		ret = q6cvp_set_rx_vol_step(cvp, p->v->rx_vol_step, 0);
		if (ret)
			dev_warn(dev, "RX volume step not set: %d\n", ret);
	}

	return 0;

start_err:
	q6mvm_start(mvm, false);
attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc(sizeof(*p->runtime), GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	q6voice_cal_unregister(p);

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}

	kvfree(v->cal);
	mutex_destroy(&v->cal_lock);
}

/**
 * q6voice_set_cal() - Set the calibration for the next call
 * @v: q6voice
 * @data: calibration, in the format of struct q6voice_cal_hdr
 * @size: size of @data
 *
 * A call takes the calibration when it starts; size 0 removes it.
 */
int q6voice_set_cal(struct q6voice *v, const void *data, size_t size)
{
	const struct q6voice_cal_hdr *hdr = data;
	struct q6voice_cal *cal = NULL;
	size_t off;
	u32 i, n;

	if (size) {
		if (size < sizeof(*hdr) || le32_to_cpu(hdr->magic) != Q6VOICE_CAL_MAGIC)
			return -EINVAL;

		cal = kvzalloc(struct_size(cal, blob, size), GFP_KERNEL);
		if (!cal)
			return -ENOMEM;
		memcpy(cal->blob, data, size);
		cal->tx_topology = le32_to_cpu(hdr->tx_topology);
		cal->rx_topology = le32_to_cpu(hdr->rx_topology);

		n = le32_to_cpu(hdr->count);
		off = sizeof(*hdr);
		for (i = 0; i < n; i++) {
			const struct q6voice_cal_section *sec = (void *)cal->blob + off;
			u32 type, len;

			if (size - off < sizeof(*sec))
				goto invalid;
			type = le32_to_cpu(sec->type);
			len = le32_to_cpu(sec->size);
			off += sizeof(*sec);
			if (len > size - off || !type || type >= Q6VOICE_CAL_TYPES ||
			    cal->data[type])
				goto invalid;
			cal->data[type] = cal->blob + off;
			cal->size[type] = len;
			off += ALIGN(len, 4);
			if (off > size)
				off = size;
		}

		/* a table needs its columns */
		if ((cal->size[Q6VOICE_CAL_VOCPROC] &&
		     !cal->size[Q6VOICE_CAL_VOCPROC_COL]) ||
		    (cal->size[Q6VOICE_CAL_VOL] && !cal->size[Q6VOICE_CAL_VOL_COL]) ||
		    (cal->size[Q6VOICE_CAL_STRM] && !cal->size[Q6VOICE_CAL_STRM_COL]) ||
		    cal->size[Q6VOICE_CAL_VOCPROC_COL] > Q6VOICE_COL_INFO_MAX ||
		    cal->size[Q6VOICE_CAL_VOL_COL] > Q6VOICE_COL_INFO_MAX ||
		    cal->size[Q6VOICE_CAL_STRM_COL] > Q6VOICE_COL_INFO_MAX)
			goto invalid;
	}

	mutex_lock(&v->cal_lock);
	swap(v->cal, cal);
	mutex_unlock(&v->cal_lock);
	kvfree(cal);
	return 0;

invalid:
	kvfree(cal);
	return -EINVAL;
}
EXPORT_SYMBOL_GPL(q6voice_set_cal);

/**
 * q6voice_set_rx_vol_step() - Set the RX volume step
 * @v: q6voice
 * @path: voice path
 * @step: step, matched against the calibration's volume table
 *
 * Applies now during a call, and to the calls after it.
 */
int q6voice_set_rx_vol_step(struct q6voice *v, enum q6voice_path_type path,
			    unsigned int step)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	v->rx_vol_step = step;
	if (p->runtime && p->runtime->started == 3)
		ret = q6cvp_set_rx_vol_step(p->runtime->sessions[Q6VOICE_SERVICE_CVP],
					    step, Q6VOICE_VOL_RAMP_MS);
	mutex_unlock(&p->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_rx_vol_step);

int q6voice_get_rx_vol_step(struct q6voice *v)
{
	return v->rx_vol_step;
}
EXPORT_SYMBOL_GPL(q6voice_get_rx_vol_step);

/**
 * q6voice_set_tx_mute() - Mute or unmute the microphone
 * @v: q6voice
 * @path: voice path
 * @mute: whether the other party hears silence
 *
 * Applies now during a call, and to the calls after it.
 */
int q6voice_set_tx_mute(struct q6voice *v, enum q6voice_path_type path,
			bool mute)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	v->tx_mute = mute;
	if (p->runtime && p->runtime->started == 3)
		ret = q6voice_send_tx_mute(p, Q6VOICE_MUTE_RAMP_MS);
	mutex_unlock(&p->lock);

	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_set_tx_mute);

bool q6voice_get_tx_mute(struct q6voice *v)
{
	return v->tx_mute;
}
EXPORT_SYMBOL_GPL(q6voice_get_tx_mute);

/**
 * q6voice_set_subscription() - Choose the modem subscription of the next call
 * @v: q6voice
 * @sub: subscription
 *
 * A call attaches to the voice session of the subscription chosen when it
 * starts.
 */
void q6voice_set_subscription(struct q6voice *v, enum q6voice_subscription sub)
{
	if (sub < Q6VOICE_SUB_COUNT)
		WRITE_ONCE(v->sub, sub);
}
EXPORT_SYMBOL_GPL(q6voice_set_subscription);

enum q6voice_subscription q6voice_get_subscription(struct q6voice *v)
{
	return READ_ONCE(v->sub);
}
EXPORT_SYMBOL_GPL(q6voice_get_subscription);

struct q6voice *q6voice_create(struct device *dev)
{
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->rx_vol_step = -1;
	mutex_init(&v->cal_lock);

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL v2");
