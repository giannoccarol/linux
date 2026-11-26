// SPDX-License-Identifier: GPL-2.0-only
/*
 * QSEE trusted apps on QSEE 1.x TrustZone (MSM8994 and its generation).
 *
 * The TZ loads apps the Linux side hands it as images in physically
 * contiguous memory, after it has been told where the secure app region is
 * and has loaded the common library (cmnlib). Commands go to an app through a
 * shared buffer; an app may call back into Linux through listener services,
 * which the TZ requests by answering a command with INCOMPLETE.
 *
 * Shared buffers come from the device's reserved DMA pool. The pool is also
 * offered to the vendor fingerprint library as a legacy ION device, since it
 * allocates the buffers it passes to its app itself.
 */

#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/file.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/freezer.h>
#include <linux/idr.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <uapi/misc/qcom_qsee_legacy.h>

#include "qcom_scm.h"

#define QSEE_OWNER_TZ_APPS		48
#define QSEE_OWNER_QSEE_OS		50

#define QSEE_SVC_APP_ID_PLACEHOLDER	0
#define QSEE_SVC_APP_MGR		1
#define QSEE_SVC_LISTENER		2

#define QSEE_CMD_APP_START		1
#define QSEE_CMD_APP_SHUTDOWN		2
#define QSEE_CMD_APP_LOOKUP		3
#define QSEE_CMD_APP_REGION_NOTIFY	5
#define QSEE_CMD_LOAD_SERVICES		7

#define QSEE_CMD_LISTENER_REGISTER	1
#define QSEE_CMD_LISTENER_DEREGISTER	2
#define QSEE_CMD_LISTENER_RESPONSE	3

#define QSEE_CMD_APP_SEND		1

#define QSEE_RESULT_SUCCESS		0
#define QSEE_RESULT_INCOMPLETE		1
#define QSEE_RESULT_FAILURE		0xffffffff

/* the TZ keeps only this much of an app's name */
#define QSEE_TZ_APP_NAME_LEN		8

#define QSEE_MAX_SB_LEN			SZ_4M
#define QSEE_MAX_IMG_LEN		SZ_16M

struct qsee_resp {
	u32 result;
	u32 type;
	u32 data;
};

struct qsee {
	struct device *dev;
	struct miscdevice misc;
	struct miscdevice ion;

	/* held for a whole TZ transaction, listener round trips included */
	struct mutex lock;
	bool cmnlib_loaded;
	struct list_head apps;

	spinlock_t listeners_lock;
	struct list_head listeners;
	wait_queue_head_t resp_wq;
};

struct qsee_app {
	struct list_head node;
	char name[QSEE_APP_NAME_LEN];
	u32 app_id;
};

enum qsee_client_type {
	QSEE_CLIENT_NONE,
	QSEE_CLIENT_APP,
	QSEE_CLIENT_LISTENER,
};

struct qsee_client {
	struct qsee *q;
	enum qsee_client_type type;

	void *sb;
	dma_addr_t sb_phys;
	size_t sb_len;

	u32 app_id;
	char name[QSEE_APP_NAME_LEN];

	/* listener */
	struct list_head node;
	u32 lid;
	wait_queue_head_t rcv_wq;
	bool req_pending;
	bool resp_ready;
	bool dead;
};

static int qsee_call(u32 owner, u32 svc, u32 cmd, u32 arginfo,
		     const u64 *args, unsigned int nargs, struct qsee_resp *r)
{
	u64 res[3];
	int ret;

	ret = qcom_scm_qseecom_call_raw(owner, svc, cmd, arginfo, args, nargs,
					res);
	r->result = lower_32_bits(res[0]);
	r->type = lower_32_bits(res[1]);
	r->data = lower_32_bits(res[2]);
	return ret;
}

static struct qsee_client *qsee_find_listener(struct qsee *q, u32 lid)
{
	struct qsee_client *c;

	list_for_each_entry(c, &q->listeners, node)
		if (c->lid == lid && !c->dead)
			return c;
	return NULL;
}

/*
 * The TZ asked for listener @lid: hand the request to it, wait for its
 * answer, and give that back to the TZ. Called with q->lock held.
 */
static int qsee_serve_listener(struct qsee *q, u32 lid, struct qsee_resp *r)
{
	struct qsee_client *l;
	u32 status = QSEE_RESULT_SUCCESS;
	u64 args[2];

	spin_lock(&q->listeners_lock);
	l = qsee_find_listener(q, lid);
	if (l) {
		l->resp_ready = false;
		l->req_pending = true;
	}
	spin_unlock(&q->listeners_lock);

	if (!l) {
		dev_err(q->dev, "TZ asked for listener %u, which isn't registered\n",
			lid);
		status = QSEE_RESULT_FAILURE;
	} else {
		wake_up_all(&l->rcv_wq);
		while (!wait_event_freezable_timeout(q->resp_wq,
				READ_ONCE(l->resp_ready) || READ_ONCE(l->dead),
				60 * HZ))
			dev_warn(q->dev, "still waiting for listener %u\n", lid);
		if (READ_ONCE(l->dead))
			status = QSEE_RESULT_FAILURE;
		l->req_pending = false;
	}

	args[0] = lid;
	args[1] = status;
	return qsee_call(QSEE_OWNER_QSEE_OS, QSEE_SVC_LISTENER,
			 QSEE_CMD_LISTENER_RESPONSE,
			 QCOM_SCM_ARGS(2, QCOM_SCM_VAL, QCOM_SCM_VAL),
			 args, 2, r);
}

/* One TZ transaction, listener requests included. Called with q->lock held. */
static int qsee_run(struct qsee *q, u32 owner, u32 svc, u32 cmd, u32 arginfo,
		    const u64 *args, unsigned int nargs, struct qsee_resp *r)
{
	int ret;

	lockdep_assert_held(&q->lock);

	ret = qsee_call(owner, svc, cmd, arginfo, args, nargs, r);
	while (!ret && r->result == QSEE_RESULT_INCOMPLETE)
		ret = qsee_serve_listener(q, r->data, r);

	if (ret) {
		dev_err(q->dev, "scm call %u/%u/%u failed: %d\n", owner, svc,
			cmd, ret);
		return ret;
	}
	if (r->result != QSEE_RESULT_SUCCESS) {
		dev_dbg(q->dev, "%u/%u/%u: result %#x type %#x data %#x\n",
			owner, svc, cmd, r->result, r->type, r->data);
		return -EIO;
	}
	return 0;
}

static int qsee_lookup(struct qsee *q, const char *name, u32 *app_id)
{
	size_t len = strnlen(name, QSEE_APP_NAME_LEN);
	struct qsee_resp r;
	dma_addr_t phys;
	u64 args[2];
	char *buf;
	int ret;

	buf = dma_alloc_coherent(q->dev, PAGE_SIZE, &phys, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy(buf, name, len);

	args[0] = phys;
	args[1] = len;
	ret = qsee_run(q, QSEE_OWNER_QSEE_OS, QSEE_SVC_APP_MGR,
		       QSEE_CMD_APP_LOOKUP,
		       QCOM_SCM_ARGS(2, QCOM_SCM_RW, QCOM_SCM_VAL),
		       args, 2, &r);
	dma_free_coherent(q->dev, PAGE_SIZE, buf, phys);
	if (ret == -EIO)
		return -ENOENT;
	if (ret)
		return ret;

	*app_id = r.data;
	return 0;
}

/*
 * An app loaded earlier: by the name it was loaded under, else by what the TZ
 * knows it as. Called with q->lock held.
 */
static int qsee_find_app(struct qsee *q, const char *name, u32 *app_id)
{
	char tzname[QSEE_TZ_APP_NAME_LEN + 1];
	struct qsee_app *a;
	int ret;

	list_for_each_entry(a, &q->apps, node) {
		if (!strcmp(a->name, name)) {
			*app_id = a->app_id;
			return 0;
		}
	}

	ret = qsee_lookup(q, name, app_id);
	if (ret != -ENOENT || strlen(name) <= QSEE_TZ_APP_NAME_LEN)
		return ret;
	strscpy(tzname, name, sizeof(tzname));
	return qsee_lookup(q, tzname, app_id);
}

static int qsee_load(struct qsee *q, u32 cmd, const struct qsee_load_image *img,
		     struct qsee_resp *r)
{
	dma_addr_t phys;
	u64 args[3];
	void *buf;
	int ret;

	if (!img->img_len || img->img_len > QSEE_MAX_IMG_LEN ||
	    img->mdt_len > img->img_len)
		return -EINVAL;

	buf = dma_alloc_coherent(q->dev, img->img_len, &phys, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	if (copy_from_user(buf, u64_to_user_ptr(img->data), img->img_len)) {
		ret = -EFAULT;
		goto out;
	}

	args[0] = img->mdt_len;
	args[1] = img->img_len;
	args[2] = phys;
	ret = qsee_run(q, QSEE_OWNER_QSEE_OS, QSEE_SVC_APP_MGR, cmd,
		       QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
		       args, 3, r);
out:
	dma_free_coherent(q->dev, img->img_len, buf, phys);
	return ret;
}

static long qsee_load_services(struct qsee *q, void __user *argp)
{
	struct qsee_load_image img;
	struct qsee_resp r;
	int ret;

	if (copy_from_user(&img, argp, sizeof(img)))
		return -EFAULT;

	mutex_lock(&q->lock);
	if (q->cmnlib_loaded) {
		ret = 0;
		goto out;
	}
	ret = qsee_load(q, QSEE_CMD_LOAD_SERVICES, &img, &r);
	if (!ret) {
		q->cmnlib_loaded = true;
		dev_dbg(q->dev, "common library loaded\n");
	} else {
		dev_err(q->dev, "loading the common library failed: %d (result %#x)\n",
			ret, r.result);
	}
out:
	mutex_unlock(&q->lock);
	return ret;
}

static long qsee_load_app(struct qsee_client *c, void __user *argp)
{
	struct qsee *q = c->q;
	struct qsee_load_image img;
	struct qsee_resp r;
	u32 app_id;
	int ret;

	if (c->type != QSEE_CLIENT_NONE)
		return -EBUSY;
	if (copy_from_user(&img, argp, sizeof(img)))
		return -EFAULT;
	img.name[QSEE_APP_NAME_LEN - 1] = '\0';
	if (!img.name[0])
		return -EINVAL;

	mutex_lock(&q->lock);
	ret = qsee_find_app(q, img.name, &app_id);
	if (ret == -ENOENT && img.img_len) {
		ret = qsee_load(q, QSEE_CMD_APP_START, &img, &r);
		if (!ret) {
			struct qsee_app *a = kzalloc(sizeof(*a), GFP_KERNEL);

			app_id = r.data;
			if (a) {
				strscpy(a->name, img.name, sizeof(a->name));
				a->app_id = app_id;
				list_add_tail(&a->node, &q->apps);
			}
			dev_dbg(q->dev, "loaded app %s, id %u\n", img.name,
				app_id);
		} else {
			dev_err(q->dev, "loading app %s failed: %d (result %#x)\n",
				img.name, ret, r.result);
		}
	}
	mutex_unlock(&q->lock);
	if (ret)
		return ret;

	c->type = QSEE_CLIENT_APP;
	c->app_id = app_id;
	strscpy(c->name, img.name, sizeof(c->name));

	img.app_id = app_id;
	if (copy_to_user(argp, &img, sizeof(img)))
		return -EFAULT;
	return 0;
}

static long qsee_app_shutdown(struct qsee_client *c)
{
	struct qsee *q = c->q;
	struct qsee_resp r;
	u64 arg = c->app_id;
	int ret;

	if (c->type != QSEE_CLIENT_APP)
		return -EINVAL;

	mutex_lock(&q->lock);
	ret = qsee_run(q, QSEE_OWNER_QSEE_OS, QSEE_SVC_APP_MGR,
		       QSEE_CMD_APP_SHUTDOWN, QCOM_SCM_ARGS(1), &arg, 1, &r);
	if (!ret) {
		struct qsee_app *a, *tmp;

		list_for_each_entry_safe(a, tmp, &q->apps, node) {
			if (a->app_id == c->app_id) {
				list_del(&a->node);
				kfree(a);
			}
		}
	}
	mutex_unlock(&q->lock);
	if (!ret)
		dev_dbg(q->dev, "app %s (id %u) shut down\n", c->name,
			c->app_id);
	else
		dev_err(q->dev, "shutting app %s (id %u) down failed: %d (result %#x)\n",
			c->name, c->app_id, ret, r.result);
	c->type = QSEE_CLIENT_NONE;
	return ret;
}

static int qsee_alloc_sb(struct qsee_client *c, u32 len)
{
	if (c->sb)
		return -EBUSY;
	if (!len || len > QSEE_MAX_SB_LEN)
		return -EINVAL;

	len = PAGE_ALIGN(len);
	c->sb = dma_alloc_coherent(c->q->dev, len, &c->sb_phys, GFP_KERNEL);
	if (!c->sb)
		return -ENOMEM;
	c->sb_len = len;
	return 0;
}

static const struct dma_buf_ops qsee_ion_buf_ops;

struct qsee_ion_buf {
	struct qsee *q;
	void *virt;
	dma_addr_t phys;
	size_t len;
};

/* The physical address of a buffer from the ION device, or 0. */
static dma_addr_t qsee_ion_fd_phys(int fd, size_t *len)
{
	struct qsee_ion_buf *b;
	struct dma_buf *dbuf;
	dma_addr_t phys = 0;

	dbuf = dma_buf_get(fd);
	if (IS_ERR(dbuf))
		return 0;
	if (dbuf->ops == &qsee_ion_buf_ops) {
		b = dbuf->priv;
		phys = b->phys;
		*len = b->len;
	}
	dma_buf_put(dbuf);
	return phys;
}

static long qsee_send(struct qsee_client *c, void __user *argp)
{
	struct qsee *q = c->q;
	struct qsee_send s;
	struct qsee_resp r;
	u64 args[5];
	unsigned int i;
	int ret;

	if (c->type != QSEE_CLIENT_APP || !c->sb)
		return -EINVAL;
	if (copy_from_user(&s, argp, sizeof(s)))
		return -EFAULT;
	if (!s.req_len || s.nfds > QSEE_SEND_MAX_FDS ||
	    s.req_off > c->sb_len || s.req_len > c->sb_len - s.req_off ||
	    s.rsp_off > c->sb_len || s.rsp_len > c->sb_len - s.rsp_off)
		return -EINVAL;

	for (i = 0; i < s.nfds; i++) {
		dma_addr_t phys;
		size_t len;
		__le32 val;

		if (s.fds[i].offset > s.req_len - sizeof(val))
			return -EINVAL;
		phys = qsee_ion_fd_phys(s.fds[i].fd, &len);
		if (!phys)
			return -EINVAL;
		val = cpu_to_le32(lower_32_bits(phys));
		memcpy(c->sb + s.req_off + s.fds[i].offset, &val, sizeof(val));
	}

	args[0] = c->app_id;
	args[1] = c->sb_phys + s.req_off;
	args[2] = s.req_len;
	args[3] = c->sb_phys + s.rsp_off;
	args[4] = s.rsp_len;

	mutex_lock(&q->lock);
	ret = qsee_run(q, QSEE_OWNER_TZ_APPS, QSEE_SVC_APP_ID_PLACEHOLDER,
		       QSEE_CMD_APP_SEND,
		       QCOM_SCM_ARGS(5, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL,
				     QCOM_SCM_RW, QCOM_SCM_VAL),
		       args, 5, &r);
	mutex_unlock(&q->lock);
	if (ret == -EIO)
		dev_err(q->dev, "%s: command failed, result %#x\n", c->name,
			r.result);
	return ret;
}

static long qsee_listener_register(struct qsee_client *c, void __user *argp)
{
	struct qsee *q = c->q;
	struct qsee_listener l;
	struct qsee_resp r;
	u64 args[3];
	int ret;

	if (c->type != QSEE_CLIENT_NONE)
		return -EBUSY;
	if (copy_from_user(&l, argp, sizeof(l)))
		return -EFAULT;

	spin_lock(&q->listeners_lock);
	ret = qsee_find_listener(q, l.id) ? -EEXIST : 0;
	spin_unlock(&q->listeners_lock);
	if (ret)
		return ret;

	ret = qsee_alloc_sb(c, l.sb_len);
	if (ret)
		return ret;

	c->lid = l.id;
	init_waitqueue_head(&c->rcv_wq);

	args[0] = l.id;
	args[1] = c->sb_phys;
	args[2] = c->sb_len;
	mutex_lock(&q->lock);
	ret = qsee_run(q, QSEE_OWNER_QSEE_OS, QSEE_SVC_LISTENER,
		       QSEE_CMD_LISTENER_REGISTER,
		       QCOM_SCM_ARGS(3, QCOM_SCM_VAL, QCOM_SCM_RW, QCOM_SCM_VAL),
		       args, 3, &r);
	if (!ret) {
		spin_lock(&q->listeners_lock);
		list_add_tail(&c->node, &q->listeners);
		spin_unlock(&q->listeners_lock);
		c->type = QSEE_CLIENT_LISTENER;
		dev_dbg(q->dev, "listener %u registered\n", l.id);
	} else {
		dev_err(q->dev, "registering listener %u failed: %d (result %#x)\n",
			l.id, ret, r.result);
	}
	mutex_unlock(&q->lock);
	return ret;
}

static long qsee_listener_recv(struct qsee_client *c)
{
	if (c->type != QSEE_CLIENT_LISTENER)
		return -EINVAL;
	return wait_event_interruptible(c->rcv_wq, READ_ONCE(c->req_pending) &&
					!READ_ONCE(c->resp_ready));
}

static long qsee_listener_send_resp(struct qsee_client *c)
{
	if (c->type != QSEE_CLIENT_LISTENER || !READ_ONCE(c->req_pending))
		return -EINVAL;
	WRITE_ONCE(c->resp_ready, true);
	wake_up_all(&c->q->resp_wq);
	return 0;
}

static void qsee_listener_release(struct qsee_client *c)
{
	struct qsee *q = c->q;
	struct qsee_resp r;
	u64 arg = c->lid;

	spin_lock(&q->listeners_lock);
	WRITE_ONCE(c->dead, true);
	spin_unlock(&q->listeners_lock);
	wake_up_all(&q->resp_wq);

	/* waits for a transaction that may still be using the listener */
	mutex_lock(&q->lock);
	spin_lock(&q->listeners_lock);
	list_del(&c->node);
	spin_unlock(&q->listeners_lock);
	if (qsee_run(q, QSEE_OWNER_QSEE_OS, QSEE_SVC_LISTENER,
		     QSEE_CMD_LISTENER_DEREGISTER, QCOM_SCM_ARGS(1), &arg, 1, &r))
		dev_warn(q->dev, "deregistering listener %u failed (result %#x)\n",
			 c->lid, r.result);
	mutex_unlock(&q->lock);
}

static int qsee_open(struct inode *inode, struct file *file)
{
	struct qsee *q = container_of(file->private_data, struct qsee, misc);
	struct qsee_client *c;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->q = q;
	INIT_LIST_HEAD(&c->node);
	file->private_data = c;
	return 0;
}

static int qsee_release(struct inode *inode, struct file *file)
{
	struct qsee_client *c = file->private_data;

	if (c->type == QSEE_CLIENT_LISTENER)
		qsee_listener_release(c);
	if (c->sb)
		dma_free_coherent(c->q->dev, c->sb_len, c->sb, c->sb_phys);
	kfree(c);
	return 0;
}

static int qsee_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct qsee_client *c = file->private_data;
	size_t len = vma->vm_end - vma->vm_start;

	if (!c->sb || vma->vm_pgoff || len > c->sb_len)
		return -EINVAL;
	return dma_mmap_coherent(c->q->dev, vma, c->sb, c->sb_phys, len);
}

static long qsee_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct qsee_client *c = file->private_data;
	void __user *argp = (void __user *)arg;
	u32 len;

	switch (cmd) {
	case QSEE_IOC_SET_SB:
		if (get_user(len, (u32 __user *)argp))
			return -EFAULT;
		return qsee_alloc_sb(c, len);
	case QSEE_IOC_LOAD_SERVICES:
		return qsee_load_services(c->q, argp);
	case QSEE_IOC_LOAD_APP:
		return qsee_load_app(c, argp);
	case QSEE_IOC_SEND:
		return qsee_send(c, argp);
	case QSEE_IOC_APP_SHUTDOWN:
		return qsee_app_shutdown(c);
	case QSEE_IOC_LISTENER_REGISTER:
		return qsee_listener_register(c, argp);
	case QSEE_IOC_LISTENER_RECV:
		return qsee_listener_recv(c);
	case QSEE_IOC_LISTENER_SEND_RESP:
		return qsee_listener_send_resp(c);
	}
	return -ENOTTY;
}

static const struct file_operations qsee_fops = {
	.owner = THIS_MODULE,
	.open = qsee_open,
	.release = qsee_release,
	.mmap = qsee_mmap,
	.unlocked_ioctl = qsee_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

/*
 * The legacy (3.x kernel) ION ABI, as much of it as the vendor fingerprint
 * library uses: allocate, export as a file descriptor to mmap, free.
 */
struct qsee_ion_allocation_data {
	__u64 len;
	__u64 align;
	__u32 heap_id_mask;
	__u32 flags;
	__s32 handle;
};

struct qsee_ion_fd_data {
	__s32 handle;
	__s32 fd;
};

struct qsee_ion_handle_data {
	__s32 handle;
};

#define QSEE_ION_IOC_ALLOC	_IOWR('I', 0, struct qsee_ion_allocation_data)
#define QSEE_ION_IOC_FREE	_IOWR('I', 1, struct qsee_ion_handle_data)
#define QSEE_ION_IOC_MAP	_IOWR('I', 2, struct qsee_ion_fd_data)
#define QSEE_ION_IOC_SHARE	_IOWR('I', 4, struct qsee_ion_fd_data)

struct qsee_ion_client {
	struct qsee *q;
	struct mutex lock;
	struct idr handles;
};

static struct sg_table *qsee_ion_map(struct dma_buf_attachment *a,
				     enum dma_data_direction dir)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static void qsee_ion_unmap(struct dma_buf_attachment *a, struct sg_table *sgt,
			   enum dma_data_direction dir)
{
}

static int qsee_ion_buf_mmap(struct dma_buf *dbuf, struct vm_area_struct *vma)
{
	struct qsee_ion_buf *b = dbuf->priv;

	return dma_mmap_coherent(b->q->dev, vma, b->virt, b->phys,
				 vma->vm_end - vma->vm_start);
}

static void qsee_ion_buf_release(struct dma_buf *dbuf)
{
	struct qsee_ion_buf *b = dbuf->priv;

	dma_free_coherent(b->q->dev, b->len, b->virt, b->phys);
	kfree(b);
}

static const struct dma_buf_ops qsee_ion_buf_ops = {
	.map_dma_buf = qsee_ion_map,
	.unmap_dma_buf = qsee_ion_unmap,
	.mmap = qsee_ion_buf_mmap,
	.release = qsee_ion_buf_release,
};

static int qsee_ion_alloc(struct qsee_ion_client *ic, void __user *argp)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct qsee_ion_allocation_data a;
	struct qsee_ion_buf *b;
	struct dma_buf *dbuf;
	int id;

	if (copy_from_user(&a, argp, sizeof(a)))
		return -EFAULT;
	if (!a.len || a.len > QSEE_MAX_IMG_LEN)
		return -EINVAL;

	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	b->q = ic->q;
	b->len = PAGE_ALIGN(a.len);
	b->virt = dma_alloc_coherent(ic->q->dev, b->len, &b->phys, GFP_KERNEL);
	if (!b->virt) {
		kfree(b);
		return -ENOMEM;
	}

	info.ops = &qsee_ion_buf_ops;
	info.size = b->len;
	info.flags = O_RDWR;
	info.priv = b;
	dbuf = dma_buf_export(&info);
	if (IS_ERR(dbuf)) {
		dma_free_coherent(ic->q->dev, b->len, b->virt, b->phys);
		kfree(b);
		return PTR_ERR(dbuf);
	}

	mutex_lock(&ic->lock);
	id = idr_alloc(&ic->handles, dbuf, 1, 0, GFP_KERNEL);
	mutex_unlock(&ic->lock);
	if (id < 0) {
		dma_buf_put(dbuf);
		return id;
	}

	a.handle = id;
	if (copy_to_user(argp, &a, sizeof(a))) {
		mutex_lock(&ic->lock);
		idr_remove(&ic->handles, id);
		mutex_unlock(&ic->lock);
		dma_buf_put(dbuf);
		return -EFAULT;
	}
	return 0;
}

static int qsee_ion_share(struct qsee_ion_client *ic, void __user *argp)
{
	struct qsee_ion_fd_data d;
	struct dma_buf *dbuf;
	int fd;

	if (copy_from_user(&d, argp, sizeof(d)))
		return -EFAULT;

	mutex_lock(&ic->lock);
	dbuf = idr_find(&ic->handles, d.handle);
	if (dbuf)
		get_dma_buf(dbuf);
	mutex_unlock(&ic->lock);
	if (!dbuf)
		return -EINVAL;

	fd = dma_buf_fd(dbuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dbuf);
		return fd;
	}

	d.fd = fd;
	if (copy_to_user(argp, &d, sizeof(d)))
		return -EFAULT;
	return 0;
}

static int qsee_ion_free(struct qsee_ion_client *ic, void __user *argp)
{
	struct qsee_ion_handle_data h;
	struct dma_buf *dbuf;

	if (copy_from_user(&h, argp, sizeof(h)))
		return -EFAULT;

	mutex_lock(&ic->lock);
	dbuf = idr_remove(&ic->handles, h.handle);
	mutex_unlock(&ic->lock);
	if (!dbuf)
		return -EINVAL;
	dma_buf_put(dbuf);
	return 0;
}

static long qsee_ion_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct qsee_ion_client *ic = file->private_data;
	void __user *argp = (void __user *)arg;

	switch (cmd) {
	case QSEE_ION_IOC_ALLOC:
		return qsee_ion_alloc(ic, argp);
	case QSEE_ION_IOC_FREE:
		return qsee_ion_free(ic, argp);
	case QSEE_ION_IOC_MAP:
	case QSEE_ION_IOC_SHARE:
		return qsee_ion_share(ic, argp);
	}
	return -ENOTTY;
}

static int qsee_ion_open(struct inode *inode, struct file *file)
{
	struct qsee *q = container_of(file->private_data, struct qsee, ion);
	struct qsee_ion_client *ic;

	ic = kzalloc(sizeof(*ic), GFP_KERNEL);
	if (!ic)
		return -ENOMEM;
	ic->q = q;
	mutex_init(&ic->lock);
	idr_init(&ic->handles);
	file->private_data = ic;
	return 0;
}

static int qsee_ion_release(struct inode *inode, struct file *file)
{
	struct qsee_ion_client *ic = file->private_data;
	struct dma_buf *dbuf;
	int id;

	idr_for_each_entry(&ic->handles, dbuf, id)
		dma_buf_put(dbuf);
	idr_destroy(&ic->handles);
	kfree(ic);
	return 0;
}

static const struct file_operations qsee_ion_fops = {
	.owner = THIS_MODULE,
	.open = qsee_ion_open,
	.release = qsee_ion_release,
	.unlocked_ioctl = qsee_ion_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int qsee_notify_app_region(struct qsee *q)
{
	struct device_node *np;
	struct reserved_mem *rmem;
	struct qsee_resp r;
	u64 args[2];
	int ret;

	np = of_parse_phandle(q->dev->of_node, "qcom,app-region", 0);
	if (!np)
		return dev_err_probe(q->dev, -EINVAL, "no app region\n");
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return dev_err_probe(q->dev, -EINVAL, "app region not reserved\n");

	args[0] = rmem->base;
	args[1] = rmem->size;
	mutex_lock(&q->lock);
	ret = qsee_run(q, QSEE_OWNER_QSEE_OS, QSEE_SVC_APP_MGR,
		       QSEE_CMD_APP_REGION_NOTIFY,
		       QCOM_SCM_ARGS(2, QCOM_SCM_RW, QCOM_SCM_VAL),
		       args, 2, &r);
	mutex_unlock(&q->lock);

	/* the TZ takes the region once per boot and refuses it after that */
	if (ret)
		dev_warn(q->dev, "app region not taken (%d, result %#x), already set?\n",
			 ret, r.result);
	else
		dev_dbg(q->dev, "app region %pa, %pa bytes\n", &rmem->base,
			&rmem->size);
	return 0;
}

static int qsee_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qsee *q;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	q = devm_kzalloc(dev, sizeof(*q), GFP_KERNEL);
	if (!q)
		return -ENOMEM;
	q->dev = dev;
	mutex_init(&q->lock);
	spin_lock_init(&q->listeners_lock);
	INIT_LIST_HEAD(&q->listeners);
	INIT_LIST_HEAD(&q->apps);
	init_waitqueue_head(&q->resp_wq);
	platform_set_drvdata(pdev, q);

	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "no shared memory pool\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_rmem;

	ret = qsee_notify_app_region(q);
	if (ret)
		goto err_rmem;

	q->misc.minor = MISC_DYNAMIC_MINOR;
	q->misc.name = "qseecom";
	q->misc.fops = &qsee_fops;
	ret = misc_register(&q->misc);
	if (ret)
		goto err_rmem;

	q->ion.minor = MISC_DYNAMIC_MINOR;
	q->ion.name = "qsee_ion";
	q->ion.fops = &qsee_ion_fops;
	ret = misc_register(&q->ion);
	if (ret)
		goto err_misc;

	return 0;

err_misc:
	misc_deregister(&q->misc);
err_rmem:
	of_reserved_mem_device_release(dev);
	return ret;
}

static void qsee_remove(struct platform_device *pdev)
{
	struct qsee *q = platform_get_drvdata(pdev);
	struct qsee_app *a, *tmp;

	list_for_each_entry_safe(a, tmp, &q->apps, node)
		kfree(a);

	misc_deregister(&q->ion);
	misc_deregister(&q->misc);
	of_reserved_mem_device_release(&pdev->dev);
}

static const struct of_device_id qsee_of_match[] = {
	{ .compatible = "qcom,msm8994-qseecom" },
	{ }
};
MODULE_DEVICE_TABLE(of, qsee_of_match);

static struct platform_driver qsee_driver = {
	.probe = qsee_probe,
	.remove = qsee_remove,
	.driver = {
		.name = "qcom-qsee-legacy",
		.of_match_table = qsee_of_match,
	},
};
module_platform_driver(qsee_driver);

MODULE_DESCRIPTION("QSEE 1.x trusted app loader and client interface");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
