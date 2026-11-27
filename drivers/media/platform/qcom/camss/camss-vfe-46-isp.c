// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-46-isp.c
 *
 * Qualcomm MSM8994 VFE 4.6 ISP parameters node
 *
 * The PIX line's image processing blocks are programmed by userspace with
 * records (register runs, masked writes, DMI table uploads) queued on a
 * META_OUTPUT video node. Records queued before streaming form the initial
 * state, applied when the PIX line starts; records queued while streaming
 * are applied from process context as they arrive and latched by a PIX
 * register update at the next frame boundary.
 */

#include <linux/io.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/qcom-camss-vfe46.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-vmalloc.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-46-isp.h"

#define VFE_0_CGC_OVERRIDE(n)		(0x02c + 4 * (n))
#define VFE_0_CGC_OVERRIDE_BLOCK_GROUPS	4
#define VFE_0_MODULE_LENS_EN		0x040
#define VFE_0_MODULE_COLOR_EN		0x048
#define VFE_0_MODULE_ZOOM_EN		0x04c
/*
 * Three enables per output path k (0 encoder, 1 viewfinder, 2 video): colour
 * transform 3k, scaler 3k + 1, crop 3k + 2; bit 9 realign buffer. Scalers,
 * crops and the realign buffer size the outputs: owned by camss.
 */
#define VFE_0_MODULE_ZOOM_EN_KERNEL	(BIT(1) | BIT(2) | BIT(4) | BIT(5) | \
					 BIT(7) | BIT(8) | BIT(9))
#define VFE_0_STATS_CFG			0x9b8
/* BF_SCALE enable: owned by the statistics engine setup */
#define VFE_0_STATS_CFG_KERNEL		BIT(5)
#define VFE_0_DMI_CFG			0xac4
#define VFE_0_DMI_CFG_DEFAULT		0x100
#define VFE_0_DMI_ADDR			0xac8
#define VFE_0_DMI_DATA_HI		0xacc
#define VFE_0_DMI_DATA_LO		0xad0

struct vfe46_isp {
	struct vfe_device *vfe;
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex vlock;		/* video node ioctls */
	struct mutex hw_lock;		/* register and DMI programming */
	spinlock_t qlock;		/* pending list, active flag */
	struct list_head pending;
	struct work_struct work;
	bool active;
};

struct vfe46_isp_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

/*
 * Register windows userspace may program. Everything that sizes or routes
 * the output (scalers, crops, clamps, write masters, CAMIF) and the stats
 * engine enables stay with the kernel.
 */
static const struct {
	u32 start, end;		/* [start, end) */
} vfe46_isp_windows[] = {
	{ 0x040, 0x044 },	/* MODULE_LENS_EN */
	{ 0x048, 0x04c },	/* MODULE_COLOR_EN */
	{ 0x400, 0x824 },	/* ISP blocks up to the encoder colour transform */
	{ 0x894, 0x8b4 },	/* viewfinder colour transform */
	{ 0x924, 0x944 },	/* video colour transform */
	{ 0x9bc, 0xac4 },	/* statistics region configuration */
};

static bool vfe46_isp_window_ok(u32 off, u32 count)
{
	u32 end = off + count * 4;
	unsigned int i;

	if (off & 3 || !count || end < off)
		return false;

	for (i = 0; i < ARRAY_SIZE(vfe46_isp_windows); i++)
		if (off >= vfe46_isp_windows[i].start &&
		    end <= vfe46_isp_windows[i].end)
			return true;

	return false;
}

static bool vfe46_isp_mask_ok(u32 off, u32 mask)
{
	if (off == VFE_0_MODULE_ZOOM_EN)
		return !(mask & VFE_0_MODULE_ZOOM_EN_KERNEL);
	if (off == VFE_0_STATS_CFG)
		return !(mask & VFE_0_STATS_CFG_KERNEL);
	return vfe46_isp_window_ok(off, 1);
}

/* Check a record stream without touching the hardware */
static int vfe46_isp_validate(const u8 *buf, size_t len)
{
	size_t pos = 0;

	while (pos < len) {
		const struct camss_vfe46_record *r = (const void *)(buf + pos);
		u32 count;

		if (len - pos < sizeof(*r))
			return -EINVAL;
		count = r->count;
		if (count > (len - pos - sizeof(*r)) / 4)
			return -EINVAL;

		switch (r->type) {
		case CAMSS_VFE46_REC_WRITE:
			if (!vfe46_isp_window_ok(r->off, count))
				return -EINVAL;
			break;
		case CAMSS_VFE46_REC_MASK:
			if (count != 2 || !vfe46_isp_mask_ok(r->off, r->data[0]))
				return -EINVAL;
			break;
		case CAMSS_VFE46_REC_DMI32:
		case CAMSS_VFE46_REC_DMI64:
			if ((r->off & ~0xffu) != VFE_0_DMI_CFG_DEFAULT ||
			    !(r->off & 0xff) ||
			    (r->type == CAMSS_VFE46_REC_DMI64 && count & 1))
				return -EINVAL;
			break;
		default:
			return -EINVAL;
		}
		pos += sizeof(*r) + count * 4;
	}

	return 0;
}

/* Program a validated record stream. Called with hw_lock held. */
static void vfe46_isp_apply(struct vfe_device *vfe, const u8 *buf, size_t len)
{
	u32 cgc[VFE_0_CGC_OVERRIDE_BLOCK_GROUPS];
	size_t pos = 0;
	int g;

	/* Block memories only take writes with the block clocks on */
	for (g = 0; g < VFE_0_CGC_OVERRIDE_BLOCK_GROUPS; g++) {
		cgc[g] = readl_relaxed(vfe->base + VFE_0_CGC_OVERRIDE(g));
		writel_relaxed(0xffffffff, vfe->base + VFE_0_CGC_OVERRIDE(g));
	}
	wmb();

	while (pos < len) {
		const struct camss_vfe46_record *r = (const void *)(buf + pos);
		u32 i, v;

		switch (r->type) {
		case CAMSS_VFE46_REC_WRITE:
			for (i = 0; i < r->count; i++)
				writel_relaxed(r->data[i], vfe->base + r->off + 4 * i);
			break;
		case CAMSS_VFE46_REC_MASK:
			v = readl_relaxed(vfe->base + r->off);
			v = (v & ~r->data[0]) | (r->data[1] & r->data[0]);
			writel_relaxed(v, vfe->base + r->off);
			break;
		case CAMSS_VFE46_REC_DMI32:
		case CAMSS_VFE46_REC_DMI64:
			writel_relaxed(r->off, vfe->base + VFE_0_DMI_CFG);
			writel_relaxed(0, vfe->base + VFE_0_DMI_ADDR);
			wmb();
			for (i = 0; i < r->count; i++) {
				if (r->type == CAMSS_VFE46_REC_DMI64) {
					writel_relaxed(r->data[i + 1],
						       vfe->base + VFE_0_DMI_DATA_HI);
					writel_relaxed(r->data[i],
						       vfe->base + VFE_0_DMI_DATA_LO);
					i++;
				} else {
					writel_relaxed(r->data[i],
						       vfe->base + VFE_0_DMI_DATA_LO);
				}
			}
			wmb();
			writel_relaxed(VFE_0_DMI_CFG_DEFAULT, vfe->base + VFE_0_DMI_CFG);
			writel_relaxed(0, vfe->base + VFE_0_DMI_ADDR);
			break;
		}
		pos += sizeof(*r) + r->count * 4;
	}

	wmb();
	for (g = 0; g < VFE_0_CGC_OVERRIDE_BLOCK_GROUPS; g++)
		writel_relaxed(cgc[g], vfe->base + VFE_0_CGC_OVERRIDE(g));
}

static struct vfe46_isp_buffer *vfe46_isp_next(struct vfe46_isp *isp, bool need_active)
{
	struct vfe46_isp_buffer *buf = NULL;
	unsigned long flags;

	spin_lock_irqsave(&isp->qlock, flags);
	if ((!need_active || isp->active) && !list_empty(&isp->pending)) {
		buf = list_first_entry(&isp->pending, struct vfe46_isp_buffer, list);
		list_del(&buf->list);
	}
	spin_unlock_irqrestore(&isp->qlock, flags);
	return buf;
}

static void vfe46_isp_consume(struct vfe46_isp *isp, struct vfe46_isp_buffer *buf)
{
	const struct camss_vfe46_params *p = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);

	vfe46_isp_apply(isp->vfe, p->data, p->data_size);
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

static void vfe46_isp_work(struct work_struct *work)
{
	struct vfe46_isp *isp = container_of(work, struct vfe46_isp, work);
	struct vfe_device *vfe = isp->vfe;
	struct vfe46_isp_buffer *buf;
	unsigned long flags;
	bool applied = false;

	mutex_lock(&isp->hw_lock);
	while ((buf = vfe46_isp_next(isp, true))) {
		vfe46_isp_consume(isp, buf);
		applied = true;
	}
	if (applied && isp->active) {
		/* Latch the new state at the next frame boundary */
		spin_lock_irqsave(&vfe->output_lock, flags);
		vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
		spin_unlock_irqrestore(&vfe->output_lock, flags);
	}
	mutex_unlock(&isp->hw_lock);
}

/* PIX line starting with Bayer input: apply the initial state */
void vfe46_isp_start(struct vfe_device *vfe)
{
	struct vfe46_isp *isp = vfe->isp;
	struct vfe46_isp_buffer *buf;
	unsigned long flags;

	if (!isp)
		return;

	mutex_lock(&isp->hw_lock);
	while ((buf = vfe46_isp_next(isp, false)))
		vfe46_isp_consume(isp, buf);
	spin_lock_irqsave(&isp->qlock, flags);
	isp->active = true;
	spin_unlock_irqrestore(&isp->qlock, flags);
	mutex_unlock(&isp->hw_lock);
}

void vfe46_isp_stop(struct vfe_device *vfe)
{
	struct vfe46_isp *isp = vfe->isp;
	unsigned long flags;

	if (!isp)
		return;

	spin_lock_irqsave(&isp->qlock, flags);
	isp->active = false;
	spin_unlock_irqrestore(&isp->qlock, flags);
	cancel_work_sync(&isp->work);
}

/* vb2 */

static int vfe46_isp_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				 unsigned int *nplanes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	if (*nplanes)
		return sizes[0] < CAMSS_VFE46_PARAMS_MAX_SIZE ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = CAMSS_VFE46_PARAMS_MAX_SIZE;
	return 0;
}

static int vfe46_isp_buf_prepare(struct vb2_buffer *vb)
{
	const struct camss_vfe46_params *p = vb2_plane_vaddr(vb, 0);
	size_t used = vb2_get_plane_payload(vb, 0);

	if (used < sizeof(*p) || p->version != CAMSS_VFE46_PARAMS_VERSION ||
	    p->data_size > used - sizeof(*p))
		return -EINVAL;

	return vfe46_isp_validate(p->data, p->data_size);
}

static void vfe46_isp_buf_queue(struct vb2_buffer *vb)
{
	struct vfe46_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe46_isp_buffer *buf = container_of(vbuf, struct vfe46_isp_buffer, vb);
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&isp->qlock, flags);
	list_add_tail(&buf->list, &isp->pending);
	active = isp->active;
	spin_unlock_irqrestore(&isp->qlock, flags);

	if (active)
		queue_work(system_highpri_wq, &isp->work);
}

static void vfe46_isp_stop_streaming(struct vb2_queue *q)
{
	struct vfe46_isp *isp = vb2_get_drv_priv(q);
	struct vfe46_isp_buffer *buf;

	cancel_work_sync(&isp->work);
	while ((buf = vfe46_isp_next(isp, false)))
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops vfe46_isp_vb2_ops = {
	.queue_setup = vfe46_isp_queue_setup,
	.buf_prepare = vfe46_isp_buf_prepare,
	.buf_queue = vfe46_isp_buf_queue,
	.stop_streaming = vfe46_isp_stop_streaming,
};

/* V4L2 */

static int vfe46_isp_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm VFE 4.6 ISP params", sizeof(cap->card));
	return 0;
}

static int vfe46_isp_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_QCOM_VFE46_PARAMS;
	return 0;
}

static int vfe46_isp_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_VFE46_PARAMS;
	f->fmt.meta.buffersize = CAMSS_VFE46_PARAMS_MAX_SIZE;
	return 0;
}

static const struct v4l2_ioctl_ops vfe46_isp_ioctl_ops = {
	.vidioc_querycap = vfe46_isp_querycap,
	.vidioc_enum_fmt_meta_out = vfe46_isp_enum_fmt,
	.vidioc_g_fmt_meta_out = vfe46_isp_g_fmt,
	.vidioc_s_fmt_meta_out = vfe46_isp_g_fmt,
	.vidioc_try_fmt_meta_out = vfe46_isp_g_fmt,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations vfe46_isp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = video_ioctl2,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

int vfe46_isp_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev)
{
	struct device *dev = vfe->camss->dev;
	struct vfe46_isp *isp;
	struct video_device *vdev;
	struct vb2_queue *q;
	int ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->vfe = vfe;
	mutex_init(&isp->vlock);
	mutex_init(&isp->hw_lock);
	spin_lock_init(&isp->qlock);
	INIT_LIST_HEAD(&isp->pending);
	INIT_WORK(&isp->work, vfe46_isp_work);

	q = &isp->queue;
	q->type = V4L2_BUF_TYPE_META_OUTPUT;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = isp;
	q->buf_struct_size = sizeof(struct vfe46_isp_buffer);
	q->ops = &vfe46_isp_vb2_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &isp->vlock;
	q->dev = dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	vdev = &isp->vdev;
	snprintf(vdev->name, sizeof(vdev->name), "msm_vfe%d_isp_params", vfe->id);
	vdev->fops = &vfe46_isp_fops;
	vdev->ioctl_ops = &vfe46_isp_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = v4l2_dev;
	vdev->lock = &isp->vlock;
	vdev->queue = q;
	vdev->vfl_dir = VFL_DIR_TX;
	vdev->device_caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, isp);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	vfe->isp = isp;
	return 0;
}

void vfe46_isp_unregister(struct vfe_device *vfe)
{
	struct vfe46_isp *isp = vfe->isp;

	if (!isp)
		return;

	vfe46_isp_stop(vfe);
	video_unregister_device(&isp->vdev);
	vfe->isp = NULL;
}
