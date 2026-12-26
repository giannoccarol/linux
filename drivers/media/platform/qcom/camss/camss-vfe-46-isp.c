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
 *
 * The statistics engines write through their own write masters into the
 * buffers of a META_CAPTURE node, one buffer per frame holding every
 * enabled type at a fixed offset.
 */

#include <linux/io.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <linux/qcom-camss-vfe46.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-sg.h>
#include <media/videobuf2-vmalloc.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>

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

#define VFE_0_IRQ_MASK_0		0x05c
#define VFE_0_IRQ_MASK_0_STATS(t)	BIT(15 + (t))
#define VFE_0_MODULE_STATS_EN		0x044
#define VFE_0_BUS_PING_PONG_STATUS	0x2a8

#define VFE46_UB_STATS_SIZE		16	/* words per statistics type */
#define VFE46_STATS_BURST_LEN		3

/* Statistics types the IPA uses: AE/AWB grid, AF, Bayer histogram */
#define VFE46_STATS_ENABLED	(BIT(CAMSS_VFE46_STATS_BG) | \
				 BIT(CAMSS_VFE46_STATS_BF) | \
				 BIT(CAMSS_VFE46_STATS_BHIST))

/* Per type, hardware order: write master base, ping-pong status bit, enable bit */
static const struct {
	u16 base;
	u8 pp_bit;
	s8 en_bit;
	u32 offset, size;	/* in the statistics buffer */
} vfe46_stats_hw[CAMSS_VFE46_STATS_NUM] = {
	[CAMSS_VFE46_STATS_BF_SCALE]	= { 0x1e4, 11, -1, 0x0af000, 0x5000 },
	[CAMSS_VFE46_STATS_HDR_BE]	= { 0x19c,  8,  0, 0x0b4000, 0xa9000 },
	[CAMSS_VFE46_STATS_BG]		= { 0x1f0, 12,  3, 0x001000, 0xa9000 },
	[CAMSS_VFE46_STATS_BF]		= { 0x1cc, 10,  2, 0x0aa000, 0x5000 },
	[CAMSS_VFE46_STATS_HDR_BHIST]	= { 0x1b4,  9,  1, 0x15d000, 0x1000 },
	[CAMSS_VFE46_STATS_RS]		= { 0x220, 14,  5, 0x172000, 0x8000 },
	[CAMSS_VFE46_STATS_CS]		= { 0x238, 15,  6, 0x17a000, 0x4000 },
	[CAMSS_VFE46_STATS_IHIST]	= { 0x250, 16,  7, 0x16e000, 0x4000 },
	[CAMSS_VFE46_STATS_BHIST]	= { 0x208, 13,  4, 0x15e000, 0x10000 },
};
#define VFE46_STATS_BUF_SIZE		0x17e000

struct vfe46_isp_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;	/* statistics buffers */
	u32 output, image;	/* parameters: the image they are for, 0 = none */
};

struct vfe46_stats {
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex vlock;
	spinlock_t lock;		/* everything below */
	struct list_head pending;
	struct vfe46_isp_buffer *slot[2];	/* ping, pong; NULL = scratch */
	u32 done[2];			/* types finished per slot */
	bool streaming;
	bool hw_on;
	u32 sequence;
	void *scratch;
	dma_addr_t scratch_addr;
};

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
	u32 started[CAMSS_VFE46_OUTPUT_NUM];	/* images, as of the last SOF */
	struct vfe46_stats stats;
};

static const enum vfe_line_id vfe46_isp_lines[CAMSS_VFE46_OUTPUT_NUM] = {
	[CAMSS_VFE46_OUTPUT_ENC] = VFE_LINE_PIX,
	[CAMSS_VFE46_OUTPUT_VIEW] = VFE_LINE_PIX_VIEW,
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

/* Check a record stream without touching the hardware, and find its image */
static int vfe46_isp_validate(struct vfe46_isp_buffer *isp_buf, const u8 *buf, size_t len)
{
	size_t pos = 0;

	isp_buf->image = 0;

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
		case CAMSS_VFE46_REC_IMAGE:
			if (count != 2 || r->data[0] >= CAMSS_VFE46_OUTPUT_NUM)
				return -EINVAL;
			isp_buf->output = r->data[0];
			isp_buf->image = r->data[1];
			break;
		case CAMSS_VFE46_REC_ZOOM:
			if (count != 5 || r->data[0] >= CAMSS_VFE46_OUTPUT_NUM ||
			    (r->data[1] | r->data[2] | r->data[3] | r->data[4]) > U16_MAX)
				return -EINVAL;
			break;
		default:
			return -EINVAL;
		}
		pos += sizeof(*r) + count * 4;
	}

	return 0;
}

static void vfe46_isp_zoom(struct vfe_device *vfe, const u32 *data)
{
	enum vfe_line_id id = vfe46_isp_lines[data[0]];

	if (id < vfe->res->line_num &&
	    !vfe_zoom(&vfe->line[id], data[1], data[2], data[3], data[4]))
		return;

	dev_warn_ratelimited(vfe->camss->dev,
			     "VFE%u output %u can't zoom to %ux%u from %u,%u\n",
			     vfe->id, data[0], data[1], data[2], data[3], data[4]);
}

/* Program a validated record stream. Called with hw_lock held. */
static void vfe46_isp_apply(struct vfe_device *vfe, const u8 *buf, size_t len)
{
	u32 cgc[VFE_0_CGC_OVERRIDE_BLOCK_GROUPS];
	unsigned long flags;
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
			/* Outputs that start or stop change other bits of some */
			spin_lock_irqsave(&vfe->output_lock, flags);
			v = readl_relaxed(vfe->base + r->off);
			v = (v & ~r->data[0]) | (r->data[1] & r->data[0]);
			writel_relaxed(v, vfe->base + r->off);
			spin_unlock_irqrestore(&vfe->output_lock, flags);
			break;
		case CAMSS_VFE46_REC_ZOOM:
			vfe46_isp_zoom(vfe, r->data);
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

/*
 * The next parameters, if it is their turn: the frame that is running takes
 * the image before the one they are for.
 */
static struct vfe46_isp_buffer *vfe46_isp_next(struct vfe46_isp *isp)
{
	struct vfe46_isp_buffer *buf;
	unsigned long flags;

	spin_lock_irqsave(&isp->qlock, flags);
	buf = list_first_entry_or_null(&isp->pending, struct vfe46_isp_buffer, list);
	if (buf && buf->image && buf->image - 1 > isp->started[buf->output])
		buf = NULL;
	if (buf)
		list_del(&buf->list);
	spin_unlock_irqrestore(&isp->qlock, flags);
	return buf;
}

static void vfe46_isp_consume(struct vfe46_isp *isp, struct vfe46_isp_buffer *buf)
{
	const struct camss_vfe46_params *p = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);

	vfe46_isp_apply(isp->vfe, p->data, p->data_size);
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

/* Latch the programmed state at the next frame boundary */
static void vfe46_isp_latch(struct vfe_device *vfe)
{
	unsigned long flags;

	spin_lock_irqsave(&vfe->output_lock, flags);
	vfe->res->hw_ops->reg_update(vfe, VFE_LINE_PIX);
	spin_unlock_irqrestore(&vfe->output_lock, flags);
}

static void vfe46_isp_work(struct work_struct *work)
{
	struct vfe46_isp *isp = container_of(work, struct vfe46_isp, work);
	struct vfe_device *vfe = isp->vfe;
	struct vfe46_isp_buffer *buf;
	bool applied = false;

	mutex_lock(&isp->hw_lock);
	while (READ_ONCE(isp->active) && (buf = vfe46_isp_next(isp))) {
		vfe46_isp_consume(isp, buf);
		applied = true;
	}
	if (applied && isp->active)
		vfe46_isp_latch(vfe);
	mutex_unlock(&isp->hw_lock);
}

static void vfe46_stats_frame_start(struct vfe46_isp *isp);

/*
 * A frame has started, and the interrupt has been handled up to the images of
 * the one before: count the images each output has got to with this one, and
 * apply the parameters of the next.
 */
void vfe46_isp_frame_start(struct vfe_device *vfe)
{
	struct vfe46_isp *isp = vfe->isp;
	u32 started[CAMSS_VFE46_OUTPUT_NUM] = {};
	unsigned int i;
	bool pending;

	if (!isp)
		return;

	vfe46_stats_frame_start(isp);

	spin_lock(&vfe->output_lock);
	for (i = 0; i < CAMSS_VFE46_OUTPUT_NUM; i++) {
		struct vfe_output *output;
		unsigned int slot;

		if (vfe46_isp_lines[i] >= vfe->res->line_num)
			continue;

		output = &vfe->line[vfe46_isp_lines[i]].output;
		if (output->state <= VFE_OUTPUT_RESERVED)
			continue;

		/*
		 * One that waits for a buffer keeps its count: the parameters
		 * of its last image may still be in line, behind those of the
		 * images another output had queued before.
		 */
		slot = vfe->ops_gen1->wm_get_ping_pong_status(vfe, output->wm_idx[0]);
		started[i] = output->sequence + !!output->buf[slot];
	}
	spin_unlock(&vfe->output_lock);

	spin_lock(&isp->qlock);
	memcpy(isp->started, started, sizeof(started));
	pending = isp->active && !list_empty(&isp->pending);
	spin_unlock(&isp->qlock);

	if (pending)
		queue_work(system_highpri_wq, &isp->work);
}

/* Statistics */

static struct vfe46_isp_buffer *vfe46_stats_take(struct vfe46_stats *st)
{
	struct vfe46_isp_buffer *buf = NULL;

	if (!list_empty(&st->pending)) {
		buf = list_first_entry(&st->pending, struct vfe46_isp_buffer, list);
		list_del(&buf->list);
	}
	return buf;
}

/* Point every enabled type's write master slot at a buffer (stats lock held) */
static void vfe46_stats_program_slot(struct vfe46_isp *isp, unsigned int slot)
{
	struct vfe46_stats *st = &isp->stats;
	dma_addr_t base = st->slot[slot] ? st->slot[slot]->addr : st->scratch_addr;
	unsigned long types = VFE46_STATS_ENABLED;
	unsigned int t;

	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM)
		writel_relaxed(base + vfe46_stats_hw[t].offset,
			       isp->vfe->base + vfe46_stats_hw[t].base + 4 * slot);
}

static void vfe46_stats_hw_start(struct vfe46_isp *isp)
{
	struct vfe_device *vfe = isp->vfe;
	struct vfe46_stats *st = &isp->stats;
	u32 ub = vfe->id ? 1536 : 2048;
	unsigned long types = VFE46_STATS_ENABLED;
	unsigned long flags;
	u32 en = 0, irq = 0;
	unsigned int t;

	spin_lock_irqsave(&st->lock, flags);
	if (!st->streaming || st->hw_on) {
		spin_unlock_irqrestore(&st->lock, flags);
		return;
	}

	/* The statistics take the top of the unified buffer, 16 words each */
	for (t = 0; t < CAMSS_VFE46_STATS_NUM; t++) {
		ub -= VFE46_UB_STATS_SIZE;
		writel_relaxed(VFE46_STATS_BURST_LEN << 30 | ub << 16 |
			       (VFE46_UB_STATS_SIZE - 1),
			       vfe->base + vfe46_stats_hw[t].base +
			       (t == CAMSS_VFE46_STATS_BF_SCALE ? 0x8 : 0xc));
	}

	st->slot[0] = vfe46_stats_take(st);
	st->slot[1] = vfe46_stats_take(st);
	st->done[0] = st->done[1] = 0;
	st->sequence = 0;

	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM) {
		u32 b = vfe46_stats_hw[t].base;

		writel_relaxed(0, vfe->base + b + 0x8);		/* every frame */
		writel_relaxed(1, vfe->base + b + 0x10);	/* frame drop pattern */
		writel_relaxed(0xffffffff, vfe->base + b + 0x14); /* irq subsample */
		en |= BIT(vfe46_stats_hw[t].en_bit);
		irq |= VFE_0_IRQ_MASK_0_STATS(t);
	}
	vfe46_stats_program_slot(isp, 0);
	vfe46_stats_program_slot(isp, 1);

	writel_relaxed(readl_relaxed(vfe->base + VFE_0_MODULE_STATS_EN) | en,
		       vfe->base + VFE_0_MODULE_STATS_EN);
	spin_lock(&vfe->output_lock);
	writel_relaxed(readl_relaxed(vfe->base + VFE_0_IRQ_MASK_0) | irq,
		       vfe->base + VFE_0_IRQ_MASK_0);
	spin_unlock(&vfe->output_lock);
	st->hw_on = true;
	spin_unlock_irqrestore(&st->lock, flags);
}

static void vfe46_stats_hw_stop(struct vfe46_isp *isp)
{
	struct vfe_device *vfe = isp->vfe;
	struct vfe46_stats *st = &isp->stats;
	unsigned long types = VFE46_STATS_ENABLED;
	unsigned long flags;
	u32 en = 0, irq = 0;
	unsigned int t, i;

	spin_lock_irqsave(&st->lock, flags);
	if (!st->hw_on) {
		spin_unlock_irqrestore(&st->lock, flags);
		return;
	}
	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM) {
		en |= BIT(vfe46_stats_hw[t].en_bit);
		irq |= VFE_0_IRQ_MASK_0_STATS(t);
	}
	spin_lock(&vfe->output_lock);
	writel_relaxed(readl_relaxed(vfe->base + VFE_0_IRQ_MASK_0) & ~irq,
		       vfe->base + VFE_0_IRQ_MASK_0);
	spin_unlock(&vfe->output_lock);
	writel_relaxed(readl_relaxed(vfe->base + VFE_0_MODULE_STATS_EN) & ~en,
		       vfe->base + VFE_0_MODULE_STATS_EN);
	for (i = 0; i < 2; i++) {
		if (st->slot[i])
			list_add(&st->slot[i]->list, &st->pending);
		st->slot[i] = NULL;
	}
	/* Anything still in flight lands in the scratch buffer */
	vfe46_stats_program_slot(isp, 0);
	vfe46_stats_program_slot(isp, 1);
	st->hw_on = false;
	spin_unlock_irqrestore(&st->lock, flags);
}

/*
 * A frame that was cut short leaves some types of its slot finished. The
 * engines fill it again from here on: forget those, or the frame would count
 * as complete before all of its types are.
 */
static void vfe46_stats_frame_start(struct vfe46_isp *isp)
{
	struct vfe46_stats *st = &isp->stats;
	unsigned long types = VFE46_STATS_ENABLED;
	unsigned int t;
	u32 pp;

	spin_lock(&st->lock);
	if (st->hw_on) {
		pp = readl_relaxed(isp->vfe->base + VFE_0_BUS_PING_PONG_STATUS);
		for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM)
			st->done[(pp >> vfe46_stats_hw[t].pp_bit) & 1] &= ~BIT(t);
	}
	spin_unlock(&st->lock);
}

void vfe46_isp_stats_irq(struct vfe_device *vfe, u32 status0)
{
	struct vfe46_isp *isp = vfe->isp;
	struct vfe46_stats *st;
	unsigned long types = (status0 >> 15) & VFE46_STATS_ENABLED;
	u32 pp, frame;
	unsigned int t;

	if (!isp || !types)
		return;
	st = &isp->stats;

	spin_lock(&st->lock);
	if (!st->hw_on)
		goto out;

	/*
	 * The engines finish a frame before the next one starts, but when
	 * the IRQ is late that next start (SOF) is handled first, in the
	 * same interrupt: the frame is then the one before the last started.
	 */
	frame = vfe->line[VFE_LINE_PIX].frame_sequence - 1;
	if ((status0 & BIT(0)) && frame)
		frame--;

	pp = readl_relaxed(vfe->base + VFE_0_BUS_PING_PONG_STATUS);
	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM) {
		/* The slot the engine just finished is the one not active now */
		unsigned int slot = ~(pp >> vfe46_stats_hw[t].pp_bit) & 1;

		st->done[slot] |= BIT(t);
		if (st->done[slot] != VFE46_STATS_ENABLED)
			continue;

		if (st->slot[slot]) {
			struct vfe46_isp_buffer *buf = st->slot[slot];
			struct camss_vfe46_stats *hdr = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
			unsigned int i;

			hdr->version = CAMSS_VFE46_STATS_VERSION;
			hdr->frame_sequence = frame;
			hdr->valid = VFE46_STATS_ENABLED;
			for (i = 0; i < CAMSS_VFE46_STATS_NUM; i++) {
				hdr->offset[i] = vfe46_stats_hw[i].offset;
				hdr->size[i] = vfe46_stats_hw[i].size;
			}
			buf->vb.sequence = st->sequence;
			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			/* The header went through the CPU cache; dqbuf invalidates it */
			dma_sync_single_for_device(vfe->camss->dev, buf->addr,
						   sizeof(*hdr), DMA_TO_DEVICE);
			vb2_set_plane_payload(&buf->vb.vb2_buf, 0, VFE46_STATS_BUF_SIZE);
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		}
		st->sequence++;
		st->done[slot] = 0;
		st->slot[slot] = vfe46_stats_take(st);
		vfe46_stats_program_slot(isp, slot);
	}
out:
	spin_unlock(&st->lock);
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
	spin_lock_irqsave(&isp->qlock, flags);
	memset(isp->started, 0, sizeof(isp->started));
	spin_unlock_irqrestore(&isp->qlock, flags);
	while ((buf = vfe46_isp_next(isp)))
		vfe46_isp_consume(isp, buf);
	spin_lock_irqsave(&isp->qlock, flags);
	isp->active = true;
	spin_unlock_irqrestore(&isp->qlock, flags);
	vfe46_stats_hw_start(isp);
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
	vfe46_stats_hw_stop(isp);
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
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe46_isp_buffer *buf = container_of(vbuf, struct vfe46_isp_buffer, vb);
	const struct camss_vfe46_params *p = vb2_plane_vaddr(vb, 0);
	size_t used = vb2_get_plane_payload(vb, 0);

	if (used < sizeof(*p) || p->version != CAMSS_VFE46_PARAMS_VERSION ||
	    p->data_size > used - sizeof(*p))
		return -EINVAL;

	return vfe46_isp_validate(buf, p->data, p->data_size);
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
	struct vfe46_isp_buffer *buf, *next;
	unsigned long flags;
	LIST_HEAD(pending);

	spin_lock_irqsave(&isp->qlock, flags);
	list_splice_init(&isp->pending, &pending);
	spin_unlock_irqrestore(&isp->qlock, flags);
	cancel_work_sync(&isp->work);

	list_for_each_entry_safe(buf, next, &pending, list)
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

static int vfe46_stats_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
				   unsigned int *nplanes, unsigned int sizes[],
				   struct device *alloc_devs[])
{
	if (*nplanes)
		return sizes[0] < VFE46_STATS_BUF_SIZE ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = VFE46_STATS_BUF_SIZE;
	return 0;
}

static int vfe46_stats_buf_init(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe46_isp_buffer *buf = container_of(vbuf, struct vfe46_isp_buffer, vb);
	struct sg_table *sgt = vb2_dma_sg_plane_desc(vb, 0);

	if (!sgt || !vb2_plane_vaddr(vb, 0))
		return -EINVAL;
	struct scatterlist *sg;
	dma_addr_t next;
	unsigned int i;

	/* The write masters need one contiguous IO range, as the IOMMU maps it */
	buf->addr = sg_dma_address(sgt->sgl);
	next = buf->addr;
	for_each_sgtable_dma_sg(sgt, sg, i) {
		if (sg_dma_address(sg) != next)
			return -EINVAL;
		next += sg_dma_len(sg);
	}
	return 0;
}

static void vfe46_stats_buf_queue(struct vb2_buffer *vb)
{
	struct vfe46_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe46_isp_buffer *buf = container_of(vbuf, struct vfe46_isp_buffer, vb);
	unsigned long flags;

	spin_lock_irqsave(&isp->stats.lock, flags);
	list_add_tail(&buf->list, &isp->stats.pending);
	spin_unlock_irqrestore(&isp->stats.lock, flags);
}

static int vfe46_stats_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vfe46_isp *isp = vb2_get_drv_priv(q);
	unsigned long flags;
	bool active;

	spin_lock_irqsave(&isp->stats.lock, flags);
	isp->stats.streaming = true;
	spin_unlock_irqrestore(&isp->stats.lock, flags);

	spin_lock_irqsave(&isp->qlock, flags);
	active = isp->active;
	spin_unlock_irqrestore(&isp->qlock, flags);
	if (active) {
		mutex_lock(&isp->hw_lock);
		vfe46_stats_hw_start(isp);
		vfe46_isp_latch(isp->vfe);
		mutex_unlock(&isp->hw_lock);
	}
	return 0;
}

static void vfe46_stats_stop_streaming(struct vb2_queue *q)
{
	struct vfe46_isp *isp = vb2_get_drv_priv(q);
	struct vfe_output *output = &isp->vfe->line[VFE_LINE_PIX].output;
	struct vfe46_isp_buffer *buf;
	unsigned long flags;
	unsigned int seq, i;
	bool active;

	mutex_lock(&isp->hw_lock);
	spin_lock_irqsave(&isp->qlock, flags);
	active = isp->active;
	spin_unlock_irqrestore(&isp->qlock, flags);
	vfe46_stats_hw_stop(isp);
	if (active) {
		/*
		 * The engines finish the frame they are writing into the
		 * buffers just taken back: wait for the stop to latch and that
		 * frame to end before handing them to userspace.
		 */
		vfe46_isp_latch(isp->vfe);
		seq = READ_ONCE(output->sequence);
		for (i = 0; i < 200 && READ_ONCE(output->sequence) - seq < 2; i++)
			usleep_range(2000, 3000);
	}
	mutex_unlock(&isp->hw_lock);

	spin_lock_irqsave(&isp->stats.lock, flags);
	isp->stats.streaming = false;
	while ((buf = vfe46_stats_take(&isp->stats))) {
		spin_unlock_irqrestore(&isp->stats.lock, flags);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		spin_lock_irqsave(&isp->stats.lock, flags);
	}
	spin_unlock_irqrestore(&isp->stats.lock, flags);
}

static const struct vb2_ops vfe46_stats_vb2_ops = {
	.queue_setup = vfe46_stats_queue_setup,
	.buf_init = vfe46_stats_buf_init,
	.buf_queue = vfe46_stats_buf_queue,
	.start_streaming = vfe46_stats_start_streaming,
	.stop_streaming = vfe46_stats_stop_streaming,
};

static int vfe46_stats_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, "Qualcomm VFE 4.6 ISP stats", sizeof(cap->card));
	return 0;
}

static int vfe46_stats_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_META_FMT_QCOM_VFE46_STATS;
	return 0;
}

static int vfe46_stats_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_QCOM_VFE46_STATS;
	f->fmt.meta.buffersize = VFE46_STATS_BUF_SIZE;
	return 0;
}

static const struct v4l2_ioctl_ops vfe46_stats_ioctl_ops = {
	.vidioc_querycap = vfe46_stats_querycap,
	.vidioc_enum_fmt_meta_cap = vfe46_stats_enum_fmt,
	.vidioc_g_fmt_meta_cap = vfe46_stats_g_fmt,
	.vidioc_s_fmt_meta_cap = vfe46_stats_g_fmt,
	.vidioc_try_fmt_meta_cap = vfe46_stats_g_fmt,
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

static int vfe46_stats_register(struct vfe46_isp *isp, struct v4l2_device *v4l2_dev)
{
	struct vfe_device *vfe = isp->vfe;
	struct device *dev = vfe->camss->dev;
	struct vfe46_stats *st = &isp->stats;
	struct video_device *vdev = &st->vdev;
	struct vb2_queue *q = &st->queue;
	int ret;

	mutex_init(&st->vlock);
	spin_lock_init(&st->lock);
	INIT_LIST_HEAD(&st->pending);

	/* Where the engines write while userspace has no buffer queued */
	st->scratch = dmam_alloc_coherent(dev, VFE46_STATS_BUF_SIZE,
					  &st->scratch_addr, GFP_KERNEL);
	if (!st->scratch)
		return -ENOMEM;

	q->type = V4L2_BUF_TYPE_META_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = isp;
	q->buf_struct_size = sizeof(struct vfe46_isp_buffer);
	q->ops = &vfe46_stats_vb2_ops;
	q->mem_ops = &vb2_dma_sg_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->min_queued_buffers = 0;
	q->lock = &st->vlock;
	q->dev = dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	snprintf(vdev->name, sizeof(vdev->name), "msm_vfe%d_isp_stats", vfe->id);
	vdev->fops = &vfe46_isp_fops;
	vdev->ioctl_ops = &vfe46_stats_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = v4l2_dev;
	vdev->lock = &st->vlock;
	vdev->queue = q;
	vdev->vfl_dir = VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, isp);

	return video_register_device(vdev, VFL_TYPE_VIDEO, -1);
}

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

	ret = vfe46_stats_register(isp, v4l2_dev);
	if (ret) {
		video_unregister_device(vdev);
		return ret;
	}

	vfe->isp = isp;
	return 0;
}

void vfe46_isp_unregister(struct vfe_device *vfe)
{
	struct vfe46_isp *isp = vfe->isp;

	if (!isp)
		return;

	vfe46_isp_stop(vfe);
	video_unregister_device(&isp->stats.vdev);
	video_unregister_device(&isp->vdev);
	vfe->isp = NULL;
}
