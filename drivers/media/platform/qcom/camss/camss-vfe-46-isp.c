// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-46-isp.c
 *
 * Qualcomm MSM8994 VFE 4.6 and MSM8992 VFE 4.4 ISP parameters nodes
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
 *
 * The two versions have the same kind of blocks and engines at other places,
 * which struct vfe46_isp_hw collects.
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

#define VFE_CGC_OVERRIDE_BLOCK_GROUPS	4

/* Data memory interface: four registers in a row, from hw->dmi on */
#define VFE_DMI_CFG			0x0
#define VFE_DMI_CFG_DEFAULT		0x100
#define VFE_DMI_ADDR			0x4
#define VFE_DMI_DATA_HI			0x8
#define VFE_DMI_DATA_LO			0xc

#define VFE_IRQ_MASK_0_STATS(t)		BIT(15 + (t))

/* Statistics types the IPA uses: AE/AWB grid, AF, Bayer histogram */
#define VFE46_STATS_ENABLED	(BIT(CAMSS_VFE46_STATS_BG) | \
				 BIT(CAMSS_VFE46_STATS_BF) | \
				 BIT(CAMSS_VFE46_STATS_BHIST))

/* A statistics engine */
struct vfe46_stats_hw {
	u16 base;		/* write master */
	u8 pp_bit;		/* in the ping-pong status */
	s8 en_bit;		/* in the enable register */
	s8 cgc_bit;		/* clock override of the write master, or -1 */
	u8 ub_words;		/* unified buffer */
	u32 offset, size;	/* in the statistics buffer */
};

/* Registers [start, end) */
struct vfe46_isp_window {
	u32 start, end;
};

struct vfe46_isp_hw {
	const char *params_name, *stats_name;
	u32 params_format, stats_format;

	/* What userspace may program */
	const struct vfe46_isp_window *windows;
	unsigned int num_windows;
	/* Enable registers where some bits are the driver's */
	struct {
		u16 reg;
		u32 kernel;
	} shared[2];

	u16 block_cgc;		/* clock overrides of the blocks, 0 = none */
	u16 dmi;
	u16 irq_mask_0;
	u16 ping_pong_status;

	const struct vfe46_stats_hw *stats;	/* in hardware order */
	u16 stats_en;
	u16 stats_cgc;		/* clock overrides of the write masters */
	u16 stats_ub_end[2];	/* end of the unified buffer of each VFE */
	u8 stats_burst;
	u32 stats_buf_size;
};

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
	const struct vfe46_isp_hw *hw;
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
static const struct vfe46_isp_window vfe46_isp_windows[] = {
	{ 0x040, 0x044 },	/* MODULE_LENS_EN */
	{ 0x048, 0x04c },	/* MODULE_COLOR_EN */
	{ 0x400, 0x824 },	/* ISP blocks up to the encoder colour transform */
	{ 0x894, 0x8b4 },	/* viewfinder colour transform */
	{ 0x924, 0x944 },	/* video colour transform */
	{ 0x9bc, 0xac4 },	/* statistics region configuration */
};

static const struct vfe46_stats_hw vfe46_stats_hw[CAMSS_VFE46_STATS_NUM] = {
	[CAMSS_VFE46_STATS_BF_SCALE]	= { 0x1e4, 11, -1, -1, 16, 0x0af000, 0x5000 },
	[CAMSS_VFE46_STATS_HDR_BE]	= { 0x19c,  8,  0, -1, 16, 0x0b4000, 0xa9000 },
	[CAMSS_VFE46_STATS_BG]		= { 0x1f0, 12,  3, -1, 16, 0x001000, 0xa9000 },
	[CAMSS_VFE46_STATS_BF]		= { 0x1cc, 10,  2, -1, 16, 0x0aa000, 0x5000 },
	[CAMSS_VFE46_STATS_HDR_BHIST]	= { 0x1b4,  9,  1, -1, 16, 0x15d000, 0x1000 },
	[CAMSS_VFE46_STATS_RS]		= { 0x220, 14,  5, -1, 16, 0x172000, 0x8000 },
	[CAMSS_VFE46_STATS_CS]		= { 0x238, 15,  6, -1, 16, 0x17a000, 0x4000 },
	[CAMSS_VFE46_STATS_IHIST]	= { 0x250, 16,  7, -1, 16, 0x16e000, 0x4000 },
	[CAMSS_VFE46_STATS_BHIST]	= { 0x208, 13,  4, -1, 16, 0x15e000, 0x10000 },
};

const struct vfe46_isp_hw vfe46_isp_hw_4_6 = {
	.params_name = "Qualcomm VFE 4.6 ISP params",
	.stats_name = "Qualcomm VFE 4.6 ISP stats",
	.params_format = V4L2_META_FMT_QCOM_VFE46_PARAMS,
	.stats_format = V4L2_META_FMT_QCOM_VFE46_STATS,
	.windows = vfe46_isp_windows,
	.num_windows = ARRAY_SIZE(vfe46_isp_windows),
	.shared = {
		/*
		 * MODULE_ZOOM_EN, three enables per output path k (0 encoder,
		 * 1 viewfinder, 2 video): colour transform 3k, scaler 3k + 1,
		 * crop 3k + 2; bit 9 realign buffer. Scalers, crops and the
		 * realign buffer size the outputs: owned by camss.
		 */
		{ 0x04c, BIT(1) | BIT(2) | BIT(4) | BIT(5) | BIT(7) | BIT(8) | BIT(9) },
		/* STATS_CFG, BF_SCALE enable: owned by the statistics engine setup */
		{ 0x9b8, BIT(5) },
	},
	.block_cgc = 0x02c,
	.dmi = 0xac4,
	.irq_mask_0 = 0x05c,
	.ping_pong_status = 0x2a8,
	.stats = vfe46_stats_hw,
	.stats_en = 0x044,
	.stats_ub_end = { 2048, 1536 },
	.stats_burst = 3,
	.stats_buf_size = 0x17e000,
};

/* VFE 4.4, from the blocks that the vendor's camera stack programs */
static const struct vfe46_isp_window vfe44_isp_windows[] = {
	{ 0x37c, 0x3c0 },	/* linearization */
	{ 0x400, 0x75c },	/* lens shading up to the viewfinder colour transform */
	{ 0x7ec, 0x7f0 },	/* which defective pixel corrections run */
	{ 0x88c, 0x8fc },	/* statistics region configuration */
	{ 0x978, 0xa0c },	/* local tone mapping, BF and BF_SCALE regions */
	{ 0xa18, 0xab8 },	/* chroma and Bayer filters, input size of the tone mapping */
};

/* Only the types with a place in the buffer are for the IPA */
static const struct vfe46_stats_hw vfe44_stats_hw[CAMSS_VFE46_STATS_NUM] = {
	[CAMSS_VFE46_STATS_BF_SCALE]	= { 0xa0c,  7, -1, 10, 128 },
	[CAMSS_VFE44_STATS_BE]		= { 0x168,  8,  5,  8,  64 },
	[CAMSS_VFE46_STATS_BG]		= { 0x180,  9,  6,  9, 128, 0x001000, 0x12000 },
	[CAMSS_VFE46_STATS_BF]		= { 0x198, 10,  7, 10, 128, 0x013000, 0x5000 },
	[CAMSS_VFE44_STATS_AWB]		= { 0x1b0, 11,  8, 11,  16 },
	[CAMSS_VFE46_STATS_RS]		= { 0x1c8, 12,  9, 12,   8 },
	[CAMSS_VFE46_STATS_CS]		= { 0x1e0, 13, 10, 13,  16 },
	[CAMSS_VFE46_STATS_IHIST]	= { 0x1f8, 14, 15, 14,  16 },
	[CAMSS_VFE46_STATS_BHIST]	= { 0x210, 15, 18, 15,  16, 0x018000, 0x1000 },
};

const struct vfe46_isp_hw vfe46_isp_hw_4_4 = {
	.params_name = "Qualcomm VFE 4.4 ISP params",
	.stats_name = "Qualcomm VFE 4.4 ISP stats",
	.params_format = V4L2_META_FMT_QCOM_VFE44_PARAMS,
	.stats_format = V4L2_META_FMT_QCOM_VFE44_STATS,
	.windows = vfe44_isp_windows,
	.num_windows = ARRAY_SIZE(vfe44_isp_windows),
	.shared = {
		/*
		 * MODULE_CFG: every enable is here. Leave the processing
		 * blocks to userspace; the statistics engines, the scalers
		 * and the crops are the driver's.
		 */
		{ 0x018, ~0xc27a7017u },
		/* STATS_CFG, BF_SCALE enable */
		{ 0x888, BIT(2) },
	},
	.dmi = 0x910,
	.irq_mask_0 = 0x028,
	.ping_pong_status = 0x268,
	.stats = vfe44_stats_hw,
	.stats_en = 0x018,
	.stats_cgc = 0x974,
	.stats_ub_end = { 2048, 2048 },
	.stats_burst = 2,
	.stats_buf_size = 0x19000,
};

static bool vfe46_isp_window_ok(const struct vfe46_isp_hw *hw, u32 off, u32 count)
{
	u32 end = off + count * 4;
	unsigned int i;

	if (off & 3 || !count || end < off)
		return false;

	for (i = 0; i < hw->num_windows; i++)
		if (off >= hw->windows[i].start && end <= hw->windows[i].end)
			return true;

	return false;
}

static bool vfe46_isp_mask_ok(const struct vfe46_isp_hw *hw, u32 off, u32 mask)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hw->shared); i++)
		if (off == hw->shared[i].reg)
			return !(mask & hw->shared[i].kernel);
	return vfe46_isp_window_ok(hw, off, 1);
}

/* Check a record stream without touching the hardware, and find its image */
static int vfe46_isp_validate(const struct vfe46_isp_hw *hw, struct vfe46_isp_buffer *isp_buf,
			      const u8 *buf, size_t len)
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
			if (!vfe46_isp_window_ok(hw, r->off, count))
				return -EINVAL;
			break;
		case CAMSS_VFE46_REC_MASK:
			if (count != 2 || !vfe46_isp_mask_ok(hw, r->off, r->data[0]))
				return -EINVAL;
			break;
		case CAMSS_VFE46_REC_DMI32:
		case CAMSS_VFE46_REC_DMI64:
			if ((r->off & ~0xffu) != VFE_DMI_CFG_DEFAULT ||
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
static void vfe46_isp_apply(struct vfe46_isp *isp, const u8 *buf, size_t len)
{
	u32 cgc[VFE_CGC_OVERRIDE_BLOCK_GROUPS];
	const struct vfe46_isp_hw *hw = isp->hw;
	struct vfe_device *vfe = isp->vfe;
	void __iomem *dmi = vfe->base + hw->dmi;
	unsigned long flags;
	size_t pos = 0;
	int g;

	/* Block memories only take writes with the block clocks on */
	for (g = 0; hw->block_cgc && g < VFE_CGC_OVERRIDE_BLOCK_GROUPS; g++) {
		cgc[g] = readl_relaxed(vfe->base + hw->block_cgc + 4 * g);
		writel_relaxed(0xffffffff, vfe->base + hw->block_cgc + 4 * g);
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
			writel_relaxed(r->off, dmi + VFE_DMI_CFG);
			writel_relaxed(0, dmi + VFE_DMI_ADDR);
			wmb();
			for (i = 0; i < r->count; i++) {
				if (r->type == CAMSS_VFE46_REC_DMI64) {
					writel_relaxed(r->data[i + 1], dmi + VFE_DMI_DATA_HI);
					writel_relaxed(r->data[i], dmi + VFE_DMI_DATA_LO);
					i++;
				} else {
					writel_relaxed(r->data[i], dmi + VFE_DMI_DATA_LO);
				}
			}
			wmb();
			writel_relaxed(VFE_DMI_CFG_DEFAULT, dmi + VFE_DMI_CFG);
			writel_relaxed(0, dmi + VFE_DMI_ADDR);
			break;
		}
		pos += sizeof(*r) + r->count * 4;
	}

	wmb();
	for (g = 0; hw->block_cgc && g < VFE_CGC_OVERRIDE_BLOCK_GROUPS; g++)
		writel_relaxed(cgc[g], vfe->base + hw->block_cgc + 4 * g);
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

	vfe46_isp_apply(isp, p->data, p->data_size);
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
		writel_relaxed(base + isp->hw->stats[t].offset,
			       isp->vfe->base + isp->hw->stats[t].base + 4 * slot);
}

/* Change bits of a register that is also written on behalf of the outputs */
static void vfe46_isp_reg_update_bits(struct vfe_device *vfe, u32 reg, u32 clr, u32 set)
{
	lockdep_assert_held(&vfe->output_lock);
	writel_relaxed((readl_relaxed(vfe->base + reg) & ~clr) | set, vfe->base + reg);
}

static void vfe46_stats_hw_start(struct vfe46_isp *isp)
{
	const struct vfe46_isp_hw *hw = isp->hw;
	struct vfe_device *vfe = isp->vfe;
	struct vfe46_stats *st = &isp->stats;
	u32 ub = hw->stats_ub_end[vfe->id ? 1 : 0];
	unsigned long types = VFE46_STATS_ENABLED;
	unsigned long flags;
	u32 en = 0, irq = 0, cgc = 0;
	unsigned int t;

	spin_lock_irqsave(&st->lock, flags);
	if (!st->streaming || st->hw_on) {
		spin_unlock_irqrestore(&st->lock, flags);
		return;
	}

	/* The statistics take the top of the unified buffer */
	for (t = 0; t < CAMSS_VFE46_STATS_NUM; t++) {
		ub -= hw->stats[t].ub_words;
		writel_relaxed((u32)hw->stats_burst << 30 | ub << 16 |
			       (hw->stats[t].ub_words - 1),
			       vfe->base + hw->stats[t].base +
			       (t == CAMSS_VFE46_STATS_BF_SCALE ? 0x8 : 0xc));
	}

	/* The write masters only take writes with their clocks on */
	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM)
		if (hw->stats[t].cgc_bit >= 0)
			cgc |= BIT(hw->stats[t].cgc_bit);
	if (cgc) {
		spin_lock(&vfe->output_lock);
		vfe46_isp_reg_update_bits(vfe, hw->stats_cgc, 0, cgc);
		spin_unlock(&vfe->output_lock);

		/* Before the write masters */
		wmb();
	}

	st->slot[0] = vfe46_stats_take(st);
	st->slot[1] = vfe46_stats_take(st);
	st->done[0] = st->done[1] = 0;
	st->sequence = 0;

	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM) {
		u32 b = hw->stats[t].base;

		writel_relaxed(0, vfe->base + b + 0x8);		/* every frame */
		writel_relaxed(1, vfe->base + b + 0x10);	/* frame drop pattern */
		writel_relaxed(0xffffffff, vfe->base + b + 0x14); /* irq subsample */
		en |= BIT(hw->stats[t].en_bit);
		irq |= VFE_IRQ_MASK_0_STATS(t);
	}
	vfe46_stats_program_slot(isp, 0);
	vfe46_stats_program_slot(isp, 1);

	spin_lock(&vfe->output_lock);
	vfe46_isp_reg_update_bits(vfe, hw->stats_en, 0, en);
	vfe46_isp_reg_update_bits(vfe, hw->irq_mask_0, 0, irq);
	spin_unlock(&vfe->output_lock);
	st->hw_on = true;
	spin_unlock_irqrestore(&st->lock, flags);
}

static void vfe46_stats_hw_stop(struct vfe46_isp *isp)
{
	const struct vfe46_isp_hw *hw = isp->hw;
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
		en |= BIT(hw->stats[t].en_bit);
		irq |= VFE_IRQ_MASK_0_STATS(t);
	}
	spin_lock(&vfe->output_lock);
	vfe46_isp_reg_update_bits(vfe, hw->irq_mask_0, irq, 0);
	vfe46_isp_reg_update_bits(vfe, hw->stats_en, en, 0);
	spin_unlock(&vfe->output_lock);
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
		pp = readl_relaxed(isp->vfe->base + isp->hw->ping_pong_status);
		for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM)
			st->done[(pp >> isp->hw->stats[t].pp_bit) & 1] &= ~BIT(t);
	}
	spin_unlock(&st->lock);
}

void vfe46_isp_stats_irq(struct vfe_device *vfe, u32 status0)
{
	struct vfe46_isp *isp = vfe->isp;
	const struct vfe46_isp_hw *hw;
	struct vfe46_stats *st;
	unsigned long types = (status0 >> 15) & VFE46_STATS_ENABLED;
	u32 pp, frame;
	unsigned int t;

	if (!isp || !types)
		return;
	hw = isp->hw;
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

	pp = readl_relaxed(vfe->base + hw->ping_pong_status);
	for_each_set_bit(t, &types, CAMSS_VFE46_STATS_NUM) {
		/* The slot the engine just finished is the one not active now */
		unsigned int slot = ~(pp >> hw->stats[t].pp_bit) & 1;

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
				hdr->offset[i] = hw->stats[i].offset;
				hdr->size[i] = hw->stats[i].size;
			}
			buf->vb.sequence = st->sequence;
			buf->vb.vb2_buf.timestamp = ktime_get_ns();
			/* The header went through the CPU cache; dqbuf invalidates it */
			dma_sync_single_for_device(vfe->camss->dev, buf->addr,
						   sizeof(*hdr), DMA_TO_DEVICE);
			vb2_set_plane_payload(&buf->vb.vb2_buf, 0, hw->stats_buf_size);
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
	struct vfe46_isp *isp = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vfe46_isp_buffer *buf = container_of(vbuf, struct vfe46_isp_buffer, vb);
	const struct camss_vfe46_params *p = vb2_plane_vaddr(vb, 0);
	size_t used = vb2_get_plane_payload(vb, 0);

	if (used < sizeof(*p) || p->version != CAMSS_VFE46_PARAMS_VERSION ||
	    p->data_size > used - sizeof(*p))
		return -EINVAL;

	return vfe46_isp_validate(isp->hw, buf, p->data, p->data_size);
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
	struct vfe46_isp *isp = video_drvdata(file);

	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, isp->hw->params_name, sizeof(cap->card));
	return 0;
}

static int vfe46_isp_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct vfe46_isp *isp = video_drvdata(file);

	if (f->index)
		return -EINVAL;
	f->pixelformat = isp->hw->params_format;
	return 0;
}

static int vfe46_isp_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct vfe46_isp *isp = video_drvdata(file);

	f->fmt.meta.dataformat = isp->hw->params_format;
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
	struct vfe46_isp *isp = vb2_get_drv_priv(q);

	if (*nplanes)
		return sizes[0] < isp->hw->stats_buf_size ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = isp->hw->stats_buf_size;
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
	struct vfe46_isp *isp = video_drvdata(file);

	strscpy(cap->driver, "qcom-camss", sizeof(cap->driver));
	strscpy(cap->card, isp->hw->stats_name, sizeof(cap->card));
	return 0;
}

static int vfe46_stats_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct vfe46_isp *isp = video_drvdata(file);

	if (f->index)
		return -EINVAL;
	f->pixelformat = isp->hw->stats_format;
	return 0;
}

static int vfe46_stats_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct vfe46_isp *isp = video_drvdata(file);

	f->fmt.meta.dataformat = isp->hw->stats_format;
	f->fmt.meta.buffersize = isp->hw->stats_buf_size;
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
	st->scratch = dmam_alloc_coherent(dev, isp->hw->stats_buf_size,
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

int vfe46_isp_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev,
		       const struct vfe46_isp_hw *hw)
{
	struct device *dev = vfe->camss->dev;
	struct vfe46_isp *isp;
	struct video_device *vdev;
	struct vb2_queue *q;
	int ret;

	isp = devm_kzalloc(dev, sizeof(*isp), GFP_KERNEL);
	if (!isp)
		return -ENOMEM;

	isp->hw = hw;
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
