// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2012-2016, The Linux Foundation. All rights reserved.
 *
 * After mdss_mdp_rotator.c and mdss_mdp_intf_writeback.c of the vendor kernel.
 */

#include <linux/completion.h>
#include <linux/dma-fence.h>
#include <linux/iopoll.h>
#include <linux/workqueue.h>

#include <drm/drm_atomic.h>
#include <drm/drm_blend.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_print.h>

#include "msm_drv.h"
#include "msm_gem.h"
#include "mdp5_kms.h"

/*
 * The pipes of a panel read an image line by line: they can flip it, not turn
 * it by 90 degrees. That takes a path of its own through the MDP: a DMA pipe
 * reads the image in blocks, and a writeback block writes them, turned, to a
 * buffer of ours, which a pipe of the panel then reads like any other image.
 *
 * The path needs neither the panel nor its timing. An image is turned as soon
 * as it is ready: the commit that shows it may still wait for other images, or
 * for the frame before it to reach the panel.
 */

#define VBIF_RD_LIM(xin)	(0xb0 + ((xin) & ~3))
#define VBIF_WR_LIM(xin)	(0xc0 + ((xin) & ~3))
#define VBIF_XIN_HALT_CTRL0	0x200
#define VBIF_XIN_HALT_CTRL1	0x204

#define ROT_PITCH_ALIGN		128

/* Some ms at most; the vendor kernel gives up after 84 */
#define ROT_TIMEOUT		msecs_to_jiffies(100)

/* A buffer that is not used for so long is given back */
#define ROT_POOL_DELAY		msecs_to_jiffies(2000)

struct mdp5_rot {
	struct mdp5_kms *mdp5_kms;
	const struct mdp5_rot_block *hw;
	struct mdp5_ctl *ctl;

	/* One image at a time */
	struct workqueue_struct *wq;
	struct completion done;
	struct mdp_irq irq;

	/* Buffers that no plane state holds, the last released first */
	struct mutex pool_lock;
	struct list_head pool;
	struct delayed_work pool_work;
};

static bool rot_is_video(const struct msm_format *format)
{
	return format->fetch_type == MDP_PLANE_PSEUDO_PLANAR;
}

static void rot_halt_port(struct mdp5_rot *rot, u8 xin, bool halt)
{
	void __iomem *vbif = rot->mdp5_kms->vbif;
	u32 val = readl(vbif + VBIF_XIN_HALT_CTRL0);

	writel(halt ? val | BIT(xin) : val & ~BIT(xin), vbif + VBIF_XIN_HALT_CTRL0);
	if (halt && readl_poll_timeout(vbif + VBIF_XIN_HALT_CTRL1, val,
				       val & BIT(xin), 10, 4000))
		DRM_DEV_ERROR(rot->mdp5_kms->dev->dev,
			      "rotator: port %u does not halt\n", xin);
}

/* How many requests a port may have open: they are taken from the panel */
static void rot_set_limit(struct mdp5_rot *rot, u32 reg, u8 xin,
			  const struct mdp5_reg_val *clk, u32 limit)
{
	struct mdp5_kms *mdp5_kms = rot->mdp5_kms;
	u32 shift = (xin & 3) * 8;
	u32 val, clk_val;

	val = readl(mdp5_kms->vbif + reg);
	if (((val >> shift) & 0xff) == limit)
		return;

	/* The port takes the new limit when it halts, and needs its clock to */
	clk_val = mdp5_read(mdp5_kms, clk->reg);
	mdp5_write(mdp5_kms, clk->reg, clk_val | clk->val);

	val &= ~(0xff << shift);
	writel(val | limit << shift, mdp5_kms->vbif + reg);
	rot_halt_port(rot, xin, true);
	rot_halt_port(rot, xin, false);

	mdp5_write(mdp5_kms, clk->reg, clk_val);
}

static void rot_set_wb(struct mdp5_rot *rot, const struct mdp5_image *image)
{
	const struct msm_format *format = image->format;
	struct mdp5_kms *mdp5_kms = rot->mdp5_kms;
	int wb = rot->hw->wb;

	mdp5_write(mdp5_kms, REG_MDP5_WB_ROTATOR_PIPE_DNSCALER(wb), 0);
	mdp5_write(mdp5_kms, REG_MDP5_WB_ALPHA_X_VALUE(wb), 0xff);
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST_FORMAT(wb),
		   MDP5_WB_DST_FORMAT_DSTC0_OUT(format->bpc_g_y) |
		   MDP5_WB_DST_FORMAT_DSTC1_OUT(format->bpc_b_cb) |
		   MDP5_WB_DST_FORMAT_DSTC2_OUT(format->bpc_r_cr) |
		   MDP5_WB_DST_FORMAT_DSTC3_OUT(format->bpc_a) |
		   COND(format->bpc_a, MDP5_WB_DST_FORMAT_DSTC3_EN) |
		   COND(format->bpc_a && !format->alpha_enable,
			MDP5_WB_DST_FORMAT_DST_ALPHA_X) |
		   MDP5_WB_DST_FORMAT_DST_BPP(format->bpp - 1) |
		   MDP5_WB_DST_FORMAT_PACK_COUNT(format->unpack_count - 1) |
		   MDP5_WB_DST_FORMAT_PACK_TIGHT |
		   MDP5_WB_DST_FORMAT_WRITE_PLANES(format->fetch_type) |
		   MDP5_WB_DST_FORMAT_DST_CHROMA_SAMP(format->chroma_sample));
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST_OP_MODE(wb),
		   MDP5_WB_DST_OP_MODE_ROT_EN |
		   MDP5_WB_DST_OP_MODE_ROT_MODE(1) |
		   MDP5_WB_DST_OP_MODE_BLOCK_SIZE(1));
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST_PACK_PATTERN(wb),
		   MDP5_WB_DST_PACK_PATTERN_ELEMENT0(format->element[0]) |
		   MDP5_WB_DST_PACK_PATTERN_ELEMENT1(format->element[1]) |
		   MDP5_WB_DST_PACK_PATTERN_ELEMENT2(format->element[2]) |
		   MDP5_WB_DST_PACK_PATTERN_ELEMENT3(format->element[3]));
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST_YSTRIDE0(wb),
		   MDP5_WB_DST_YSTRIDE0_DST0_YSTRIDE(image->pitches[0]) |
		   MDP5_WB_DST_YSTRIDE0_DST1_YSTRIDE(image->pitches[1]));
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST_YSTRIDE1(wb), 0);
	mdp5_write(mdp5_kms, REG_MDP5_WB_OUT_SIZE(wb),
		   MDP5_WB_OUT_SIZE_DST_W(image->width) |
		   MDP5_WB_OUT_SIZE_DST_H(image->height));
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST0_ADDR(wb), image->iova[0]);
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST1_ADDR(wb), image->iova[1]);
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST2_ADDR(wb), 0);
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST3_ADDR(wb), 0);
	/* not using secure mode: */
	mdp5_write(mdp5_kms, REG_MDP5_WB_DST_ADDR_SW_STATUS(wb), 0);
}

/* Everything is written every time: nothing survives when the MDP rests */
static void rot_start(struct mdp5_rot *rot, const struct mdp5_rot_buf *buf)
{
	const struct mdp5_rot_block *hw = rot->hw;
	struct mdp5_kms *mdp5_kms = rot->mdp5_kms;
	enum mdp5_pipe pipe = hw->pipe;
	u32 width = buf->image.height;
	u32 height = buf->image.width;
	u32 limit = width * height <= 1920 * 1080 ? 2 : 8;

	if (mdp5_kms->vbif) {
		rot_set_limit(rot, VBIF_RD_LIM(hw->xin_rd), hw->xin_rd,
			      &hw->clk_rd, limit);
		rot_set_limit(rot, VBIF_WR_LIM(hw->xin_wr), hw->xin_wr,
			      &hw->clk_wr, limit);
	}

	mdp5_pipe_set_image(mdp5_kms, pipe, &buf->src, MDP5_PIPE_SRC_FORMAT_ROT90);
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_SRC_SIZE(pipe),
		   MDP5_PIPE_SRC_SIZE_WIDTH(width) |
		   MDP5_PIPE_SRC_SIZE_HEIGHT(height));
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_SRC_XY(pipe),
		   MDP5_PIPE_SRC_XY_X(buf->src_x) |
		   MDP5_PIPE_SRC_XY_Y(buf->src_y));
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_OUT_SIZE(pipe),
		   MDP5_PIPE_OUT_SIZE_WIDTH(width) |
		   MDP5_PIPE_OUT_SIZE_HEIGHT(height));
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_OUT_XY(pipe), 0);
	/* The hardware flips, then turns clockwise */
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_SRC_OP_MODE(pipe),
		   COND(buf->rotation & DRM_MODE_REFLECT_X,
			MDP5_PIPE_SRC_OP_MODE_FLIP_LR) |
		   COND(buf->rotation & DRM_MODE_REFLECT_Y,
			MDP5_PIPE_SRC_OP_MODE_FLIP_UD));
	/* No line to be late for */
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_REQPRIO_FIFO_WM_0(pipe), 0xffff);
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_REQPRIO_FIFO_WM_1(pipe), 0xffff);
	mdp5_write(mdp5_kms, REG_MDP5_PIPE_REQPRIO_FIFO_WM_2(pipe), 0xffff);

	rot_set_wb(rot, &buf->image);

	/* The mixer only lets the pipe through */
	mdp5_write(mdp5_kms, REG_MDP5_CTL_LAYER_REG(hw->ctl, hw->lm), 0);
	mdp5_write(mdp5_kms, REG_MDP5_CTL_OP(hw->ctl), MDP5_CTL_OP_MODE(hw->mode));
	mdp5_write(mdp5_kms, REG_MDP5_CTL_FLUSH(hw->ctl),
		   mdp_ctl_flush_mask_pipe(pipe) |
		   MDP5_CTL_FLUSH_CTL | MDP5_CTL_FLUSH_WB);
	mdp5_write(mdp5_kms, REG_MDP5_CTL_START(hw->ctl), 1);
}

/* It must not go on writing: the buffer will be given away */
static void rot_stop(struct mdp5_rot *rot)
{
	const struct mdp5_rot_block *hw = rot->hw;
	bool halt = rot->mdp5_kms->vbif;

	if (halt) {
		rot_halt_port(rot, hw->xin_rd, true);
		rot_halt_port(rot, hw->xin_wr, true);
	}
	mdp5_ctl_reset(rot->ctl, NULL);
	if (halt) {
		rot_halt_port(rot, hw->xin_rd, false);
		rot_halt_port(rot, hw->xin_wr, false);
	}
}

static void rot_work(struct work_struct *work)
{
	struct mdp5_rot_buf *buf = container_of(work, struct mdp5_rot_buf, work);
	struct mdp5_rot *rot = buf->rot;
	struct device *dev = &rot->mdp5_kms->pdev->dev;

	pm_runtime_get_sync(dev);

	reinit_completion(&rot->done);
	rot_start(rot, buf);
	if (!wait_for_completion_timeout(&rot->done, ROT_TIMEOUT)) {
		DRM_DEV_ERROR(dev, "rotator: timeout, status %08x\n",
			      mdp5_read(rot->mdp5_kms, REG_MDP5_INTR_STATUS));
		rot_stop(rot);
		buf->failed = true;
	}

	pm_runtime_put_autosuspend(dev);

	complete_all(&buf->done);
}

static void rot_irq(struct mdp_irq *irq, uint32_t irqstatus)
{
	complete(&container_of(irq, struct mdp5_rot, irq)->done);
}

static void rot_buf_free(struct mdp5_rot_buf *buf)
{
	msm_gem_unpin_iova(buf->bo, buf->rot->mdp5_kms->base.base.vm);
	msm_gem_vma_put(buf->bo);
	drm_gem_object_put(buf->bo);
	kfree(buf);
}

static struct mdp5_rot_buf *rot_buf_new(struct mdp5_rot *rot,
					const struct msm_format *format,
					u32 width, u32 height)
{
	struct mdp5_kms *mdp5_kms = rot->mdp5_kms;
	bool video = rot_is_video(format);
	struct mdp5_rot_buf *buf;
	u32 pitch, size;
	u64 iova;
	int ret;

	/* The two planes of a video have lines of the same length */
	pitch = ALIGN(video ? width : width * format->bpp, ROT_PITCH_ALIGN);
	size = pitch * height;

	buf = kzalloc_obj(*buf);
	if (!buf)
		return ERR_PTR(-ENOMEM);

	buf->bo = msm_gem_new(mdp5_kms->dev, video ? size + size / 2 : size,
			      MSM_BO_WC, NULL);
	if (IS_ERR(buf->bo)) {
		ret = PTR_ERR(buf->bo);
		goto err_free;
	}
	msm_gem_object_set_name(buf->bo, "rotator");

	msm_gem_vma_get(buf->bo);
	ret = msm_gem_get_and_pin_iova(buf->bo, mdp5_kms->base.base.vm, &iova);
	if (ret)
		goto err_put;

	buf->rot = rot;
	INIT_WORK(&buf->work, rot_work);
	init_completion(&buf->done);
	buf->image.format = format;
	buf->image.width = width;
	buf->image.height = height;
	buf->image.pitches[0] = pitch;
	buf->image.iova[0] = iova;
	if (video) {
		buf->image.pitches[1] = pitch;
		buf->image.iova[1] = iova + size;
	}

	return buf;

err_put:
	msm_gem_vma_put(buf->bo);
	drm_gem_object_put(buf->bo);
err_free:
	kfree(buf);
	return ERR_PTR(ret);
}

static struct mdp5_rot_buf *rot_buf_get(struct mdp5_rot *rot,
					const struct msm_format *format,
					u32 width, u32 height)
{
	struct mdp5_rot_buf *buf;

	mutex_lock(&rot->pool_lock);
	list_for_each_entry(buf, &rot->pool, node) {
		if (buf->image.format == format &&
		    buf->image.width == width && buf->image.height == height) {
			list_del(&buf->node);
			mutex_unlock(&rot->pool_lock);
			return buf;
		}
	}
	mutex_unlock(&rot->pool_lock);

	return rot_buf_new(rot, format, width, height);
}

static void rot_buf_put(struct kref *ref)
{
	struct mdp5_rot_buf *buf = container_of(ref, struct mdp5_rot_buf, ref);
	struct mdp5_rot *rot = buf->rot;

	if (buf->fence) {
		dma_fence_remove_callback(buf->fence, &buf->fence_cb);
		dma_fence_put(buf->fence);
		buf->fence = NULL;
	}
	cancel_work_sync(&buf->work);

	mutex_lock(&rot->pool_lock);
	buf->released = jiffies;
	list_add(&buf->node, &rot->pool);
	mutex_unlock(&rot->pool_lock);

	queue_delayed_work(system_percpu_wq, &rot->pool_work, ROT_POOL_DELAY);
}

static void rot_pool_work(struct work_struct *work)
{
	struct mdp5_rot *rot = container_of(to_delayed_work(work),
					    struct mdp5_rot, pool_work);
	struct mdp5_rot_buf *buf, *tmp;
	LIST_HEAD(unused);

	mutex_lock(&rot->pool_lock);
	list_for_each_entry_safe(buf, tmp, &rot->pool, node) {
		if (time_after_eq(jiffies, buf->released + ROT_POOL_DELAY))
			list_move(&buf->node, &unused);
	}
	if (!list_empty(&rot->pool))
		queue_delayed_work(system_percpu_wq, &rot->pool_work, ROT_POOL_DELAY);
	mutex_unlock(&rot->pool_lock);

	/* It takes a while, and the next image may be waiting for the lock */
	list_for_each_entry_safe(buf, tmp, &unused, node)
		rot_buf_free(buf);
}

static void rot_fence_signaled(struct dma_fence *fence, struct dma_fence_cb *cb)
{
	struct mdp5_rot_buf *buf = container_of(cb, struct mdp5_rot_buf, fence_cb);

	queue_work(buf->rot->wq, &buf->work);
}

/*
 * Whether a plane goes on showing the same part of the same image: whoever
 * draws on a framebuffer again gives a new fence with it. Without one there is
 * no way to know.
 */
static bool rot_is_same(const struct mdp5_rot_buf *buf,
			const struct drm_plane_state *old_state,
			const struct drm_plane_state *state)
{
	return !buf->failed && buf->fence && buf->fence == state->fence &&
	       old_state->fb == state->fb &&
	       old_state->rotation == state->rotation &&
	       drm_rect_equals(&old_state->src, &state->src);
}

/*
 * Turn the visible part of a plane, as soon as its framebuffer is ready.
 * Returns the buffer where it will be, after mdp5_rot_wait().
 */
struct mdp5_rot_buf *mdp5_rot_turn(struct mdp5_rot *rot,
				   const struct drm_plane_state *old_state,
				   const struct drm_plane_state *state)
{
	const struct msm_format *format = msm_framebuffer_format(state->fb);
	struct mdp5_rot_buf *buf = to_mdp5_plane_state(old_state)->turned;

	/* The windows around a video change much less often than the video */
	if (buf && rot_is_same(buf, old_state, state)) {
		kref_get(&buf->ref);
		return buf;
	}

	/* The vendor kernel writes video with the chroma swapped, from either */
	if (rot_is_video(format))
		format = mdp_get_format(&rot->mdp5_kms->base.base,
					DRM_FORMAT_NV21, DRM_FORMAT_MOD_LINEAR);

	buf = rot_buf_get(rot, format, drm_rect_height(&state->src) >> 16,
			  drm_rect_width(&state->src) >> 16);
	if (IS_ERR(buf))
		return buf;

	mdp5_image_from_fb(&buf->src, state->fb);
	buf->src_x = state->src.x1 >> 16;
	buf->src_y = state->src.y1 >> 16;
	buf->rotation = drm_rotation_simplify(state->rotation,
					      DRM_MODE_ROTATE_0 |
					      DRM_MODE_ROTATE_270 |
					      DRM_MODE_REFLECT_X |
					      DRM_MODE_REFLECT_Y);

	kref_init(&buf->ref);
	reinit_completion(&buf->done);
	buf->failed = false;
	buf->fence = dma_fence_get(state->fence);
	if (!buf->fence ||
	    dma_fence_add_callback(buf->fence, &buf->fence_cb, rot_fence_signaled))
		queue_work(rot->wq, &buf->work);

	return buf;
}

void mdp5_rot_wait(struct mdp5_rot_buf *buf)
{
	wait_for_completion(&buf->done);
}

/* A plane state does not show it any more, or will not after all */
void mdp5_rot_release(struct mdp5_rot_buf *buf)
{
	kref_put(&buf->ref, rot_buf_put);
}

/* Whether the visible part of a plane can be turned */
int mdp5_rot_check(const struct drm_plane_state *state)
{
	const struct drm_framebuffer *fb = state->fb;
	const struct drm_rect *src = &state->src;
	u32 mask;

	if (fb->modifier != DRM_FORMAT_MOD_LINEAR)
		return -EINVAL;

	/* Whole pixels, of the chroma plane too */
	if (fb->format->format == DRM_FORMAT_NV12 ||
	    fb->format->format == DRM_FORMAT_NV21)
		mask = 0x1ffff;
	else if (!fb->format->is_yuv && fb->format->cpp[0] == 4)
		mask = 0xffff;
	else
		return -EINVAL;

	if ((src->x1 | src->y1 | src->x2 | src->y2) & mask)
		return -EINVAL;

	return 0;
}

void mdp5_rot_irq_enable(struct mdp5_rot *rot)
{
	mdp_irq_register(&rot->mdp5_kms->base, &rot->irq);
}

void mdp5_rot_destroy(struct mdp5_rot *rot)
{
	struct mdp5_rot_buf *buf, *tmp;

	cancel_delayed_work_sync(&rot->pool_work);
	list_for_each_entry_safe(buf, tmp, &rot->pool, node)
		rot_buf_free(buf);
	destroy_workqueue(rot->wq);
}

/* Returns NULL if the hardware has none, or none that we know */
struct mdp5_rot *mdp5_rot_init(struct mdp5_kms *mdp5_kms)
{
	const struct mdp5_rot_block *hw = &mdp5_cfg_get_hw_config(mdp5_kms->cfg)->rot;
	struct drm_device *dev = mdp5_kms->dev;
	struct mdp5_rot *rot;
	int ret;

	if (hw->pipe == SSPP_NONE)
		return NULL;

	rot = devm_kzalloc(dev->dev, sizeof(*rot), GFP_KERNEL);
	if (!rot)
		return ERR_PTR(-ENOMEM);

	rot->mdp5_kms = mdp5_kms;
	rot->hw = hw;
	init_completion(&rot->done);
	mutex_init(&rot->pool_lock);
	INIT_LIST_HEAD(&rot->pool);
	INIT_DELAYED_WORK(&rot->pool_work, rot_pool_work);
	rot->irq.irq = rot_irq;
	rot->irq.irqmask = hw->irqmask;

	rot->ctl = mdp5_ctlm_reserve(mdp5_kms->ctlm, hw->ctl);
	if (!rot->ctl)
		return ERR_PTR(-EBUSY);

	if (mdp5_kms->smp) {
		/* One block for each plane, whatever the size of the image */
		ret = mdp5_smp_reserve(mdp5_kms->smp, hw->pipe, 0x0101);
		if (ret)
			return ERR_PTR(ret);
	}

	rot->wq = alloc_ordered_workqueue("mdp5_rot", WQ_HIGHPRI);
	if (!rot->wq)
		return ERR_PTR(-ENOMEM);

	return rot;
}
