// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-4-4.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v4.4
 *
 * VFE 4.4 (MSM8992) has the register map of VFE 4.1, with two instances that
 * share a bus interface (VBIF) and a larger line buffer.  What differs from
 * VFE 4.1 comes from the vendor msm_isp44 driver.
 *
 * Only the raw outputs (RDI) are supported.
 *
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 * Copyright (C) 2015-2018 Linaro Ltd.
 */

#include <linux/bitfield.h>
#include <linux/interrupt.h>
#include <linux/io.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-gen1.h"
#include "camss-vfe-vbif.h"

#define VFE_0_GLOBAL_RESET_CMD		0x00c
#define VFE_0_GLOBAL_RESET_CMD_CORE	BIT(0)
#define VFE_0_GLOBAL_RESET_CMD_CAMIF	BIT(1)
#define VFE_0_GLOBAL_RESET_CMD_BUS	BIT(2)
#define VFE_0_GLOBAL_RESET_CMD_BUS_BDG	BIT(3)
#define VFE_0_GLOBAL_RESET_CMD_REGISTER	BIT(4)
#define VFE_0_GLOBAL_RESET_CMD_TIMER	BIT(5)
#define VFE_0_GLOBAL_RESET_CMD_PM	BIT(6)
#define VFE_0_GLOBAL_RESET_CMD_BUS_MISR	BIT(7)
#define VFE_0_GLOBAL_RESET_CMD_TESTGEN	BIT(8)

#define VFE_0_IRQ_CMD			0x024
#define VFE_0_IRQ_CMD_GLOBAL_CLEAR	BIT(0)

/* The mask, clear and status registers have the same bits */
#define VFE_0_IRQ_MASK_0		0x028
#define VFE_0_IRQ_MASK_1		0x02c
#define VFE_0_IRQ_CLEAR_0		0x030
#define VFE_0_IRQ_CLEAR_1		0x034
#define VFE_0_IRQ_STATUS_0		0x038
#define VFE_0_IRQ_STATUS_1		0x03c

#define VFE_0_IRQ_0_RDIn_REG_UPDATE(n)			BIT((n) + 5)
#define VFE_0_IRQ_0_IMAGE_MASTER_n_PING_PONG(n)		BIT((n) + 8)
#define VFE_0_IRQ_0_RESET_ACK				BIT(31)
#define VFE_0_IRQ_1_VIOLATION				BIT(7)
#define VFE_0_IRQ_1_BUS_BDG_HALT_ACK			BIT(8)
#define VFE_0_IRQ_1_IMAGE_MASTER_n_BUS_OVERFLOW(n)	BIT((n) + 9)
#define VFE_0_IRQ_1_RDIn_SOF(n)				BIT((n) + 29)

#define VFE_0_VIOLATION_STATUS		0x048

#define VFE_0_BUS_CMD			0x04c
#define VFE_0_BUS_CMD_Mx_RLD_CMD(x)	BIT(x)

#define VFE_0_BUS_CFG			0x050
#define VFE_0_BUS_CFG_DEFAULT		0x10000001

#define VFE_0_BUS_XBAR_CFG_x(x)		(0x058 + 0x4 * ((x) / 2))
#define VFE_0_BUS_XBAR_CFG_x_SHIFT(x)	((x) % 2 ? 16 : 0)
#define VFE_0_BUS_XBAR_CFG_x_M_SINGLE_STREAM_SEL	GENMASK(11, 8)
#define VFE_0_BUS_XBAR_CFG_x_M_SINGLE_STREAM_SEL_RDIn(n)	(5 + (n))

#define VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(n)		(0x06c + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_WR_PATH		BIT(0)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_FRM_BASED	BIT(1)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_PING_ADDR(n)	(0x070 + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_PONG_ADDR(n)	(0x074 + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_ADDR_CFG(n)		(0x078 + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_ADDR_CFG_FRM_DROP_PER	GENMASK(6, 2)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG(n)		(0x07c + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG_OFFSET_SHIFT	16
#define VFE_0_BUS_IMAGE_MASTER_n_WR_IMAGE_SIZE(n)	(0x080 + 0x24 * (n))
/* Words per line, the lines less one (12 low bits, then 2 high ones), burst */
#define VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(n)	(0x084 + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_WPL	GENMASK(31, 16)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_LINES	GENMASK(15, 4)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_LINES_HI	GENMASK(3, 2)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_BURST	GENMASK(1, 0)
#define VFE_0_BUS_IMAGE_MASTER_n_WR_FRAMEDROP_PATTERN(n)	\
							(0x088 + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_IRQ_SUBSAMPLE_PATTERN(n)	\
							(0x08c + 0x24 * (n))
#define VFE_0_BUS_IMAGE_MASTER_n_WR_IRQ_SUBSAMPLE_PATTERN_DEF	0xffffffff

#define VFE_0_BUS_PING_PONG_STATUS	0x268

#define VFE_0_BUS_BDG_CMD		0x2c0
#define VFE_0_BUS_BDG_CMD_HALT_REQ	1

#define VFE_0_BUS_BDG_QOS_CFG(n)	(0x2c4 + 0x4 * (n))
#define VFE_0_BUS_BDG_QOS_CFG_NUM	8
#define VFE_0_BUS_BDG_QOS_CFG_DEF	0xaaa9aaa9
#define VFE_0_BUS_BDG_QOS_CFG_7_VFE0	0x0001aaa9

#define VFE_0_BUS_BDG_DS_CFG(n)		(0xbd8 + 0x4 * (n))
#define VFE_0_BUS_BDG_DS_CFG_NUM	17
#define VFE_0_BUS_BDG_DS_CFG_DEF	0xcccc1111
#define VFE_0_BUS_BDG_DS_CFG_16		0x00000103

#define VFE_0_RDI_CFG_x(x)		(0x2e8 + (0x4 * (x)))
#define VFE_0_RDI_CFG_x_RDI_STREAM_SEL		GENMASK(31, 28)
#define VFE_0_RDI_CFG_x_RDI_M0_SEL		GENMASK(7, 4)
#define VFE_0_RDI_CFG_x_RDI_EN_BIT		BIT(2)
#define VFE_0_RDI_CFG_x_MIPI_EN_BITS		0x3
/* In the register of RDI 0, for all of them */
#define VFE_0_RDI_CFG_0_RDI_Mr_FRAME_BASED_EN(r)	BIT(16 + (r))

#define VFE_0_REG_UPDATE			0x378
#define VFE_0_REG_UPDATE_RDIn(n)		BIT(1 + (n))

#define VFE_0_CGC_OVERRIDE_1			0x974
#define VFE_0_CGC_OVERRIDE_1_IMAGE_Mx_CGC_OVERRIDE(x)	BIT(x)

/*
 * Line buffer words, the same for both instances. The statistics engines
 * have the last 520. The rest goes in equal slices to the write masters that
 * the driver uses, because lines start and stop on their own and a slice must
 * not depend on what else is running.
 */
#define MSM_VFE_UB_WORDS_IMAGE		1528

static u16 vfe_get_ub_size(u8 vfe_id)
{
	return MSM_VFE_UB_WORDS_IMAGE;
}

static inline void vfe_reg_clr(struct vfe_device *vfe, u32 reg, u32 clr_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits & ~clr_bits, vfe->base + reg);
}

static inline void vfe_reg_set(struct vfe_device *vfe, u32 reg, u32 set_bits)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed(bits | set_bits, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	u32 reset_bits = VFE_0_GLOBAL_RESET_CMD_TESTGEN		|
			 VFE_0_GLOBAL_RESET_CMD_BUS_MISR	|
			 VFE_0_GLOBAL_RESET_CMD_PM		|
			 VFE_0_GLOBAL_RESET_CMD_TIMER		|
			 VFE_0_GLOBAL_RESET_CMD_REGISTER	|
			 VFE_0_GLOBAL_RESET_CMD_BUS_BDG		|
			 VFE_0_GLOBAL_RESET_CMD_BUS		|
			 VFE_0_GLOBAL_RESET_CMD_CAMIF		|
			 VFE_0_GLOBAL_RESET_CMD_CORE;

	writel_relaxed(VFE_0_IRQ_0_RESET_ACK, vfe->base + VFE_0_IRQ_MASK_0);

	/* Enforce barrier between IRQ mask setup and global reset */
	wmb();
	writel_relaxed(reset_bits, vfe->base + VFE_0_GLOBAL_RESET_CMD);
}

static void vfe_halt_request(struct vfe_device *vfe)
{
	writel_relaxed(VFE_0_BUS_BDG_CMD_HALT_REQ,
		       vfe->base + VFE_0_BUS_BDG_CMD);
}

static void vfe_halt_clear(struct vfe_device *vfe)
{
	writel_relaxed(0x0, vfe->base + VFE_0_BUS_BDG_CMD);
}

static void vfe_wm_enable(struct vfe_device *vfe, u8 wm, u8 enable)
{
	if (enable)
		vfe_reg_set(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_WR_PATH);
	else
		vfe_reg_clr(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_WR_PATH);
}

/* Size of the buffer of a write master, in 64 bit words */
static u32 vfe_wm_buffer_cfg(u32 bytesperline, u32 lines)
{
	return FIELD_PREP(VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_WPL,
			  DIV_ROUND_UP(bytesperline, 8)) |
	       FIELD_PREP(VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_LINES,
			  (lines - 1) & 0xfff) |
	       FIELD_PREP(VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_LINES_HI,
			  ((lines - 1) >> 12) & 0x3) |
	       FIELD_PREP(VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG_BURST, 3);
}

static void vfe_wm_frame_based(struct vfe_device *vfe, u8 wm, u8 enable)
{
	enum vfe_line_id id = vfe->wm_output_map[wm];
	const struct v4l2_pix_format_mplane *pix;
	u32 val = 0;

	if (enable && id >= VFE_LINE_RDI0 && id < vfe->res->line_num) {
		pix = &vfe->line[id].video_out.active_fmt.fmt.pix_mp;
		if (pix->height)
			val = vfe_wm_buffer_cfg(pix->plane_fmt[0].bytesperline,
						pix->height);
	}
	writel_relaxed(val, vfe->base +
		       VFE_0_BUS_IMAGE_MASTER_n_WR_BUFFER_CFG(wm));

	if (enable)
		vfe_reg_set(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_FRM_BASED);
	else
		vfe_reg_clr(vfe, VFE_0_BUS_IMAGE_MASTER_n_WR_CFG(wm),
			    VFE_0_BUS_IMAGE_MASTER_n_WR_CFG_FRM_BASED);
}

static void vfe_wm_set_framedrop_period(struct vfe_device *vfe, u8 wm, u8 per)
{
	u32 reg;

	reg = readl_relaxed(vfe->base +
			    VFE_0_BUS_IMAGE_MASTER_n_WR_ADDR_CFG(wm));

	FIELD_MODIFY(VFE_0_BUS_IMAGE_MASTER_n_WR_ADDR_CFG_FRM_DROP_PER, &reg,
		     per);

	writel_relaxed(reg,
		       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_ADDR_CFG(wm));
}

static void vfe_wm_set_framedrop_pattern(struct vfe_device *vfe, u8 wm,
					 u32 pattern)
{
	writel_relaxed(pattern,
	       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_FRAMEDROP_PATTERN(wm));
}

/* Every write master owns slice wm, whatever split the caller proposes */
static void vfe_wm_set_ub_cfg(struct vfe_device *vfe, u8 wm,
			      u16 offset, u16 depth)
{
	u32 slice = MSM_VFE_UB_WORDS_IMAGE / vfe->res->wm_num;
	u32 reg;

	reg = (slice * wm) << VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG_OFFSET_SHIFT |
	      (slice - 1);
	writel_relaxed(reg, vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_UB_CFG(wm));
}

static void vfe_bus_reload_wm(struct vfe_device *vfe, u8 wm)
{
	/* Enforce barrier between any outstanding register write */
	wmb();

	writel_relaxed(VFE_0_BUS_CMD_Mx_RLD_CMD(wm), vfe->base + VFE_0_BUS_CMD);

	/* Use barrier to make sure bus reload is issued before anything else */
	wmb();
}

static void vfe_wm_set_ping_addr(struct vfe_device *vfe, u8 wm, u32 addr)
{
	writel_relaxed(addr,
		       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_PING_ADDR(wm));
}

static void vfe_wm_set_pong_addr(struct vfe_device *vfe, u8 wm, u32 addr)
{
	writel_relaxed(addr,
		       vfe->base + VFE_0_BUS_IMAGE_MASTER_n_WR_PONG_ADDR(wm));
}

static int vfe_wm_get_ping_pong_status(struct vfe_device *vfe, u8 wm)
{
	u32 reg;

	reg = readl_relaxed(vfe->base + VFE_0_BUS_PING_PONG_STATUS);

	return (reg >> wm) & 0x1;
}

static void vfe_wm_set_subsample(struct vfe_device *vfe, u8 wm)
{
	writel_relaxed(VFE_0_BUS_IMAGE_MASTER_n_WR_IRQ_SUBSAMPLE_PATTERN_DEF,
		       vfe->base +
		       VFE_0_BUS_IMAGE_MASTER_n_WR_IRQ_SUBSAMPLE_PATTERN(wm));
}

static void vfe_bus_enable_wr_if(struct vfe_device *vfe, u8 enable)
{
	writel_relaxed(enable ? VFE_0_BUS_CFG_DEFAULT : 0,
		       vfe->base + VFE_0_BUS_CFG);
}

static void vfe_bus_connect_wm_to_rdi(struct vfe_device *vfe, u8 wm,
				      enum vfe_line_id id)
{
	u32 xbar = FIELD_PREP(VFE_0_BUS_XBAR_CFG_x_M_SINGLE_STREAM_SEL,
			      VFE_0_BUS_XBAR_CFG_x_M_SINGLE_STREAM_SEL_RDIn(id));

	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(0), VFE_0_RDI_CFG_x_MIPI_EN_BITS |
		    VFE_0_RDI_CFG_0_RDI_Mr_FRAME_BASED_EN(id));

	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(id), VFE_0_RDI_CFG_x_RDI_EN_BIT |
		    FIELD_PREP(VFE_0_RDI_CFG_x_RDI_STREAM_SEL, 3 * id));

	vfe_reg_clr(vfe, VFE_0_BUS_XBAR_CFG_x(wm),
		    0xffff << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
	vfe_reg_set(vfe, VFE_0_BUS_XBAR_CFG_x(wm),
		    xbar << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
}

static void vfe_bus_disconnect_wm_from_rdi(struct vfe_device *vfe, u8 wm,
					   enum vfe_line_id id)
{
	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(0),
		    VFE_0_RDI_CFG_0_RDI_Mr_FRAME_BASED_EN(id));
	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(id), VFE_0_RDI_CFG_x_RDI_EN_BIT);
	vfe_reg_clr(vfe, VFE_0_BUS_XBAR_CFG_x(wm),
		    0xffff << VFE_0_BUS_XBAR_CFG_x_SHIFT(wm));
}

static void vfe_set_rdi_cid(struct vfe_device *vfe, enum vfe_line_id id, u8 cid)
{
	vfe_reg_clr(vfe, VFE_0_RDI_CFG_x(id), VFE_0_RDI_CFG_x_RDI_M0_SEL);
	vfe_reg_set(vfe, VFE_0_RDI_CFG_x(id),
		    FIELD_PREP(VFE_0_RDI_CFG_x_RDI_M0_SEL, cid));
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	vfe->reg_update |= VFE_0_REG_UPDATE_RDIn(line_id);

	/* Enforce barrier between line update and commit */
	wmb();
	writel_relaxed(vfe->reg_update, vfe->base + VFE_0_REG_UPDATE);

	/* Make sure register update is issued before further reg writes */
	wmb();
}

static void vfe_reg_update_clear(struct vfe_device *vfe,
				 enum vfe_line_id line_id)
{
	vfe->reg_update &= ~VFE_0_REG_UPDATE_RDIn(line_id);
}

static void vfe_enable_irq_wm_line(struct vfe_device *vfe, u8 wm,
				   enum vfe_line_id line_id, u8 enable)
{
	u32 irq_en0 = VFE_0_IRQ_0_IMAGE_MASTER_n_PING_PONG(wm) |
		      VFE_0_IRQ_0_RDIn_REG_UPDATE(line_id);
	u32 irq_en1 = VFE_0_IRQ_1_IMAGE_MASTER_n_BUS_OVERFLOW(wm) |
		      VFE_0_IRQ_1_RDIn_SOF(line_id);

	if (enable) {
		vfe_reg_set(vfe, VFE_0_IRQ_MASK_0, irq_en0);
		vfe_reg_set(vfe, VFE_0_IRQ_MASK_1, irq_en1);
	} else {
		vfe_reg_clr(vfe, VFE_0_IRQ_MASK_0, irq_en0);
		vfe_reg_clr(vfe, VFE_0_IRQ_MASK_1, irq_en1);
	}
}

static void vfe_enable_irq_common(struct vfe_device *vfe)
{
	vfe_reg_set(vfe, VFE_0_IRQ_MASK_0, VFE_0_IRQ_0_RESET_ACK);
	vfe_reg_set(vfe, VFE_0_IRQ_MASK_1, VFE_0_IRQ_1_VIOLATION |
					   VFE_0_IRQ_1_BUS_BDG_HALT_ACK);
}

static void vfe_set_qos(struct vfe_device *vfe)
{
	unsigned int i;
	u32 val;
	int ret;

	for (i = 0; i < VFE_0_BUS_BDG_QOS_CFG_NUM; i++) {
		val = VFE_0_BUS_BDG_QOS_CFG_DEF;
		if (i == VFE_0_BUS_BDG_QOS_CFG_NUM - 1 && vfe->id == 0)
			val = VFE_0_BUS_BDG_QOS_CFG_7_VFE0;
		writel_relaxed(val, vfe->base + VFE_0_BUS_BDG_QOS_CFG(i));
	}

	if (vfe->res->has_vbif) {
		ret = vfe_vbif_apply_settings(vfe);
		if (ret < 0)
			dev_err_ratelimited(vfe->camss->dev,
					    "VFE: VBIF error %d\n", ret);
	}
}

static void vfe_set_ds(struct vfe_device *vfe)
{
	unsigned int i;

	for (i = 0; i < VFE_0_BUS_BDG_DS_CFG_NUM - 1; i++)
		writel_relaxed(VFE_0_BUS_BDG_DS_CFG_DEF,
			       vfe->base + VFE_0_BUS_BDG_DS_CFG(i));
	writel_relaxed(VFE_0_BUS_BDG_DS_CFG_16,
		       vfe->base + VFE_0_BUS_BDG_DS_CFG(i));
}

static void vfe_set_cgc_override(struct vfe_device *vfe, u8 wm, u8 enable)
{
	u32 val = VFE_0_CGC_OVERRIDE_1_IMAGE_Mx_CGC_OVERRIDE(wm);

	if (enable)
		vfe_reg_set(vfe, VFE_0_CGC_OVERRIDE_1, val);
	else
		vfe_reg_clr(vfe, VFE_0_CGC_OVERRIDE_1, val);

	/* The clock has to run before the write master is programmed */
	wmb();
}

static void vfe_isr_read(struct vfe_device *vfe, u32 *value0, u32 *value1)
{
	*value0 = readl_relaxed(vfe->base + VFE_0_IRQ_STATUS_0);
	*value1 = readl_relaxed(vfe->base + VFE_0_IRQ_STATUS_1);

	writel_relaxed(*value0, vfe->base + VFE_0_IRQ_CLEAR_0);
	writel_relaxed(*value1, vfe->base + VFE_0_IRQ_CLEAR_1);

	/* Enforce barrier between local & global IRQ clear */
	wmb();
	writel_relaxed(VFE_0_IRQ_CMD_GLOBAL_CLEAR, vfe->base + VFE_0_IRQ_CMD);
}

static void vfe_violation_read(struct vfe_device *vfe)
{
	u32 violation = readl_relaxed(vfe->base + VFE_0_VIOLATION_STATUS);

	pr_err_ratelimited("VFE: violation = 0x%08x\n", violation);
}

/*
 * vfe_isr - VFE module interrupt handler
 * @irq: Interrupt line
 * @dev: VFE device
 *
 * Return IRQ_HANDLED on success
 */
static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 value0, value1;
	int i;

	vfe->res->hw_ops->isr_read(vfe, &value0, &value1);

	/* The status registers also latch events that are masked off */
	value0 &= readl_relaxed(vfe->base + VFE_0_IRQ_MASK_0);
	value1 &= readl_relaxed(vfe->base + VFE_0_IRQ_MASK_1);

	dev_dbg(vfe->camss->dev, "VFE: status0 = 0x%08x, status1 = 0x%08x\n",
		value0, value1);

	if (value0 & VFE_0_IRQ_0_RESET_ACK)
		vfe->isr_ops.reset_ack(vfe);

	if (value1 & VFE_0_IRQ_1_VIOLATION)
		vfe->res->hw_ops->violation_read(vfe);

	if (value1 & VFE_0_IRQ_1_BUS_BDG_HALT_ACK)
		vfe->isr_ops.halt_ack(vfe);

	for (i = VFE_LINE_RDI0; i < vfe->res->line_num; i++)
		if (value0 & VFE_0_IRQ_0_RDIn_REG_UPDATE(i))
			vfe->isr_ops.reg_update(vfe, i);

	for (i = VFE_LINE_RDI0; i <= VFE_LINE_RDI2; i++)
		if (value1 & VFE_0_IRQ_1_RDIn_SOF(i))
			vfe->isr_ops.sof(vfe, i);

	for (i = 0; i < vfe->res->wm_num; i++)
		if (value0 & VFE_0_IRQ_0_IMAGE_MASTER_n_PING_PONG(i))
			vfe->isr_ops.wm_done(vfe, i);

	return IRQ_HANDLED;
}

static const struct vfe_hw_ops_gen1 vfe_ops_gen1_4_4 = {
	.bus_connect_wm_to_rdi = vfe_bus_connect_wm_to_rdi,
	.bus_disconnect_wm_from_rdi = vfe_bus_disconnect_wm_from_rdi,
	.bus_enable_wr_if = vfe_bus_enable_wr_if,
	.bus_reload_wm = vfe_bus_reload_wm,
	.enable_irq_common = vfe_enable_irq_common,
	.enable_irq_wm_line = vfe_enable_irq_wm_line,
	.get_ub_size = vfe_get_ub_size,
	.halt_clear = vfe_halt_clear,
	.halt_request = vfe_halt_request,
	.set_cgc_override = vfe_set_cgc_override,
	.set_ds = vfe_set_ds,
	.set_qos = vfe_set_qos,
	.set_rdi_cid = vfe_set_rdi_cid,
	.wm_enable = vfe_wm_enable,
	.wm_frame_based = vfe_wm_frame_based,
	.wm_get_ping_pong_status = vfe_wm_get_ping_pong_status,
	.wm_set_framedrop_pattern = vfe_wm_set_framedrop_pattern,
	.wm_set_framedrop_period = vfe_wm_set_framedrop_period,
	.wm_set_ping_addr = vfe_wm_set_ping_addr,
	.wm_set_pong_addr = vfe_wm_set_pong_addr,
	.wm_set_subsample = vfe_wm_set_subsample,
	.wm_set_ub_cfg = vfe_wm_set_ub_cfg,
};

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->isr_ops = vfe_isr_ops_gen1;
	vfe->ops_gen1 = &vfe_ops_gen1_4_4;
	vfe->video_ops = vfe_video_ops_gen1;
}

const struct vfe_hw_ops vfe_ops_4_4 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr_read = vfe_isr_read,
	.isr = vfe_isr,
	.pm_domain_off = vfe_pm_domain_off,
	.pm_domain_on = vfe_pm_domain_on,
	.reg_update_clear = vfe_reg_update_clear,
	.reg_update = vfe_reg_update,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_gen1_disable,
	.vfe_enable = vfe_gen1_enable,
	.vfe_halt = vfe_gen1_halt,
	.violation_read = vfe_violation_read,
};
