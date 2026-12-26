/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe-46-isp.h
 *
 * Qualcomm MSM8994 VFE 4.6 and MSM8992 VFE 4.4 ISP parameters nodes
 */
#ifndef QC_MSM_CAMSS_VFE_46_ISP_H
#define QC_MSM_CAMSS_VFE_46_ISP_H

struct v4l2_device;
struct vfe46_isp_hw;
struct vfe_device;

#include <linux/types.h>

extern const struct vfe46_isp_hw vfe46_isp_hw_4_4;
extern const struct vfe46_isp_hw vfe46_isp_hw_4_6;

int vfe46_isp_register(struct vfe_device *vfe, struct v4l2_device *v4l2_dev,
		       const struct vfe46_isp_hw *hw);
void vfe46_isp_unregister(struct vfe_device *vfe);
void vfe46_isp_start(struct vfe_device *vfe);
void vfe46_isp_stop(struct vfe_device *vfe);
void vfe46_isp_stats_irq(struct vfe_device *vfe, u32 status0);
void vfe46_isp_frame_start(struct vfe_device *vfe);

#endif /* QC_MSM_CAMSS_VFE_46_ISP_H */
