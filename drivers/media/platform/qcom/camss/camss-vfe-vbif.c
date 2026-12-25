// SPDX-License-Identifier: GPL-2.0-only
/*
 * camss-vfe-vbif.c
 *
 * Qualcomm MSM Camera Subsystem - VFE VBIF Module
 *
 * Copyright (c) 2025, The Linux Foundation. All rights reserved.
 *
 */

#include <linux/io.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-vbif.h"

#define VBIF_FIXED_SORT_EN	0x30
#define VBIF_FIXED_SORT_SEL0	0x34

/* MSM8992, from the vendor device tree */
static const struct {
	u32 reg;
	u32 val;
} vbif_settings_8x92[] = {
	{ 0x004, 0x00000001 },
	{ 0x0b0, 0x00100000 },
	{ 0x0b4, 0x00001000 },
	{ 0x0b8, 0x10000010 },
	{ 0x0c0, 0x10000010 },
	{ 0x0c4, 0x10100000 },
	{ 0x0c8, 0x00101000 },
	{ 0x124, 0x00000003 },
};

void vfe_vbif_write_reg(struct vfe_device *vfe, u32 reg, u32 val)
{
	writel_relaxed(val, vfe->vbif_base + reg);
}

int vfe_vbif_apply_settings(struct vfe_device *vfe)
{
	unsigned int i;

	if (vfe->camss->res->version == CAMSS_8x92) {
		for (i = 0; i < ARRAY_SIZE(vbif_settings_8x92); i++)
			vfe_vbif_write_reg(vfe, vbif_settings_8x92[i].reg,
					   vbif_settings_8x92[i].val);
		return 0;
	}

	vfe_vbif_write_reg(vfe, VBIF_FIXED_SORT_EN, 0xfff);
	vfe_vbif_write_reg(vfe, VBIF_FIXED_SORT_SEL0, 0x555000);

	return 0;
}
