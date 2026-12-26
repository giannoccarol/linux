// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015, The Linux Foundation. All rights reserved.
 */

#include <drm/drm_crtc.h>
#include <drm/drm_probe_helper.h>

#include "mdp5_kms.h"

#ifdef CONFIG_DRM_MSM_DSI

static struct mdp5_kms *get_kms(struct drm_encoder *encoder)
{
	struct msm_drm_private *priv = encoder->dev->dev_private;
	return to_mdp5_kms(to_mdp_kms(priv->kms));
}

/*
 * The ping-pong blocks that feed the panel: those of the mixers and, where the
 * picture of a single mixer is split between two links, the one of the second
 * link. That one needs the same tear check, or it starves its link.
 */
static unsigned int cmd_encoder_pingpongs(struct drm_encoder *encoder, int pp[3])
{
	const struct mdp5_cfg_hw *hw = mdp5_cfg_get_hw_config(get_kms(encoder)->cfg);
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);
	unsigned int n = 0;

	if (pipeline->mixer && pipeline->mixer->pp >= 0)
		pp[n++] = pipeline->mixer->pp;
	if (pipeline->r_mixer && pipeline->r_mixer->pp >= 0)
		pp[n++] = pipeline->r_mixer->pp;
	if (hw->pp_split.ppb_ctl)
		pp[n++] = hw->pp_split.ppb_pp;

	return n;
}

#define VSYNC_CLK_RATE 19200000
static int pingpong_tearcheck_setup(struct drm_encoder *encoder,
				    struct drm_display_mode *mode)
{
	struct mdp5_kms *mdp5_kms = get_kms(encoder);
	struct device *dev = encoder->dev->dev;
	u32 total_lines, vclks_line, cfg;
	long vsync_clk_speed;
	unsigned int num;
	int pps[3];

	if (IS_ERR_OR_NULL(mdp5_kms->vsync_clk)) {
		DRM_DEV_ERROR(dev, "vsync_clk is not initialized\n");
		return -EINVAL;
	}

	total_lines = mode->vtotal * drm_mode_vrefresh(mode);
	if (!total_lines) {
		DRM_DEV_ERROR(dev, "%s: vtotal(%d) or vrefresh(%d) is 0\n",
			      __func__, mode->vtotal, drm_mode_vrefresh(mode));
		return -EINVAL;
	}

	vsync_clk_speed = clk_round_rate(mdp5_kms->vsync_clk, VSYNC_CLK_RATE);
	if (vsync_clk_speed <= 0) {
		DRM_DEV_ERROR(dev, "vsync_clk round rate failed %ld\n",
							vsync_clk_speed);
		return -EINVAL;
	}
	vclks_line = vsync_clk_speed / total_lines;

	cfg = MDP5_PP_SYNC_CONFIG_VSYNC_COUNTER_EN
		| MDP5_PP_SYNC_CONFIG_VSYNC_IN_EN;
	cfg |= MDP5_PP_SYNC_CONFIG_VSYNC_COUNT(vclks_line);

	/* The panel's TE signal reloads the line counter before it wraps */

	num = cmd_encoder_pingpongs(encoder, pps);
	for (unsigned int i = 0; i < num; i++) {
		int pp = pps[i];

		mdp5_write(mdp5_kms, REG_MDP5_PP_SYNC_CONFIG_VSYNC(pp), cfg);
		mdp5_write(mdp5_kms,
			REG_MDP5_PP_SYNC_CONFIG_HEIGHT(pp), 0xfff0);
		mdp5_write(mdp5_kms,
			REG_MDP5_PP_VSYNC_INIT_VAL(pp), mode->vdisplay);
		mdp5_write(mdp5_kms, REG_MDP5_PP_RD_PTR_IRQ(pp), mode->vdisplay + 1);
		mdp5_write(mdp5_kms, REG_MDP5_PP_START_POS(pp), mode->vdisplay);
		mdp5_write(mdp5_kms, REG_MDP5_PP_SYNC_THRESH(pp),
				MDP5_PP_SYNC_THRESH_START(4) |
				MDP5_PP_SYNC_THRESH_CONTINUE(4));
		mdp5_write(mdp5_kms, REG_MDP5_PP_SYNC_WRCOUNT(pp),
				MDP5_PP_SYNC_WRCOUNT_LINE_COUNT(mode->vdisplay + 4 + 1));
		mdp5_write(mdp5_kms, REG_MDP5_PP_AUTOREFRESH_CONFIG(pp), 0x0);
	}

	return 0;
}

static int pingpong_tearcheck_enable(struct drm_encoder *encoder)
{
	struct mdp5_kms *mdp5_kms = get_kms(encoder);
	unsigned int num;
	int pps[3];
	int ret;

	ret = clk_set_rate(mdp5_kms->vsync_clk,
		clk_round_rate(mdp5_kms->vsync_clk, VSYNC_CLK_RATE));
	if (ret) {
		DRM_DEV_ERROR(encoder->dev->dev,
			"vsync_clk clk_set_rate failed, %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(mdp5_kms->vsync_clk);
	if (ret) {
		DRM_DEV_ERROR(encoder->dev->dev,
			"vsync_clk clk_prepare_enable failed, %d\n", ret);
		return ret;
	}

	num = cmd_encoder_pingpongs(encoder, pps);
	for (unsigned int i = 0; i < num; i++)
		mdp5_write(mdp5_kms, REG_MDP5_PP_TEAR_CHECK_EN(pps[i]), 1);

	return 0;
}

static void pingpong_tearcheck_disable(struct drm_encoder *encoder)
{
	struct mdp5_kms *mdp5_kms = get_kms(encoder);
	unsigned int num;
	int pps[3];

	num = cmd_encoder_pingpongs(encoder, pps);
	for (unsigned int i = 0; i < num; i++)
		mdp5_write(mdp5_kms, REG_MDP5_PP_TEAR_CHECK_EN(pps[i]), 0);
	clk_disable_unprepare(mdp5_kms->vsync_clk);
}

void mdp5_cmd_encoder_mode_set(struct drm_encoder *encoder,
			       struct drm_display_mode *mode,
			       struct drm_display_mode *adjusted_mode)
{
	mode = adjusted_mode;

	DBG("set mode: " DRM_MODE_FMT, DRM_MODE_ARG(mode));
	pingpong_tearcheck_setup(encoder, mode);
	mdp5_crtc_set_pipeline(encoder->crtc);
}

void mdp5_cmd_encoder_disable(struct drm_encoder *encoder)
{
	struct mdp5_encoder *mdp5_cmd_enc = to_mdp5_encoder(encoder);
	struct mdp5_ctl *ctl = mdp5_cmd_enc->ctl;
	struct mdp5_interface *intf = mdp5_cmd_enc->intf;
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);

	if (WARN_ON(!mdp5_cmd_enc->enabled))
		return;

	pingpong_tearcheck_disable(encoder);

	mdp5_ctl_set_encoder_state(ctl, pipeline, false);
	mdp5_ctl_commit(ctl, pipeline, mdp_ctl_flush_mask_encoder(intf), true);

	mdp5_cmd_enc->enabled = false;
}

void mdp5_cmd_encoder_enable(struct drm_encoder *encoder)
{
	struct mdp5_encoder *mdp5_cmd_enc = to_mdp5_encoder(encoder);
	struct mdp5_ctl *ctl = mdp5_cmd_enc->ctl;
	struct mdp5_interface *intf = mdp5_cmd_enc->intf;
	struct mdp5_pipeline *pipeline = mdp5_crtc_get_pipeline(encoder->crtc);

	if (WARN_ON(mdp5_cmd_enc->enabled))
		return;

	if (pingpong_tearcheck_enable(encoder))
		return;

	mdp5_ctl_commit(ctl, pipeline, mdp_ctl_flush_mask_encoder(intf), true);

	mdp5_ctl_set_encoder_state(ctl, pipeline, true);

	mdp5_cmd_enc->enabled = true;
}
#endif /* CONFIG_DRM_MSM_DSI */
