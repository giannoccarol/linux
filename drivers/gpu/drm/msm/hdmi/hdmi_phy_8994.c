// SPDX-License-Identifier: GPL-2.0-only
/*
 * HDMI PHY and PLL of MSM8992 and MSM8994 (20 nm)
 *
 * The sequences and the settings are those of mdss-hdmi-pll-20nm.c in the
 * Qualcomm 3.10 kernel.
 *
 * Copyright (c) 2012-2015, The Linux Foundation. All rights reserved.
 */

#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/iopoll.h>
#include <linux/math64.h>

#include "hdmi.h"

/* PHY */
#define PHY_CFG					0x00
#define PHY_PD_CTL				0x04
#define PHY_MODE				0x08
#define PHY_TXCAL_CFG0				0x64
#define PHY_STATUS				0xa4
#define  PHY_STATUS_READY			BIT(0)

/* Common block of the serialiser, with the PLL */
#define COM_SYS_CLK_CTRL			0x000
#define COM_PLL_VCOTAIL_EN			0x004
#define COM_CMN_MODE				0x008
#define COM_IE_TRIM				0x00c
#define COM_IP_TRIM				0x010
#define COM_PLL_CNTRL				0x014
#define COM_PLL_PHSEL_CONTROL			0x018
#define COM_IPTAT_TRIM_VCCA_TX_SEL		0x01c
#define COM_PLL_PHSEL_DC			0x020
#define COM_PLL_IP_SETI				0x024
#define COM_CORE_CLK_IN_SYNC_SEL		0x028
#define COM_PLL_BKG_KVCO_CAL_EN			0x02c
#define COM_BIAS_EN_CLKBUFLR_EN			0x030
#define COM_PLL_CP_SETI				0x034
#define COM_PLL_IP_SETP				0x038
#define COM_PLL_CP_SETP				0x03c
#define COM_ATB_SEL1				0x040
#define COM_ATB_SEL2				0x044
#define COM_SYSCLK_EN_SEL_TXBAND		0x048
#define COM_RESETSM_CNTRL			0x04c
#define COM_RESETSM_CNTRL2			0x050
#define COM_KVCO_CODE				0x074
#define COM_PLLLOCK_CMP1			0x090
#define COM_PLLLOCK_CMP2			0x094
#define COM_PLLLOCK_CMP3			0x098
#define COM_PLLLOCK_CMP_EN			0x09c
#define COM_BGTC				0x0a0
#define COM_PLL_TEST_UPDN			0x0a4
#define COM_PLL_VCO_TUNE			0x0a8
#define COM_DEC_START1				0x0ac
#define COM_PLL_AMP_OS				0x0b0
#define COM_SSC_EN_CENTER			0x0b4
#define COM_RES_CODE_UP				0x0d0
#define COM_RES_CODE_DN				0x0d4
#define COM_RES_CODE_START_SEG1			0x0e0
#define COM_RES_CODE_START_SEG2			0x0e4
#define COM_RES_CODE_CAL_CSR			0x0e8
#define COM_RES_TRIM_CONTROL			0x0f0
#define COM_RES_TRIM_EN_VCOCALDONE		0x0f8
#define COM_FAUX_EN				0x0fc
#define COM_DIV_FRAC_START1			0x100
#define COM_DIV_FRAC_START2			0x104
#define COM_DIV_FRAC_START3			0x108
#define COM_DEC_START2				0x10c
#define COM_PLL_RXTXEPCLK_EN			0x110
#define COM_PLL_CRCTRL				0x114
#define COM_RESET_SM				0x150
#define  COM_RESET_SM_READY			BIT(6)

/* The four lanes of the serialiser */
#define TX_LANES				4
#define TX_LANE(n)				(0x400 + (n) * 0x200)
#define TX_CLKBUF_ENABLE			0x04
#define TX_EMP_POST1_LVL			0x08
#define TX_DRV_LVL				0x0c
#define TX_HIGHZ_TRANSCEIVEREN_BIAS_DRVR_EN	0x2c
#define TX_PARRATE_REC_DETECT_IDLE_EN		0x30
#define TX_TRAN_DRVR_EMP_EN			0x80
#define TX_INTERFACE_MODE			0x84
#define TX_VMODE_CTRL1				0x94
#define TX_VMODE_CTRL2				0x98
#define TX_VMODE_CTRL3				0x9c
#define TX_VMODE_CTRL5				0xa4
#define TX_VMODE_CTRL6				0xa8

#define VCO_MIN_RATE				160000000UL
#define TMDS_MIN_RATE				25000000UL
/* The transmitter is an HDMI 1.4 one */
#define TMDS_MAX_RATE				340000000UL

struct hdmi_pll_8994 {
	struct platform_device *pdev;
	struct clk_hw clk_hw;
	void __iomem *mmio;
	unsigned long rate;
};

#define hw_clk_to_pll(x) container_of(x, struct hdmi_pll_8994, clk_hw)

static inline struct hdmi_phy *pll_get_phy(struct hdmi_pll_8994 *pll)
{
	return platform_get_drvdata(pll->pdev);
}

static inline void pll_write(struct hdmi_pll_8994 *pll, u32 reg, u32 data)
{
	writel(data, pll->mmio + reg);
}

static inline void tx_write(struct hdmi_pll_8994 *pll, int lane, u32 reg, u32 data)
{
	writel(data, pll->mmio + TX_LANE(lane) + reg);
}

/*
 * The VCO runs at five times the clock it is asked for, itself the TMDS clock
 * times a power of two, and counts periods of the crystal twice over: the
 * divider has 8 bits and 20 more of fraction.
 */
static void hdmi_8994_pll_dividers(struct hdmi_pll_8994 *pll, unsigned long vco,
				   unsigned long ref)
{
	u64 ratio = div_u64((u64)vco * 10, 2);
	u32 dec, frac, cmp;
	u64 rem;

	dec = div64_u64_rem(ratio, ref, &rem);
	frac = div_u64(rem << 20, ref);
	/* Cycles of the VCO, over ten, in 2048 of the reference */
	cmp = div_u64(ratio * 2048, 10 * ref) - 1;

	pll_write(pll, COM_DIV_FRAC_START1, 0x80 | (frac & 0x7f));
	pll_write(pll, COM_DIV_FRAC_START2, 0x80 | ((frac >> 7) & 0x7f));
	pll_write(pll, COM_DIV_FRAC_START3, 0x40 | ((frac >> 14) & 0x3f));
	pll_write(pll, COM_DEC_START1, 0x80 | (dec & 0x7f));
	pll_write(pll, COM_DEC_START2, 0x02 | ((dec >> 7) & 0x01));
	pll_write(pll, COM_PLLLOCK_CMP1, cmp & 0xff);
	pll_write(pll, COM_PLLLOCK_CMP2, (cmp >> 8) & 0xff);
	pll_write(pll, COM_PLLLOCK_CMP3, (cmp >> 16) & 0xff);
}

static void hdmi_8994_pll_setup(struct hdmi_pll_8994 *pll, unsigned long parent_rate)
{
	struct hdmi_phy *phy = pll_get_phy(pll);
	const unsigned long rate = pll->rate;
	const bool fast = rate >= 74000000;
	unsigned long vco = rate;
	unsigned int band = 0;
	int i;

	while (vco < VCO_MIN_RATE) {
		vco *= 2;
		band++;
	}

	hdmi_phy_write(phy, PHY_PD_CTL, 0x00);
	usleep_range(1000, 1500);

	hdmi_phy_write(phy, PHY_PD_CTL, 0x1f);
	hdmi_phy_write(phy, PHY_CFG, 0x01);
	usleep_range(1000, 1500);
	hdmi_phy_write(phy, PHY_CFG, 0x07);
	usleep_range(1000, 1500);
	hdmi_phy_write(phy, PHY_CFG, 0x05);
	usleep_range(1000, 1500);

	pll_write(pll, COM_SYS_CLK_CTRL, 0x42);
	pll_write(pll, COM_PLL_VCOTAIL_EN, 0x03);
	pll_write(pll, COM_CMN_MODE, 0x00);
	pll_write(pll, COM_IE_TRIM, 0x00);
	pll_write(pll, COM_IP_TRIM, 0x00);
	pll_write(pll, COM_PLL_CNTRL, 0x01);
	pll_write(pll, COM_PLL_PHSEL_CONTROL, 0x04);
	pll_write(pll, COM_IPTAT_TRIM_VCCA_TX_SEL, rate > 148500000 ? 0x80 : 0xc0);
	pll_write(pll, COM_PLL_PHSEL_DC, 0x00);
	pll_write(pll, COM_CORE_CLK_IN_SYNC_SEL, 0x00);
	pll_write(pll, COM_PLL_BKG_KVCO_CAL_EN, 0x00);
	pll_write(pll, COM_BIAS_EN_CLKBUFLR_EN, 0x0f);
	pll_write(pll, COM_ATB_SEL1, 0x00);
	pll_write(pll, COM_ATB_SEL2, 0x00);
	pll_write(pll, COM_SYSCLK_EN_SEL_TXBAND, 0x4a + (0x10 * band));
	pll_write(pll, COM_KVCO_CODE, 0x30);
	pll_write(pll, COM_BGTC, 0x0f);
	pll_write(pll, COM_PLL_TEST_UPDN, 0x00);
	pll_write(pll, COM_PLL_VCO_TUNE, 0x00);
	pll_write(pll, COM_PLL_AMP_OS, 0x00);
	pll_write(pll, COM_SSC_EN_CENTER, 0x00);
	pll_write(pll, COM_RES_CODE_UP, 0x00);
	pll_write(pll, COM_RES_CODE_DN, 0x00);
	pll_write(pll, COM_RES_CODE_CAL_CSR, 0x77);
	pll_write(pll, COM_RES_TRIM_EN_VCOCALDONE, 0x00);
	pll_write(pll, COM_FAUX_EN, 0x00);
	pll_write(pll, COM_PLL_RXTXEPCLK_EN, 0x0e);

	/* Loop bandwidth */
	pll_write(pll, COM_PLL_IP_SETI, 0x01);
	pll_write(pll, COM_PLL_CP_SETI, 0x3f);
	pll_write(pll, COM_PLL_IP_SETP, 0x06);
	pll_write(pll, COM_PLL_CP_SETP, 0x1f);
	pll_write(pll, COM_PLL_CRCTRL, 0xbb);

	hdmi_8994_pll_dividers(pll, vco, parent_rate);
	pll_write(pll, COM_PLLLOCK_CMP_EN, 0x01);

	/* Linear search of the termination */
	pll_write(pll, COM_RES_CODE_START_SEG1, 0x60);
	pll_write(pll, COM_RES_CODE_START_SEG2, 0x60);
	pll_write(pll, COM_RES_TRIM_CONTROL, 0x01);

	pll_write(pll, COM_RESETSM_CNTRL, 0x80);
	pll_write(pll, COM_RESETSM_CNTRL2, 0x07);
	usleep_range(1000, 1500);

	hdmi_phy_write(phy, PHY_MODE, band);

	for (i = 0; i < TX_LANES; i++) {
		tx_write(pll, i, TX_CLKBUF_ENABLE, 0x03);
		tx_write(pll, i, TX_TRAN_DRVR_EMP_EN, 0x03);
		tx_write(pll, i, TX_HIGHZ_TRANSCEIVEREN_BIAS_DRVR_EN, 0x6f);
	}

	/* Lanes 0 and 2 have the settings of the two pairs */
	tx_write(pll, 0, TX_EMP_POST1_LVL, fast ? 0x2f : 0x21);
	hdmi_phy_write(phy, PHY_TXCAL_CFG0, fast ? 0xaf : 0xa1);

	tx_write(pll, 0, TX_VMODE_CTRL1, fast ? 0x0c : 0x04);
	tx_write(pll, 2, TX_VMODE_CTRL1, fast ? 0x0d : 0x05);
	tx_write(pll, 0, TX_DRV_LVL, fast ? 0x1f : 0x11);
	tx_write(pll, 2, TX_DRV_LVL, fast ? 0x1f : 0x11);
	tx_write(pll, 0, TX_VMODE_CTRL2, 0x80);
	tx_write(pll, 2, TX_VMODE_CTRL2, 0x00);
	tx_write(pll, 0, TX_VMODE_CTRL3, fast ? 0x01 : 0x02);
	tx_write(pll, 2, TX_VMODE_CTRL3, fast ? 0x00 : 0x02);
	tx_write(pll, 0, TX_VMODE_CTRL5, fast ? 0x00 : 0xa0);
	tx_write(pll, 2, TX_VMODE_CTRL5, fast ? 0x00 : 0xa0);
	tx_write(pll, 0, TX_VMODE_CTRL6, 0x00);
	tx_write(pll, 2, TX_VMODE_CTRL6, 0x00);

	for (i = 0; i < TX_LANES; i++) {
		tx_write(pll, i, TX_PARRATE_REC_DETECT_IDLE_EN, 0x40);
		tx_write(pll, i, TX_INTERFACE_MODE, 0x00);
	}
}

static int hdmi_8994_pll_set_rate(struct clk_hw *hw, unsigned long rate,
				  unsigned long parent_rate)
{
	/* The PHY is off, and forgets its settings then: they wait for prepare() */
	hw_clk_to_pll(hw)->rate = rate;

	return 0;
}

static int hdmi_8994_pll_prepare(struct clk_hw *hw)
{
	struct hdmi_pll_8994 *pll = hw_clk_to_pll(hw);
	struct hdmi_phy *phy = pll_get_phy(pll);
	u32 status;
	int ret;

	if (!pll->rate)
		return -EINVAL;

	hdmi_8994_pll_setup(pll, clk_hw_get_rate(clk_hw_get_parent(hw)));

	hdmi_phy_write(phy, PHY_CFG, 0x01);
	usleep_range(100, 200);
	hdmi_phy_write(phy, PHY_CFG, 0x03);
	usleep_range(100, 200);
	hdmi_phy_write(phy, PHY_CFG, 0x09);
	usleep_range(100, 200);

	ret = readl_poll_timeout(pll->mmio + COM_RESET_SM, status,
				 status & COM_RESET_SM_READY, 50, 125000);
	if (!ret)
		ret = readl_poll_timeout(phy->mmio + PHY_STATUS, status,
					 status & PHY_STATUS_READY, 50, 125000);
	if (ret) {
		DRM_DEV_ERROR(&pll->pdev->dev, "PLL not locked at %lu Hz\n", pll->rate);
		return ret;
	}

	/* Restart the retiming buffer */
	hdmi_phy_write(phy, PHY_CFG, 0x08);
	usleep_range(100, 200);
	hdmi_phy_write(phy, PHY_CFG, 0x09);
	usleep_range(100, 200);

	return 0;
}

static void hdmi_8994_pll_unprepare(struct clk_hw *hw)
{
	struct hdmi_pll_8994 *pll = hw_clk_to_pll(hw);

	hdmi_phy_write(pll_get_phy(pll), PHY_PD_CTL, 0x00);
	usleep_range(100, 150);
}

static int hdmi_8994_pll_determine_rate(struct clk_hw *hw,
					struct clk_rate_request *req)
{
	req->rate = clamp(req->rate, TMDS_MIN_RATE, TMDS_MAX_RATE);

	return 0;
}

static unsigned long hdmi_8994_pll_recalc_rate(struct clk_hw *hw,
					       unsigned long parent_rate)
{
	/* The registers can't be read with the PHY off */
	return hw_clk_to_pll(hw)->rate;
}

static const struct clk_ops hdmi_8994_pll_ops = {
	.set_rate = hdmi_8994_pll_set_rate,
	.determine_rate = hdmi_8994_pll_determine_rate,
	.recalc_rate = hdmi_8994_pll_recalc_rate,
	.prepare = hdmi_8994_pll_prepare,
	.unprepare = hdmi_8994_pll_unprepare,
};

static const struct clk_init_data pll_init = {
	.name = "hdmipll",
	.ops = &hdmi_8994_pll_ops,
	.parent_data = (const struct clk_parent_data[]){
		{ .fw_name = "xo", .name = "xo_board" },
	},
	.num_parents = 1,
	/* A new rate needs the whole sequence, up to the lock */
	.flags = CLK_SET_RATE_GATE,
};

int msm_hdmi_pll_8994_init(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hdmi_pll_8994 *pll;
	int ret;

	pll = devm_kzalloc(dev, sizeof(*pll), GFP_KERNEL);
	if (!pll)
		return -ENOMEM;

	pll->pdev = pdev;

	pll->mmio = msm_ioremap(pdev, "hdmi_pll");
	if (IS_ERR(pll->mmio)) {
		DRM_DEV_ERROR(dev, "failed to map pll base\n");
		return PTR_ERR(pll->mmio);
	}

	pll->clk_hw.init = &pll_init;

	ret = devm_clk_hw_register(dev, &pll->clk_hw);
	if (ret) {
		DRM_DEV_ERROR(dev, "failed to register pll clock\n");
		return ret;
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pll->clk_hw);
}

static const char * const hdmi_phy_8994_reg_names[] = {
	"vddio",
	"vcca",
};

static const char * const hdmi_phy_8994_clk_names[] = {
	"iface",
};

const struct hdmi_phy_cfg msm_hdmi_phy_8994_cfg = {
	.type = MSM_HDMI_PHY_8994,
	.reg_names = hdmi_phy_8994_reg_names,
	.num_regs = ARRAY_SIZE(hdmi_phy_8994_reg_names),
	.clk_names = hdmi_phy_8994_clk_names,
	.num_clks = ARRAY_SIZE(hdmi_phy_8994_clk_names),
};
