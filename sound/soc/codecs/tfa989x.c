// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2021 Stephan Gerhold
 *
 * Register definitions/sequences taken from various tfa98xx kernel drivers:
 * Copyright (C) 2014-2020 NXP Semiconductors, All Rights Reserved.
 * Copyright (C) 2013 Sony Mobile Communications Inc.
 */

#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <sound/soc.h>

#define TFA989X_STATUSREG		0x00
#define TFA989X_STATUSREG_VDDS		BIT(0)	/* power-on reset */
#define TFA989X_STATUSREG_PLLS		BIT(1)	/* PLL locked */
#define TFA989X_STATUSREG_CLKS		BIT(6)	/* clocks stable */
#define TFA989X_STATUSREG_MTPB		BIT(8)	/* MTP busy */
#define TFA989X_STATUSREG_SPKS		BIT(10)	/* speaker error */
#define TFA989X_STATUSREG_ACS		BIT(11)	/* cold start */
#define TFA989X_STATUSREG_SWS		BIT(12)	/* amplifier switching */
#define TFA989X_STATUSREG_WDS		BIT(13)	/* DSP watchdog */
#define TFA989X_STATUSREG_AMPS		BIT(14)	/* amplifier enabled */
#define TFA989X_STATUSREG_AREFS		BIT(15)	/* references stable */
#define TFA989X_BATTERYVOLTAGE		0x01
#define TFA989X_TEMPERATURE		0x02
#define TFA989X_REVISIONNUMBER		0x03
#define TFA989X_REVISIONNUMBER_REV_MSK	GENMASK(7, 0)	/* device revision */
#define TFA989X_I2SREG			0x04
#define TFA989X_I2SREG_RCV		2	/* receiver mode */
#define TFA989X_I2SREG_CHSA		6	/* amplifier input select */
#define TFA989X_I2SREG_CHSA_MSK		GENMASK(7, 6)
#define TFA989X_I2SREG_I2SDOE		11	/* I2S data out enable */
#define TFA989X_I2SREG_I2SSR		12	/* sample rate */
#define TFA989X_I2SREG_I2SSR_MSK	GENMASK(15, 12)
#define TFA989X_BAT_PROT		0x05
#define TFA989X_AUDIO_CTR		0x06
#define TFA989X_AUDIO_CTR_CFSM		5	/* CoolFlux soft mute */
#define TFA989X_AUDIO_CTR_VOL_MSK	GENMASK(15, 8)	/* attenuation, 0.5 dB */
#define TFA989X_DCDCBOOST		0x07
#define TFA989X_SPKR_CALIBRATION	0x08
#define TFA989X_SYS_CTRL		0x09
#define TFA989X_SYS_CTRL_PWDN		0	/* power down */
#define TFA989X_SYS_CTRL_I2CR		1	/* I2C reset */
#define TFA989X_SYS_CTRL_CFE		2	/* enable CoolFlux DSP */
#define TFA989X_SYS_CTRL_AMPE		3	/* enable amplifier */
#define TFA989X_SYS_CTRL_DCA		4	/* enable boost */
#define TFA989X_SYS_CTRL_SBSL		5	/* DSP configured */
#define TFA989X_SYS_CTRL_AMPC		6	/* amplifier enabled by DSP */
#define TFA989X_I2S_SEL_REG		0x0a
#define TFA989X_I2S_SEL_REG_SPKR_MSK	GENMASK(10, 9)	/* speaker impedance */
#define TFA989X_I2S_SEL_REG_DCFG_MSK	GENMASK(14, 11)	/* DCDC compensation */
#define TFA989X_HIDE_UNHIDE_KEY	0x40
#define TFA989X_PWM_CONTROL		0x41
#define TFA989X_CURRENTSENSE1		0x46
#define TFA989X_CURRENTSENSE2		0x47
#define TFA989X_CURRENTSENSE3		0x48
#define TFA989X_CURRENTSENSE4		0x49
#define TFA989X_CURRENTSENSE4_CLKGATECFOFF	BIT(2)
#define TFA989X_CF_CONTROLS		0x70
#define TFA989X_CF_CONTROLS_RST		BIT(0)
#define TFA989X_CF_CONTROLS_DMEM_MSK	GENMASK(3, 1)	/* memory + AIF */
#define TFA989X_CF_MAD			0x71
#define TFA989X_CF_MEM			0x72
#define TFA989X_CF_STATUS		0x73
#define TFA989X_CF_STATUS_ACK1		BIT(8)
#define TFA989X_MTP			0x80
#define TFA989X_MTP_MTPOTC		BIT(0)	/* calibrate once */
#define TFA989X_MTP_MTPEX		BIT(1)	/* calibration stored */
#define TFA989X_MTP_RE25		0x83
#define TFA989X_MTP0			0x84

#define TFA9890_REVISION		0x80
#define TFA9895_REVISION		0x12
#define TFA9897_REVISION		0x97

/* CoolFlux DSP memories and RPC */
#define TFA9890_DMEM_XMEM		1
#define TFA9890_XMEM_CAL_DONE		231
#define TFA9890_MAX_I2C			252
#define TFA9890_MAX_PARAM		(145 * 3)
#define TFA9890_RPC_TRIES		50
#define TFA9890_RPC_TRIES_LONG		2000
#define TFA9890_MOD_FRAMEWORK		0
#define TFA9890_MOD_SPEAKERBOOST	1
#define TFA9890_MOD_BIQUAD		2
#define TFA9890_FW_GET_FEATURES		0x85
#define TFA9890_FEATURE1_DRC		0x200
#define TFA9890_SB_SET_LSMODEL		0x06
#define TFA9890_SB_SET_PRESET		0x0d
#define TFA9890_SB_SET_CONFIG		0x0e
#define TFA9890_SB_SET_AGCINS		0x10
#define TFA9890_SB_GET_RE0		0x85
#define TFA9890_PRESET_LEN		87
#define TFA9890_BIQUADS			10

/* "PM" container (tfa98xx.cnt): descriptors are 24-bit offset + 8-bit type */
#define TFA_CNT_HDR_LEN			44
#define TFA_FILE_HDR_LEN		36
#define TFA_SPEAKER_HDR_LEN		73
#define TFA_FILTER_LEN			32	/* 6 x int24 biquad, enable, type, 3 floats */
#define TFA_VSTEP_LEN			(4 + TFA9890_PRESET_LEN + TFA9890_BIQUADS * TFA_FILTER_LEN)
#define TFA_DSC_PROFILE			1
#define TFA_DSC_REGISTER		2
#define TFA_DSC_FILE			4
#define TFA_DSC_PATCH			5
#define TFA_DSC_BITFIELD		0x80
#define TFA_ID(a, b)			((a) | (b) << 8)
#define TFA9890_MAX_PROFILES		8

/* I2SREG CHS12: the DSP's input; bypass uses CHSA (left or right only) */
#define TFA989X_I2SREG_CHS12_MSK	GENMASK(4, 3)
enum { TFA9890_INPUT_MIX, TFA9890_INPUT_LEFT, TFA9890_INPUT_RIGHT };
static const u8 tfa9890_input_chs12[] = { 3, 1, 2 };
static const u8 tfa9890_input_chsa[] = { 0, 0, 1 };

struct tfa989x_rev {
	unsigned int rev;
	int (*init)(struct regmap *regmap);
};

struct tfa989x {
	const struct tfa989x_rev *rev;
	struct regulator *vddd_supply;
	struct gpio_desc *rcv_gpiod;

	/* TFA9890: amplifier driven by the driver, DSP set up from a container */
	struct device *dev;
	struct i2c_client *i2c;
	struct regmap *regmap;
	struct mutex lock;
	const char *fw_name;
	const struct firmware *fw;
	const u8 *cnt_dev;		/* this amplifier's device list */
	const u8 *cnt_profs[TFA9890_MAX_PROFILES];
	const char *profile_names[TFA9890_MAX_PROFILES];
	struct soc_enum profile_enum;
	int num_profiles;
	int profile;			/* selected */
	int profile_loaded;		/* in the DSP, -1 for none */
	int input;			/* TFA9890_INPUT_* */
	bool fw_failed;
	bool dsp_failed;
	bool dsp_configured;
	bool running;
	unsigned int rate;
};

static bool tfa989x_writeable_reg(struct device *dev, unsigned int reg)
{
	return reg > TFA989X_REVISIONNUMBER;
}

static bool tfa989x_volatile_reg(struct device *dev, unsigned int reg)
{
	return reg < TFA989X_REVISIONNUMBER;
}

static const struct regmap_config tfa989x_regmap = {
	.reg_bits = 8,
	.val_bits = 16,

	.writeable_reg	= tfa989x_writeable_reg,
	.volatile_reg	= tfa989x_volatile_reg,
	.cache_type	= REGCACHE_RBTREE,
};

/*
 * The TFA9890 DSP start resets the registers (I2CR) and its DSP changes
 * SYS_CTRL itself, so a register cache would go stale: run it uncached.
 */
static const struct regmap_config tfa9890_regmap = {
	.reg_bits = 8,
	.val_bits = 16,
	.max_register = 0x8f,

	.writeable_reg	= tfa989x_writeable_reg,
	.cache_type	= REGCACHE_NONE,
};

static const char * const chsa_text[] = { "Left", "Right", /* "DSP" */ };
static SOC_ENUM_SINGLE_DECL(chsa_enum, TFA989X_I2SREG, TFA989X_I2SREG_CHSA, chsa_text);
static const struct snd_kcontrol_new chsa_mux = SOC_DAPM_ENUM("Amp Input", chsa_enum);

static const struct snd_soc_dapm_widget tfa989x_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_SUPPLY("POWER", TFA989X_SYS_CTRL, TFA989X_SYS_CTRL_PWDN, 1, NULL, 0),
	SND_SOC_DAPM_OUT_DRV("AMPE", TFA989X_SYS_CTRL, TFA989X_SYS_CTRL_AMPE, 0, NULL, 0),

	SND_SOC_DAPM_MUX("Amp Input", SND_SOC_NOPM, 0, 0, &chsa_mux),
	SND_SOC_DAPM_AIF_IN("AIFINL", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_AIF_IN("AIFINR", "HiFi Playback", 1, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route tfa989x_dapm_routes[] = {
	{"OUT", NULL, "AMPE"},
	{"AMPE", NULL, "POWER"},
	{"AMPE", NULL, "Amp Input"},
	{"Amp Input", "Left", "AIFINL"},
	{"Amp Input", "Right", "AIFINR"},
};

static int tfa989x_put_mode(struct snd_kcontrol *kcontrol, struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *component = snd_kcontrol_chip(kcontrol);
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);

	gpiod_set_value_cansleep(tfa989x->rcv_gpiod, ucontrol->value.enumerated.item[0]);

	return snd_soc_put_enum_double(kcontrol, ucontrol);
}

static const char * const mode_text[] = { "Speaker", "Receiver" };
static SOC_ENUM_SINGLE_DECL(mode_enum, TFA989X_I2SREG, TFA989X_I2SREG_RCV, mode_text);
static const struct snd_kcontrol_new tfa989x_mode_controls[] = {
	SOC_ENUM_EXT("Mode", mode_enum, snd_soc_get_enum_double, tfa989x_put_mode),
};

static int tfa989x_probe(struct snd_soc_component *component)
{
	struct tfa989x *tfa989x = snd_soc_component_get_drvdata(component);

	if (tfa989x->rev->rev == TFA9897_REVISION)
		return snd_soc_add_component_controls(component, tfa989x_mode_controls,
						      ARRAY_SIZE(tfa989x_mode_controls));

	return 0;
}

static const struct snd_soc_component_driver tfa989x_component = {
	.probe			= tfa989x_probe,
	.dapm_widgets		= tfa989x_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa989x_dapm_widgets),
	.dapm_routes		= tfa989x_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa989x_dapm_routes),
	.use_pmdown_time	= 1,
	.endianness		= 1,
};

static const unsigned int tfa989x_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000
};

static int tfa989x_find_sample_rate(unsigned int rate)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(tfa989x_rates); ++i)
		if (tfa989x_rates[i] == rate)
			return i;

	return -EINVAL;
}

static int tfa989x_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	int sr;

	sr = tfa989x_find_sample_rate(params_rate(params));
	if (sr < 0)
		return sr;

	return snd_soc_component_update_bits(component, TFA989X_I2SREG,
					     TFA989X_I2SREG_I2SSR_MSK,
					     sr << TFA989X_I2SREG_I2SSR);
}

static const struct snd_soc_dai_ops tfa989x_dai_ops = {
	.hw_params = tfa989x_hw_params,
};

static struct snd_soc_dai_driver tfa989x_dai = {
	.name = "tfa989x-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa989x_dai_ops,
};

static int tfa9890_init(struct regmap *regmap)
{
	int ret;

	/* temporarily allow access to hidden registers */
	ret = regmap_write(regmap, TFA989X_HIDE_UNHIDE_KEY, 0x5a6b);
	if (ret)
		return ret;

	/* update PLL registers */
	ret = regmap_set_bits(regmap, 0x59, 0x3);
	if (ret)
		return ret;

	/* hide registers again */
	ret = regmap_write(regmap, TFA989X_HIDE_UNHIDE_KEY, 0x0000);
	if (ret)
		return ret;

	return regmap_write(regmap, TFA989X_CURRENTSENSE2, 0x7BE1);
}

static const struct tfa989x_rev tfa9890_rev = {
	.rev	= TFA9890_REVISION,
	.init	= tfa9890_init,
};

static const struct reg_sequence tfa9895_reg_init[] = {
	/* some other registers must be set for optimal amplifier behaviour */
	{ TFA989X_BAT_PROT, 0x13ab },
	{ TFA989X_AUDIO_CTR, 0x001f },

	/* peak voltage protection is always on, but may be written */
	{ TFA989X_SPKR_CALIBRATION, 0x3c4e },

	/* TFA989X_SYSCTRL_DCA = 0 */
	{ TFA989X_SYS_CTRL, 0x024d },
	{ TFA989X_PWM_CONTROL, 0x0308 },
	{ TFA989X_CURRENTSENSE4, 0x0e82 },
};

static int tfa9895_init(struct regmap *regmap)
{
	return regmap_multi_reg_write(regmap, tfa9895_reg_init,
				      ARRAY_SIZE(tfa9895_reg_init));
}

static const struct tfa989x_rev tfa9895_rev = {
	.rev	= TFA9895_REVISION,
	.init	= tfa9895_init,
};

static int tfa9897_init(struct regmap *regmap)
{
	int ret;

	/* Reduce slewrate by clearing iddqtestbst to avoid booster damage */
	ret = regmap_write(regmap, TFA989X_CURRENTSENSE3, 0x0300);
	if (ret)
		return ret;

	/* Enable clipping */
	ret = regmap_clear_bits(regmap, TFA989X_CURRENTSENSE4, 0x1);
	if (ret)
		return ret;

	/* Set required TDM configuration */
	return regmap_write(regmap, 0x14, 0x0);
}

static const struct tfa989x_rev tfa9897_rev = {
	.rev	= TFA9897_REVISION,
	.init	= tfa9897_init,
};

/*
 * Note: At the moment this driver bypasses the "CoolFlux DSP" built into the
 * TFA989X amplifiers. Unfortunately, there seems to be absolutely
 * no documentation for it - the public "short datasheets" do not provide
 * any information about the DSP or available registers.
 *
 * Usually the TFA989X amplifiers are configured through proprietary userspace
 * libraries. There are also some (rather complex) kernel drivers but even those
 * rely on obscure firmware blobs for configuration (so-called "containers").
 * They seem to contain different "profiles" with tuned speaker settings, sample
 * rates and volume steps (which would be better exposed as separate ALSA mixers).
 *
 * Bypassing the DSP disables volume control (and perhaps some speaker
 * optimization?), but at least allows using the speaker without obscure
 * kernel drivers and firmware.
 *
 * Ideally NXP (or now Goodix) should release proper documentation for these
 * amplifiers so that support for the "CoolFlux DSP" can be implemented properly.
 *
 * The TFA9890 can run its DSP from such a container (see below); this
 * bypass is its fallback.
 */
static int tfa989x_dsp_bypass(struct regmap *regmap)
{
	int ret;

	/* Clear CHSA to bypass DSP and take input from I2S 1 left channel */
	ret = regmap_clear_bits(regmap, TFA989X_I2SREG, TFA989X_I2SREG_CHSA_MSK);
	if (ret)
		return ret;

	/* Set DCDC compensation to off and speaker impedance to 8 ohm */
	ret = regmap_update_bits(regmap, TFA989X_I2S_SEL_REG,
				 TFA989X_I2S_SEL_REG_DCFG_MSK |
				 TFA989X_I2S_SEL_REG_SPKR_MSK,
				 TFA989X_I2S_SEL_REG_SPKR_MSK);
	if (ret)
		return ret;

	/* Set DCDC to follower mode and disable CoolFlux DSP */
	return regmap_clear_bits(regmap, TFA989X_SYS_CTRL,
				 BIT(TFA989X_SYS_CTRL_DCA) |
				 BIT(TFA989X_SYS_CTRL_CFE) |
				 BIT(TFA989X_SYS_CTRL_AMPC));
}

/*
 * TFA9890 with its CoolFlux DSP running "SpeakerBoost": speaker model,
 * excursion and clip protection, limiter and EQ. The settings come from the
 * phone's NXP container file (tfa98xx.cnt, "PM" format), loaded the way the
 * NXP tfa98xx kernel driver (GPL) does:
 *
 *   register reset, device and profile register fields, power up, DSP reset,
 *   ROM patch (releases the DSP), soft mute, config + speaker model,
 *   the first profile's volume step (preset + biquads), SBSL ("configured").
 *
 * The speaker calibration (Re25) stays in the amplifier's MTP: the DSP is
 * only started when MTPOTC and MTPEX say it is there. This driver never
 * writes the MTP.
 *
 * Without a usable container, or if the DSP does not start, the amplifier
 * runs in DSP bypass as before.
 */
static int tfa9890_raw_write(struct tfa989x *tfa, u8 reg, const u8 *data, int len)
{
	u8 buf[TFA9890_MAX_I2C + 1];
	int ret;

	if (len > TFA9890_MAX_I2C)
		return -EINVAL;

	buf[0] = reg;
	memcpy(buf + 1, data, len);
	ret = i2c_master_send(tfa->i2c, buf, len + 1);
	if (ret == len + 1)
		return 0;
	return ret < 0 ? ret : -EIO;
}

static int tfa9890_raw_read(struct tfa989x *tfa, u8 reg, u8 *data, int len)
{
	struct i2c_msg msgs[] = {
		{ .addr = tfa->i2c->addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = tfa->i2c->addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret;

	ret = i2c_transfer(tfa->i2c->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		return 0;
	return ret < 0 ? ret : -EIO;
}

static unsigned int tfa9890_read(struct tfa989x *tfa, unsigned int reg)
{
	unsigned int val = 0;

	regmap_read(tfa->regmap, reg, &val);
	return val;
}

static int tfa9890_read_xmem(struct tfa989x *tfa, u16 addr, int *value)
{
	u8 bytes[3];
	int ret;

	ret = regmap_update_bits(tfa->regmap, TFA989X_CF_CONTROLS,
				 TFA989X_CF_CONTROLS_DMEM_MSK,
				 TFA9890_DMEM_XMEM << 1);
	if (!ret)
		ret = regmap_write(tfa->regmap, TFA989X_CF_MAD, addr);
	if (!ret)
		ret = tfa9890_raw_read(tfa, TFA989X_CF_MEM, bytes, 3);
	if (ret)
		return ret;

	*value = sign_extend32(get_unaligned_be24(bytes), 23);
	return 0;
}

/* Run one DSP RPC: module/param id + data into XMEM, interrupt, wait, status */
static int tfa9890_rpc(struct tfa989x *tfa, u8 module, u8 param,
		       const u8 *wdata, int wlen, u8 *rdata, int rlen, int tries)
{
	u8 hdr[7] = { 0x00, TFA9890_DMEM_XMEM << 1, 0x00, 0x01, 0x00, module + 128, param };
	u8 stat[4] = { 0x00, TFA9890_DMEM_XMEM << 1, 0x00, 0x00 };
	unsigned int cf_status;
	u8 mem[3];
	int off, chunk, i, ret;

	if (wlen % 3 || wlen > TFA9890_MAX_PARAM || rlen % 3 || rlen > TFA9890_MAX_PARAM)
		return -EINVAL;

	/* CF_CONTROLS, CF_MAD = 1 (id), CF_MEM: module and param, auto-increment */
	ret = tfa9890_raw_write(tfa, TFA989X_CF_CONTROLS, hdr, sizeof(hdr));
	for (off = 0; !ret && off < wlen; off += chunk) {
		chunk = min(wlen - off, rounddown(TFA9890_MAX_I2C, 3));
		ret = tfa9890_raw_write(tfa, TFA989X_CF_MEM, wdata + off, chunk);
	}
	if (ret)
		return ret;

	/* cf_req1 + cf_int wake the DSP */
	ret = regmap_write(tfa->regmap, TFA989X_CF_CONTROLS,
			   BIT(8) | BIT(4) | TFA9890_DMEM_XMEM << 1);
	if (ret)
		return ret;

	for (i = 0; i < tries; i++) {
		ret = regmap_read(tfa->regmap, TFA989X_CF_STATUS, &cf_status);
		if (ret)
			return ret;
		if (cf_status & TFA989X_CF_STATUS_ACK1)
			break;
	}
	if (i == tries) {
		dev_err(tfa->dev, "DSP RPC %u/%#x: no ack\n", module, param);
		return -ETIMEDOUT;
	}

	ret = tfa9890_raw_write(tfa, TFA989X_CF_CONTROLS, stat, sizeof(stat));
	if (!ret)
		ret = tfa9890_raw_read(tfa, TFA989X_CF_MEM, mem, sizeof(mem));
	if (ret)
		return ret;
	if (get_unaligned_be24(mem)) {
		dev_dbg(tfa->dev, "DSP RPC %u/%#x: error %u\n", module, param,
			get_unaligned_be24(mem) + 100);
		return -EIO;
	}

	if (!rlen)
		return 0;

	ret = regmap_write(tfa->regmap, TFA989X_CF_MAD, 2);
	for (off = 0; !ret && off < rlen; off += chunk) {
		chunk = min(rlen - off, rounddown(TFA9890_MAX_I2C, 3));
		ret = tfa9890_raw_read(tfa, TFA989X_CF_MEM, rdata + off, chunk);
	}
	return ret;
}

static int tfa9890_set_param(struct tfa989x *tfa, u8 module, u8 param,
			     const u8 *data, int len, int tries)
{
	int ret = tfa9890_rpc(tfa, module, param, data, len, NULL, 0, tries);

	if (ret)
		dev_err(tfa->dev, "DSP param %u/%#x (%d bytes) failed: %d\n",
			module, param, len, ret);
	return ret;
}

/* SetConfig and SetLSmodel move the AGC gain after the DRC; stock puts it back */
static int tfa9890_fix_agc(struct tfa989x *tfa)
{
	static const u8 pre_drc[3];
	u8 feat[6];
	int ret;

	ret = tfa9890_rpc(tfa, TFA9890_MOD_FRAMEWORK, TFA9890_FW_GET_FEATURES,
			  NULL, 0, feat, sizeof(feat), TFA9890_RPC_TRIES);
	if (ret == -EIO)	/* older ROM: no feature bits, no DRC */
		return 0;
	if (ret)
		return ret;

	if (get_unaligned_be24(feat) & TFA9890_FEATURE1_DRC)
		return 0;

	return tfa9890_set_param(tfa, TFA9890_MOD_SPEAKERBOOST, TFA9890_SB_SET_AGCINS,
				 pre_drc, sizeof(pre_drc), TFA9890_RPC_TRIES);
}

static const u8 *tfa9890_cnt_ptr(struct tfa989x *tfa, u32 off, size_t len)
{
	if (off > tfa->fw->size || len > tfa->fw->size - off)
		return NULL;
	return tfa->fw->data + off;
}

static u32 tfa9890_dsc(const u8 *list, int i)
{
	return get_unaligned_le32(list + 4 * i);
}

/* Register field items before the first file/patch/profile of a list */
static int tfa9890_write_regs(struct tfa989x *tfa, const u8 *list, int n)
{
	const u8 *reg;
	int i, ret = 0;

	for (i = 0; i < n && !ret; i++) {
		u32 dsc = tfa9890_dsc(list, i);
		u8 type = dsc >> 24;

		if (type == TFA_DSC_PROFILE || type == TFA_DSC_FILE || type == TFA_DSC_PATCH)
			break;

		if (type & TFA_DSC_BITFIELD) {
			u16 field = (dsc >> 16) & 0x7fff, value = dsc & 0xffff;
			unsigned int pos = (field >> 4) & 0xf, len = (field & 0xf) + 1;

			ret = regmap_update_bits(tfa->regmap, field >> 8,
						 GENMASK(pos + len - 1, pos),
						 value << pos);
		} else if (type == TFA_DSC_REGISTER) {
			reg = tfa9890_cnt_ptr(tfa, dsc & 0xffffff, 5);
			if (!reg)
				return -EINVAL;
			ret = regmap_update_bits(tfa->regmap, reg[0],
						 get_unaligned_le16(reg + 3),
						 get_unaligned_le16(reg + 1));
		}
	}

	return ret;
}

static int tfa9890_write_vstep(struct tfa989x *tfa, const u8 *data, u32 size)
{
	const u8 *step, *filter;
	u32 att, mant;
	int exp, vol, i, ret;

	if (size < TFA_FILE_HDR_LEN + 2 + TFA_VSTEP_LEN || !data[TFA_FILE_HDR_LEN])
		return -EINVAL;

	/* volume step 0 */
	step = data + TFA_FILE_HDR_LEN + 2;

	ret = tfa9890_set_param(tfa, TFA9890_MOD_SPEAKERBOOST, TFA9890_SB_SET_PRESET,
				step + 4, TFA9890_PRESET_LEN, TFA9890_RPC_TRIES);
	if (ret)
		return ret;

	for (i = 0; i < TFA9890_BIQUADS; i++) {
		static const u8 disabled[18] = { 0x80 };	/* b0 = -1.0: off */

		filter = step + 4 + TFA9890_PRESET_LEN + i * TFA_FILTER_LEN;
		ret = tfa9890_set_param(tfa, TFA9890_MOD_BIQUAD, i + 1,
					filter[18] ? filter : disabled, 18,
					TFA9890_RPC_TRIES);
		if (ret)
			return ret;
	}

	/* attenuation: IEEE float dB, register in 0.5 dB steps (magnitude, as NXP) */
	att = get_unaligned_le32(step) & 0x7fffffff;
	exp = (int)(att >> 23) - 127;
	mant = (att & 0x7fffff) | 0x800000;
	if (!att || exp < -1)
		vol = 0;
	else if (exp > 7)
		vol = 255;
	else
		vol = min_t(u32, 255, (mant << 1) >> (23 - exp));

	return regmap_update_bits(tfa->regmap, TFA989X_AUDIO_CTR,
				  TFA989X_AUDIO_CTR_VOL_MSK, vol << 8);
}

static int tfa9890_write_file(struct tfa989x *tfa, u32 off)
{
	const u8 *dsc = tfa9890_cnt_ptr(tfa, off, 8);
	const u8 *data;
	u32 size;
	u16 id;

	if (!dsc)
		return -EINVAL;
	size = get_unaligned_le32(dsc + 4);
	data = tfa9890_cnt_ptr(tfa, off + 8, size);
	if (!data || size < TFA_FILE_HDR_LEN)
		return -EINVAL;

	id = get_unaligned_le16(data);
	switch (id) {
	case TFA_ID('C', 'O'):
		return tfa9890_set_param(tfa, TFA9890_MOD_SPEAKERBOOST, TFA9890_SB_SET_CONFIG,
					 data + TFA_FILE_HDR_LEN, size - TFA_FILE_HDR_LEN,
					 TFA9890_RPC_TRIES) ?: tfa9890_fix_agc(tfa);
	case TFA_ID('S', 'P'):
		if (size < TFA_SPEAKER_HDR_LEN)
			return -EINVAL;
		return tfa9890_set_param(tfa, TFA9890_MOD_SPEAKERBOOST, TFA9890_SB_SET_LSMODEL,
					 data + TFA_SPEAKER_HDR_LEN, size - TFA_SPEAKER_HDR_LEN,
					 TFA9890_RPC_TRIES_LONG) ?: tfa9890_fix_agc(tfa);
	case TFA_ID('P', 'R'):
		return tfa9890_set_param(tfa, TFA9890_MOD_SPEAKERBOOST, TFA9890_SB_SET_PRESET,
					 data + TFA_FILE_HDR_LEN, size - TFA_FILE_HDR_LEN,
					 TFA9890_RPC_TRIES);
	case TFA_ID('V', 'P'):
		return tfa9890_write_vstep(tfa, data, size);
	default:
		dev_err(tfa->dev, "unsupported container file %.2s\n", data);
		return -EINVAL;
	}
}

static int tfa9890_write_files(struct tfa989x *tfa, const u8 *list, int n)
{
	int i, ret;

	for (i = 0; i < n; i++) {
		u32 dsc = tfa9890_dsc(list, i);

		if (dsc >> 24 != TFA_DSC_FILE)
			continue;
		ret = tfa9890_write_file(tfa, dsc & 0xffffff);
		if (ret)
			return ret;
	}

	return 0;
}

static int tfa9890_write_patch(struct tfa989x *tfa)
{
	const u8 *list = tfa->cnt_dev + 12, *dsc, *data;
	u32 off, size, pos, chunk;
	int value, i, ret;

	for (i = 0; i < tfa->cnt_dev[0]; i++)
		if (tfa9890_dsc(list, i) >> 24 == TFA_DSC_PATCH)
			break;
	if (i == tfa->cnt_dev[0])
		return -ENOENT;

	off = tfa9890_dsc(list, i) & 0xffffff;
	dsc = tfa9890_cnt_ptr(tfa, off, 8);
	if (!dsc)
		return -EINVAL;
	size = get_unaligned_le32(dsc + 4);
	data = tfa9890_cnt_ptr(tfa, off + 8, size);
	if (!data || size < TFA_FILE_HDR_LEN + 6)
		return -EINVAL;
	data += TFA_FILE_HDR_LEN;
	size -= TFA_FILE_HDR_LEN;

	/* patch header: IC revision, XMEM address + value identifying the ROM */
	if (data[0] != 0xff && data[0] != tfa->rev->rev)
		return -ENODEV;
	if (get_unaligned_be16(data + 1) != 0xffff) {
		ret = tfa9890_read_xmem(tfa, get_unaligned_be16(data + 1), &value);
		if (ret)
			return ret;
		if ((value & 0xffffff) != get_unaligned_be24(data + 3)) {
			dev_err(tfa->dev, "DSP ROM %#x, patch is for %#x\n",
				value & 0xffffff, get_unaligned_be24(data + 3));
			return -ENODEV;
		}
	}

	/* then raw I2C writes: le16 length, register + data */
	for (pos = 6; pos + 2 <= size; pos += chunk) {
		chunk = get_unaligned_le16(data + pos);
		pos += 2;
		if (!chunk || chunk > TFA9890_MAX_I2C + 1 || pos + chunk > size)
			return -EINVAL;
		ret = tfa9890_raw_write(tfa, data[pos], data + pos + 1, chunk - 1);
		if (ret)
			return ret;
	}

	return pos == size ? 0 : -EINVAL;
}

/* DSP subsystem ready for the patch: clocks, references, MTP copied */
static int tfa9890_wait_stable(struct tfa989x *tfa)
{
	unsigned int status = 0;
	int tries;

	for (tries = 0; tries < 20; tries++) {
		status = tfa9890_read(tfa, TFA989X_STATUSREG);
		if (status & TFA989X_STATUSREG_AMPS)
			return 0;
		if ((status & (TFA989X_STATUSREG_AREFS | TFA989X_STATUSREG_CLKS)) ==
		    (TFA989X_STATUSREG_AREFS | TFA989X_STATUSREG_CLKS) &&
		    !(tfa9890_read(tfa, TFA989X_STATUSREG) & TFA989X_STATUSREG_MTPB) &&
		    tfa9890_read(tfa, TFA989X_MTP0))
			return 0;
		usleep_range(5000, 6000);
	}

	dev_err(tfa->dev, "DSP subsystem not stable, status %#06x\n", status);
	return -ETIMEDOUT;
}

static int tfa9890_dsp_reset(struct tfa989x *tfa, bool reset)
{
	int ret;

	ret = regmap_set_bits(tfa->regmap, TFA989X_CURRENTSENSE4,
			      TFA989X_CURRENTSENSE4_CLKGATECFOFF);
	if (!ret)
		ret = regmap_update_bits(tfa->regmap, TFA989X_CF_CONTROLS,
					 TFA989X_CF_CONTROLS_RST,
					 reset ? TFA989X_CF_CONTROLS_RST : 0);
	if (!ret)
		ret = regmap_clear_bits(tfa->regmap, TFA989X_CURRENTSENSE4,
					TFA989X_CURRENTSENSE4_CLKGATECFOFF);
	return ret;
}

static bool tfa9890_calibrated(struct tfa989x *tfa)
{
	unsigned int mtp = tfa9890_read(tfa, TFA989X_MTP);

	return (mtp & (TFA989X_MTP_MTPOTC | TFA989X_MTP_MTPEX)) ==
	       (TFA989X_MTP_MTPOTC | TFA989X_MTP_MTPEX);
}

/* DSP keeps the output quiet, amplifier on in follower mode */
static int tfa9890_soft_mute(struct tfa989x *tfa)
{
	int ret;

	ret = regmap_set_bits(tfa->regmap, TFA989X_AUDIO_CTR, BIT(TFA989X_AUDIO_CTR_CFSM));
	if (!ret)
		ret = regmap_update_bits(tfa->regmap, TFA989X_SYS_CTRL,
					 BIT(TFA989X_SYS_CTRL_AMPE) | BIT(TFA989X_SYS_CTRL_DCA),
					 BIT(TFA989X_SYS_CTRL_AMPE));
	return ret;
}

static int tfa9890_dsp_cold_start(struct tfa989x *tfa)
{
	const u8 *prof = tfa->cnt_profs[tfa->profile];
	const u8 *dev_list = tfa->cnt_dev + 12, *prof_list = prof + 8;
	int ret, tries;

	ret = regmap_write(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_I2CR));
	if (!ret)
		ret = tfa->rev->init(tfa->regmap);
	if (!ret)
		ret = tfa9890_write_regs(tfa, dev_list, tfa->cnt_dev[0]);
	if (!ret)
		ret = tfa9890_write_regs(tfa, prof_list, prof[0]);
	if (!ret)
		ret = regmap_clear_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_PWDN));
	if (ret)
		return ret;

	for (tries = 0; tries < 10; tries++) {
		if (tfa9890_read(tfa, TFA989X_STATUSREG) & TFA989X_STATUSREG_AREFS)
			break;
		usleep_range(1000, 1500);
	}

	ret = tfa9890_dsp_reset(tfa, true);
	if (!ret)
		ret = tfa9890_wait_stable(tfa);
	if (ret)
		return ret;

	if (!tfa9890_calibrated(tfa)) {
		dev_err(tfa->dev, "no speaker calibration in MTP (%#06x)\n",
			tfa9890_read(tfa, TFA989X_MTP));
		return -ENODEV;
	}

	ret = tfa9890_write_patch(tfa);
	if (ret) {
		dev_err(tfa->dev, "DSP patch failed: %d\n", ret);
		return ret;
	}

	ret = tfa9890_soft_mute(tfa);
	if (!ret)
		ret = tfa9890_write_files(tfa, dev_list, tfa->cnt_dev[0]);
	if (!ret)
		ret = tfa9890_write_files(tfa, prof_list, prof[0]);
	if (!ret)
		ret = regmap_set_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_SBSL));
	if (ret)
		return ret;

	tfa->profile_loaded = tfa->profile;
	tfa->dsp_configured = true;
	return 0;
}

/*
 * The selected profile's register fields (I2S data out for the voice
 * profile, for one) on every start, and its files when it changed.
 * DSP soft-muted.
 */
static int tfa9890_apply_profile(struct tfa989x *tfa)
{
	const u8 *prof = tfa->cnt_profs[tfa->profile];
	int ret;

	ret = tfa9890_write_regs(tfa, prof + 8, prof[0]);
	if (!ret && tfa->profile_loaded != tfa->profile) {
		tfa->profile_loaded = -1;
		ret = tfa9890_write_files(tfa, prof + 8, prof[0]);
		if (!ret)
			tfa->profile_loaded = tfa->profile;
	}
	if (!ret)
		ret = regmap_update_bits(tfa->regmap, TFA989X_I2SREG, TFA989X_I2SREG_CHS12_MSK,
					 tfa9890_input_chs12[tfa->input] << 3);
	return ret;
}

static int tfa9890_unmute(struct tfa989x *tfa)
{
	int ret;

	usleep_range(10000, 11000);

	/* DSP output on, amplifier on, boost converter on */
	ret = regmap_clear_bits(tfa->regmap, TFA989X_AUDIO_CTR, BIT(TFA989X_AUDIO_CTR_CFSM));
	if (!ret)
		ret = regmap_set_bits(tfa->regmap, TFA989X_SYS_CTRL,
				      BIT(TFA989X_SYS_CTRL_AMPE) | BIT(TFA989X_SYS_CTRL_DCA));
	return ret;
}

static int tfa9890_dsp_warm_start(struct tfa989x *tfa)
{
	int ret;

	ret = tfa9890_soft_mute(tfa);
	if (!ret)
		ret = regmap_clear_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_PWDN));
	if (!ret)
		ret = tfa9890_wait_stable(tfa);
	return ret;
}

static int tfa9890_load_container(struct tfa989x *tfa)
{
	const struct firmware *fw;
	const u8 *data, *dev = NULL;
	u32 crc, off;
	int ndev, i, j, ret, n = 0;

	ret = firmware_request_nowarn(&fw, tfa->fw_name, tfa->dev);
	if (ret) {
		dev_info(tfa->dev, "no %s (%d), DSP bypassed\n", tfa->fw_name, ret);
		return ret;
	}
	tfa->fw = fw;
	data = fw->data;

	ret = -EINVAL;
	if (fw->size < TFA_CNT_HDR_LEN || get_unaligned_le16(data) != TFA_ID('P', 'M'))
		goto err;

	crc = ~crc32_le(~0, data + 14, fw->size - 14);
	if (crc != get_unaligned_le32(data + 10)) {
		dev_err(tfa->dev, "%s: bad checksum\n", tfa->fw_name);
		goto err;
	}

	ndev = get_unaligned_le16(data + 40);
	if (!tfa9890_cnt_ptr(tfa, TFA_CNT_HDR_LEN, 4 * ndev))
		goto err;

	for (i = 0; i < ndev && !dev; i++) {
		const u8 *d;

		off = get_unaligned_le32(data + TFA_CNT_HDR_LEN + 4 * i) & 0xffffff;
		d = tfa9890_cnt_ptr(tfa, off, 12);
		if (!d || !tfa9890_cnt_ptr(tfa, off, 12 + 4 * d[0]))
			goto err;
		if (d[2] == tfa->i2c->addr)
			dev = d;
	}
	if (!dev) {
		dev_err(tfa->dev, "%s: no device %#x\n", tfa->fw_name, tfa->i2c->addr);
		goto err;
	}

	for (j = 0; j < dev[0] && n < TFA9890_MAX_PROFILES; j++) {
		u32 dsc = tfa9890_dsc(dev + 12, j);
		const u8 *prof, *name;
		size_t len;

		if (dsc >> 24 != TFA_DSC_PROFILE)
			continue;
		prof = tfa9890_cnt_ptr(tfa, dsc & 0xffffff, 8);
		if (!prof || !tfa9890_cnt_ptr(tfa, dsc & 0xffffff, 8 + 4 * prof[0]))
			goto err;

		/* the name is a NUL-terminated string in the container */
		off = get_unaligned_le32(prof + 4) & 0xffffff;
		name = tfa9890_cnt_ptr(tfa, off, 1);
		len = name ? strnlen(name, fw->size - off) : 0;
		if (!len || len == fw->size - off)
			goto err;

		tfa->cnt_profs[n] = prof;
		tfa->profile_names[n++] = name;
	}
	if (!n) {
		dev_err(tfa->dev, "%s: no profile\n", tfa->fw_name);
		goto err;
	}

	tfa->cnt_dev = dev;
	tfa->num_profiles = n;
	tfa->profile = 0;
	tfa->profile_loaded = -1;
	dev_info(tfa->dev, "%s: %u items, %d profiles\n", tfa->fw_name, dev[0], n);
	return 0;

err:
	release_firmware(fw);
	tfa->fw = NULL;
	return ret;
}

static void tfa9890_release_container(void *data)
{
	struct tfa989x *tfa = data;

	release_firmware(tfa->fw);
}

/* Amplifier straight from I2S, as without a container */
static int tfa9890_bypass_start(struct tfa989x *tfa)
{
	int ret, sr;

	sr = tfa989x_find_sample_rate(tfa->rate);
	if (sr < 0)
		return sr;

	ret = regmap_update_bits(tfa->regmap, TFA989X_I2SREG,
				 TFA989X_I2SREG_I2SSR_MSK | TFA989X_I2SREG_CHSA_MSK,
				 sr << TFA989X_I2SREG_I2SSR |
				 tfa9890_input_chsa[tfa->input] << TFA989X_I2SREG_CHSA);
	if (!ret)
		ret = regmap_clear_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_PWDN));
	if (!ret)
		ret = regmap_set_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_AMPE));
	return ret;
}

static int tfa9890_bypass_setup(struct tfa989x *tfa)
{
	int ret;

	ret = regmap_write(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_I2CR));
	if (!ret)
		ret = tfa->rev->init(tfa->regmap);
	if (!ret)
		ret = tfa989x_dsp_bypass(tfa->regmap);
	return ret;
}

static int tfa9890_start(struct tfa989x *tfa)
{
	unsigned int status;
	int ret;

	if (!tfa->fw && !tfa->fw_failed && tfa9890_load_container(tfa))
		tfa->fw_failed = true;

	if (tfa->fw_failed || tfa->dsp_failed)
		return tfa9890_bypass_start(tfa);

	if (tfa->rate != 48000) {
		dev_err(tfa->dev, "DSP set up for 48 kHz, not %u Hz\n", tfa->rate);
		return -EINVAL;
	}

	status = tfa9890_read(tfa, TFA989X_STATUSREG);
	if (!tfa->dsp_configured || (status & TFA989X_STATUSREG_ACS)) {
		if (tfa->dsp_configured)
			dev_warn(tfa->dev, "DSP lost its configuration (%#06x)\n", status);
		tfa->dsp_configured = false;
		ret = tfa9890_dsp_cold_start(tfa);
	} else {
		ret = tfa9890_dsp_warm_start(tfa);
	}

	if (ret) {
		dev_err(tfa->dev, "DSP start failed (%d), bypassing it\n", ret);
		tfa->dsp_failed = true;
		ret = tfa9890_bypass_setup(tfa);
		return ret ?: tfa9890_bypass_start(tfa);
	}

	if (!tfa9890_calibrated(tfa)) {
		dev_err(tfa->dev, "speaker calibration missing, amplifier off\n");
		regmap_set_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_PWDN));
		return -ENODEV;
	}

	ret = tfa9890_apply_profile(tfa);
	if (ret) {
		dev_err(tfa->dev, "profile %s failed: %d\n",
			tfa->profile_names[tfa->profile], ret);
		return ret;
	}

	return tfa9890_unmute(tfa);
}

static void tfa9890_stop(struct tfa989x *tfa)
{
	int tries;

	if (tfa->fw_failed || tfa->dsp_failed) {
		regmap_clear_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_AMPE));
		regmap_set_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_PWDN));
		return;
	}

	/* amplifier off (the DSP ramps it down), wait for it to stop switching */
	regmap_clear_bits(tfa->regmap, TFA989X_AUDIO_CTR, BIT(TFA989X_AUDIO_CTR_CFSM));
	regmap_clear_bits(tfa->regmap, TFA989X_SYS_CTRL,
			  BIT(TFA989X_SYS_CTRL_AMPE) | BIT(TFA989X_SYS_CTRL_DCA));
	for (tries = 0; tries < 50; tries++) {
		if (!(tfa9890_read(tfa, TFA989X_STATUSREG) & TFA989X_STATUSREG_SWS))
			break;
		usleep_range(10000, 11000);
	}
	if (tries == 50)
		dev_warn(tfa->dev, "amplifier still switching\n");

	regmap_set_bits(tfa->regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_PWDN));
	regmap_clear_bits(tfa->regmap, TFA989X_I2SREG, BIT(TFA989X_I2SREG_I2SDOE));
}

static int tfa9890_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(dai->component);

	if (tfa989x_find_sample_rate(params_rate(params)) < 0)
		return -EINVAL;

	tfa->rate = params_rate(params);
	return 0;
}

/* Called with the I2S clocks running (after the AFE port start) */
static int tfa9890_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(dai->component);
	int ret = 0;

	mutex_lock(&tfa->lock);
	if (!mute) {
		ret = tfa9890_start(tfa);
		tfa->running = !ret;
	} else if (tfa->running) {
		tfa9890_stop(tfa);
		tfa->running = false;
	}
	mutex_unlock(&tfa->lock);

	return ret;
}

static const struct snd_soc_dai_ops tfa9890_dai_ops = {
	.hw_params	= tfa9890_hw_params,
	.mute_stream	= tfa9890_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver tfa9890_dai = {
	.name = "tfa989x-hifi",
	.playback = {
		.stream_name	= "HiFi Playback",
		.formats	= SNDRV_PCM_FMTBIT_S16_LE,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.rate_min	= 8000,
		.rate_max	= 48000,
		.channels_min	= 1,
		.channels_max	= 2,
	},
	.ops = &tfa9890_dai_ops,
};

static bool tfa9890_dsp_running(struct tfa989x *tfa)
{
	return tfa->running && tfa->fw && !tfa->dsp_failed;
}

static int tfa9890_profile_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.enumerated.item[0] = tfa->profile;
	return 0;
}

/* As stock: a running amplifier is muted, given the profile, unmuted */
static int tfa9890_profile_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	unsigned int item = ucontrol->value.enumerated.item[0];
	int ret = 1;

	if (item >= tfa->num_profiles)
		return -EINVAL;

	mutex_lock(&tfa->lock);
	if (item == tfa->profile) {
		ret = 0;
	} else {
		tfa->profile = item;
		if (tfa9890_dsp_running(tfa)) {
			int err = tfa9890_soft_mute(tfa) ?: tfa9890_apply_profile(tfa) ?:
				  tfa9890_unmute(tfa);

			if (err) {
				dev_err(tfa->dev, "profile %s failed: %d\n",
					tfa->profile_names[item], err);
				ret = err;
			}
		}
	}
	mutex_unlock(&tfa->lock);

	return ret;
}

static int tfa9890_input_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));

	ucontrol->value.enumerated.item[0] = tfa->input;
	return 0;
}

static int tfa9890_input_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(snd_kcontrol_chip(kcontrol));
	unsigned int item = ucontrol->value.enumerated.item[0];
	int ret = 0;

	if (item >= ARRAY_SIZE(tfa9890_input_chs12))
		return -EINVAL;

	mutex_lock(&tfa->lock);
	if (item != tfa->input) {
		tfa->input = item;
		if (tfa9890_dsp_running(tfa))
			regmap_update_bits(tfa->regmap, TFA989X_I2SREG, TFA989X_I2SREG_CHS12_MSK,
					   tfa9890_input_chs12[item] << 3);
		else if (tfa->running)
			regmap_update_bits(tfa->regmap, TFA989X_I2SREG, TFA989X_I2SREG_CHSA_MSK,
					   tfa9890_input_chsa[item] << TFA989X_I2SREG_CHSA);
		ret = 1;
	}
	mutex_unlock(&tfa->lock);

	return ret;
}

static const char * const tfa9890_input_text[] = { "Mix", "Left", "Right" };
static SOC_ENUM_SINGLE_EXT_DECL(tfa9890_input_enum, tfa9890_input_text);

static const struct snd_kcontrol_new tfa9890_controls[] = {
	SOC_ENUM_EXT("Amp Input", tfa9890_input_enum, tfa9890_input_get, tfa9890_input_put),
};

static int tfa9890_component_probe(struct snd_soc_component *component)
{
	struct tfa989x *tfa = snd_soc_component_get_drvdata(component);
	struct snd_kcontrol_new profile_ctl = {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Profile",
		.info = snd_soc_info_enum_double,
		.get = tfa9890_profile_get,
		.put = tfa9890_profile_put,
		.private_value = (unsigned long)&tfa->profile_enum,
	};
	int ret;

	ret = snd_soc_add_component_controls(component, tfa9890_controls,
					     ARRAY_SIZE(tfa9890_controls));
	if (ret)
		return ret;

	/* the profiles are named in the container */
	mutex_lock(&tfa->lock);
	if (!tfa->fw && !tfa->fw_failed && tfa9890_load_container(tfa))
		tfa->fw_failed = true;
	mutex_unlock(&tfa->lock);
	if (!tfa->fw)
		return 0;

	tfa->profile_enum.items = tfa->num_profiles;
	tfa->profile_enum.texts = tfa->profile_names;
	tfa->profile_enum.reg = SND_SOC_NOPM;
	return snd_soc_add_component_controls(component, &profile_ctl, 1);
}

/* The driver switches the amplifier itself, around the DSP */
static const struct snd_soc_dapm_widget tfa9890_dapm_widgets[] = {
	SND_SOC_DAPM_OUTPUT("OUT"),
	SND_SOC_DAPM_AIF_IN("AIFIN", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route tfa9890_dapm_routes[] = {
	{"OUT", NULL, "AIFIN"},
};

static const struct snd_soc_component_driver tfa9890_component = {
	.probe			= tfa9890_component_probe,
	.dapm_widgets		= tfa9890_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(tfa9890_dapm_widgets),
	.dapm_routes		= tfa9890_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(tfa9890_dapm_routes),
	.endianness		= 1,
};

static void tfa989x_regulator_disable(void *data)
{
	struct tfa989x *tfa989x = data;

	regulator_disable(tfa989x->vddd_supply);
}

static int tfa989x_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	const struct tfa989x_rev *rev;
	struct gpio_desc *reset_gpiod;
	struct tfa989x *tfa989x;
	struct regmap *regmap;
	unsigned int val;
	int ret;

	rev = device_get_match_data(dev);
	if (!rev) {
		dev_err(dev, "unknown device revision\n");
		return -ENODEV;
	}

	tfa989x = devm_kzalloc(dev, sizeof(*tfa989x), GFP_KERNEL);
	if (!tfa989x)
		return -ENOMEM;

	tfa989x->rev = rev;
	i2c_set_clientdata(i2c, tfa989x);

	tfa989x->vddd_supply = devm_regulator_get(dev, "vddd");
	if (IS_ERR(tfa989x->vddd_supply))
		return dev_err_probe(dev, PTR_ERR(tfa989x->vddd_supply),
				     "Failed to get vddd regulator\n");

	reset_gpiod = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(reset_gpiod))
		return dev_err_probe(dev, PTR_ERR(reset_gpiod),
				     "Failed to get reset GPIO\n");

	if (tfa989x->rev->rev == TFA9897_REVISION) {
		tfa989x->rcv_gpiod = devm_gpiod_get_optional(dev, "rcv", GPIOD_OUT_LOW);
		if (IS_ERR(tfa989x->rcv_gpiod))
			return PTR_ERR(tfa989x->rcv_gpiod);
	}

	regmap = devm_regmap_init_i2c(i2c, rev->rev == TFA9890_REVISION ?
					  &tfa9890_regmap : &tfa989x_regmap);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	tfa989x->dev = dev;
	tfa989x->i2c = i2c;
	tfa989x->regmap = regmap;
	tfa989x->rate = 48000;
	tfa989x->fw_name = "tfa98xx.cnt";
	device_property_read_string(dev, "firmware-name", &tfa989x->fw_name);
	ret = devm_mutex_init(dev, &tfa989x->lock);
	if (ret)
		return ret;
	ret = devm_add_action(dev, tfa9890_release_container, tfa989x);
	if (ret)
		return ret;

	ret = regulator_enable(tfa989x->vddd_supply);
	if (ret) {
		dev_err(dev, "Failed to enable vddd regulator: %d\n", ret);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, tfa989x_regulator_disable, tfa989x);
	if (ret)
		return ret;

	if (reset_gpiod) {
		gpiod_set_value_cansleep(reset_gpiod, 1);
		usleep_range(5000, 6000);
		gpiod_set_value_cansleep(reset_gpiod, 0);
		usleep_range(5000, 6000);
	}

	/* Bypass regcache for reset and init sequence */
	regcache_cache_bypass(regmap, true);

	/* Dummy read to generate i2c clocks, required on some devices */
	regmap_read(regmap, TFA989X_REVISIONNUMBER, &val);

	ret = regmap_read(regmap, TFA989X_REVISIONNUMBER, &val);
	if (ret) {
		dev_err(dev, "failed to read revision number: %d\n", ret);
		return ret;
	}

	val &= TFA989X_REVISIONNUMBER_REV_MSK;
	if (val != rev->rev) {
		dev_err(dev, "invalid revision number, expected %#x, got %#x\n",
			rev->rev, val);
		return -ENODEV;
	}

	ret = regmap_write(regmap, TFA989X_SYS_CTRL, BIT(TFA989X_SYS_CTRL_I2CR));
	if (ret) {
		dev_err(dev, "failed to reset I2C registers: %d\n", ret);
		return ret;
	}

	ret = rev->init(regmap);
	if (ret) {
		dev_err(dev, "failed to initialize registers: %d\n", ret);
		return ret;
	}

	ret = tfa989x_dsp_bypass(regmap);
	if (ret) {
		dev_err(dev, "failed to enable DSP bypass: %d\n", ret);
		return ret;
	}
	regcache_cache_bypass(regmap, false);

	if (rev->rev == TFA9890_REVISION)
		return devm_snd_soc_register_component(dev, &tfa9890_component,
						       &tfa9890_dai, 1);

	return devm_snd_soc_register_component(dev, &tfa989x_component,
					       &tfa989x_dai, 1);
}

static const struct of_device_id tfa989x_of_match[] = {
	{ .compatible = "nxp,tfa9890", .data = &tfa9890_rev },
	{ .compatible = "nxp,tfa9895", .data = &tfa9895_rev },
	{ .compatible = "nxp,tfa9897", .data = &tfa9897_rev },
	{ }
};
MODULE_DEVICE_TABLE(of, tfa989x_of_match);

static struct i2c_driver tfa989x_i2c_driver = {
	.driver = {
		.name = "tfa989x",
		.of_match_table = tfa989x_of_match,
	},
	.probe = tfa989x_i2c_probe,
};
module_i2c_driver(tfa989x_i2c_driver);

MODULE_DESCRIPTION("ASoC NXP/Goodix TFA989X (TFA1) driver");
MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_LICENSE("GPL");
