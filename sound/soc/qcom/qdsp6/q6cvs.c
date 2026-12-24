// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140
#define VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2	0x00011369
#define VSS_ISTREAM_CMD_DEREGISTER_CALIBRATION_DATA	0x0001127A
#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B

#define VSS_IVOLUME_DIRECTION_TX	0

struct vss_istream_cmd_create_passive_control_session_cmd {
	struct apr_hdr hdr;

	/* Name of the stream session (the modem's) to control */
	char name[20];
} __packed;

struct vss_istream_cmd_register_calibration_data_v2_cmd {
	struct apr_hdr hdr;

	u32 cal_mem_handle;
	u64 cal_mem_address;
	u32 cal_mem_size;
	/* The table's columns, in the order the table has them */
	u8 column_info[Q6VOICE_COL_INFO_MAX];
} __packed;

struct vss_ivolume_cmd_mute_v2_cmd {
	struct apr_hdr hdr;

	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

/*
 * A passive control session on the modem's voice stream: the modem keeps
 * the stream itself (vocoder, network), the stream calibration comes from us.
 */
struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path,
					      const char *name)
{
	struct vss_istream_cmd_create_passive_control_session_cmd cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	if (!name)
		return ERR_PTR(-EINVAL);
	strscpy(cmd.name, name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

int q6cvs_register_cal(struct q6voice_session *cvs, u32 handle, u64 addr,
		       u32 size, const void *col, u32 col_size)
{
	struct vss_istream_cmd_register_calibration_data_v2_cmd cmd = {};

	if (col_size > sizeof(cmd.column_info))
		return -EINVAL;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2;
	cmd.cal_mem_handle = handle;
	cmd.cal_mem_address = addr;
	cmd.cal_mem_size = size;
	memcpy(cmd.column_info, col, col_size);

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_register_cal);

int q6cvs_deregister_cal(struct q6voice_session *cvs)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_ISTREAM_CMD_DEREGISTER_CALIBRATION_DATA;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_deregister_cal);

/* Silence what the other party hears, before the vocoder */
int q6cvs_set_tx_mute(struct q6voice_session *cvs, bool mute, u16 ramp_ms)
{
	struct vss_ivolume_cmd_mute_v2_cmd cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;
	cmd.direction = VSS_IVOLUME_DIRECTION_TX;
	cmd.mute_flag = mute;
	cmd.ramp_duration_ms = ramp_ms;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_tx_mute);

static int q6cvs_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVS);
}

static const struct of_device_id q6cvs_device_id[]  = {
	{ .compatible = "qcom,q6cvs" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvs_device_id);

static struct apr_driver qcom_q6cvs_driver = {
	.probe = q6cvs_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvs",
		.of_match_table = of_match_ptr(q6cvs_device_id),
	},
};

module_apr_driver(qcom_q6cvs_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Stream");
MODULE_LICENSE("GPL v2");
