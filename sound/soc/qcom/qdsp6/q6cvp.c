// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvp.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_DIRECTION_RX	0
#define VSS_IVOCPROC_DIRECTION_TX	1
#define VSS_IVOCPROC_DIRECTION_RX_TX	2

#define VSS_IVOCPROC_PORT_ID_NONE	0xFFFF

#define VSS_IVOCPROC_TOPOLOGY_ID_NONE			0x00010F70
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_TX_DM_FLUENCE		0x00010F72

#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77

#define VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING		0x00010F7C
#define VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING		0x00010F7D

#define VSS_ICOMMON_CAL_NETWORK_ID_NONE			0x0001135E

#define VSS_IVOCPROC_CMD_ENABLE				0x000100C6
#define VSS_IVOCPROC_CMD_DISABLE			0x000110E1

#define VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2	0x000112BF

#define VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG		0x00011371
#define VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG	0x00011372
#define VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2	0x00011373
#define VSS_IVOCPROC_CMD_DEREGISTER_CALIBRATION_DATA	0x00011276
#define VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA	0x00011374
#define VSS_IVOCPROC_CMD_DEREGISTER_VOL_CALIBRATION_DATA	0x00011375

#define VSS_IVOLUME_CMD_SET_STEP			0x000112C2
#define VSS_IVOLUME_DIRECTION_RX			1

struct vss_ivocproc_cmd_register_device_config_cmd {
	struct apr_hdr hdr;

	u32 mem_handle;
	u64 mem_address;
	u32 mem_size;
} __packed;

/* Both the vocproc and the volume calibration tables */
struct vss_ivocproc_cmd_register_calibration_data_cmd {
	struct apr_hdr hdr;

	u32 cal_mem_handle;
	u64 cal_mem_address;
	u32 cal_mem_size;
	/* The table's columns, in the order the table has them */
	u8 column_info[Q6VOICE_COL_INFO_MAX];
} __packed;

struct vss_ivolume_cmd_set_step_cmd {
	struct apr_hdr hdr;

	u16 direction;
	/* Step, matched against the volume calibration table */
	u32 value;
	u16 ramp_duration_ms;
} __packed;

struct vss_ivocproc_cmd_create_full_control_session_v2_cmd {
	struct apr_hdr hdr;

	/*
	 * Vocproc direction. The supported values:
	 * VSS_IVOCPROC_DIRECTION_RX
	 * VSS_IVOCPROC_DIRECTION_TX
	 * VSS_IVOCPROC_DIRECTION_RX_TX
	 */
	u16 direction;

	/*
	 * Tx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 tx_port_id;

	/*
	 * Tx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 tx_topology_id;

	/*
	 * Rx device port ID to which the vocproc connects. If a port ID is
	 * not being supplied, set this to #VSS_IVOCPROC_PORT_ID_NONE.
	 */
	u16 rx_port_id;

	/*
	 * Rx path topology ID. If a topology ID is not being supplied, set
	 * this to #VSS_IVOCPROC_TOPOLOGY_ID_NONE.
	 */
	u32 rx_topology_id;

	/* Voice calibration profile ID. */
	u32 profile_id;

	/*
	 * Vocproc mode. The supported values:
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_EXT_MIXING
	 */
	u32 vocproc_mode;

	/*
	 * Port ID to which the vocproc connects for receiving echo
	 * cancellation reference signal. If a port ID is not being supplied,
	 * set this to #VSS_IVOCPROC_PORT_ID_NONE. This parameter value is
	 * ignored when the vocproc_mode parameter is set to
	 * VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING.
	 */
	u16 ec_ref_port_id;

	/*
	 * Session name string used to identify a session that can be shared
	 * with passive controllers (optional).
	 */
	char name[20];
} __packed;

/*
 * Topologies 0 take the generic single-mic noise suppression (TX) and the
 * default RX topology.
 */
struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topology, u32 rx_topology)
{
	struct vss_ivocproc_cmd_create_full_control_session_v2_cmd cmd = {};

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_CREATE_FULL_CONTROL_SESSION_V2;

	cmd.tx_topology_id = tx_topology ?: VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
	cmd.rx_topology_id = rx_topology ?: VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;

	cmd.direction = VSS_IVOCPROC_DIRECTION_RX_TX;
	cmd.tx_port_id = tx_port;
	cmd.rx_port_id = rx_port;
	cmd.profile_id = VSS_ICOMMON_CAL_NETWORK_ID_NONE;
	cmd.vocproc_mode = VSS_IVOCPROC_VOCPROC_MODE_EC_INT_MIXING;
	cmd.ec_ref_port_id = VSS_IVOCPROC_PORT_ID_NONE;

	return q6voice_session_create(Q6VOICE_SERVICE_CVP, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_session_create);

int q6cvp_enable(struct q6voice_session *cvp, bool state)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IVOCPROC_CMD_ENABLE : VSS_IVOCPROC_CMD_DISABLE;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_enable);

int q6cvp_register_dev_cfg(struct q6voice_session *cvp, u32 handle, u64 addr,
			   u32 size)
{
	struct vss_ivocproc_cmd_register_device_config_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOCPROC_CMD_REGISTER_DEVICE_CONFIG;
	cmd.mem_handle = handle;
	cmd.mem_address = addr;
	cmd.mem_size = size;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_register_dev_cfg);

static int q6cvp_register_table(struct q6voice_session *cvp, u32 opcode,
				u32 handle, u64 addr, u32 size,
				const void *col, u32 col_size)
{
	struct vss_ivocproc_cmd_register_calibration_data_cmd cmd = {};

	if (col_size > sizeof(cmd.column_info))
		return -EINVAL;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = opcode;
	cmd.cal_mem_handle = handle;
	cmd.cal_mem_address = addr;
	cmd.cal_mem_size = size;
	memcpy(cmd.column_info, col, col_size);

	return q6voice_common_send(cvp, &cmd.hdr);
}

int q6cvp_register_cal(struct q6voice_session *cvp, u32 handle, u64 addr,
		       u32 size, const void *col, u32 col_size)
{
	return q6cvp_register_table(cvp, VSS_IVOCPROC_CMD_REGISTER_CALIBRATION_DATA_V2,
				    handle, addr, size, col, col_size);
}
EXPORT_SYMBOL_GPL(q6cvp_register_cal);

int q6cvp_register_vol_cal(struct q6voice_session *cvp, u32 handle, u64 addr,
			   u32 size, const void *col, u32 col_size)
{
	return q6cvp_register_table(cvp, VSS_IVOCPROC_CMD_REGISTER_VOL_CALIBRATION_DATA,
				    handle, addr, size, col, col_size);
}
EXPORT_SYMBOL_GPL(q6cvp_register_vol_cal);

static int q6cvp_send_simple(struct q6voice_session *cvp, u32 opcode)
{
	struct apr_pkt cmd;

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = opcode;

	return q6voice_common_send(cvp, &cmd.hdr);
}

int q6cvp_deregister_dev_cfg(struct q6voice_session *cvp)
{
	return q6cvp_send_simple(cvp, VSS_IVOCPROC_CMD_DEREGISTER_DEVICE_CONFIG);
}
EXPORT_SYMBOL_GPL(q6cvp_deregister_dev_cfg);

int q6cvp_deregister_cal(struct q6voice_session *cvp)
{
	return q6cvp_send_simple(cvp, VSS_IVOCPROC_CMD_DEREGISTER_CALIBRATION_DATA);
}
EXPORT_SYMBOL_GPL(q6cvp_deregister_cal);

int q6cvp_deregister_vol_cal(struct q6voice_session *cvp)
{
	return q6cvp_send_simple(cvp, VSS_IVOCPROC_CMD_DEREGISTER_VOL_CALIBRATION_DATA);
}
EXPORT_SYMBOL_GPL(q6cvp_deregister_vol_cal);

int q6cvp_set_rx_vol_step(struct q6voice_session *cvp, u32 step, u16 ramp_ms)
{
	struct vss_ivolume_cmd_set_step_cmd cmd;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_SET_STEP;
	cmd.direction = VSS_IVOLUME_DIRECTION_RX;
	cmd.value = step;
	cmd.ramp_duration_ms = ramp_ms;

	return q6voice_common_send(cvp, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvp_set_rx_vol_step);

static int q6cvp_probe(struct apr_device *adev)
{
	return q6voice_common_probe(adev, Q6VOICE_SERVICE_CVP);
}

static const struct of_device_id q6cvp_device_id[]  = {
	{ .compatible = "qcom,q6cvp" },
	{},
};
MODULE_DEVICE_TABLE(of, q6cvp_device_id);

static struct apr_driver qcom_q6cvp_driver = {
	.probe = q6cvp_probe,
	.remove = q6voice_common_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6cvp",
		.of_match_table = of_match_ptr(q6cvp_device_id),
	},
};

module_apr_driver(qcom_q6cvp_driver);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6 Core Voice Processor");
MODULE_LICENSE("GPL v2");
