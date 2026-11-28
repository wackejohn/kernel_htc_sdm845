// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/soc/qcom/apr.h>
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x00011140
#define VSS_ICOMMON_CMD_SET_UI_PROPERTY			0x00011103
#define MODULE_ID_VOICE_MODULE_ST			0x00010EE3
#define VOICE_PARAM_MOD_ENABLE				0x00010E00
#define MOD_ENABLE_PARAM_LEN				4
#define VSS_IVOLUME_CMD_MUTE_V2				0x0001138B
#define VSS_IVOLUME_DIRECTION_TX			0
#define VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2	0x00011369
#define VSS_ISTREAM_CMD_DEREGISTER_CALIBRATION_DATA	0x0001127A
#define MAX_COL_INFO_SIZE				324

struct vss_istream_cmd_register_calibration_data_v2_cmd {
	struct apr_hdr hdr;
	u32 cal_mem_handle;
	u32 cal_mem_address_lsw;
	u32 cal_mem_address_msw;
	u32 cal_mem_size;
	u8 column_info[MAX_COL_INFO_SIZE];
} __packed;

struct vss_istream_cmd_create_passive_control_session_cmd {
	struct apr_hdr hdr;
	char name[20];
} __packed;

struct vss_ivolume_cmd_mute_v2_cmd {
	struct apr_hdr hdr;
	u16 direction;
	u16 mute_flag;
	u16 ramp_duration_ms;
} __packed;

struct vss_icommon_cmd_set_ui_property_enable_cmd {
	struct apr_hdr hdr;
	u32 module_id;
	u32 param_id;
	u16 param_size;
	u16 reserved;
	u16 enable;
	u16 reserved_field;
} __packed;

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path)
{
	struct vss_istream_cmd_create_passive_control_session_cmd cmd = { };
	const char *session_name;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	session_name = q6mvm_session_name(path);
	if (session_name)
		strscpy(cmd.name, session_name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_CVS, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_session_create);

int q6cvs_set_tx_mute(struct q6voice_session *cvs, bool mute)
{
	struct vss_ivolume_cmd_mute_v2_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IVOLUME_CMD_MUTE_V2;
	cmd.direction = VSS_IVOLUME_DIRECTION_TX;
	cmd.mute_flag = mute;
	cmd.ramp_duration_ms = 500;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_tx_mute);

int q6cvs_set_sidetone(struct q6voice_session *cvs, bool enable)
{
	struct vss_icommon_cmd_set_ui_property_enable_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ICOMMON_CMD_SET_UI_PROPERTY;
	cmd.module_id = MODULE_ID_VOICE_MODULE_ST;
	cmd.param_id = VOICE_PARAM_MOD_ENABLE;
	cmd.param_size = MOD_ENABLE_PARAM_LEN;
	cmd.enable = enable ? 1 : 0;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_set_sidetone);

int q6cvs_register_cal(struct q6voice_session *cvs, const struct q6voice_cal_mem *mem,
		       const u8 *column_info, size_t column_size)
{
	struct vss_istream_cmd_register_calibration_data_v2_cmd cmd = { };
	u64 iova;

	if (!mem->data || column_size > MAX_COL_INFO_SIZE)
		return -EINVAL;

	iova = mem->data_addr | mem->sid_bits;
	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_ISTREAM_CMD_REGISTER_CALIBRATION_DATA_V2;
	cmd.cal_mem_handle = mem->handle;
	cmd.cal_mem_address_lsw = lower_32_bits(iova);
	cmd.cal_mem_address_msw = upper_32_bits(iova);
	cmd.cal_mem_size = mem->size;
	memcpy(cmd.column_info, column_info, column_size);

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_register_cal);

int q6cvs_deregister_cal(struct q6voice_session *cvs)
{
	struct apr_pkt cmd = { };

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = VSS_ISTREAM_CMD_DEREGISTER_CALIBRATION_DATA;

	return q6voice_common_send(cvs, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6cvs_deregister_cal);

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
MODULE_LICENSE("GPL");
