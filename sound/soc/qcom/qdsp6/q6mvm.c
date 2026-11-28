// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/soc/qcom/apr.h>
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION	0x000110FF

struct vss_imvm_cmd_create_control_session_cmd {
	struct apr_hdr hdr;

	/* A variable-sized stream name. */
	char name[20];
} __packed;

#define VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL		0x00011327

/* This command is required to let MVM know who is in control of session. */
struct vss_imvm_cmd_set_policy_dual_control_cmd {
	struct apr_hdr hdr;

	/* Set to TRUE to enable modem state machine control */
	bool enable;
} __packed;

#define VSS_IMVM_CMD_ATTACH_VOCPROC			0x0001123E
#define VSS_IMVM_CMD_DETACH_VOCPROC			0x0001123F

/*
 * Attach/detach a vocproc to the MVM.
 * The MVM will symmetrically connect/disconnect this vocproc
 * to/from all the streams currently attached to it.
 */
struct vss_imvm_cmd_attach_vocproc_cmd {
	struct apr_hdr hdr;

	/* Handle of vocproc being attached. */
	u16 handle;
} __packed;

#define VSS_IMVM_CMD_START_VOICE			0x00011190
#define VSS_IMVM_CMD_STOP_VOICE				0x00011192
#define VSS_IMEMORY_CMD_MAP_PHYSICAL		0x00011334
#define VSS_IMEMORY_CMD_UNMAP				0x00011337

struct vss_imemory_table_descriptor {
	u32 mem_address_lsw;
	u32 mem_address_msw;
	u32 mem_size;
} __packed;

struct vss_imemory_block {
	u64 mem_address;
	u32 mem_size;
} __packed;

struct vss_imemory_table {
	struct vss_imemory_table_descriptor next_table_descriptor;
	struct vss_imemory_block blocks[1];
} __packed;

struct vss_imemory_cmd_map_physical {
	struct apr_hdr hdr;
	struct vss_imemory_table_descriptor table_descriptor;
	bool is_cached;
	u16 cache_line_size;
	u32 access_mask;
	u32 page_align;
	u8 min_data_width;
	u8 max_data_width;
} __packed;

struct vss_imemory_cmd_unmap {
	struct apr_hdr hdr;
	u32 mem_handle;
} __packed;

const char *q6mvm_session_name(enum q6voice_path_type path)
{
	switch (path) {
	case Q6VOICE_PATH_VOICE:
		return "default modem voice";
	case Q6VOICE_PATH_VOIP:
		return "10004000";
	case Q6VOICE_PATH_VOLTE:
		return "10C02000";
	case Q6VOICE_PATH_VOICE2:
		return "10DC1000";
	case Q6VOICE_PATH_QCHAT:
		return "10803000";
	case Q6VOICE_PATH_VOWLAN:
		return "10002000";
	case Q6VOICE_PATH_VOICEMMODE1:
		return "11C05000";
	case Q6VOICE_PATH_VOICEMMODE2:
		return "11DC5000";
	default:
		return NULL;
	}
}
EXPORT_SYMBOL_GPL(q6mvm_session_name);

int q6mvm_set_dual_control(struct q6voice_session *mvm)
{
	struct vss_imvm_cmd_set_policy_dual_control_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMVM_CMD_SET_POLICY_DUAL_CONTROL;

	cmd.enable = true;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_set_dual_control);

struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path)
{
	struct vss_imvm_cmd_create_control_session_cmd cmd = { };
	const char *session_name;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMVM_CMD_CREATE_PASSIVE_CONTROL_SESSION;

	session_name = q6mvm_session_name(path);
	if (session_name)
		strscpy(cmd.name, session_name, sizeof(cmd.name));

	return q6voice_session_create(Q6VOICE_SERVICE_MVM, path, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_session_create);

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp,
		 bool state)
{
	struct vss_imvm_cmd_attach_vocproc_cmd cmd = { };

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = state ? VSS_IMVM_CMD_ATTACH_VOCPROC : VSS_IMVM_CMD_DETACH_VOCPROC;

	cmd.handle = cvp->handle;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_attach);

int q6mvm_start(struct q6voice_session *mvm, bool state)
{
	struct apr_pkt cmd = { };

	cmd.hdr.pkt_size = APR_HDR_SIZE;
	cmd.hdr.opcode = state ? VSS_IMVM_CMD_START_VOICE : VSS_IMVM_CMD_STOP_VOICE;

	return q6voice_common_send(mvm, &cmd.hdr);
}
EXPORT_SYMBOL_GPL(q6mvm_start);

int q6mvm_map_cal_mem(struct q6voice_session *mvm, struct q6voice_cal_mem *mem)
{
	struct vss_imemory_cmd_map_physical cmd = { };
	struct device *dma_dev = mem->dma_dev ? mem->dma_dev : mvm->dev;
	struct vss_imemory_table *table;
	u64 data_iova, table_iova;
	int ret;

	if (!mem->data || !mem->map_size)
		return -EINVAL;

	table = dma_alloc_coherent(dma_dev, sizeof(*table), &mem->table_addr,
				   GFP_KERNEL);
	if (!table)
		return -ENOMEM;
	mem->table = table;

	data_iova = mem->data_addr | mem->sid_bits;
	table_iova = mem->table_addr | mem->sid_bits;
	table->blocks[0].mem_address = data_iova;
	table->blocks[0].mem_size = mem->map_size;

	cmd.hdr.pkt_size = sizeof(cmd);
	cmd.hdr.opcode = VSS_IMEMORY_CMD_MAP_PHYSICAL;
	cmd.table_descriptor.mem_address_lsw = lower_32_bits(table_iova);
	cmd.table_descriptor.mem_address_msw = upper_32_bits(table_iova);
	cmd.table_descriptor.mem_size = sizeof(*table);
	cmd.is_cached = true;
	cmd.cache_line_size = 128;
	cmd.access_mask = 3;
	cmd.page_align = 4096;
	cmd.min_data_width = 8;
	cmd.max_data_width = 64;

	ret = q6voice_common_send(mvm, &cmd.hdr);
	if (ret || !mvm->map_handle) {
		dma_free_coherent(dma_dev, sizeof(*table), table, mem->table_addr);
		mem->table = NULL;
		return ret ? ret : -EIO;
	}
	mem->handle = mvm->map_handle;

	return 0;
}
EXPORT_SYMBOL_GPL(q6mvm_map_cal_mem);

void q6mvm_unmap_cal_mem(struct q6voice_session *mvm, struct q6voice_cal_mem *mem)
{
	struct vss_imemory_cmd_unmap cmd = { };
	struct device *dma_dev = mem->dma_dev ? mem->dma_dev : mvm->dev;
	int ret;

	if (mem->handle) {
		cmd.hdr.pkt_size = sizeof(cmd);
		cmd.hdr.opcode = VSS_IMEMORY_CMD_UNMAP;
		cmd.mem_handle = mem->handle;
		ret = q6voice_common_send(mvm, &cmd.hdr);
		if (ret)
			dev_err(mvm->dev, "failed to unmap calibration memory: %d\n", ret);
	}
	if (mem->table)
		dma_free_coherent(dma_dev, sizeof(*mem->table), mem->table,
				  mem->table_addr);
	mem->table = NULL;
	mem->handle = 0;
}
EXPORT_SYMBOL_GPL(q6mvm_unmap_cal_mem);

static int q6mvm_probe(struct apr_device *adev)
{
	int ret;

	ret = q6voice_common_probe(adev, Q6VOICE_SERVICE_MVM);
	if (ret)
		return ret;

	return of_platform_populate(adev->dev.of_node, NULL, NULL, &adev->dev);
}

static void q6mvm_remove(struct apr_device *adev)
{
	of_platform_depopulate(&adev->dev);
	q6voice_common_remove(adev);
}

static const struct of_device_id q6mvm_device_id[]  = {
	{ .compatible = "qcom,q6mvm" },
	{},
};
MODULE_DEVICE_TABLE(of, q6mvm_device_id);

static struct apr_driver qcom_q6mvm_driver = {
	.probe = q6mvm_probe,
	.remove = q6mvm_remove,
	.callback = q6voice_common_callback,
	.driver = {
		.name = "qcom-q6mvm",
		.of_match_table = of_match_ptr(q6mvm_device_id),
	},
};

module_apr_driver(qcom_q6mvm_driver);
MODULE_DESCRIPTION("Q6 Multimode Voice Manager");
MODULE_LICENSE("GPL");
