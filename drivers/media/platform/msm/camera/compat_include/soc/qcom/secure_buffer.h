/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_SOC_QCOM_SECURE_BUFFER_H
#define _COMPAT_SOC_QCOM_SECURE_BUFFER_H

#include <linux/scatterlist.h>
#include <linux/firmware/qcom/qcom_scm.h>

#define VMID_HLOS		QCOM_SCM_VMID_HLOS
#define VMID_CP_CAMERA		0x18
#define VMID_CP_CAMERA_PREVIEW	0x19

#define PERM_READ		QCOM_SCM_PERM_READ
#define PERM_WRITE		QCOM_SCM_PERM_WRITE
#define PERM_EXEC		QCOM_SCM_PERM_EXEC

static inline int hyp_assign_table(struct sg_table *table,
	u32 *source_vm_list, int source_nelems,
	int *dest_vmids, int *dest_perms, int dest_nelems)
{
	return 0;
}

#endif /* _COMPAT_SOC_QCOM_SECURE_BUFFER_H */
