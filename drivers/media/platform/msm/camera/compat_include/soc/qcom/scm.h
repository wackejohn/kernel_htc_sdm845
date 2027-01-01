/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_SOC_QCOM_SCM_H
#define _COMPAT_SOC_QCOM_SCM_H

#include <linux/types.h>

#define SCM_VAL		0x0
#define SCM_RO		0x1
#define SCM_RW		0x2
#define SCM_BUFVAL	0x3

#define SCM_ARGS_IMPL(num, a, b, c, d, e, f, g, h, i, j, ...) \
	(((a) & 0x3) << 4 | ((b) & 0x3) << 6 | ((c) & 0x3) << 8 | \
	 ((d) & 0x3) << 10 | ((e) & 0x3) << 12 | ((f) & 0x3) << 14 | \
	 ((g) & 0x3) << 16 | ((h) & 0x3) << 18 | ((i) & 0x3) << 20 | \
	 ((j) & 0x3) << 22 | ((num) & 0xf))

#define SCM_ARGS(...) SCM_ARGS_IMPL(__VA_ARGS__, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
#define SCM_SIP_FNID(s, c) ((((s) & 0xFF) << 8) | ((c) & 0xFF))

#define SCM_SVC_CAMERASS	0x18
#define TZ_SVC_SMMU_PROGRAM	0x15
#define TZ_SAFE_SYSCALL_ID	0x03

struct scm_desc {
	u32 arginfo;
	u64 args[10];
	u64 ret[3];
};

static inline int scm_call2(u32 fn_id, struct scm_desc *desc)
{
	return 0;
}

#endif /* _COMPAT_SOC_QCOM_SCM_H */
