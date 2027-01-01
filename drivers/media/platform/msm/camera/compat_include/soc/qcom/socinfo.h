/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_SOC_QCOM_SOCINFO_H
#define _COMPAT_SOC_QCOM_SOCINFO_H

#include <linux/types.h>

#define SOCINFO_VERSION_MAJOR(ver) (((ver) & 0xffff0000) >> 16)
#define SOCINFO_VERSION_MINOR(ver) ((ver) & 0x0000ffff)
#define SOCINFO_VERSION(maj, min)  ((((maj) & 0xffff) << 16) | ((min) & 0xffff))

static inline uint32_t socinfo_get_id(void)
{
	/* SDM845 SoC ID */
	return 321;
}

static inline uint32_t socinfo_get_version(void)
{
	/* SDM845 v2.1 */
	return SOCINFO_VERSION(2, 1);
}

#endif /* _COMPAT_SOC_QCOM_SOCINFO_H */
