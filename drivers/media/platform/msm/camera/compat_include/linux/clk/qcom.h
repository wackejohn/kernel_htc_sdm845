/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_LINUX_CLK_QCOM_H
#define _COMPAT_LINUX_CLK_QCOM_H

#include <linux/clk.h>

#define CLKFLAG_RETAIN_MEM		0x1
#define CLKFLAG_NORETAIN_MEM		0x2
#define CLKFLAG_RETAIN_PERIPH		0x4
#define CLKFLAG_NORETAIN_PERIPH		0x8

static inline int clk_set_flags(struct clk *clk, unsigned long flags)
{
	return 0;
}

#endif /* _COMPAT_LINUX_CLK_QCOM_H */
