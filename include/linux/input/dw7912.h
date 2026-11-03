/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_INPUT_DW7912_H
#define __LINUX_INPUT_DW7912_H

#if IS_ENABLED(CONFIG_INPUT_DW7912)
int dw7912_vibrate(unsigned int ms);
#else
static inline int dw7912_vibrate(unsigned int ms)
{
	return -ENODEV;
}
#endif

#endif /* __LINUX_INPUT_DW7912_H */
