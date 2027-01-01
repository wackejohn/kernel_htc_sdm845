/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_LINUX_LEDS_QPNP_FLASH_H
#define _COMPAT_LINUX_LEDS_QPNP_FLASH_H

#include <linux/leds.h>

#define ENABLE_REGULATOR		BIT(0)
#define DISABLE_REGULATOR		BIT(1)
#define QUERY_MAX_AVAIL_CURRENT		BIT(2)
#define QUERY_MAX_CURRENT		BIT(3)

static inline int qpnp_flash_led_prepare(struct led_trigger *trig, int options,
	int *max_current)
{
	if (max_current)
		*max_current = 1000;
	return 0;
}

#endif
