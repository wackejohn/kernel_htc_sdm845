/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _CAM_COMPAT_7_2_H
#define _CAM_COMPAT_7_2_H

#include <linux/types.h>
#include <linux/time.h>
#include <linux/time64.h>
#include <linux/ktime.h>
#include <linux/string.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/preempt.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/of.h>
#include <linux/io.h>
#include <linux/clk.h>
#include <linux/timer.h>

typedef dma_addr_t ion_phys_addr_t;

/* 4.9 -> 7.2: struct timeval UAPI layout compatibility (arm64 16 bytes) */
#ifndef __KERNEL_TIMEVAL_DEFINED
#define __KERNEL_TIMEVAL_DEFINED
struct timeval {
	__kernel_old_time_t	tv_sec;
	__kernel_suseconds_t	tv_usec;
};
#endif

#ifndef __KERNEL_TIMESPEC_DEFINED
#define __KERNEL_TIMESPEC_DEFINED
struct timespec {
	__kernel_old_time_t	tv_sec;
	long			tv_nsec;
};
#endif

static inline void do_gettimeofday(struct timeval *tv)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	tv->tv_sec = ts.tv_sec;
	tv->tv_usec = ts.tv_nsec / 1000;
}

static inline void get_monotonic_boottime(struct timespec *ts)
{
	struct timespec64 ts64;

	ktime_get_boottime_ts64(&ts64);
	ts->tv_sec = ts64.tv_sec;
	ts->tv_nsec = ts64.tv_nsec;
}

static inline void getrawmonotonic(struct timespec *ts)
{
	struct timespec64 ts64;

	ktime_get_raw_ts64(&ts64);
	ts->tv_sec = ts64.tv_sec;
	ts->tv_nsec = ts64.tv_nsec;
}

#ifndef get_monotonic_boottime64
#define get_monotonic_boottime64 ktime_get_boottime_ts64
#endif

/* 4.9 -> 7.2 QCOM clk flags */
#ifndef CLKFLAG_RETAIN_MEM
#define CLKFLAG_RETAIN_MEM		0x1
#define CLKFLAG_NORETAIN_MEM		0x2
#define CLKFLAG_RETAIN_PERIPH		0x4
#define CLKFLAG_NORETAIN_PERIPH		0x8
#endif

static inline int clk_set_flags(struct clk *clk, unsigned long flags)
{
	return 0;
}

/* 4.9 -> 7.2 legacy struct gpio & of_gpio helpers removed in 6.12+ */
#ifndef __CAM_COMPAT_STRUCT_GPIO
#define __CAM_COMPAT_STRUCT_GPIO
struct gpio {
	unsigned	gpio;
	unsigned long	flags;
	const char	*label;
};

static inline int of_gpio_count(struct device_node *np)
{
	return of_count_phandle_with_args(np, "gpios", "#gpio-cells");
}

static inline int of_get_gpio(struct device_node *np, int index)
{
	return of_get_named_gpio(np, "gpios", index);
}

static inline void gpio_free_array(const struct gpio *array, size_t num)
{
	while (num--)
		gpio_free((array++)->gpio);
}
#endif

/* 4.9 -> 7.2 string/irq/io/memory/timer/v4l2 helpers */
#ifndef strlcpy
#define strlcpy strscpy
#endif

#ifndef kzfree
#define kzfree kfree_sensitive
#endif

#ifndef del_timer_sync
#define del_timer_sync timer_delete_sync
#endif

#ifndef in_irq
#define in_irq() in_hardirq()
#endif

#ifndef writel_relaxed_no_log
#define writel_relaxed_no_log writel_relaxed
#endif

#ifndef readl_relaxed_no_log
#define readl_relaxed_no_log readl_relaxed
#endif

#ifndef VFL_TYPE_GRABBER
#define VFL_TYPE_GRABBER VFL_TYPE_VIDEO
#endif

#include "linux/ion.h"

#endif /* _CAM_COMPAT_7_2_H */
