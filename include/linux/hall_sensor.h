/* SPDX-License-Identifier: GPL-2.0-only */
/* For Hall sensor common header file */
#ifndef __LINUX_HALL_SENSOR_H
#define __LINUX_HALL_SENSOR_H

#include <linux/notifier.h>

/* The keys HTC's AK8789 driver reports, held while a pole is near */
#define HALL_N_POLE	251
#define HALL_S_POLE	252

/* Notifier value: (pole << HALL_POLE_BIT) | near */
#define HALL_POLE_BIT	1
#define HALL_POLE_N	0
#define HALL_POLE_S	1
#define HALL_FAR	0
#define HALL_NEAR	1

int hallsensor_register_notifier(struct notifier_block *nb);
int hallsensor_unregister_notifier(struct notifier_block *nb);
int hallsensor_notifier_call_chain(unsigned long val, void *v);

#endif
