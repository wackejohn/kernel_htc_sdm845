/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVS_H
#define _Q6_CVS_H

#include "q6voice.h"

struct q6voice_session;
struct q6voice_cal_mem;

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path);
int q6cvs_set_tx_mute(struct q6voice_session *cvs, bool mute);
int q6cvs_set_sidetone(struct q6voice_session *cvs, bool enable);
int q6cvs_register_cal(struct q6voice_session *cvs, const struct q6voice_cal_mem *mem,
		       const u8 *column_info, size_t column_size);
int q6cvs_deregister_cal(struct q6voice_session *cvs);

#endif /* _Q6_CVS_H */
