/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVP_H
#define _Q6_CVP_H

#include "q6voice.h"

struct q6voice_session;
struct q6voice_cal_mem;

struct q6voice_session *q6cvp_session_create(enum q6voice_path_type path,
					     u16 tx_port, u16 rx_port,
					     u32 tx_topo, u32 rx_topo);
struct q6voice_session *q6cvp_session_create_v3(enum q6voice_path_type path,
						u16 tx_port, u16 rx_port,
						u32 tx_topo, u32 rx_topo);
int q6cvp_send_channel_info(struct q6voice_session *cvp, bool is_tx);
int q6cvp_send_media_format(struct q6voice_session *cvp, int port_id, bool is_tx);
int q6cvp_send_mfc_config(struct q6voice_session *cvp);
int q6cvp_topology_commit(struct q6voice_session *cvp);
int q6cvp_enable(struct q6voice_session *cvp, bool enable);
int q6cvp_set_tx_mute(struct q6voice_session *cvp, bool mute);
int q6cvp_set_rx_vol_step(struct q6voice_session *cvp, u32 step);
int q6cvp_register_cal(struct q6voice_session *cvp, const struct q6voice_cal_mem *mem,
		       const u8 *column_info, size_t column_size);
int q6cvp_register_dev_cfg(struct q6voice_session *cvp, const struct q6voice_cal_mem *mem);
int q6cvp_deregister_cal(struct q6voice_session *cvp);
int q6cvp_deregister_dev_cfg(struct q6voice_session *cvp);

#endif /* _Q6_CVP_H */
