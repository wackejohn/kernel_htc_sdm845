/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_MVM_H
#define _Q6_MVM_H

#include <linux/dma-mapping.h>
#include "q6voice.h"

struct q6voice_session;

struct q6voice_cal_mem {
	struct device *dma_dev;
	void *data;
	dma_addr_t data_addr;
	void *table;
	dma_addr_t table_addr;
	u64 sid_bits;
	size_t size;
	size_t map_size;
	u32 handle;
};

const char *q6mvm_session_name(enum q6voice_path_type path);
struct q6voice_session *q6mvm_session_create(enum q6voice_path_type path);
int q6mvm_set_dual_control(struct q6voice_session *mvm);

int q6mvm_attach(struct q6voice_session *mvm, struct q6voice_session *cvp,
		 bool state);
int q6mvm_start(struct q6voice_session *mvm, bool state);
int q6mvm_map_cal_mem(struct q6voice_session *mvm, struct q6voice_cal_mem *mem);
void q6mvm_unmap_cal_mem(struct q6voice_session *mvm, struct q6voice_cal_mem *mem);

#endif /* _Q6_MVM_H */
