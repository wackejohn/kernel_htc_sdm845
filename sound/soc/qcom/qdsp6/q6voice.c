// SPDX-License-Identifier: GPL-2.0
// Copyright (c) 2012-2017, The Linux Foundation. All rights reserved.
// Copyright (c) 2020, Stephan Gerhold

#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include "q6afe.h"
#include "q6cvp.h"
#include "q6cvs.h"
#include "q6mvm.h"
#include "q6voice-common.h"

#define VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS		0x00010F71
#define VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT		0x00010F77
#define SID_MASK_DEFAULT				0xF

struct q6voice_path_runtime {
	struct q6voice_session *sessions[Q6VOICE_SERVICE_COUNT];
	struct q6voice_cal_mem static_mem;
	struct q6voice_cal_mem devcfg_mem;
	bool cal_ready;
	unsigned int started;
};

struct q6voice_path {
	struct q6voice *v;

	enum q6voice_path_type type;
	int tx_port, rx_port;
	u32 tx_topo, rx_topo;
	/* Serialize access to voice path session */
	struct mutex lock;
	struct q6voice_path_runtime *runtime;
};

struct q6voice {
	struct device *dev;
	bool cvd_v2_3;
	s64 sid;
	struct q6voice_path paths[Q6VOICE_PATH_COUNT];
};

static inline struct q6voice_session *session_create(enum q6voice_path_type type,
						     int tx_port, int rx_port,
						     u32 tx_topo, u32 rx_topo)
{
	return q6cvp_session_create(type, tx_port, rx_port, tx_topo, rx_topo);
}

static struct q6voice_session *session_create_v3(enum q6voice_path_type type,
						 int tx_port, int rx_port,
						 u32 tx_topo, u32 rx_topo)
{
	struct q6voice_session *cvp;

	cvp = q6cvp_session_create_v3(type, tx_port, rx_port, tx_topo, rx_topo);
	if (IS_ERR_OR_NULL(cvp))
		return cvp;

	dev_err(cvp->dev, "cvp v3: path=%d tx_port=%#x rx_port=%#x tx_topo=%#x rx_topo=%#x\n",
		type, tx_port, rx_port, tx_topo, rx_topo);

	q6cvp_send_channel_info(cvp, false);
	q6cvp_send_channel_info(cvp, true);

	q6cvp_send_media_format(cvp, rx_port, false);
	q6cvp_send_media_format(cvp, tx_port, true);

	q6cvp_topology_commit(cvp);
	q6cvp_send_mfc_config(cvp);

	return cvp;
}

static int q6voice_load_cal_mem(struct q6voice *v, struct q6voice_session *mvm,
				struct q6voice_cal_mem *mem, const char *name)
{
	const struct firmware *fw;
	struct device *dma_dev = v->dev;
	int ret;

	ret = dma_set_mask_and_coherent(dma_dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(dma_dev, "failed to set dma mask: %d\n", ret);
		return ret;
	}

	ret = request_firmware(&fw, name, dma_dev);
	if (ret) {
		dev_err(dma_dev, "failed to load firmware %s: %d\n", name, ret);
		return ret;
	}

	mem->dma_dev = dma_dev;
	mem->sid_bits = (v->sid >= 0) ? ((u64)v->sid << 32) : 0;
	mem->size = fw->size;
	mem->map_size = PAGE_ALIGN(fw->size);
	mem->data = dma_alloc_coherent(dma_dev, mem->map_size, &mem->data_addr,
				       GFP_KERNEL);
	if (!mem->data) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memcpy(mem->data, fw->data, fw->size);
	release_firmware(fw);

	return q6mvm_map_cal_mem(mvm, mem);
}

static void q6voice_free_cal_mem(struct q6voice_session *mvm,
				 struct q6voice_cal_mem *mem)
{
	struct device *dma_dev = mem->dma_dev ? mem->dma_dev : mvm->dev;

	q6mvm_unmap_cal_mem(mvm, mem);
	if (mem->data)
		dma_free_coherent(dma_dev, mem->map_size, mem->data, mem->data_addr);
	memset(mem, 0, sizeof(*mem));
}

static int __maybe_unused q6voice_init_calibration(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	struct q6voice_session *mvm = runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvs = runtime->sessions[Q6VOICE_SERVICE_CVS];
	struct q6voice_session *cvp = runtime->sessions[Q6VOICE_SERVICE_CVP];
	const struct firmware *stream_columns, *proc_columns;
	int ret;

	if (runtime->cal_ready)
		return 0;

	ret = q6voice_load_cal_mem(p->v, mvm, &runtime->static_mem,
				   "ime/vocproc-static.bin");
	if (ret)
		return ret;
	ret = q6voice_load_cal_mem(p->v, mvm, &runtime->devcfg_mem,
				   "ime/vocproc-devcfg.bin");
	if (ret)
		goto err;

	ret = request_firmware(&stream_columns, "ime/vocstream-columns.bin", mvm->dev);
	if (ret)
		goto err;
	ret = request_firmware(&proc_columns, "ime/vocproc-columns.bin", mvm->dev);
	if (ret) {
		release_firmware(stream_columns);
		goto err;
	}

	ret = q6cvs_register_cal(cvs, &runtime->static_mem,
				 stream_columns->data, stream_columns->size);
	if (ret)
		goto err_columns;
	ret = q6cvp_register_dev_cfg(cvp, &runtime->devcfg_mem);
	if (ret)
		goto err_columns;
	ret = q6cvp_register_cal(cvp, &runtime->static_mem,
				 proc_columns->data, proc_columns->size);
	if (ret)
		goto err_columns;

	release_firmware(proc_columns);
	release_firmware(stream_columns);
	runtime->cal_ready = true;
	return 0;

err_columns:
	release_firmware(proc_columns);
	release_firmware(stream_columns);
err:
	q6voice_free_cal_mem(mvm, &runtime->devcfg_mem);
	q6voice_free_cal_mem(mvm, &runtime->static_mem);
	return ret;
}

static int q6voice_path_start(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm, *cvp, *cvs;
	int ret;

	dev_dbg(dev, "start path %d\n", p->type);

	mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	if (!mvm) {
		mvm = q6mvm_session_create(p->type);
		if (IS_ERR(mvm))
			return PTR_ERR(mvm);
		p->runtime->sessions[Q6VOICE_SERVICE_MVM] = mvm;
	}

	cvs = p->runtime->sessions[Q6VOICE_SERVICE_CVS];
	if (!cvs) {
		cvs = q6cvs_session_create(p->type);
		if (IS_ERR(cvs))
			return PTR_ERR(cvs);
		p->runtime->sessions[Q6VOICE_SERVICE_CVS] = cvs;
	}

	ret = q6mvm_set_dual_control(mvm);
	if (ret) {
		dev_err(dev, "failed to set dual control: %d\n", ret);
		return ret;
	}

	cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	if (!cvp) {
		if (p->v->cvd_v2_3)
			cvp = session_create_v3(p->type,
						q6afe_get_port_id(p->tx_port),
						q6afe_get_port_id(p->rx_port),
						p->tx_topo, p->rx_topo);
		else
			cvp = session_create(p->type,
					     q6afe_get_port_id(p->tx_port),
					     q6afe_get_port_id(p->rx_port),
					     p->tx_topo, p->rx_topo);

		if (IS_ERR(cvp))
			return PTR_ERR(cvp);
		p->runtime->sessions[Q6VOICE_SERVICE_CVP] = cvp;
	}

	if (p->v->sid >= 0 && !p->runtime->cal_ready) {
		const struct firmware *proc_columns = NULL;

		ret = q6voice_load_cal_mem(p->v, mvm, &p->runtime->devcfg_mem,
					   "ime/vocproc-devcfg.bin");
		if (!ret)
			ret = q6cvp_register_dev_cfg(cvp, &p->runtime->devcfg_mem);
		if (ret) {
			q6voice_free_cal_mem(mvm, &p->runtime->devcfg_mem);
			dev_warn(dev, "voice devcfg registration failed (non-fatal): %d\n", ret);
		} else {
			ret = q6voice_load_cal_mem(p->v, mvm, &p->runtime->static_mem,
						   "ime/vocproc-static.bin");
			if (!ret)
				ret = request_firmware(&proc_columns, "ime/vocproc-columns.bin",
						       mvm->dev);
			if (!ret)
				ret = q6cvp_register_cal(cvp, &p->runtime->static_mem,
							 proc_columns->data, proc_columns->size);
			if (proc_columns)
				release_firmware(proc_columns);
			if (ret) {
				q6voice_free_cal_mem(mvm, &p->runtime->static_mem);
				dev_warn(dev, "voice static cal registration failed (non-fatal): %d\n", ret);
			}
			p->runtime->cal_ready = true;
		}
	}

	ret = q6cvp_enable(cvp, true);
	if (ret) {
		dev_err(dev, "failed to enable cvp: %d\n", ret);
		goto cvp_err;
	}

	ret = q6mvm_attach(mvm, cvp, true);
	if (ret) {
		dev_err(dev, "failed to attach cvp to mvm: %d\n", ret);
		goto attach_err;
	}

	ret = q6cvs_set_sidetone(cvs, false);
	if (ret)
		dev_warn(dev, "failed to disable cvs sidetone: %d\n", ret);

	ret = q6cvs_set_tx_mute(cvs, false);
	if (ret)
		dev_err(dev, "failed to unmute tx stream: %d\n", ret);

	ret = q6cvp_set_tx_mute(cvp, false);
	if (ret)
		dev_err(dev, "failed to unmute tx device: %d\n", ret);

	ret = q6mvm_start(mvm, true);
	if (ret) {
		dev_err(dev, "failed to start voice: %d\n", ret);
		goto start_err;
	}

	return ret;

start_err:
	q6mvm_start(mvm, false);
attach_err:
	q6mvm_attach(mvm, cvp, false);
cvp_err:
	q6cvp_enable(cvp, false);
	return ret;
}

int q6voice_start(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime) {
		p->runtime = kzalloc_obj(*p->runtime, GFP_KERNEL);
		if (!p->runtime) {
			ret = -ENOMEM;
			goto out;
		}
	}

	if (p->runtime->started & BIT(capture)) {
		ret = -EALREADY;
		goto out;
	}

	p->runtime->started |= BIT(capture);

	/* FIXME: For now we only start if both RX/TX are active */
	if (p->runtime->started != 3)
		goto out;

	ret = q6voice_path_start(p);
	if (ret) {
		p->runtime->started &= ~BIT(capture);
		dev_err(v->dev, "failed to start path %d: %d\n", path, ret);
		goto out;
	}

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_start);

static void q6voice_path_stop(struct q6voice_path *p)
{
	struct device *dev = p->v->dev;
	struct q6voice_session *mvm = p->runtime->sessions[Q6VOICE_SERVICE_MVM];
	struct q6voice_session *cvp = p->runtime->sessions[Q6VOICE_SERVICE_CVP];
	int ret;

	dev_dbg(dev, "stop path %d\n", p->type);

	ret = q6mvm_start(mvm, false);
	if (ret)
		dev_err(dev, "failed to stop voice: %d\n", ret);

	ret = q6mvm_attach(mvm, cvp, false);
	if (ret)
		dev_err(dev, "failed to detach cvp from mvm: %d\n", ret);

	ret = q6cvp_enable(cvp, false);
	if (ret)
		dev_err(dev, "failed to disable cvp: %d\n", ret);
}

static void q6voice_path_destroy(struct q6voice_path *p)
{
	struct q6voice_path_runtime *runtime = p->runtime;
	enum q6voice_service_type svc;

	if (runtime->cal_ready) {
		if (runtime->static_mem.data)
			q6cvp_deregister_cal(runtime->sessions[Q6VOICE_SERVICE_CVP]);
		q6cvp_deregister_dev_cfg(runtime->sessions[Q6VOICE_SERVICE_CVP]);
	}
	q6voice_free_cal_mem(runtime->sessions[Q6VOICE_SERVICE_MVM],
			     &runtime->devcfg_mem);
	q6voice_free_cal_mem(runtime->sessions[Q6VOICE_SERVICE_MVM],
			     &runtime->static_mem);

	for (svc = 0; svc < Q6VOICE_SERVICE_COUNT; ++svc) {
		if (runtime->sessions[svc])
			q6voice_session_release(runtime->sessions[svc]);
	}

	p->runtime = NULL;
	kfree(runtime);
}

int q6voice_stop(struct q6voice *v, enum q6voice_path_type path, bool capture)
{
	struct q6voice_path *p = &v->paths[path];
	int ret = 0;

	mutex_lock(&p->lock);
	if (!p->runtime || !(p->runtime->started & BIT(capture)))
		goto out;

	if (p->runtime->started == 3)
		q6voice_path_stop(p);

	p->runtime->started &= ~BIT(capture);

	if (p->runtime->started == 0)
		q6voice_path_destroy(p);

out:
	mutex_unlock(&p->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(q6voice_stop);

static void q6voice_free(void *data)
{
	struct q6voice *v = data;
	enum q6voice_path_type path;

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		mutex_lock(&p->lock);
		if (p->runtime) {
			dev_warn(v->dev,
				 "q6voice_remove() called while path %d is active\n",
				 path);

			if (p->runtime->started == 3)
				q6voice_path_stop(p);
			q6voice_path_destroy(p);
		}
		mutex_unlock(&p->lock);
		mutex_destroy(&p->lock);
	}
}

struct q6voice *q6voice_create(struct device *dev, bool cvd_v2_3)
{
	struct of_phandle_args args;
	struct q6voice *v;
	enum q6voice_path_type path;
	int ret;

	v = devm_kzalloc(dev, sizeof(*v), GFP_KERNEL);
	if (!v)
		return ERR_PTR(-ENOMEM);

	v->dev = dev;
	v->cvd_v2_3 = cvd_v2_3;
	if (of_parse_phandle_with_fixed_args(dev->of_node, "iommus", 1, 0, &args) == 0) {
		v->sid = args.args[0] & SID_MASK_DEFAULT;
		of_node_put(args.np);
	} else {
		v->sid = -1;
	}

	for (path = 0; path < Q6VOICE_PATH_COUNT; ++path) {
		struct q6voice_path *p = &v->paths[path];

		p->v = v;
		p->type = path;
		p->tx_topo = VSS_IVOCPROC_TOPOLOGY_ID_TX_SM_ECNS;
		p->rx_topo = VSS_IVOCPROC_TOPOLOGY_ID_RX_DEFAULT;
		mutex_init(&p->lock);
	}

	ret = devm_add_action(dev, q6voice_free, v);
	if (ret)
		return ERR_PTR(ret);

	return v;
}
EXPORT_SYMBOL_GPL(q6voice_create);

int q6voice_get_port(struct q6voice *v, enum q6voice_path_type path,
		     bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_port;
	else
		return p->rx_port;
}
EXPORT_SYMBOL_GPL(q6voice_get_port);

void q6voice_set_port(struct q6voice *v, enum q6voice_path_type path,
		      bool capture, int index)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_port = index;
	else
		p->rx_port = index;
}
EXPORT_SYMBOL_GPL(q6voice_set_port);

u32 q6voice_get_topology(struct q6voice *v, enum q6voice_path_type path,
			 bool capture)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		return p->tx_topo;
	else
		return p->rx_topo;
}
EXPORT_SYMBOL_GPL(q6voice_get_topology);

void q6voice_set_topology(struct q6voice *v, enum q6voice_path_type path,
			  bool capture, u32 topo)
{
	struct q6voice_path *p = &v->paths[path];

	if (capture)
		p->tx_topo = topo;
	else
		p->rx_topo = topo;
}
EXPORT_SYMBOL_GPL(q6voice_set_topology);

MODULE_AUTHOR("Stephan Gerhold <stephan@gerhold.net>");
MODULE_DESCRIPTION("Q6Voice driver");
MODULE_LICENSE("GPL");
