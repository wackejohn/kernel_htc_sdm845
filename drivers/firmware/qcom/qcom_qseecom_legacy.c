// SPDX-License-Identifier: GPL-2.0-only

#include <linux/debugfs.h>
#include <linux/dma-buf.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/firmware/qcom/qcom_qseecom.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/qseecom.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define QSEECOM_LEGACY_RESULT_SUCCESS		0
#define QSEECOM_LEGACY_RESULT_INCOMPLETE	1
#define QSEECOM_LEGACY_RESULT_BLOCKED_ON_LISTENER	2
#define QSEOS_VERSION_14			0x14

struct qseecom_legacy_listener {
	struct list_head node;
	u32 id;
	size_t size;
	size_t user_size;
	void __user *user_buf;
	void *tz_buf;
	wait_queue_head_t receive_wq;
	wait_queue_head_t response_wq;
	wait_queue_head_t active_wq;
	bool receive_pending;
	bool response_pending;
	bool abort;
	unsigned int active;
};

static LIST_HEAD(qseecom_legacy_listeners);
static DEFINE_MUTEX(qseecom_legacy_listener_lock);
static DEFINE_MUTEX(qseecom_legacy_app_lock);
static bool qseecom_legacy_commonlib_loaded;
static bool qseecom_legacy_commonlib64_loaded;

struct qseecom_legacy_context {
	struct qseecom_client *client;
	struct qseecom_legacy_listener *listener;
};

static int qseecom_legacy_open(struct inode *inode, struct file *file)
{
	struct qseecom_legacy_context *ctx;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	file->private_data = ctx;
	return 0;
}

static void qseecom_legacy_unregister_listener(struct qseecom_legacy_context *ctx)
{
	struct qseecom_legacy_listener *listener = ctx->listener;

	if (!listener)
		return;

	mutex_lock(&qseecom_legacy_listener_lock);
	listener->abort = true;
	wake_up_interruptible(&listener->receive_wq);
	wake_up_interruptible(&listener->response_wq);
	wake_up_interruptible(&listener->active_wq);
	while (listener->active) {
		mutex_unlock(&qseecom_legacy_listener_lock);
		wait_event(listener->active_wq, !listener->active);
		mutex_lock(&qseecom_legacy_listener_lock);
	}
	list_del(&listener->node);
	mutex_unlock(&qseecom_legacy_listener_lock);

	qcom_scm_qseecom_listener_unregister(listener->id);
	qcom_tzmem_free(listener->tz_buf);
	kfree(listener);
	ctx->listener = NULL;
}

static int qseecom_legacy_release(struct inode *inode, struct file *file)
{
	struct qseecom_legacy_context *ctx = file->private_data;

	qseecom_legacy_unregister_listener(ctx);
	kfree(ctx);
	return 0;
}

static int qseecom_legacy_get_version(unsigned long arg)
{
	struct qseecom_qseos_version_req req = {};

	/*
	 * Downstream qseecom separates TZ's QSEE version (e.g. 0x1400000)
	 * from the driver's QSEOS ABI version (QSEOS_VERSION_14 = 0x14).
	 * libQSEEComAPI checks handle->qseos_version == 0x14 in
	 * QSEECom_receive_req() before copying listener requests out of
	 * the shared buffer; returning 0x1400000 breaks fs_start (POSIX
	 * file listener) and causes every TA open()/stat() to fail.
	 */
	req.qseos_version = QSEOS_VERSION_14;

	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;

	return 0;
}

static int qseecom_legacy_query_app(struct qseecom_legacy_context *ctx,
				    unsigned long arg)
{
	struct qseecom_qseos_app_load_query req = {};
	struct qseecom_client *client;
	int ret;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	req.app_name[MAX_APP_NAME_SIZE - 1] = '\0';
	ret = qcom_qseecom_client_lookup(req.app_name, &client);
	if (ret)
		return ret;

	if (client) {
		ctx->client = client;
		req.app_id = client->app_id;
		req.app_arch = client->app_arch;
	} else {
		ret = qcom_scm_qseecom_app_get_id(req.app_name, &req.app_id);
		if (ret == -ENOENT)
			ret = 0;
		if (ret)
			return ret;
	}

	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;

	return client ? -EEXIST : 0;
}

static int qseecom_legacy_process_response(u32 app_id,
		struct qcom_scm_qseecom_response *response);

static int qseecom_legacy_load_commonlib(const char *name)
{
	struct qcom_scm_qseecom_response response;
	const struct firmware *fw = NULL;
	struct qcom_tzmem_pool *pool;
	char path[MAX_APP_NAME_SIZE + 8];
	void *image = NULL;
	size_t image_size;
	size_t mdt_size;
	size_t offset;
	int images;
	int ret;
	int i;

	snprintf(path, sizeof(path), "%s.mdt", name);
	ret = request_firmware(&fw, path, NULL);
	if (ret)
		return ret;
	if (fw->size < sizeof(Elf64_Ehdr) ||
	    memcmp(fw->data, ELFMAG, SELFMAG)) {
		ret = -EINVAL;
		goto out;
	}

	if (fw->data[EI_CLASS] == ELFCLASS32)
		images = ((Elf32_Ehdr *)fw->data)->e_phnum;
	else if (fw->data[EI_CLASS] == ELFCLASS64)
		images = ((Elf64_Ehdr *)fw->data)->e_phnum;
	else {
		ret = -EINVAL;
		goto out;
	}
	image_size = fw->size;
	mdt_size = image_size;

	for (i = 0; i < images; i++) {
		snprintf(path, sizeof(path), "%s.b%02d", name, i);
		release_firmware(fw);
		fw = NULL;
		ret = request_firmware(&fw, path, NULL);
		if (ret)
			goto out;
		if (image_size > SZ_2M - fw->size) {
			ret = -EINVAL;
			goto out;
		}
		image_size += fw->size;
	}

	pool = qcom_qseecom_get_ta_tzmem_pool();
	if (!pool) {
		ret = -ENODEV;
		goto out;
	}
	image = qcom_tzmem_alloc(pool, image_size, GFP_KERNEL);
	if (!image) {
		ret = -ENOMEM;
		goto out;
	}

	snprintf(path, sizeof(path), "%s.mdt", name);
	release_firmware(fw);
	fw = NULL;
	ret = request_firmware(&fw, path, NULL);
	if (ret)
		goto out_free;
	memcpy(image, fw->data, fw->size);
	offset = fw->size;

	for (i = 0; i < images; i++) {
		snprintf(path, sizeof(path), "%s.b%02d", name, i);
		release_firmware(fw);
		fw = NULL;
		ret = request_firmware(&fw, path, NULL);
		if (ret)
			goto out_free;
		memcpy(image + offset, fw->data, fw->size);
		offset += fw->size;
	}

	ret = qcom_scm_qseecom_commonlib_load(image, image_size, mdt_size,
					      &response);
	if (!ret)
		ret = qseecom_legacy_process_response(0, &response);

out_free:
	qcom_tzmem_free(image);
out:
	if (fw)
		release_firmware(fw);
	return ret;
}

static int qseecom_legacy_load_app(struct qseecom_legacy_context *ctx,
				   unsigned long arg)
{
	struct qseecom_load_img_req req = {};
	struct qcom_scm_qseecom_response response;
	struct qcom_tzmem_pool *pool;
	struct iosys_map map;
	struct dma_buf *dmabuf;
	struct qseecom_client *client;
	void *image = NULL;
	bool retry;
	int ret;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	req.img_name[MAX_APP_NAME_SIZE - 1] = '\0';
	ret = qcom_qseecom_client_lookup(req.img_name, &client);
	if (ret)
		return ret;
	if (client) {
		ctx->client = client;
		req.app_id = client->app_id;
		goto out_copy;
	}

	if (!req.img_len || req.img_len > SZ_2M || req.mdt_len > req.img_len ||
	    (req.app_arch != ELFCLASS32 && req.app_arch != ELFCLASS64))
		return -EINVAL;

	retry = req.app_arch == ELFCLASS32;
	if (req.app_arch == ELFCLASS32 && !qseecom_legacy_commonlib_loaded) {
		ret = qseecom_legacy_load_commonlib("cmnlib");
		if (ret)
			pr_warn("cmnlib load returned %d; trying TA load\n", ret);
		else
			qseecom_legacy_commonlib_loaded = true;
	}
	if (req.app_arch == ELFCLASS64 && !qseecom_legacy_commonlib64_loaded) {
		ret = qseecom_legacy_load_commonlib("cmnlib64");
		if (ret)
			pr_warn("cmnlib64 load returned %d; trying TA load\n", ret);
		else
			qseecom_legacy_commonlib64_loaded = true;
	}

	dmabuf = dma_buf_get(req.ifd_data_fd);
	if (IS_ERR(dmabuf))
		return PTR_ERR(dmabuf);
	if (req.img_len > dmabuf->size) {
		ret = -EINVAL;
		goto out_put;
	}

	ret = dma_buf_vmap(dmabuf, &map);
	if (ret)
		goto out_put;

	pool = qcom_qseecom_get_ta_tzmem_pool();
	if (!pool) {
		ret = -ENODEV;
		goto out_vunmap;
	}
	image = qcom_tzmem_alloc(pool, req.img_len, GFP_KERNEL);
	if (!image) {
		ret = -ENOMEM;
		goto out_vunmap;
	}
	memcpy(image, map.vaddr, req.img_len);

	for (;;) {
		ret = qcom_scm_qseecom_app_load(image, req.img_len, req.mdt_len,
						&response);
		if (ret == -EINVAL && retry) {
			retry = false;
			continue;
		}
		if (ret)
			goto out_free;
		ret = qseecom_legacy_process_response(0, &response);
		if (ret)
			goto out_free;
		break;
	}

	ret = qcom_qseecom_client_add(req.img_name, response.data, req.app_arch,
				      &client);
	if (ret)
		goto out_free;
	ctx->client = client;
	req.app_id = client->app_id;

out_free:
	qcom_tzmem_free(image);
out_vunmap:
	dma_buf_vunmap(dmabuf, &map);
out_put:
	dma_buf_put(dmabuf);
	if (ret)
		return ret;
out_copy:
	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;
	return 0;
}

static int qseecom_legacy_unload_app(struct qseecom_legacy_context *ctx)
{
	struct qseecom_client *client = ctx->client;
	int ret;

	if (!client || !client->dynamic)
		return 0;

	ret = qcom_scm_qseecom_app_unload(client->app_id);
	if (ret)
		return ret;
	qcom_qseecom_client_remove(client);
	ctx->client = NULL;
	return 0;
}

static int qseecom_legacy_register_listener(struct qseecom_legacy_context *ctx,
					     unsigned long arg)
{
	struct qseecom_register_listener_req req = {};
	struct qseecom_legacy_listener *listener;
	struct qseecom_legacy_listener *pos;
	struct qcom_tzmem_pool *pool;
	int ret;

	if (ctx->listener)
		return -EBUSY;
	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;
	if (!req.sb_size || req.sb_size > SZ_1M ||
	    !access_ok(req.virt_sb_base, req.sb_size))
		return -EINVAL;

	pool = qcom_qseecom_get_tzmem_pool();
	if (!pool)
		return -ENODEV;

	listener = kzalloc_obj(*listener);
	if (!listener)
		return -ENOMEM;
	listener->id = req.listener_id;
	listener->size = PAGE_ALIGN(req.sb_size);
	listener->user_size = req.sb_size;
	listener->user_buf = req.virt_sb_base;
	init_waitqueue_head(&listener->receive_wq);
	init_waitqueue_head(&listener->response_wq);
	init_waitqueue_head(&listener->active_wq);

	listener->tz_buf = qcom_tzmem_alloc(pool, listener->size, GFP_KERNEL);
	if (!listener->tz_buf) {
		kfree(listener);
		return -ENOMEM;
	}

	mutex_lock(&qseecom_legacy_listener_lock);
	list_for_each_entry(pos, &qseecom_legacy_listeners, node) {
		if (pos->id == req.listener_id) {
			mutex_unlock(&qseecom_legacy_listener_lock);
			qcom_tzmem_free(listener->tz_buf);
			kfree(listener);
			return -EBUSY;
		}
	}

	ret = qcom_scm_qseecom_listener_register(listener->id, listener->tz_buf,
						 listener->size);
	if (ret) {
		mutex_unlock(&qseecom_legacy_listener_lock);
		qcom_tzmem_free(listener->tz_buf);
		kfree(listener);
		return ret;
	}

	list_add_tail(&listener->node, &qseecom_legacy_listeners);
	mutex_unlock(&qseecom_legacy_listener_lock);
	ctx->listener = listener;
	return 0;
}

static int qseecom_legacy_receive_req(struct qseecom_legacy_context *ctx)
{
	struct qseecom_legacy_listener *listener = ctx->listener;
	int ret;

	if (!listener)
		return -ENXIO;

	ret = wait_event_interruptible(listener->receive_wq,
				       listener->receive_pending || listener->abort);
	if (ret)
		return ret;
	if (listener->abort)
		return -ENODEV;
	if (copy_to_user(listener->user_buf, listener->tz_buf, listener->user_size))
		return -EFAULT;

	mutex_lock(&qseecom_legacy_listener_lock);
	listener->receive_pending = false;
	mutex_unlock(&qseecom_legacy_listener_lock);
	return 0;
}

static int qseecom_legacy_send_resp(struct qseecom_legacy_context *ctx)
{
	struct qseecom_legacy_listener *listener = ctx->listener;

	if (!listener)
		return -ENXIO;
	if (copy_from_user(listener->tz_buf, listener->user_buf, listener->user_size))
		return -EFAULT;

	mutex_lock(&qseecom_legacy_listener_lock);
	listener->response_pending = true;
	mutex_unlock(&qseecom_legacy_listener_lock);
	wake_up_interruptible(&listener->response_wq);
	return 0;
}

static struct qseecom_legacy_listener *qseecom_legacy_listener_get(u64 id)
{
	struct qseecom_legacy_listener *listener;

	mutex_lock(&qseecom_legacy_listener_lock);
	list_for_each_entry(listener, &qseecom_legacy_listeners, node) {
		if (listener->id == id && !listener->abort) {
			listener->active++;
			mutex_unlock(&qseecom_legacy_listener_lock);
			return listener;
		}
	}
	mutex_unlock(&qseecom_legacy_listener_lock);
	return NULL;
}

static void qseecom_legacy_listener_put(struct qseecom_legacy_listener *listener)
{
	mutex_lock(&qseecom_legacy_listener_lock);
	listener->active--;
	wake_up(&listener->active_wq);
	mutex_unlock(&qseecom_legacy_listener_lock);
}

static int qseecom_legacy_process_listener(u64 id,
		struct qcom_scm_qseecom_response *response)
{
	struct qseecom_legacy_listener *listener;
	u32 status = QSEECOM_LEGACY_RESULT_SUCCESS;
	bool aborted;
	int wait_ret;
	int ret;

	listener = qseecom_legacy_listener_get(id);
	if (!listener)
		return -EINVAL;

	mutex_lock(&qseecom_legacy_listener_lock);
	listener->receive_pending = true;
	mutex_unlock(&qseecom_legacy_listener_lock);
	wake_up_interruptible(&listener->receive_wq);

	wait_ret = wait_event_interruptible(listener->response_wq,
					    listener->response_pending || listener->abort);
	if (wait_ret || listener->abort)
		status = 0xffffffff;

	mutex_lock(&qseecom_legacy_listener_lock);
	listener->response_pending = false;
	aborted = listener->abort;
	mutex_unlock(&qseecom_legacy_listener_lock);
	ret = qcom_scm_qseecom_listener_response(listener->id, status, response);
	qseecom_legacy_listener_put(listener);

	if (wait_ret)
		return wait_ret;
	if (aborted)
		return -ENODEV;
	return ret;
}

static int qseecom_legacy_process_blocked(u32 app_id,
		struct qcom_scm_qseecom_response *response)
{
	struct qseecom_legacy_listener *listener;
	int ret;

	while (response->result == QSEECOM_LEGACY_RESULT_BLOCKED_ON_LISTENER) {
		listener = qseecom_legacy_listener_get(response->data);
		if (!listener)
			return -ENODATA;

		ret = wait_event_interruptible(listener->active_wq,
					       listener->active == 1 || listener->abort);
		if (!ret && !listener->abort)
			ret = qcom_scm_qseecom_continue_blocked_request(app_id,
									response);
		if (!ret && listener->abort)
			ret = -ENODEV;
		qseecom_legacy_listener_put(listener);
		if (ret)
			return ret;
	}

	return 0;
}

static int qseecom_legacy_process_response(u32 app_id,
		struct qcom_scm_qseecom_response *response)
{
	int ret;

	while (response->result != QSEECOM_LEGACY_RESULT_SUCCESS) {
		switch (response->result) {
		case QSEECOM_LEGACY_RESULT_INCOMPLETE:
			ret = qseecom_legacy_process_listener(response->data, response);
			break;
		case QSEECOM_LEGACY_RESULT_BLOCKED_ON_LISTENER:
			ret = qseecom_legacy_process_blocked(app_id, response);
			break;
		default:
			return -EIO;
		}
		if (ret)
			return ret;
	}

	return 0;
}

static int qseecom_legacy_send_cmd(struct qseecom_legacy_context *ctx,
				   unsigned long arg)
{
	struct qseecom_send_cmd_req req = {};
	struct qcom_scm_qseecom_response response;
	struct qcom_tzmem_pool *pool;
	void *cmd = NULL;
	void *rsp = NULL;
	int ret;

	if (!ctx->client)
		return -ENXIO;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	if (!req.cmd_req_buf || !req.resp_buf || !req.cmd_req_len || !req.resp_len ||
	    req.cmd_req_len > SZ_256K || req.resp_len > SZ_256K)
		return -EINVAL;

	pool = qcom_qseecom_get_tzmem_pool();
	if (!pool)
		return -ENODEV;

	cmd = qcom_tzmem_alloc(pool, req.cmd_req_len, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	rsp = qcom_tzmem_alloc(pool, req.resp_len, GFP_KERNEL);
	if (!rsp) {
		ret = -ENOMEM;
		goto out;
	}

	if (copy_from_user(cmd, req.cmd_req_buf, req.cmd_req_len) ||
	    copy_from_user(rsp, req.resp_buf, req.resp_len)) {
		ret = -EFAULT;
		goto out;
	}

	ret = qcom_scm_qseecom_app_send_with_response(ctx->client->app_id,
			cmd, req.cmd_req_len, rsp, req.resp_len, &response);
	if (!ret)
		ret = qseecom_legacy_process_response(ctx->client->app_id, &response);
	if (ret)
		goto out;

	if (copy_to_user(req.resp_buf, rsp, req.resp_len))
		ret = -EFAULT;

out:
	if (rsp)
		qcom_tzmem_free(rsp);
	if (cmd)
		qcom_tzmem_free(cmd);
	return ret;
}

static int qseecom_legacy_send_modfd_cmd(struct qseecom_legacy_context *ctx,
					 unsigned long arg, bool is_64)
{
	struct qseecom_send_modfd_cmd_req req = {};
	struct qcom_scm_qseecom_response response;
	struct qcom_tzmem_pool *pool;
	struct qcom_tzmem_pool *ion_pool;
	struct dma_buf *dmabufs[MAX_ION_FD] = {};
	struct iosys_map maps[MAX_ION_FD] = {};
	void *tz_ions[MAX_ION_FD] = {};
	void *cmd = NULL;
	void *rsp = NULL;
	size_t addr_sz = is_64 ? sizeof(u64) : sizeof(u32);
	int i, ret;

	if (!ctx->client)
		return -ENXIO;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	if (!req.cmd_req_buf || !req.resp_buf || !req.cmd_req_len || !req.resp_len ||
	    req.cmd_req_len > SZ_256K || req.resp_len > SZ_256K)
		return -EINVAL;

	pool = qcom_qseecom_get_tzmem_pool();
	ion_pool = qcom_qseecom_get_ta_tzmem_pool();
	if (!pool || !ion_pool)
		return -ENODEV;

	cmd = qcom_tzmem_alloc(pool, req.cmd_req_len, GFP_KERNEL);
	if (!cmd)
		return -ENOMEM;

	rsp = qcom_tzmem_alloc(pool, req.resp_len, GFP_KERNEL);
	if (!rsp) {
		ret = -ENOMEM;
		goto out;
	}

	if (copy_from_user(cmd, req.cmd_req_buf, req.cmd_req_len) ||
	    copy_from_user(rsp, req.resp_buf, req.resp_len)) {
		ret = -EFAULT;
		goto out;
	}

	for (i = 0; i < MAX_ION_FD; i++) {
		int fd = req.ifd_data[i].fd;
		u32 off = req.ifd_data[i].cmd_buf_offset;
		phys_addr_t phys;

		if (fd <= 0)
			continue;

		if (off > req.cmd_req_len || req.cmd_req_len - off < addr_sz) {
			ret = -EINVAL;
			goto out;
		}

		dmabufs[i] = dma_buf_get(fd);
		if (IS_ERR(dmabufs[i])) {
			ret = PTR_ERR(dmabufs[i]);
			dmabufs[i] = NULL;
			goto out;
		}

		if (!dmabufs[i]->size || dmabufs[i]->size > SZ_8M) {
			ret = -EINVAL;
			goto out;
		}

		ret = dma_buf_begin_cpu_access(dmabufs[i], DMA_BIDIRECTIONAL);
		if (ret)
			goto out;

		ret = dma_buf_vmap(dmabufs[i], &maps[i]);
		if (ret) {
			dma_buf_end_cpu_access(dmabufs[i], DMA_BIDIRECTIONAL);
			goto out;
		}

		tz_ions[i] = qcom_tzmem_alloc(dmabufs[i]->size <= SZ_512K ? pool : ion_pool,
					      dmabufs[i]->size, GFP_KERNEL);
		if (!tz_ions[i]) {
			ret = -ENOMEM;
			goto out;
		}

		memcpy(tz_ions[i], maps[i].vaddr, dmabufs[i]->size);
		phys = qcom_tzmem_to_phys(tz_ions[i]);

		if (is_64) {
			u64 pa64 = (u64)phys;

			memcpy((u8 *)cmd + off, &pa64, sizeof(pa64));
		} else {
			u32 pa32 = (u32)phys;

			memcpy((u8 *)cmd + off, &pa32, sizeof(pa32));
		}
	}

	ret = qcom_scm_qseecom_app_send_with_response(ctx->client->app_id,
			cmd, req.cmd_req_len, rsp, req.resp_len, &response);
	if (!ret)
		ret = qseecom_legacy_process_response(ctx->client->app_id, &response);
	pr_debug("qseecom_modfd: app=%u is64=%d clen=%u rlen=%u fd0=%d off0=%u sz0=%zu pa0=%pa ret=%d rsp0=%08x rsp1=%08x ion0=%08x ion1=%08x ion2=%08x ion3=%08x\n",
			    ctx->client->app_id, is_64, req.cmd_req_len, req.resp_len,
			    req.ifd_data[0].fd, req.ifd_data[0].cmd_buf_offset,
			    dmabufs[0] ? dmabufs[0]->size : 0,
			    tz_ions[0] ? &(phys_addr_t){ qcom_tzmem_to_phys(tz_ions[0]) } : &(phys_addr_t){ 0 },
			    ret,
			    req.resp_len >= 4 ? *(u32 *)rsp : 0,
			    req.resp_len >= 8 ? ((u32 *)rsp)[1] : 0,
			    (tz_ions[0] && dmabufs[0]->size >= 16) ? ((u32 *)tz_ions[0])[0] : 0,
			    (tz_ions[0] && dmabufs[0]->size >= 16) ? ((u32 *)tz_ions[0])[1] : 0,
			    (tz_ions[0] && dmabufs[0]->size >= 16) ? ((u32 *)tz_ions[0])[2] : 0,
			    (tz_ions[0] && dmabufs[0]->size >= 16) ? ((u32 *)tz_ions[0])[3] : 0);
	if (ret)
		goto out;

	for (i = 0; i < MAX_ION_FD; i++) {
		if (tz_ions[i])
			memcpy(maps[i].vaddr, tz_ions[i], dmabufs[i]->size);
	}

	if (copy_to_user(req.resp_buf, rsp, req.resp_len))
		ret = -EFAULT;

out:
	for (i = 0; i < MAX_ION_FD; i++) {
		if (tz_ions[i])
			qcom_tzmem_free(tz_ions[i]);
		if (!iosys_map_is_null(&maps[i])) {
			dma_buf_vunmap(dmabufs[i], &maps[i]);
			dma_buf_end_cpu_access(dmabufs[i], DMA_BIDIRECTIONAL);
		}
		if (dmabufs[i])
			dma_buf_put(dmabufs[i]);
	}
	if (rsp)
		qcom_tzmem_free(rsp);
	if (cmd)
		qcom_tzmem_free(cmd);
	return ret;
}

static long qseecom_legacy_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct qseecom_legacy_context *ctx = file->private_data;

	switch (cmd) {
	case QSEECOM_IOCTL_GET_QSEOS_VERSION_REQ:
		return qseecom_legacy_get_version(arg);
	case QSEECOM_IOCTL_APP_LOADED_QUERY_REQ:
		return qseecom_legacy_query_app(ctx, arg);
	case QSEECOM_IOCTL_LOAD_APP_REQ: {
		int ret;

		mutex_lock(&qseecom_legacy_app_lock);
		ret = qseecom_legacy_load_app(ctx, arg);
		mutex_unlock(&qseecom_legacy_app_lock);
		return ret;
	}
	case QSEECOM_IOCTL_SEND_CMD_REQ: {
		int ret;

		mutex_lock(&qseecom_legacy_app_lock);
		ret = qseecom_legacy_send_cmd(ctx, arg);
		mutex_unlock(&qseecom_legacy_app_lock);
		return ret;
	}
	case QSEECOM_IOCTL_SEND_MODFD_CMD_REQ: {
		int ret;

		mutex_lock(&qseecom_legacy_app_lock);
		ret = qseecom_legacy_send_modfd_cmd(ctx, arg, false);
		mutex_unlock(&qseecom_legacy_app_lock);
		return ret;
	}
	case QSEECOM_IOCTL_SEND_MODFD_CMD_64_REQ: {
		int ret;

		mutex_lock(&qseecom_legacy_app_lock);
		ret = qseecom_legacy_send_modfd_cmd(ctx, arg, true);
		mutex_unlock(&qseecom_legacy_app_lock);
		return ret;
	}
	case QSEECOM_IOCTL_REGISTER_LISTENER_REQ:
		return qseecom_legacy_register_listener(ctx, arg);
	case QSEECOM_IOCTL_UNREGISTER_LISTENER_REQ:
		qseecom_legacy_unregister_listener(ctx);
		return 0;
	case QSEECOM_IOCTL_RECEIVE_REQ:
		return qseecom_legacy_receive_req(ctx);
	case QSEECOM_IOCTL_SEND_RESP_REQ:
		return qseecom_legacy_send_resp(ctx);
	case QSEECOM_IOCTL_SET_MEM_PARAM_REQ:
	case QSEECOM_IOCTL_PERF_ENABLE_REQ:
	case QSEECOM_IOCTL_PERF_DISABLE_REQ:
		return 0;
	case QSEECOM_IOCTL_UNLOAD_APP_REQ: {
		int ret;

		mutex_lock(&qseecom_legacy_app_lock);
		ret = qseecom_legacy_unload_app(ctx);
		mutex_unlock(&qseecom_legacy_app_lock);
		return ret;
	}
	default:
		return -EINVAL;
	}
}

static const struct file_operations qseecom_legacy_fops = {
	.owner = THIS_MODULE,
	.open = qseecom_legacy_open,
	.release = qseecom_legacy_release,
	.unlocked_ioctl = qseecom_legacy_ioctl,
};

static struct miscdevice qseecom_legacy_device = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "qseecom",
	.fops = &qseecom_legacy_fops,
	.mode = 0660,
};

static void *qsee_log_buf;
static struct dentry *qsee_log_dentry;

static ssize_t qsee_log_read(struct file *file, char __user *ubuf,
			     size_t count, loff_t *ppos)
{
	struct qcom_tzmem_pool *pool;
	u16 wrap, offset;
	size_t data_sz = SZ_32K - 4;
	char *buf;
	int ret;

	if (!qsee_log_buf) {
		pool = qcom_qseecom_get_tzmem_pool();
		if (!pool)
			return -ENODEV;
		qsee_log_buf = qcom_tzmem_alloc(pool, SZ_32K, GFP_KERNEL);
		if (!qsee_log_buf)
			return -ENOMEM;
		memset(qsee_log_buf, 0, SZ_32K);
		ret = qcom_scm_qseecom_register_log_buf(qsee_log_buf, SZ_32K);
		if (ret) {
			qcom_tzmem_free(qsee_log_buf);
			qsee_log_buf = NULL;
			return ret;
		}
	}

	wrap = *(u16 *)qsee_log_buf;
	offset = *((u16 *)qsee_log_buf + 1);
	if (offset > data_sz)
		offset = data_sz;
	buf = (char *)qsee_log_buf + 4;
	return simple_read_from_buffer(ubuf, count, ppos, buf,
				       wrap ? data_sz : offset);
}

static const struct file_operations qsee_log_fops = {
	.owner = THIS_MODULE,
	.read = qsee_log_read,
	.llseek = default_llseek,
};

static int __init qseecom_legacy_init(void)
{
	qsee_log_dentry = debugfs_create_file("qsee_log", 0400, NULL, NULL,
					      &qsee_log_fops);
	return misc_register(&qseecom_legacy_device);
}
module_init(qseecom_legacy_init);

static void __exit qseecom_legacy_exit(void)
{
	debugfs_remove(qsee_log_dentry);
	misc_deregister(&qseecom_legacy_device);
}
module_exit(qseecom_legacy_exit);

MODULE_DESCRIPTION("Legacy userspace interface for preloaded Qualcomm QSEE applications");
MODULE_LICENSE("GPL");
