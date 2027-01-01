/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_LINUX_ION_H
#define _COMPAT_LINUX_ION_H

#include <linux/types.h>
#include <linux/slab.h>
#include <linux/mm.h>
#include <linux/fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/iosys-map.h>
#include <linux/err.h>

#define ION_FLAG_CACHED			1
#define ION_FLAG_SECURE			(1U << 31)
#define ION_FLAG_CP_CAMERA		(1U << 15)
#define ION_FLAG_CP_CAMERA_PREVIEW	(1U << 29)

#define ION_IS_CACHED(__flags)		((__flags) & ION_FLAG_CACHED)

#define ION_HEAP(bit)			(1U << (bit))
#define ION_SYSTEM_HEAP_ID		25
#define ION_QSECOM_HEAP_ID		7
#define ION_SECURE_HEAP_ID		9
#define ION_SECURE_DISPLAY_HEAP_ID	10
#define ION_CAMERA_HEAP_ID		20

#define ION_IOC_CLEAN_CACHES		1
#define ION_IOC_INV_CACHES		2
#define ION_IOC_CLEAN_INV_CACHES	3

struct ion_client {
	struct dma_heap *heap;
	struct dma_heap *heap_uncached;
};

struct ion_handle {
	struct dma_buf *dmabuf;
	struct iosys_map vmap;
	bool vmapped;
	unsigned long flags;
};

static inline struct ion_client *msm_ion_client_create(const char *name)
{
	struct ion_client *client;

	client = kzalloc(sizeof(*client), GFP_KERNEL);
	if (!client)
		return ERR_PTR(-ENOMEM);
	client->heap = dma_heap_find("system");
	client->heap_uncached = dma_heap_find("system-uncached");
	return client;
}

static inline void ion_client_destroy(struct ion_client *client)
{
	if (IS_ERR_OR_NULL(client))
		return;
	if (client->heap)
		dma_heap_put(client->heap);
	if (client->heap_uncached)
		dma_heap_put(client->heap_uncached);
	kfree(client);
}

static inline struct ion_handle *ion_alloc(struct ion_client *client,
	size_t len, size_t align, unsigned int heap_id_mask, unsigned int flags)
{
	struct ion_handle *hdl;
	struct dma_buf *dmabuf;
	struct dma_heap *target_heap;

	if (IS_ERR_OR_NULL(client))
		return ERR_PTR(-EINVAL);
	if (flags & ION_FLAG_CACHED) {
		if (!client->heap)
			client->heap = dma_heap_find("system");
		target_heap = client->heap;
	} else {
		if (!client->heap_uncached)
			client->heap_uncached = dma_heap_find("system-uncached");
		target_heap = client->heap_uncached ? client->heap_uncached : client->heap;
	}
	if (!target_heap)
		return ERR_PTR(-ENODEV);

	dmabuf = dma_heap_buffer_alloc(target_heap, PAGE_ALIGN(len),
		O_RDWR | O_CLOEXEC, 0);
	if (IS_ERR(dmabuf))
		return ERR_CAST(dmabuf);

	hdl = kzalloc(sizeof(*hdl), GFP_KERNEL);
	if (!hdl) {
		dma_buf_put(dmabuf);
		return ERR_PTR(-ENOMEM);
	}
	hdl->dmabuf = dmabuf;
	hdl->flags = flags;
	return hdl;
}

static inline void ion_free(struct ion_client *client, struct ion_handle *hdl)
{
	if (IS_ERR_OR_NULL(hdl))
		return;
	if (hdl->vmapped && hdl->dmabuf) {
		dma_buf_vunmap_unlocked(hdl->dmabuf, &hdl->vmap);
		hdl->vmapped = false;
	}
	if (hdl->dmabuf)
		dma_buf_put(hdl->dmabuf);
	kfree(hdl);
}

static inline struct dma_buf *ion_share_dma_buf(struct ion_client *client,
	struct ion_handle *hdl)
{
	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf)
		return ERR_PTR(-EINVAL);
	get_dma_buf(hdl->dmabuf);
	return hdl->dmabuf;
}

static inline int ion_share_dma_buf_fd(struct ion_client *client,
	struct ion_handle *hdl)
{
	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf)
		return -EINVAL;
	get_dma_buf(hdl->dmabuf);
	return dma_buf_fd(hdl->dmabuf, O_CLOEXEC);
}

static inline struct ion_handle *ion_import_dma_buf_fd(
	struct ion_client *client, int fd)
{
	struct ion_handle *hdl;
	struct dma_buf *dmabuf;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return ERR_CAST(dmabuf);

	hdl = kzalloc(sizeof(*hdl), GFP_KERNEL);
	if (!hdl) {
		dma_buf_put(dmabuf);
		return ERR_PTR(-ENOMEM);
	}
	hdl->dmabuf = dmabuf;
	hdl->flags = ION_FLAG_CACHED;
	return hdl;
}

static inline void *ion_map_kernel(struct ion_client *client,
	struct ion_handle *hdl)
{
	int rc;

	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf)
		return ERR_PTR(-EINVAL);
	if (hdl->vmapped)
		return hdl->vmap.vaddr;

	rc = dma_buf_vmap_unlocked(hdl->dmabuf, &hdl->vmap);
	if (rc)
		return ERR_PTR(rc);
	hdl->vmapped = true;
	return hdl->vmap.vaddr;
}

static inline void ion_unmap_kernel(struct ion_client *client,
	struct ion_handle *hdl)
{
	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf || !hdl->vmapped)
		return;
	dma_buf_vunmap_unlocked(hdl->dmabuf, &hdl->vmap);
	hdl->vmapped = false;
}

static inline int ion_handle_get_size(struct ion_client *client,
	struct ion_handle *hdl, size_t *size)
{
	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf || !size)
		return -EINVAL;
	*size = hdl->dmabuf->size;
	return 0;
}

static inline int ion_handle_get_flags(struct ion_client *client,
	struct ion_handle *hdl, unsigned long *flags)
{
	if (IS_ERR_OR_NULL(hdl) || !flags)
		return -EINVAL;
	*flags = hdl->flags;
	return 0;
}

static inline int msm_ion_do_cache_op(struct ion_client *client,
	struct ion_handle *hdl, void *vaddr, unsigned long len, unsigned int cmd)
{
	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf)
		return -EINVAL;
	if (cmd == ION_IOC_CLEAN_CACHES)
		return dma_buf_end_cpu_access(hdl->dmabuf, DMA_TO_DEVICE);
	if (cmd == ION_IOC_INV_CACHES)
		return dma_buf_begin_cpu_access(hdl->dmabuf, DMA_FROM_DEVICE);
	dma_buf_begin_cpu_access(hdl->dmabuf, DMA_BIDIRECTIONAL);
	return dma_buf_end_cpu_access(hdl->dmabuf, DMA_BIDIRECTIONAL);
}

static inline int ion_phys(struct ion_client *client, struct ion_handle *hdl,
	ion_phys_addr_t *addr, size_t *len)
{
	if (IS_ERR_OR_NULL(hdl) || !hdl->dmabuf || !addr || !len)
		return -EINVAL;
	*addr = 0;
	*len = hdl->dmabuf->size;
	return 0;
}

#endif /* _COMPAT_LINUX_ION_H */
