/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_LINUX_MSM_DMA_IOMMU_MAPPING_H
#define _COMPAT_LINUX_MSM_DMA_IOMMU_MAPPING_H

#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/dma-buf.h>

static inline int msm_dma_map_sg_attrs(struct device *dev,
	struct scatterlist *sg, int nents, enum dma_data_direction dir,
	struct dma_buf *dma_buf, unsigned long attrs)
{
	return dma_map_sg_attrs(dev, sg, nents, dir, attrs);
}

static inline void msm_dma_unmap_sg_attrs(struct device *dev,
	struct scatterlist *sgl, int nents, enum dma_data_direction dir,
	struct dma_buf *dma_buf, unsigned long attrs)
{
	dma_unmap_sg_attrs(dev, sgl, nents, dir, attrs);
}

static inline void msm_dma_unmap_sg(struct device *dev,
	struct scatterlist *sgl, int nents, enum dma_data_direction dir,
	struct dma_buf *dma_buf)
{
	dma_unmap_sg(dev, sgl, nents, dir);
}

static inline int msm_dma_unmap_all_for_dev(struct device *dev)
{
	return 0;
}

#endif /* _COMPAT_LINUX_MSM_DMA_IOMMU_MAPPING_H */
