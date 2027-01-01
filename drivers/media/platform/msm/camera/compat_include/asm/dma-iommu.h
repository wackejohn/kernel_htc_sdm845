/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_ASM_DMA_IOMMU_H
#define _COMPAT_ASM_DMA_IOMMU_H

#include <linux/iommu.h>
#include <linux/dma-mapping.h>

struct dma_iommu_mapping {
	struct iommu_domain *domain;
	struct device *dev;
};

#endif /* _COMPAT_ASM_DMA_IOMMU_H */
