/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _COMPAT_LINUX_MSM_BUS_H
#define _COMPAT_LINUX_MSM_BUS_H

#include <linux/types.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/slab.h>

struct msm_bus_vectors {
	int src;
	int dst;
	uint64_t ab;
	uint64_t ib;
};

struct msm_bus_paths {
	int num_paths;
	struct msm_bus_vectors *vectors;
};

struct msm_bus_scale_pdata {
	struct msm_bus_paths *usecase;
	int num_usecases;
	const char *name;
	unsigned int active_only;
};

static inline struct msm_bus_scale_pdata *msm_bus_pdata_from_node(
	struct platform_device *pdev, struct device_node *of_node)
{
	struct msm_bus_scale_pdata *pdata;
	struct msm_bus_paths *paths;
	struct msm_bus_vectors *vecs;
	u32 num_cases = 0;
	int i;

	if (of_node)
		of_property_read_u32(of_node, "qcom,msm-bus,num-cases", &num_cases);
	if (num_cases == 0) {
		if (of_node && of_property_read_bool(of_node, "qcom,msm-bus-vector-dyn-vote"))
			num_cases = 2;
		else
			num_cases = 8;
	}

	pdata = devm_kzalloc(&pdev->dev, sizeof(*pdata), GFP_KERNEL);
	if (!pdata)
		return NULL;
	paths = devm_kcalloc(&pdev->dev, num_cases, sizeof(*paths), GFP_KERNEL);
	vecs = devm_kcalloc(&pdev->dev, num_cases, sizeof(*vecs), GFP_KERNEL);
	if (!paths || !vecs)
		return NULL;

	for (i = 0; i < num_cases; i++) {
		paths[i].num_paths = 1;
		paths[i].vectors = &vecs[i];
	}
	pdata->usecase = paths;
	pdata->num_usecases = num_cases;
	pdata->name = of_node ? of_node->name : "cam_bus";
	return pdata;
}

static inline uint32_t msm_bus_scale_register_client(
	struct msm_bus_scale_pdata *pdata)
{
	return 1;
}

static inline int msm_bus_scale_client_update_request(
	uint32_t cl, unsigned int index)
{
	return 0;
}

static inline void msm_bus_scale_unregister_client(uint32_t cl)
{
}

#endif /* _COMPAT_LINUX_MSM_BUS_H */
