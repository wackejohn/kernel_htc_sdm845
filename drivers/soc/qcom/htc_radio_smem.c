// SPDX-License-Identifier: GPL-2.0-only
/*
 * HTC radio SMEM: the board data the modem of HTC phones reads at boot
 *
 * Ported from HTC's drivers/htc_radio/htc_radio_smem.c (U12+). The modem
 * picks its RF configuration by the SKU, CID and PID that HTC's kernel puts
 * in SMEM_ID_VENDOR0, filled from the /chosen/radio node that ABL adds to
 * its DT (U-Boot passes it on). Without them the modem has no radio
 * interfaces and stays offline. The ROM version comes from userspace,
 * through the rom_ver parameter (HTC's init writes ro.product.version).
 */

#include <linux/build_bug.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/soc/qcom/smem.h>
#include <linux/string.h>

#define HTC_RADIO_SMEM_ITEM	134	/* SMEM_ID_VENDOR0 */
#define HTC_RADIO_SMEM_VERSION	0x20170119

struct htc_smem_type {
	u32 version;
	u32 struct_size;
	u32 htc_smem_pid;
	u32 htc_smem_app_run_mode;
	u8 htc_rom_ver[16];
	u8 htc_smem_skuid[48];
	u32 htc_smem_factory_reset;
	u32 htc_smem_ce_radio_dbg_flag;
	u32 htc_smem_ce_radio_dbg_flag_ext1;
	u32 htc_smem_ce_radio_dbg_flag_ext2;
	u32 secure_flag;
	u8 htc_smem_cid[8];
	u8 htc_smem_radio_parameter[4];
	u8 reserved[1936];
};
static_assert(sizeof(struct htc_smem_type) == 2048);

static struct htc_smem_type *htc_radio_smem;
static char htc_rom_version[16];

static int htc_radio_smem_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct htc_smem_type *smem;
	struct device_node *np;
	size_t size;
	int ret;

	ret = qcom_smem_alloc(QCOM_SMEM_HOST_ANY, HTC_RADIO_SMEM_ITEM, sizeof(*smem));
	if (ret && ret != -EEXIST)
		return dev_err_probe(dev, ret, "failed to allocate the SMEM item\n");

	smem = qcom_smem_get(QCOM_SMEM_HOST_ANY, HTC_RADIO_SMEM_ITEM, &size);
	if (IS_ERR(smem))
		return dev_err_probe(dev, PTR_ERR(smem), "failed to get the SMEM item\n");
	if (size < sizeof(*smem))
		return dev_err_probe(dev, -EINVAL, "SMEM item too small: %zu\n", size);

	memset(smem, 0, sizeof(*smem));

	np = of_find_node_by_path("/chosen/radio");
	if (!np) {
		dev_err(dev, "no /chosen/radio, the modem gets no board data\n");
		htc_radio_smem = smem;
		return 0;
	}

	smem->version = HTC_RADIO_SMEM_VERSION;
	smem->struct_size = sizeof(*smem);
	of_property_read_u32(np, "htc_smem_app_run_mode", &smem->htc_smem_app_run_mode);
	of_property_read_u32(np, "htc_smem_radio_dbg_flag", &smem->htc_smem_ce_radio_dbg_flag);
	of_property_read_u32(np, "htc_smem_radio_dbg_flag_ext1",
			     &smem->htc_smem_ce_radio_dbg_flag_ext1);
	of_property_read_u32(np, "htc_smem_radio_dbg_flag_ext2",
			     &smem->htc_smem_ce_radio_dbg_flag_ext2);
	of_property_read_u8_array(np, "htc_rom_ver", smem->htc_rom_ver,
				  sizeof(smem->htc_rom_ver));
	strscpy(htc_rom_version, smem->htc_rom_ver, sizeof(htc_rom_version));
	of_property_read_u32(np, "htc_smem_pid", &smem->htc_smem_pid);
	of_property_read_u8_array(np, "htc_smem_cid", smem->htc_smem_cid,
				  sizeof(smem->htc_smem_cid));
	of_property_read_u8_array(np, "sku_id", smem->htc_smem_skuid,
				  sizeof(smem->htc_smem_skuid));
	of_property_read_u8_array(np, "modem_reserve", smem->htc_smem_radio_parameter,
				  sizeof(smem->htc_smem_radio_parameter));
	of_property_read_u32(np, "htc_smem_factory_reset", &smem->htc_smem_factory_reset);
	of_node_put(np);

	htc_radio_smem = smem;
	dev_info(dev, "pid 0x%x, cid %.8s, run mode %u\n", smem->htc_smem_pid,
		 smem->htc_smem_cid, smem->htc_smem_app_run_mode);

	return 0;
}

/* "a.b.c.d" */
static int htc_radio_set_rom_ver(const char *val, const struct kernel_param *kp)
{
	char ver[sizeof(htc_rom_version)];
	unsigned int a, b, c, d;

	strscpy(ver, val, sizeof(ver));
	strim(ver);
	if (sscanf(ver, "%u.%u.%u.%u", &a, &b, &c, &d) != 4)
		return -EINVAL;

	if (htc_radio_smem) {
		pr_info("htc_radio_smem: ROM version %s => %s\n",
			htc_radio_smem->htc_rom_ver, ver);
		strscpy(htc_radio_smem->htc_rom_ver, ver, sizeof(htc_radio_smem->htc_rom_ver));
	}

	return param_set_copystring(ver, kp);
}

static const struct kernel_param_ops htc_radio_rom_ver_ops = {
	.set = htc_radio_set_rom_ver,
	.get = param_get_string,
};

static struct kparam_string htc_radio_rom_ver = {
	.maxlen = sizeof(htc_rom_version),
	.string = htc_rom_version,
};
module_param_cb(rom_ver, &htc_radio_rom_ver_ops, &htc_radio_rom_ver, 0644);

static const struct of_device_id htc_radio_smem_of_match[] = {
	{ .compatible = "htc,radio-smem" },
	{ }
};
MODULE_DEVICE_TABLE(of, htc_radio_smem_of_match);

static struct platform_driver htc_radio_smem_driver = {
	.probe = htc_radio_smem_probe,
	.driver = {
		.name = "htc_radio_smem",
		.of_match_table = htc_radio_smem_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(htc_radio_smem_driver);

MODULE_DESCRIPTION("HTC radio SMEM driver");
MODULE_LICENSE("GPL");
