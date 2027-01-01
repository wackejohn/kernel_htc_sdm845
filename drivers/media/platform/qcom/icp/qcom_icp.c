// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm Spectra 280 ICP (Image Control Processor - Cortex-A5 + BPS + IPE)
 * Mainline Linux driver for SDM845 (HTC U12+).
 *
 * Boots /vendor/firmware/CAMERA_ICP.elf on the Spectra 280 Cortex-A5 over
 * dedicated SMMU IOVA space (0x00000000) and exposes the HFI command/message
 * transport + DMA-BUF IOVA mapping via /dev/qcom_icp.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/scatterlist.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

/* A5 CSR register offsets (in a5_csr resource @ 0x0ac18000) */
#define HFI_REG_A5_HW_VERSION		0x000
#define HFI_REG_A5_CSR_NSEC_RESET	0x004
#define HFI_REG_A5_CSR_A5_CONTROL	0x008
#define HFI_REG_A5_CSR_A2HOSTINTEN	0x010
#define HFI_REG_A5_CSR_A2HOSTINT	0x014
#define HFI_REG_A5_CSR_A2HOSTINTCLR	0x018
#define HFI_REG_A5_CSR_A2HOSTINTSTATUS	0x01c
#define HFI_REG_A5_CSR_HOST2ICPINT	0x030
#define HFI_REG_FW_VERSION		0x044
#define HFI_REG_HOST_ICP_INIT_REQUEST	0x048
#define HFI_REG_ICP_HOST_INIT_RESPONSE	0x04c
#define HFI_REG_SHARED_MEM_PTR		0x050
#define HFI_REG_SHARED_MEM_SIZE		0x054
#define HFI_REG_QTBL_PTR		0x058
#define HFI_REG_UNCACHED_HEAP_PTR	0x05c
#define HFI_REG_UNCACHED_HEAP_SIZE	0x060
#define HFI_REG_SFR_PTR			0x068
#define HFI_REG_QDSS_IOVA		0x06c
#define HFI_REG_QDSS_IOVA_SIZE		0x070
#define HFI_REG_A5_CSR_A5_STATUS	0x200

#define ICP_FLAG_CSR_WAKE_UP_EN		BIT(4)
#define ICP_FLAG_CSR_A5_EN		BIT(9)
#define ICP_CSR_EN_CLKGATE_WFI		BIT(12)

#define INTR_ENABLE			BIT(0)
#define INTR_ENABLE_WD0			BIT(1)
#define ICP_INIT_RESP_SUCCESS		1
#define ICP_INIT_RESP_FAILED		2

/* HFI commands & messages */
#define HFI_CMD_SYS_INIT		0x00010001
#define HFI_CMD_SYS_PC_PREP		0x00010002
#define HFI_CMD_SYS_PING		0x00010005
#define HFI_MSG_SYS_INIT_DONE		0x00020001
#define HFI_MSG_SYS_PING_ACK		0x00020006

/* Fixed IOVA memory layout in private ICP SMMU domain */
#define ICP_IOVA_FW_BASE		0x00000000UL
#define ICP_IOVA_FW_SIZE		0x00500000UL	/* 5 MB */
#define ICP_IOVA_SHMEM_BASE		0x00500000UL
#define ICP_IOVA_SHMEM_SIZE		0x00100000UL	/* 1 MB */
#define ICP_IOVA_HEAP_BASE		0x00600000UL
#define ICP_IOVA_HEAP_SIZE		0x00200000UL	/* 2 MB */
#define ICP_IOVA_QDSS_BASE		0x00800000UL
#define ICP_IOVA_QDSS_SIZE		0x00100000UL	/* 1 MB */

/* Offsets within SHMEM (1 MB) */
#define SHMEM_OFF_QTBL			0x00000
#define SHMEM_OFF_CMD_Q			0x02000
#define SHMEM_OFF_MSG_Q			0x03000
#define SHMEM_OFF_DBG_Q			0x04000
#define SHMEM_OFF_SFR			0x20000
#define SHMEM_OFF_USER			0x40000
#define SHMEM_USER_BYTES		(ICP_IOVA_SHMEM_SIZE - SHMEM_OFF_USER) /* 768 KB @ IOVA 0x00540000 */

#define ICP_CMD_Q_BYTES			4096
#define ICP_MSG_Q_BYTES			4096
#define ICP_DBG_Q_BYTES			102400
#define ICP_SFR_BYTES			4096

/* Userspace ioctl ABI */
#define QCOM_ICP_IOC_MAGIC		'I'
struct qcom_icp_info {
	__u32 hw_version;
	__u32 fw_version;
	__u32 booted;
	__u32 ping_ok;
};

struct qcom_icp_packet {
	__u32 size_bytes;
	__u32 timeout_ms;
	__u64 data_ptr;
};

struct qcom_icp_dmabuf_map {
	__s32 fd;
	__u32 flags;
	__u64 iova;
	__u64 size;
};

#define QCOM_ICP_IOC_BOOT		_IOR(QCOM_ICP_IOC_MAGIC, 1, struct qcom_icp_info)
#define QCOM_ICP_IOC_SEND_CMD		_IOW(QCOM_ICP_IOC_MAGIC, 2, struct qcom_icp_packet)
#define QCOM_ICP_IOC_RECV_MSG		_IOWR(QCOM_ICP_IOC_MAGIC, 3, struct qcom_icp_packet)
#define QCOM_ICP_IOC_MAP_DMABUF		_IOWR(QCOM_ICP_IOC_MAGIC, 4, struct qcom_icp_dmabuf_map)
#define QCOM_ICP_IOC_UNMAP_DMABUF	_IOW(QCOM_ICP_IOC_MAGIC, 5, struct qcom_icp_dmabuf_map)

#define ICP_IOVA_DMABUF_BASE		0x01000000UL
#define ICP_IOVA_DMABUF_END		0x40000000UL

struct hfi_qtbl_hdr {
	u32 qtbl_version;
	u32 qtbl_size;
	u32 qtbl_qhdr0_offset;
	u32 qtbl_qhdr_size;
	u32 qtbl_num_q;
	u32 qtbl_num_active_q;
} __packed;

struct hfi_q_hdr {
	u32 dummy[15];
	u32 qhdr_status;
	u32 dummy1[15];
	u32 qhdr_start_addr;
	u32 dummy2[15];
	u32 qhdr_type;
	u32 dummy3[15];
	u32 qhdr_q_size;
	u32 dummy4[15];
	u32 qhdr_pkt_size;
	u32 dummy5[15];
	u32 qhdr_pkt_drop_cnt;
	u32 dummy6[15];
	u32 qhdr_rx_wm;
	u32 dummy7[15];
	u32 qhdr_tx_wm;
	u32 dummy8[15];
	u32 qhdr_rx_req;
	u32 dummy9[15];
	u32 qhdr_tx_req;
	u32 dummy10[15];
	u32 qhdr_rx_irq_status;
	u32 dummy11[15];
	u32 qhdr_tx_irq_status;
	u32 dummy12[15];
	u32 qhdr_read_idx;
	u32 dummy13[15];
	u32 qhdr_write_idx;
	u32 dummy14[15];
};

struct hfi_qtbl {
	struct hfi_qtbl_hdr q_tbl_hdr;
	struct hfi_q_hdr q_hdr[4];
};

struct icp_region {
	struct page **pages;
	unsigned int nr_pages;
	void *vaddr;
	unsigned long iova;
	size_t size;
};

struct icp_dmabuf_entry {
	struct list_head node;
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	unsigned long iova;
	size_t size;
};

struct qcom_icp {
	struct device *dev;
	struct miscdevice miscdev;
	void __iomem *qgic_base;
	void __iomem *sierra_base;
	void __iomem *csr_base;
	int irq;

	struct clk_bulk_data *clks;
	int num_clks;

	struct device **pd_devs;
	struct device_link **pd_links;
	int num_pds;

	struct icc_path *icc_sf;

	struct iommu_domain *domain;
	struct icp_region fw_reg;
	struct icp_region shmem_reg;
	struct icp_region heap_reg;
	struct icp_region qdss_reg;

	struct list_head dmabufs;
	unsigned long next_iova;

	struct mutex lock;
	struct completion msg_comp;
	bool booted;
	bool ping_ok;
	u32 hw_version;
	u32 fw_version;
};

static int icp_alloc_region(struct qcom_icp *icp, struct icp_region *reg,
			    unsigned long iova, size_t size)
{
	unsigned int nr_pages = PAGE_ALIGN(size) >> PAGE_SHIFT;
	unsigned int i, mapped = 0;
	int ret;

	reg->pages = kvmalloc_array(nr_pages, sizeof(struct page *), GFP_KERNEL);
	if (!reg->pages)
		return -ENOMEM;

	for (i = 0; i < nr_pages; i++) {
		reg->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!reg->pages[i]) {
			ret = -ENOMEM;
			goto err_pages;
		}
	}

	reg->vaddr = vmap(reg->pages, nr_pages, VM_MAP, pgprot_writecombine(PAGE_KERNEL));
	if (!reg->vaddr) {
		ret = -ENOMEM;
		goto err_pages;
	}

	int prot = IOMMU_READ | IOMMU_WRITE;
	/*
	 * A5 CPU (SID 0x107a) fetches firmware instructions as Privileged (PNU=1),
	 * requiring IOMMU_PRIV on FW, whereas BPS_CDM/IPE DMA engines (SID 0x1030)
	 * read SHMEM/HEAP as Unprivileged (PNU=0), which faults if IOMMU_PRIV is set.
	 */
	if (iova == ICP_IOVA_FW_BASE)
		prot |= IOMMU_PRIV;

	for (i = 0; i < nr_pages; i++) {
		ret = iommu_map(icp->domain, iova + (unsigned long)i * PAGE_SIZE,
				page_to_phys(reg->pages[i]), PAGE_SIZE,
				prot, GFP_KERNEL);
		if (ret)
			goto err_unmap;
		mapped++;
	}

	reg->nr_pages = nr_pages;
	reg->iova = iova;
	reg->size = nr_pages * PAGE_SIZE;
	return 0;

err_unmap:
	if (mapped)
		iommu_unmap(icp->domain, iova, (size_t)mapped * PAGE_SIZE);
	vunmap(reg->vaddr);
	reg->vaddr = NULL;
err_pages:
	for (i = 0; i < nr_pages; i++) {
		if (reg->pages[i])
			__free_page(reg->pages[i]);
	}
	kvfree(reg->pages);
	reg->pages = NULL;
	return ret;
}

static void icp_free_region(struct qcom_icp *icp, struct icp_region *reg)
{
	unsigned int i;

	if (!reg->pages)
		return;

	iommu_unmap(icp->domain, reg->iova, reg->size);
	if (reg->vaddr) {
		vunmap(reg->vaddr);
		reg->vaddr = NULL;
	}
	for (i = 0; i < reg->nr_pages; i++) {
		if (reg->pages[i])
			__free_page(reg->pages[i]);
	}
	kvfree(reg->pages);
	reg->pages = NULL;
	reg->nr_pages = 0;
}

static irqreturn_t qcom_icp_irq(int irq, void *data)
{
	struct qcom_icp *icp = data;
	u32 status;

	status = readl(icp->csr_base + HFI_REG_A5_CSR_A2HOSTINTSTATUS);
	writel(status, icp->csr_base + HFI_REG_A5_CSR_A2HOSTINTCLR);

	if (status & BIT(1))
		dev_warn_ratelimited(icp->dev, "Spectra 280 A5 watchdog IRQ (0x%x)\n", status);

	complete_all(&icp->msg_comp);
	return IRQ_HANDLED;
}

static int qcom_icp_write_cmd(struct qcom_icp *icp, const void *pkt, u32 size_bytes)
{
	struct hfi_qtbl *qtbl = icp->shmem_reg.vaddr + SHMEM_OFF_QTBL;
	struct hfi_q_hdr *hdr = &qtbl->q_hdr[0];
	u32 *qbuf = icp->shmem_reg.vaddr + SHMEM_OFF_CMD_Q;
	u32 q_size = hdr->qhdr_q_size;
	u32 pkt_words = DIV_ROUND_UP(size_bytes, 4);
	u32 rd = hdr->qhdr_read_idx;
	u32 wr = hdr->qhdr_write_idx;
	u32 free_words, i;
	const u32 *src = pkt;

	if (!size_bytes || pkt_words >= q_size)
		return -EINVAL;

	free_words = (wr >= rd) ? (q_size - (wr - rd) - 1) : (rd - wr - 1);
	if (pkt_words > free_words)
		return -ENOSPC;

	for (i = 0; i < pkt_words; i++) {
		qbuf[wr] = src[i];
		wr = (wr + 1) % q_size;
	}

	wmb();
	hdr->qhdr_write_idx = wr;
	wmb();

	reinit_completion(&icp->msg_comp);
	writel(1, icp->csr_base + HFI_REG_A5_CSR_HOST2ICPINT);
	return 0;
}

static int qcom_icp_read_msg(struct qcom_icp *icp, void *out, u32 max_bytes, u32 *out_bytes)
{
	struct hfi_qtbl *qtbl = icp->shmem_reg.vaddr + SHMEM_OFF_QTBL;
	struct hfi_q_hdr *hdr = &qtbl->q_hdr[1];
	u32 *qbuf = icp->shmem_reg.vaddr + SHMEM_OFF_MSG_Q;
	u32 q_size = hdr->qhdr_q_size;
	u32 rd = hdr->qhdr_read_idx;
	u32 wr = hdr->qhdr_write_idx;
	u32 pkt_bytes, pkt_words, i;
	u32 *dst = out;

	rmb();
	if (rd == wr)
		return -EAGAIN;

	pkt_bytes = qbuf[rd] & 0xFFFF;
	if (pkt_bytes < 4 || pkt_bytes > max_bytes)
		return -EMSGSIZE;

	pkt_words = DIV_ROUND_UP(pkt_bytes, 4);
	for (i = 0; i < pkt_words; i++) {
		dst[i] = qbuf[rd];
		rd = (rd + 1) % q_size;
	}

	wmb();
	hdr->qhdr_read_idx = rd;
	wmb();

	*out_bytes = pkt_bytes;
	return 0;
}

static int qcom_icp_wait_msg_locked(struct qcom_icp *icp, void *out, u32 max_bytes,
				    u32 *out_bytes, u32 timeout_ms)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(timeout_ms);
	int ret;

	for (;;) {
		ret = qcom_icp_read_msg(icp, out, max_bytes, out_bytes);
		if (ret != -EAGAIN)
			return ret;
		if (!timeout_ms || time_after_eq(jiffies, deadline))
			return -ETIMEDOUT;
		reinit_completion(&icp->msg_comp);
		/* Re-check after reinit_completion to avoid lost wakeup */
		ret = qcom_icp_read_msg(icp, out, max_bytes, out_bytes);
		if (ret != -EAGAIN)
			return ret;
		mutex_unlock(&icp->lock);
		wait_for_completion_timeout(&icp->msg_comp,
					    min_t(unsigned long, deadline - jiffies,
						  msecs_to_jiffies(50)));
		mutex_lock(&icp->lock);
	}
}

static int qcom_icp_map_dmabuf_locked(struct qcom_icp *icp, s32 fd, u64 *out_iova, u64 *out_size)
{
	struct icp_dmabuf_entry *ent;
	struct scatterlist *sg;
	unsigned long cur_iova;
	size_t total = 0;
	int i, ret;

	ent = kzalloc(sizeof(*ent), GFP_KERNEL);
	if (!ent)
		return -ENOMEM;

	ent->dmabuf = dma_buf_get(fd);
	if (IS_ERR(ent->dmabuf)) {
		ret = PTR_ERR(ent->dmabuf);
		goto err_free;
	}

	ent->attach = dma_buf_attach(ent->dmabuf, icp->dev);
	if (IS_ERR(ent->attach)) {
		ret = PTR_ERR(ent->attach);
		goto err_put;
	}

	ent->sgt = dma_buf_map_attachment(ent->attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(ent->sgt)) {
		ret = PTR_ERR(ent->sgt);
		goto err_detach;
	}

	for_each_sgtable_sg(ent->sgt, sg, i)
		total += PAGE_ALIGN(sg->length);

	if (!total || icp->next_iova + total > ICP_IOVA_DMABUF_END) {
		ret = -ENOMEM;
		goto err_unmap_att;
	}

	ent->iova = icp->next_iova;
	ent->size = total;
	cur_iova = ent->iova;

	for_each_sgtable_sg(ent->sgt, sg, i) {
		size_t len = PAGE_ALIGN(sg->length);
		phys_addr_t pa = page_to_phys(sg_page(sg));

		ret = iommu_map(icp->domain, cur_iova, pa, len,
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret) {
			if (cur_iova > ent->iova)
				iommu_unmap(icp->domain, ent->iova, cur_iova - ent->iova);
			goto err_unmap_att;
		}
		cur_iova += len;
	}

	icp->next_iova = ALIGN(ent->iova + total, SZ_64K);
	list_add_tail(&ent->node, &icp->dmabufs);
	*out_iova = ent->iova;
	*out_size = ent->size;
	return 0;

err_unmap_att:
	dma_buf_unmap_attachment(ent->attach, ent->sgt, DMA_BIDIRECTIONAL);
err_detach:
	dma_buf_detach(ent->dmabuf, ent->attach);
err_put:
	dma_buf_put(ent->dmabuf);
err_free:
	kfree(ent);
	return ret;
}

static void qcom_icp_unmap_entry(struct qcom_icp *icp, struct icp_dmabuf_entry *ent)
{
	iommu_unmap(icp->domain, ent->iova, ent->size);
	dma_buf_unmap_attachment(ent->attach, ent->sgt, DMA_BIDIRECTIONAL);
	dma_buf_detach(ent->dmabuf, ent->attach);
	dma_buf_put(ent->dmabuf);
	list_del(&ent->node);
	kfree(ent);
}

static int qcom_icp_load_fw(struct qcom_icp *icp)
{
	const struct firmware *fw;
	const struct elf32_hdr *ehdr;
	const struct elf32_phdr *phdr;
	int ret, i;

	ret = request_firmware(&fw, "CAMERA_ICP.elf", icp->dev);
	if (ret) {
		dev_err(icp->dev, "Failed to request CAMERA_ICP.elf: %d\n", ret);
		return ret;
	}

	if (fw->size < sizeof(*ehdr)) {
		ret = -EINVAL;
		goto out_rel;
	}

	ehdr = (const struct elf32_hdr *)fw->data;
	if (memcmp(ehdr->e_ident, ELFMAG, SELFMAG) ||
	    ehdr->e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr->e_machine != EM_ARM) {
		dev_err(icp->dev, "Invalid CAMERA_ICP.elf header\n");
		ret = -EINVAL;
		goto out_rel;
	}

	memset(icp->fw_reg.vaddr, 0, icp->fw_reg.size);
	phdr = (const struct elf32_phdr *)(fw->data + ehdr->e_phoff);
	for (i = 0; i < ehdr->e_phnum; i++, phdr++) {
		if (!phdr->p_flags || !phdr->p_filesz)
			continue;
		if (phdr->p_vaddr + phdr->p_filesz > icp->fw_reg.size ||
		    phdr->p_offset + phdr->p_filesz > fw->size) {
			dev_err(icp->dev, "ELF segment %d out of bounds\n", i);
			ret = -EINVAL;
			goto out_rel;
		}
		memcpy(icp->fw_reg.vaddr + phdr->p_vaddr,
		       fw->data + phdr->p_offset, phdr->p_filesz);
	}
	wmb();
	dev_info(icp->dev, "Loaded CAMERA_ICP.elf (%zu bytes, %u segments)\n",
		 fw->size, ehdr->e_phnum);

out_rel:
	release_firmware(fw);
	return ret;
}

static void qcom_icp_init_qtbl(struct qcom_icp *icp)
{
	struct hfi_qtbl *qtbl = icp->shmem_reg.vaddr + SHMEM_OFF_QTBL;
	u32 *sfr = icp->shmem_reg.vaddr + SHMEM_OFF_SFR;

	memset(icp->shmem_reg.vaddr, 0, icp->shmem_reg.size);

	qtbl->q_tbl_hdr.qtbl_version = 0xFFFFFFFF;
	qtbl->q_tbl_hdr.qtbl_size = sizeof(struct hfi_qtbl);
	qtbl->q_tbl_hdr.qtbl_qhdr0_offset = sizeof(struct hfi_qtbl_hdr);
	qtbl->q_tbl_hdr.qtbl_qhdr_size = sizeof(struct hfi_q_hdr);
	qtbl->q_tbl_hdr.qtbl_num_q = 3;
	qtbl->q_tbl_hdr.qtbl_num_active_q = 3;

	/* Q_CMD (Host -> FW) */
	qtbl->q_hdr[0].qhdr_status = 1;
	qtbl->q_hdr[0].qhdr_start_addr = ICP_IOVA_SHMEM_BASE + SHMEM_OFF_CMD_Q;
	qtbl->q_hdr[0].qhdr_type = 0; /* Q_CMD, INTR_MODE */
	qtbl->q_hdr[0].qhdr_q_size = ICP_CMD_Q_BYTES >> 2;
	qtbl->q_hdr[0].qhdr_rx_wm = 1;
	qtbl->q_hdr[0].qhdr_tx_wm = 1;
	qtbl->q_hdr[0].qhdr_rx_req = 1;

	/* Q_MSG (FW -> Host) */
	qtbl->q_hdr[1].qhdr_status = 1;
	qtbl->q_hdr[1].qhdr_start_addr = ICP_IOVA_SHMEM_BASE + SHMEM_OFF_MSG_Q;
	qtbl->q_hdr[1].qhdr_type = 1; /* Q_MSG, INTR_MODE */
	qtbl->q_hdr[1].qhdr_q_size = ICP_MSG_Q_BYTES >> 2;
	qtbl->q_hdr[1].qhdr_rx_wm = 1;
	qtbl->q_hdr[1].qhdr_tx_wm = 1;
	qtbl->q_hdr[1].qhdr_rx_req = 1;

	/* Q_DBG (FW -> Host) */
	qtbl->q_hdr[2].qhdr_status = 1;
	qtbl->q_hdr[2].qhdr_start_addr = ICP_IOVA_SHMEM_BASE + SHMEM_OFF_DBG_Q;
	qtbl->q_hdr[2].qhdr_type = 2; /* Q_DBG */
	qtbl->q_hdr[2].qhdr_q_size = ICP_DBG_Q_BYTES >> 2;
	qtbl->q_hdr[2].qhdr_rx_wm = 1;
	qtbl->q_hdr[2].qhdr_tx_wm = 1024;

	*sfr = ICP_SFR_BYTES;
	wmb();
}

static int qcom_icp_boot_locked(struct qcom_icp *icp)
{
	u32 status = 0;
	u32 msg[64];
	u32 msg_len = 0;
	int ret;

	if (icp->booted)
		return 0;

	ret = pm_runtime_resume_and_get(icp->dev);
	if (ret < 0) {
		dev_err(icp->dev, "Failed to power on ICP domains: %d\n", ret);
		return ret;
	}

	ret = clk_bulk_prepare_enable(icp->num_clks, icp->clks);
	if (ret) {
		dev_err(icp->dev, "Failed to enable ICP clocks: %d\n", ret);
		pm_runtime_put(icp->dev);
		return ret;
	}

	if (icp->icc_sf) {
		ret = icc_set_bw(icp->icc_sf, 400000, 1000000);
		if (ret)
			dev_warn(icp->dev, "Failed to vote CAMNOC_SF bandwidth: %d\n", ret);
	}

	ret = qcom_icp_load_fw(icp);
	if (ret)
		goto err_clks;

	qcom_icp_init_qtbl(icp);

	/* Release A5 CPU & QGIC from reset (keep WFI clock gating off so HOST2ICPINT wakes A5) */
	writel(ICP_FLAG_CSR_A5_EN, icp->csr_base + HFI_REG_A5_CSR_A5_CONTROL);
	writel(0x10, icp->csr_base + HFI_REG_A5_CSR_NSEC_RESET);
	writel(ICP_FLAG_CSR_A5_EN | ICP_FLAG_CSR_WAKE_UP_EN,
	       icp->csr_base + HFI_REG_A5_CSR_A5_CONTROL);

	writel(ICP_IOVA_SHMEM_BASE + SHMEM_OFF_QTBL, icp->csr_base + HFI_REG_QTBL_PTR);
	writel(ICP_IOVA_SHMEM_BASE + SHMEM_OFF_SFR, icp->csr_base + HFI_REG_SFR_PTR);
	writel(ICP_IOVA_SHMEM_BASE, icp->csr_base + HFI_REG_SHARED_MEM_PTR);
	writel(ICP_IOVA_SHMEM_SIZE, icp->csr_base + HFI_REG_SHARED_MEM_SIZE);
	writel(ICP_IOVA_HEAP_BASE, icp->csr_base + HFI_REG_UNCACHED_HEAP_PTR);
	writel(ICP_IOVA_HEAP_SIZE, icp->csr_base + HFI_REG_UNCACHED_HEAP_SIZE);
	writel(ICP_IOVA_QDSS_BASE, icp->csr_base + HFI_REG_QDSS_IOVA);
	writel(ICP_IOVA_QDSS_SIZE, icp->csr_base + HFI_REG_QDSS_IOVA_SIZE);
	writel(1, icp->csr_base + HFI_REG_HOST_ICP_INIT_REQUEST);

	icp->hw_version = readl(icp->csr_base + HFI_REG_A5_HW_VERSION);

	ret = readl_poll_timeout(icp->csr_base + HFI_REG_ICP_HOST_INIT_RESPONSE,
				 status, status != 0, 1000, 500000);
	if (ret || status != ICP_INIT_RESP_SUCCESS) {
		dev_err(icp->dev, "ICP A5 init failed: ret=%d status=%u hw=0x%x fw=0x%x\n",
			ret, status, icp->hw_version,
			readl(icp->csr_base + HFI_REG_FW_VERSION));
		ret = -ETIMEDOUT;
		goto err_clks;
	}

	icp->fw_version = readl(icp->csr_base + HFI_REG_FW_VERSION);
	writel(INTR_ENABLE | INTR_ENABLE_WD0, icp->csr_base + HFI_REG_A5_CSR_A2HOSTINTEN);
	icp->booted = true;
	msleep(20);

	dev_info(icp->dev, "Spectra 280 ICP booted! hw_ver=0x%08x fw_ver=0x%08x\n",
		 icp->hw_version, icp->fw_version);

	/* Send HFI_CMD_SYS_INIT (8 bytes: size=8, opcode=HFI_CMD_SYS_INIT) */
	{
		u32 init_cmd[2] = { 8, HFI_CMD_SYS_INIT };
		struct hfi_qtbl *qtbl = icp->shmem_reg.vaddr + SHMEM_OFF_QTBL;
		if (qcom_icp_write_cmd(icp, init_cmd, sizeof(init_cmd)) == 0) {
			if (qcom_icp_wait_msg_locked(icp, msg, sizeof(msg), &msg_len, 1000) == 0) {
				dev_info(icp->dev, "HFI SYS_INIT reply: len=%u op=0x%08x err=%u\n",
					 msg_len, msg[1], msg[2]);
			} else {
				dev_info(icp->dev, "HFI SYS_INIT no reply: cmd(%u/%u) msg(%u/%u) dbg(%u/%u) int=0x%x a5=0x%x\n",
					 qtbl->q_hdr[0].qhdr_read_idx, qtbl->q_hdr[0].qhdr_write_idx,
					 qtbl->q_hdr[1].qhdr_read_idx, qtbl->q_hdr[1].qhdr_write_idx,
					 qtbl->q_hdr[2].qhdr_read_idx, qtbl->q_hdr[2].qhdr_write_idx,
					 readl(icp->csr_base + HFI_REG_A5_CSR_A2HOSTINTSTATUS),
					 readl(icp->csr_base + HFI_REG_A5_CSR_A5_STATUS));
			}
		}
	}

	/* Send HFI_CMD_SYS_PING (16 bytes: size=16, opcode=HFI_CMD_SYS_PING, u64 user_data) */
	{
		u32 ping_cmd[4] = { 16, HFI_CMD_SYS_PING, 0x12345678, 0x0 };
		if (qcom_icp_write_cmd(icp, ping_cmd, sizeof(ping_cmd)) == 0) {
			if (qcom_icp_wait_msg_locked(icp, msg, sizeof(msg), &msg_len, 500) == 0 &&
			    msg[1] == HFI_MSG_SYS_PING_ACK) {
				icp->ping_ok = true;
				dev_info(icp->dev, "Spectra 280 HFI PING ACK OK! (echo=0x%08x)\n",
					 msg[2]);
			}
		}
	}

	return 0;

err_clks:
	clk_bulk_disable_unprepare(icp->num_clks, icp->clks);
	pm_runtime_put(icp->dev);
	return ret;
}

static ssize_t dbg_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct qcom_icp *icp = dev_get_drvdata(dev);
	struct hfi_qtbl *qtbl = icp->shmem_reg.vaddr + SHMEM_OFF_QTBL;
	u8 *dbg = icp->shmem_reg.vaddr + SHMEM_OFF_DBG_Q;
	u32 total_bytes = min_t(u32, qtbl->q_hdr[2].qhdr_write_idx * 4, ICP_DBG_Q_BYTES);
	u32 start = (total_bytes > 3600) ? (total_bytes - 3600) : 0;
	u32 i, out = 0;

	if (!icp->booted)
		return sysfs_emit(buf, "not booted\n");

	out += scnprintf(buf + out, PAGE_SIZE - out,
			 "ICP_DBG: booted=%d DBG_WR=%u\n",
			 icp->booted, total_bytes);

	for (i = start; i < total_bytes && out < PAGE_SIZE - 1; i++) {
		char c = dbg[i];
		if ((c >= 32 && c <= 126) || c == '\n' || c == '\t')
			buf[out++] = c;
	}
	buf[out] = '\0';
	return out;
}
static DEVICE_ATTR_RO(dbg);

static ssize_t boot_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct qcom_icp *icp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "booted=%d ping_ok=%d hw=0x%08x fw=0x%08x\n",
			  icp->booted, icp->ping_ok, icp->hw_version, icp->fw_version);
}

static ssize_t boot_store(struct device *dev, struct device_attribute *attr,
			  const char *buf, size_t count)
{
	struct qcom_icp *icp = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&icp->lock);
	ret = qcom_icp_boot_locked(icp);
	mutex_unlock(&icp->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(boot);

static long qcom_icp_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct qcom_icp *icp = container_of(filp->private_data, struct qcom_icp, miscdev);
	int ret = 0;

	switch (cmd) {
	case QCOM_ICP_IOC_BOOT: {
		struct qcom_icp_info info = {};

		mutex_lock(&icp->lock);
		ret = qcom_icp_boot_locked(icp);
		info.hw_version = icp->hw_version;
		info.fw_version = icp->fw_version;
		info.booted = icp->booted;
		info.ping_ok = icp->ping_ok;
		mutex_unlock(&icp->lock);
		if (ret)
			return ret;
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case QCOM_ICP_IOC_SEND_CMD: {
		struct qcom_icp_packet pkt;
		void *kbuf;

		if (copy_from_user(&pkt, (void __user *)arg, sizeof(pkt)))
			return -EFAULT;
		if (!pkt.size_bytes || pkt.size_bytes > ICP_CMD_Q_BYTES - 16)
			return -EINVAL;
		kbuf = memdup_user(u64_to_user_ptr(pkt.data_ptr), pkt.size_bytes);
		if (IS_ERR(kbuf))
			return PTR_ERR(kbuf);
		mutex_lock(&icp->lock);
		if (!icp->booted)
			ret = -ENODEV;
		else
			ret = qcom_icp_write_cmd(icp, kbuf, pkt.size_bytes);
		mutex_unlock(&icp->lock);
		kfree(kbuf);
		return ret;
	}
	case QCOM_ICP_IOC_RECV_MSG: {
		struct qcom_icp_packet pkt;
		void *kbuf;
		u32 got = 0;

		if (copy_from_user(&pkt, (void __user *)arg, sizeof(pkt)))
			return -EFAULT;
		if (!pkt.size_bytes || pkt.size_bytes > ICP_MSG_Q_BYTES)
			return -EINVAL;
		kbuf = kzalloc(pkt.size_bytes, GFP_KERNEL);
		if (!kbuf)
			return -ENOMEM;

		mutex_lock(&icp->lock);
		ret = qcom_icp_wait_msg_locked(icp, kbuf, pkt.size_bytes, &got, pkt.timeout_ms);
		mutex_unlock(&icp->lock);
		if (!ret) {
			pkt.size_bytes = got;
			if (copy_to_user(u64_to_user_ptr(pkt.data_ptr), kbuf, got) ||
			    copy_to_user((void __user *)arg, &pkt, sizeof(pkt)))
				ret = -EFAULT;
		}
		kfree(kbuf);
		return ret;
	}
	case QCOM_ICP_IOC_MAP_DMABUF: {
		struct qcom_icp_dmabuf_map req;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		mutex_lock(&icp->lock);
		ret = qcom_icp_map_dmabuf_locked(icp, req.fd, &req.iova, &req.size);
		mutex_unlock(&icp->lock);
		if (!ret && copy_to_user((void __user *)arg, &req, sizeof(req)))
			return -EFAULT;
		return ret;
	}
	case QCOM_ICP_IOC_UNMAP_DMABUF: {
		struct qcom_icp_dmabuf_map req;
		struct icp_dmabuf_entry *ent, *tmp;

		if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
			return -EFAULT;
		ret = -ENOENT;
		mutex_lock(&icp->lock);
		list_for_each_entry_safe(ent, tmp, &icp->dmabufs, node) {
			if (ent->iova == req.iova) {
				qcom_icp_unmap_entry(icp, ent);
				ret = 0;
				break;
			}
		}
		mutex_unlock(&icp->lock);
		return ret;
	}
	default:
		return -ENOTTY;
	}
}

static int qcom_icp_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct qcom_icp *icp = container_of(filp->private_data, struct qcom_icp, miscdev);
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long off_pages = SHMEM_OFF_USER >> PAGE_SHIFT;
	unsigned long nr_pages = size >> PAGE_SHIFT;
	unsigned long i;

	if (size > SHMEM_USER_BYTES || (size & ~PAGE_MASK))
		return -EINVAL;

	vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
	for (i = 0; i < nr_pages; i++) {
		int ret = vm_insert_page(vma, vma->vm_start + (i << PAGE_SHIFT),
					 icp->shmem_reg.pages[off_pages + i]);
		if (ret)
			return ret;
	}
	return 0;
}

static const struct file_operations qcom_icp_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = qcom_icp_ioctl,
	.compat_ioctl = qcom_icp_ioctl,
	.mmap = qcom_icp_mmap,
};

static int qcom_icp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct qcom_icp *icp;
	int ret, i;

	icp = devm_kzalloc(dev, sizeof(*icp), GFP_KERNEL);
	if (!icp)
		return -ENOMEM;

	icp->dev = dev;
	mutex_init(&icp->lock);
	init_completion(&icp->msg_comp);
	INIT_LIST_HEAD(&icp->dmabufs);
	icp->next_iova = ICP_IOVA_DMABUF_BASE;
	dma_set_mask_and_coherent(dev, DMA_BIT_MASK(64));
	platform_set_drvdata(pdev, icp);

	icp->qgic_base = devm_platform_ioremap_resource_byname(pdev, "a5_qgic");
	if (IS_ERR(icp->qgic_base))
		return PTR_ERR(icp->qgic_base);

	icp->sierra_base = devm_platform_ioremap_resource_byname(pdev, "a5_sierra");
	if (IS_ERR(icp->sierra_base))
		return PTR_ERR(icp->sierra_base);

	/* All HFI/A5 control registers live in a5_sierra (0x0ac10000) */
	icp->csr_base = icp->sierra_base;

	icp->irq = platform_get_irq(pdev, 0);
	if (icp->irq < 0)
		return icp->irq;

	icp->num_clks = devm_clk_bulk_get_all(dev, &icp->clks);
	if (icp->num_clks < 0)
		return dev_err_probe(dev, icp->num_clks, "Failed to get clocks\n");

	icp->icc_sf = devm_of_icc_get(dev, "camnoc-sf");
	if (IS_ERR(icp->icc_sf)) {
		if (PTR_ERR(icp->icc_sf) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_warn(dev, "Optional camnoc-sf interconnect unavailable: %ld\n",
			 PTR_ERR(icp->icc_sf));
		icp->icc_sf = NULL;
	}

	/* Attach all power domains (TITAN_TOP_GDSC, BPS_GDSC, IPE_0_GDSC) */
	icp->num_pds = of_count_phandle_with_args(dev->of_node, "power-domains",
						  "#power-domain-cells");
	if (icp->num_pds > 1) {
		icp->pd_devs = devm_kcalloc(dev, icp->num_pds, sizeof(*icp->pd_devs), GFP_KERNEL);
		icp->pd_links = devm_kcalloc(dev, icp->num_pds, sizeof(*icp->pd_links), GFP_KERNEL);
		if (!icp->pd_devs || !icp->pd_links)
			return -ENOMEM;
		for (i = 0; i < icp->num_pds; i++) {
			icp->pd_devs[i] = dev_pm_domain_attach_by_id(dev, i);
			if (IS_ERR(icp->pd_devs[i]))
				return dev_err_probe(dev, PTR_ERR(icp->pd_devs[i]),
						     "Failed to attach PD %d\n", i);
			icp->pd_links[i] = device_link_add(dev, icp->pd_devs[i],
							   DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME |
							   DL_FLAG_RPM_ACTIVE);
		}
	}

	/* Create dedicated unmanaged IOMMU domain so CAMERA_ICP.elf maps at IOVA 0x0 */
	icp->domain = iommu_paging_domain_alloc(dev);
	if (IS_ERR(icp->domain))
		return dev_err_probe(dev, PTR_ERR(icp->domain), "Failed to alloc IOMMU domain\n");

	ret = iommu_attach_device(icp->domain, dev);
	if (ret) {
		dev_err(dev, "Failed to attach IOMMU domain: %d\n", ret);
		goto err_domain;
	}

	ret = icp_alloc_region(icp, &icp->fw_reg, ICP_IOVA_FW_BASE, ICP_IOVA_FW_SIZE);
	if (ret)
		goto err_detach;
	ret = icp_alloc_region(icp, &icp->shmem_reg, ICP_IOVA_SHMEM_BASE, ICP_IOVA_SHMEM_SIZE);
	if (ret)
		goto err_fw;
	ret = icp_alloc_region(icp, &icp->heap_reg, ICP_IOVA_HEAP_BASE, ICP_IOVA_HEAP_SIZE);
	if (ret)
		goto err_shmem;
	ret = icp_alloc_region(icp, &icp->qdss_reg, ICP_IOVA_QDSS_BASE, ICP_IOVA_QDSS_SIZE);
	if (ret)
		goto err_heap;

	ret = devm_request_irq(dev, icp->irq, qcom_icp_irq, IRQF_TRIGGER_RISING,
			       "qcom_icp", icp);
	if (ret)
		goto err_qdss;

	icp->miscdev.minor = MISC_DYNAMIC_MINOR;
	icp->miscdev.name = "qcom_icp";
	icp->miscdev.fops = &qcom_icp_fops;
	ret = misc_register(&icp->miscdev);
	if (ret)
		goto err_qdss;

	pm_runtime_enable(dev);

	device_create_file(dev, &dev_attr_boot);
	device_create_file(dev, &dev_attr_dbg);
	dev_info(dev, "Qualcomm Spectra 280 ICP ready (/dev/qcom_icp, %d clks, %d PDs)\n",
		 icp->num_clks, icp->num_pds);
	return 0;

err_qdss:
	icp_free_region(icp, &icp->qdss_reg);
err_heap:
	icp_free_region(icp, &icp->heap_reg);
err_shmem:
	icp_free_region(icp, &icp->shmem_reg);
err_fw:
	icp_free_region(icp, &icp->fw_reg);
err_detach:
	iommu_detach_device(icp->domain, dev);
err_domain:
	iommu_domain_free(icp->domain);
	return ret;
}

static void qcom_icp_remove(struct platform_device *pdev)
{
	struct qcom_icp *icp = platform_get_drvdata(pdev);
	struct icp_dmabuf_entry *ent, *tmp;

	device_remove_file(&pdev->dev, &dev_attr_boot);
	device_remove_file(&pdev->dev, &dev_attr_dbg);
	misc_deregister(&icp->miscdev);
	mutex_lock(&icp->lock);
	list_for_each_entry_safe(ent, tmp, &icp->dmabufs, node)
		qcom_icp_unmap_entry(icp, ent);
	mutex_unlock(&icp->lock);
	if (icp->booted)
		clk_bulk_disable_unprepare(icp->num_clks, icp->clks);
	icp_free_region(icp, &icp->qdss_reg);
	icp_free_region(icp, &icp->heap_reg);
	icp_free_region(icp, &icp->shmem_reg);
	icp_free_region(icp, &icp->fw_reg);
	iommu_detach_device(icp->domain, &pdev->dev);
	iommu_domain_free(icp->domain);
}

static const struct of_device_id qcom_icp_of_match[] = {
	{ .compatible = "qcom,sdm845-icp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, qcom_icp_of_match);

static struct platform_driver qcom_icp_driver = {
	.probe = qcom_icp_probe,
	.remove = qcom_icp_remove,
	.driver = {
		.name = "qcom-icp",
		.of_match_table = qcom_icp_of_match,
	},
};
module_platform_driver(qcom_icp_driver);

MODULE_DESCRIPTION("Qualcomm Spectra 280 ICP Hardware ISP Driver");
MODULE_LICENSE("GPL");
