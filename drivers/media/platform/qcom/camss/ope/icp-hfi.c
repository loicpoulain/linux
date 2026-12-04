// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm CAMSS ICP Host-Firmware Interface (HFI)
 *
 * Implements the word-indexed ring-queue protocol used to communicate with
 * the ICP firmware running on the Xtensa DSP.  The host owns the CMD queue
 * write pointer and the MSG/DBG queue read pointers; the firmware owns the
 * complementary pointers.
 *
 * Copyright (c) 2025 Linaro Ltd.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/workqueue.h>

#include "icp-hfi.h"
#include "icp.h"

static bool icp_skip_sysinit;
module_param(icp_skip_sysinit, bool, 0644);
MODULE_PARM_DESC(icp_skip_sysinit,
		 "Debug: boot the firmware but never ring the doorbell");

/* Synchronous command timeout */
#define HFI_CMD_TIMEOUT_MS		2000

/*
 * Boot handshake poll: ~1500 iterations at ~1 ms => ~1.5 s budget. A cold Lx7
 * boot has to run the firmware's own init before it can answer, which can take
 * well over a second; the downstream driver allows the same 1.5 s.
 */
#define HFI_BOOT_POLL_ITERS		1500
#define HFI_BOOT_POLL_DELAY_US		1000

/* -----------------------------------------------------------------------
 * Queue table initialisation
 * ----------------------------------------------------------------------- */

/*
 * hfi_q_init - initialise one queue header inside the queue table.
 *
 * @q:          pointer to the hfi_q_hdr to initialise
 * @start_iova: device IOVA of the queue data buffer
 * @q_size_words: capacity of the queue in 32-bit words
 * @type:       HFI_Q_CMD_TYPE / HFI_Q_MSG_TYPE / HFI_Q_DBG_TYPE
 */
static void hfi_q_init(struct hfi_q_hdr *q, u32 start_iova,
		       u32 q_size_words, u32 type)
{
	memset(q, 0, sizeof(*q));
	q->status     = HFI_Q_STATUS_ACTIVE;
	q->start_addr = start_iova;
	q->type       = type;
	q->q_size     = q_size_words;
	q->pkt_size   = HFI_Q_VAR_SIZE_PKT;
	q->rx_wm      = 1;
	q->tx_wm      = 1;

	/*
	 * Interrupt-driven mode: every enqueue raises an interrupt. The host
	 * only signals its own reads on the command and message queues - the
	 * firmware does not wait on debug-log consumption.
	 */
	if (type != HFI_Q_DBG_TYPE)
		q->rx_req = 1;
}

int icp_hfi_init_queues(struct icp_hfi *hfi)
{
	struct icp_hfi_mem *mem = &hfi->hfi_mem;
	struct hfi_q_tbl_hdr *tbl;
	u32 q_size_words[HFI_Q_MAX] = {
		[HFI_Q_CMD_TYPE] = HFI_CMD_Q_DATA_SIZE / sizeof(u32),
		[HFI_Q_MSG_TYPE] = HFI_MSG_Q_DATA_SIZE / sizeof(u32),
		[HFI_Q_DBG_TYPE] = HFI_DBG_Q_DATA_SIZE / sizeof(u32),
	};
	int i;

	/* Verify the allocations are present */
	if (!mem->q_tbl.vaddr || !mem->q_data[0].vaddr)
		return -EINVAL;

	tbl = mem->q_tbl.vaddr;
	memset(tbl, 0, sizeof(*tbl) + HFI_Q_TBL_MAX * sizeof(struct hfi_q_hdr));

	tbl->version          = HFI_QTBL_VERSION;
	/*
	 * The firmware expects the table to be sized for HFI_Q_TBL_MAX queue
	 * headers even though only HFI_Q_MAX of them are activated; sizing it
	 * for HFI_Q_MAX makes the firmware reject the table and abort its init
	 * before it publishes the boot handshake response.
	 */
	tbl->size             = sizeof(*tbl) + HFI_Q_TBL_MAX * sizeof(struct hfi_q_hdr);
	tbl->q_hdr0_offset    = sizeof(*tbl);
	tbl->q_hdr_size       = sizeof(struct hfi_q_hdr);
	tbl->num_queues       = HFI_Q_MAX;
	tbl->num_active_queues = HFI_Q_MAX;

	for (i = 0; i < HFI_Q_MAX; i++) {
		hfi_q_init(&tbl->q_hdr[i],
			   (u32)mem->q_data[i].dma_addr,
			   q_size_words[i],
			   i);
	}

	hfi->q_tbl = tbl;

	dev_dbg(hfi->dev,
		"HFI queues: tbl=0x%llx cmd=0x%llx(%u words) msg=0x%llx(%u words) dbg=0x%llx(%u words)\n",
		(u64)mem->q_tbl.dma_addr,
		(u64)mem->q_data[HFI_Q_CMD_TYPE].dma_addr, q_size_words[HFI_Q_CMD_TYPE],
		(u64)mem->q_data[HFI_Q_MSG_TYPE].dma_addr, q_size_words[HFI_Q_MSG_TYPE],
		(u64)mem->q_data[HFI_Q_DBG_TYPE].dma_addr, q_size_words[HFI_Q_DBG_TYPE]);

	/*
	 * SFR (Subsystem Failure Reason) buffer. The firmware writes a
	 * human-readable failure string here; it only does so if the host has
	 * declared the buffer's capacity up front.
	 */
	if (mem->sfr.vaddr) {
		hfi->sfr = mem->sfr.vaddr;
		memset(hfi->sfr, 0, sizeof(*hfi->sfr));
		hfi->sfr->size = HFI_SFR_LOG_SIZE;
	}

	return 0;
}

void icp_hfi_deinit_queues(struct icp_hfi *hfi)
{
	hfi->q_tbl = NULL;
	hfi->sfr   = NULL;
}

/* -----------------------------------------------------------------------
 * HFI shared-memory allocation / free
 *
 * All HFI buffers are DMA-coherent allocations on the ICP device. The ICP is
 * behind the camera SMMU (managed iommu-dma domain) and the firmware learns
 * each buffer's device IOVA from the GP registers (see icp_hfi_latch_regs),
 * so the exact IOVA does not matter as long as the value we program matches
 * the mapping. r->dma_addr holds that device IOVA; it is embedded in the
 * queue table and GP registers.
 * ----------------------------------------------------------------------- */

static int icp_hfi_alloc_region(struct device *dev,
				struct icp_hfi_mem_region *r, size_t size)
{
	r->vaddr = dma_alloc_coherent(dev, size, &r->dma_addr, GFP_KERNEL);
	if (!r->vaddr)
		return -ENOMEM;
	r->alloc_dma = r->dma_addr;
	r->size = size;
	return 0;
}

/*
 * Move a region to a fixed IOVA the firmware can reach. The buffer keeps its
 * original mapping (needed to free it), and gets a second mapping of the same
 * pages at @iova, which is what the firmware is told about. The allocation may
 * be physically scattered, so walk it a page at a time.
 */
static int icp_hfi_remap_region(struct device *dev,
				struct icp_hfi_mem_region *r, dma_addr_t iova)
{
	struct iommu_domain *domain;
	size_t off;
	int ret;

	domain = iommu_get_domain_for_dev(dev);
	if (!domain) {
		dev_err(dev, "no IOMMU domain to remap HFI region\n");
		return -ENODEV;
	}

	for (off = 0; off < r->size; off += PAGE_SIZE) {
		phys_addr_t phys;

		phys = iommu_iova_to_phys(domain, r->alloc_dma + off);
		if (!phys) {
			ret = -EFAULT;
			goto err_unmap;
		}

		ret = iommu_map(domain, iova + off, phys, PAGE_SIZE,
				IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
		if (ret)
			goto err_unmap;
	}

	r->dma_addr = iova;
	return 0;

err_unmap:
	if (off)
		iommu_unmap(domain, iova, off);
	dev_err(dev, "failed to remap HFI region to IOVA 0x%llx: %d\n",
		(u64)iova, ret);
	return ret;
}

static void icp_hfi_free_region(struct device *dev,
				struct icp_hfi_mem_region *r)
{
	struct iommu_domain *domain;

	if (!r->vaddr)
		return;

	if (r->dma_addr != r->alloc_dma) {
		domain = iommu_get_domain_for_dev(dev);
		if (domain)
			iommu_unmap(domain, r->dma_addr, r->size);
		r->dma_addr = r->alloc_dma;
	}

	dma_free_coherent(dev, r->size, r->vaddr, r->alloc_dma);
	r->vaddr = NULL;
}

/*
 * icp_hfi_alloc_mem - allocate all HFI buffers.
 *
 * Layout inside fwuncached (7 MB):
 *   [0x000000] secheap  1 MB
 *   [0x100000] q_tbl    1 MB
 *   [0x200000] q_data[CMD] 1 MB
 *   [0x300000] q_data[MSG] 1 MB
 *   [0x400000] q_data[DBG] 1 MB
 *   [0x500000] sfr      1 MB (only 4 KB used)
 *   [0x600000] (spare)  1 MB
 */
static int icp_hfi_alloc_mem(struct icp_hfi *hfi)
{
	struct icp_hfi_mem *mem = &hfi->hfi_mem;
	struct device *dev = hfi->dev;
	u8 *base;
	dma_addr_t base_dma;
	size_t total = 7 * SZ_1M;
	int ret;

	/* Standalone allocations */
	ret = icp_hfi_alloc_region(dev, &mem->shmem, SZ_1M);
	if (ret)
		return ret;

	ret = icp_hfi_remap_region(dev, &mem->shmem, ICP_SHMEM_IOVA);
	if (ret)
		goto err_shmem;

	ret = icp_hfi_alloc_region(dev, &mem->qdss, SZ_1M);
	if (ret)
		goto err_shmem;

	ret = icp_hfi_remap_region(dev, &mem->qdss, ICP_QDSS_IOVA);
	if (ret)
		goto err_qdss;

	/* Single contiguous block for everything else */
	ret = icp_hfi_alloc_region(dev, &mem->fwuncached, total);
	if (ret)
		goto err_qdss;

	ret = icp_hfi_remap_region(dev, &mem->fwuncached, ICP_FWUNCACHED_IOVA);
	if (ret)
		goto err_fwuncached;

	base     = mem->fwuncached.vaddr;
	base_dma = mem->fwuncached.dma_addr;

#define SUBREGION(r, off, sz) do {			\
	(r)->vaddr    = base + (off);			\
	(r)->dma_addr = base_dma + (off);		\
	(r)->size     = (sz);				\
} while (0)

	SUBREGION(&mem->secheap,              0 * SZ_1M, SZ_1M);
	SUBREGION(&mem->q_tbl,                1 * SZ_1M, SZ_1M);
	SUBREGION(&mem->q_data[HFI_Q_CMD_TYPE], 2 * SZ_1M, HFI_CMD_Q_DATA_SIZE);
	SUBREGION(&mem->q_data[HFI_Q_MSG_TYPE], 3 * SZ_1M, HFI_MSG_Q_DATA_SIZE);
	SUBREGION(&mem->q_data[HFI_Q_DBG_TYPE], 4 * SZ_1M, HFI_DBG_Q_DATA_SIZE);
	SUBREGION(&mem->sfr,                  5 * SZ_1M, HFI_SFR_LOG_SIZE + sizeof(u32));

#undef SUBREGION

	return 0;

err_fwuncached:
	icp_hfi_free_region(dev, &mem->fwuncached);
err_qdss:
	icp_hfi_free_region(dev, &mem->qdss);
err_shmem:
	icp_hfi_free_region(dev, &mem->shmem);
	return ret;
}

static void icp_hfi_free_mem(struct icp_hfi *hfi)
{
	struct icp_hfi_mem *mem = &hfi->hfi_mem;
	struct device *dev = hfi->dev;

	icp_hfi_free_region(dev, &mem->fwuncached);
	icp_hfi_free_region(dev, &mem->qdss);
	icp_hfi_free_region(dev, &mem->shmem);
}

/* -----------------------------------------------------------------------
 * GP register latch (program HFI IOVAs before signalling firmware)
 * ----------------------------------------------------------------------- */

static void icp_hfi_latch_regs(struct icp_hfi *hfi)
{
	struct icp_hfi_mem *mem = &hfi->hfi_mem;
	void __iomem *csr = hfi->csr_base;

	writel(lower_32_bits(mem->shmem.dma_addr),    csr + HFI_REG_SHARED_MEM_PTR);
	writel(mem->shmem.size,                        csr + HFI_REG_SHARED_MEM_SIZE);
	writel(lower_32_bits(mem->q_tbl.dma_addr),    csr + HFI_REG_QTBL_PTR);
	writel(lower_32_bits(mem->qdss.dma_addr),     csr + HFI_REG_QDSS_IOVA);
	writel(mem->qdss.size,                         csr + HFI_REG_QDSS_IOVA_SIZE);
	writel(lower_32_bits(mem->fwuncached.dma_addr), csr + HFI_REG_FWUNCACHED_IOVA);
	writel(mem->fwuncached.size,                   csr + HFI_REG_FWUNCACHED_SIZE);
	writel(lower_32_bits(mem->secheap.dma_addr),  csr + HFI_REG_SECONDARY_HEAP_PTR);
	writel(mem->secheap.size,                      csr + HFI_REG_SECONDARY_HEAP_SIZE);
	writel(lower_32_bits(mem->sfr.dma_addr),      csr + HFI_REG_SFR_PTR);

	/*
	 * IO region: the IOVA window the firmware may access for image buffers.
	 * The firmware programs its own address translation from these values
	 * during early init, so they have to describe a real, sanely-aligned
	 * window - a base of 0 with a size of 0xffffffff overlaps the firmware's
	 * own text at IOVA 0 and faults while exceptions are still masked, which
	 * the core reports as a double exception. Region 2 covers a discard range
	 * which we do not use.
	 */
	writel(ICP_IO_REGION_1_IOVA, csr + HFI_REG_IO_REGION_1_IOVA);
	writel(ICP_IO_REGION_1_SIZE, csr + HFI_REG_IO_REGION_1_SIZE);
	writel(0x00000000,           csr + HFI_REG_IO_REGION_2_IOVA);
	writel(0x00000000,           csr + HFI_REG_IO_REGION_2_SIZE);
}

void icp_hfi_dump_gp_regs(struct icp_hfi *hfi, const char *when)
{
	struct icp_hfi_mem *mem = &hfi->hfi_mem;
	void __iomem *csr = hfi->csr_base;
	int i;

	dev_info(hfi->dev, "GP register dump (%s):\n", when);
	for (i = 0; i <= 18; i++)
		dev_info(hfi->dev, "  GP%-2d (CSR+0x%02x) = 0x%08x\n",
			 i, 0x20 + i * 4, readl(csr + 0x20 + i * 4));

	dev_info(hfi->dev, "programmed IOVAs:\n");
	dev_info(hfi->dev, "  shmem=0x%08x sz=0x%08x\n",
		 (u32)mem->shmem.dma_addr, (u32)mem->shmem.size);
	dev_info(hfi->dev, "  q_tbl=0x%08x\n", (u32)mem->q_tbl.dma_addr);
	dev_info(hfi->dev, "  secheap=0x%08x sz=0x%08x\n",
		 (u32)mem->secheap.dma_addr, (u32)mem->secheap.size);
	dev_info(hfi->dev, "  sfr=0x%08x qdss=0x%08x sz=0x%08x\n",
		 (u32)mem->sfr.dma_addr, (u32)mem->qdss.dma_addr,
		 (u32)mem->qdss.size);
	dev_info(hfi->dev, "  fwuncached=0x%08x sz=0x%08x\n",
		 (u32)mem->fwuncached.dma_addr, (u32)mem->fwuncached.size);
}

/* -----------------------------------------------------------------------
 * Boot phases + SoC-agnostic orchestration
 * ----------------------------------------------------------------------- */

static int icp_hfi_prepare(struct icp_hfi *hfi)
{
	int ret;

	ret = icp_hfi_alloc_mem(hfi);
	if (ret) {
		dev_err(hfi->dev, "HFI memory alloc failed: %d\n", ret);
		return ret;
	}

	ret = icp_hfi_init_queues(hfi);
	if (ret) {
		dev_err(hfi->dev, "HFI queue init failed: %d\n", ret);
		icp_hfi_free_mem(hfi);
		return ret;
	}

	return 0;
}

static void icp_hfi_unprepare(struct icp_hfi *hfi)
{
	icp_hfi_deinit_queues(hfi);
	icp_hfi_free_mem(hfi);
}

static int icp_hfi_init(struct icp_hfi *hfi)
{
	void __iomem *csr = hfi->csr_base;
	u32 resp = 0;
	int i;

	/* Program the GP registers with the HFI buffer IOVAs. */
	icp_hfi_latch_regs(hfi);
	wmb();

	/* Signal the firmware that the HFI addresses are ready (GP2 = 1). */
	writel(ICP_INIT_REQUEST_SET, csr + HFI_REG_HOST_ICP_INIT_REQ);
	wmb();

	for (i = 0; i < HFI_BOOT_POLL_ITERS; i++) {
		resp = readl(csr + HFI_REG_ICP_HOST_INIT_RESP);
		if (resp == ICP_INIT_RESP_SUCCESS)
			break;
		/*
		 * Any other non-zero value is the firmware reporting a failure
		 * rather than not having answered yet; stop waiting for it.
		 */
		if (resp)
			break;
		usleep_range(HFI_BOOT_POLL_DELAY_US, HFI_BOOT_POLL_DELAY_US + 1000);
	}

	if (resp != ICP_INIT_RESP_SUCCESS) {
		dev_err(hfi->dev,
			"firmware ready timeout after %u ms (GP3=0x%08x GP1=0x%08x)\n",
			i * (HFI_BOOT_POLL_DELAY_US / 1000),
			readl(csr + HFI_REG_ICP_HOST_INIT_RESP),
			readl(csr + HFI_REG_FW_VERSION));
		icp_hfi_dump_gp_regs(hfi, "FW READY TIMEOUT");
		icp_hfi_dump_sfr(hfi);
		return -ETIMEDOUT;
	}

	hfi->fw_version = readl(csr + HFI_REG_FW_VERSION);
	dev_info(hfi->dev,
		 "ICP firmware ready after %u ms: version=0x%08x (major=%u minor=%u step=%u)\n",
		 i * (HFI_BOOT_POLL_DELAY_US / 1000),
		 hfi->fw_version,
		 (hfi->fw_version >> 24) & 0xff,
		 (hfi->fw_version >> 16) & 0xff,
		 (hfi->fw_version >>  8) & 0xff);

	return 0;
}

/*
 * The HFI implementation of the firmware operations the core driver (icp.c)
 * invokes during boot. The core owns power/clocks and the SoC firmware
 * bring-up (load + PAS auth + core release) and calls prepare()/init() with
 * those steps interleaved; unprepare() unwinds prepare().
 */
const struct icp_fw_ops icp_hfi_fw_ops = {
	.prepare   = icp_hfi_prepare,
	.init      = icp_hfi_init,
	.unprepare = icp_hfi_unprepare,
};

/* -----------------------------------------------------------------------
 * Low-level queue read / write
 *
 * Indices are in 32-bit words.  The ring wraps at q->q_size words.
 * The data buffer starts at q->start_addr (IOVA) but we access it via
 * the kernel virtual address stored in hfi_mem.q_data[].vaddr.
 * ----------------------------------------------------------------------- */

/*
 * hfi_q_vaddr - return the kernel VA of the data buffer for queue @idx.
 */
static void *hfi_q_vaddr(struct icp_hfi *hfi, int idx)
{
	return hfi->hfi_mem.q_data[idx].vaddr;
}

/*
 * hfi_q_write - copy @pkt_words words from @pkt into the CMD queue.
 *
 * Returns 0 on success, -ENOSPC if the queue is full.
 * Must be called with hfi->cmd_lock held.
 */
static int hfi_q_write(struct icp_hfi *hfi, const void *pkt, u32 pkt_words)
{
	struct hfi_q_hdr *q = &hfi->q_tbl->q_hdr[HFI_Q_CMD_TYPE];
	u32 *buf = hfi_q_vaddr(hfi, HFI_Q_CMD_TYPE);
	u32 wi, ri, free_words, tail;

	wi = q->write_idx;
	ri = READ_ONCE(q->read_idx);

	/* Available space (leave one word gap to distinguish full vs empty) */
	free_words = (wi >= ri) ? (q->q_size - wi + ri - 1)
				: (ri - wi - 1);

	if (pkt_words > free_words)
		return -ENOSPC;

	tail = q->q_size - wi;
	if (pkt_words <= tail) {
		memcpy(buf + wi, pkt, pkt_words * sizeof(u32));
	} else {
		/* Wrap-around copy */
		memcpy(buf + wi, pkt, tail * sizeof(u32));
		memcpy(buf, (const u32 *)pkt + tail,
		       (pkt_words - tail) * sizeof(u32));
	}

	/* Commit write index */
	WRITE_ONCE(q->write_idx, (wi + pkt_words) % q->q_size);
	return 0;
}

/*
 * hfi_q_read - read one packet from the MSG or DBG queue into @pkt_buf.
 *
 * @q_idx:    HFI_Q_MSG_TYPE or HFI_Q_DBG_TYPE
 * @pkt_buf:  caller-supplied buffer (at least HFI_MSG_Q_DATA_SIZE bytes)
 * @pkt_words_out: set to the number of words read
 *
 * Returns 0 on success, -EAGAIN if the queue is empty, -EINVAL on corruption.
 */
static int hfi_q_read(struct icp_hfi *hfi, int q_idx,
		      void *pkt_buf, u32 *pkt_words_out)
{
	struct hfi_q_hdr *q = &hfi->q_tbl->q_hdr[q_idx];
	u32 *buf = hfi_q_vaddr(hfi, q_idx);
	struct hfi_pkt_hdr *hdr;
	u32 ri, wi, pkt_words, tail;

	ri = q->read_idx;
	wi = READ_ONCE(q->write_idx);

	if (ri == wi)
		return -EAGAIN;

	/* Peek at the header (may wrap) */
	if (ri + 2 <= q->q_size) {
		hdr = (struct hfi_pkt_hdr *)(buf + ri);
	} else {
		/* Header straddles the wrap — copy it out */
		u32 tmp[2];
		u32 avail = q->q_size - ri;

		memcpy(tmp, buf + ri, avail * sizeof(u32));
		memcpy(tmp + avail, buf, (2 - avail) * sizeof(u32));
		hdr = (struct hfi_pkt_hdr *)tmp;
	}

	if (!hdr->size || hdr->size > HFI_MSG_Q_DATA_SIZE) {
		dev_err(hfi->dev, "HFI: corrupt packet size %u at ri=%u\n",
			hdr->size, ri);
		/* Advance past the bad entry to avoid stalling */
		WRITE_ONCE(q->read_idx, (ri + 1) % q->q_size);
		return -EINVAL;
	}

	pkt_words = hdr->size >> HFI_BYTE_WORD_SHIFT;
	if (!pkt_words)
		pkt_words = 1;

	tail = q->q_size - ri;
	if (pkt_words <= tail) {
		memcpy(pkt_buf, buf + ri, pkt_words * sizeof(u32));
	} else {
		memcpy(pkt_buf, buf + ri, tail * sizeof(u32));
		memcpy((u32 *)pkt_buf + tail, buf,
		       (pkt_words - tail) * sizeof(u32));
	}

	WRITE_ONCE(q->read_idx, (ri + pkt_words) % q->q_size);
	*pkt_words_out = pkt_words;
	return 0;
}

/* -----------------------------------------------------------------------
 * Message dispatch
 * ----------------------------------------------------------------------- */

/*
 * hfi_dispatch_msg - route one decoded message to the right waiter.
 *
 * Synchronous commands (sys_init, create_handle, config_io, destroy) signal
 * hfi->cmd_complete.  Async frame-done messages are routed to the owning
 * icp_context via its completion or callback.
 */
static void hfi_dispatch_msg(struct icp_hfi *hfi, void *pkt)
{
	struct hfi_pkt_hdr *hdr = pkt;
	unsigned long flags;

	switch (hdr->type) {
	case HFI_MSG_SYS_INIT_DONE: {
		struct hfi_msg_init_done *msg = pkt;

		hfi->last_error = msg->error;
		if (!msg->error && msg->prop_num) {
			u32 n = min_t(u32, msg->prop_num, HFI_MAX_PROPS);

			hfi->prop_num = n;
			memcpy(hfi->properties, msg->prop_data,
			       n * sizeof(u32));
		}
		complete(&hfi->cmd_complete);
		break;
	}

	case HFI_MSG_SYS_PING_ACK:
		complete(&hfi->cmd_complete);
		break;

	case HFI_MSG_SYS_RESET_ACK:
		hfi->last_error = 0;
		complete(&hfi->cmd_complete);
		break;

	case HFI_MSG_IPEBPS_CREATE_HANDLE_ACK: {
		struct hfi_msg_create_handle_ack *msg = pkt;

		hfi->last_error   = msg->error;
		hfi->last_fw_handle = msg->fw_handle;
		if (!msg->error)
			dev_dbg(hfi->dev,
				"HFI: handle created fw_handle=0x%08x\n",
				msg->fw_handle);
		else
			dev_err(hfi->dev,
				"HFI: create handle failed error=0x%x\n",
				msg->error);
		complete(&hfi->cmd_complete);
		break;
	}

	case HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK:
	case HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK: {
		struct hfi_msg_async_ack *msg = pkt;
		struct icp_context *ctx;
		bool found = false;

		spin_lock_irqsave(&hfi->ctx_lock, flags);
		list_for_each_entry(ctx, &hfi->ctx_list, list) {
			if (ctx->fw_handle == (u32)msg->user_data0) {
				found = true;
				ctx->result = msg->error ? -EIO : 0;
				if (ctx->callback)
					ctx->callback(ctx, ctx->result);
				else
					complete(&ctx->done);
				break;
			}
		}
		spin_unlock_irqrestore(&hfi->ctx_lock, flags);

		dev_dbg(hfi->dev,
			"HFI: async ack opcode=0x%x handle=0x%llx error=0x%x\n",
			msg->opcode, msg->user_data0, msg->error);
		if (!found)
			dev_warn(hfi->dev,
				 "HFI: async ack for unknown handle 0x%llx\n",
				 msg->user_data0);

		/* Also wake any synchronous waiter (config_io uses cmd_complete) */
		if (msg->opcode == HFI_IPEBPS_CMD_OPCODE_IPE_CONFIG_IO ||
		    msg->opcode == HFI_IPEBPS_CMD_OPCODE_BPS_CONFIG_IO ||
		    msg->opcode == HFI_IPEBPS_CMD_OPCODE_IPE_DESTROY   ||
		    msg->opcode == HFI_IPEBPS_CMD_OPCODE_BPS_DESTROY   ||
		    msg->opcode == HFI_IPEBPS_CMD_OPCODE_IPE_ABORT     ||
		    msg->opcode == HFI_IPEBPS_CMD_OPCODE_BPS_ABORT) {
			hfi->last_error = msg->error;
			complete(&hfi->cmd_complete);
		}
		break;
	}

	case HFI_MSG_EVENT_NOTIFY: {
		struct hfi_msg_event *msg = pkt;

		dev_err(hfi->dev,
			"HFI event: session=%u event=0x%x data1=0x%x data2=0x%x\n",
			msg->session_id, msg->event_id,
			msg->data1, msg->data2);
		/* Wake any pending synchronous waiter with an error */
		hfi->last_error = msg->data1;
		complete(&hfi->cmd_complete);
		break;
	}

	case HFI_MSG_SYS_DEBUG: {
		struct hfi_msg_debug *msg = pkt;
		u32 len = min_t(u32, msg->msg_size, 256u);

		dev_info(hfi->dev, "FW: %.*s\n", len, msg->msg_data);
		break;
	}

	default:
		dev_dbg(hfi->dev, "HFI: unhandled msg type 0x%x\n", hdr->type);
		break;
	}
}

bool icp_hfi_process_msg_queue(struct icp_hfi *hfi)
{
	static u8 pkt_buf[HFI_MSG_Q_DATA_SIZE];
	u32 pkt_words;
	bool processed = false;
	int ret;

	while (true) {
		ret = hfi_q_read(hfi, HFI_Q_MSG_TYPE, pkt_buf, &pkt_words);
		if (ret == -EAGAIN)
			break;
		if (ret < 0)
			continue;

		hfi_dispatch_msg(hfi, pkt_buf);
		processed = true;
	}

	return processed;
}

void icp_hfi_flush_debug_queue(struct icp_hfi *hfi)
{
	static u8 pkt_buf[HFI_MSG_Q_DATA_SIZE];
	u32 pkt_words;
	int ret;

	while (true) {
		ret = hfi_q_read(hfi, HFI_Q_DBG_TYPE, pkt_buf, &pkt_words);
		if (ret == -EAGAIN)
			break;
		if (ret < 0)
			continue;

		hfi_dispatch_msg(hfi, pkt_buf);
	}
}

/* -----------------------------------------------------------------------
 * Synchronous command helpers
 * ----------------------------------------------------------------------- */

/*
 * hfi_send_cmd - write @pkt to the CMD queue and ring the firmware doorbell.
 * Must be called with hfi->cmd_lock held.
 */
static int hfi_send_cmd(struct icp_hfi *hfi, const void *pkt, u32 pkt_bytes)
{
	const struct hfi_pkt_hdr *hdr = pkt;
	u32 pkt_words = DIV_ROUND_UP(pkt_bytes, sizeof(u32));
	int ret;

	dev_dbg(hfi->dev, "HFI: send cmd type=0x%08x size=%u\n",
		hdr->type, pkt_bytes);

	ret = hfi_q_write(hfi, pkt, pkt_words);
	if (ret) {
		dev_err(hfi->dev, "HFI: CMD queue full (need %u words)\n",
			pkt_words);
		return ret;
	}

	/* Ring the host->ICP doorbell to notify the firmware of the new CMD. */
	writel(ICP_CIRQ_HOST2ICPINT_SET, hfi->cirq_base + ICP_CIRQ_HOST2ICPINT);

	return 0;
}

/*
 * hfi_send_sync - send a command and wait for the firmware ACK.
 * Reinitialises cmd_complete before sending so stale completions are ignored.
 */
static int hfi_send_sync(struct icp_hfi *hfi, const void *pkt,
			 u32 pkt_bytes, u32 timeout_ms)
{
	unsigned long tmo = msecs_to_jiffies(timeout_ms ?: HFI_CMD_TIMEOUT_MS);
	int ret;

	reinit_completion(&hfi->cmd_complete);

	ret = hfi_send_cmd(hfi, pkt, pkt_bytes);
	if (ret)
		return ret;

	if (!wait_for_completion_timeout(&hfi->cmd_complete, tmo)) {
		const struct hfi_pkt_hdr *h = pkt;
		char what[32];

		scnprintf(what, sizeof(what), "timeout on cmd 0x%08x", h->type);
		icp_hfi_dump_state(hfi, what);
		return -ETIMEDOUT;
	}

	return hfi->last_error ? -EIO : 0;
}

/* -----------------------------------------------------------------------
 * Core initialisation
 * ----------------------------------------------------------------------- */

int icp_hfi_core_init(struct icp_hfi *hfi)
{
	struct hfi_cmd_sys_init cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = HFI_CMD_SYS_INIT,
		},
	};
	int ret;

	if (icp_skip_sysinit) {
		dev_warn(hfi->dev, "DEBUG: not sending SYS_INIT\n");
		msleep(3000);
		icp_hfi_dump_state(hfi, "idle, no command sent");
		/*
		 * Return success so probe keeps the runtime PM reference and
		 * leaves the block powered/clocked for register inspection.
		 */
		return 0;
	}

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), HFI_CMD_TIMEOUT_MS);
	mutex_unlock(&hfi->cmd_lock);

	if (ret) {
		dev_err(hfi->dev, "HFI: SYS_INIT failed: %d\n", ret);
		return ret;
	}

	hfi->api_version = hfi->prop_num ? hfi->properties[0] : 0;
	hfi->ready = true;

	dev_info(hfi->dev, "HFI ready: fw_ver=0x%08x api_ver=0x%08x\n",
		 hfi->fw_version, hfi->api_version);
	return 0;
}

void icp_hfi_dump_sfr(struct icp_hfi *hfi)
{
	u32 len;

	if (!hfi->sfr)
		return;

	len = strnlen(hfi->sfr->msg, HFI_SFR_LOG_SIZE);
	if (!len)
		return;

	dev_err(hfi->dev, "ICP SFR: %.*s\n", len, hfi->sfr->msg);
}

/*
 * icp_hfi_dump_state - dump everything that says whether the firmware is
 * alive and whether it can see the HFI queues.
 *
 * A stalled CMD queue (write_idx moving, read_idx stuck at 0) means either the
 * doorbell is not reaching the core or the core cannot read the queue at the
 * IOVA we advertised. The DBG queue write_idx disambiguates the two: if the
 * firmware has written debug output, it can reach the queue region.
 */
void icp_hfi_dump_state(struct icp_hfi *hfi, const char *when)
{
	static const char * const qname[HFI_Q_MAX] = { "cmd", "msg", "dbg" };
	int i;

	dev_err(hfi->dev, "HFI state dump (%s):\n", when);

	if (hfi->q_tbl) {
		for (i = 0; i < HFI_Q_MAX; i++) {
			struct hfi_q_hdr *q = &hfi->q_tbl->q_hdr[i];

			dev_err(hfi->dev,
				"  %s_q: status=%u addr=0x%08x size=%u wi=%u ri=%u drop=%u rx_irq=0x%x tx_irq=0x%x\n",
				qname[i], q->status, q->start_addr, q->q_size,
				q->write_idx, q->read_idx, q->pkt_drop_cnt,
				q->rx_irq_status, q->tx_irq_status);
		}
	}

	dev_err(hfi->dev, "  CIRQ: ob_status=0x%08x ib_status0=0x%08x pfault=0x%08x\n",
		readl(hfi->cirq_base + 0x0c),
		readl(hfi->cirq_base + 0x70),
		readl(hfi->cirq_base + 0x128));
	dev_err(hfi->dev, "  CIRQ: ib_status1=0x%08x ib_mask0=0x%08x ib_mask1=0x%08x\n",
		readl(hfi->cirq_base + 0x74),
		readl(hfi->cirq_base + 0x40),
		readl(hfi->cirq_base + 0x44));
	dev_err(hfi->dev, "  CSR: dbg_status=0x%08x\n",
		readl(hfi->csr_base + 0xc0));

	icp_hfi_dump_gp_regs(hfi, when);
	icp_hfi_dump_sfr(hfi);
	icp_hfi_flush_debug_queue(hfi);
}


/* -----------------------------------------------------------------------
 * UBWC configuration
 * ----------------------------------------------------------------------- */

int icp_hfi_send_ubwc_config(struct icp_hfi *hfi,
			     u32 ipe_fetch, u32 ipe_write,
			     u32 bps_fetch, u32 bps_write,
			     u32 timeout_ms)
{
	struct hfi_cmd_ubwc_cfg cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = HFI_CMD_SYS_SET_PROPERTY,
		},
		.num_params = 1,
		.prop_type  = HFI_PROP_SYS_UBWC_CFG,
		.ipe_fetch  = ipe_fetch,
		.ipe_write  = ipe_write,
		.bps_fetch  = bps_fetch,
		.bps_write  = bps_write,
	};
	int ret;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), timeout_ms);
	mutex_unlock(&hfi->cmd_lock);

	return ret;
}

/* -----------------------------------------------------------------------
 * Session handle lifecycle
 * ----------------------------------------------------------------------- */

int icp_hfi_create_handle(struct icp_hfi *hfi, u32 handle_type,
			  u64 ctx, u32 *fw_handle, u32 timeout_ms)
{
	struct hfi_cmd_create_handle cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = HFI_CMD_IPEBPS_CREATE_HANDLE,
		},
		.handle_type = handle_type,
		.user_data0  = ctx,
		.user_data1  = 0,
	};
	int ret;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), timeout_ms);
	mutex_unlock(&hfi->cmd_lock);

	if (!ret)
		*fw_handle = hfi->last_fw_handle;

	return ret;
}

int icp_hfi_destroy_handle(struct icp_hfi *hfi, u32 handle_type,
			   u64 ctx, u32 fw_handle, u32 timeout_ms)
{
	/*
	 * DESTROY is an async direct command; the ACK opcode is
	 * IPE_DESTROY / BPS_DESTROY which hfi_dispatch_msg() maps to
	 * cmd_complete.
	 */
	u32 opcode = (handle_type == HFI_HANDLE_TYPE_IPE)
		     ? HFI_IPEBPS_CMD_OPCODE_IPE_DESTROY
		     : HFI_IPEBPS_CMD_OPCODE_BPS_DESTROY;
	struct {
		struct hfi_cmd_async hdr;
	} cmd;
	int ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.hdr.size    = sizeof(cmd);
	cmd.hdr.hdr.type    = HFI_CMD_IPEBPS_ASYNC_COMMAND_DIRECT;
	cmd.hdr.opcode      = opcode;
	cmd.hdr.fw_handle   = fw_handle;
	cmd.hdr.user_data0  = ctx;
	cmd.hdr.num_handles = 0;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), timeout_ms);
	mutex_unlock(&hfi->cmd_lock);

	return ret;
}

/*
 * icp_hfi_send_abort - abort in-flight work on a session handle. ABORT is an
 * async direct command; the ACK opcode (IPE_ABORT / BPS_ABORT) is mapped to
 * cmd_complete by hfi_dispatch_msg().
 */
int icp_hfi_send_abort(struct icp_hfi *hfi, u32 handle_type,
		       u64 ctx, u32 fw_handle, u32 timeout_ms)
{
	u32 opcode = (handle_type == HFI_HANDLE_TYPE_IPE)
		     ? HFI_IPEBPS_CMD_OPCODE_IPE_ABORT
		     : HFI_IPEBPS_CMD_OPCODE_BPS_ABORT;
	struct {
		struct hfi_cmd_async hdr;
	} cmd;
	int ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.hdr.size    = sizeof(cmd);
	cmd.hdr.hdr.type    = HFI_CMD_IPEBPS_ASYNC_COMMAND_DIRECT;
	cmd.hdr.opcode      = opcode;
	cmd.hdr.fw_handle   = fw_handle;
	cmd.hdr.user_data0  = ctx;
	cmd.hdr.num_handles = 0;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), timeout_ms);
	mutex_unlock(&hfi->cmd_lock);

	return ret;
}

/* -----------------------------------------------------------------------
 * Config-IO (synchronous async-direct command)
 * ----------------------------------------------------------------------- */

int icp_hfi_send_config_io(struct icp_hfi *hfi, u32 dev_type, u32 fw_handle,
			   dma_addr_t cfg_iova, u32 cfg_size, u32 timeout_ms)
{
	u32 opcode = (dev_type == HFI_DEV_TYPE_IPE ||
		      dev_type == HFI_DEV_TYPE_IPE_RT ||
		      dev_type == HFI_DEV_TYPE_IPE_SEMI_RT)
		     ? HFI_IPEBPS_CMD_OPCODE_IPE_CONFIG_IO
		     : HFI_IPEBPS_CMD_OPCODE_BPS_CONFIG_IO;
	struct {
		struct hfi_cmd_async hdr;
		u32 cfg_iova_lo;
		u32 cfg_iova_hi;
		u32 cfg_size;
	} cmd;
	int ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.hdr.size    = sizeof(cmd);
	cmd.hdr.hdr.type    = HFI_CMD_IPEBPS_ASYNC_COMMAND_DIRECT;
	cmd.hdr.opcode      = opcode;
	cmd.hdr.fw_handle   = fw_handle;
	cmd.hdr.user_data0  = fw_handle;   /* echoed back in ACK */
	cmd.hdr.num_handles = 0;
	cmd.cfg_iova_lo     = lower_32_bits(cfg_iova);
	cmd.cfg_iova_hi     = upper_32_bits(cfg_iova);
	cmd.cfg_size        = cfg_size;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), timeout_ms);
	mutex_unlock(&hfi->cmd_lock);

	return ret;
}

/* -----------------------------------------------------------------------
 * Frame submission (fire-and-forget; completion via icp_context)
 * ----------------------------------------------------------------------- */

int icp_hfi_send_frame(struct icp_hfi *hfi, u32 dev_type, u32 fw_handle,
		       u64 request_id, dma_addr_t cmdbufs_iova,
		       u32 cmdbufs_size)
{
	u32 opcode = (dev_type == HFI_DEV_TYPE_IPE ||
		      dev_type == HFI_DEV_TYPE_IPE_RT ||
		      dev_type == HFI_DEV_TYPE_IPE_SEMI_RT)
		     ? HFI_IPEBPS_CMD_OPCODE_IPE_FRAME_PROCESS
		     : HFI_IPEBPS_CMD_OPCODE_BPS_FRAME_PROCESS;
	struct {
		struct hfi_cmd_async hdr;
		u32 cmdbuf_iova_lo;
		u32 cmdbuf_iova_hi;
		u32 cmdbuf_size;
	} cmd;
	int ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.hdr.size    = sizeof(cmd);
	cmd.hdr.hdr.type    = HFI_CMD_IPEBPS_ASYNC_COMMAND_INDIRECT;
	cmd.hdr.opcode      = opcode;
	cmd.hdr.fw_handle   = fw_handle;
	cmd.hdr.user_data0  = fw_handle;   /* used to route the ACK */
	cmd.hdr.user_data1  = request_id;
	cmd.hdr.num_handles = 0;
	cmd.cmdbuf_iova_lo  = lower_32_bits(cmdbufs_iova);
	cmd.cmdbuf_iova_hi  = upper_32_bits(cmdbufs_iova);
	cmd.cmdbuf_size     = cmdbufs_size;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_cmd(hfi, &cmd, sizeof(cmd));
	mutex_unlock(&hfi->cmd_lock);

	return ret;
}

/* -----------------------------------------------------------------------
 * BPS→IPE chaining
 * ----------------------------------------------------------------------- */

int icp_hfi_send_wait_for_bps(struct icp_hfi *hfi, u32 ipe_fw_handle,
			       u32 bps_fw_handle, u32 timeout_ms)
{
	struct {
		struct hfi_cmd_async hdr;
		u32 bps_handle;
	} cmd;
	int ret;

	memset(&cmd, 0, sizeof(cmd));
	cmd.hdr.hdr.size    = sizeof(cmd);
	cmd.hdr.hdr.type    = HFI_CMD_IPEBPS_ASYNC_COMMAND_DIRECT;
	cmd.hdr.opcode      = HFI_IPEBPS_CMD_OPCODE_IPE_WAIT_FOR_BPS;
	cmd.hdr.fw_handle   = ipe_fw_handle;
	cmd.hdr.user_data0  = ipe_fw_handle;
	cmd.hdr.num_handles = 1;
	cmd.hdr.handle[0]   = bps_fw_handle;
	cmd.bps_handle      = bps_fw_handle;

	mutex_lock(&hfi->cmd_lock);
	ret = hfi_send_sync(hfi, &cmd, sizeof(cmd), timeout_ms);
	mutex_unlock(&hfi->cmd_lock);

	return ret;
}
EXPORT_SYMBOL_GPL(icp_hfi_send_wait_for_bps);

/* -----------------------------------------------------------------------
 * debugfs interface
 * ----------------------------------------------------------------------- */

#ifdef CONFIG_DEBUG_FS
#include <linux/debugfs.h>
#include <linux/seq_file.h>

static int icp_hfi_debug_show(struct seq_file *s, void *unused)
{
	struct icp_hfi *hfi = s->private;
	struct hfi_q_tbl_hdr *tbl = hfi->q_tbl;
	struct icp_context *ctx;
	unsigned long flags;
	int i;

	seq_printf(s, "ICP HFI state\n");
	seq_printf(s, "=============\n");
	seq_printf(s, "ready:       %s\n", hfi->ready ? "yes" : "no");
	seq_printf(s, "fw_version:  0x%08x (major=%u minor=%u step=%u)\n",
		   hfi->fw_version,
		   (hfi->fw_version >> 24) & 0xff,
		   (hfi->fw_version >> 16) & 0xff,
		   (hfi->fw_version >>  8) & 0xff);
	seq_printf(s, "api_version: 0x%08x\n", hfi->api_version);
	seq_printf(s, "last_error:  0x%08x\n", hfi->last_error);

	if (!tbl) {
		seq_printf(s, "queue table: not initialised\n");
		return 0;
	}

	seq_printf(s, "\nQueue table @ 0x%llx\n",
		   (u64)hfi->hfi_mem.q_tbl.dma_addr);
	seq_printf(s, "  version:         0x%08x\n", tbl->version);
	seq_printf(s, "  num_queues:      %u\n",  tbl->num_queues);
	seq_printf(s, "  active_queues:   %u\n",  tbl->num_active_queues);

	for (i = 0; i < HFI_Q_MAX; i++) {
		static const char * const qnames[] = { "CMD", "MSG", "DBG" };
		struct hfi_q_hdr *q = &tbl->q_hdr[i];

		seq_printf(s, "\n  %s queue (start=0x%08x size=%u words)\n",
			   qnames[i], q->start_addr, q->q_size);
		seq_printf(s, "    write_idx: %u  read_idx: %u  used: %u\n",
			   q->write_idx, q->read_idx,
			   (q->write_idx >= q->read_idx)
			   ? q->write_idx - q->read_idx
			   : q->q_size - q->read_idx + q->write_idx);
		seq_printf(s, "    status: %u  pkt_drop_cnt: %u\n",
			   q->status, q->pkt_drop_cnt);
	}

	seq_printf(s, "\nActive sessions\n");
	spin_lock_irqsave(&hfi->ctx_lock, flags);
	if (list_empty(&hfi->ctx_list)) {
		seq_printf(s, "  (none)\n");
	} else {
		list_for_each_entry(ctx, &hfi->ctx_list, list) {
			seq_printf(s,
				   "  fw_handle=0x%08x dev_type=%u result=%d\n",
				   ctx->fw_handle, ctx->dev_type, ctx->result);
		}
	}
	spin_unlock_irqrestore(&hfi->ctx_lock, flags);

	if (hfi->sfr && hfi->sfr->size) {
		seq_printf(s, "\nSFR log (%u bytes):\n", hfi->sfr->size);
		seq_printf(s, "  %.*s\n",
			   min_t(u32, hfi->sfr->size, HFI_SFR_LOG_SIZE),
			   hfi->sfr->msg);
	}

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(icp_hfi_debug);

void icp_hfi_debugfs_init(struct icp_hfi *hfi, struct dentry *parent)
{
	debugfs_create_file("icp_hfi", 0444, parent, hfi,
			    &icp_hfi_debug_fops);
}
EXPORT_SYMBOL_GPL(icp_hfi_debugfs_init);

void icp_hfi_debugfs_remove(struct dentry *parent)
{
	debugfs_lookup_and_remove("icp_hfi", parent);
}
EXPORT_SYMBOL_GPL(icp_hfi_debugfs_remove);

#else
void icp_hfi_debugfs_init(struct icp_hfi *hfi, struct dentry *parent) {}
void icp_hfi_debugfs_remove(struct dentry *parent) {}
#endif /* CONFIG_DEBUG_FS */
