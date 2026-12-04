// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm CAMSS Image Control Processor (ICP) platform driver
 *
 * Drives the ICP firmware running on the Xtensa DSP found in Titan-based
 * camera subsystems (Monaco, Hamoa).  Handles:
 *   - Firmware load via PIL/MDT
 *   - HFI shared-memory allocation
 *   - Boot handshake (GP register protocol)
 *   - IRQ routing to the HFI message-queue layer
 *   - icp_ctx_* session API consumed by the IPE/BPS drivers
 *
 * Copyright (c) 2025 Linaro Ltd.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/pm_clock.h>
#include <linux/debugfs.h>
#include <linux/slab.h>
#include <linux/soc/qcom/mdt_loader.h>

#include "icp-hfi.h"
#include "icp.h"

static bool icp_skip_fw;
module_param(icp_skip_fw, bool, 0644);
MODULE_PARM_DESC(icp_skip_fw, "Debug: stop boot after power/clocks (skip fw load)");

static bool icp_skip_fwmap;
module_param(icp_skip_fwmap, bool, 0644);
MODULE_PARM_DESC(icp_skip_fwmap,
		 "Debug: do not map the firmware carveout at IOVA 0 (probe SMMU path)");

/* -----------------------------------------------------------------------
 * CSR / CIRQ register map
 * ----------------------------------------------------------------------- */
#define ICP_CSR_HW_VERSION		0x00
#define ICP_CSR_HW_VERSION_MAJOR	GENMASK(31, 28)
#define ICP_CSR_HW_VERSION_MINOR	GENMASK(27, 16)
#define ICP_CSR_HW_VERSION_STEP		GENMASK(15, 0)
#define ICP_CSR_TCM_SIZE		0x08

/*
 * TITAN_A_ICP_SYS_ register block @ 0xac00000 (mapped as "sys", sys_base).
 * These control the Lx7 (Xtensa) processor. Offsets/bits from the Titan ICP
 * HW register definition (sys_reg.blk):
 *
 *   RESET   @ 0x00 (W)  : FUNC_RESET BIT(4), DBG_RESET BIT(3), CPU_RESET BIT(2)
 *   CONTROL @ 0x04 (RW) : GEN_EVENT BIT(11), CPU_EN BIT(9), OCD_HALT_ON_RESET BIT(2)
 *   STATUS  @ 0x0c (R)  : LX7_STANDBYWFI BIT(7), XOCDMODE BIT(5), DEBUGMODE BIT(3)
 *
 * On this Monaco TZ, qcom_scm_pas_auth_and_reset() does not start the core,
 * so the driver performs the SW FUNC_RESET + CPU_EN=1 sequence itself.
 */
#define ICP_SYS_RESET				0x00
#define ICP_SYS_RESET_FUNC_RESET		BIT(4)
#define ICP_SYS_RESET_DBG_RESET			BIT(3)
#define ICP_SYS_RESET_CPU_RESET			BIT(2)

#define ICP_SYS_CONTROL				0x04
#define ICP_SYS_CONTROL_GEN_EVENT		BIT(11)
#define ICP_SYS_CONTROL_CPU_EN			BIT(9)
#define ICP_SYS_CONTROL_OCD_HALT_ON_RESET	BIT(2)

#define ICP_SYS_STATUS				0x0c
#define ICP_SYS_STATUS_LX7_STANDBYWFI		BIT(7)
#define ICP_SYS_STATUS_XOCDMODE			BIT(5)
#define ICP_SYS_STATUS_DEBUGMODE		BIT(3)

/*
 * QoS/access control and the stream-ID selection windows. Each window routes
 * ICP transactions in [START, END) to one of the three stream IDs; TrustZone
 * programs these as part of the secure boot, so they are useful to dump when
 * the core faults.
 */
#define ICP_SYS_ACCESS				0x10
#define ICP_SYS_SID1_START_ADDR			0x48
#define ICP_SYS_SID1_END_ADDR			0x4c
#define ICP_SYS_SID2_START_ADDR			0x50
#define ICP_SYS_SID2_END_ADDR			0x54
#define ICP_SYS_SID3_START_ADDR			0x58
#define ICP_SYS_SID3_END_ADDR			0x5c

/* Interconnect bandwidth votes (peak Bps) for the config/data NoC paths */
#define ICP_ICC_CONFIG_BW_BPS		80000000
#define ICP_ICC_DATA_BW_BPS		600000000

/*
 * ICP_CIRQ register block ("cirq", cirq_base). Offsets from the authoritative
 * downstream Lx7 map (cam_icp/icp_hw/lx7_hw/lx7_reg.h):
 *   OB_MASK=0x00, OB_CLEAR=0x04, OB_STATUS=0x0C, OB_IRQ_CMD=0x10
 *   IB_STATUS0=0x70, IB_STATUS1=0x74, HOST2ICPINT=0x124, PFAULT_INFO=0x128
 */
#define CIRQ_OB_MASK			0x00
#define CIRQ_OB_CLEAR			0x04
#define CIRQ_OB_STATUS			0x0C
#define CIRQ_OB_IRQ_CMD			0x10
#define CIRQ_IB_MASK0			0x40
#define CIRQ_IB_MASK1			0x44
#define CIRQ_IB_STATUS0			0x70
#define CIRQ_IB_STATUS1			0x74
#define CIRQ_HOST2ICPINT		0x124
#define CIRQ_PFAULT_INFO		0x128

/* OB_MASK/OB_CLEAR/OB_STATUS shared bitfields (from lx7_reg.h) */
#define CIRQ_ICP2HOSTINT		BIT(2)
#define CIRQ_WDT_BARK_WS0		BIT(3)
#define CIRQ_WDT_BITE_WS0		BIT(4)
#define CIRQ_WDT_BARK_WS1		BIT(5)
#define CIRQ_WDT_BITE_WS1		BIT(6)

/* HOST2ICPINT doorbell bit (from lx7_reg.h) */
#define CIRQ_HOST2ICPINT_SET		BIT(0)

/* OB_IRQ_CMD: commits the bits staged in OB_CLEAR */
#define CIRQ_IRQ_CLEAR_CMD		BIT(1)

/*
 * ICP watchdog register block ("wd0", wd_base). Software only listens to WD0.
 */
#define ICP_WD_CTRL			0x08
#define ICP_WD_INTCLR			0x0C

/* ICP CSR debug registers (from lx7_reg.h) */
#define ICP_CSR_DBG_STATUS		0xC0
#define ICP_CSR_DBG_CTRL		0xC4

/* Boot polling: 100 µs interval, 2 s total */
#define HFI_POLL_DELAY_US		100
#define HFI_POLL_TIMEOUT_US		2000000


/* -----------------------------------------------------------------------
 * Per-chip resource tables
 * ----------------------------------------------------------------------- */

struct icp_resources {
	int			pas_id;
	/* Firmware/HFI operations for this platform (implemented by the HFI layer). */
	const struct icp_fw_ops	*fw_ops;
};

/* -----------------------------------------------------------------------
 * Driver private state
 * ----------------------------------------------------------------------- */

struct camss_icp {
	struct device		*dev;
	void __iomem		*sys_base;
	void __iomem		*csr_base;
	void __iomem		*cirq_base;
	void __iomem		*wd_base;
	int			irq;
	u32			irq_status;

	struct icc_path		*icc_config;
	struct icc_path		*icc_data;

	const struct icp_resources *res;

	/* Embedded HFI instance (exported via icp_hfi_get) */
	struct icp_hfi		hfi;

	struct dentry		*debugfs_root;

	/* Firmware carveout mapped into the ICP SMMU context at IOVA 0 */
	phys_addr_t		fw_phys;
	size_t			fw_mapped_size;

	struct device		*genpd;
	struct device_link	*genpd_link;
};

/* -----------------------------------------------------------------------
 * IRQ
 * ----------------------------------------------------------------------- */

static irqreturn_t icp_isr(int irq, void *data)
{
	struct camss_icp *icp = data;
	u32 status;

	status = readl(icp->cirq_base + CIRQ_OB_STATUS);
	if (!status)
		return IRQ_NONE;

	/*
	 * Acknowledging an outbound interrupt takes two writes: the bits to
	 * retire go into OB_CLEAR, then IRQ_CLEAR_CMD in OB_IRQ_CMD commits
	 * them. Without the commit the status bits stay asserted and the
	 * firmware never sees its notification consumed.
	 */
	writel(status, icp->cirq_base + CIRQ_OB_CLEAR);
	writel(CIRQ_IRQ_CLEAR_CMD, icp->cirq_base + CIRQ_OB_IRQ_CMD);

	icp->irq_status = status;
	return IRQ_WAKE_THREAD;
}

static irqreturn_t icp_isr_thread(int irq, void *data)
{
	struct camss_icp *icp = data;
	u32 status = icp->irq_status;

	if (status & (CIRQ_WDT_BITE_WS0 | CIRQ_WDT_BARK_WS0)) {
		/*
		 * Watchdog clear sequence - software only listens to WD0.
		 * Stop the counter, then retire the interrupt.
		 */
		writel(0, icp->wd_base + ICP_WD_CTRL);
		writel(1, icp->wd_base + ICP_WD_INTCLR);
		dev_err(icp->dev, "ICP watchdog %s\n",
			status & CIRQ_WDT_BITE_WS0 ? "bite" : "bark");
		icp_hfi_dump_sfr(&icp->hfi);
	}

	icp_hfi_process_msg_queue(&icp->hfi);
	icp_hfi_flush_debug_queue(&icp->hfi);

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------
 * Firmware load
 * ----------------------------------------------------------------------- */

/*
 * The Lx7 fetches its reset vector at IOVA 0 and all of its text/data through
 * the SMMU context its stream IDs are attached to. The firmware image is loaded
 * into a no-map carveout which is not part of any DMA mapping, so create the
 * identity-of-sorts mapping IOVA [0, size) -> carveout ourselves. Without it the
 * very first instruction fetch faults, the exception vector fetch faults too and
 * the core ends up in a double exception with a fatal processor error.
 */
static int icp_map_firmware(struct camss_icp *icp, phys_addr_t phys, size_t size)
{
	struct iommu_domain *domain;
	int ret;

	if (icp_skip_fwmap) {
		dev_warn(icp->dev,
			 "DEBUG: leaving IOVA 0 unmapped (icp_skip_fwmap)\n");
		return 0;
	}

	domain = iommu_get_domain_for_dev(icp->dev);
	if (!domain) {
		dev_err(icp->dev, "no IOMMU domain for firmware mapping\n");
		return -ENODEV;
	}

	ret = iommu_map(domain, 0, phys, size,
			IOMMU_READ | IOMMU_WRITE | IOMMU_PRIV, GFP_KERNEL);
	if (ret) {
		dev_err(icp->dev, "failed to map firmware at IOVA 0: %d\n", ret);
		return ret;
	}

	icp->fw_phys = phys;
	icp->fw_mapped_size = size;

	dev_info(icp->dev, "mapped firmware IOVA 0x0..0x%zx -> phys 0x%llx\n",
		 size, (u64)phys);

	return 0;
}

static void icp_unmap_firmware(struct camss_icp *icp)
{
	struct iommu_domain *domain;

	if (!icp->fw_mapped_size)
		return;

	domain = iommu_get_domain_for_dev(icp->dev);
	if (domain)
		iommu_unmap(domain, 0, icp->fw_mapped_size);

	icp->fw_mapped_size = 0;
}

static int icp_load_firmware(struct camss_icp *icp)
{
	const struct icp_resources *res = icp->res;
	const struct firmware *fw;
	struct device_node *node;
	struct resource rmem;
	const char *fw_name;
	char fw_path[64];
	void *vaddr;
	ssize_t fw_size;
	int ret;

	ret = of_property_read_string(icp->dev->of_node, "firmware-name",
				      &fw_name);
	if (ret) {
		dev_err(icp->dev, "no firmware-name: %d\n", ret);
		return ret;
	}
	dev_info(icp->dev, "firmware-name: %s\n", fw_name);

	node = of_parse_phandle(icp->dev->of_node, "memory-region", 0);
	if (!node) {
		dev_err(icp->dev, "no memory-region\n");
		return -ENODEV;
	}

	ret = of_address_to_resource(node, 0, &rmem);
	of_node_put(node);
	if (ret) {
		dev_err(icp->dev, "of_address_to_resource: %d\n", ret);
		return ret;
	}
	dev_info(icp->dev, "memory-region: phys=0x%llx size=0x%llx\n",
		 (u64)rmem.start, (u64)resource_size(&rmem));

	/*
	 * Try split firmware (.mdt + .bXX segments) first, then fall back to
	 * a monolithic ELF (.mbn). Both formats are handled transparently by
	 * qcom_mdt_load() via qcom_mdt_bins_are_split().
	 */
	snprintf(fw_path, sizeof(fw_path), "%s.mdt", fw_name);
	ret = firmware_request_nowarn(&fw, fw_path, icp->dev);
	if (ret) {
		dev_dbg(icp->dev, "%s not found, trying .mbn\n", fw_path);
		snprintf(fw_path, sizeof(fw_path), "%s.mbn", fw_name);
		ret = firmware_request_nowarn(&fw, fw_path, icp->dev);
	}
	dev_info(icp->dev, "firmware_request_nowarn(%s): ret=%d\n", fw_path, ret);
	if (ret)
		return ret;

	fw_size = qcom_mdt_get_size(fw);
	dev_info(icp->dev, "fw_size=%zd rmem_size=0x%llx\n",
		 fw_size, (u64)resource_size(&rmem));
	if (fw_size < 0 || (size_t)fw_size > resource_size(&rmem)) {
		release_firmware(fw);
		return -EINVAL;
	}

	vaddr = ioremap_wc(rmem.start, resource_size(&rmem));
	if (!vaddr) {
		release_firmware(fw);
		return -ENOMEM;
	}

	ret = qcom_mdt_load(icp->dev, fw, fw_path, res->pas_id, vaddr,
			    rmem.start, resource_size(&rmem), NULL);
	iounmap(vaddr);
	release_firmware(fw);

	if (ret) {
		dev_err(icp->dev, "MDT load failed: %d\n", ret);
		return ret;
	}

	return icp_map_firmware(icp, rmem.start, resource_size(&rmem));
}

/* -----------------------------------------------------------------------
 * Boot sequence
 * ----------------------------------------------------------------------- */

/*
 * Dump the Lx7 CSR debug + CIRQ fault registers. Read-only; used on the boot
 * timeout to distinguish a silently-faulting core (non-zero DBG_STATUS /
 * PFAULT_INFO / IB_STATUS) from one that simply never started.
 */
static void icp_dump_fault_regs(struct camss_icp *icp, const char *when)
{
	void __iomem *csr  = icp->csr_base;
	void __iomem *cirq = icp->cirq_base;

	dev_info(icp->dev, "fault register dump (%s):\n", when);
	dev_info(icp->dev, "  CSR.DBG_STATUS(0xC0)=0x%08x DBG_CTRL(0xC4)=0x%08x\n",
		 readl(csr + ICP_CSR_DBG_STATUS),
		 readl(csr + ICP_CSR_DBG_CTRL));
	dev_info(icp->dev,
		 "  CIRQ OB_MASK=0x%08x OB_STATUS=0x%08x IB_STATUS0=0x%08x IB_STATUS1=0x%08x\n",
		 readl(cirq + CIRQ_OB_MASK),
		 readl(cirq + CIRQ_OB_STATUS),
		 readl(cirq + CIRQ_IB_STATUS0),
		 readl(cirq + CIRQ_IB_STATUS1));
	dev_info(icp->dev, "  CIRQ IB_MASK0=0x%08x IB_MASK1=0x%08x\n",
		 readl(cirq + CIRQ_IB_MASK0),
		 readl(cirq + CIRQ_IB_MASK1));
	dev_info(icp->dev, "  CIRQ HOST2ICPINT(0x124)=0x%08x PFAULT_INFO(0x128)=0x%08x\n",
		 readl(cirq + CIRQ_HOST2ICPINT),
		 readl(cirq + CIRQ_PFAULT_INFO));
	dev_info(icp->dev,
		 "  SYS RESET=0x%08x CONTROL=0x%08x STATUS=0x%08x ACCESS=0x%08x\n",
		 readl(icp->sys_base + ICP_SYS_RESET),
		 readl(icp->sys_base + ICP_SYS_CONTROL),
		 readl(icp->sys_base + ICP_SYS_STATUS),
		 readl(icp->sys_base + ICP_SYS_ACCESS));
	dev_info(icp->dev,
		 "  SYS SID1=[0x%08x,0x%08x] SID2=[0x%08x,0x%08x] SID3=[0x%08x,0x%08x]\n",
		 readl(icp->sys_base + ICP_SYS_SID1_START_ADDR),
		 readl(icp->sys_base + ICP_SYS_SID1_END_ADDR),
		 readl(icp->sys_base + ICP_SYS_SID2_START_ADDR),
		 readl(icp->sys_base + ICP_SYS_SID2_END_ADDR),
		 readl(icp->sys_base + ICP_SYS_SID3_START_ADDR),
		 readl(icp->sys_base + ICP_SYS_SID3_END_ADDR));
}


/*
 * icp_auth_reset - authenticate the firmware image and release the core (TZ).
 * Optionally SW-resets the Lx7 first (bring-up path) and logs the post-auth
 * SYS state (TZ is expected to set CPU_EN here).
 */
static int icp_auth_reset(struct camss_icp *icp)
{
	int ret;

	ret = qcom_scm_pas_auth_and_reset(icp->res->pas_id);
	if (ret) {
		dev_err(icp->dev, "TZ auth_and_reset failed: %d\n", ret);
		return ret;
	}

	/*
	 * TrustZone authenticates the image and releases the Lx7 (secure PIL);
	 * give it a moment to come out of reset before the HFI handshake.
	 */
	usleep_range(5000, 10000);

	dev_dbg(icp->dev, "ICP firmware authenticated (PAS %d)\n",
		icp->res->pas_id);
	return 0;
}

static int icp_boot(struct camss_icp *icp)
{
	u32 hw_version;
	int ret;

	/*
	 * Power the block: runtime-PM resume turns on the TITAN_TOP GDSC and,
	 * via the pm_clk framework, enables every clock listed in the DT node.
	 * (Registers read back 0 until the first runtime-PM get powers the GDSC.)
	 */
	ret = pm_runtime_resume_and_get(icp->dev);
	if (ret < 0) {
		dev_err(icp->dev, "power domain get failed: %d\n", ret);
		return ret;
	}

	hw_version = readl(icp->csr_base + ICP_CSR_HW_VERSION);
	if (!hw_version || hw_version == 0xffffffff) {
		dev_err(icp->dev, "bad HW version 0x%08x\n", hw_version);
		ret = -EIO;
		goto err_pm;
	}

	dev_info(icp->dev, "ICP HW version %u.%u.%u (0x%08x)\n",
		 (u32)FIELD_GET(ICP_CSR_HW_VERSION_MAJOR, hw_version),
		 (u32)FIELD_GET(ICP_CSR_HW_VERSION_MINOR, hw_version),
		 (u32)FIELD_GET(ICP_CSR_HW_VERSION_STEP, hw_version),
		 hw_version);

	/*
	 * Pre-load sanity: the Lx7 should be idle (clock-gated, out of/held in
	 * reset) before we load firmware and hand it to TZ. If CPU_EN is already
	 * set or STATUS shows the core alive (WFI/OCD/debug), something (a prior
	 * boot, or the bootloader) left it running — loading firmware underneath
	 * a live core is unsafe and would also explain a wedged handshake.
	 */
	{
		u32 sys_ctrl = readl(icp->sys_base + ICP_SYS_CONTROL);
		u32 sys_stat = readl(icp->sys_base + ICP_SYS_STATUS);

		if (sys_ctrl & ICP_SYS_CONTROL_CPU_EN)
			dev_warn(icp->dev,
				 "Lx7 CPU_EN already set before firmware load\n");
		if (sys_stat & (ICP_SYS_STATUS_LX7_STANDBYWFI |
				ICP_SYS_STATUS_XOCDMODE |
				ICP_SYS_STATUS_DEBUGMODE))
			dev_warn(icp->dev,
				 "Lx7 appears active (STATUS=0x%08x) before firmware load\n",
				 sys_stat);
	}

	if (icp_skip_fw) {
		dev_warn(icp->dev, "DEBUG: skipping firmware load (icp_skip_fw)\n");
		return 0;
	}

	/*
	 * Boot orchestration. The core driver owns the SoC steps (firmware load,
	 * TZ auth + core release) and calls the HFI-provided firmware ops at the
	 * right points:
	 *   load firmware  (SoC)
	 *   fw->prepare()  (HFI: allocate buffers, build queues)
	 *   auth + release (SoC: TZ authenticates, releases the Lx7)
	 *   unmask CIRQ    (SoC: TZ's reset clears OB_MASK, so do it after auth)
	 *   fw->init()     (HFI: GP-register handshake)
	 */
	ret = icp_load_firmware(icp);
	dev_info(icp->dev, "icp_load_firmware: ret=%d\n", ret);
	if (ret)
		goto err_pm;

	ret = icp->res->fw_ops->prepare(&icp->hfi);
	if (ret)
		goto err_unmap;

	ret = icp_auth_reset(icp);
	if (ret)
		goto err_unprepare;

	/*
	 * Unmask ICP->host and watchdog interrupts. This must happen after TZ's
	 * auth_and_reset: that resets the CIRQ block, so a mask programmed
	 * earlier reads back as 0 and the firmware's ICP2HOSTINT would never be
	 * delivered.
	 */
	writel(0x7f, icp->cirq_base + CIRQ_OB_CLEAR);
	writel(CIRQ_IRQ_CLEAR_CMD, icp->cirq_base + CIRQ_OB_IRQ_CMD);
	writel(CIRQ_ICP2HOSTINT | CIRQ_WDT_BARK_WS0 | CIRQ_WDT_BITE_WS0,
	       icp->cirq_base + CIRQ_OB_MASK);

	/*
	 * The inbound (host->ICP) sources reset to masked; the firmware unmasks
	 * the ones it cares about itself (IB_MASK0=0x198, IB_MASK1=0x80000000
	 * for the host doorbell) once it is up, so the host must not touch them.
	 */

	ret = icp->res->fw_ops->init(&icp->hfi);
	if (ret) {
		/* Add the platform-side SYS + fault register dumps on failure. */
		dev_info(icp->dev,
			 "SYS at timeout: CONTROL=0x%08x STATUS=0x%08x\n",
			 readl(icp->sys_base + ICP_SYS_CONTROL),
			 readl(icp->sys_base + ICP_SYS_STATUS));
		icp_dump_fault_regs(icp, "FW READY TIMEOUT");
		goto err_stop;
	}

	return 0;

err_stop:
	/* The core was released by TZ; put it back before tearing down. */
	qcom_scm_pas_shutdown(icp->res->pas_id);
err_unprepare:
	icp->res->fw_ops->unprepare(&icp->hfi);
err_unmap:
	icp_unmap_firmware(icp);
err_pm:
	pm_runtime_put(icp->dev);
	return ret;
}

static void icp_shutdown(struct camss_icp *icp)
{
	const struct icp_resources *res = icp->res;

	qcom_scm_pas_shutdown(res->pas_id);
	icp->res->fw_ops->unprepare(&icp->hfi);
	icp_unmap_firmware(icp);

	pm_runtime_put(icp->dev);
}

/* -----------------------------------------------------------------------
 * Public API: icp_hfi_get / icp_hfi_put / icp_hfi_dev
 * ----------------------------------------------------------------------- */

struct icp_hfi *icp_hfi_get(struct device *dev)
{
	struct camss_icp *icp = dev_get_drvdata(dev);

	if (!icp)
		return ERR_PTR(-ENODEV);

	get_device(icp->dev);
	return &icp->hfi;
}
EXPORT_SYMBOL_GPL(icp_hfi_get);

void icp_hfi_put(struct icp_hfi *hfi)
{
	struct camss_icp *icp = container_of(hfi, struct camss_icp, hfi);

	put_device(icp->dev);
}
EXPORT_SYMBOL_GPL(icp_hfi_put);

struct device *icp_hfi_dev(struct icp_hfi *hfi)
{
	return hfi->dev;
}
EXPORT_SYMBOL_GPL(icp_hfi_dev);

/* -----------------------------------------------------------------------
 * Public API: icp_ctx_* session management
 * ----------------------------------------------------------------------- */

struct icp_context *icp_ctx_create(struct icp_hfi *hfi, u32 dev_type,
				   void (*cb)(struct icp_context *, int),
				   void *priv)
{
	struct icp_context *ctx;
	u32 handle_type;
	int ret;

	if (!hfi->ready)
		return ERR_PTR(-EAGAIN);

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);

	ctx->hfi         = hfi;
	ctx->dev_type    = dev_type;
	ctx->callback    = cb;
	ctx->priv        = priv;
	init_completion(&ctx->done);

	handle_type = (dev_type == HFI_DEV_TYPE_IPE ||
		       dev_type == HFI_DEV_TYPE_IPE_RT ||
		       dev_type == HFI_DEV_TYPE_IPE_SEMI_RT)
		      ? HFI_HANDLE_TYPE_IPE : HFI_HANDLE_TYPE_BPS;
	ctx->handle_type = handle_type;

	dev_dbg(hfi->dev, "ICP: creating %s session\n",
		handle_type == HFI_HANDLE_TYPE_IPE ? "IPE" : "BPS");
	ret = icp_hfi_create_handle(hfi, handle_type, (u64)(uintptr_t)ctx,
				    &ctx->fw_handle, 0);
	if (ret) {
		kfree(ctx);
		return ERR_PTR(ret);
	}

	spin_lock(&hfi->ctx_lock);
	list_add_tail(&ctx->list, &hfi->ctx_list);
	spin_unlock(&hfi->ctx_lock);

	dev_info(hfi->dev, "ICP: %s session created, fw_handle=0x%08x\n",
		 handle_type == HFI_HANDLE_TYPE_IPE ? "IPE" : "BPS",
		 ctx->fw_handle);
	return ctx;
}
EXPORT_SYMBOL_GPL(icp_ctx_create);

void icp_ctx_destroy(struct icp_context *ctx)
{
	struct icp_hfi *hfi = ctx->hfi;

	dev_info(hfi->dev, "ICP: destroying %s session fw_handle=0x%08x\n",
		 ctx->handle_type == HFI_HANDLE_TYPE_IPE ? "IPE" : "BPS",
		 ctx->fw_handle);
	icp_hfi_destroy_handle(hfi, ctx->handle_type,
				(u64)(uintptr_t)ctx, ctx->fw_handle, 0);

	spin_lock(&hfi->ctx_lock);
	list_del(&ctx->list);
	spin_unlock(&hfi->ctx_lock);

	kfree(ctx);
}
EXPORT_SYMBOL_GPL(icp_ctx_destroy);

int icp_ctx_config_io(struct icp_context *ctx, dma_addr_t cfg_iova,
		      u32 cfg_size)
{
	return icp_hfi_send_config_io(ctx->hfi, ctx->dev_type, ctx->fw_handle,
				      cfg_iova, cfg_size, 0);
}
EXPORT_SYMBOL_GPL(icp_ctx_config_io);

int icp_ctx_submit_frame(struct icp_context *ctx, struct icp_frame_request *req)
{
	dev_dbg(ctx->hfi->dev,
		"ICP: submit frame req_id=%llu fw_handle=0x%08x cmdbuf=0x%llx\n",
		req->request_id, ctx->fw_handle, (u64)req->cmdbufs_iova);
	reinit_completion(&ctx->done);
	return icp_hfi_send_frame(ctx->hfi, ctx->dev_type, ctx->fw_handle,
				  req->request_id,
				  req->cmdbufs_iova, req->cmdbufs_size);
}
EXPORT_SYMBOL_GPL(icp_ctx_submit_frame);

int icp_ctx_abort(struct icp_context *ctx)
{
	return icp_hfi_send_abort(ctx->hfi, ctx->handle_type,
				  ctx->fw_handle, ctx->fw_handle, 0);
}
EXPORT_SYMBOL_GPL(icp_ctx_abort);

int icp_ctx_wait(struct icp_context *ctx, unsigned long timeout_ms)
{
	unsigned long tmo = msecs_to_jiffies(timeout_ms);

	if (!wait_for_completion_timeout(&ctx->done, tmo))
		return -ETIMEDOUT;

	return ctx->result;
}
EXPORT_SYMBOL_GPL(icp_ctx_wait);

int icp_hfi_set_ubwc_config(struct icp_hfi *hfi, u32 dev_type,
			    struct icp_ubwc_cfg *cfg)
{
	u32 ipe_fetch = 0, ipe_write = 0, bps_fetch = 0, bps_write = 0;

	if (dev_type == HFI_DEV_TYPE_IPE ||
	    dev_type == HFI_DEV_TYPE_IPE_RT ||
	    dev_type == HFI_DEV_TYPE_IPE_SEMI_RT) {
		ipe_fetch = cfg->fetch_cfg;
		ipe_write = cfg->write_cfg;
	} else {
		bps_fetch = cfg->fetch_cfg;
		bps_write = cfg->write_cfg;
	}

	return icp_hfi_send_ubwc_config(hfi, ipe_fetch, ipe_write,
					bps_fetch, bps_write, 0);
}
EXPORT_SYMBOL_GPL(icp_hfi_set_ubwc_config);

/* -----------------------------------------------------------------------
 * Per-chip resource tables
 * ----------------------------------------------------------------------- */

static const struct icp_resources monaco_icp_res = {
	.pas_id = 33,   /* Camera ICP peripheral (Titan ICP) */
	.fw_ops = &icp_hfi_fw_ops,
};

/* -----------------------------------------------------------------------
 * Platform driver
 * ----------------------------------------------------------------------- */

static int icp_probe(struct platform_device *pdev)
{

	const struct icp_resources *res;
	struct camss_icp *icp;
	int ret;

	res = of_device_get_match_data(&pdev->dev);
	if (!res)
		return -EINVAL;

	icp = devm_kzalloc(&pdev->dev, sizeof(*icp), GFP_KERNEL);
	if (!icp)
		return -ENOMEM;

	icp->dev = &pdev->dev;
	icp->res = res;

	/* Initialise embedded HFI */
	icp->hfi.dev  = icp->dev;
	mutex_init(&icp->hfi.cmd_lock);
	init_completion(&icp->hfi.cmd_complete);
	INIT_LIST_HEAD(&icp->hfi.ctx_list);
	spin_lock_init(&icp->hfi.ctx_lock);

	platform_set_drvdata(pdev, icp);

	icp->sys_base = devm_platform_ioremap_resource_byname(pdev, "sys");
	if (IS_ERR(icp->sys_base))
		return PTR_ERR(icp->sys_base);

	icp->csr_base = devm_platform_ioremap_resource_byname(pdev, "csr");
	if (IS_ERR(icp->csr_base))
		return PTR_ERR(icp->csr_base);

	/* Hand the GP-register window to the HFI transport helpers. */
	icp->hfi.csr_base = icp->csr_base;

	icp->cirq_base = devm_platform_ioremap_resource_byname(pdev, "cirq");
	if (IS_ERR(icp->cirq_base))
		return PTR_ERR(icp->cirq_base);

	/* HFI owns the host->ICP doorbell in the cirq window. */
	icp->hfi.cirq_base = icp->cirq_base;

	icp->wd_base = devm_platform_ioremap_resource_byname(pdev, "wd0");
	if (IS_ERR(icp->wd_base))
		return PTR_ERR(icp->wd_base);

	icp->irq = platform_get_irq(pdev, 0);
	if (icp->irq < 0)
		return icp->irq;

	/*
	 * The single TITAN_TOP GDSC power-domain is auto-attached by the driver
	 * core at platform_probe() time; runtime PM get/put powers it on/off.
	 */
	icp->icc_config = devm_of_icc_get(&pdev->dev, "config");
	if (IS_ERR(icp->icc_config))
		return dev_err_probe(&pdev->dev, PTR_ERR(icp->icc_config),
				     "failed to get config interconnect\n");

	icp->icc_data = devm_of_icc_get(&pdev->dev, "data");
	if (IS_ERR(icp->icc_data))
		return dev_err_probe(&pdev->dev, PTR_ERR(icp->icc_data),
				     "failed to get data interconnect\n");

	ret = devm_request_threaded_irq(&pdev->dev, icp->irq,
					icp_isr, icp_isr_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					"camss-icp", icp);
	if (ret) {
		dev_err(&pdev->dev, "IRQ request failed: %d\n", ret);
		return ret;
	}

	ret = devm_pm_runtime_enable(&pdev->dev);
	if (ret)
		return ret;

	ret = devm_pm_clk_create(&pdev->dev);
	if (ret)
		return ret;

	/* Pull in every clock listed in the DT node via the pm_clk framework. */
	ret = of_pm_clk_add_clks(&pdev->dev);
	if (ret < 0)
		return ret;

	/*
	 * The camera NoC clock source has a single operating point and comes up
	 * on the XO fallback rate, which leaves the whole camera fabric ~20x
	 * too slow. The firmware runs from cache, so every miss crosses this
	 * fabric; at XO speed its init does not complete before the ICP
	 * watchdog expires. The operational rate is set via the node's
	 * assigned-clock-rates.
	 */

	ret = icp_boot(icp);
	if (ret)
		return ret;

	if (icp_skip_fw) {
		dev_warn(&pdev->dev, "DEBUG: bound without firmware for PM testing\n");
		return 0;
	}

	ret = icp_hfi_core_init(&icp->hfi);
	if (ret) {
		dev_err(&pdev->dev,
			"SYS: reset=0x%08x control=0x%08x status=0x%08x access=0x%08x\n",
			readl(icp->sys_base + ICP_SYS_RESET),
			readl(icp->sys_base + ICP_SYS_CONTROL),
			readl(icp->sys_base + ICP_SYS_STATUS),
			readl(icp->sys_base + ICP_SYS_ACCESS));
		dev_err(&pdev->dev, "SYS: sid1=[0x%08x,0x%08x) sid2=[0x%08x,0x%08x) sid3=[0x%08x,0x%08x)\n",
			readl(icp->sys_base + ICP_SYS_SID1_START_ADDR),
			readl(icp->sys_base + ICP_SYS_SID1_END_ADDR),
			readl(icp->sys_base + ICP_SYS_SID2_START_ADDR),
			readl(icp->sys_base + ICP_SYS_SID2_END_ADDR),
			readl(icp->sys_base + ICP_SYS_SID3_START_ADDR),
			readl(icp->sys_base + ICP_SYS_SID3_END_ADDR));
		icp_shutdown(icp);
		return ret;
	}

	icp->debugfs_root = debugfs_create_dir("camss-icp", NULL);
	icp_hfi_debugfs_init(&icp->hfi, icp->debugfs_root);

	dev_info(&pdev->dev, "ICP ready\n");
	return 0;
}

static void icp_remove(struct platform_device *pdev)
{
	struct camss_icp *icp = platform_get_drvdata(pdev);

	icp_hfi_debugfs_remove(icp->debugfs_root);
	debugfs_remove_recursive(icp->debugfs_root);
	icp_shutdown(icp);
}

static const struct of_device_id icp_of_match[] = {
	{ .compatible = "qcom,monaco-camss-icp", .data = &monaco_icp_res },
	{ }
};
MODULE_DEVICE_TABLE(of, icp_of_match);

static int icp_runtime_resume(struct device *dev)
{
	struct camss_icp *icp = dev_get_drvdata(dev);
	int ret;

	ret = icc_set_bw(icp->icc_config, 0, Bps_to_icc(ICP_ICC_CONFIG_BW_BPS));
	if (ret)
		return ret;

	ret = icc_set_bw(icp->icc_data, 0, Bps_to_icc(ICP_ICC_DATA_BW_BPS));
	if (ret)
		goto err_config;

	ret = pm_clk_resume(dev);
	if (ret)
		goto err_data;

	return 0;

err_data:
	icc_set_bw(icp->icc_data, 0, 0);
err_config:
	icc_set_bw(icp->icc_config, 0, 0);
	return ret;
}

static int icp_runtime_suspend(struct device *dev)
{
	struct camss_icp *icp = dev_get_drvdata(dev);
	int ret;

	ret = pm_clk_suspend(dev);
	if (ret)
		return ret;

	icc_set_bw(icp->icc_config, 0, 0);
	icc_set_bw(icp->icc_data, 0, 0);

	return 0;
}

static const struct dev_pm_ops icp_pm_ops = {
	SET_RUNTIME_PM_OPS(icp_runtime_suspend, icp_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static struct platform_driver icp_driver = {
	.probe  = icp_probe,
	.remove = icp_remove,
	.driver = {
		.name           = "camss-icp",
		.of_match_table = icp_of_match,
		.pm             = pm_ptr(&icp_pm_ops),
	},
};

module_platform_driver(icp_driver);

MODULE_DESCRIPTION("Qualcomm CAMSS ICP driver");
MODULE_LICENSE("GPL");
