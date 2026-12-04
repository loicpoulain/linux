/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Qualcomm CAMSS ICP HFI Protocol Definitions
 *
 * Copyright (c) 2025 Linaro Ltd.
 */

#ifndef __CAMSS_ICP_HFI_H__
#define __CAMSS_ICP_HFI_H__

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/sizes.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define HFI_QTBL_VERSION			0xFFFFFFFF

/* ICP firmware boot command/response */
#define ICP_INIT_REQUEST_RESET			0x0
#define ICP_INIT_REQUEST_SET			0x01

#define ICP_INIT_RESP_RESET			0x00
#define ICP_INIT_RESP_SUCCESS			0x01
#define	ICP_INIT_RESP_FAILED			0x02

/*
 * ICP_CIRQ host->ICP doorbell (in the "cirq" window, icp_hfi.cirq_base).
 * Offset/bit from the downstream Lx7 map (lx7_reg.h).
 */
#define ICP_CIRQ_HOST2ICPINT			0x124
#define ICP_CIRQ_HOST2ICPINT_SET		BIT(0)

/*
 * CIRQ inbound (host->ICP) generic path. The outbound side needs a commit
 * write to OB_IRQ_CMD for a status change to take effect; these are the
 * inbound equivalents.
 */
#define ICP_CIRQ_IB_SET1			0x64
#define ICP_CIRQ_IB_STATUS1			0x74
#define ICP_CIRQ_IB_IRQ_CMD			0x80
#define ICP_CIRQ_IB_IRQ_CMD_SET			BIT(0)

/* Inbound vector bit the firmware unmasks for the host doorbell (IB_MASK1) */
#define ICP_CIRQ_IB_HOST2ICP			BIT(31)

/* Command / Response groups */
#define HFI_CMD_GRP_ICP				0
#define HFI_CMD_GRP_IPE_BPS			BIT(24)
#define HFI_CMD_GRP_CDM				BIT(25)
#define HFI_CMD_GRP_DBG				(BIT(24) | BIT(25))

/* Command / Response offsets */
#define HFI_CMD_BASE				BIT(16)
#define HFI_RSP_BASE				BIT(17)

/* System Commands */
#define HFI_CMD_SYS_INIT			0x10001
#define HFI_CMD_SYS_PC_PREP			0x10002
#define HFI_CMD_SYS_SET_PROPERTY		0x10003
#define HFI_CMD_SYS_GET_PROPERTY		0x10004
#define HFI_CMD_SYS_PING			0x10005
#define HFI_CMD_SYS_RESET			0x10006

/* ICP Firmware result codes */
#define CAMERAICP_OK				0x00
#define CAMERAICP_EFAILED			0x01
#define CAMERAICP_ENOMEMORY			0x02
#define CAMERAICP_EBADSTATE			0x03
#define CAMERAICP_EBADPARM			0x04
#define CAMERAICP_EBADITEM			0x05
#define CAMERAICP_EINVALIDFORMAT		0x06
#define CAMERAICP_EUNSUPPORTED			0x07
#define CAMERAICP_EOUTOFBOUND			0x08
#define CAMERAICP_ETIMEDOUT			0x09
#define CAMERAICP_EABORTED			0x0a
#define CAMERAICP_EHWVIOLATION			0x0b
#define CAMERAICP_ECDMERROR			0x0c

/* System Messages */
#define HFI_MSG_ICP_COMMON_START		0x20000
#define HFI_MSG_SYS_INIT_DONE			0x20001
#define HFI_MSG_SYS_PC_PREP_DONE		0x20002
#define HFI_MSG_SYS_DEBUG			0x20003
#define HFI_MSG_SYS_IDLE			0x20004
#define HFI_MSG_SYS_PROPERTY_INFO		0x20005
#define HFI_MSG_SYS_PING_ACK			0x20006
#define HFI_MSG_SYS_RESET_ACK			0x20007
#define HFI_MSG_EVENT_NOTIFY			0x20008

/* IPE/BPS Commands */
#define HFI_CMD_IPEBPS_CREATE_HANDLE		0x1010008
#define HFI_CMD_IPEBPS_ASYNC_COMMAND_DIRECT	0x101000a
#define HFI_CMD_IPEBPS_ASYNC_COMMAND_INDIRECT	0x101000e

/* IPE/BPS Messages */
#define HFI_MSG_IPEBPS_CREATE_HANDLE_ACK	0x1020008
#define HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK		0x102000a
#define HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK	0x102000e

/* Opcodes */
#define HFI_IPEBPS_CMD_OPCODE_BPS_CONFIG_IO	0x1
#define HFI_IPEBPS_CMD_OPCODE_BPS_FRAME_PROCESS	0x2
#define HFI_IPEBPS_CMD_OPCODE_BPS_ABORT		0x3
#define HFI_IPEBPS_CMD_OPCODE_BPS_DESTROY	0x4

#define HFI_IPEBPS_CMD_OPCODE_IPE_CONFIG_IO	0x5
#define HFI_IPEBPS_CMD_OPCODE_IPE_FRAME_PROCESS	0x6
#define HFI_IPEBPS_CMD_OPCODE_IPE_ABORT		0x7
#define HFI_IPEBPS_CMD_OPCODE_IPE_DESTROY	0x8

#define HFI_IPEBPS_CMD_OPCODE_BPS_WAIT_FOR_IPE	0x9
#define HFI_IPEBPS_CMD_OPCODE_BPS_WAIT_FOR_BPS	0xa
#define HFI_IPEBPS_CMD_OPCODE_IPE_WAIT_FOR_BPS	0xb
#define HFI_IPEBPS_CMD_OPCODE_IPE_WAIT_FOR_IPE	0xc

#define HFI_IPEBPS_CMD_OPCODE_MEM_MAP		0xe
#define HFI_IPEBPS_CMD_OPCODE_MEM_UNMAP		0xf

/* Device Types */
#define HFI_DEV_TYPE_BPS			1
#define HFI_DEV_TYPE_IPE_RT			2
#define HFI_DEV_TYPE_IPE			3
#define HFI_DEV_TYPE_IPE_SEMI_RT		4
#define HFI_DEV_TYPE_BPS_RT			5
#define HFI_DEV_TYPE_BPS_SEMI_RT		6

/* Events */
#define HFI_EVENT_SYS_ERROR			0x01
#define HFI_EVENT_ICP_ERROR			0x02
#define HFI_EVENT_IPE_BPS_ERROR			0x03
#define HFI_EVENT_CDM_ERROR			0x04
#define HFI_EVENT_DBG_ERROR			0x05

/* Property Types */
#define HFI_PROP_SYS_DEBUG_CFG			0x01
#define HFI_PROP_SYS_UBWC_CFG			0x02
#define HFI_PROP_SYS_IMAGE_VER			0x03
#define HFI_PROP_SYS_SUPPORTED			0x04
#define HFI_PROP_SYS_IPEBPS_PC			0x05

/*
 * Debug levels
 */
#define HFI_DEBUG_MSG_LOW			BIT(0)
#define HFI_DEBUG_MSG_MEDIUM			BIT(1)
#define HFI_DEBUG_MSG_HIGH			BIT(2)
#define HFI_DEBUG_MSG_ERROR			BIT(3)
#define HFI_DEBUG_MSG_FATAL			BIT(4)
#define HFI_DEBUG_MSG_PERF			BIT(5)

/*
 * Debug output modes
 */
#define HFI_DEBUG_MODE_QUEUE			0x00000001
#define HFI_DEBUG_MODE_QDSS			0x00000002

/*
 * Handle types for CREATE_HANDLE
 */
#define HFI_HANDLE_TYPE_BPS			1
#define HFI_HANDLE_TYPE_IPE			2

/*
 * Queue indexes
 */
enum {
	HFI_Q_CMD_TYPE = 0,
	HFI_Q_MSG_TYPE,
	HFI_Q_DBG_TYPE,
	HFI_Q_MAX,
};

/*
 * Number of queue headers the firmware expects the table to be sized for.
 * Only HFI_Q_MAX of them are ever activated.
 */
#define HFI_Q_TBL_MAX				4

/* Queue header status field */
#define HFI_Q_STATUS_INACTIVE			0
#define HFI_Q_STATUS_ACTIVE			1

/* Variable-size packets: the size is carried in each packet header */
#define HFI_Q_VAR_SIZE_PKT			0

/* Watermark (in words) the firmware batches debug messages behind */
#define HFI_Q_DBG_TX_WM				1024

/* Memory Sizes */
#define HFI_QTBL_SIZE				SZ_1M
#define HFI_CMD_Q_SIZE				SZ_1M
#define HFI_MSG_Q_SIZE				SZ_1M
#define HFI_DBG_Q_SIZE				SZ_1M
#define HFI_SFR_LOG_SIZE			SZ_4K

#define HFI_CMD_Q_DATA_SIZE			SZ_4K
#define HFI_MSG_Q_DATA_SIZE			SZ_4K
#define HFI_DBG_Q_DATA_SIZE			102400

#define HFI_SHMEM_SIZE				SZ_1M
#define HFI_FWUNCACHED_SIZE			(7 * SZ_1M)
#define HFI_QDSS_SIZE				SZ_1M
#define HFI_QTBL_SIZE				SZ_1M
#define HFI_Q_SIZE				SZ_1M
#define HFI_SFR_SIZE				SZ_8K
#define HFI_SECHEAP_SIZE			SZ_1M

/*
 * General Purpose registers
 *
 * GP registers start at CSR base + 0x20. CAMX defines them as:
 *   GEN_PURPOSE_REG(n) = n * 4, relative to (CSR + 0x20)
 *
 * So GP0 = CSR+0x20, GP1 = CSR+0x24, GP2 = CSR+0x28, GP3 = CSR+0x2C, etc.
 *
 * Offsets below are absolute from CSR base for direct use with csr_base.
 */
#define HFI_REG_FW_VERSION			0x24  /* GP1 - firmware writes version */
#define HFI_REG_HOST_ICP_INIT_REQ		0x28  /* GP2 - host signals init request */
#define HFI_REG_ICP_HOST_INIT_RESP		0x2C  /* GP3 - firmware signals ready */
#define HFI_REG_SHARED_MEM_PTR			0x30  /* GP4 - shared memory IOVA */
#define HFI_REG_SHARED_MEM_SIZE			0x34  /* GP5 - shared memory size */
#define HFI_REG_QTBL_PTR			0x38  /* GP6 - q table IOVA */
#define HFI_REG_SECONDARY_HEAP_PTR		0x3C  /* GP7 - secondary heap IOVA */
#define HFI_REG_SECONDARY_HEAP_SIZE		0x40  /* GP8 - secondary heap size */
#define HFI_REG_RESERVED			0x44  /* GP9 - reserved/status */
#define HFI_REG_SFR_PTR				0x48  /* GP10 - SFR buffer IOVA */
#define HFI_REG_QDSS_IOVA			0x4C  /* GP11 - QDSS buffer IOVA */
#define HFI_REG_QDSS_IOVA_SIZE			0x50  /* GP12 - QDSS buffer size */
#define HFI_REG_IO_REGION_1_IOVA		0x54  /* GP13 - IO region 1 IOVA */
#define HFI_REG_IO_REGION_1_SIZE		0x58  /* GP14 - IO region 1 size */
#define HFI_REG_IO_REGION_2_IOVA		0x5C  /* GP15 - IO region 2 IOVA */
#define HFI_REG_IO_REGION_2_SIZE		0x60  /* GP16 - IO region 2 size */
#define HFI_REG_FWUNCACHED_IOVA			0x64  /* GP17 - FW uncached region IOVA */
#define HFI_REG_FWUNCACHED_SIZE			0x68  /* GP18 - FW uncached region size */

/*
 * ICP IOVA layout. The firmware sets up its own address translation from the
 * region descriptors handed to it in the GP registers, so these have to match
 * the address space the host actually allocates image buffers from.
 *
 * The firmware image itself is mapped at IOVA 0 (see icp_map_firmware()), the
 * Lx7 aliases its local TCM over the top of the address space, and image
 * buffers live in the IO region in between.
 */
#define ICP_IO_REGION_1_IOVA			0x80000000
#define ICP_IO_REGION_1_SIZE			0x60000000

/*
 * Fixed IOVAs for the regions handed to the firmware. The Lx7 aliases its
 * local TCM over the top of its address space, so the IOVAs the DMA allocator
 * naturally hands out (near the top of the 32-bit aperture) are not reachable
 * by the firmware at all; place the regions in the low windows instead.
 */
#define ICP_SHMEM_IOVA				0x40000000
#define ICP_QDSS_IOVA				0x70000000
#define ICP_FWUNCACHED_IOVA			0x70100000

/* HFI constants */
#define HFI_QUEUE_TABLE_VERSION			0xFFFFFFFF

#define HFI_BYTE_WORD_SHIFT			0x02

#define HFI_MAX_PROPS				16

struct hfi_resources {
	u32 shmem_size;
	u32 qdss_size;
	u32 fwuncached_size;
	u32 secheap_size;
	u32 q_tbl_size;
	u32 qdata_size[HFI_Q_MAX];
	u32 sfr_size;
};

struct icp_hfi_mem_region {
	void *vaddr;
	dma_addr_t dma_addr;
	/*
	 * IOVA the allocator handed us, kept for dma_free_coherent(). Regions
	 * the firmware sees are remapped to a fixed IOVA (dma_addr above) in a
	 * window the firmware's own address translation covers.
	 */
	dma_addr_t alloc_dma;
	size_t size;
};

struct icp_hfi_mem {
	/* These get their own allocations */
	struct icp_hfi_mem_region shmem;
	struct icp_hfi_mem_region qdss;
	struct icp_hfi_mem_region fwuncached;

	/* Pointers into the fwuncached region */
	struct icp_hfi_mem_region secheap;
	struct icp_hfi_mem_region q_tbl;
	struct icp_hfi_mem_region q_data[HFI_Q_MAX];
	struct icp_hfi_mem_region sfr;
};

/*
 * Platform-provided firmware/boot operations. The HFI core calls these to
 * ring the doorbell and to drive the SoC-specific parts of the boot handshake
 * (releasing the core, enabling run-time interrupts) without knowing about the
 * platform's SYS/CIRQ registers or TZ. Supplied via per-platform data.
 */
/*
 * Firmware/transport operations IMPLEMENTED BY the HFI layer (icp-hfi.c) and
 * CALLED BY the core driver (icp.c) at the appropriate points of the boot
 * sequence. The core driver owns power/clocks and the SoC firmware bring-up
 * (load + PAS auth + core release) and interleaves those between these calls;
 * it contains no HFI logic itself.
 *
 *   prepare:   allocate the HFI buffers and build the queue table.
 *   init:      run the boot handshake — latch the GP registers, assert
 *              INIT_REQUEST, poll for INIT_RESP and read the firmware version.
 *              The core must have released the processor before calling this.
 *   unprepare: tear down what prepare() built (teardown / error unwind).
 *
 * prepare/init return 0 on success or a negative errno.
 */
struct icp_hfi;

struct icp_fw_ops {
	int  (*prepare)(struct icp_hfi *hfi);
	int  (*init)(struct icp_hfi *hfi);
	void (*unprepare)(struct icp_hfi *hfi);
};

/* The concrete HFI implementation of the above (defined in icp-hfi.c). */
extern const struct icp_fw_ops icp_hfi_fw_ops;

struct icp_hfi {
	struct device *dev;
	struct icp_hfi_mem hfi_mem;
	const struct hfi_resources *res;

	/*
	 * Register windows the HFI transport drives, handed in by the core
	 * driver (icp.c) at probe as plain data (no platform code runs in HFI):
	 *  - csr_base:  the "csr" range holding the GP registers (handshake +
	 *               HFI address latching).
	 *  - cirq_base: the "cirq" range holding the host->ICP doorbell.
	 */
	void __iomem *csr_base;
	void __iomem *cirq_base;

	/*
	 * Queue Table Pointer
	 * Points to hfi_q_tbl_hdr at hfi_mem.q_tbl.vaddr
	 * Contains header + 4 x struct hfi_q_header
	 */
	struct hfi_q_tbl_hdr *q_tbl;

	/*
	* Synchronization
	*/
	struct mutex cmd_lock;
	struct completion cmd_complete;

	/*
	 * Response scratch for synchronous commands. Filled by the message
	 * queue processing before cmd_complete is signalled.
	 */
	u32 last_error;
	u32 last_fw_handle;

	/*
	 * Active processing sessions. Frame-done messages carry the firmware
	 * handle / user_data which is used to look up the owning context.
	 */
	struct list_head ctx_list;
	spinlock_t ctx_lock;

	/* Deferred completion (frame-done callbacks run in process context). */
	struct workqueue_struct *wq;

	/*
	 * State
	 */
	bool ready;         /* HFI fully initialized */
	u32 fw_version;     /* From GP1 register after boot */
	u32 api_version;    /* From INIT_DONE response */

	/* Properties */
	u32 prop_num;
	u32 properties[HFI_MAX_PROPS];

	/* Debug */
	struct hfi_sfr *sfr;
};

/*
 * HFI Queue Header - CAMX compatible
 * Each field is padded to 64 bytes (16 u32s) for cache line alignment.
 * The firmware expects this exact layout.
 */
struct hfi_q_hdr {
	u32 dummy0[15];
	u32 status;
	u32 dummy1[15];
	u32 start_addr;
	u32 dummy2[15];
	u32 type;
	u32 dummy3[15];
	u32 q_size;
	u32 dummy4[15];
	u32 pkt_size;
	u32 dummy5[15];
	u32 pkt_drop_cnt;
	u32 dummy6[15];
	u32 rx_wm;
	u32 dummy7[15];
	u32 tx_wm;
	u32 dummy8[15];
	u32 rx_req;
	u32 dummy9[15];
	u32 tx_req;
	u32 dummy10[15];
	u32 rx_irq_status;
	u32 dummy11[15];
	u32 tx_irq_status;
	u32 dummy12[15];
	u32 read_idx;
	u32 dummy13[15];
	u32 write_idx;
	u32 dummy14[15];
} __packed;

struct hfi_q_tbl_hdr {
	u32 version;
	u32 size;
	u32 q_hdr0_offset;
	u32 q_hdr_size;
	u32 num_queues;
	u32 num_active_queues;
	struct hfi_q_hdr q_hdr[];
} __packed;

struct hfi_pkt_hdr {
	u32 size;
	u32 type;
} __packed;

struct hfi_cmd_sys_init {
	struct hfi_pkt_hdr hdr;
} __packed;

struct hfi_msg_init_done {
	struct hfi_pkt_hdr hdr;
	u32 error;
	u32 prop_num;
	u32 prop_data[];
} __packed;

struct hfi_cmd_ping {
	struct hfi_pkt_hdr hdr;
	u64 user_data;
} __packed;

struct hfi_msg_ping_ack {
	struct hfi_pkt_hdr hdr;
	u64 user_data;
} __packed;

struct hfi_msg_event {
	struct hfi_pkt_hdr hdr;
	u32 session_id;
	u32 event_id;
	u32 data1;
	u32 data2;
} __packed;

struct hfi_cmd_ubwc_cfg {
	struct hfi_pkt_hdr hdr;
	u32 num_params;
	u32 prop_type;
	u32 ipe_fetch;
	u32 ipe_write;
	u32 bps_fetch;
	u32 bps_write;
} __packed;

struct hfi_cmd_create_handle {
	struct hfi_pkt_hdr hdr;
	u32 handle_type;
	u64 user_data0;
	u64 user_data1;
} __packed;

struct hfi_msg_create_handle_ack {
	struct hfi_pkt_hdr hdr;
	u32 error;
	u32 fw_handle;
	u64 user_data0;
	u64 user_data1;
} __packed;

struct hfi_cmd_async {
	struct hfi_pkt_hdr hdr;
	u32 opcode;
	u32 fw_handle;
	u64 user_data0;
	u64 user_data1;
	u32 num_handles;
	u32 handle[1];
	u32 payload[];
} __packed;

#define HFI_MSG_ASYNC_MAX_MSG 32
struct hfi_msg_async_ack {
	struct hfi_pkt_hdr hdr;
	u32 opcode;
	u64 user_data0;
	u64 user_data1;
	u32 error;
	u32 msg[HFI_MSG_ASYNC_MAX_MSG];
} __packed;

struct hfi_cmd_set_property {
	struct hfi_pkt_hdr hdr;
	u32 num_prop;
	u32 prop_data[];
} __packed;

struct hfi_msg_debug {
	struct hfi_pkt_hdr hdr;
	u32 msg_type;
	u32 msg_size;
	u32 timestamp_hi;
	u32 timestamp_lo;
	u8  msg_data[];
} __packed;

struct hfi_debug_cfg {
	u32 debug_config;
	u32 debug_mode;
} __packed;

struct hfi_msg_debug_level {
	struct hfi_cmd_set_property hdr;
	u32 prop_id;
	struct hfi_debug_cfg cfg;
} __packed;

struct hfi_sfr {
	u32 size;
	char msg[HFI_SFR_LOG_SIZE];
};

static inline u32 hfi_pkt_size(void *pkt)
{
	struct hfi_pkt_hdr *pkt_hdr = pkt;
	return pkt_hdr->size;
}

static inline u32 hfi_pkt_type(void *pkt)
{
	struct hfi_pkt_hdr *pkt_hdr = pkt;
	return pkt_hdr->type;
}

static inline bool hfi_queue_empty(struct hfi_q_hdr *q)
{
	return READ_ONCE(q->read_idx) == READ_ONCE(q->write_idx);
}

static inline u32 hfi_queue_free(struct hfi_q_hdr *q)
{
	u32 ri = READ_ONCE(q->read_idx);
	u32 wi = READ_ONCE(q->write_idx);
	u32 used = (wi >= ri) ? (wi - ri) : (q->q_size - ri + wi);

	return q->q_size - used - 1;
}

/* Queue management */
int icp_hfi_init_queues(struct icp_hfi *hfi);
void icp_hfi_deinit_queues(struct icp_hfi *hfi);

/* Dump the GP registers + programmed IOVAs (debug) */
void icp_hfi_dump_gp_regs(struct icp_hfi *hfi, const char *when);

/* ISR support - called from threaded IRQ handler */
void icp_hfi_flush_debug_queue(struct icp_hfi *hfi);
bool icp_hfi_process_msg_queue(struct icp_hfi *hfi);

/* Core operations */
int icp_hfi_core_init(struct icp_hfi *hfi);
void icp_hfi_dump_sfr(struct icp_hfi *hfi);
void icp_hfi_dump_state(struct icp_hfi *hfi, const char *when);

/* Session handle lifecycle (low-level HFI). */
int icp_hfi_create_handle(struct icp_hfi *hfi, u32 handle_type,
			  u64 ctx, u32 *fw_handle, u32 timeout_ms);
int icp_hfi_destroy_handle(struct icp_hfi *hfi, u32 handle_type,
			   u64 ctx, u32 fw_handle, u32 timeout_ms);
int icp_hfi_send_abort(struct icp_hfi *hfi, u32 handle_type,
		       u64 ctx, u32 fw_handle, u32 timeout_ms);

/* Async IPE/BPS command helpers (config-io / frame-process). */
int icp_hfi_send_frame(struct icp_hfi *hfi, u32 dev_type, u32 fw_handle,
		       u64 request_id, dma_addr_t cmdbufs_iova, u32 cmdbufs_size);
int icp_hfi_send_config_io(struct icp_hfi *hfi, u32 dev_type, u32 fw_handle,
			   dma_addr_t cfg_iova, u32 cfg_size, u32 timeout_ms);
int icp_hfi_send_ubwc_config(struct icp_hfi *hfi, u32 ipe_fetch, u32 ipe_write,
			     u32 bps_fetch, u32 bps_write, u32 timeout_ms);


/* -----------------------------------------------------------------------
 * IPE / BPS firmware packet structures
 *
 * These define the layout of the command buffer (IpeFrameProcessData /
 * BpsFrameProcessData) that the host builds in DMA-coherent memory and
 * passes as cmdbufs_iova to HFI_CMD_IPEBPS_ASYNC_COMMAND_INDIRECT.
 *
 * Reference: Titan ICP Auto HPG v1.9, section "ICP Packet Interface"
 * ----------------------------------------------------------------------- */

/*
 * Buffer descriptor used inside the firmware packet to describe one
 * DMA buffer (input image, output image, scratch, temporal reference, etc.)
 */
struct hfi_buf_desc {
	u32 buf_iova_lo;	/* lower 32 bits of device IOVA */
	u32 buf_iova_hi;	/* upper 32 bits of device IOVA */
	u32 buf_size;		/* size in bytes */
	u32 meta_iova_lo;	/* UBWC metadata IOVA lo (0 if not UBWC) */
	u32 meta_iova_hi;	/* UBWC metadata IOVA hi */
	u32 meta_size;		/* UBWC metadata size (0 if not UBWC) */
} __packed;

/*
 * CDM (Command DMA) buffer descriptor — points to the register-programming
 * sequence the firmware's CDM engine will replay into the IPE/BPS hardware.
 */
struct hfi_cdm_buf_desc {
	u32 cdm_iova_lo;
	u32 cdm_iova_hi;
	u32 cdm_size;
	u32 cdm_buf_type;	/* 0 = direct, 1 = indirect */
} __packed;

/*
 * IpeFrameProcessData — the top-level firmware packet for one IPE frame.
 *
 * The host allocates this structure (plus the CDM and IQ buffers it points
 * to) in DMA-coherent memory, fills it in, and passes its IOVA as the
 * cmdbufs_iova argument to icp_hfi_send_frame().
 *
 * Sizes of the IQ settings and CDM buffers are hardware-version dependent;
 * the values below are conservative upper bounds for Titan 692 (Monaco).
 */

/* Maximum number of CDM programs in one frame */
#define IPE_MAX_CDM_PROGRAMS		8

/* Maximum number of pass-through (NPS/PPS) output ports */
#define IPE_MAX_OUTPUT_PORTS		2

struct hfi_ipe_frame_process_data {
	/* Input image buffer */
	struct hfi_buf_desc input;

	/* Output image buffers (up to IPE_MAX_OUTPUT_PORTS for SIMO) */
	struct hfi_buf_desc output[IPE_MAX_OUTPUT_PORTS];

	/* Temporal reference buffers (2 — roles swap every frame) */
	struct hfi_buf_desc temporal_ref[2];

	/* Per-frame scratch buffer */
	struct hfi_buf_desc scratch;

	/* IQ settings buffer (IpeIQSettings) */
	u32 iq_settings_iova_lo;
	u32 iq_settings_iova_hi;
	u32 iq_settings_size;

	/* CDM command buffer array */
	u32 cdm_buf_iova_lo;
	u32 cdm_buf_iova_hi;
	u32 cdm_buf_size;
	u32 num_cdm_programs;

	/* Frame dimensions */
	u32 input_width;
	u32 input_height;
	u32 output_width;
	u32 output_height;

	/* Flags */
	u32 frame_flags;	/* bit 0: temporal ref valid, bit 1: SIMO */

	u32 reserved[4];
} __packed;

/* Sizes for internal buffer allocation (conservative for Titan 692) */
#define IPE_IQ_SETTINGS_SIZE		SZ_64K	/* IpeIQSettings */
#define IPE_CDM_BUF_SIZE		SZ_64K	/* CDM command buffer */
#define IPE_SCRATCH_BUF_SIZE		(4 * SZ_1M)  /* per-frame scratch */
#define IPE_TEMPORAL_BUF_SIZE		(4 * SZ_1M)  /* temporal reference */

/* Number of command buffer slots in the pool (double-buffered) */
#define IPE_CMD_BUF_POOL_SIZE		2

/* BPS chaining: send IPE_WAIT_FOR_BPS before IPE frame submit */
int icp_hfi_send_wait_for_bps(struct icp_hfi *hfi, u32 ipe_fw_handle,
			       u32 bps_fw_handle, u32 timeout_ms);

/* debugfs (no-ops when CONFIG_DEBUG_FS is not set) */
struct dentry;
void icp_hfi_debugfs_init(struct icp_hfi *hfi, struct dentry *parent);
void icp_hfi_debugfs_remove(struct dentry *parent);

#endif /* __CAMSS_ICP_HFI_H__ */
