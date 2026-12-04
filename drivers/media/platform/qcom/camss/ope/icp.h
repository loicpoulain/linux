/* SPDX-License-Identifier: GPL-2.0 */
/*
 * ope/icp.h
 *
 * Qualcomm CAMSS Image Control Processor (ICP).
 *
 * The ICP is a firmware-controlled microcontroller that drives the offline
 * processing engines (IPE/BPS) found on Titan-based camera subsystems such
 * as Monaco and Hamoa. It exposes a Host-Firmware Interface (HFI) over which
 * the host creates processing sessions and submits frames.
 *
 * This header is the interface consumed by the IPE processing driver.
 *
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __CAMSS_ICP_H__
#define __CAMSS_ICP_H__

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/types.h>

#include "icp-hfi.h"

struct icp_hfi;

/*
 * UBWC (Universal Bandwidth Compression) configuration passed from the
 * per-engine driver to the ICP firmware before the first session.
 */
struct icp_ubwc_cfg {
	u32 fetch_cfg;
	u32 write_cfg;
};

/**
 * struct icp_context - a firmware processing session
 *
 * Created per streaming session by the IPE/BPS driver. Wraps the firmware
 * handle and holds the per-context completion used to correlate frame-done
 * messages coming back on the ICP message queue.
 *
 * @hfi:       owning HFI instance
 * @dev_type:  HFI_DEV_TYPE_IPE / HFI_DEV_TYPE_BPS
 * @handle_type: HFI_HANDLE_TYPE_IPE / HFI_HANDLE_TYPE_BPS
 * @fw_handle: firmware-assigned session handle
 * @list:      membership in the HFI context list (for message routing)
 * @done:      completion signalled when the current frame finishes
 * @result:    firmware result code for the last frame
 * @callback:  optional async completion callback
 * @priv:      driver private (e.g. the IPE context)
 */
struct icp_context {
	struct icp_hfi		*hfi;
	u32			dev_type;
	u32			handle_type;
	u32			fw_handle;
	struct list_head	list;
	struct completion	done;
	int			result;
	void			(*callback)(struct icp_context *ctx, int status);
	void			*priv;
};

/**
 * struct icp_frame_request - one frame submitted to a session
 *
 * @input_iova / @input_size:   source buffer (device IOVA)
 * @output_iova / @output_size: destination buffer (device IOVA)
 * @cmdbufs_iova / @cmdbufs_size: firmware command/IQ buffer for the frame
 * @request_id: monotonically increasing per-context id (echoed back)
 * @priv:       driver private forwarded to the completion path
 */
struct icp_frame_request {
	dma_addr_t	input_iova;
	u32		input_size;
	dma_addr_t	output_iova;
	u32		output_size;
	dma_addr_t	cmdbufs_iova;
	u32		cmdbufs_size;
	u64		request_id;
	void		*priv;
};

/* ICP handle acquired by the per-engine (IPE) driver via its DT phandle. */
struct icp_hfi *icp_hfi_get(struct device *icp_dev);
void icp_hfi_put(struct icp_hfi *hfi);
struct device *icp_hfi_dev(struct icp_hfi *hfi);

/* Session lifecycle. */
struct icp_context *icp_ctx_create(struct icp_hfi *hfi, u32 dev_type,
				   void (*cb)(struct icp_context *, int),
				   void *priv);
void icp_ctx_destroy(struct icp_context *ctx);

/* Per-session configuration and frame submission. */
int icp_ctx_config_io(struct icp_context *ctx, dma_addr_t cfg_iova, u32 cfg_size);
int icp_ctx_submit_frame(struct icp_context *ctx, struct icp_frame_request *req);
int icp_ctx_abort(struct icp_context *ctx);
int icp_ctx_wait(struct icp_context *ctx, unsigned long timeout_ms);

/* UBWC config, set before first session. */
int icp_hfi_set_ubwc_config(struct icp_hfi *hfi, u32 dev_type,
			    struct icp_ubwc_cfg *cfg);

#endif /* __CAMSS_ICP_H__ */
