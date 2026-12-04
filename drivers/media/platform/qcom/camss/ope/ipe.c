// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm CAMSS Image Processing Engine (IPE) driver
 *
 * The IPE is a firmware-controlled offline image processor found on
 * Monaco and Hamoa camera subsystems.  It is driven by the ICP firmware
 * via the HFI protocol; this driver exposes a V4L2 interface using the
 * same pipeline/params infrastructure as the OPE driver.
 *
 * Copyright (c) 2025 Linaro Ltd.
 */

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "icp.h"
#include "icp-hfi.h"
#include "pipeline.h"

#define IPE_NAME		"qcom-camss-ipe"

/* Minimum / maximum frame dimensions (must be even) */
#define IPE_MIN_W		24
#define IPE_MIN_H		16
#define IPE_MAX_W		4096
#define IPE_MAX_H		3072

#define DEFAULT_FRAMERATE	30

/* -----------------------------------------------------------------------
 * Pixel format table
 * ----------------------------------------------------------------------- */

struct ipe_fmt {
	u32		fourcc;
	unsigned int	depth;
	unsigned int	align;
	unsigned int	num_planes;
	u32		mbus_code;
};

/*
 * IPE operates entirely in the YUV domain.  It does NOT accept Bayer/RAW
 * input — that is the job of BPS (Bayer Processing Stage).  The typical
 * pipeline is:
 *
 *   Sensor → IFE (real-time ISP) → BPS (Bayer→YUV, offline)
 *                                        ↓
 *                                   IPE (YUV denoising / scaling / colour)
 *                                        ↓
 *                               Preview / Video / Snapshot
 *
 * On Monaco (Titan 692) BPS is not present, so IPE receives YUV frames
 * that have already been processed by the IFE real-time pipeline.
 *
 * Supported input formats: 8-bit and 10-bit YUV semi-planar (NV12/NV21)
 * and 10-bit packed (P010).  The NPS (noise processing) and PPS (post
 * processing) stages both operate on these formats.
 *
 * Supported output formats: same YUV set plus packed YUYV/YVYU for
 * display-ready output.
 */
static const struct ipe_fmt ipe_input_fmts[] = {
	/* 8-bit YUV 4:2:0 semi-planar */
	{
		.fourcc     = V4L2_PIX_FMT_NV12,
		.depth      = 12,
		.align      = 2,
		.num_planes = 2,
		.mbus_code  = MEDIA_BUS_FMT_UYVY8_1X16,
	},
	{
		.fourcc     = V4L2_PIX_FMT_NV21,
		.depth      = 12,
		.align      = 2,
		.num_planes = 2,
		.mbus_code  = MEDIA_BUS_FMT_VYUY8_1X16,
	},
	/* 10-bit YUV 4:2:0 semi-planar (P010, little-endian) */
	{
		.fourcc     = V4L2_PIX_FMT_P010,
		.depth      = 15,	/* 10-bit packed: 2 bytes/sample, 1.5 planes */
		.align      = 2,
		.num_planes = 2,
		.mbus_code  = MEDIA_BUS_FMT_UYVY10_1X20,
	},
};

static const struct ipe_fmt ipe_output_fmts[] = {
	/* 8-bit YUV 4:2:0 semi-planar */
	{
		.fourcc     = V4L2_PIX_FMT_NV12,
		.depth      = 12,
		.align      = 2,
		.num_planes = 2,
		.mbus_code  = MEDIA_BUS_FMT_UYVY8_1X16,
	},
	{
		.fourcc     = V4L2_PIX_FMT_NV21,
		.depth      = 12,
		.align      = 2,
		.num_planes = 2,
		.mbus_code  = MEDIA_BUS_FMT_VYUY8_1X16,
	},
	/* 8-bit YUV 4:2:2 packed (display-ready) */
	{
		.fourcc     = V4L2_PIX_FMT_YUYV,
		.depth      = 16,
		.align      = 2,
		.num_planes = 1,
		.mbus_code  = MEDIA_BUS_FMT_YUYV8_1X16,
	},
	{
		.fourcc     = V4L2_PIX_FMT_YVYU,
		.depth      = 16,
		.align      = 2,
		.num_planes = 1,
		.mbus_code  = MEDIA_BUS_FMT_YVYU8_1X16,
	},
	/* 10-bit YUV 4:2:0 semi-planar */
	{
		.fourcc     = V4L2_PIX_FMT_P010,
		.depth      = 15,
		.align      = 2,
		.num_planes = 2,
		.mbus_code  = MEDIA_BUS_FMT_UYVY10_1X20,
	},
};

/* -----------------------------------------------------------------------
 * Pipeline entity / queue indices
 * ----------------------------------------------------------------------- */

enum {
	IPE_ENTITY_FRAME_IN,
	IPE_ENTITY_PARAMS,
	IPE_ENTITY_PROC,
	IPE_ENTITY_DISP,
	IPE_ENTITY_DISP_OUT,
	IPE_ENTITY_COUNT,
};

enum {
	IPE_QUEUE_FRAME_IN,
	IPE_QUEUE_DISP_OUT,
	IPE_QUEUE_PARAMS,
	IPE_QUEUE_COUNT,
};

/* Pad indices on the PROC subdev */
enum {
	IPE_PROC_PAD_SINK_IN,
	IPE_PROC_PAD_SINK_PAR,
	IPE_PROC_PAD_SOURCE,
	IPE_PROC_PADS_NUM,
};

/* Pad indices on the DISP subdev */
enum {
	IPE_DISP_PAD_SINK,
	IPE_DISP_PAD_SOURCE,
	IPE_DISP_PADS_NUM,
};

/* -----------------------------------------------------------------------
 * Per-context state
 * ----------------------------------------------------------------------- */

struct ipe_fmt_info {
	const struct ipe_fmt	*fmt;
	u32			width;
	u32			height;
	u32			bytesperline;
	u32			sizeimage;
	u32			colorspace;
	struct v4l2_fract	timeperframe;
};

struct ipe_queue {
	struct vb2_queue	vq;
	struct list_head	rdy_queue;
	spinlock_t		rdy_spinlock;
};

/*
 * Internal DMA buffers allocated per session.
 *
 * temporal[2]: loop-back reference buffers — roles swap every frame.
 *              Never freed while the session is open.
 * scratch[2]:  per-frame scratch — double-buffered so frame N+1 can be
 *              submitted before frame N completes.
 * cmdbuf[2]:   DMA-coherent slots for hfi_ipe_frame_process_data +
 *              IQ settings.  Recycled after frame completion.
 */
struct ipe_dma_buf {
	void		*vaddr;
	dma_addr_t	dma_addr;
	size_t		size;
};

struct ipe_internal_bufs {
	struct ipe_dma_buf temporal[2];
	struct ipe_dma_buf scratch[2];
	struct ipe_dma_buf cmdbuf[IPE_CMD_BUF_POOL_SIZE];
};

struct ipe_ctx {
	struct ipe_dev		*ipe;
	struct list_head	list;

	struct mutex		vbq_lock;

	struct ipe_fmt_info	fmt_in;
	struct ipe_fmt_info	fmt_out;

	struct ipe_queue	queues[IPE_QUEUE_COUNT];

	/* ICP firmware session */
	struct icp_context	*icp_ctx;

	/* Internal firmware buffers */
	struct ipe_internal_bufs bufs;

	/* Current job */
	struct vb2_v4l2_buffer	*src_buf;
	struct vb2_v4l2_buffer	*dst_buf;
	u64			request_id;

	/*
	 * Temporal reference buffer index: alternates 0/1 each frame so
	 * the output of frame N becomes the input reference of frame N+1.
	 */
	unsigned int		temporal_idx;

	/* Scratch / cmdbuf slot index (cycles through IPE_CMD_BUF_POOL_SIZE) */
	unsigned int		slot_idx;
};

/* -----------------------------------------------------------------------
 * Device state
 * ----------------------------------------------------------------------- */

struct ipe_dev {
	struct device		*dev;

	/* ICP handle (obtained via DT phandle) */
	struct icp_hfi		*hfi;

	struct v4l2_device	v4l2_dev;
	struct media_device	mdev;
	struct camss_isp_pipeline *pipeline;

	struct mutex		mutex;
	struct list_head	ctx_list;
	spinlock_t		sched_lock;
	struct work_struct	run_work;

	struct ipe_ctx		*shared_ctx;
	int			open_count;
};

/* -----------------------------------------------------------------------
 * Helpers
 * ----------------------------------------------------------------------- */

static const struct ipe_fmt *ipe_find_fmt(const struct ipe_fmt *fmts,
					  unsigned int n, u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		if (fmts[i].fourcc == fourcc)
			return &fmts[i];
	return NULL;
}

static void ipe_fill_pix_format(struct v4l2_pix_format_mplane *pix,
				const struct ipe_fmt_info *fi)
{
	pix->width		= fi->width;
	pix->height		= fi->height;
	pix->pixelformat	= fi->fmt->fourcc;
	pix->colorspace		= fi->colorspace;
	pix->num_planes		= fi->fmt->num_planes;
	pix->plane_fmt[0].bytesperline = fi->bytesperline;
	pix->plane_fmt[0].sizeimage    = fi->sizeimage;
}

/* -----------------------------------------------------------------------
 * ICP frame-done callback
 * ----------------------------------------------------------------------- */

static void ipe_frame_done(struct icp_context *icp_ctx, int status)
{
	struct ipe_ctx *ctx = icp_ctx->priv;
	enum vb2_buffer_state state;

	dev_dbg(ctx->ipe->dev,
		"IPE: frame done req=%llu status=%d\n",
		ctx->request_id, status);

	state = status ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE;

	if (ctx->src_buf) {
		vb2_buffer_done(&ctx->src_buf->vb2_buf, state);
		ctx->src_buf = NULL;
	}
	if (ctx->dst_buf) {
		vb2_buffer_done(&ctx->dst_buf->vb2_buf, state);
		ctx->dst_buf = NULL;
	}
}

/* -----------------------------------------------------------------------
 * Job scheduling
 * ----------------------------------------------------------------------- */

static struct vb2_v4l2_buffer *ipe_queue_pop(struct ipe_queue *q)
{
	struct vb2_v4l2_buffer *buf = NULL;
	unsigned long flags;

	spin_lock_irqsave(&q->rdy_spinlock, flags);
	if (!list_empty(&q->rdy_queue)) {
		buf = list_first_entry(&q->rdy_queue,
				       struct vb2_v4l2_buffer,
				       vb2_buf.queued_entry);
		list_del(&buf->vb2_buf.queued_entry);
	}
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);
	return buf;
}

static void ipe_queue_push(struct ipe_queue *q, struct vb2_v4l2_buffer *buf)
{
	unsigned long flags;

	spin_lock_irqsave(&q->rdy_spinlock, flags);
	list_add(&buf->vb2_buf.queued_entry, &q->rdy_queue);
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);
}

static void ipe_run_job(struct ipe_ctx *ctx)
{
	struct ipe_dev *ipe = ctx->ipe;
	struct ipe_internal_bufs *b = &ctx->bufs;
	struct vb2_v4l2_buffer *src, *dst;
	struct icp_frame_request req = {};
	struct hfi_ipe_frame_process_data *pkt;
	struct ipe_dma_buf *cmdbuf;
	unsigned int slot, tidx_in, tidx_out;
	int ret;

	src = ipe_queue_pop(&ctx->queues[IPE_QUEUE_FRAME_IN]);
	dst = ipe_queue_pop(&ctx->queues[IPE_QUEUE_DISP_OUT]);

	if (!src || !dst) {
		if (src)
			ipe_queue_push(&ctx->queues[IPE_QUEUE_FRAME_IN], src);
		if (dst)
			ipe_queue_push(&ctx->queues[IPE_QUEUE_DISP_OUT], dst);
		return;
	}

	ctx->src_buf = src;
	ctx->dst_buf = dst;

	/*
	 * Pick the command buffer slot for this frame (double-buffered).
	 * The previous slot is safe to reuse because the firmware ACK for
	 * frame N-2 has already been received before we get here (the
	 * scheduler only queues one job at a time via ipe_try_schedule).
	 */
	slot = ctx->slot_idx % IPE_CMD_BUF_POOL_SIZE;
	ctx->slot_idx++;
	cmdbuf = &b->cmdbuf[slot];

	/*
	 * Temporal reference: the output of the previous frame is the
	 * input reference for this frame.  Roles alternate each frame.
	 */
	tidx_in  = ctx->temporal_idx & 1;
	tidx_out = tidx_in ^ 1;
	ctx->temporal_idx++;

	/*
	 * Build the IpeFrameProcessData packet at the start of the cmdbuf.
	 * The IQ settings and CDM buffer follow immediately after.
	 */
	pkt = cmdbuf->vaddr;
	memset(pkt, 0, sizeof(*pkt));

	/* Input image */
	pkt->input.buf_iova_lo = lower_32_bits(
		vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0));
	pkt->input.buf_iova_hi = upper_32_bits(
		vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0));
	pkt->input.buf_size    = vb2_plane_size(&src->vb2_buf, 0);

	/* Output image (port 0) */
	pkt->output[0].buf_iova_lo = lower_32_bits(
		vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	pkt->output[0].buf_iova_hi = upper_32_bits(
		vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0));
	pkt->output[0].buf_size    = vb2_plane_size(&dst->vb2_buf, 0);

	/* Temporal reference buffers */
	pkt->temporal_ref[0].buf_iova_lo =
		lower_32_bits(b->temporal[tidx_in].dma_addr);
	pkt->temporal_ref[0].buf_iova_hi =
		upper_32_bits(b->temporal[tidx_in].dma_addr);
	pkt->temporal_ref[0].buf_size = b->temporal[tidx_in].size;

	pkt->temporal_ref[1].buf_iova_lo =
		lower_32_bits(b->temporal[tidx_out].dma_addr);
	pkt->temporal_ref[1].buf_iova_hi =
		upper_32_bits(b->temporal[tidx_out].dma_addr);
	pkt->temporal_ref[1].buf_size = b->temporal[tidx_out].size;

	/* Scratch buffer (use same slot as cmdbuf for simplicity) */
	pkt->scratch.buf_iova_lo =
		lower_32_bits(b->scratch[slot].dma_addr);
	pkt->scratch.buf_iova_hi =
		upper_32_bits(b->scratch[slot].dma_addr);
	pkt->scratch.buf_size = b->scratch[slot].size;

	/* IQ settings buffer (immediately after the packet struct) */
	{
		dma_addr_t iq_iova = cmdbuf->dma_addr +
				     sizeof(struct hfi_ipe_frame_process_data);
		pkt->iq_settings_iova_lo = lower_32_bits(iq_iova);
		pkt->iq_settings_iova_hi = upper_32_bits(iq_iova);
		pkt->iq_settings_size    = IPE_IQ_SETTINGS_SIZE;
	}

	/* CDM buffer (after IQ settings) */
	{
		dma_addr_t cdm_iova = cmdbuf->dma_addr +
				      sizeof(struct hfi_ipe_frame_process_data) +
				      IPE_IQ_SETTINGS_SIZE;
		pkt->cdm_buf_iova_lo  = lower_32_bits(cdm_iova);
		pkt->cdm_buf_iova_hi  = upper_32_bits(cdm_iova);
		pkt->cdm_buf_size     = IPE_CDM_BUF_SIZE;
		pkt->num_cdm_programs = 0; /* firmware uses IQ settings only */
	}

	/* Frame dimensions */
	pkt->input_width   = ctx->fmt_in.width;
	pkt->input_height  = ctx->fmt_in.height;
	pkt->output_width  = ctx->fmt_out.width;
	pkt->output_height = ctx->fmt_out.height;
	pkt->frame_flags   = BIT(0); /* temporal ref valid */

	/* Submit to firmware */
	req.input_iova    = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	req.input_size    = vb2_plane_size(&src->vb2_buf, 0);
	req.output_iova   = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	req.output_size   = vb2_plane_size(&dst->vb2_buf, 0);
	req.cmdbufs_iova  = cmdbuf->dma_addr;
	req.cmdbufs_size  = sizeof(struct hfi_ipe_frame_process_data);
	req.request_id    = ++ctx->request_id;

	dev_dbg(ipe->dev,
		"IPE: submit frame req=%llu slot=%u tidx=%u/%u src=0x%llx dst=0x%llx cmdbuf=0x%llx\n",
		(unsigned long long)req.request_id, slot, tidx_in, tidx_out,
		(unsigned long long)req.input_iova,
		(unsigned long long)req.output_iova,
		(unsigned long long)req.cmdbufs_iova);
	ret = icp_ctx_submit_frame(ctx->icp_ctx, &req);
	if (ret) {
		dev_err(ipe->dev, "frame submit failed: %d\n", ret);
		vb2_buffer_done(&src->vb2_buf, VB2_BUF_STATE_ERROR);
		vb2_buffer_done(&dst->vb2_buf, VB2_BUF_STATE_ERROR);
		ctx->src_buf = NULL;
		ctx->dst_buf = NULL;
	}
}

static void ipe_run_work(struct work_struct *work)
{
	struct ipe_dev *ipe = container_of(work, struct ipe_dev, run_work);
	struct ipe_ctx *ctx;

	spin_lock_irq(&ipe->sched_lock);
	if (list_empty(&ipe->ctx_list)) {
		spin_unlock_irq(&ipe->sched_lock);
		return;
	}
	ctx = list_first_entry(&ipe->ctx_list, struct ipe_ctx, list);
	spin_unlock_irq(&ipe->sched_lock);

	ipe_run_job(ctx);
}

static void ipe_try_schedule(struct ipe_ctx *ctx)
{
	struct ipe_dev *ipe = ctx->ipe;

	if (!list_empty(&ctx->queues[IPE_QUEUE_FRAME_IN].rdy_queue) &&
	    !list_empty(&ctx->queues[IPE_QUEUE_DISP_OUT].rdy_queue))
		queue_work(system_wq, &ipe->run_work);
}

/* -----------------------------------------------------------------------
 * vb2 operations
 * ----------------------------------------------------------------------- */

static int ipe_vb2_queue_setup(struct vb2_queue *vq,
			       unsigned int *num_buffers,
			       unsigned int *num_planes,
			       unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct ipe_ctx *ctx = vb2_get_drv_priv(vq);
	bool is_output = V4L2_TYPE_IS_OUTPUT(vq->type);
	const struct ipe_fmt_info *fi = is_output ? &ctx->fmt_in : &ctx->fmt_out;

	*num_planes = fi->fmt->num_planes;
	sizes[0]    = fi->sizeimage;
	return 0;
}

static void ipe_vb2_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct ipe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	bool is_output = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type);
	struct ipe_queue *q = is_output ? &ctx->queues[IPE_QUEUE_FRAME_IN]
					: &ctx->queues[IPE_QUEUE_DISP_OUT];
	unsigned long flags;

	spin_lock_irqsave(&q->rdy_spinlock, flags);
	list_add_tail(&vbuf->vb2_buf.queued_entry, &q->rdy_queue);
	spin_unlock_irqrestore(&q->rdy_spinlock, flags);

	ipe_try_schedule(ctx);
}

static const struct vb2_ops ipe_vb2_ops = {
	.queue_setup = ipe_vb2_queue_setup,
	.buf_queue   = ipe_vb2_buf_queue,
};

static int ipe_init_vq(struct ipe_ctx *ctx, unsigned int idx)
{
	struct ipe_queue *q = &ctx->queues[idx];
	bool is_output = (idx == IPE_QUEUE_FRAME_IN || idx == IPE_QUEUE_PARAMS);

	INIT_LIST_HEAD(&q->rdy_queue);
	spin_lock_init(&q->rdy_spinlock);

	q->vq.type = is_output ? V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE
			       : V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	q->vq.io_modes   = VB2_MMAP | VB2_DMABUF;
	q->vq.ops        = &ipe_vb2_ops;
	q->vq.mem_ops    = &vb2_dma_contig_memops;
	q->vq.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->vq.lock       = &ctx->vbq_lock;
	q->vq.dev        = ctx->ipe->dev;
	q->vq.drv_priv   = ctx;

	return vb2_queue_init(&q->vq);
}

/* -----------------------------------------------------------------------
 * Context lifecycle
 * ----------------------------------------------------------------------- */


/* -----------------------------------------------------------------------
 * Internal buffer allocation / free
 * ----------------------------------------------------------------------- */

static int ipe_alloc_dma_buf(struct device *dev, struct ipe_dma_buf *b,
			     size_t size)
{
	b->vaddr = dma_alloc_coherent(dev, size, &b->dma_addr, GFP_KERNEL);
	if (!b->vaddr)
		return -ENOMEM;
	b->size = size;
	return 0;
}

static void ipe_free_dma_buf(struct device *dev, struct ipe_dma_buf *b)
{
	if (b->vaddr) {
		dma_free_coherent(dev, b->size, b->vaddr, b->dma_addr);
		b->vaddr = NULL;
	}
}

static int ipe_alloc_internal_bufs(struct ipe_ctx *ctx)
{
	struct device *dev = ctx->ipe->dev;
	struct ipe_internal_bufs *b = &ctx->bufs;
	int i, ret;

	for (i = 0; i < 2; i++) {
		ret = ipe_alloc_dma_buf(dev, &b->temporal[i],
					IPE_TEMPORAL_BUF_SIZE);
		if (ret)
			goto err;
	}

	for (i = 0; i < 2; i++) {
		ret = ipe_alloc_dma_buf(dev, &b->scratch[i],
					IPE_SCRATCH_BUF_SIZE);
		if (ret)
			goto err;
	}

	for (i = 0; i < IPE_CMD_BUF_POOL_SIZE; i++) {
		/* Each cmdbuf slot holds hfi_ipe_frame_process_data +
		 * IQ settings + CDM buffer, all contiguous. */
		ret = ipe_alloc_dma_buf(dev, &b->cmdbuf[i],
					sizeof(struct hfi_ipe_frame_process_data) +
					IPE_IQ_SETTINGS_SIZE +
					IPE_CDM_BUF_SIZE);
		if (ret)
			goto err;
	}

	return 0;
err:
	/* Free whatever was allocated */
	for (i = 0; i < 2; i++) {
		ipe_free_dma_buf(dev, &b->temporal[i]);
		ipe_free_dma_buf(dev, &b->scratch[i]);
	}
	for (i = 0; i < IPE_CMD_BUF_POOL_SIZE; i++)
		ipe_free_dma_buf(dev, &b->cmdbuf[i]);
	return ret;
}

static void ipe_free_internal_bufs(struct ipe_ctx *ctx)
{
	struct device *dev = ctx->ipe->dev;
	struct ipe_internal_bufs *b = &ctx->bufs;
	int i;

	for (i = 0; i < 2; i++) {
		ipe_free_dma_buf(dev, &b->temporal[i]);
		ipe_free_dma_buf(dev, &b->scratch[i]);
	}
	for (i = 0; i < IPE_CMD_BUF_POOL_SIZE; i++)
		ipe_free_dma_buf(dev, &b->cmdbuf[i]);
}

static struct ipe_ctx *ipe_ctx_create(struct ipe_dev *ipe)
{
	struct ipe_ctx *ctx;
	int i, ret;

	ctx = kvzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return ERR_PTR(-ENOMEM);

	ctx->ipe = ipe;
	mutex_init(&ctx->vbq_lock);

	ctx->fmt_in.fmt		 = &ipe_input_fmts[0];
	ctx->fmt_in.width	 = IPE_MIN_W;
	ctx->fmt_in.height	 = IPE_MIN_H;
	ctx->fmt_in.bytesperline = IPE_MIN_W;
	ctx->fmt_in.sizeimage	 = IPE_MIN_W * IPE_MIN_H * 3 / 2;
	ctx->fmt_in.colorspace	 = V4L2_COLORSPACE_RAW;
	ctx->fmt_in.timeperframe.numerator   = 1;
	ctx->fmt_in.timeperframe.denominator = DEFAULT_FRAMERATE;

	ctx->fmt_out.fmt	  = &ipe_output_fmts[0];
	ctx->fmt_out.width	  = IPE_MIN_W;
	ctx->fmt_out.height	  = IPE_MIN_H;
	ctx->fmt_out.bytesperline = IPE_MIN_W;
	ctx->fmt_out.sizeimage	  = IPE_MIN_W * IPE_MIN_H * 3 / 2;
	ctx->fmt_out.colorspace	  = V4L2_COLORSPACE_SRGB;

	for (i = 0; i < IPE_QUEUE_COUNT; i++) {
		ret = ipe_init_vq(ctx, i);
		if (ret) {
			while (i--)
				vb2_queue_release(&ctx->queues[i].vq);
			kvfree(ctx);
			return ERR_PTR(ret);
		}
	}

	/* Create ICP firmware session */
	ctx->icp_ctx = icp_ctx_create(ipe->hfi, HFI_DEV_TYPE_IPE,
				      ipe_frame_done, ctx);
	if (IS_ERR(ctx->icp_ctx)) {
		ret = PTR_ERR(ctx->icp_ctx);
		for (i = 0; i < IPE_QUEUE_COUNT; i++)
			vb2_queue_release(&ctx->queues[i].vq);
		kvfree(ctx);
		return ERR_PTR(ret);
	}

	dev_dbg(ipe->dev,
		"IPE: allocating internal bufs: temporal=2x%zuKB scratch=2x%zuKB cmdbuf=%dx%zuKB\n",
		(size_t)(IPE_TEMPORAL_BUF_SIZE / 1024),
		(size_t)(IPE_SCRATCH_BUF_SIZE / 1024),
		IPE_CMD_BUF_POOL_SIZE,
		(size_t)((sizeof(struct hfi_ipe_frame_process_data) +
			  IPE_IQ_SETTINGS_SIZE + IPE_CDM_BUF_SIZE) / 1024));
	ret = ipe_alloc_internal_bufs(ctx);
	if (ret) {
		icp_ctx_destroy(ctx->icp_ctx);
		for (i = 0; i < IPE_QUEUE_COUNT; i++)
			vb2_queue_release(&ctx->queues[i].vq);
		kvfree(ctx);
		return ERR_PTR(ret);
	}

	INIT_LIST_HEAD(&ctx->list);
	list_add(&ctx->list, &ipe->ctx_list);
	ipe->shared_ctx = ctx;

	return ctx;
}

static void ipe_ctx_destroy(struct ipe_ctx *ctx)
{
	int i;

	if (ctx->icp_ctx) {
		icp_ctx_destroy(ctx->icp_ctx);
		ctx->icp_ctx = NULL;
	}

	ipe_free_internal_bufs(ctx);

	for (i = 0; i < IPE_QUEUE_COUNT; i++)
		vb2_queue_release(&ctx->queues[i].vq);

	mutex_destroy(&ctx->vbq_lock);
	kvfree(ctx);
}

/* -----------------------------------------------------------------------
 * V4L2 file operations
 * ----------------------------------------------------------------------- */

static struct ipe_ctx *ipe_ctx_from_file(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct ipe_dev *ipe = container_of(vdev->v4l2_dev, struct ipe_dev, v4l2_dev);

	return ipe->shared_ctx;
}

static int ipe_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct ipe_dev *ipe = container_of(vdev->v4l2_dev, struct ipe_dev, v4l2_dev);
	struct ipe_ctx *ctx;
	struct v4l2_fh *fh;
	int ret = 0;

	fh = kzalloc(sizeof(*fh), GFP_KERNEL);
	if (!fh)
		return -ENOMEM;

	if (mutex_lock_interruptible(&ipe->mutex)) {
		kfree(fh);
		return -ERESTARTSYS;
	}

	if (!ipe->shared_ctx) {
		ctx = ipe_ctx_create(ipe);
		if (IS_ERR(ctx)) {
			ret = PTR_ERR(ctx);
			goto unlock;
		}
	}

	v4l2_fh_init(fh, vdev);
	v4l2_fh_add(fh, file);
	ipe->open_count++;
	dev_dbg(ipe->dev, "IPE: opened (count=%d)\n", ipe->open_count);

unlock:
	if (ret)
		kfree(fh);
	mutex_unlock(&ipe->mutex);
	return ret;
}

static int ipe_release(struct file *file)
{
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	struct ipe_dev *ipe = ctx->ipe;

	v4l2_fh_del(fh, file);
	v4l2_fh_exit(fh);
	kfree(fh);

	scoped_guard(mutex, &ipe->mutex) {
		if (--ipe->open_count != 0)
			return 0;
		ipe->shared_ctx = NULL;
		list_del(&ctx->list);
	}

	dev_dbg(ipe->dev, "IPE: closed\n");
	ipe_ctx_destroy(ctx);
	return 0;
}

static __poll_t ipe_poll(struct file *file, poll_table *wait)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	struct v4l2_fh *fh = file_to_v4l2_fh(file);
	struct vb2_queue *vq = &ctx->queues[IPE_QUEUE_DISP_OUT].vq;
	unsigned long flags;
	__poll_t rc = 0;

	poll_wait(file, &vq->done_wq, wait);
	poll_wait(file, &fh->wait, wait);

	spin_lock_irqsave(&vq->done_lock, flags);
	if (!list_empty(&vq->done_list))
		rc |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&vq->done_lock, flags);

	if (v4l2_event_pending(fh))
		rc |= EPOLLPRI;

	return rc;
}

static int ipe_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);

	return vb2_mmap(&ctx->queues[IPE_QUEUE_DISP_OUT].vq, vma);
}

static const struct v4l2_file_operations ipe_fops = {
	.owner		= THIS_MODULE,
	.open		= ipe_open,
	.release	= ipe_release,
	.poll		= ipe_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= ipe_mmap,
};

/* -----------------------------------------------------------------------
 * V4L2 ioctl operations
 * ----------------------------------------------------------------------- */

static int ipe_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, IPE_NAME, sizeof(cap->driver));
	strscpy(cap->card,   "Qualcomm IPE", sizeof(cap->card));
	return 0;
}

static int ipe_enum_fmt_vid_out(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(ipe_input_fmts))
		return -EINVAL;
	f->pixelformat = ipe_input_fmts[f->index].fourcc;
	return 0;
}

static int ipe_enum_fmt_vid_cap(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(ipe_output_fmts))
		return -EINVAL;
	f->pixelformat = ipe_output_fmts[f->index].fourcc;
	return 0;
}

static int ipe_g_fmt_vid_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);

	ipe_fill_pix_format(&f->fmt.pix_mp, &ctx->fmt_in);
	return 0;
}

static int ipe_g_fmt_vid_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);

	ipe_fill_pix_format(&f->fmt.pix_mp, &ctx->fmt_out);
	return 0;
}

static int ipe_try_fmt_vid_out(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct ipe_fmt *fmt;

	fmt = ipe_find_fmt(ipe_input_fmts, ARRAY_SIZE(ipe_input_fmts),
			   pix->pixelformat);
	if (!fmt)
		fmt = &ipe_input_fmts[0];

	v4l_bound_align_image(&pix->width,  IPE_MIN_W, IPE_MAX_W, fmt->align,
			      &pix->height, IPE_MIN_H, IPE_MAX_H, 0, 0);
	pix->pixelformat = fmt->fourcc;
	pix->num_planes  = fmt->num_planes;
	pix->plane_fmt[0].bytesperline = pix->width * fmt->depth / 8;
	pix->plane_fmt[0].sizeimage    = pix->plane_fmt[0].bytesperline * pix->height;
	return 0;
}

static int ipe_try_fmt_vid_cap(struct file *file, void *priv,
			       struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct ipe_fmt *fmt;

	fmt = ipe_find_fmt(ipe_output_fmts, ARRAY_SIZE(ipe_output_fmts),
			   pix->pixelformat);
	if (!fmt)
		fmt = &ipe_output_fmts[0];

	v4l_bound_align_image(&pix->width,  IPE_MIN_W, IPE_MAX_W, fmt->align,
			      &pix->height, IPE_MIN_H, IPE_MAX_H, 0, 0);
	pix->pixelformat = fmt->fourcc;
	pix->num_planes  = fmt->num_planes;
	pix->plane_fmt[0].bytesperline = pix->width * fmt->depth / 8;
	pix->plane_fmt[0].sizeimage    = pix->plane_fmt[0].bytesperline * pix->height;
	return 0;
}

static int ipe_s_fmt_vid_out(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct ipe_fmt *fmt;
	int ret;

	ret = ipe_try_fmt_vid_out(file, priv, f);
	if (ret)
		return ret;

	fmt = ipe_find_fmt(ipe_input_fmts, ARRAY_SIZE(ipe_input_fmts),
			   pix->pixelformat);

	ctx->fmt_in.fmt		 = fmt;
	ctx->fmt_in.width	 = pix->width;
	ctx->fmt_in.height	 = pix->height;
	ctx->fmt_in.bytesperline = pix->plane_fmt[0].bytesperline;
	ctx->fmt_in.sizeimage	 = pix->plane_fmt[0].sizeimage;
	ctx->fmt_in.colorspace	 = pix->colorspace;
	dev_dbg(ctx->ipe->dev, "IPE: input fmt=%p4cc %ux%u\n",
		&pix->pixelformat, pix->width, pix->height);
	return 0;
}

static int ipe_s_fmt_vid_cap(struct file *file, void *priv,
			     struct v4l2_format *f)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	const struct ipe_fmt *fmt;
	int ret;

	ret = ipe_try_fmt_vid_cap(file, priv, f);
	if (ret)
		return ret;

	fmt = ipe_find_fmt(ipe_output_fmts, ARRAY_SIZE(ipe_output_fmts),
			   pix->pixelformat);

	ctx->fmt_out.fmt	  = fmt;
	ctx->fmt_out.width	  = pix->width;
	ctx->fmt_out.height	  = pix->height;
	ctx->fmt_out.bytesperline = pix->plane_fmt[0].bytesperline;
	ctx->fmt_out.sizeimage	  = pix->plane_fmt[0].sizeimage;
	ctx->fmt_out.colorspace	  = pix->colorspace;
	dev_dbg(ctx->ipe->dev, "IPE: output fmt=%p4cc %ux%u\n",
		&pix->pixelformat, pix->width, pix->height);
	return 0;
}

static int ipe_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_CONTINUOUS;
	fsize->stepwise.min_width   = IPE_MIN_W;
	fsize->stepwise.max_width   = IPE_MAX_W;
	fsize->stepwise.step_width  = 2;
	fsize->stepwise.min_height  = IPE_MIN_H;
	fsize->stepwise.max_height  = IPE_MAX_H;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int ipe_reqbufs(struct file *file, void *priv,
		       struct v4l2_requestbuffers *rb)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(rb->type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_reqbufs(&ctx->queues[idx].vq, rb);
}

static int ipe_querybuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(buf->type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_querybuf(&ctx->queues[idx].vq, buf);
}

static int ipe_qbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	struct video_device *vdev = video_devdata(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(buf->type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_qbuf(&ctx->queues[idx].vq, vdev->v4l2_dev->mdev, buf);
}

static int ipe_dqbuf(struct file *file, void *priv, struct v4l2_buffer *buf)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(buf->type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_dqbuf(&ctx->queues[idx].vq, buf,
			 file->f_flags & O_NONBLOCK);
}

static int ipe_expbuf(struct file *file, void *priv,
		      struct v4l2_exportbuffer *eb)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(eb->type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_expbuf(&ctx->queues[idx].vq, eb);
}

static int ipe_streamon(struct file *file, void *priv, enum v4l2_buf_type type)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_streamon(&ctx->queues[idx].vq, type);
}

static int ipe_streamoff(struct file *file, void *priv, enum v4l2_buf_type type)
{
	struct ipe_ctx *ctx = ipe_ctx_from_file(file);
	unsigned int idx = V4L2_TYPE_IS_OUTPUT(type)
			   ? IPE_QUEUE_FRAME_IN : IPE_QUEUE_DISP_OUT;

	return vb2_streamoff(&ctx->queues[idx].vq, type);
}

static int ipe_subscribe_event(struct v4l2_fh *fh,
			       const struct v4l2_event_subscription *sub)
{
	return v4l2_event_subscribe(fh, sub, 0, NULL);
}

static const struct v4l2_ioctl_ops ipe_ioctl_ops = {
	.vidioc_querycap		= ipe_querycap,
	.vidioc_enum_fmt_vid_out	= ipe_enum_fmt_vid_out,
	.vidioc_g_fmt_vid_out_mplane	= ipe_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out_mplane	= ipe_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out_mplane	= ipe_s_fmt_vid_out,
	.vidioc_enum_fmt_vid_cap	= ipe_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap_mplane	= ipe_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap_mplane	= ipe_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap_mplane	= ipe_s_fmt_vid_cap,
	.vidioc_enum_framesizes		= ipe_enum_framesizes,
	.vidioc_reqbufs			= ipe_reqbufs,
	.vidioc_querybuf		= ipe_querybuf,
	.vidioc_qbuf			= ipe_qbuf,
	.vidioc_dqbuf			= ipe_dqbuf,
	.vidioc_expbuf			= ipe_expbuf,
	.vidioc_streamon		= ipe_streamon,
	.vidioc_streamoff		= ipe_streamoff,
	.vidioc_subscribe_event		= ipe_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* -----------------------------------------------------------------------
 * Subdev ops for PROC and DISP (minimal pass-through)
 * ----------------------------------------------------------------------- */

static int ipe_proc_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt def = {
		.width      = IPE_MIN_W,
		.height     = IPE_MIN_H,
		.code       = MEDIA_BUS_FMT_UYVY8_1X16,
		.field      = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	unsigned int i;

	for (i = 0; i < IPE_PROC_PADS_NUM; i++)
		*v4l2_subdev_state_get_format(state, i) = def;

	return 0;
}

static const struct v4l2_subdev_pad_ops ipe_proc_pad_ops = {
	.get_fmt       = v4l2_subdev_get_fmt,
	
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops ipe_proc_ops = {
	.pad = &ipe_proc_pad_ops,
};

static const struct v4l2_subdev_internal_ops ipe_proc_internal_ops = {
	.init_state = ipe_proc_init_state,
};

static int ipe_disp_init_state(struct v4l2_subdev *sd,
			       struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt def = {
		.width      = IPE_MIN_W,
		.height     = IPE_MIN_H,
		.code       = MEDIA_BUS_FMT_UYVY8_1X16,
		.field      = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_SRGB,
	};

	*v4l2_subdev_state_get_format(state, IPE_DISP_PAD_SINK)   = def;
	*v4l2_subdev_state_get_format(state, IPE_DISP_PAD_SOURCE) = def;
	return 0;
}

static const struct v4l2_subdev_pad_ops ipe_disp_pad_ops = {
	.get_fmt       = v4l2_subdev_get_fmt,
	
	.link_validate = v4l2_subdev_link_validate_default,
};

static const struct v4l2_subdev_ops ipe_disp_ops = {
	.pad = &ipe_disp_pad_ops,
};

static const struct v4l2_subdev_internal_ops ipe_disp_internal_ops = {
	.init_state = ipe_disp_init_state,
};

static const struct media_entity_operations ipe_subdev_entity_ops = {
	.link_validate = v4l2_subdev_link_validate,
};

/* -----------------------------------------------------------------------
 * Pipeline entity descriptors
 * ----------------------------------------------------------------------- */

static const struct camss_isp_entity_desc ipe_entity_descs[] = {
	[IPE_ENTITY_FRAME_IN] = {
		.name      = "ipe_input",
		.obj_type  = MEDIA_ENTITY_TYPE_VIDEO_DEVICE,
		.function  = MEDIA_ENT_F_IO_V4L,
		.vdev.caps = V4L2_CAP_VIDEO_OUTPUT_MPLANE | V4L2_CAP_STREAMING,
		.vdev.drvdata = (void *)(uintptr_t)IPE_QUEUE_FRAME_IN,
		.vdev.fops = &ipe_fops,
		.vdev.ioctl_ops = &ipe_ioctl_ops,
		.pads = (const struct camss_isp_pad_desc[]) {
			{ MEDIA_PAD_FL_SOURCE, IPE_ENTITY_PROC,
			  IPE_PROC_PAD_SINK_IN, 0 },
			{ }
		},
	},
	[IPE_ENTITY_DISP_OUT] = {
		.name      = "ipe_disp_output",
		.obj_type  = MEDIA_ENTITY_TYPE_VIDEO_DEVICE,
		.function  = MEDIA_ENT_F_IO_V4L,
		.vdev.caps = V4L2_CAP_VIDEO_CAPTURE_MPLANE | V4L2_CAP_STREAMING,
		.vdev.drvdata = (void *)(uintptr_t)IPE_QUEUE_DISP_OUT,
		.vdev.fops = &ipe_fops,
		.vdev.ioctl_ops = &ipe_ioctl_ops,
		.pads = (const struct camss_isp_pad_desc[]) {
			{ MEDIA_PAD_FL_SINK, IPE_ENTITY_DISP,
			  IPE_DISP_PAD_SOURCE, 0 },
			{ }
		},
	},
	[IPE_ENTITY_PARAMS] = {
		.name      = "ipe_params",
		.obj_type  = MEDIA_ENTITY_TYPE_VIDEO_DEVICE,
		.function  = MEDIA_ENT_F_IO_V4L,
		.vdev.caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING,
		.vdev.drvdata = (void *)(uintptr_t)IPE_QUEUE_PARAMS,
		.vdev.fops = &ipe_fops,
		.vdev.ioctl_ops = &ipe_ioctl_ops,
		.pads = (const struct camss_isp_pad_desc[]) {
			{ MEDIA_PAD_FL_SOURCE, IPE_ENTITY_PROC,
			  IPE_PROC_PAD_SINK_PAR, 0 },
			{ }
		},
	},
	[IPE_ENTITY_PROC] = {
		.name       = "ipe_proc",
		.obj_type   = MEDIA_ENTITY_TYPE_V4L2_SUBDEV,
		.function   = MEDIA_ENT_F_PROC_VIDEO_ISP,
		.subdev.ops = &ipe_proc_ops,
		.subdev.internal_ops = &ipe_proc_internal_ops,
		.subdev.entity_ops   = &ipe_subdev_entity_ops,
		.pads = (const struct camss_isp_pad_desc[]) {
			{ MEDIA_PAD_FL_SINK,   IPE_ENTITY_FRAME_IN, 0, 0 },
			{ MEDIA_PAD_FL_SINK,   IPE_ENTITY_PARAMS,   0, 0 },
			{ MEDIA_PAD_FL_SOURCE, IPE_ENTITY_DISP,
			  IPE_DISP_PAD_SINK, MEDIA_LNK_FL_ENABLED },
			{ }
		},
	},
	[IPE_ENTITY_DISP] = {
		.name     = "ipe_disp",
		.obj_type = MEDIA_ENTITY_TYPE_V4L2_SUBDEV,
		.function = MEDIA_ENT_F_PROC_VIDEO_SCALER,
		.subdev.ops          = &ipe_disp_ops,
		.subdev.internal_ops = &ipe_disp_internal_ops,
		.subdev.entity_ops   = &ipe_subdev_entity_ops,
		.pads = (const struct camss_isp_pad_desc[]) {
			{ MEDIA_PAD_FL_SINK,   IPE_ENTITY_PROC,
			  IPE_PROC_PAD_SOURCE, 0 },
			{ MEDIA_PAD_FL_SOURCE, IPE_ENTITY_DISP_OUT, 0, 0 },
			{ }
		},
	},
};

/* -----------------------------------------------------------------------
 * V4L2 init / cleanup
 * ----------------------------------------------------------------------- */

static int ipe_v4l2_init(struct ipe_dev *ipe)
{
	int ret;

	mutex_init(&ipe->mutex);
	INIT_LIST_HEAD(&ipe->ctx_list);
	spin_lock_init(&ipe->sched_lock);
	INIT_WORK(&ipe->run_work, ipe_run_work);

	ipe->mdev.dev = ipe->dev;
	strscpy(ipe->mdev.model, IPE_NAME, sizeof(ipe->mdev.model));
	media_device_init(&ipe->mdev);
	ipe->v4l2_dev.mdev = &ipe->mdev;

	ret = v4l2_device_register(ipe->dev, &ipe->v4l2_dev);
	if (ret)
		goto err_mdev;

	ret = media_device_register(&ipe->mdev);
	if (ret)
		goto err_v4l2;

	ipe->pipeline = camss_isp_pipeline_alloc(IPE_ENTITY_COUNT);
	if (IS_ERR(ipe->pipeline)) {
		ret = PTR_ERR(ipe->pipeline);
		goto err_media;
	}

	ret = camss_isp_pipeline_register(ipe->pipeline, &ipe->v4l2_dev,
					  ipe_entity_descs,
					  ARRAY_SIZE(ipe_entity_descs));
	if (ret) {
		camss_isp_pipeline_free(ipe->pipeline);
		ipe->pipeline = NULL;
		goto err_media;
	}

	ipe->pipeline->drv_priv = ipe;
	return 0;

err_media:
	media_device_unregister(&ipe->mdev);
err_v4l2:
	v4l2_device_unregister(&ipe->v4l2_dev);
err_mdev:
	media_device_cleanup(&ipe->mdev);
	return ret;
}

static void ipe_v4l2_cleanup(struct ipe_dev *ipe)
{
	cancel_work_sync(&ipe->run_work);

	if (ipe->pipeline) {
		camss_isp_pipeline_unregister(ipe->pipeline);
		camss_isp_pipeline_free(ipe->pipeline);
		ipe->pipeline = NULL;
	}
	media_device_unregister(&ipe->mdev);
	v4l2_device_unregister(&ipe->v4l2_dev);
	media_device_cleanup(&ipe->mdev);
}

/* -----------------------------------------------------------------------
 * Platform driver
 * ----------------------------------------------------------------------- */

static int ipe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *icp_node;
	struct platform_device *icp_pdev;
	struct ipe_dev *ipe;
	int ret;

	ipe = devm_kzalloc(dev, sizeof(*ipe), GFP_KERNEL);
	if (!ipe)
		return -ENOMEM;

	ipe->dev = dev;

	ret = dma_set_mask(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "DMA mask set failed\n");

	/* Acquire ICP handle via DT phandle */
	icp_node = of_parse_phandle(dev->of_node, "qcom,icp", 0);
	if (!icp_node)
		return dev_err_probe(dev, -ENODEV, "missing qcom,icp phandle\n");

	icp_pdev = of_find_device_by_node(icp_node);
	of_node_put(icp_node);
	if (!icp_pdev)
		return dev_err_probe(dev, -EPROBE_DEFER, "ICP device not ready\n");

	ipe->hfi = icp_hfi_get(&icp_pdev->dev);
	put_device(&icp_pdev->dev);
	if (IS_ERR(ipe->hfi))
		return dev_err_probe(dev, PTR_ERR(ipe->hfi), "icp_hfi_get failed\n");

	if (!ipe->hfi->ready) {
		icp_hfi_put(ipe->hfi);
		return dev_err_probe(dev, -EPROBE_DEFER, "ICP not ready yet\n");
	}

	pm_runtime_enable(dev);

	ret = ipe_v4l2_init(ipe);
	if (ret)
		goto err_pm;

	platform_set_drvdata(pdev, ipe);
	dev_info(dev, "IPE ready\n");
	return 0;

err_pm:
	pm_runtime_disable(dev);
	icp_hfi_put(ipe->hfi);
	return ret;
}

static void ipe_remove(struct platform_device *pdev)
{
	struct ipe_dev *ipe = platform_get_drvdata(pdev);

	ipe_v4l2_cleanup(ipe);
	pm_runtime_disable(ipe->dev);
	icp_hfi_put(ipe->hfi);
}

static const struct of_device_id ipe_of_match[] = {
	{ .compatible = "qcom,monaco-camss-ipe" },
	{ }
};
MODULE_DEVICE_TABLE(of, ipe_of_match);

static struct platform_driver ipe_driver = {
	.probe  = ipe_probe,
	.remove = ipe_remove,
	.driver = {
		.name           = IPE_NAME,
		.of_match_table = ipe_of_match,
	},
};

module_platform_driver(ipe_driver);

MODULE_DESCRIPTION("Qualcomm CAMSS IPE driver");
MODULE_AUTHOR("Loic Poulain <loic.poulain@oss.qualcomm.com>");
MODULE_LICENSE("GPL");
