// SPDX-License-Identifier: GPL-2.0
/*
 * Broadcom BCM2835 ISP driver - extensible parameters node
 *
 * Copyright (c) 2026 Raspberry Pi Ltd.
 * Copyright (c) 2026 Ideas On Board Oy
 *
 * Author: Jai Luthra <jai.luthra@ideasonboard.com>
 */

#include <linux/dma-buf.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/raspberrypi/mmal-parameters.h>
#include <linux/raspberrypi/vc_sm_knl.h>

#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-contig.h>

#include <uapi/linux/media/broadcom/bcm2835-isp.h>

#include "bcm2835-isp-common.h"

MODULE_IMPORT_NS("DMA_BUF");

#define BCM2835_ISP_PARAMS_NAME "bcm2835-isp-params"

#define BCM2835_ISP_PARAMS_BUF_SIZE \
	v4l2_isp_buffer_size(BCM2835_ISP_PARAMS_MAX_SIZE)

struct bcm2835_isp_params_context {
	struct video_device_context vdev_context;

	struct vchiq_mmal_instance *mmal_instance;
	struct vchiq_mmal_component *component;
	struct vchiq_mmal_port *port;

	struct bcm2835_isp_params *params;

	/* Lens shading state */
	struct dma_buf *last_ls_dmabuf;
};

static const struct bcm2835_isp_media_context *
bcm2835_isp_media_context_from_dev(struct bcm2835_isp_params_context *context)
{
	return bcm2835_isp_media_context(context->vdev_context.base.mdev_context);
}

static struct bcm2835_isp_params *
bcm2835_isp_params_from_vdev(struct video_device *vdev)
{
	return container_of_const(vdev, struct bcm2835_isp_params, vdev);
}

/*
 * Catch unintended changes to params buffer layout, which is uAPI.
 * Update this when adding new blocks.
 */
static_assert(BCM2835_ISP_PARAMS_MAX_SIZE == 480);

/**
 * union bcm2835_isp_params_block - Generalisation of a parameter block
 *
 * @header:	Block header pointer for type checking
 * @black_level: Black level configuration block
 * @geq:	Green equalisation configuration block
 * @gamma:	Gamma curve configuration block
 * @denoise:	Denoise configuration block
 * @sharpen:	Sharpen configuration block
 * @dpc:	Defective pixel correction configuration block
 * @cdn:	Colour denoise configuration block
 * @ccm:	Colour correction matrix configuration block
 * @ls:		Lens shading configuration block
 * @awb_gains:	AWB gains configuration block
 * @digital_gain: Digital gain configuration block
 * @data:	Raw pointer for block iteration
 */
union bcm2835_isp_params_block {
	const struct v4l2_isp_params_block_header *header;
	const struct bcm2835_isp_params_black_level *black_level;
	const struct bcm2835_isp_params_geq *geq;
	const struct bcm2835_isp_params_gamma *gamma;
	const struct bcm2835_isp_params_denoise *denoise;
	const struct bcm2835_isp_params_sharpen *sharpen;
	const struct bcm2835_isp_params_dpc *dpc;
	const struct bcm2835_isp_params_cdn *cdn;
	const struct bcm2835_isp_params_cc_matrix *ccm;
	const struct bcm2835_isp_params_lens_shading *ls;
	const struct bcm2835_isp_params_awb_gains *awb_gains;
	const struct bcm2835_isp_params_digital_gain *digital_gain;
	const __u8 *data;
};

typedef void (*bcm2835_isp_params_handler)(struct mmal_parameter_isp_parameters *mmal_param,
					   struct bcm2835_isp_params_context *context,
					   union bcm2835_isp_params_block block);

struct bcm2835_isp_params_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	void *config;
};

#define to_bcm2835_isp_params_buf(vbuf) \
	container_of(vbuf, struct bcm2835_isp_params_buffer, vb)

static int isp_set_param(struct bcm2835_isp_params_context *context,
			 u32 parameter, void *value, u32 value_size)
{
	const struct bcm2835_isp_media_context *mdev_context =
		bcm2835_isp_media_context_from_dev(context);

	return vchiq_mmal_port_parameter_set(mdev_context->mmal_instance,
					     context->port,
					     parameter, value, value_size);
}

static int map_ls_table(struct bcm2835_isp_params_context *context,
			struct dma_buf *dmabuf, u32 *mem_handle_table)
{
	void *vcsm_handle;
	int ret;

	if (IS_ERR_OR_NULL(dmabuf))
		return -EINVAL;

	ret = vc_sm_cma_import_dmabuf(dmabuf, &vcsm_handle);
	if (ret)
		return ret;

	*mem_handle_table = vc_sm_cma_get_vc_handle(vcsm_handle);

	vc_sm_cma_free(vcsm_handle);

	context->last_ls_dmabuf = dmabuf;

	return 0;
}

/* Block handlers */

#define BCM2835_ISP_PARAMS_HANDLER(_name, _param_field, _mmal_substruct)	\
static void bcm2835_isp_params_##_name(struct mmal_parameter_isp_parameters *mmal_param, \
				       struct bcm2835_isp_params_context *context,	\
				       union bcm2835_isp_params_block block)	\
{										\
	memcpy(&mmal_param->_mmal_substruct.payload,				\
		      (void *)&block._param_field->_param_field,		\
		      sizeof(block._param_field->_param_field));		\
	mmal_param->_mmal_substruct.update = 1;					\
}

BCM2835_ISP_PARAMS_HANDLER(black_level, black_level, black_level)
BCM2835_ISP_PARAMS_HANDLER(geq, geq, green_eq)
BCM2835_ISP_PARAMS_HANDLER(gamma, gamma, gamma)
BCM2835_ISP_PARAMS_HANDLER(denoise, denoise, denoise)
BCM2835_ISP_PARAMS_HANDLER(sharpen, sharpen, sharpen)
BCM2835_ISP_PARAMS_HANDLER(dpc, dpc, dpc)
BCM2835_ISP_PARAMS_HANDLER(cdn, cdn, colour_denoise)
BCM2835_ISP_PARAMS_HANDLER(cc_matrix, ccm, ccm)
BCM2835_ISP_PARAMS_HANDLER(awb_gains, awb_gains, awb_gains)
BCM2835_ISP_PARAMS_HANDLER(digital_gain, digital_gain, digital_gain)

static void bcm2835_isp_params_lens_shading(struct mmal_parameter_isp_parameters *mmal_param,
					    struct bcm2835_isp_params_context  *context,
					    union bcm2835_isp_params_block block)
{
	struct dma_buf *dmabuf = dma_buf_get(block.ls->ls.dmabuf);
	u32 prev_handle;
	int ret = 0;

	/*
	 * struct bcm2835_isp_lens_shading layout matches with what MMAL
	 * expects, so we can do a simple memcpy here. The descriptor for
	 * the table needs special handling though.
	 */
	prev_handle = mmal_param->lens_shading.mem_handle_table;
	memcpy(&mmal_param->lens_shading.enabled, &block.ls->ls,
	       sizeof(block.ls->ls));

	/*
	 * Map the DMABUF from userspace to a VCSM CMA handle that the firmware
	 * can import, reusing the old handle if DMABUF was unchanged.
	 */
	if (dmabuf != context->last_ls_dmabuf)
		ret = map_ls_table(context, dmabuf,
				   &mmal_param->lens_shading.mem_handle_table);
	else
		mmal_param->lens_shading.mem_handle_table = prev_handle;

	if (!ret && mmal_param->lens_shading.mem_handle_table)
		mmal_param->lens_shading.update = 1;

	dma_buf_put(dmabuf);
}

static const bcm2835_isp_params_handler bcm2835_isp_params_handlers[] = {
	[BCM2835_ISP_PARAM_BLOCK_BLACK_LEVEL] = bcm2835_isp_params_black_level,
	[BCM2835_ISP_PARAM_BLOCK_GEQ] = bcm2835_isp_params_geq,
	[BCM2835_ISP_PARAM_BLOCK_GAMMA] = bcm2835_isp_params_gamma,
	[BCM2835_ISP_PARAM_BLOCK_DENOISE] = bcm2835_isp_params_denoise,
	[BCM2835_ISP_PARAM_BLOCK_SHARPEN] = bcm2835_isp_params_sharpen,
	[BCM2835_ISP_PARAM_BLOCK_DPC] = bcm2835_isp_params_dpc,
	[BCM2835_ISP_PARAM_BLOCK_CDN] = bcm2835_isp_params_cdn,
	[BCM2835_ISP_PARAM_BLOCK_CC_MATRIX] = bcm2835_isp_params_cc_matrix,
	[BCM2835_ISP_PARAM_BLOCK_LENS_SHADING] = bcm2835_isp_params_lens_shading,
	[BCM2835_ISP_PARAM_BLOCK_AWB_GAINS] = bcm2835_isp_params_awb_gains,
	[BCM2835_ISP_PARAM_BLOCK_DIGITAL_GAIN] = bcm2835_isp_params_digital_gain,
};

static const struct v4l2_isp_params_block_type_info
bcm2835_isp_params_block_types_info[] = {
	[BCM2835_ISP_PARAM_BLOCK_BLACK_LEVEL] = {
		.size = sizeof(struct bcm2835_isp_params_black_level),
	},
	[BCM2835_ISP_PARAM_BLOCK_GEQ] = {
		.size = sizeof(struct bcm2835_isp_params_geq),
	},
	[BCM2835_ISP_PARAM_BLOCK_GAMMA] = {
		.size = sizeof(struct bcm2835_isp_params_gamma),
	},
	[BCM2835_ISP_PARAM_BLOCK_DENOISE] = {
		.size = sizeof(struct bcm2835_isp_params_denoise),
	},
	[BCM2835_ISP_PARAM_BLOCK_SHARPEN] = {
		.size = sizeof(struct bcm2835_isp_params_sharpen),
	},
	[BCM2835_ISP_PARAM_BLOCK_DPC] = {
		.size = sizeof(struct bcm2835_isp_params_dpc),
	},
	[BCM2835_ISP_PARAM_BLOCK_CDN] = {
		.size = sizeof(struct bcm2835_isp_params_cdn),
	},
	[BCM2835_ISP_PARAM_BLOCK_CC_MATRIX] = {
		.size = sizeof(struct bcm2835_isp_params_cc_matrix),
	},
	[BCM2835_ISP_PARAM_BLOCK_LENS_SHADING] = {
		.size = sizeof(struct bcm2835_isp_params_lens_shading),
	},
	[BCM2835_ISP_PARAM_BLOCK_AWB_GAINS] = {
		.size = sizeof(struct bcm2835_isp_params_awb_gains),
	},
	[BCM2835_ISP_PARAM_BLOCK_DIGITAL_GAIN] = {
		.size = sizeof(struct bcm2835_isp_params_digital_gain),
	},
};

static_assert(ARRAY_SIZE(bcm2835_isp_params_handlers) ==
	      ARRAY_SIZE(bcm2835_isp_params_block_types_info));

static void bcm2835_isp_params_apply(struct bcm2835_isp_params_context *context,
				     struct bcm2835_isp_params_buffer *buf)
{
	struct bcm2835_isp_params *params = context->params;
	const struct v4l2_isp_buffer *config = buf->config;
	size_t block_offset = 0;
	size_t max_offset = config->data_size;
	struct mmal_parameter_isp_parameters mmal_param = { 0 };
	int ret;

	while (block_offset < max_offset) {
		union bcm2835_isp_params_block block;
		bcm2835_isp_params_handler handler;

		block.data = &config->data[block_offset];
		handler = bcm2835_isp_params_handlers[block.header->type];
		handler(&mmal_param, context, block);

		block_offset += block.header->size;
	}

	ret = isp_set_param(context, MMAL_PARAMETER_ISP_SETTINGS, &mmal_param,
			    sizeof(mmal_param));

	if (ret) {
		dev_err(params->dev,
			"%s: MMAL_PARAMETER_ISP_SETTINGS failed with err %d\n",
			__func__, ret);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		return;
	}

	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
}

/* vb2 operations */

static int bcm2835_isp_params_queue_setup(struct vb2_queue *q,
					  unsigned int *num_buffers,
					  unsigned int *num_planes,
					  unsigned int sizes[],
					  struct device *alloc_devs[])
{
	if (*num_planes && *num_planes > 1)
		return -EINVAL;

	if (sizes[0] && sizes[0] < BCM2835_ISP_PARAMS_BUF_SIZE)
		return -EINVAL;

	*num_planes = 1;

	if (!sizes[0])
		sizes[0] = BCM2835_ISP_PARAMS_BUF_SIZE;

	return 0;
}

static int bcm2835_isp_params_buf_init(struct vb2_buffer *vb)
{
	struct bcm2835_isp_params_buffer *buf =
		to_bcm2835_isp_params_buf(to_vb2_v4l2_buffer(vb));

	buf->config = kvmalloc(BCM2835_ISP_PARAMS_BUF_SIZE, GFP_KERNEL);
	if (!buf->config)
		return -ENOMEM;

	return 0;
}

static void bcm2835_isp_params_buf_cleanup(struct vb2_buffer *vb)
{
	struct bcm2835_isp_params_buffer *buf =
		to_bcm2835_isp_params_buf(to_vb2_v4l2_buffer(vb));

	kvfree(buf->config);
	buf->config = NULL;
}

static int bcm2835_isp_params_buf_prepare(struct vb2_buffer *vb)
{
	struct bcm2835_isp_params_context *context = vb2_get_drv_priv(vb->vb2_queue);
	struct bcm2835_isp_params *params = context->params;
	struct bcm2835_isp_params_buffer *buf =
		to_bcm2835_isp_params_buf(to_vb2_v4l2_buffer(vb));
	const struct v4l2_isp_buffer *config;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(params->dev, vb,
						   BCM2835_ISP_PARAMS_BUF_SIZE);
	if (ret)
		return ret;

	config = vb2_plane_vaddr(vb, 0);
	if (config->version != BCM2835_ISP_PARAM_BUFFER_V1)
		return -EINVAL;

	/* Copy into scratch buffer */
	memcpy(buf->config, config, BCM2835_ISP_PARAMS_BUF_SIZE);

	return v4l2_isp_params_validate_buffer(params->dev, vb, buf->config,
					       bcm2835_isp_params_block_types_info,
					       ARRAY_SIZE(bcm2835_isp_params_block_types_info));
}

static void bcm2835_isp_params_buf_queue(struct vb2_buffer *vb)
{
	struct bcm2835_isp_params_context *context = vb2_get_drv_priv(vb->vb2_queue);
	struct bcm2835_isp_params_buffer *buf =
		to_bcm2835_isp_params_buf(to_vb2_v4l2_buffer(vb));

	/*
	 * Apply params immediately - the firmware will apply them on the
	 * next frame boundary.
	 */
	bcm2835_isp_params_apply(context, buf);
}

static const struct vb2_ops bcm2835_isp_params_vb2_ops = {
	.queue_setup = bcm2835_isp_params_queue_setup,
	.buf_init = bcm2835_isp_params_buf_init,
	.buf_cleanup = bcm2835_isp_params_buf_cleanup,
	.buf_prepare = bcm2835_isp_params_buf_prepare,
	.buf_queue = bcm2835_isp_params_buf_queue,
};

/* V4L2 ioctls */

static int bcm2835_isp_params_enum_fmt(struct file *file, void *fh,
				       struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;

	f->pixelformat = V4L2_META_FMT_BCM2835_ISP_PARAMS;

	return 0;
}

static int bcm2835_isp_params_g_fmt(struct file *file, void *fh,
				    struct v4l2_format *f)
{
	f->fmt.meta.dataformat = V4L2_META_FMT_BCM2835_ISP_PARAMS;
	f->fmt.meta.buffersize = BCM2835_ISP_PARAMS_BUF_SIZE;

	return 0;
}

static const struct v4l2_ioctl_ops bcm2835_isp_params_ioctl_ops = {
	.vidioc_querycap = bcm2835_isp_node_querycap,
	.vidioc_enum_fmt_meta_out = bcm2835_isp_params_enum_fmt,
	.vidioc_g_fmt_meta_out = bcm2835_isp_params_g_fmt,
	.vidioc_s_fmt_meta_out = bcm2835_isp_params_g_fmt,
	.vidioc_try_fmt_meta_out = bcm2835_isp_params_g_fmt,

	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,

	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations bcm2835_isp_params_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int bcm2835_isp_params_alloc_context(struct media_entity *entity,
					    struct media_entity_context **ctx)
{
	struct video_device *vdev = media_entity_to_video_device(entity);
	struct bcm2835_isp_params *params = bcm2835_isp_params_from_vdev(vdev);
	struct bcm2835_isp_params_context *context;
	struct vb2_queue *q;
	int ret;

	*ctx = (struct media_entity_context *)kzalloc_obj(*context);
	if (!*ctx)
		return -ENOMEM;

	context = (struct bcm2835_isp_params_context *)*ctx;
	context->params = params;

	video_device_init_context(vdev, &context->vdev_context);

	q = &context->vdev_context.queue;
	q->type = V4L2_BUF_TYPE_META_OUTPUT;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = context;
	q->ops = &bcm2835_isp_params_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct bcm2835_isp_params_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->dev = params->dev;
	q->lock = &context->vdev_context.queue_lock;

	ret = vb2_queue_init(q);
	if (ret < 0) {
		dev_err(params->dev, "vb2_queue_init failed\n");
		goto err_cleanup;
	}

	return 0;

err_cleanup:
	kfree(*ctx);
	return ret;
}

static void bcm2835_isp_params_destroy_context(struct media_entity_context *ctx)
{
	struct video_device_context *vdev_context =
		container_of_const(ctx, struct video_device_context, base);
	struct bcm2835_isp_params_context *context =
		container_of_const(vdev_context, struct bcm2835_isp_params_context,
				   vdev_context);

	vb2_queue_release(&vdev_context->queue);
	video_device_cleanup_context(vdev_context);
	kfree(context);
}

static int
bcm2835_isp_params_bound_context(struct media_device_context *mdev_ctx,
				 struct media_entity_context *ctx)
{
	struct bcm2835_isp_params_context *context =
		(struct bcm2835_isp_params_context *)ctx;
	struct bcm2835_isp_media_context *mdev_context =
		(struct bcm2835_isp_media_context *)mdev_ctx;
	struct mmal_parameter_isp_parameters mmal_param = { 0 };
	int ret;

	context->port = &mdev_context->component->input[0];

	/* Test if the firmware supports a combined parameter buffer */
	ret = vchiq_mmal_port_parameter_set(mdev_context->mmal_instance,
					    context->port,
					    MMAL_PARAMETER_ISP_SETTINGS,
					    &mmal_param, sizeof(mmal_param));
	if (ret) {
		dev_err(context->params->dev,
			"Please update to the latest firmware\n"
			"\tMMAL_PARAMETER_ISP_SETTINGS failed with err %d\n",
			ret);
		return -EINVAL;
	}

	return 0;
}

static const struct media_entity_operations bcm2835_isp_params_entity_ops = {
	.alloc_context = bcm2835_isp_params_alloc_context,
	.destroy_context = bcm2835_isp_params_destroy_context,
	.bound = bcm2835_isp_params_bound_context,
};

struct bcm2835_isp_params *
bcm2835_isp_params_register(struct v4l2_device *v4l2_dev, struct device *dev,
			    int video_nr)
{
	struct bcm2835_isp_params *params;
	struct video_device *vdev;
	int ret;

	params = devm_kzalloc(dev, sizeof(*params), GFP_KERNEL);
	if (!params)
		return ERR_PTR(-ENOMEM);

	params->dev = dev;
	params->v4l2_dev = v4l2_dev;

	mutex_init(&params->lock);

	/* Initialize video device */
	vdev = &params->vdev;
	vdev->device_caps = V4L2_CAP_META_OUTPUT | V4L2_CAP_STREAMING;
	vdev->fops = &bcm2835_isp_params_fops;
	vdev->ioctl_ops = &bcm2835_isp_params_ioctl_ops;
	vdev->minor = -1;
	vdev->release = video_device_release_empty;
	vdev->lock = &params->lock;
	vdev->v4l2_dev = v4l2_dev;
	vdev->vfl_dir = VFL_DIR_TX;
	snprintf(vdev->name, sizeof(vdev->name), "%s", BCM2835_ISP_PARAMS_NAME);

	vdev->entity.ops = &bcm2835_isp_params_entity_ops;

	params->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&vdev->entity, 1, &params->pad);
	if (ret) {
		mutex_destroy(&params->lock);
		return ERR_PTR(ret);
	}

	video_set_drvdata(vdev, params);

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, video_nr);
	if (ret) {
		dev_err(dev, "Failed to register params device node\n");
		media_entity_cleanup(&vdev->entity);
		mutex_destroy(&params->lock);
		return ERR_PTR(ret);
	}

	dev_dbg(dev, "Params device node registered as /dev/video%d\n",
		vdev->num);

	return params;
}

void bcm2835_isp_params_unregister(struct bcm2835_isp_params *params)
{
	if (!video_is_registered(&params->vdev))
		return;

	dev_dbg(params->dev, "Unregistering params device node\n");

	video_unregister_device(&params->vdev);
	media_entity_cleanup(&params->vdev.entity);
	mutex_destroy(&params->lock);
}

/*
 * The ISP component on the firmware has a reference to the dmabuf handle for
 * the lens shading table.
 * Pass a null handle to remove that reference.
 */
int bcm2835_isp_params_drop_ls_ref(struct media_device_context *mdev_context,
				   struct bcm2835_isp_params *params)
{
	struct bcm2835_isp_params_context *context __free(video_device_context_put) =
		(struct bcm2835_isp_params_context *)
		video_device_context_get(mdev_context, &params->vdev);

	struct bcm2835_isp_lens_shading ls = {
		/* Must set a valid grid size for the FW */
		.grid_cell_size = 16,
	};
	int ret;

	context->last_ls_dmabuf = NULL;

	ret = isp_set_param(context, MMAL_PARAMETER_LENS_SHADING_OVERRIDE, &ls,
			    sizeof(ls));

	return ret;
}
