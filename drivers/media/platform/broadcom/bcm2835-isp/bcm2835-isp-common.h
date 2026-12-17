/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Broadcom BCM2835 ISP driver - common header
 *
 * Copyright (c) 2026 Raspberry Pi (Trading) Ltd.
 * Copyright (c) 2026 Ideas On Board Oy
 */

#ifndef BCM2835_ISP_COMMON_H
#define BCM2835_ISP_COMMON_H

#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/raspberrypi/mmal-parameters.h>
#include <linux/raspberrypi/mmal-vchiq.h>

#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/videobuf2-core.h>

struct dma_buf;

struct bcm2835_isp_media_context {
	struct media_device_context mdev_context;

	struct vchiq_mmal_instance *mmal_instance;
	struct vchiq_mmal_component *component;
	atomic_t num_streaming;
};

static struct bcm2835_isp_media_context *
bcm2835_isp_media_context(struct media_device_context *mdev_context)
{
	return container_of_const(mdev_context,
				  struct bcm2835_isp_media_context,
				  mdev_context);
}

struct bcm2835_isp_params {
	struct device *dev;
	struct v4l2_device *v4l2_dev;

	struct video_device vdev;

	struct media_pad pad;
	struct mutex lock; /* params node vdev lock */
};

struct bcm2835_isp_params_context;

struct bcm2835_isp_params *
bcm2835_isp_params_register(struct v4l2_device *v4l2_dev, struct device *dev,
			    int video_nr);

void bcm2835_isp_params_unregister(struct bcm2835_isp_params *params);

int bcm2835_isp_params_drop_ls_ref(struct media_device_context *mdev_context,
				   struct bcm2835_isp_params *params);

int bcm2835_isp_node_querycap(struct file *file, void *priv,
			      struct v4l2_capability *cap);

#endif /* BCM2835_ISP_COMMON_H */
