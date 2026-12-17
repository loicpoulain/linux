.. SPDX-License-Identifier: GFDL-1.1-no-invariants-or-later
.. c:namespace:: V4L

.. _VIDIOC_SUBDEV_BIND_CONTEXT:

********************************
ioctl VIDIOC_SUBDEV_BIND_CONTEXT
********************************

Name
====

VIDIOC_SUBDEV_BIND_CONTEXT - Bind a subdevice to a media context

Synopsis
========

.. c:macro:: VIDIOC_SUBDEV_BIND_CONTEXT

``int ioctl(int fd, VIDIOC_SUBDEV_BIND_CONTEXT, struct v4l2_subdev_context *argp)``

Arguments
=========

``fd``
    File descriptor returned by :c:func:`open()`.

``argp``
    Pointer to struct :c:type:`v4l2_subdev_context`.

Description
===========

This ioctls is used to bind an open subdevice instance, identified by
the ``fd`` argument to a media device context, identified by the ``context_fd``
field of struct :c:type:`v4l2_subdev_context`.

The identifier of the media device context to bind the subdevice to is the
file descriptor returned by a call to :c:func:`open()` on the media device
the subdevice is part of.

The ``VIDIOC_SUBDEV_BIND_CONTEXT`` ioctl is only valid if the media device the
subdevice is part of declares support for multi-context operations by setting
the ``MEDIA-DEVICE-FL-CONTEXT`` bit in the ``flags`` field of struct
:c:type:`media_device_info` as returned by a call to the
``MEDIA_IOC_DEVICE_INFO`` ioctl.

After calling this ioctl on the file descriptor ``fd`` all the operations on
said ``fd`` will be isolated at the process level from the ones performed
on other file descriptors referring to the same subdevice.

The binding association performed by ``VIDIOC_SUBDEV_BIND_CONTEXT`` stays valid
until the bound file descriptor is closed.


.. c:type:: v4l2_subdev_context

.. tabularcolumns::  |p{7.4cm}|p{4.4cm}|p{5.5cm}|

.. flat-table:: struct v4l2_subdev_context
    :header-rows:  0
    :stub-columns: 0

    * - __u32
      - ``context_fd``
      - The file descriptor that identifies a media device context, as returned
        by a call to :c:func:`open()` on the media device the subdevice
        belongs to.

Return Value
============

On success 0 is returned, on error -1 and the ``errno`` variable is set
appropriately. The generic error codes are described at the
:ref:`Generic Error Codes <gen-errors>` chapter.

ENOTTY
   The subdevice driver doesn't implement support for multi-context operations.

EINVAL
    The media device context file descriptor is not valid or the binding
    operation failed.
