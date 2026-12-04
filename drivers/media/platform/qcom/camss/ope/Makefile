# SPDX-License-Identifier: GPL-2.0-only
# Makefile for Qualcomm CAMSS Offline Processing Engine (OPE) driver

qcom-camss-ope-objs := \
		core.o \
		pipeline.o \
		params.o

obj-$(CONFIG_VIDEO_QCOM_CAMSS_OPE) += qcom-camss-ope.o

# ICP firmware / HFI layer (shared by IPE)
qcom-camss-icp-objs := \
		icp-hfi.o \
		icp.o

obj-$(CONFIG_VIDEO_QCOM_CAMSS_ICP) += qcom-camss-icp.o

# Shared ISP pipeline helper (used by both OPE and IPE)
qcom-camss-isp-pipeline-objs := pipeline.o params.o

obj-$(CONFIG_VIDEO_QCOM_CAMSS_IPE) += qcom-camss-isp-pipeline.o

# IPE M2M driver
qcom-camss-ipe-objs := ipe.o

obj-$(CONFIG_VIDEO_QCOM_CAMSS_IPE) += qcom-camss-ipe.o
