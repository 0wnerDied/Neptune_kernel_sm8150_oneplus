# SPDX-License-Identifier: GPL-2.0-only
# Makefile for Qualcomm CAMSS driver

qcom-camss-y += \
		camss.o \
		camss-csid.o \
		camss-csid-4-1.o \
		camss-csid-4-7.o \
		camss-csid-340.o \
		camss-csid-680.o \
		camss-csid-gen2.o \
		camss-csid-gen3.o \
		camss-csiphy.o \
		camss-csiphy-2ph-1-0.o \
		camss-csiphy-3ph-1-0.o \
		camss-format.o \
		camss-ispif.o \
		camss-tpg.o \
		camss-tpg-gen1.o \
		camss-vfe.o \
		camss-vfe-4-1.o \
		camss-vfe-4-7.o \
		camss-vfe-4-8.o \
		camss-vfe-17x.o \
		camss-vfe-340.o \
		camss-vfe-480.o \
		camss-vfe-680.o \
		camss-vfe-gen1.o \
		camss-vfe-gen3.o \
		camss-vfe-vbif.o \
		camss-video.o

qcom-camss-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX) += camss-camx.o camss-camx-cpas.o \
					    camss-camx-csiphy.o \
					    camss-camx-fd.o camss-camx-fd-packet.o \
					    camss-camx-icp.o camss-camx-icp-job.o \
					    camss-camx-icp-packet.o \
					    camss-camx-ife.o camss-camx-ife-packet.o \
					    camss-camx-ife-stripe.o \
					    camss-camx-ife-iq.o camss-camx-lrme.o \
					    camss-camx-jpeg.o camss-camx-jpeg-packet.o \
					    camss-camx-packet.o
qcom-camss-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX_SENSORS) += camss-camx-eeprom.o \
						    camss-camx-sensor.o
qcom-camss-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX_OIS) += camss-camx-ois.o
qcom-camss-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX_ACTUATOR) += camss-camx-actuator.o
ifeq ($(CONFIG_VIDEO_QCOM_CAMSS_CAMX)$(CONFIG_LEDS_QCOM_FLASH),yy)
qcom-camss-y += camss-camx-flash.o
endif

obj-$(CONFIG_VIDEO_QCOM_CAMSS) += qcom-camss.o
obj-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX) += camss-fd.o camss-lrme.o
obj-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX) += qcom-sm8150-icp.o
obj-$(CONFIG_VIDEO_QCOM_CAMSS_CAMX) += camss-jpeg.o
qcom-sm8150-icp-y := camss-icp.o camss-icp-hfi.o
