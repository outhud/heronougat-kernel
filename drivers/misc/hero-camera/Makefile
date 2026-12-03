# SPDX-License-Identifier: GPL-2.0-only
# HTC Hero camera (hero-art stage 15): the vendor 2.6.35 msm legacy camera stack ported to 7.3
ccflags-y += -DCONFIG_MSM_CAMERA_LEGACY=1 -DCONFIG_ARCH_MSM_ARM11=1
ccflags-$(CONFIG_HERO_MSM_CAMERA_DEBUG) += -DCONFIG_MSM_CAMERA_DEBUG=1
obj-$(CONFIG_HERO_CAMERA)	+= hero_cam.o
obj-$(CONFIG_HERO_PMEM)		+= hero_pmem.o
obj-$(CONFIG_HERO_MSM_CAMERA)	+= hero_ppp.o hero_adspdev.o hero_adspdev_vdec.o hero_adspdev_venc.o msm_camera.o msm_vfe7x.o msm_io7x.o mt9p012_fox.o mt9p012_reg.o
