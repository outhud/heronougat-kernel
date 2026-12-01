# SPDX-License-Identifier: GPL-2.0-only
# SMEM/SMI are device memory: no unaligned C accesses there (GCC >= 4.7 emits them for ARMv6+)
ccflags-y += -mno-unaligned-access
obj-$(CONFIG_MACH_HERO_DT)	+= board-hero.o
obj-$(CONFIG_HERO_CRUMB)	+= hero_crumb.o
obj-$(CONFIG_HERO_DBGC)		+= hero_dbgc.o
obj-y				+= pcom.o clk-pcom.o gpio-msm7x00.o
obj-$(CONFIG_HERO_TLS_MIRROR)	+= hero_tls.o
obj-$(CONFIG_HERO_SMD)		+= smd/smd.o
obj-$(CONFIG_HERO_RPCROUTER)	+= smd/smd_rpcrouter.o smd/smd_rpcrouter_device.o smd/smd_rpcrouter_servers.o \
				   smd/smd_rpcrouter_xdr.o smd/rpc_server_dog_keepalive.o smd/rpc_server_time_remote.o
obj-$(CONFIG_HERO_SMD_TTY)	+= smd/smd_tty.o
obj-$(CONFIG_HERO_BATTERY)	+= smd/hero_battery.o
obj-$(CONFIG_HERO_RTC)		+= smd/rtc-msm7x00a.o
obj-$(CONFIG_REGULATOR)		+= vreg-pcom.o
obj-$(CONFIG_WL1251_SDIO)	+= hero_wifi.o
obj-$(CONFIG_HERO_ACPUCLOCK)	+= acpuclock-hero.o
obj-$(CONFIG_HERO_VIBRATOR)	+= smd/hero-vibrator.o
obj-$(CONFIG_HERO_CPUIDLE)	+= hero_idle.o
obj-$(CONFIG_HERO_CAMERA)	+= hero_cam.o
