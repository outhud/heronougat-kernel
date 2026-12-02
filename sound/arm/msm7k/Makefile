# SPDX-License-Identifier: GPL-2.0-only
# MSM7x00A ADSP audio (LTS A1; 3.4: port-3.4/m12/4001). Object name msm7k_audio = parameter prefix msm7k_audio.*
ccflags-y += -I$(srctree)/arch/arm/mach-msm7x00/smd -mno-unaligned-access
obj-$(CONFIG_SND_MSM7K) += msm7k_audio.o
msm7k_audio-y := msm7k-card.o msm7k-pcm.o msm7k-audpp.o msm7k-audmgr.o msm7k-snd.o msm7k-adsp.o msm7k-acoustic.o
