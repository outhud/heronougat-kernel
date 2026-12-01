/* SPDX-License-Identifier: GPL-2.0-only */
/* The MSM7x00A ADSP transport (sound/arm/msm7k/msm7k-adsp.c) for drivers outside the sound card: the camera */
#ifndef _LINUX_HERO_ADSP_H
#define _LINUX_HERO_ADSP_H
#include <linux/types.h>
struct msm7k_adsp_module;
struct msm7k_adsp_ops {
	void (*event)(void *data, unsigned id, size_t len, void (*getevent)(void *ptr, size_t len));
	void (*modem_event)(void *data, u32 image);
};
int msm7k_adsp_get(const char *name, struct msm7k_adsp_module **out, struct msm7k_adsp_ops *ops, void *data);
void msm7k_adsp_put(struct msm7k_adsp_module *m);
int msm7k_adsp_enable(struct msm7k_adsp_module *m);
int msm7k_adsp_disable(struct msm7k_adsp_module *m);
int msm7k_adsp_write(struct msm7k_adsp_module *m, unsigned queue, void *cmd, size_t len);
int msm7k_adsp_set_clkrate(struct msm7k_adsp_module *m, unsigned long rate);
#ifndef QDSP_vfeCommandQueue
#define QDSP_vfeCommandQueue		25
#define QDSP_vfeCommandScaleQueue	26
#define QDSP_vfeCommandTableQueue	27
#endif
#endif
