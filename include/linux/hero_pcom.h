/* SPDX-License-Identifier: GPL-2.0 */
/* MSM7x00A proc_comm for drivers outside arch/arm/mach-msm7x00 (Hero LTS): see mach-msm7x00/pcom.c */
#ifndef _LINUX_HERO_PCOM_H
#define _LINUX_HERO_PCOM_H
int msm_proc_comm(unsigned int cmd, unsigned int *data1, unsigned int *data2);
int msm_proc_comm_wait_ready(void);
int msm_gpio_tlmm_config(unsigned int cfg);
#define PCOM_GPIO_CFG(gpio, func, dir, pull, drv) \
	((((gpio) & 0x3ff) << 4) | ((func) & 0xf) | (((dir) & 1) << 14) | (((pull) & 3) << 15) | (((drv) & 0xf) << 17))
#define PCOM_GPIO_INPUT		0
#define PCOM_GPIO_OUTPUT	1
#define PCOM_GPIO_NO_PULL	0
#define PCOM_GPIO_PULL_DOWN	1
#define PCOM_GPIO_PULL_UP	3
#define PCOM_GPIO_2MA		0
#define PCOM_GPIO_4MA		1
#define PCOM_GPIO_8MA		3
#define PCOM_GPIO_16MA		7
#endif
