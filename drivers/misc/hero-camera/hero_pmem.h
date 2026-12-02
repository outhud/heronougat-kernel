/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _HERO_PMEM_H
#define _HERO_PMEM_H
struct file;
/* the buffer behind a /dev/pmem_adsp or /dev/pmem_camera fd; holds a file reference until hero_pmem_put_file */
int hero_pmem_get_file(int fd, unsigned long *phys, void **kvaddr, unsigned long *len, struct file **filp);
void hero_pmem_put_file(struct file *filp);
#endif
