// SPDX-License-Identifier: GPL-2.0-only
/* sound/arm/msm7k/msm7k-acoustic.c - hand the HTC acoustic table to AMSS (M12)
 *
 * The modem's audio front end (codec gains, mic path, filters per SND device) is configured from
 * a 64 KiB table in shared memory that Android writes on every boot: stock libhtc_acoustic.so
 * parses /system/etc/AudioPara4.csv into the window mmap()ed from /dev/htc-acoustic and then
 * issues ACOUSTIC_ARM11_DONE (vendor htc_acoustic.c). After a RAM boot the modem cold-starts and
 * has no table: on 3.4 the handset mic delivered only DC (12c c1) until this was done.
 * Protocol (vendor htc_acoustic.c, HTC RPC program 0x30100002 vers 0, in the 6a server list):
 *   ALLOC_ACOUSTIC_MEM_PROC (6)(size 0x10000) -> reply n == 0; the item SMEM_ID_VENDOR1 (135) of
 *   that size now exists; the table goes at its first 4 KiB-aligned address (the vendor rounds
 *   phys and virt up the same way); ACOUSTIC_INIT_PROC (5) -> reply n == 0.
 * The table bytes are a firmware blob ("msm7k_acoustic.bin", 64 KiB), taken from a running stock
 * system with userland/acdump (read-only mmap of /dev/htc-acoustic). No /dev/htc-acoustic here.
 * 7.x: the same three steps over the same vendor router; SMEM through the vendor smd.c
 * smem_item() on the board's static SMEM map (HC_IO_SMEM, msm_iomap.h).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/io.h>
#include <linux/firmware.h>
#include "msm7k.h"
#include "smd_private.h"	/* mach-msm7x00/smd: smem_item(), SMEM_ID_VENDOR1 (= 135 on this AMSS) */

#define HTC_ACOUSTIC_PROG		0x30100002
#define HTC_ACOUSTIC_VERS		0
#define ONCRPC_ACOUSTIC_INIT_PROC	5
#define ONCRPC_ALLOC_ACOUSTIC_MEM_PROC	6
#define TABLE_SIZE			0x10000


static struct msm_rpc_endpoint *ac_ept;
static int ac_loaded, ac_alloc_done;
static u32 ac_phys;

int msm7k_acoustic_loaded(void)
{
	return ac_loaded;
}

int msm7k_acoustic_load(const u8 *data, size_t len)
{
	struct { struct rpc_request_hdr hdr; u32 size; } req;
	struct { struct rpc_reply_hdr hdr; u32 n; } rep;
	struct rpc_request_hdr ireq;
	unsigned long virt;
	int rc;

	BUILD_BUG_ON(SMEM_ID_VENDOR1 != 135);	/* 12c c2: the item id was mis-counted once (48) */
	if (len != TABLE_SIZE) {
		pr_err("msm7k-acoustic: table is %zu bytes, want %u\n", len, TABLE_SIZE);
		return -EINVAL;
	}
	if (!ac_ept) {
		ac_ept = msm_rpc_connect(HTC_ACOUSTIC_PROG, HTC_ACOUSTIC_VERS, 0);
		if (IS_ERR(ac_ept)) {
			rc = PTR_ERR(ac_ept);
			ac_ept = NULL;
			pr_err("msm7k-acoustic: connect %08x failed %d\n", HTC_ACOUSTIC_PROG, rc);
			return rc;
		}
	}
	if (!ac_alloc_done) {	/* once per boot, like the vendor (guarded by htc_acoustic_vir_addr) */
		memset(&rep, 0, sizeof(rep));
		req.size = cpu_to_be32(TABLE_SIZE);
		rc = msm_rpc_call_reply(ac_ept, ONCRPC_ALLOC_ACOUSTIC_MEM_PROC, &req, sizeof(req),
					&rep, sizeof(rep), 5 * HZ);
		if (rc < 0 || be32_to_cpu(rep.n)) {
			pr_err("msm7k-acoustic: ALLOC_ACOUSTIC_MEM failed rc %d n %u\n", rc, be32_to_cpu(rep.n));
			return rc < 0 ? rc : -EIO;
		}
		ac_alloc_done = 1;
	}
	if (!ac_phys) {
		unsigned size = 0;
		unsigned long item = (unsigned long)smem_item(SMEM_ID_VENDOR1, &size);
		pr_info("msm7k-acoustic: SMEM item %d at %08lx size %u\n", SMEM_ID_VENDOR1,
			item ? MSM_SHARED_RAM_PHYS + (item - (unsigned long)MSM_SHARED_RAM_BASE) : 0, size);
		if (!item || size < TABLE_SIZE) {
			pr_err("msm7k-acoustic: SMEM item %d missing or too small\n", SMEM_ID_VENDOR1);
			return -ENOMEM;
		}
		virt = (item + 4095) & ~4095UL;	/* vendor: page-align phys and virt */
		if (virt + TABLE_SIZE > (unsigned long)MSM_SHARED_RAM_BASE + MSM_SHARED_RAM_SIZE) {
			pr_err("msm7k-acoustic: aligned table would leave SMEM\n");
			return -EINVAL;
		}
		if (virt + TABLE_SIZE > item + size)
			pr_info("msm7k-acoustic: aligned table runs %lu bytes past the item (vendor does the same)\n",
				virt + TABLE_SIZE - (item + size));
		ac_phys = MSM_SHARED_RAM_PHYS + (virt - (unsigned long)MSM_SHARED_RAM_BASE);
		pr_info("msm7k-acoustic: table at phys %08x\n", ac_phys);
	}
	virt = (unsigned long)MSM_SHARED_RAM_BASE + (ac_phys - MSM_SHARED_RAM_PHYS);
	memcpy_toio((void __iomem *)virt, data, len);
	wmb();
	memset(&rep, 0, sizeof(rep));
	rc = msm_rpc_call_reply(ac_ept, ONCRPC_ACOUSTIC_INIT_PROC, &ireq, sizeof(ireq),
				&rep, sizeof(rep), 5 * HZ);
	if (rc < 0 || be32_to_cpu(rep.n)) {
		pr_err("msm7k-acoustic: ACOUSTIC_INIT failed rc %d n %u\n", rc, be32_to_cpu(rep.n));
		return rc < 0 ? rc : -EIO;
	}
	ac_loaded++;
	pr_info("msm7k-acoustic: table loaded (%zu bytes, first word %08x), ACOUSTIC_INIT ok\n",
		len, *(const u32 *)data);
	return 0;
}

int msm7k_acoustic_request(struct device *dev)
{
	const struct firmware *fw;
	int rc = request_firmware(&fw, "msm7k_acoustic.bin", dev);
	if (rc) {
		pr_info("msm7k-acoustic: no msm7k_acoustic.bin (%d): modem keeps its defaults\n", rc);
		return rc;
	}
	rc = msm7k_acoustic_load(fw->data, fw->size);
	release_firmware(fw);
	return rc;
}
