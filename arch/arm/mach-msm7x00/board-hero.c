// SPDX-License-Identifier: GPL-2.0
/*
 * HTC Hero (MSM7200A): DT machine.
 *
 * Source: port-3.4/board-hero.c (hero_restart, reasons), docs/m3-evidence/3c (restart paths).
 * Why:    6.x has no MSM7x00 platform. The machine supplies the static map the crumb ring, the
 *         restart chain and the FIQ watchdog use, and a restart handler (upstream has none for
 *         this SoC: a panic would hang forever).
 */
#include <linux/init.h>
#include <linux/moduleparam.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/irqchip.h>
#include <linux/clocksource.h>
#include <linux/clk-provider.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/hero_crumb.h>
#include "pcom.h"
#include <linux/i2c.h>
#include <linux/gpio.h>
#include <linux/input/hero_synaptics_rmi.h>
#include <linux/input/hero_nav.h>
#include <linux/bma150.h>

/* L7: the 3.4 board data (build/m14-b1 board-hero-i2c.c / board-hero-keypad.c), unchanged.
 * Vendor GPIO numbers work as legacy numbers: the GPIO chip has base 0. */
static struct hero_rmi_platform_data hero_ts_data = {	/* vendor hero_ts_data[0] (M8 8a) */
	.gpio_power = 109,		/* HERO_GPIO_TP_EN */
	.gpio_level_shift = 108,	/* HERO_TP_LS_EN */
	.sensitivity_adjust = 7,
	.flags = HERO_RMI_FLIP_Y | HERO_RMI_SNAP_TO_INACTIVE_EDGE,
	.inactive_left = -50 * 0x10000 / 4334,
	.inactive_right = -50 * 0x10000 / 4334,
	.inactive_top = -40 * 0x10000 / 6696,
	.inactive_bottom = -40 * 0x10000 / 6696,
	.snap_left_on = 50 * 0x10000 / 4334,
	.snap_left_off = 60 * 0x10000 / 4334,
	.snap_right_on = 50 * 0x10000 / 4334,
	.snap_right_off = 60 * 0x10000 / 4334,
	.snap_top_on = 100 * 0x10000 / 6696,
	.snap_top_off = 110 * 0x10000 / 6696,
	.snap_bottom_on = 100 * 0x10000 / 6696,
	.snap_bottom_off = 110 * 0x10000 / 6696,
};
static struct i2c_board_info hero_i2c_touch = {
	I2C_BOARD_INFO(HERO_RMI_NAME, 0x20),
	.platform_data = &hero_ts_data,
};
static struct i2c_board_info hero_i2c_microp = {
	I2C_BOARD_INFO("hero-microp-leds", 0x66),
};
static struct hero_nav_platform_data hero_nav_pdata = {
	.gpio = { [HERO_NAV_UP] = 94, [HERO_NAV_DOWN] = 83, [HERO_NAV_LEFT] = 39, [HERO_NAV_RIGHT] = 37 },
	.gpio_enable = 98,
	.settle_ms = 20,
};

/* M13 (build/m14-b1 board-hero-sensors.c): polled BMA150, AK8973 with reset GPIO 84 */
static struct bma150_platform_data hero_bma150_pdata = {
	.cfg = {
		.hg_dur = 150, .hg_thres = 160, .lg_dur = 150, .lg_thres = 20,	/* mainline defaults */
		.range = 0,		/* 2 g */
		.bandwidth = 1,		/* 50 Hz */
	},
};
static struct i2c_board_info hero_i2c_bma150 = {
	I2C_BOARD_INFO("bma150", 0x38),
	.platform_data = &hero_bma150_pdata,
};
struct ak8973_platform_data {	/* as in drivers/iio/magnetometer/ak8973.c */
	int gpio_reset;
};
static struct ak8973_platform_data hero_ak8973_pdata = { .gpio_reset = 84 };
static struct i2c_board_info hero_i2c_ak8973 = {
	I2C_BOARD_INFO("ak8973", 0x1c),
	.platform_data = &hero_ak8973_pdata,
};

/* before the I2C adapter probes (subsys_initcall): board info for bus 0 */
static void __init hero_input_devices(void)
{
	if (IS_ENABLED(CONFIG_TOUCHSCREEN_HERO_SYNAPTICS_RMI)) {
		hero_i2c_touch.irq = gpio_to_irq(90);	/* HERO_GPIO_TP_ATT_N */
		i2c_register_board_info(0, &hero_i2c_touch, 1);
	}
	if (IS_ENABLED(CONFIG_LEDS_HERO_MICROP))
		i2c_register_board_info(0, &hero_i2c_microp, 1);
	if (IS_ENABLED(CONFIG_INPUT_HERO_NAV))
		platform_device_register_data(NULL, "hero-nav", -1, &hero_nav_pdata, sizeof(hero_nav_pdata));
	if (IS_ENABLED(CONFIG_INPUT_BMA150))
		i2c_register_board_info(0, &hero_i2c_bma150, 1);
	if (IS_ENABLED(CONFIG_AK8973))
		i2c_register_board_info(0, &hero_i2c_ak8973, 1);
	if (IS_ENABLED(CONFIG_HERO_VIBRATOR))
		platform_device_register_simple("hero-vibrator", -1, NULL, 0);
}
#include <asm/mach/arch.h>

#define HERO_REASON_BOOTLOADER	0x77665500	/* HBOOT fastboot (M3 3b) */
#define HERO_REASON_RECOVERY	0x77665502
#define HERO_REASON_NORMAL	0x776655aa	/* normal (stock) boot */

static void __init hero_reserve(void)
{
	hero_crumb(HC_RESERVE);
}


static void __init hero_map_io(void)
{
	hero_crumb_map_io();
	hero_crumb(HC_MAP_IO);
	if (IS_ENABLED(CONFIG_HERO_DBGC))
		hero_dbgc_init();
}

static void __init hero_init_early(void)
{
	hero_crumb(HC_INIT_EARLY);
}

static void __init hero_init_irq(void)
{
	hero_crumb(HC_B_INIT_IRQ);
	irqchip_init();
}

static void __init hero_init_time(void)
{
	hero_crumb(HC_B_TIMER);
	of_clk_init(NULL);
	timer_probe();
}

/* SD card pins 62-67 to SDC2 (function 2): port-3.4/board-hero-mmc.c sdcard_on_gpio_table */
static void __init hero_sd_pins(void)
{
	static const unsigned int cfg[] = {
		PCOM_GPIO_CFG(62, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_8MA),	/* CLK */
		PCOM_GPIO_CFG(63, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_8MA),	/* CMD */
		PCOM_GPIO_CFG(64, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_8MA),	/* DAT3 */
		PCOM_GPIO_CFG(65, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_8MA),	/* DAT2 */
		PCOM_GPIO_CFG(66, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_4MA),	/* DAT1 */
		PCOM_GPIO_CFG(67, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_UP, PCOM_GPIO_4MA),	/* DAT0 */
	};
	unsigned int i;

	if (msm_proc_comm_wait_ready())
		return;
	for (i = 0; i < ARRAY_SIZE(cfg); i++)
		msm_gpio_tlmm_config(cfg[i]);
}

/* UART_DM1 pins for the BRF6350 (port-3.4/m14/6001 bt_on table: RTS/CTS/RX function 2, TX 3) */
static void __init hero_bt_pins(void)
{
	static const unsigned int cfg[] = {
		PCOM_GPIO_CFG(43, 2, PCOM_GPIO_OUTPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_8MA),	/* RTS */
		PCOM_GPIO_CFG(44, 2, PCOM_GPIO_INPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_8MA),	/* CTS */
		PCOM_GPIO_CFG(45, 2, PCOM_GPIO_INPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_8MA),	/* RX */
		PCOM_GPIO_CFG(46, 3, PCOM_GPIO_OUTPUT, PCOM_GPIO_NO_PULL, PCOM_GPIO_8MA),	/* TX */
		/* WB_SHUT_DOWN_N (hci_ll enable-gpios): GPIO function, pull-down, as the vendor init table */
		PCOM_GPIO_CFG(101, 0, PCOM_GPIO_OUTPUT, PCOM_GPIO_PULL_DOWN, PCOM_GPIO_8MA),
	};
	unsigned int i;

	if (msm_proc_comm_wait_ready())
		return;
	for (i = 0; i < ARRAY_SIZE(cfg); i++)
		msm_gpio_tlmm_config(cfg[i]);
}

static void __init hero_init_machine(void)
{
	hero_crumb(HC_INIT_MACHINE);
	of_platform_default_populate(NULL, NULL, NULL);
	/* 3.4 board device: hero_battery's BATT_MTOA server registers from its probe at module_init,
	 * before the router creates the client's "rs30100001:00000000" device (M6 c1 order) */
	if (IS_ENABLED(CONFIG_MMC_ARMMMCI))
		hero_sd_pins();
	if (IS_ENABLED(CONFIG_I2C))
		hero_input_devices();
	if (IS_ENABLED(CONFIG_BT_HCIUART_LL))
		hero_bt_pins();
	if (IS_ENABLED(CONFIG_HERO_BATTERY))
		platform_device_register_simple("htc_battery", -1, NULL, 0);
}

/*
 * hero_reboot_normal=1 (release images): a plain restart (no reason, or Android's empty one from the power menu
 * and `adb reboot`) boots the system again. Without it, the bring-up default: back to HBOOT fastboot unless
 * userspace asked for "normal". "bootloader" and "recovery" are honoured either way; a panic or emergency restart
 * (system_state != SYSTEM_RESTART) always stops in fastboot, so a crash on start cannot become a boot loop.
 */
static bool hero_reboot_normal;
core_param(hero_reboot_normal, hero_reboot_normal, bool, 0644);

static void hero_restart(enum reboot_mode mode, const char *cmd)
{
	u32 reason = HERO_REASON_BOOTLOADER;

	if (system_state == SYSTEM_RESTART) {
		if (cmd && !strcmp(cmd, "recovery"))
			reason = HERO_REASON_RECOVERY;
		else if (cmd && !strcmp(cmd, "normal"))
			reason = HERO_REASON_NORMAL;
		else if (hero_reboot_normal && (!cmd || !*cmd))
			reason = HERO_REASON_NORMAL;
	}
	hero_crumb_arg(HC_RESTART, (unsigned char)mode);
	hero_crumb_set_reason(reason);
	hero_crumb_jump0();
}

static const char *const hero_dt_compat[] __initconst = {
	"htc,hero",
	NULL
};

DT_MACHINE_START(HERO_DT, "HTC Hero (MSM7200A)")
	.dt_compat	= hero_dt_compat,
	.reserve	= hero_reserve,
	.map_io		= hero_map_io,
	.init_early	= hero_init_early,
	.init_irq	= hero_init_irq,
	.init_time	= hero_init_time,
	.init_machine	= hero_init_machine,
	.restart	= hero_restart,
MACHINE_END
