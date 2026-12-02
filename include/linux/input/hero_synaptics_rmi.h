/* include/linux/input/hero_synaptics_rmi.h - HTC Hero Synaptics RMI (I2C) touchscreen, M8 8c.
 * Platform data as in the vendor 2.6.35 synaptics_i2c_rmi_platform_data (Hero subset). */
#ifndef _HERO_SYNAPTICS_RMI_H
#define _HERO_SYNAPTICS_RMI_H

#define HERO_RMI_NAME "synaptics-rmi-ts"

#define HERO_RMI_FLIP_X		(1 << 0)
#define HERO_RMI_FLIP_Y		(1 << 1)
#define HERO_RMI_SWAP_XY	(1 << 2)
#define HERO_RMI_SNAP_TO_INACTIVE_EDGE (1 << 3)

struct hero_rmi_platform_data {
	int gpio_power;		/* TP_EN: on, then 250 ms */
	int gpio_level_shift;	/* TP_LS_EN: on after power, then 2 ms */
	unsigned int flags;
	int8_t sensitivity_adjust;
	/* fractions of the sensor range in units of 1/0x10000 (vendor convention; negative = inside) */
	int inactive_left, inactive_right, inactive_top, inactive_bottom;
	int snap_left_on, snap_left_off, snap_right_on, snap_right_off;
	int snap_top_on, snap_top_off, snap_bottom_on, snap_bottom_off;
};

#endif
