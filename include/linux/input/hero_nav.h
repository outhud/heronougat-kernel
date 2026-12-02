/* include/linux/input/hero_nav.h - HTC Hero trackball (hero-nav), M8 8d */
#ifndef _HERO_NAV_H
#define _HERO_NAV_H

enum { HERO_NAV_UP, HERO_NAV_DOWN, HERO_NAV_LEFT, HERO_NAV_RIGHT, HERO_NAV_LINES };

struct hero_nav_platform_data {
	int gpio[HERO_NAV_LINES];	/* direction lines: each toggle = one step */
	int gpio_enable;		/* JOGBALL_EN, high = sensor powered */
	unsigned int settle_ms;		/* ignore toggles this long after power-on */
};

#endif
