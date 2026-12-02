// SPDX-License-Identifier: GPL-2.0-only
/* smd_tty.c - SMD stream channels as ttys (Hero D11: the modem's AT port)
 *
 * Copyright (C) 2007 Google, Inc.
 * Copyright (c) 2011, Code Aurora Forum. All rights reserved.
 * Author: Brian Swetland <swetland@google.com>
 *
 * From mainline 3.4 drivers/tty/serial/msm_smd_tty.c, on the 7.3 tty API, with the Hero's channel map
 * (stock 2.6.29 has /dev/smd0 = SMD_DS, owned by radio: the AT port its RIL uses; /dev/smd27 = SMD_GPSNMEA):
 *   /dev/smd0   SMD_DS        AT commands (stream)
 *   /dev/smd27  SMD_GPSNMEA   NMEA from the modem's GPS engine (stream; only once PDAPI starts a session)
 * Opt-in: the nodes always exist, but open() fails with -ENODEV unless smd_tty.enable=1, so nothing touches
 * the modem's AT side on a normal boot. A channel is opened on the modem only while its tty is open.
 * Counters: /proc/tty/driver/smd_tty.
 *
 * Changes from 3.4: tty_port flip API (prepare/push on the port, stop when the flip buffer is full instead
 * of spinning), tty_alloc_driver + tty_port_register_device, the port ops find their channel through the
 * port (3.4's shutdown dereferenced a possibly NULL tty), write() bounded by write_avail as before.
 * Locking: smd.c calls notify from its IRQ handler with smd_lock held; the stream read and read_avail paths
 * do not take smd_lock, so reading here is safe (as in 3.4).
 *
 * 6.x mapping: mainline replaced mach-msm SMD with qcom_smd (drivers/rpmsg/qcom_smd.c), which does not know
 * the 7x00A's older SMEM layout; there the AT channel would be an rpmsg endpoint "DS" exposed by rpmsg_tty
 * (or a WWAN AT port, drivers/net/wwan) and this file goes away. Hero-specific is only the channel map.
 */
#define pr_fmt(fmt) "smd_tty: " fmt

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/tty.h>
#include <linux/tty_driver.h>
#include <linux/tty_flip.h>
#include <linux/seq_file.h>

#include "msm_smd.h"

#define MAX_SMD_TTYS 32

static int enable;
module_param(enable, int, 0644);
MODULE_PARM_DESC(enable, "allow opening the modem's SMD channels as ttys (default 0: open fails)");

struct smd_tty_info {
	struct tty_port port;
	smd_channel_t *ch;
	const char *name;
	unsigned long opens, rx_bytes, tx_bytes, rx_full, tx_short;
	unsigned last_event;
};

static struct smd_tty_info smd_tty[MAX_SMD_TTYS];

static const struct {
	int id;
	const char *name;
} smd_tty_channels[] = {
	{ 0, "SMD_DS" },
	{ 27, "SMD_GPSNMEA" },
};

static void smd_tty_notify(void *priv, unsigned event)
{
	struct smd_tty_info *info = priv;
	struct tty_struct *tty;
	u8 *ptr;
	int avail;
	size_t n;

	info->last_event = event;
	if (event != SMD_EVENT_DATA)
		return;

	tty = tty_port_tty_get(&info->port);
	if (!tty)
		return;

	for (;;) {
		if (tty_throttled(tty))
			break;
		avail = smd_read_avail(info->ch);
		if (avail <= 0)
			break;
		n = tty_prepare_flip_string(&info->port, &ptr, avail);
		if (!n) {
			info->rx_full++;	/* flip buffer full: the rest stays in the SMD FIFO */
			break;
		}
		if (smd_read(info->ch, ptr, n) != n)
			pr_err("%s: short read from the FIFO\n", info->name);
		info->rx_bytes += n;
		tty_flip_buffer_push(&info->port);
	}

	tty_wakeup(tty);
	tty_kref_put(tty);
}

static int smd_tty_port_activate(struct tty_port *port, struct tty_struct *tty)
{
	struct smd_tty_info *info = container_of(port, struct smd_tty_info, port);
	int rc;

	if (!enable)
		return -ENODEV;
	if (info->ch) {
		smd_kick(info->ch);
		return 0;
	}
	rc = smd_open(info->name, &info->ch, info, smd_tty_notify);
	if (rc) {
		info->ch = NULL;
		pr_info("%s: open failed (%d): the modem does not offer it\n", info->name, rc);
		return rc;
	}
	info->opens++;
	pr_info("%s: opened (open #%lu)\n", info->name, info->opens);
	return 0;
}

static void smd_tty_port_shutdown(struct tty_port *port)
{
	struct smd_tty_info *info = container_of(port, struct smd_tty_info, port);

	if (info->ch) {
		smd_close(info->ch);
		info->ch = NULL;
		pr_info("%s: closed (rx %lu tx %lu bytes)\n", info->name, info->rx_bytes, info->tx_bytes);
	}
}

static int smd_tty_open(struct tty_struct *tty, struct file *f)
{
	struct smd_tty_info *info = &smd_tty[tty->index];

	if (!info->name)
		return -ENODEV;
	tty->driver_data = info;
	return tty_port_open(&info->port, tty, f);
}

static void smd_tty_close(struct tty_struct *tty, struct file *f)
{
	struct smd_tty_info *info = tty->driver_data;

	if (info)
		tty_port_close(&info->port, tty, f);
}

static ssize_t smd_tty_write(struct tty_struct *tty, const u8 *buf, size_t len)
{
	struct smd_tty_info *info = tty->driver_data;
	int avail, n;

	if (!info->ch)
		return -ENODEV;
	/* a packet channel never takes more than the space there is now (3.4 comment); same for stream */
	avail = smd_write_avail(info->ch);
	if (avail <= 0)
		return 0;
	if (len > avail) {
		len = avail;
		info->tx_short++;
	}
	n = smd_write(info->ch, buf, len);
	if (n > 0)
		info->tx_bytes += n;
	return n;
}

static unsigned int smd_tty_write_room(struct tty_struct *tty)
{
	struct smd_tty_info *info = tty->driver_data;
	int n = info->ch ? smd_write_avail(info->ch) : 0;

	return n > 0 ? n : 0;
}

static unsigned int smd_tty_chars_in_buffer(struct tty_struct *tty)
{
	return 0;	/* nothing is buffered on the way out: writes go straight into the SMD FIFO */
}

static void smd_tty_unthrottle(struct tty_struct *tty)
{
	struct smd_tty_info *info = tty->driver_data;

	if (info->ch)
		smd_kick(info->ch);
}

static int smd_tty_proc_show(struct seq_file *m, void *v)
{
	int i;

	seq_printf(m, "smd_tty enable %d\n", enable);
	for (i = 0; i < ARRAY_SIZE(smd_tty_channels); i++) {
		struct smd_tty_info *info = &smd_tty[smd_tty_channels[i].id];

		seq_printf(m, "%d %s open %d opens %lu rx %lu tx %lu rx_full %lu tx_short %lu last_event %u\n",
			   smd_tty_channels[i].id, info->name, info->ch != NULL, info->opens, info->rx_bytes,
			   info->tx_bytes, info->rx_full, info->tx_short, info->last_event);
	}
	return 0;
}

static const struct tty_port_operations smd_tty_port_ops = {
	.activate = smd_tty_port_activate,
	.shutdown = smd_tty_port_shutdown,
};

static const struct tty_operations smd_tty_ops = {
	.open = smd_tty_open,
	.close = smd_tty_close,
	.write = smd_tty_write,
	.write_room = smd_tty_write_room,
	.chars_in_buffer = smd_tty_chars_in_buffer,
	.unthrottle = smd_tty_unthrottle,
	.proc_show = smd_tty_proc_show,
};

static struct tty_driver *smd_tty_driver;

static int __init smd_tty_init(void)
{
	struct tty_driver *d;
	struct device *dev;
	int rc, i;

	d = tty_alloc_driver(MAX_SMD_TTYS, TTY_DRIVER_RESET_TERMIOS | TTY_DRIVER_REAL_RAW |
			     TTY_DRIVER_DYNAMIC_DEV);
	if (IS_ERR(d))
		return PTR_ERR(d);

	d->driver_name = "smd_tty";
	d->name = "smd";
	d->major = 0;
	d->minor_start = 0;
	d->type = TTY_DRIVER_TYPE_SERIAL;
	d->subtype = SERIAL_TYPE_NORMAL;
	d->init_termios = tty_std_termios;
	d->init_termios.c_iflag = 0;
	d->init_termios.c_oflag = 0;
	d->init_termios.c_cflag = B38400 | CS8 | CREAD | CLOCAL;
	d->init_termios.c_lflag = 0;
	tty_set_operations(d, &smd_tty_ops);

	for (i = 0; i < ARRAY_SIZE(smd_tty_channels); i++) {
		struct smd_tty_info *info = &smd_tty[smd_tty_channels[i].id];

		tty_port_init(&info->port);
		info->port.ops = &smd_tty_port_ops;
		info->name = smd_tty_channels[i].name;
	}

	rc = tty_register_driver(d);
	if (rc)
		goto err_put;

	for (i = 0; i < ARRAY_SIZE(smd_tty_channels); i++) {
		int id = smd_tty_channels[i].id;

		dev = tty_port_register_device(&smd_tty[id].port, d, id, NULL);
		if (IS_ERR(dev))
			pr_err("smd%d (%s): no device (%ld)\n", id, smd_tty[id].name, PTR_ERR(dev));
	}
	smd_tty_driver = d;
	pr_info("/dev/smd0 = SMD_DS (AT), /dev/smd27 = SMD_GPSNMEA; %s\n",
		enable ? "enabled" : "off (smd_tty.enable=1 to open)");
	return 0;

err_put:
	for (i = 0; i < ARRAY_SIZE(smd_tty_channels); i++)
		tty_port_destroy(&smd_tty[smd_tty_channels[i].id].port);
	tty_driver_kref_put(d);
	return rc;
}
late_initcall(smd_tty_init);	/* after smd.c (module_init) has its channel table */

MODULE_DESCRIPTION("Hero SMD channels as ttys (modem AT port, GPS NMEA)");
MODULE_LICENSE("GPL");
