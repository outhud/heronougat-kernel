// SPDX-License-Identifier: GPL-2.0
/*
 * hero_adb.c - g_hero_adb: an adb-only gadget for the HTC Hero, 6.x LTS port.
 *
 * Source: port-3.4/0011 (the vendor 2.6.35 Android f_adb, Google, GPL v2, ported to the 3.4 composite
 *         API), now on the 6.x composite API: libcomposite, fs/hs descriptors in usb_function,
 *         usb_composite_driver.bind, gadget strings via usb_gstrings_attach-free string ids.
 * Why:    the stock Android 2.1 adbd (static, userland/m5init ramdisk) opens /dev/android_adb and
 *         /dev/android_adb_enable; this keeps the HW-proven M5 userland unchanged. The device shows
 *         HTC's vendor id 0x0bb4, product 0x0c18 ("6.18": the harness tells it from stock 0c99 and
 *         3.4's 0c34) and the phone's own serial (androidboot.serialno from the HBOOT cmdline).
 * L9: plus mainline's CDC-ECM function in the same configuration (USB networking for the plain Linux
 *         userland; the host's cdc_ether gives it an interface): g_hero_adb.ecm=0 turns it off. Fixed
 *         locally administered MACs, so the host interface name stays the same: dev 02:48:45:52:4f:02,
 *         host 02:48:45:52:4f:01 (override: g_hero_adb.dev_addr= / host_addr=).
 */
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/init.h>
#include <linux/wait.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/slab.h>
#include <linux/sched.h>
#include <linux/uaccess.h>
#include <linux/string.h>

#include <linux/usb/composite.h>
#include "u_ether.h"
#include "u_ecm.h"
#include <linux/atomic.h>

USB_GADGET_COMPOSITE_OPTIONS();

static bool ecm = true;
module_param(ecm, bool, 0444);
MODULE_PARM_DESC(ecm, "add CDC-ECM USB networking next to adb (default on)");
static char *dev_addr = "02:48:45:52:4f:02";
module_param(dev_addr, charp, 0444);
static char *host_addr = "02:48:45:52:4f:01";
module_param(host_addr, charp, 0444);
static struct usb_function_instance *fi_ecm;
static struct usb_function *f_ecm;

/* ------------------------------------------------------------------ f_adb (vendor, ported) */

#define BULK_BUFFER_SIZE	4096
#define TX_REQ_MAX		4

struct adb_dev {
	struct usb_function function;
	struct usb_composite_dev *cdev;
	spinlock_t lock;

	struct usb_ep *ep_in;
	struct usb_ep *ep_out;

	int online;
	int error;

	atomic_t read_excl;
	atomic_t write_excl;
	atomic_t open_excl;

	struct list_head tx_idle;

	wait_queue_head_t read_wq;
	wait_queue_head_t write_wq;
	struct usb_request *rx_req;
	int rx_done;
};

static struct usb_interface_descriptor adb_interface_desc = {
	.bLength		= USB_DT_INTERFACE_SIZE,
	.bDescriptorType	= USB_DT_INTERFACE,
	.bInterfaceNumber	= 0,
	.bNumEndpoints		= 2,
	.bInterfaceClass	= 0xFF,
	.bInterfaceSubClass	= 0x42,
	.bInterfaceProtocol	= 1,
};

static struct usb_endpoint_descriptor adb_highspeed_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= __constant_cpu_to_le16(512),
};

static struct usb_endpoint_descriptor adb_highspeed_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
	.wMaxPacketSize		= __constant_cpu_to_le16(512),
};

static struct usb_endpoint_descriptor adb_fullspeed_in_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_IN,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
};

static struct usb_endpoint_descriptor adb_fullspeed_out_desc = {
	.bLength		= USB_DT_ENDPOINT_SIZE,
	.bDescriptorType	= USB_DT_ENDPOINT,
	.bEndpointAddress	= USB_DIR_OUT,
	.bmAttributes		= USB_ENDPOINT_XFER_BULK,
};

static struct usb_descriptor_header *fs_adb_descs[] = {
	(struct usb_descriptor_header *) &adb_interface_desc,
	(struct usb_descriptor_header *) &adb_fullspeed_in_desc,
	(struct usb_descriptor_header *) &adb_fullspeed_out_desc,
	NULL,
};

static struct usb_descriptor_header *hs_adb_descs[] = {
	(struct usb_descriptor_header *) &adb_interface_desc,
	(struct usb_descriptor_header *) &adb_highspeed_in_desc,
	(struct usb_descriptor_header *) &adb_highspeed_out_desc,
	NULL,
};

static struct adb_dev *_adb_dev;
static atomic_t adb_enable_excl;

static inline struct adb_dev *func_to_dev(struct usb_function *f)
{
	return container_of(f, struct adb_dev, function);
}

static struct usb_request *adb_request_new(struct usb_ep *ep, int buffer_size)
{
	struct usb_request *req = usb_ep_alloc_request(ep, GFP_KERNEL);

	if (!req)
		return NULL;
	req->buf = kmalloc(buffer_size, GFP_KERNEL);
	if (!req->buf) {
		usb_ep_free_request(ep, req);
		return NULL;
	}
	return req;
}

static void adb_request_free(struct usb_request *req, struct usb_ep *ep)
{
	if (req) {
		kfree(req->buf);
		usb_ep_free_request(ep, req);
	}
}

static inline int _lock(atomic_t *excl)
{
	if (atomic_inc_return(excl) == 1)
		return 0;
	atomic_dec(excl);
	return -1;
}

static inline void _unlock(atomic_t *excl)
{
	atomic_dec(excl);
}

static void req_put(struct adb_dev *dev, struct list_head *head, struct usb_request *req)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->lock, flags);
	list_add_tail(&req->list, head);
	spin_unlock_irqrestore(&dev->lock, flags);
}

static struct usb_request *req_get(struct adb_dev *dev, struct list_head *head)
{
	unsigned long flags;
	struct usb_request *req = NULL;

	spin_lock_irqsave(&dev->lock, flags);
	if (!list_empty(head)) {
		req = list_first_entry(head, struct usb_request, list);
		list_del(&req->list);
	}
	spin_unlock_irqrestore(&dev->lock, flags);
	return req;
}

static void adb_complete_in(struct usb_ep *ep, struct usb_request *req)
{
	struct adb_dev *dev = _adb_dev;

	if (req->status != 0)
		dev->error = 1;
	req_put(dev, &dev->tx_idle, req);
	wake_up(&dev->write_wq);
}

static void adb_complete_out(struct usb_ep *ep, struct usb_request *req)
{
	struct adb_dev *dev = _adb_dev;

	dev->rx_done = 1;
	if (req->status != 0)
		dev->error = 1;
	wake_up(&dev->read_wq);
}

static int create_bulk_endpoints(struct adb_dev *dev,
				 struct usb_endpoint_descriptor *in_desc,
				 struct usb_endpoint_descriptor *out_desc)
{
	struct usb_composite_dev *cdev = dev->cdev;
	struct usb_request *req;
	struct usb_ep *ep;
	int i;

	ep = usb_ep_autoconfig(cdev->gadget, in_desc);
	if (!ep)
		return -ENODEV;
	ep->driver_data = dev;		/* claim the endpoint */
	dev->ep_in = ep;

	ep = usb_ep_autoconfig(cdev->gadget, out_desc);
	if (!ep)
		return -ENODEV;
	ep->driver_data = dev;
	dev->ep_out = ep;

	req = adb_request_new(dev->ep_out, BULK_BUFFER_SIZE);
	if (!req)
		goto fail;
	req->complete = adb_complete_out;
	dev->rx_req = req;

	for (i = 0; i < TX_REQ_MAX; i++) {
		req = adb_request_new(dev->ep_in, BULK_BUFFER_SIZE);
		if (!req)
			goto fail;
		req->complete = adb_complete_in;
		req_put(dev, &dev->tx_idle, req);
	}
	return 0;

fail:
	pr_err("g_hero_adb: could not allocate requests\n");
	return -ENOMEM;
}

static ssize_t adb_read(struct file *fp, char __user *buf, size_t count, loff_t *pos)
{
	struct adb_dev *dev = fp->private_data;
	struct usb_request *req;
	int r = count, xfer;
	int ret;

	if (count > BULK_BUFFER_SIZE)
		return -EINVAL;
	if (_lock(&dev->read_excl))
		return -EBUSY;

	/* block until we're online */
	while (!(dev->online || dev->error)) {
		ret = wait_event_interruptible(dev->read_wq, (dev->online || dev->error));
		if (ret < 0) {
			_unlock(&dev->read_excl);
			return ret;
		}
	}
	if (dev->error) {
		r = -EIO;
		goto done;
	}

requeue_req:
	req = dev->rx_req;
	req->length = count;
	dev->rx_done = 0;
	ret = usb_ep_queue(dev->ep_out, req, GFP_ATOMIC);
	if (ret < 0) {
		r = -EIO;
		dev->error = 1;
		goto done;
	}

	ret = wait_event_interruptible(dev->read_wq, dev->rx_done);
	if (ret < 0) {
		dev->error = 1;
		r = ret;
		usb_ep_dequeue(dev->ep_out, req);
		goto done;
	}
	if (!dev->error) {
		/* a 0-length packet: throw it back and try again */
		if (req->actual == 0)
			goto requeue_req;
		xfer = (req->actual < count) ? req->actual : count;
		if (copy_to_user(buf, req->buf, xfer))
			r = -EFAULT;
		else
			r = xfer;
	} else {
		r = -EIO;
	}

done:
	_unlock(&dev->read_excl);
	return r;
}

static ssize_t adb_write(struct file *fp, const char __user *buf, size_t count, loff_t *pos)
{
	struct adb_dev *dev = fp->private_data;
	struct usb_request *req = NULL;
	int r = count, xfer;
	int ret;

	if (_lock(&dev->write_excl))
		return -EBUSY;

	while (count > 0) {
		if (dev->error) {
			r = -EIO;
			break;
		}
		req = NULL;
		ret = wait_event_interruptible(dev->write_wq,
				((req = req_get(dev, &dev->tx_idle)) || dev->error));
		if (ret < 0) {
			r = ret;
			break;
		}
		if (req) {
			xfer = count > BULK_BUFFER_SIZE ? BULK_BUFFER_SIZE : count;
			if (copy_from_user(req->buf, buf, xfer)) {
				r = -EFAULT;
				break;
			}
			req->length = xfer;
			ret = usb_ep_queue(dev->ep_in, req, GFP_ATOMIC);
			if (ret < 0) {
				dev->error = 1;
				r = -EIO;
				break;
			}
			buf += xfer;
			count -= xfer;
			req = NULL;	/* queued: do not put it back on exit */
		}
	}
	if (req)
		req_put(dev, &dev->tx_idle, req);

	_unlock(&dev->write_excl);
	return r;
}

static int adb_open(struct inode *ip, struct file *fp)
{
	if (!_adb_dev)
		return -ENODEV;
	if (_lock(&_adb_dev->open_excl))
		return -EBUSY;
	fp->private_data = _adb_dev;
	_adb_dev->error = 0;	/* clear the error latch */
	pr_info("g_hero_adb: adb_open\n");
	return 0;
}

static int adb_release(struct inode *ip, struct file *fp)
{
	pr_info("g_hero_adb: adb_release\n");
	_unlock(&_adb_dev->open_excl);
	return 0;
}

static const struct file_operations adb_fops = {
	.owner		= THIS_MODULE,
	.read		= adb_read,
	.write		= adb_write,
	.open		= adb_open,
	.release	= adb_release,
	.llseek		= noop_llseek,
};

static struct miscdevice adb_device = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "android_adb",
	.fops	= &adb_fops,
};

/* the stock adbd holds this open while adb is wanted; here adb is always on */
static int adb_enable_open(struct inode *ip, struct file *fp)
{
	if (atomic_inc_return(&adb_enable_excl) != 1) {
		atomic_dec(&adb_enable_excl);
		return -EBUSY;
	}
	pr_info("g_hero_adb: adb enabled by adbd\n");
	return 0;
}

static int adb_enable_release(struct inode *ip, struct file *fp)
{
	atomic_dec(&adb_enable_excl);
	return 0;
}

static const struct file_operations adb_enable_fops = {
	.owner		= THIS_MODULE,
	.open		= adb_enable_open,
	.release	= adb_enable_release,
	.llseek		= noop_llseek,
};

static struct miscdevice adb_enable_device = {
	.minor	= MISC_DYNAMIC_MINOR,
	.name	= "android_adb_enable",
	.fops	= &adb_enable_fops,
};

static int adb_function_bind(struct usb_configuration *c, struct usb_function *f)
{
	struct usb_composite_dev *cdev = c->cdev;
	struct adb_dev *dev = func_to_dev(f);
	int id, ret;

	dev->cdev = cdev;
	id = usb_interface_id(c, f);
	if (id < 0)
		return id;
	adb_interface_desc.bInterfaceNumber = id;

	ret = create_bulk_endpoints(dev, &adb_fullspeed_in_desc, &adb_fullspeed_out_desc);
	if (ret)
		return ret;

	if (gadget_is_dualspeed(cdev->gadget)) {
		adb_highspeed_in_desc.bEndpointAddress = adb_fullspeed_in_desc.bEndpointAddress;
		adb_highspeed_out_desc.bEndpointAddress = adb_fullspeed_out_desc.bEndpointAddress;
	}
	pr_info("g_hero_adb: %s speed, IN/%s OUT/%s\n",
		gadget_is_dualspeed(cdev->gadget) ? "dual" : "full",
		dev->ep_in->name, dev->ep_out->name);
	return 0;
}

static void adb_function_unbind(struct usb_configuration *c, struct usb_function *f)
{
	struct adb_dev *dev = func_to_dev(f);
	struct usb_request *req;

	dev->online = 0;
	dev->error = 1;
	adb_request_free(dev->rx_req, dev->ep_out);
	while ((req = req_get(dev, &dev->tx_idle)))
		adb_request_free(req, dev->ep_in);
	misc_deregister(&adb_device);
	misc_deregister(&adb_enable_device);
	kfree(_adb_dev);
	_adb_dev = NULL;
}

static void adb_function_disable(struct usb_function *f)
{
	struct adb_dev *dev = func_to_dev(f);

	dev->online = 0;
	dev->error = 1;
	usb_ep_disable(dev->ep_in);
	usb_ep_disable(dev->ep_out);
	wake_up(&dev->read_wq);		/* readers may be blocked waiting for us to go online */
	wake_up(&dev->write_wq);
}

static int adb_function_set_alt(struct usb_function *f, unsigned intf, unsigned alt)
{
	struct adb_dev *dev = func_to_dev(f);
	struct usb_composite_dev *cdev = f->config->cdev;
	int ret;

	if (dev->online)
		adb_function_disable(f);	/* re-configuration */
	ret = config_ep_by_speed(cdev->gadget, f, dev->ep_in);
	if (!ret)
		ret = usb_ep_enable(dev->ep_in);
	if (ret)
		return ret;
	ret = config_ep_by_speed(cdev->gadget, f, dev->ep_out);
	if (!ret)
		ret = usb_ep_enable(dev->ep_out);
	if (ret) {
		usb_ep_disable(dev->ep_in);
		return ret;
	}
	dev->error = 0;
	dev->online = 1;
	pr_info("g_hero_adb: online\n");
	wake_up(&dev->read_wq);
	return 0;
}

static int adb_bind_config(struct usb_configuration *c)
{
	struct adb_dev *dev;
	int ret;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;
	spin_lock_init(&dev->lock);
	init_waitqueue_head(&dev->read_wq);
	init_waitqueue_head(&dev->write_wq);
	atomic_set(&dev->open_excl, 0);
	atomic_set(&dev->read_excl, 0);
	atomic_set(&dev->write_excl, 0);
	INIT_LIST_HEAD(&dev->tx_idle);

	dev->cdev = c->cdev;
	dev->function.name = "adb";
	dev->function.fs_descriptors = fs_adb_descs;
	dev->function.hs_descriptors = hs_adb_descs;
	dev->function.bind = adb_function_bind;
	dev->function.unbind = adb_function_unbind;
	dev->function.set_alt = adb_function_set_alt;
	dev->function.disable = adb_function_disable;
	_adb_dev = dev;

	ret = misc_register(&adb_device);
	if (ret)
		goto err1;
	ret = misc_register(&adb_enable_device);
	if (ret)
		goto err2;
	ret = usb_add_function(c, &dev->function);
	if (ret)
		goto err3;
	if (fi_ecm) {	/* L9: a failure here leaves adb working (logged, not fatal) */
		f_ecm = usb_get_function(fi_ecm);
		if (IS_ERR(f_ecm)) {
			pr_err("g_hero_adb: ecm function: %ld (adb only)\n", PTR_ERR(f_ecm));
			f_ecm = NULL;
		} else if (usb_add_function(c, f_ecm)) {
			pr_err("g_hero_adb: ecm not added (adb only)\n");
			usb_put_function(f_ecm);
			f_ecm = NULL;
		}
	}
	return 0;

err3:
	misc_deregister(&adb_enable_device);
err2:
	misc_deregister(&adb_device);
err1:
	kfree(dev);
	_adb_dev = NULL;
	pr_err("g_hero_adb: adb function failed to initialize (%d)\n", ret);
	return ret;
}

/* ------------------------------------------------------------------ the gadget */

#define HERO_ADB_VENDOR_ID	0x0bb4	/* HTC: adb on the host knows it */
#define HERO_ADB_PRODUCT_ID	0x0c18	/* "6.18"; stock is 0c99, 3.4 is 0c34 */

static struct usb_device_descriptor device_desc = {
	.bLength		= sizeof(device_desc),
	.bDescriptorType	= USB_DT_DEVICE,
	.bcdUSB			= __constant_cpu_to_le16(0x0200),
	.bDeviceClass		= USB_CLASS_PER_INTERFACE,	/* MISC/IAD when ECM is on (bind) */
	.idVendor		= __constant_cpu_to_le16(HERO_ADB_VENDOR_ID),
	.idProduct		= __constant_cpu_to_le16(HERO_ADB_PRODUCT_ID),
	.bcdDevice		= __constant_cpu_to_le16(0x0618),
	.bNumConfigurations	= 1,
};

static char hero_serial[32] = "HERO-LTS";

enum { STR_MANUFACTURER, STR_PRODUCT, STR_SERIAL };
static struct usb_string strings_dev[] = {
	[STR_MANUFACTURER].s	= "HTC",
	[STR_PRODUCT].s		= "Hero (Linux 6.18 LTS, g_hero_adb)",
	[STR_SERIAL].s		= hero_serial,
	{ }
};
static struct usb_gadget_strings stringtab_dev = {
	.language	= 0x0409,
	.strings	= strings_dev,
};
static struct usb_gadget_strings *dev_strings[] = { &stringtab_dev, NULL };

static struct usb_configuration adb_config = {
	.label			= "adb",
	.bConfigurationValue	= 1,
	.bmAttributes		= USB_CONFIG_ATT_ONE | USB_CONFIG_ATT_SELFPOWER,
	.MaxPower		= 500,	/* mA */
};

/* HBOOT passes androidboot.serialno=: use it, so the host sees the phone's usual serial */
static void hero_adb_serial_from_cmdline(void)
{
	const char *p = strstr(saved_command_line, "androidboot.serialno=");
	int i;

	if (!p)
		return;
	p += strlen("androidboot.serialno=");
	for (i = 0; i < sizeof(hero_serial) - 1 && p[i] && p[i] != ' '; i++)
		hero_serial[i] = p[i];
	hero_serial[i] = 0;
}

static int hero_adb_bind(struct usb_composite_dev *cdev)
{
	int id, ret;

	hero_adb_serial_from_cmdline();

	id = usb_string_id(cdev);
	if (id < 0)
		return id;
	strings_dev[STR_MANUFACTURER].id = id;
	device_desc.iManufacturer = id;
	id = usb_string_id(cdev);
	if (id < 0)
		return id;
	strings_dev[STR_PRODUCT].id = id;
	device_desc.iProduct = id;
	id = usb_string_id(cdev);
	if (id < 0)
		return id;
	strings_dev[STR_SERIAL].id = id;
	device_desc.iSerialNumber = id;

	if (ecm) {
		struct f_ecm_opts *opts;

		fi_ecm = usb_get_function_instance("ecm");
		if (IS_ERR(fi_ecm)) {
			pr_err("g_hero_adb: no ecm function instance: %ld (adb only)\n", PTR_ERR(fi_ecm));
			fi_ecm = NULL;
		} else {
			opts = container_of(fi_ecm, struct f_ecm_opts, func_inst);
			gether_set_dev_addr(opts->net, dev_addr);
			gether_set_host_addr(opts->net, host_addr);
			/* the ECM function carries an IAD: the composite device class says so */
			device_desc.bDeviceClass = USB_CLASS_MISC;
			device_desc.bDeviceSubClass = 0x02;
			device_desc.bDeviceProtocol = 0x01;
		}
	}
	ret = usb_add_config(cdev, &adb_config, adb_bind_config);
	if (ret)
		return ret;
	pr_info("g_hero_adb: bound, %04x:%04x serial %s%s\n",
		HERO_ADB_VENDOR_ID, HERO_ADB_PRODUCT_ID, hero_serial, f_ecm ? ", + CDC-ECM usb0" : "");
	return 0;
}

static struct usb_composite_driver hero_adb_driver = {
	.name		= "g_hero_adb",
	.dev		= &device_desc,
	.strings	= dev_strings,
	.max_speed	= USB_SPEED_HIGH,
	.bind		= hero_adb_bind,
};

static int __init hero_adb_init(void)
{
	return usb_composite_probe(&hero_adb_driver);
}
late_initcall(hero_adb_init);	/* after the UDC (ci_hdrc_hero, deferred probes) */

static void __exit hero_adb_exit(void)
{
	usb_composite_unregister(&hero_adb_driver);
	if (f_ecm)
		usb_put_function(f_ecm);
	if (fi_ecm)
		usb_put_function_instance(fi_ecm);
}
module_exit(hero_adb_exit);

MODULE_DESCRIPTION("adb-only gadget for the HTC Hero (vendor f_adb ported to 3.4)");
MODULE_LICENSE("GPL");
