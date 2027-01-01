// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goodix GF5288 TEE fingerprint platform driver (ported for Linux 7.2)
 * Based on Goodix / HTC U12+ (ime) 4.9 driver.
 */

#define pr_fmt(fmt) "goodix_fp: " fmt

#include <linux/clk.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/irq.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/netlink.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/netlink.h>
#include <net/sock.h>

#define GF_DEV_NAME		"goodix_fp"
#define CHRD_DRIVER_NAME	"goodix_fp_spi"
#define CLASS_NAME		"goodix_fp"
#define N_SPI_MINORS		32
#define WAKELOCK_HOLD_TIME	2000

#define NETLINK_TEST		25
#define MAX_MSGSIZE		32
#define GF_NET_EVENT_IRQ	1
#define GF_NET_EVENT_FB_BLACK	2
#define GF_NET_EVENT_FB_UNBLACK	3

typedef enum gf_nav_event {
	GF_NAV_NONE = 0,
	GF_NAV_FINGER_UP,
	GF_NAV_FINGER_DOWN,
	GF_NAV_UP,
	GF_NAV_DOWN,
	GF_NAV_LEFT,
	GF_NAV_RIGHT,
	GF_NAV_CLICK,
	GF_NAV_HEAVY,
	GF_NAV_LONG_PRESS,
	GF_NAV_DOUBLE_CLICK,
} gf_nav_event_t;

typedef enum gf_key_event {
	GF_KEY_NONE = 0,
	GF_KEY_HOME,
	GF_KEY_POWER,
	GF_KEY_MENU,
	GF_KEY_BACK,
	GF_KEY_CAMERA,
} gf_key_event_t;

struct gf_key {
	enum gf_key_event key;
	uint32_t value;
};

struct gf_ioc_chip_info {
	unsigned char vendor_id;
	unsigned char mode;
	unsigned char operation;
	unsigned char reserved[5];
};

#define GF_IOC_MAGIC		'g'
#define GF_IOC_INIT		_IOR(GF_IOC_MAGIC, 0, uint8_t)
#define GF_IOC_EXIT		_IO(GF_IOC_MAGIC, 1)
#define GF_IOC_RESET		_IO(GF_IOC_MAGIC, 2)
#define GF_IOC_ENABLE_IRQ	_IO(GF_IOC_MAGIC, 3)
#define GF_IOC_DISABLE_IRQ	_IO(GF_IOC_MAGIC, 4)
#define GF_IOC_ENABLE_SPI_CLK	_IOW(GF_IOC_MAGIC, 5, uint32_t)
#define GF_IOC_DISABLE_SPI_CLK	_IO(GF_IOC_MAGIC, 6)
#define GF_IOC_ENABLE_POWER	_IO(GF_IOC_MAGIC, 7)
#define GF_IOC_DISABLE_POWER	_IO(GF_IOC_MAGIC, 8)
#define GF_IOC_INPUT_KEY_EVENT	_IOW(GF_IOC_MAGIC, 9, struct gf_key)
#define GF_IOC_ENTER_SLEEP_MODE	_IO(GF_IOC_MAGIC, 10)
#define GF_IOC_GET_FW_INFO	_IOR(GF_IOC_MAGIC, 11, uint8_t)
#define GF_IOC_REMOVE		_IO(GF_IOC_MAGIC, 12)
#define GF_IOC_CHIP_INFO	_IOW(GF_IOC_MAGIC, 13, struct gf_ioc_chip_info)
#define GF_IOC_NAV_EVENT	_IOW(GF_IOC_MAGIC, 14, gf_nav_event_t)
#define HTC_HAL_FOOTPRINT	_IOW(GF_IOC_MAGIC, 100, char)

struct gf_dev {
	dev_t devt;
	struct list_head device_entry;
	struct platform_device *pdev;
	struct gpio_desc *irq_gpiod;
	struct gpio_desc *reset_gpiod;
	struct gpio_desc *pwr_gpiod;
	struct gpio_desc *pwr1v8_gpiod;
	struct clk *se_clk;
	bool se_clk_enabled;
	struct pinctrl *pinctrl;
	struct pinctrl_state *reset_low;
	struct pinctrl_state *reset_high;
	struct pinctrl_state *irq_active;
	struct wakeup_source *ws;
	unsigned int users;
	int irq;
	bool irq_requested;
	bool irq_enabled;
	bool device_available;
};

static int gf_major;
static struct class *gf_class;
static DECLARE_BITMAP(minors, N_SPI_MINORS);
static LIST_HEAD(device_list);
static DEFINE_MUTEX(device_list_lock);
static struct gf_dev g_gf;

static struct sock *nl_sk;
static u32 nl_pid;

static void gf_sendnlmsg(char msg)
{
	struct sk_buff *skb;
	struct nlmsghdr *nlh;
	int ret;

	if (!nl_sk || !nl_pid)
		return;

	skb = alloc_skb(NLMSG_SPACE(MAX_MSGSIZE), GFP_KERNEL);
	if (!skb)
		return;

	nlh = nlmsg_put(skb, 0, 0, 0, MAX_MSGSIZE, 0);
	if (!nlh) {
		kfree_skb(skb);
		return;
	}

	NETLINK_CB(skb).portid = 0;
	NETLINK_CB(skb).dst_group = 0;
	memset(NLMSG_DATA(nlh), 0, MAX_MSGSIZE);
	memcpy(NLMSG_DATA(nlh), &msg, sizeof(msg));

	ret = netlink_unicast(nl_sk, skb, nl_pid, MSG_DONTWAIT);
	if (ret < 0)
		pr_debug("netlink_unicast failed: %d\n", ret);
}

void goodix_display_status(bool on)
{
	if (!g_gf.device_available)
		return;
	gf_sendnlmsg(on ? GF_NET_EVENT_FB_UNBLACK : GF_NET_EVENT_FB_BLACK);
}
EXPORT_SYMBOL_GPL(goodix_display_status);

static void gf_nl_data_ready(struct sk_buff *skb)
{
	struct nlmsghdr *nlh;

	if (skb->len >= NLMSG_SPACE(0)) {
		nlh = nlmsg_hdr(skb);
		nl_pid = nlh->nlmsg_pid;
		pr_debug("registered netlink pid=%u\n", nl_pid);
	}
}

static int gf_netlink_init(void)
{
	struct netlink_kernel_cfg cfg = {
		.input = gf_nl_data_ready,
	};

	nl_sk = netlink_kernel_create(&init_net, NETLINK_TEST, &cfg);
	if (!nl_sk) {
		pr_err("failed to create netlink socket %d\n", NETLINK_TEST);
		return -ENOMEM;
	}
	return 0;
}

static void gf_netlink_exit(void)
{
	if (nl_sk) {
		netlink_kernel_release(nl_sk);
		nl_sk = NULL;
	}
}

static void gf_enable_irq(struct gf_dev *gf_dev)
{
	if (!gf_dev->irq_requested || gf_dev->irq_enabled)
		return;
	enable_irq(gf_dev->irq);
	enable_irq_wake(gf_dev->irq);
	gf_dev->irq_enabled = true;
}

static void gf_disable_irq(struct gf_dev *gf_dev)
{
	if (!gf_dev->irq_requested || !gf_dev->irq_enabled)
		return;
	gf_dev->irq_enabled = false;
	disable_irq_wake(gf_dev->irq);
	disable_irq(gf_dev->irq);
}

static int gf_hw_reset(struct gf_dev *gf_dev, unsigned int delay_ms)
{
	if (gf_dev->pinctrl && gf_dev->reset_low && gf_dev->reset_high) {
		pinctrl_select_state(gf_dev->pinctrl, gf_dev->reset_low);
		mdelay(3);
		pinctrl_select_state(gf_dev->pinctrl, gf_dev->reset_high);
	} else if (gf_dev->reset_gpiod) {
		gpiod_direction_output(gf_dev->reset_gpiod, 0);
		mdelay(3);
		gpiod_set_value(gf_dev->reset_gpiod, 1);
	}
	if (delay_ms)
		mdelay(delay_ms);
	return 0;
}

static irqreturn_t gf_irq_handler(int irq, void *handle)
{
	struct gf_dev *gf_dev = handle;

	if (gf_dev->ws)
		__pm_wakeup_event(gf_dev->ws, WAKELOCK_HOLD_TIME);
	gf_sendnlmsg(GF_NET_EVENT_IRQ);
	return IRQ_HANDLED;
}

static int gf_irq_setup(struct gf_dev *gf_dev)
{
	int status;

	if (gf_dev->irq_requested) {
		gf_enable_irq(gf_dev);
		return 0;
	}

	gf_dev->irq = gpiod_to_irq(gf_dev->irq_gpiod);
	if (gf_dev->irq < 0) {
		pr_err("failed to map irq gpio: %d\n", gf_dev->irq);
		return gf_dev->irq;
	}

	status = request_threaded_irq(gf_dev->irq, NULL, gf_irq_handler,
				      IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				      "gf", gf_dev);
	if (status) {
		pr_err("failed to request IRQ %d: %d\n", gf_dev->irq, status);
		return status;
	}

	enable_irq_wake(gf_dev->irq);
	gf_dev->irq_requested = true;
	gf_dev->irq_enabled = true;
	return 0;
}

static void gf_irq_cleanup(struct gf_dev *gf_dev)
{
	if (!gf_dev->irq_requested)
		return;
	gf_disable_irq(gf_dev);
	free_irq(gf_dev->irq, gf_dev);
	gf_dev->irq_requested = false;
}

static long gf_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gf_dev *gf_dev = filp->private_data;
	struct gf_ioc_chip_info info;
	u8 netlink_route = NETLINK_TEST;
	int retval = 0;

	if (_IOC_TYPE(cmd) != GF_IOC_MAGIC)
		return -ENODEV;

	switch (cmd) {
	case GF_IOC_INIT:
		if (copy_to_user((void __user *)arg, &netlink_route,
				 sizeof(netlink_route)))
			retval = -EFAULT;
		break;
	case GF_IOC_EXIT:
		break;
	case GF_IOC_DISABLE_IRQ:
		gf_disable_irq(gf_dev);
		break;
	case GF_IOC_ENABLE_IRQ:
		gf_enable_irq(gf_dev);
		break;
	case GF_IOC_RESET:
		pr_info("GF_IOC_RESET\n");
		gf_hw_reset(gf_dev, 3);
		break;
	case GF_IOC_INPUT_KEY_EVENT:
	case GF_IOC_NAV_EVENT:
		/* HTC uses /dev/uinput in HAL instead of kernel input device */
		break;
	case GF_IOC_ENABLE_SPI_CLK:
	case GF_IOC_DISABLE_SPI_CLK:
	case GF_IOC_ENTER_SLEEP_MODE:
	case GF_IOC_GET_FW_INFO:
		break;
	case GF_IOC_ENABLE_POWER:
		if (!gf_dev->device_available) {
			if (gf_dev->pwr_gpiod)
				gpiod_set_value_cansleep(gf_dev->pwr_gpiod, 1);
			msleep(10);
			gf_dev->device_available = true;
		}
		break;
	case GF_IOC_DISABLE_POWER:
		gf_dev->device_available = false;
		break;
	case GF_IOC_REMOVE:
		gf_irq_cleanup(gf_dev);
		break;
	case GF_IOC_CHIP_INFO:
		if (copy_from_user(&info, (void __user *)arg, sizeof(info))) {
			retval = -EFAULT;
			break;
		}
		pr_info("chip_info: vendor_id=0x%x mode=0x%x op=0x%x\n",
			info.vendor_id, info.mode, info.operation);
		break;
	case HTC_HAL_FOOTPRINT:
		break;
	default:
		pr_warn("unsupported ioctl cmd 0x%x\n", cmd);
		break;
	}

	return retval;
}

#ifdef CONFIG_COMPAT
static long gf_compat_ioctl(struct file *filp, unsigned int cmd,
			    unsigned long arg)
{
	return gf_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static int gf_open(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf_dev = NULL;
	int status = -ENXIO;

	mutex_lock(&device_list_lock);
	list_for_each_entry(gf_dev, &device_list, device_entry) {
		if (gf_dev->devt == inode->i_rdev) {
			status = 0;
			break;
		}
	}

	if (status == 0) {
		gf_dev->users++;
		filp->private_data = gf_dev;
		nonseekable_open(inode, filp);
		if (gf_dev->users == 1) {
			status = gf_irq_setup(gf_dev);
			if (status) {
				gf_dev->users--;
				goto out;
			}
		}
		gf_dev->device_available = true;
		pr_info("opened /dev/%s (irq=%d)\n", GF_DEV_NAME, gf_dev->irq);
	}
out:
	mutex_unlock(&device_list_lock);
	return status;
}

static int gf_release(struct inode *inode, struct file *filp)
{
	struct gf_dev *gf_dev = filp->private_data;

	mutex_lock(&device_list_lock);
	filp->private_data = NULL;
	if (gf_dev && gf_dev->users > 0) {
		gf_dev->users--;
		if (gf_dev->users == 0) {
			gf_disable_irq(gf_dev);
			gf_dev->device_available = false;
			pr_info("closed /dev/%s\n", GF_DEV_NAME);
		}
	}
	mutex_unlock(&device_list_lock);
	return 0;
}

static const struct file_operations gf_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = gf_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = gf_compat_ioctl,
#endif
	.open = gf_open,
	.release = gf_release,
};

static int gf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gf_dev *gf_dev = &g_gf;
	unsigned long minor;
	struct device *cdev;
	int status;

	memset(gf_dev, 0, sizeof(*gf_dev));
	INIT_LIST_HEAD(&gf_dev->device_entry);
	gf_dev->pdev = pdev;

	gf_dev->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(gf_dev->pinctrl)) {
		gf_dev->irq_active = pinctrl_lookup_state(gf_dev->pinctrl,
							  "fpc1020_irq_active");
		gf_dev->reset_low = pinctrl_lookup_state(gf_dev->pinctrl,
							 "goodix_reset_low");
		gf_dev->reset_high = pinctrl_lookup_state(gf_dev->pinctrl,
							  "goodix_reset_high");
		if (IS_ERR(gf_dev->irq_active))
			gf_dev->irq_active = NULL;
		if (IS_ERR(gf_dev->reset_low))
			gf_dev->reset_low = NULL;
		if (IS_ERR(gf_dev->reset_high))
			gf_dev->reset_high = NULL;
		if (gf_dev->irq_active)
			pinctrl_select_state(gf_dev->pinctrl, gf_dev->irq_active);
		if (gf_dev->reset_low)
			pinctrl_select_state(gf_dev->pinctrl, gf_dev->reset_low);
	} else {
		gf_dev->pinctrl = NULL;
	}

	gf_dev->pwr1v8_gpiod = devm_gpiod_get_optional(dev, "pwr1v8", GPIOD_OUT_HIGH);
	if (IS_ERR(gf_dev->pwr1v8_gpiod))
		return dev_err_probe(dev, PTR_ERR(gf_dev->pwr1v8_gpiod),
				     "failed to get pwr1v8 gpio\n");

	gf_dev->pwr_gpiod = devm_gpiod_get_optional(dev, "pwr", GPIOD_OUT_HIGH);
	if (IS_ERR(gf_dev->pwr_gpiod))
		return dev_err_probe(dev, PTR_ERR(gf_dev->pwr_gpiod),
				     "failed to get pwr gpio\n");

	gf_dev->se_clk = devm_clk_get_optional(dev, "se");
	if (IS_ERR(gf_dev->se_clk))
		return dev_err_probe(dev, PTR_ERR(gf_dev->se_clk),
				     "failed to get se clock\n");
	if (gf_dev->se_clk) {
		status = clk_prepare_enable(gf_dev->se_clk);
		if (status)
			return dev_err_probe(dev, status,
					     "failed to enable se clock\n");
		gf_dev->se_clk_enabled = true;
	}

	gf_dev->reset_gpiod = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(gf_dev->reset_gpiod))
		return dev_err_probe(dev, PTR_ERR(gf_dev->reset_gpiod),
				     "failed to get reset gpio\n");

	gf_dev->irq_gpiod = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(gf_dev->irq_gpiod))
		return dev_err_probe(dev, PTR_ERR(gf_dev->irq_gpiod),
				     "failed to get irq gpio\n");

	gf_dev->ws = wakeup_source_register(dev, "fp_wakelock");

	mutex_lock(&device_list_lock);
	minor = find_first_zero_bit(minors, N_SPI_MINORS);
	if (minor >= N_SPI_MINORS) {
		mutex_unlock(&device_list_lock);
		wakeup_source_unregister(gf_dev->ws);
		return -ENODEV;
	}
	gf_dev->devt = MKDEV(gf_major, minor);
	cdev = device_create(gf_class, dev, gf_dev->devt, gf_dev, GF_DEV_NAME);
	status = PTR_ERR_OR_ZERO(cdev);
	if (status == 0) {
		set_bit(minor, minors);
		list_add(&gf_dev->device_entry, &device_list);
	} else {
		gf_dev->devt = 0;
		wakeup_source_unregister(gf_dev->ws);
	}
	mutex_unlock(&device_list_lock);

	if (status == 0)
		dev_info(dev, "Goodix GF5288 probed (/dev/%s, 3V3 enabled)\n",
			 GF_DEV_NAME);

	return status;
}

static void gf_remove(struct platform_device *pdev)
{
	struct gf_dev *gf_dev = &g_gf;

	gf_irq_cleanup(gf_dev);
	wakeup_source_unregister(gf_dev->ws);

	mutex_lock(&device_list_lock);
	if (gf_dev->devt) {
		list_del(&gf_dev->device_entry);
		device_destroy(gf_class, gf_dev->devt);
		clear_bit(MINOR(gf_dev->devt), minors);
		gf_dev->devt = 0;
	}
	mutex_unlock(&device_list_lock);
}

static const struct of_device_id gf_of_match[] = {
	{ .compatible = "goodix,fingerprint" },
	{}
};
MODULE_DEVICE_TABLE(of, gf_of_match);

static int gf_suspend(struct device *dev)
{
	struct gf_dev *gf_dev = &g_gf;

	if (gf_dev->se_clk && gf_dev->se_clk_enabled) {
		clk_disable_unprepare(gf_dev->se_clk);
		gf_dev->se_clk_enabled = false;
	}
	return 0;
}

static int gf_resume(struct device *dev)
{
	struct gf_dev *gf_dev = &g_gf;

	if (gf_dev->se_clk && !gf_dev->se_clk_enabled) {
		if (!clk_prepare_enable(gf_dev->se_clk))
			gf_dev->se_clk_enabled = true;
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gf_pm_ops, gf_suspend, gf_resume);

static struct platform_driver gf_driver = {
	.driver = {
		.name = GF_DEV_NAME,
		.of_match_table = gf_of_match,
		.pm = pm_sleep_ptr(&gf_pm_ops),
	},
	.probe = gf_probe,
	.remove = gf_remove,
};

static int __init gf_init(void)
{
	int status;

	status = register_chrdev(0, CHRD_DRIVER_NAME, &gf_fops);
	if (status < 0)
		return status;
	gf_major = status;

	gf_class = class_create(CLASS_NAME);
	if (IS_ERR(gf_class)) {
		status = PTR_ERR(gf_class);
		unregister_chrdev(gf_major, CHRD_DRIVER_NAME);
		return status;
	}

	status = gf_netlink_init();
	if (status) {
		class_destroy(gf_class);
		unregister_chrdev(gf_major, CHRD_DRIVER_NAME);
		return status;
	}

	status = platform_driver_register(&gf_driver);
	if (status) {
		gf_netlink_exit();
		class_destroy(gf_class);
		unregister_chrdev(gf_major, CHRD_DRIVER_NAME);
		return status;
	}

	return 0;
}
module_init(gf_init);

static void __exit gf_exit(void)
{
	platform_driver_unregister(&gf_driver);
	gf_netlink_exit();
	class_destroy(gf_class);
	unregister_chrdev(gf_major, CHRD_DRIVER_NAME);
}
module_exit(gf_exit);

MODULE_DESCRIPTION("Goodix GF5288 TEE fingerprint platform driver");
MODULE_LICENSE("GPL");
