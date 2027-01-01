// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP PN553 / PN544 I2C NFC misc driver for HTC U12+ (SDM845) on Linux 7.3
 * Exposes /dev/pn544 with standard Qualcomm/NXP NQ-NCI ioctls.
 */

#define pr_fmt(fmt) "pn553_htc: " fmt

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/pm_wakeup.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define NFC_MAGIC			0xE9
#define NFC_SET_PWR			_IOW(NFC_MAGIC, 0x01, unsigned int)
#define ESE_SET_PWR			_IOW(NFC_MAGIC, 0x02, unsigned int)
#define ESE_GET_PWR			_IOR(NFC_MAGIC, 0x03, unsigned int)
#define SET_RX_BLOCK			_IOW(NFC_MAGIC, 0x04, unsigned int)
#define SET_EMULATOR_TEST_POINT		_IOW(NFC_MAGIC, 0x05, unsigned int)
#define NFCC_GET_INFO			_IOW(NFC_MAGIC, 0x09, unsigned int)
#define NFCC_INITIAL_CORE_RESET_NTF	_IOW(NFC_MAGIC, 0x10, unsigned int)

#define MAX_BUFFER_SIZE			512
#define NCI_HEADER_LEN			3

struct pn553_dev {
	struct i2c_client *client;
	struct miscdevice misc;
	struct mutex read_mutex;
	wait_queue_head_t read_wq;
	struct gpio_desc *irq_gpiod;
	struct gpio_desc *ven_gpiod;
	struct gpio_desc *firm_gpiod;
	struct gpio_desc *esepwr_gpiod;
	struct regulator *vdd_reg;
	struct clk *ref_clk;
	bool clk_enabled;
	int irq;
	bool irq_enabled;
	bool irq_wake_up;
	spinlock_t irq_lock;
	unsigned int ese_state;
	u8 kbuf[MAX_BUFFER_SIZE];
};

static void pn553_disable_irq_nosync(struct pn553_dev *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->irq_lock, flags);
	if (dev->irq_enabled) {
		disable_irq_nosync(dev->irq);
		dev->irq_enabled = false;
	}
	spin_unlock_irqrestore(&dev->irq_lock, flags);
}

static void pn553_enable_irq(struct pn553_dev *dev)
{
	unsigned long flags;

	spin_lock_irqsave(&dev->irq_lock, flags);
	if (!dev->irq_enabled) {
		dev->irq_enabled = true;
		enable_irq(dev->irq);
	}
	spin_unlock_irqrestore(&dev->irq_lock, flags);
}

static irqreturn_t pn553_irq_handler(int irq, void *data)
{
	struct pn553_dev *dev = data;

	if (device_may_wakeup(&dev->client->dev))
		pm_wakeup_event(&dev->client->dev, 2000);

	pn553_disable_irq_nosync(dev);
	wake_up(&dev->read_wq);
	return IRQ_HANDLED;
}

static ssize_t pn553_read(struct file *filp, char __user *buf,
			  size_t count, loff_t *offset)
{
	struct pn553_dev *dev = container_of(filp->private_data,
					     struct pn553_dev, misc);
	int ret;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	mutex_lock(&dev->read_mutex);

	if (!gpiod_get_value(dev->irq_gpiod)) {
		if (filp->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto out;
		}
		pn553_enable_irq(dev);
		ret = wait_event_interruptible(dev->read_wq,
					       gpiod_get_value(dev->irq_gpiod));
		pn553_disable_irq_nosync(dev);
		if (ret)
			goto out;
	}

	ret = i2c_master_recv(dev->client, dev->kbuf, count);
	if (ret < 0) {
		pr_err("i2c_master_recv failed: %d\n", ret);
		goto out;
	}
	if (ret > count) {
		ret = -EIO;
		goto out;
	}

	if (copy_to_user(buf, dev->kbuf, ret)) {
		ret = -EFAULT;
		goto out;
	}

out:
	mutex_unlock(&dev->read_mutex);
	return ret;
}

static ssize_t pn553_write(struct file *filp, const char __user *buf,
			   size_t count, loff_t *offset)
{
	struct pn553_dev *dev = container_of(filp->private_data,
					     struct pn553_dev, misc);
	u8 tmp[MAX_BUFFER_SIZE];
	int ret;

	if (count > MAX_BUFFER_SIZE)
		count = MAX_BUFFER_SIZE;

	if (copy_from_user(tmp, buf, count))
		return -EFAULT;

	ret = i2c_master_send(dev->client, tmp, count);
	if (ret != count) {
		pr_err("i2c_master_send failed: %d (expected %zu)\n", ret, count);
		return -EIO;
	}
	return ret;
}

static long pn553_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct pn553_dev *dev = container_of(filp->private_data,
					     struct pn553_dev, misc);

	switch (cmd) {
	case NFC_SET_PWR:
		if (arg == 2) {
			/* Power on with firmware download */
			if (dev->ref_clk && !dev->clk_enabled) {
				if (!clk_prepare_enable(dev->ref_clk))
					dev->clk_enabled = true;
			}
			gpiod_set_value_cansleep(dev->ven_gpiod, 1);
			if (dev->firm_gpiod)
				gpiod_set_value_cansleep(dev->firm_gpiod, 1);
			msleep(10);
			gpiod_set_value_cansleep(dev->ven_gpiod, 0);
			msleep(50);
			gpiod_set_value_cansleep(dev->ven_gpiod, 1);
			msleep(10);
		} else if (arg == 1) {
			/* Power on normal */
			if (dev->ref_clk && !dev->clk_enabled) {
				if (!clk_prepare_enable(dev->ref_clk))
					dev->clk_enabled = true;
			}
			if (dev->firm_gpiod)
				gpiod_set_value_cansleep(dev->firm_gpiod, 0);
			gpiod_set_value_cansleep(dev->ven_gpiod, 1);
			msleep(10);
		} else if (arg == 0) {
			/* Power off */
			if (dev->firm_gpiod)
				gpiod_set_value_cansleep(dev->firm_gpiod, 0);
			gpiod_set_value_cansleep(dev->ven_gpiod, 0);
			msleep(50);
			if (dev->ref_clk && dev->clk_enabled) {
				clk_disable_unprepare(dev->ref_clk);
				dev->clk_enabled = false;
			}
		}
		return 0;
	case ESE_SET_PWR:
		if (dev->esepwr_gpiod)
			gpiod_set_value_cansleep(dev->esepwr_gpiod, arg ? 1 : 0);
		dev->ese_state = arg ? 1 : 0;
		return 0;
	case ESE_GET_PWR:
		return dev->ese_state;
	case NFCC_GET_INFO:
	case SET_RX_BLOCK:
	case SET_EMULATOR_TEST_POINT:
	case NFCC_INITIAL_CORE_RESET_NTF:
		return 0;
	default:
		return -EINVAL;
	}
}

static int pn553_open(struct inode *inode, struct file *filp)
{
	return 0;
}

static const struct file_operations pn553_fops = {
	.owner		= THIS_MODULE,
	.llseek		= noop_llseek,
	.read		= pn553_read,
	.write		= pn553_write,
	.open		= pn553_open,
	.unlocked_ioctl	= pn553_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static int pn553_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct pn553_dev *nfc;
	int ret;

	nfc = devm_kzalloc(dev, sizeof(*nfc), GFP_KERNEL);
	if (!nfc)
		return -ENOMEM;

	nfc->client = client;
	mutex_init(&nfc->read_mutex);
	init_waitqueue_head(&nfc->read_wq);
	spin_lock_init(&nfc->irq_lock);

	nfc->irq_gpiod = devm_gpiod_get(dev, "nq-irq", GPIOD_IN);
	if (IS_ERR(nfc->irq_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->irq_gpiod),
				     "failed to get nq-irq gpio\n");

	nfc->ven_gpiod = devm_gpiod_get(dev, "nq-ven", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->ven_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->ven_gpiod),
				     "failed to get nq-ven gpio\n");

	nfc->firm_gpiod = devm_gpiod_get_optional(dev, "nq-firm", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->firm_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->firm_gpiod),
				     "failed to get nq-firm gpio\n");

	nfc->esepwr_gpiod = devm_gpiod_get_optional(dev, "nq-esepwr", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->esepwr_gpiod))
		return dev_err_probe(dev, PTR_ERR(nfc->esepwr_gpiod),
				     "failed to get nq-esepwr gpio\n");

	nfc->vdd_reg = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(nfc->vdd_reg)) {
		if (PTR_ERR(nfc->vdd_reg) == -ENODEV)
			nfc->vdd_reg = NULL;
		else
			return dev_err_probe(dev, PTR_ERR(nfc->vdd_reg),
					     "failed to get vdd regulator\n");
	}
	if (nfc->vdd_reg) {
		ret = regulator_enable(nfc->vdd_reg);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable vdd regulator\n");
	}

	nfc->ref_clk = devm_clk_get_optional(dev, "ref_clk");
	if (IS_ERR(nfc->ref_clk))
		return dev_err_probe(dev, PTR_ERR(nfc->ref_clk),
				     "failed to get ref_clk\n");

	nfc->irq = gpiod_to_irq(nfc->irq_gpiod);
	if (nfc->irq < 0)
		return nfc->irq;

	nfc->irq_enabled = true;
	ret = devm_request_irq(dev, nfc->irq, pn553_irq_handler,
			       IRQF_TRIGGER_HIGH, "pn544_irq", nfc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");
	pn553_disable_irq_nosync(nfc);

	nfc->misc.minor = MISC_DYNAMIC_MINOR;
	nfc->misc.name = "pn544";
	nfc->misc.fops = &pn553_fops;
	nfc->misc.parent = dev;

	ret = misc_register(&nfc->misc);
	if (ret)
		return dev_err_probe(dev, ret, "misc_register failed\n");

	device_init_wakeup(dev, true);
	i2c_set_clientdata(client, nfc);
	pr_info("registered /dev/pn544 at i2c 0x%02x (irq=%d)\n",
		client->addr, nfc->irq);
	return 0;
}

static void pn553_remove(struct i2c_client *client)
{
	struct pn553_dev *nfc = i2c_get_clientdata(client);

	if (nfc->ref_clk && nfc->clk_enabled) {
		clk_disable_unprepare(nfc->ref_clk);
		nfc->clk_enabled = false;
	}
	if (nfc->vdd_reg)
		regulator_disable(nfc->vdd_reg);
	misc_deregister(&nfc->misc);
}

static const struct of_device_id pn553_of_match[] = {
	{ .compatible = "nxp,pn553-nfc" },
	{ }
};
MODULE_DEVICE_TABLE(of, pn553_of_match);

static const struct i2c_device_id pn553_id[] = {
	{ "pn544", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, pn553_id);

static int pn553_suspend(struct device *dev)
{
	struct pn553_dev *nfc = dev_get_drvdata(dev);

	if (nfc && device_may_wakeup(dev) && nfc->irq_enabled) {
		if (!enable_irq_wake(nfc->irq))
			nfc->irq_wake_up = true;
	}
	return 0;
}

static int pn553_resume(struct device *dev)
{
	struct pn553_dev *nfc = dev_get_drvdata(dev);

	if (nfc && nfc->irq_wake_up) {
		if (!disable_irq_wake(nfc->irq))
			nfc->irq_wake_up = false;
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pn553_pm_ops, pn553_suspend, pn553_resume);

static struct i2c_driver pn553_driver = {
	.driver = {
		.name = "pn553-htc",
		.of_match_table = pn553_of_match,
		.pm = pm_sleep_ptr(&pn553_pm_ops),
	},
	.probe = pn553_probe,
	.remove = pn553_remove,
	.id_table = pn553_id,
};

module_i2c_driver(pn553_driver);

MODULE_DESCRIPTION("NXP PN553/PN544 NFC driver for HTC U12+");
MODULE_LICENSE("GPL");
