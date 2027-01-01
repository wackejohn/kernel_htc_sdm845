// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2011-2016 Synaptics Incorporated
 * Copyright (c) 2011 Unixphere
 */

#include <linux/i2c.h>
#include <linux/rmi.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/nanohub_htc.h>
#include <linux/regulator/consumer.h>
#include <linux/gpio/consumer.h>
#include "rmi_driver.h"

#define BUFFER_SIZE_INCREMENT 32

/**
 * struct rmi_i2c_xport - stores information for i2c communication
 *
 * @xport: The transport interface structure
 * @client: The I2C client device structure
 *
 * @page_mutex: Locks current page to avoid changing pages in unexpected ways.
 * @page: Keeps track of the current virtual page
 *
 * @tx_buf: Buffer used for transmitting data to the sensor over i2c.
 * @tx_buf_size: Size of the buffer
 *
 * @supplies: Array of voltage regulators
 * @startup_delay: Milliseconds to pause after powering up the regulators
 * @reset_gpio: GPIO descriptor for the reset line
 * @reset_delay_ms: Milliseconds to delay after deasserting reset
 */
struct rmi_i2c_xport {
	struct rmi_transport_dev xport;
	struct i2c_client *client;

	struct mutex page_mutex;
	int page;

	u8 *tx_buf;
	size_t tx_buf_size;

	struct regulator_bulk_data supplies[2];
	u32 startup_delay;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *switch_gpio;
	u32 reset_delay_ms;
	u16 f51_ctrl_base;
	bool switched_to_mcu;
};

static DEFINE_MUTEX(rmi_htc_switch_lock);
static struct rmi_i2c_xport *g_rmi_i2c_xport;

#define RMI_PAGE_SELECT_REGISTER 0xff
#define RMI_I2C_PAGE(addr) (((addr) >> 8) & 0xff)

/*
 * rmi_set_page - Set RMI page
 * @xport: The pointer to the rmi_transport_dev struct
 * @page: The new page address.
 *
 * RMI devices have 16-bit addressing, but some of the transport
 * implementations (like SMBus) only have 8-bit addressing. So RMI implements
 * a page address at 0xff of every page so we can reliable page addresses
 * every 256 registers.
 *
 * The page_mutex lock must be held when this function is entered.
 *
 * Returns zero on success, non-zero on failure.
 */
static int rmi_set_page(struct rmi_i2c_xport *rmi_i2c, u8 page)
{
	struct i2c_client *client = rmi_i2c->client;
	u8 txbuf[2] = {RMI_PAGE_SELECT_REGISTER, page};
	int retval;

	retval = i2c_master_send(client, txbuf, sizeof(txbuf));
	if (retval != sizeof(txbuf)) {
		dev_err(&client->dev,
			"%s: set page failed: %d.", __func__, retval);
		return (retval < 0) ? retval : -EIO;
	}

	rmi_i2c->page = page;
	return 0;
}

static int rmi_i2c_write_block(struct rmi_transport_dev *xport, u16 addr,
			       const void *buf, size_t len)
{
	struct rmi_i2c_xport *rmi_i2c =
		container_of(xport, struct rmi_i2c_xport, xport);
	struct i2c_client *client = rmi_i2c->client;
	size_t tx_size = len + 1;
	int retval;

	mutex_lock(&rmi_i2c->page_mutex);

	if (!rmi_i2c->tx_buf || rmi_i2c->tx_buf_size < tx_size) {
		if (rmi_i2c->tx_buf)
			devm_kfree(&client->dev, rmi_i2c->tx_buf);
		rmi_i2c->tx_buf_size = tx_size + BUFFER_SIZE_INCREMENT;
		rmi_i2c->tx_buf = devm_kzalloc(&client->dev,
					       rmi_i2c->tx_buf_size,
					       GFP_KERNEL);
		if (!rmi_i2c->tx_buf) {
			rmi_i2c->tx_buf_size = 0;
			retval = -ENOMEM;
			goto exit;
		}
	}

	rmi_i2c->tx_buf[0] = addr & 0xff;
	memcpy(rmi_i2c->tx_buf + 1, buf, len);

	if (RMI_I2C_PAGE(addr) != rmi_i2c->page) {
		retval = rmi_set_page(rmi_i2c, RMI_I2C_PAGE(addr));
		if (retval)
			goto exit;
	}

	retval = i2c_master_send(client, rmi_i2c->tx_buf, tx_size);
	if (retval == tx_size)
		retval = 0;
	else if (retval >= 0)
		retval = -EIO;

exit:
	rmi_dbg(RMI_DEBUG_XPORT, &client->dev,
		"write %zd bytes at %#06x: %d (%*ph)\n",
		len, addr, retval, (int)len, buf);

	mutex_unlock(&rmi_i2c->page_mutex);
	return retval;
}

static int rmi_i2c_read_block(struct rmi_transport_dev *xport, u16 addr,
			      void *buf, size_t len)
{
	struct rmi_i2c_xport *rmi_i2c =
		container_of(xport, struct rmi_i2c_xport, xport);
	struct i2c_client *client = rmi_i2c->client;
	u8 addr_offset = addr & 0xff;
	int retval;
	struct i2c_msg msgs[] = {
		{
			.addr	= client->addr,
			.len	= sizeof(addr_offset),
			.buf	= &addr_offset,
		},
		{
			.addr	= client->addr,
			.flags	= I2C_M_RD,
			.len	= len,
			.buf	= buf,
		},
	};

	mutex_lock(&rmi_i2c->page_mutex);

	if (RMI_I2C_PAGE(addr) != rmi_i2c->page) {
		retval = rmi_set_page(rmi_i2c, RMI_I2C_PAGE(addr));
		if (retval)
			goto exit;
	}

	retval = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (retval == ARRAY_SIZE(msgs))
		retval = 0; /* success */
	else if (retval >= 0)
		retval = -EIO;

exit:
	rmi_dbg(RMI_DEBUG_XPORT, &client->dev,
		"read %zd bytes at %#06x: %d (%*ph)\n",
		len, addr, retval, (int)len, buf);

	mutex_unlock(&rmi_i2c->page_mutex);
	return retval;
}

static const struct rmi_transport_ops rmi_i2c_ops = {
	.write_block	= rmi_i2c_write_block,
	.read_block	= rmi_i2c_read_block,
};

#ifdef CONFIG_OF
static const struct of_device_id rmi_i2c_of_match[] = {
	{ .compatible = "syna,rmi4-i2c" },
	{},
};
MODULE_DEVICE_TABLE(of, rmi_i2c_of_match);
#endif

static void rmi_i2c_regulator_bulk_disable(void *data)
{
	struct rmi_i2c_xport *rmi_i2c = data;

	regulator_bulk_disable(ARRAY_SIZE(rmi_i2c->supplies),
			       rmi_i2c->supplies);
}

static void rmi_i2c_unregister_transport(void *data)
{
	struct rmi_i2c_xport *rmi_i2c = data;

	mutex_lock(&rmi_htc_switch_lock);
	if (g_rmi_i2c_xport == rmi_i2c)
		g_rmi_i2c_xport = NULL;
	mutex_unlock(&rmi_htc_switch_lock);

	rmi_unregister_transport_device(&rmi_i2c->xport);
}

static int rmi_i2c_find_f51_cb(struct rmi_device *rmi_dev, void *ctx,
			       const struct pdt_entry *pdt)
{
	u16 *f51_ctrl = ctx;

	if (pdt->function_number == 0x51) {
		*f51_ctrl = pdt->page_start + pdt->control_base_addr;
		return RMI_SCAN_DONE;
	}
	return RMI_SCAN_CONTINUE;
}

/*
 * HTC U12+ Motion Launch: hand TD4353 touch I2C bus over to STM32L4 Nanohub
 * MCU on display off, and reclaim it on display on (matching stock
 * synaptics_dsx_core.c + dsi_status_detect sequence).
 */
void rmi_i2c_htc_prepare_off(void)
{
	struct rmi_i2c_xport *rmi_i2c;
	struct rmi_device *rmi_dev;
	u8 pmic_off = 0;

	mutex_lock(&rmi_htc_switch_lock);
	rmi_i2c = g_rmi_i2c_xport;
	if (!rmi_i2c || !rmi_i2c->switch_gpio || rmi_i2c->switched_to_mcu) {
		mutex_unlock(&rmi_htc_switch_lock);
		return;
	}

	rmi_dev = rmi_i2c->xport.rmi_dev;
	if (rmi_dev) {
		if (rmi_i2c->f51_ctrl_base) {
			rmi_write_block(rmi_dev, rmi_i2c->f51_ctrl_base + 0x0b,
					&pmic_off, sizeof(pmic_off));
			msleep(250);
		}
		rmi_disable_irq(rmi_dev, false);
		rmi_f12_set_wakeup_gesture(rmi_dev, true);
		msleep(50);
		rmi_driver_suspend(rmi_dev, false);
		msleep(5);
	}

	if (rmi_i2c->reset_gpio)
		gpiod_direction_input(rmi_i2c->reset_gpio);

	gpiod_set_value_cansleep(rmi_i2c->switch_gpio, 1);
	rmi_i2c->switched_to_mcu = true;
	dev_info(&rmi_i2c->client->dev, "[SensorHub] Switch touch i2c to MCU\n");

#ifdef CONFIG_NANOHUB_AOD
	nanohub_tp_mode(LCD_MODE_U0);
#endif
	nanohub_tp_status(NANOHUB_TP_SWITCH_MCU_NORMAL);

	mutex_unlock(&rmi_htc_switch_lock);
}
EXPORT_SYMBOL_GPL(rmi_i2c_htc_prepare_off);

void rmi_i2c_htc_early_on(void)
{
	struct rmi_i2c_xport *rmi_i2c;

	mutex_lock(&rmi_htc_switch_lock);
	rmi_i2c = g_rmi_i2c_xport;
	if (!rmi_i2c || !rmi_i2c->switch_gpio) {
		mutex_unlock(&rmi_htc_switch_lock);
		return;
	}

	if (rmi_i2c->switched_to_mcu) {
		nanohub_tp_status(NANOHUB_TP_SWITCH_AP);
#ifdef CONFIG_NANOHUB_AOD
		nanohub_tp_mode(LCD_MODE_U0);
#endif
		gpiod_set_value_cansleep(rmi_i2c->switch_gpio, 0);
		rmi_i2c->switched_to_mcu = false;
		dev_info(&rmi_i2c->client->dev, "[SensorHub] Switch touch i2c to CPU\n");
	}

	if (rmi_i2c->reset_gpio) {
		gpiod_direction_output(rmi_i2c->reset_gpio, 1);
		msleep(2);
		gpiod_set_value_cansleep(rmi_i2c->reset_gpio, 0);
		msleep(2);
	}

	mutex_unlock(&rmi_htc_switch_lock);
}
EXPORT_SYMBOL_GPL(rmi_i2c_htc_early_on);

void rmi_i2c_htc_late_on(void)
{
	struct rmi_i2c_xport *rmi_i2c;
	struct rmi_device *rmi_dev;
	int i, ret;

	mutex_lock(&rmi_htc_switch_lock);
	rmi_i2c = g_rmi_i2c_xport;
	if (!rmi_i2c || !rmi_i2c->switch_gpio || rmi_i2c->switched_to_mcu) {
		mutex_unlock(&rmi_htc_switch_lock);
		return;
	}

	rmi_dev = rmi_i2c->xport.rmi_dev;
	if (rmi_dev) {
		mutex_lock(&rmi_i2c->page_mutex);
		rmi_i2c->page = -1;
		for (i = 0; i < 10; i++) {
			ret = rmi_set_page(rmi_i2c, 0);
			if (!ret)
				break;
			msleep(10);
		}
		mutex_unlock(&rmi_i2c->page_mutex);

		if (rmi_dev->driver && rmi_dev->driver->reset_handler)
			rmi_dev->driver->reset_handler(rmi_dev);
		rmi_driver_resume(rmi_dev, false);
	}

	mutex_unlock(&rmi_htc_switch_lock);
}
EXPORT_SYMBOL_GPL(rmi_i2c_htc_late_on);

static int rmi_i2c_probe(struct i2c_client *client)
{
	struct rmi_device_platform_data *pdata;
	struct rmi_device_platform_data *client_pdata =
					dev_get_platdata(&client->dev);
	struct rmi_i2c_xport *rmi_i2c;
	int error;

	rmi_i2c = devm_kzalloc(&client->dev, sizeof(struct rmi_i2c_xport),
				GFP_KERNEL);
	if (!rmi_i2c)
		return -ENOMEM;

	pdata = &rmi_i2c->xport.pdata;

	if (!client->dev.of_node && client_pdata)
		*pdata = *client_pdata;

	pdata->irq = client->irq;

	rmi_dbg(RMI_DEBUG_XPORT, &client->dev, "Probing %s.\n",
			dev_name(&client->dev));

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(&client->dev,
			"adapter does not support required functionality\n");
		return -ENODEV;
	}

	rmi_i2c->supplies[0].supply = "vdd";
	rmi_i2c->supplies[1].supply = "vio";
	error = devm_regulator_bulk_get(&client->dev,
					 ARRAY_SIZE(rmi_i2c->supplies),
					 rmi_i2c->supplies);
	if (error < 0)
		return error;

	error = regulator_bulk_enable(ARRAY_SIZE(rmi_i2c->supplies),
				       rmi_i2c->supplies);
	if (error < 0)
		return error;

	error = devm_add_action_or_reset(&client->dev,
					  rmi_i2c_regulator_bulk_disable,
					  rmi_i2c);
	if (error)
		return error;

	of_property_read_u32(client->dev.of_node, "syna,startup-delay-ms",
			     &rmi_i2c->startup_delay);

	msleep(rmi_i2c->startup_delay);

	rmi_i2c->reset_delay_ms = 150;
	of_property_read_u32(client->dev.of_node, "syna,reset-delay-ms",
			     &rmi_i2c->reset_delay_ms);

	rmi_i2c->reset_gpio = devm_gpiod_get_optional(&client->dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(rmi_i2c->reset_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(rmi_i2c->reset_gpio),
				     "Failed to get reset GPIO\n");

	rmi_i2c->switch_gpio = devm_gpiod_get_optional(&client->dev, "switch", GPIOD_OUT_LOW);
	if (IS_ERR(rmi_i2c->switch_gpio))
		return dev_err_probe(&client->dev, PTR_ERR(rmi_i2c->switch_gpio),
				     "Failed to get switch GPIO\n");

	if (rmi_i2c->reset_gpio) {
		dev_info(&client->dev, "performing hardware reset pulse...\n");
		/* Assert reset (logical 1 drives active-low reset low) */
		gpiod_set_value_cansleep(rmi_i2c->reset_gpio, 1);
		msleep(5);
		/* Deassert reset */
		gpiod_set_value_cansleep(rmi_i2c->reset_gpio, 0);
		msleep(rmi_i2c->reset_delay_ms);
	}

	rmi_i2c->client = client;
	mutex_init(&rmi_i2c->page_mutex);

	rmi_i2c->xport.dev = &client->dev;
	rmi_i2c->xport.proto_name = "i2c";
	rmi_i2c->xport.ops = &rmi_i2c_ops;

	i2c_set_clientdata(client, rmi_i2c);

	/*
	 * Setting the page to zero will (a) make sure the PSR is in a
	 * known state, and (b) make sure we can talk to the device.
	 */
	error = rmi_set_page(rmi_i2c, 0);
	if (error) {
		dev_err(&client->dev, "Failed to set page select to 0\n");
		return error;
	}

	dev_info(&client->dev, "registering I2C-connected sensor\n");

	error = rmi_register_transport_device(&rmi_i2c->xport);
	if (error) {
		dev_err(&client->dev, "failed to register sensor: %d\n", error);
		return error;
	}

	error = devm_add_action_or_reset(&client->dev,
					  rmi_i2c_unregister_transport,
					  rmi_i2c);
	if (error)
		return error;

	if (rmi_i2c->switch_gpio && rmi_i2c->xport.rmi_dev) {
		rmi_scan_pdt(rmi_i2c->xport.rmi_dev, &rmi_i2c->f51_ctrl_base,
			     rmi_i2c_find_f51_cb);
		dev_info(&client->dev, "HTC touch I2C switch ready (f51_ctrl=0x%04x)\n",
			 rmi_i2c->f51_ctrl_base);
		mutex_lock(&rmi_htc_switch_lock);
		g_rmi_i2c_xport = rmi_i2c;
		mutex_unlock(&rmi_htc_switch_lock);
	}

	return 0;
}

static int rmi_i2c_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct rmi_i2c_xport *rmi_i2c = i2c_get_clientdata(client);
	int ret;

	if (rmi_i2c->switched_to_mcu)
		return 0;

	ret = rmi_driver_suspend(rmi_i2c->xport.rmi_dev, true);
	if (ret)
		dev_warn(dev, "Failed to resume device: %d\n", ret);

	regulator_bulk_disable(ARRAY_SIZE(rmi_i2c->supplies),
			       rmi_i2c->supplies);

	return ret;
}

static int rmi_i2c_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct rmi_i2c_xport *rmi_i2c = i2c_get_clientdata(client);
	int ret;

	if (rmi_i2c->switched_to_mcu)
		return 0;

	ret = regulator_bulk_enable(ARRAY_SIZE(rmi_i2c->supplies),
				    rmi_i2c->supplies);
	if (ret)
		return ret;

	msleep(rmi_i2c->startup_delay);

	ret = rmi_driver_resume(rmi_i2c->xport.rmi_dev, true);
	if (ret)
		dev_warn(dev, "Failed to resume device: %d\n", ret);

	return ret;
}

static int rmi_i2c_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct rmi_i2c_xport *rmi_i2c = i2c_get_clientdata(client);
	int ret;

	ret = rmi_driver_suspend(rmi_i2c->xport.rmi_dev, false);
	if (ret)
		dev_warn(dev, "Failed to resume device: %d\n", ret);

	regulator_bulk_disable(ARRAY_SIZE(rmi_i2c->supplies),
			       rmi_i2c->supplies);

	return 0;
}

static int rmi_i2c_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct rmi_i2c_xport *rmi_i2c = i2c_get_clientdata(client);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(rmi_i2c->supplies),
				    rmi_i2c->supplies);
	if (ret)
		return ret;

	msleep(rmi_i2c->startup_delay);

	ret = rmi_driver_resume(rmi_i2c->xport.rmi_dev, false);
	if (ret)
		dev_warn(dev, "Failed to resume device: %d\n", ret);

	return 0;
}

static const struct dev_pm_ops rmi_i2c_pm = {
	SYSTEM_SLEEP_PM_OPS(rmi_i2c_suspend, rmi_i2c_resume)
	RUNTIME_PM_OPS(rmi_i2c_runtime_suspend, rmi_i2c_runtime_resume, NULL)
};

static const struct i2c_device_id rmi_id[] = {
	{ .name = "rmi4_i2c" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, rmi_id);

static struct i2c_driver rmi_i2c_driver = {
	.driver = {
		.name	= "rmi4_i2c",
		.pm	= pm_ptr(&rmi_i2c_pm),
		.of_match_table = of_match_ptr(rmi_i2c_of_match),
	},
	.id_table	= rmi_id,
	.probe		= rmi_i2c_probe,
};

module_i2c_driver(rmi_i2c_driver);

MODULE_AUTHOR("Christopher Heiny <cheiny@synaptics.com>");
MODULE_AUTHOR("Andrew Duggan <aduggan@synaptics.com>");
MODULE_DESCRIPTION("RMI I2C driver");
MODULE_LICENSE("GPL");
