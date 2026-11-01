#include <linux/module.h>
#include <linux/spi/spi.h>
#include <linux/gpio/consumer.h>
#include <linux/regulator/consumer.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/delay.h>
#include <linux/sysfs.h>

#define SNT_REGISTER_EVENT       0x0000
#define SNT_REGISTER_ENABLE      0x0001
#define SNT_REGISTER_FRAME_RATE  0x0002
#define SNT_REGISTER_PHY_STAT    0x0003
#define SNT_REGISTER_ACTIONS     0x0005
#define SNT_REGISTER_LOOPBACK    0x0009
#define SNT_REGISTER_CHIPID_LSB  0x000a
#define SNT_REGISTER_CHIPID_MSB  0x000b
#define SNT_REGISTER_BAR0_FSF    0x000c
#define SNT_REGISTER_BAR1_FSF    0x000d
#define SNT_REGISTER_BAR2_FSF    0x000e
#define SNT_REGISTER_BAR3_FSF    0x000f
#define SNT_REGISTER_BYPASS      0x002a
#define SNT_REGISTER_BAR_CTRL    0x002b
#define SNT_REGISTER_BANK_SELECT 0x002c
#define SNT_REGISTER_STRAIN_DATA 0x0082
#define SNT_REGISTER_FIFO_TOUCH  0x0100

#define SNT_CMD_HDR_SIZE         8
#define SNT_SPI_FIFO_SIZE        8
#define SNT_LOOPBACK_MAGIC       0x7022

/* 原厂数据结构体移植 */
struct snt_track_report {
	uint8_t  trk_id : 5;
	uint8_t  bar_id : 3;
	uint8_t  force_lvl;
	uint16_t center;
	uint16_t bottom;
	uint16_t top;
} __attribute__((__packed__));

struct snt_event_reg {
	uint16_t boot:1;
	uint16_t touch:1;
	uint16_t command:1;
	uint16_t stream:1;
	uint16_t host:1;
	uint16_t test:1;
	uint16_t rst:1;
	uint16_t fwd:1;
	uint16_t padding:7;
	uint16_t fault:1;
};

struct snt8100_data {
	struct spi_device *spi;
	struct input_dev *input_dev;
	struct gpio_desc *reset_gpio;
	struct regulator *vdd_supply;
	struct regulator *vio_supply;
};

/* 出厂应变片传感器校准系数 (提取自原版 Android /vendor/etc/edge/fake_key_snt_reg_init) */
static const u16 snt_strain_calib[90] = {
	0x0, 0x3, 0x50, 0x3b, 0xff6f, 0xfffa, 0x17a2, 0x165d,
	0xffc9, 0xffcb, 0x0, 0xfff9, 0xffb3, 0xff57, 0x735, 0xb48,
	0xff4f, 0xff86, 0x1, 0xfff7, 0xfff8, 0xfff6, 0xe58, 0x1240,
	0x2c2, 0x1c2, 0x20, 0xfffe, 0xffe7, 0xffd6, 0xfffe, 0xfffd,
	0x24, 0x3a, 0xffdd, 0xe, 0x98, 0x97, 0x23, 0x1e6,
	0xd, 0x0, 0x21, 0x2d, 0xfff7, 0xe, 0x2f, 0x29,
	0x28e, 0x3b, 0x1, 0x6, 0xffdc, 0xffd3, 0xffca, 0xffd1,
	0xff9c, 0xff99, 0x1, 0xfff5, 0x177, 0x57, 0xffe7, 0xffea,
	0xffb8, 0xffcc, 0xffbf, 0xffd0, 0xfffa, 0xffe6, 0x53, 0x133,
	0x28, 0x0, 0x2e, 0x56, 0x5d, 0xca, 0xfff9, 0xfff4,
	0xfffe, 0xffe7, 0x6, 0x23, 0xb64, 0xd0a, 0xd58, 0xc2d,
	0xb80, 0xc9e,
};

/* SNT8100 芯片唤醒命令 (发送 1 字节唤醒内部 PLL/SPI 引擎) */
static int snt8100_wake_device(struct spi_device *spi)
{
	u8 dummy = 0;
	u8 rx = 0;
	struct spi_transfer t = {
		.tx_buf = &dummy,
		.rx_buf = &rx,
		.len = 1,
		.speed_hz = 1920000,
	};
	return spi_sync_transfer(spi, &t, 1);
}

/* SNT8100 官方 SonaComm SPI FIFO 读取函数 (含 8 字节命令头 + 4 字节硬件取数延迟) */
static int snt8100_spi_read_fifo(struct spi_device *spi, u16 reg, u16 len, void *val)
{
	int xfer_len = ((len + 4 + (SNT_SPI_FIFO_SIZE - 1)) / SNT_SPI_FIFO_SIZE) * SNT_SPI_FIFO_SIZE;
	int num_write = xfer_len + SNT_CMD_HDR_SIZE;
	u8 tx[256];
	u8 rx[256];
	struct spi_transfer t = {
		.tx_buf = tx,
		.rx_buf = rx,
		.len = num_write,
		.speed_hz = 1920000,
	};
	int ret;

	if (num_write > sizeof(tx))
		return -EINVAL;

	memset(tx, 0, num_write);
	memset(rx, 0, num_write);

	tx[0] = 0x29;
	tx[1] = 0xe6;
	tx[2] = reg & 0xff;
	tx[3] = (reg >> 8) & 0xff;
	tx[4] = len & 0xff;
	tx[5] = (len >> 8) & 0xff;
	tx[6] = (len >> 16) & 0xff;
	tx[7] = (len >> 24) & 0xff;

	ret = spi_sync_transfer(spi, &t, 1);
	if (ret)
		return ret;

	memcpy(val, &rx[SNT_CMD_HDR_SIZE + 4], len);
	return 0;
}

/* SNT8100 官方 SonaComm SPI FIFO 写入函数 (含 8 字节命令头 + 8 字节对齐有效载荷) */
static int snt8100_spi_write_fifo(struct spi_device *spi, u16 reg, u16 len, const void *val)
{
	int xfer_len = ((len + (SNT_SPI_FIFO_SIZE - 1)) / SNT_SPI_FIFO_SIZE) * SNT_SPI_FIFO_SIZE;
	int num_write = xfer_len + SNT_CMD_HDR_SIZE;
	u8 tx[256];
	struct spi_transfer t = {
		.tx_buf = tx,
		.len = num_write,
		.speed_hz = 1920000,
	};

	if (num_write > sizeof(tx))
		return -EINVAL;

	memset(tx, 0, num_write);

	tx[0] = 0x28;
	tx[1] = 0xe6;
	tx[2] = reg & 0xff;
	tx[3] = (reg >> 8) & 0xff;
	tx[4] = len & 0xff;
	tx[5] = (len >> 8) & 0xff;
	tx[6] = (len >> 16) & 0xff;
	tx[7] = (len >> 24) & 0xff;

	memcpy(&tx[8], val, len);

	return spi_sync_transfer(spi, &t, 1);
}

static inline int snt8100_spi_read_reg(struct spi_device *spi, u16 reg, void *val, u16 len)
{
	return snt8100_spi_read_fifo(spi, reg, len, val);
}

static inline int snt8100_spi_write_reg(struct spi_device *spi, u16 reg, const void *val, u16 len)
{
	return snt8100_spi_write_fifo(spi, reg, len, val);
}

/* SNT8100 SPI 总线重同步与环回测试 (读取 Register 0x0009 校验 0x7022) */
static int snt8100_resync_fifo(struct spi_device *spi)
{
	int i, ret;
	u16 val = 0;

	for (i = 0; i < 8; i++) {
		snt8100_wake_device(spi);
		val = 0;
		ret = snt8100_spi_read_reg(spi, SNT_REGISTER_LOOPBACK, &val, 2);
		if (!ret && val == SNT_LOOPBACK_MAGIC) {
			dev_info(&spi->dev, "SNT8100 SPI sync OK! loopback=0x%04x\n", val);
			return 0;
		}
		usleep_range(500, 1000);
	}
	dev_warn(&spi->dev, "SNT8100 loopback read 0x%04x (expected 0x%04x)\n",
		 val, SNT_LOOPBACK_MAGIC);
	return -EIO;
}

/* SNT8100 硬件及校准参数完整初始化流程 */
static int snt8100_hw_init(struct snt8100_data *data)
{
	struct spi_device *spi = data->spi;
	u16 frame_rate = 50;
	u16 bar_ctrl = 0x00fb;
	u16 bypass = 0x00c8;
	u16 bar_fsf = 0x4000;
	u16 enable_val = 1;
	u16 actions = 0x001a;
	u16 bank_cfg[3] = {0, 180, 0x0602};
	u16 bank_lock[3] = {0, 0, 0x0603};
	u16 loopback = 0, chipid_lsb = 0, chipid_msb = 0, event_val = 0;
	int ret;

	/* 1. 唤醒并校验通信 */
	snt8100_resync_fifo(spi);

	/* 2. 读取 Chip ID & Loopback */
	snt8100_spi_read_reg(spi, SNT_REGISTER_LOOPBACK, &loopback, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_CHIPID_LSB, &chipid_lsb, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_CHIPID_MSB, &chipid_msb, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_EVENT, &event_val, 2);
	dev_info(&spi->dev, "SNT8100 Loopback: 0x%04x, Chip ID: 0x%04x:0x%04x, Event: 0x%04x\n",
		 loopback, chipid_msb, chipid_lsb, event_val);

	/* 3. 设定采样帧率 (50Hz) */
	ret = snt8100_spi_write_reg(spi, SNT_REGISTER_FRAME_RATE, &frame_rate, 2);
	if (ret)
		dev_err(&spi->dev, "Failed to write frame rate: %d\n", ret);

	/* 4. 配置传感器控制寄存器 (使能触控条与旁路参数) */
	snt8100_spi_write_reg(spi, SNT_REGISTER_BAR_CTRL, &bar_ctrl, 2);
	snt8100_spi_write_reg(spi, SNT_REGISTER_BYPASS, &bypass, 2);

	/* 5. 配置全量程压力参数 (16384) */
	snt8100_spi_write_reg(spi, SNT_REGISTER_BAR0_FSF, &bar_fsf, 2);
	snt8100_spi_write_reg(spi, SNT_REGISTER_BAR1_FSF, &bar_fsf, 2);
	snt8100_spi_write_reg(spi, SNT_REGISTER_BAR2_FSF, &bar_fsf, 2);
	snt8100_spi_write_reg(spi, SNT_REGISTER_BAR3_FSF, &bar_fsf, 2);

	/* 6. 加载出厂应变片校准参数 (Bank 0x0602) */
	ret = snt8100_spi_write_reg(spi, SNT_REGISTER_BANK_SELECT, bank_cfg, sizeof(bank_cfg));
	if (!ret) {
		snt8100_spi_write_reg(spi, SNT_REGISTER_STRAIN_DATA, snt_strain_calib, sizeof(snt_strain_calib));
		snt8100_spi_write_reg(spi, SNT_REGISTER_BANK_SELECT, bank_lock, sizeof(bank_lock));
		dev_info(&spi->dev, "Loaded SNT8100 factory strain calibration data\n");
	}

	/* 7. 开启硬件触控处理 */
	ret = snt8100_spi_write_reg(spi, SNT_REGISTER_ENABLE, &enable_val, 2);
	if (ret)
		dev_err(&spi->dev, "Failed to enable touch processing: %d\n", ret);

	/* 8. 激活追踪 (ACTIONS = 0x001a) */
	ret = snt8100_spi_write_reg(spi, SNT_REGISTER_ACTIONS, &actions, 2);
	if (!ret)
		dev_info(&spi->dev, "SNT8100 tracking active (actions=0x%04x)!\n", actions);

	return 0;
}

/* 线程化中断：在这里安全地使用 SPI 读取数据并上报输入子系统 */
static irqreturn_t snt8100_irq_thread(int irq, void *dev_id)
{
	struct snt8100_data *data = dev_id;
	struct snt_event_reg event_reg = {0};
	u16 fifo_header[2]; /* 0: length, 1: frame_number */
	struct snt_track_report reports[18]; /* 最大 18 个触摸点 */
	int ret, report_count, i;

	/* 1. 检查发生了什么事件 (通过寄存器读指令读取 Register 0) */
	ret = snt8100_spi_read_reg(data->spi, SNT_REGISTER_EVENT, &event_reg, 2);
	if (ret) {
		dev_err_ratelimited(&data->spi->dev, "Failed to read event reg: %d\n", ret);
		return IRQ_HANDLED;
	}

	dev_info_ratelimited(&data->spi->dev, "SNT IRQ triggered! event=0x%04x (touch=%d, rst=%d, boot=%d)\n",
			     *(u16 *)&event_reg, event_reg.touch, event_reg.rst, event_reg.boot);

	if (event_reg.rst || event_reg.boot) {
		dev_warn(&data->spi->dev, "SNT8100 reset/boot detected, re-initializing...\n");
		snt8100_hw_init(data);
		return IRQ_HANDLED;
	}

	if (event_reg.host) {
		u16 rate = 50;
		snt8100_spi_write_reg(data->spi, SNT_REGISTER_FRAME_RATE, &rate, 2);
	}

	if (!event_reg.touch)
		return IRQ_HANDLED; /* 不是触控事件，忽略 */

	/* 2. 读取触控 FIFO 的长度和帧号 (一共 4 字节) */
	ret = snt8100_spi_read_fifo(data->spi, SNT_REGISTER_FIFO_TOUCH, 4, fifo_header);
	if (ret || fifo_header[0] <= 2)
		return IRQ_HANDLED;

	/* fifo_header[0] 是总长度，减去 2 字节的帧号，就是 reports 的数据长度 */
	report_count = (fifo_header[0] - 2) / sizeof(struct snt_track_report);
	if (report_count > 18) report_count = 18;

	/* 3. 提取触控数据 */
	ret = snt8100_spi_read_fifo(data->spi, SNT_REGISTER_FIFO_TOUCH,
				    report_count * sizeof(struct snt_track_report), reports);
	if (ret)
		return IRQ_HANDLED;

	/* 4. 上报给 Linux Input 子系统 (翻译自原厂 customize.c) */
	for (i = 0; i < report_count; i++) {
		int slot = (5 * reports[i].bar_id) + reports[i].trk_id;

		if (slot < 0 || slot >= 18)
			continue;

		if (reports[i].force_lvl > 0) {
			input_mt_slot(data->input_dev, slot);
			input_mt_report_slot_state(data->input_dev, MT_TOOL_FINGER, true);
			/* 原厂 U12+ 压感数据映射 */
			input_report_abs(data->input_dev, ABS_MT_POSITION_X, (reports[i].bar_id == 0) ? 800 : 200);
			input_report_abs(data->input_dev, ABS_MT_POSITION_Y, 2260 - (((reports[i].center - 80) * 216) / 100));
			input_report_abs(data->input_dev, ABS_MT_PRESSURE, reports[i].force_lvl);
			input_report_abs(data->input_dev, ABS_MT_TOUCH_MAJOR, reports[i].top - reports[i].bottom);
		} else {
			input_mt_slot(data->input_dev, slot);
			input_mt_report_slot_state(data->input_dev, MT_TOOL_FINGER, false);
		}
	}

	input_mt_sync_frame(data->input_dev);
	input_sync(data->input_dev);

	return IRQ_HANDLED;
}

/* Sysfs 调试节点 */
static ssize_t status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct spi_device *spi = to_spi_device(dev);
	u16 loopback = 0, event_val = 0, enable_val = 0, frame_rate = 0, bar_ctrl = 0, bypass = 0;
	u16 chipid_lsb = 0, chipid_msb = 0, actions = 0;

	snt8100_spi_read_reg(spi, SNT_REGISTER_LOOPBACK, &loopback, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_CHIPID_LSB, &chipid_lsb, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_CHIPID_MSB, &chipid_msb, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_EVENT, &event_val, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_ENABLE, &enable_val, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_FRAME_RATE, &frame_rate, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_BAR_CTRL, &bar_ctrl, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_BYPASS, &bypass, 2);
	snt8100_spi_read_reg(spi, SNT_REGISTER_ACTIONS, &actions, 2);

	return sprintf(buf,
		       "Loopback:   0x%04x (expected 0x7022)\n"
		       "Chip ID:    0x%04x:0x%04x\n"
		       "Event:      0x%04x\n"
		       "Enable:     %u\n"
		       "Frame Rate: %u Hz\n"
		       "Bar Ctrl:   0x%04x\n"
		       "Bypass:     0x%04x\n"
		       "Actions:    0x%04x\n",
		       loopback, chipid_msb, chipid_lsb, event_val, enable_val, frame_rate, bar_ctrl, bypass, actions);
}
static DEVICE_ATTR_RO(status);

static ssize_t reinit_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	struct snt8100_data *data = spi_get_drvdata(spi);

	snt8100_hw_init(data);
	return count;
}
static DEVICE_ATTR_WO(reinit);

static ssize_t wake_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	snt8100_wake_device(spi);
	return count;
}
static DEVICE_ATTR_WO(wake);

static ssize_t actions_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct spi_device *spi = to_spi_device(dev);
	u16 actions = 0;
	snt8100_spi_read_reg(spi, SNT_REGISTER_ACTIONS, &actions, 2);
	return sprintf(buf, "0x%04x\n", actions);
}

static ssize_t actions_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct spi_device *spi = to_spi_device(dev);
	u16 actions;
	if (kstrtou16(buf, 0, &actions))
		return -EINVAL;
	snt8100_spi_write_reg(spi, SNT_REGISTER_ACTIONS, &actions, 2);
	return count;
}
static DEVICE_ATTR_RW(actions);

static struct attribute *snt8100_attrs[] = {
	&dev_attr_status.attr,
	&dev_attr_reinit.attr,
	&dev_attr_wake.attr,
	&dev_attr_actions.attr,
	NULL,
};
ATTRIBUTE_GROUPS(snt8100);

static int snt8100_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct snt8100_data *data;
	int ret;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data) return -ENOMEM;

	spi_set_drvdata(spi, data);
	data->spi = spi;

	/* 1. 物理电源接管 */
	data->vdd_supply = devm_regulator_get(dev, "vdd");
	if (IS_ERR(data->vdd_supply))
		return dev_err_probe(dev, PTR_ERR(data->vdd_supply), "Failed to get VDD\n");

	data->vio_supply = devm_regulator_get(dev, "vio");
	if (IS_ERR(data->vio_supply))
		return dev_err_probe(dev, PTR_ERR(data->vio_supply), "Failed to get VIO\n");

	ret = regulator_enable(data->vdd_supply);
	if (ret) return ret;

	ret = regulator_enable(data->vio_supply);
	if (ret) goto err_vdd;

	/* 2. 复位引脚接管与硬件复位释放 (完全匹配原厂 snt_reset_active / snt_reset_normal) */
	data->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(data->reset_gpio)) {
		ret = dev_err_probe(dev, PTR_ERR(data->reset_gpio), "Failed to get reset GPIO\n");
		goto err_vio;
	}

	/* 产生硬件复位脉冲：拉高 100ms 复位，随后设为输入（浮空/释放复位），等待 100ms 芯片自举启动 */
	gpiod_direction_output(data->reset_gpio, 1);
	msleep(100);
	gpiod_direction_input(data->reset_gpio);
	msleep(100);

	/* 3. SPI 基础配置 */
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret) {
		dev_err(dev, "SPI setup failed\n");
		goto err_vio;
	}

	/* 4. 唤醒并执行完整硬件初始化流程 */
	snt8100_hw_init(data);

	/* 5. 注册 Input 设备 */
	data->input_dev = devm_input_allocate_device(dev);
	if (!data->input_dev) {
		ret = -ENOMEM;
		goto err_vio;
	}
	data->input_dev->name = "snt8100-edge";
	data->input_dev->id.bustype = BUS_SPI;

	/* 设定支持的 Input 事件类型 */
	input_set_capability(data->input_dev, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(data->input_dev, EV_ABS, ABS_MT_POSITION_Y);
	input_set_capability(data->input_dev, EV_ABS, ABS_MT_PRESSURE);
	input_set_capability(data->input_dev, EV_ABS, ABS_MT_TOUCH_MAJOR);

	input_set_abs_params(data->input_dev, ABS_MT_POSITION_X, 0, 1080, 0, 0);
	input_set_abs_params(data->input_dev, ABS_MT_POSITION_Y, 0, 2560, 0, 0);
	input_set_abs_params(data->input_dev, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(data->input_dev, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);

	/* 初始化 18 个触控槽位 (支持多指压感) */
	ret = input_mt_init_slots(data->input_dev, 18, INPUT_MT_DIRECT);
	if (ret) goto err_vio;

	ret = input_register_device(data->input_dev);
	if (ret) goto err_vio;

	/* 6. 注册线程化中断 (Threaded IRQ) */
	ret = devm_request_threaded_irq(dev, spi->irq, NULL, snt8100_irq_thread,
					IRQF_TRIGGER_RISING | IRQF_ONESHOT,
				 "snt8100_irq", data);
	if (ret) {
		dev_err(dev, "Failed to request IRQ %d\n", spi->irq);
		goto err_vio;
	}

	dev_info(dev, "Sentons SNT8100 probed successfully!\n");
	return 0;

err_vio:
	regulator_disable(data->vio_supply);
err_vdd:
	regulator_disable(data->vdd_supply);
	return ret;
}

static void snt8100_remove(struct spi_device *spi)
{
	struct snt8100_data *data = spi_get_drvdata(spi);
	regulator_disable(data->vio_supply);
	regulator_disable(data->vdd_supply);
}

static const struct of_device_id snt8100_of_match[] = {
	{ .compatible = "sentons,snt8100fsr-spi" },
	{ }
};

static const struct spi_device_id snt8100_spi_id[] = {
	{ "snt8100fsr-spi", 0 },
	{ "snt8100fsr", 0 },
	{ }
};

MODULE_DEVICE_TABLE(of, snt8100_of_match);

static struct spi_driver snt8100_driver = {
	.driver = {
		.name = "snt8100",
		.of_match_table = snt8100_of_match,
		.dev_groups = snt8100_groups,
	},
	.probe = snt8100_probe,
	.remove = snt8100_remove,
	.id_table = snt8100_spi_id,
};
module_spi_driver(snt8100_driver);

MODULE_AUTHOR("Upstream Porting Team");
MODULE_DESCRIPTION("Sentons SNT8100FSR Edge Sensor Driver");
MODULE_LICENSE("GPL");
