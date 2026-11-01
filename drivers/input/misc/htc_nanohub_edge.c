// SPDX-License-Identifier: GPL-2.0-only
/*
 * HTC U12+ STM32L4 Nanohub Edge Sense Driver
 *
 * Copyright (C) 2026 Antigravity / PostmarketOS Project
 * Ported & adapted for Linux 6.x/7.x mainline from HTC vendor driver
 * and reverse-engineered STM32L4 ContextHub protocol.
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/spi/spi.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/gpio.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/miscdevice.h>
#include <linux/kthread.h>
#include <linux/wait.h>
#include <linux/delay.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/poll.h>
#include <linux/of.h>
#include <linux/unaligned.h>
#include <linux/ktime.h>

#define DRIVER_NAME			"htc_nanohub_edge"
#define INPUT_DEVICE_NAME		"htc-edge-sense"

#define COMMS_SYNC			0x31

#define CMD_COMMS_ACK			0x00000000
#define CMD_COMMS_NACK			0x00000001
#define CMD_COMMS_BUSY			0x00000002

#define CMD_COMMS_GET_OS_HW_VERSIONS	0x00001000
#define CMD_COMMS_GET_APP_VERSIONS	0x00001001
#define CMD_COMMS_QUERY_APP_INFO	0x00001002

#define CMD_COMMS_CLR_GET_INTR		0x00001080
#define CMD_COMMS_MASK_INTR		0x00001081
#define CMD_COMMS_UNMASK_INTR		0x00001082
#define CMD_COMMS_READ			0x00001090
#define CMD_COMMS_WRITE			0x00001091

#define EVT_NO_FIRST_SENSOR_EVENT	0x00000200
#define EVT_NO_SENSOR_CONFIG_EVENT	0x00000300
#define EVT_RESET_REASON		0x00000403

#define SENS_TYPE_HTC_BASE		96
#define SENS_TYPE_HTC_EDGE		(SENS_TYPE_HTC_BASE + 8)  /* 104 */
#define SENS_TYPE_HTC_EDWK		(SENS_TYPE_HTC_BASE + 9)  /* 105 */
#define SENS_TYPE_HTC_EDGE_ULTRA	(SENS_TYPE_HTC_BASE + 10) /* 106 */

#define SENS_TYPE_HTC_EDGE_LEGACY	60
#define SENS_TYPE_HTC_EDWK_LEGACY	61

#define CONFIG_CMD_DISABLE		0
#define CONFIG_CMD_ENABLE		1
#define CONFIG_CMD_FLUSH		2
#define CONFIG_CMD_CFG_DATA		3

#define SENSOR_RATE_ONCHANGE		0xFFFFFF01
#define SENSOR_HZ(_hz)			((uint32_t)((_hz) * 1024.0f))

#define I2C_TO_SHUB			1
#define I2C_TO_ACPU			0

#define AFTER_EVT5			5

#define SPI_MIN_DMA			48
#define MAX_PAYLOAD_LEN			255
#define RING_BUF_SIZE			16

/* Nanohub SPI packet header */
struct nanohub_packet {
	uint8_t  sync;		/* 0x31 */
	__le32   seq;
	__le32   reason;
	uint8_t  len;
	uint8_t  data[];
} __packed;

struct nanohub_packet_crc {
	__le32   crc;
} __packed;

/* Configuration command */
struct ConfigCmd {
	__le32 evtType;
	__le64 latency;
	__le32 rate;
	uint8_t sensorType;
	uint8_t cmd;
	__le16 flags;
	uint8_t data[];
} __packed;

/* HTC Edge config payload */
struct edge_cfg_data {
	__le32 threshold;
	uint8_t usb_status;
	uint8_t switch_mcu;
	uint8_t key_status;
	uint8_t edge_status;
	uint8_t reserved[1];
	__le32 header;		/* 0x69326340 = "i2c@" */
	__le32 i2c_switch;	/* 0 = ACPU, 1 = SHUB */
} __packed;

/* HTC Edge Ultra config payload */
struct edge_ultra_cfg_data {
	uint8_t  threshold;
	uint8_t  vol_key_can_wake;
	__le16   quick_launch_cam;
	uint8_t  dynamic_power_ctrl:1;
	uint8_t  offmode_charging:1;
	uint8_t  debug:1;
	uint8_t  normal_mode:1;
	uint8_t  cancel_force_reset:1;
	uint8_t  display_status:1;
	uint8_t  reserved:1;
	uint8_t  power_key_status:1;
	uint8_t  usb_status;
	__le32   temperature;
} __packed;

/* Circular queue entry for /dev/nanohub */
struct nanohub_user_buf {
	uint16_t len;
	uint8_t data[MAX_PAYLOAD_LEN + sizeof(struct nanohub_packet) + sizeof(struct nanohub_packet_crc)];
};

struct htc_nanohub {
	struct spi_device	*spi;
	struct device		*dev;
	struct input_dev	*input;
	struct miscdevice	misc_dev;

	struct gpio_desc	*gpiod_reset;
	struct gpio_desc	*gpiod_wakeup;
	struct gpio_desc	*gpiod_irq1;
	struct gpio_desc	*gpiod_irq2;
	struct gpio_desc	*gpiod_boot0;
	struct gpio_desc	*gpiod_handshaking;
	struct gpio_desc	*gpiod_snt_reset;

	int			irq;
	int			irq2;
	struct task_struct	*thread;
	wait_queue_head_t	kthread_wait;
	atomic_t		kthread_run;
	struct mutex		spi_lock;

	uint32_t		tx_seq;
	uint8_t			*tx_buf;
	uint8_t			*rx_buf;

	/* Circular buffer for /dev/nanohub userspace reads */
	wait_queue_head_t	read_wait;
	struct nanohub_user_buf	ring_buf[RING_BUF_SIZE];
	unsigned int		ring_head;
	unsigned int		ring_tail;
	spinlock_t		ring_lock;

	/* Input state tracking */
	bool			squeeze_pressed;
	uint16_t		last_pressure;
	bool			debug;
	uint8_t			i2c_switch_mode;
};

/* STM32 hardware CRC32 table */
static const uint32_t crc_table[16] = {
	0x00000000, 0x04C11DB7, 0x09823B6E, 0x0D4326D9,
	0x130476DC, 0x17C56B6B, 0x1A864DB2, 0x1E475005,
	0x2608EDB8, 0x22C9F00F, 0x2F8AD6D6, 0x2B4BCB61,
	0x350C9B64, 0x31CD86D3, 0x3C8EA00A, 0x384FBDBD
};

static uint32_t nanohub_crc32(const uint8_t *buffer, int length, uint32_t crc)
{
	int i, j;
	uint32_t word;
	const uint32_t *data = (const uint32_t *)buffer;

	for (i = 0; i < (length >> 2); i++) {
		word = data[i];
		crc ^= word;
		for (j = 0; j < 8; j++)
			crc = (crc << 4) ^ crc_table[crc >> 28];
	}

	if (length & 3) {
		word = 0;
		for (j = i * 4; j < length; j++)
			word |= ((uint32_t)buffer[j]) << ((j & 3) * 8);
		crc ^= word;
		for (j = 0; j < 8; j++)
			crc = (crc << 4) ^ crc_table[crc >> 28];
	}

	return crc;
}

/*
 * Nanohub Wakeup GPIO:
 * HTC legacy kernel: gpio_set_value(pdata->wakeup_gpio, 0) to wake MCU (Active LOW).
 * gpio_set_value(pdata->wakeup_gpio, 1) when idle (Idle HIGH).
 */
static inline void nanohub_wakeup_assert(struct htc_nanohub *hub)
{
	if (hub->gpiod_wakeup) {
		gpiod_set_value_cansleep(hub->gpiod_wakeup, 0); /* Pull LOW to wake */
		udelay(80);
	}
}

static inline void nanohub_wakeup_deassert(struct htc_nanohub *hub)
{
	if (hub->gpiod_wakeup) {
		gpiod_set_value_cansleep(hub->gpiod_wakeup, 1); /* Release HIGH to idle */
		udelay(40);
	}
}

/* Transmit a packet to STM32L4 MCU with padding clocks for reply */
static int nanohub_spi_write_packet(struct htc_nanohub *hub, uint32_t reason,
				    const void *data, uint8_t len)
{
	struct nanohub_packet *pkt;
	int pkt_len = sizeof(*pkt) + len + sizeof(struct nanohub_packet_crc);
	int total_len = pkt_len + 384; /* Pad with 384 bytes of 0xFF for MCU to reply */
	uint32_t crc;
	struct spi_message msg;
	struct spi_transfer xfer;
	int ret, i;

	if (total_len > 1024)
		return -EINVAL;

	mutex_lock(&hub->spi_lock);

	memset(hub->tx_buf, 0xFF, total_len);
	memset(hub->rx_buf, 0, total_len);

	pkt = (struct nanohub_packet *)hub->tx_buf;
	pkt->sync = COMMS_SYNC;
	pkt->seq = cpu_to_le32(hub->tx_seq++);
	pkt->reason = cpu_to_le32(reason);
	pkt->len = len;

	if (len > 0 && data)
		memcpy(pkt->data, data, len);

	crc = nanohub_crc32(hub->tx_buf, sizeof(*pkt) + len, ~0);
	put_unaligned_le32(crc, &pkt->data[len]);

	nanohub_wakeup_assert(hub);

	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = hub->tx_buf;
	xfer.rx_buf = hub->rx_buf;
	xfer.len = total_len;
	xfer.speed_hz = 8000000;

	spi_message_init_with_transfers(&msg, &xfer, 1);
	ret = spi_sync(hub->spi, &msg);

	nanohub_wakeup_deassert(hub);

	if (ret < 0) {
		dev_err(hub->dev, "SPI write packet failed: %d\n", ret);
	} else if (hub->debug) {
		/* Search for reply sync byte */
		for (i = 0; i < total_len - 8; i++) {
			if (hub->rx_buf[i] == COMMS_SYNC) {
				struct nanohub_packet *rx_p = (struct nanohub_packet *)&hub->rx_buf[i];
				dev_info(hub->dev, "SPI tx reason=0x%x len=%d -> rx reply reason=0x%x len=%d\n",
					 reason, len, le32_to_cpu(rx_p->reason), rx_p->len);
				break;
			}
		}
	}

	mutex_unlock(&hub->spi_lock);
	return ret;
}

/* Send a sensor config command (enable, rate, custom config) via CMD_COMMS_WRITE */
static int nanohub_send_config_cmd(struct htc_nanohub *hub, uint8_t sens_type,
				   uint8_t cmd_code, uint32_t rate_hz,
				   const void *cfg_data, size_t cfg_len)
{
	struct ConfigCmd *cmd;
	size_t total_len = sizeof(*cmd) + cfg_len;
	uint8_t *buf;
	int ret;

	buf = kzalloc(total_len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	cmd = (struct ConfigCmd *)buf;
	cmd->evtType = cpu_to_le32(EVT_NO_SENSOR_CONFIG_EVENT);
	cmd->latency = 0;
	cmd->rate = cpu_to_le32(rate_hz);
	cmd->sensorType = sens_type;
	cmd->cmd = cmd_code;
	cmd->flags = 0;

	if (cfg_len > 0 && cfg_data)
		memcpy(cmd->data, cfg_data, cfg_len);

	ret = nanohub_spi_write_packet(hub, CMD_COMMS_WRITE, buf, total_len);
	kfree(buf);

	return ret;
}

static int nanohub_init_edge_sense(struct htc_nanohub *hub);

/* Clear / acknowledge MCU interrupts */
static int nanohub_clr_get_intr(struct htc_nanohub *hub, uint32_t mask)
{
	uint32_t clear_interrupts[8] = { 0 };
	clear_interrupts[0] = cpu_to_le32(mask);
	return nanohub_spi_write_packet(hub, CMD_COMMS_CLR_GET_INTR,
					clear_interrupts, sizeof(clear_interrupts));
}

/* Unmask MCU interrupt channel */
static int nanohub_unmask_irq(struct htc_nanohub *hub, uint8_t intr)
{
	return nanohub_spi_write_packet(hub, CMD_COMMS_UNMASK_INTR, &intr, sizeof(intr));
}

static void nanohub_query_firmware(struct htc_nanohub *hub)
{
	uint16_t versions[6];
	int ret, i;

	ret = nanohub_spi_write_packet(hub, CMD_COMMS_GET_OS_HW_VERSIONS, NULL, 0);
	if (ret < 0) {
		dev_warn(hub->dev, "Failed to query OS/HW versions: %d\n", ret);
		return;
	}

	for (i = 0; i < 384; i++) {
		if (hub->rx_buf[i] == COMMS_SYNC) {
			struct nanohub_packet *rx_p = (struct nanohub_packet *)&hub->rx_buf[i];
			if (rx_p->reason == cpu_to_le32(CMD_COMMS_ACK))
				continue;
			if (rx_p->len >= sizeof(versions)) {
				memcpy(versions, rx_p->data, sizeof(versions));
				dev_info(hub->dev, "STM32L4 Nanohub: HW type=0x%04x ver=0x%04x BL=0x%04x OS=0x%04x Variant=0x%08x\n",
					 le16_to_cpu(versions[0]), le16_to_cpu(versions[1]),
					 le16_to_cpu(versions[2]), le16_to_cpu(versions[3]),
					 (le16_to_cpu(versions[5]) << 16) | le16_to_cpu(versions[4]));
				return;
			}
		}
	}
}

static void nanohub_query_apps(struct htc_nanohub *hub)
{
	struct {
		__le64 app_id;
		__le32 app_ver;
		__le32 app_size;
	} __packed app_info;
	uint32_t app_idx;
	int ret, i;

	for (app_idx = 0; app_idx < 8; app_idx++) {
		__le32 idx_le = cpu_to_le32(app_idx);
		ret = nanohub_spi_write_packet(hub, CMD_COMMS_QUERY_APP_INFO, &idx_le, sizeof(idx_le));
		if (ret < 0)
			break;

		bool found = false;
		for (i = 0; i < 384; i++) {
			if (hub->rx_buf[i] == COMMS_SYNC) {
				struct nanohub_packet *rx_p = (struct nanohub_packet *)&hub->rx_buf[i];
				if (rx_p->reason == cpu_to_le32(CMD_COMMS_ACK))
					continue;
				if (rx_p->len >= sizeof(app_info)) {
					memcpy(&app_info, rx_p->data, sizeof(app_info));
					uint64_t id = le64_to_cpu(app_info.app_id);
					dev_info(hub->dev, "NanoApp [%u]: ID=0x%016llx Ver=0x%08x Size=%u bytes\n",
						 app_idx, id, le32_to_cpu(app_info.app_ver), le32_to_cpu(app_info.app_size));
					found = true;
					break;
				}
			}
		}
		if (!found)
			break;
	}
}

/* Parse incoming Edge Sense samples */
static void nanohub_parse_edge_sample(struct htc_nanohub *hub, uint32_t event_id,
				      const uint8_t *data, uint8_t len)
{
	const uint8_t *payload = data;
	uint8_t payload_len = len;
	uint8_t status, finger, bar_id;
	uint16_t force = 0, pos_y = 0;
	bool pressed = false;

	/* If packet data contains ContextHub sensor event header (event_id 4B + timestamp 8B) */
	if (len >= 12 && (get_unaligned_le32(&data[0]) & 0x7FFFFFFF) == event_id) {
		payload = &data[12];
		payload_len = len - 12;
	}

	if (payload_len < 4)
		return;

	status = payload[0];
	finger = payload[1];
	force = get_unaligned_le16(&payload[2]);
	pos_y = (payload_len >= 6) ? get_unaligned_le16(&payload[4]) : 0;

	pressed = (status & 0x01) != 0 || (force > 0);
	bar_id = (status >> 5) & 0x07;

	dev_info(hub->dev, "Edge Event: bar=%u pressed=%d force=%u y=%u finger=%u status=0x%02x\n",
		 bar_id, pressed, force, pos_y, finger, status);

	/* Report standard Linux input events */
	if (hub->input) {
		input_report_key(hub->input, KEY_VOICECOMMAND, pressed);
		input_report_key(hub->input, BTN_TOUCH, pressed);
		input_report_abs(hub->input, ABS_PRESSURE, force);

		/* Multi-touch edge position */
		input_mt_slot(hub->input, bar_id < 2 ? bar_id : 0);
		input_mt_report_slot_state(hub->input, MT_TOOL_FINGER, pressed);
		if (pressed) {
			input_report_abs(hub->input, ABS_MT_POSITION_X, bar_id);
			input_report_abs(hub->input, ABS_MT_POSITION_Y, pos_y);
			input_report_abs(hub->input, ABS_MT_PRESSURE, force);
		}

		input_sync(hub->input);
	}

	hub->squeeze_pressed = pressed;
	hub->last_pressure = force;
}

/* Dispatch incoming packet */
static void nanohub_handle_rx_packet(struct htc_nanohub *hub,
				     const struct nanohub_packet *pkt)
{
	uint32_t reason = le32_to_cpu(pkt->reason);
	uint8_t len = pkt->len;
	unsigned long flags;
	uint32_t event_id = 0;

	if (len >= sizeof(uint32_t))
		event_id = get_unaligned_le32(&pkt->data[0]) & 0x7FFFFFFF;

	dev_info(hub->dev, "Nanohub RX pkt: reason=0x%08x event_id=0x%08x len=%u: %*ph\n",
		 reason, event_id, len, min((int)len, 24), pkt->data);

	if (event_id == EVT_RESET_REASON || reason == EVT_RESET_REASON) {
		dev_warn(hub->dev, "STM32L4 Nanohub MCU rebooted (EVT_RESET_REASON)!\n");
		/* Re-initialize edge sensors */
		nanohub_init_edge_sense(hub);
		return;
	}

	if (event_id == 0x474f4c48 /* HLOG */) {
		int log_len = len > 4 ? len - 4 : 0;
		char log_buf[256];
		int j;
		if (log_len > sizeof(log_buf) - 1)
			log_len = sizeof(log_buf) - 1;
		memcpy(log_buf, pkt->data + 4, log_len);
		log_buf[log_len] = '\0';
		for (j = 0; j < log_len; j++) {
			if ((unsigned char)log_buf[j] == 0xFF || log_buf[j] == '\0') {
				log_buf[j] = '\0';
				break;
			}
		}
		if (log_buf[0])
			dev_info(hub->dev, "MCU: %s\n", log_buf);
		return;
	}

	if ((event_id >= EVT_NO_FIRST_SENSOR_EVENT && event_id < EVT_NO_SENSOR_CONFIG_EVENT) ||
	    (reason >= EVT_NO_FIRST_SENSOR_EVENT && reason < EVT_NO_SENSOR_CONFIG_EVENT)) {
		uint32_t id = (event_id >= EVT_NO_FIRST_SENSOR_EVENT && event_id < EVT_NO_SENSOR_CONFIG_EVENT) ? event_id : reason;
		uint32_t sens_type = id - EVT_NO_FIRST_SENSOR_EVENT;

		dev_info(hub->dev, "Nanohub Sensor Event: type=%u (id=0x%04x) len=%u\n",
			 sens_type, id, len);

		nanohub_parse_edge_sample(hub, id, pkt->data, len);
	}

	/* Copy to userspace read queue for /dev/nanohub */
	spin_lock_irqsave(&hub->ring_lock, flags);
	if (((hub->ring_head + 1) % RING_BUF_SIZE) != hub->ring_tail) {
		struct nanohub_user_buf *entry = &hub->ring_buf[hub->ring_head];
		int total_len = sizeof(*pkt) + len + sizeof(struct nanohub_packet_crc);

		entry->len = total_len;
		memcpy(entry->data, pkt, total_len);
		hub->ring_head = (hub->ring_head + 1) % RING_BUF_SIZE;
		wake_up_interruptible(&hub->read_wait);
	}
	spin_unlock_irqrestore(&hub->ring_lock, flags);
}

static void nanohub_spi_dummy(struct htc_nanohub *hub)
{
	uint8_t tx[SPI_MIN_DMA], rx[SPI_MIN_DMA];
	struct spi_message msg;
	struct spi_transfer xfer = {
		.len = SPI_MIN_DMA,
		.tx_buf = tx,
		.rx_buf = rx,
		.speed_hz = 8000000,
	};

	memset(tx, 0xFF, SPI_MIN_DMA);
	memset(rx, 0xFF, SPI_MIN_DMA);

	spi_message_init_with_transfers(&msg, &xfer, 1);
	spi_sync(hub->spi, &msg);
}

static int nanohub_find_packet(const uint8_t *buf, int buf_len, int start_pos,
			       struct nanohub_packet **out_pkt)
{
	int i;
	for (i = start_pos; i <= buf_len - (int)sizeof(struct nanohub_packet) - (int)sizeof(struct nanohub_packet_crc); i++) {
		if (buf[i] == COMMS_SYNC) {
			struct nanohub_packet *p = (struct nanohub_packet *)&buf[i];
			int p_len = sizeof(*p) + p->len + sizeof(struct nanohub_packet_crc);
			if (i + p_len <= buf_len) {
				uint32_t c_calc = nanohub_crc32((uint8_t *)p, sizeof(*p) + p->len, ~0);
				uint32_t c_pkt = get_unaligned_le32(&p->data[p->len]);
				if (c_calc == c_pkt) {
					*out_pkt = p;
					return i;
				}
			}
		}
	}
	return -1;
}

/* Read incoming sensor event packet using two-step CMD_COMMS_READ */
static int nanohub_spi_read_data(struct htc_nanohub *hub)
{
	struct spi_message msg;
	struct spi_transfer xfer;
	struct nanohub_packet *tx_pkt, *ack_pkt = NULL, *msg_pkt = NULL;
	s64 boottime;
	uint32_t crc;
	int ret, ack_pos, msg_pos;
	int step1_len = 384;
	int step2_len = 512;

	mutex_lock(&hub->spi_lock);

	/* --- Step 1: Write CMD_COMMS_READ packet + clock 384 bytes --- */
	memset(hub->tx_buf, 0xFF, step1_len);
	memset(hub->rx_buf, 0, step1_len);

	tx_pkt = (struct nanohub_packet *)hub->tx_buf;
	tx_pkt->sync = COMMS_SYNC;
	tx_pkt->seq = cpu_to_le32(hub->tx_seq++);
	tx_pkt->reason = cpu_to_le32(CMD_COMMS_READ);
	tx_pkt->len = sizeof(boottime);

	boottime = ktime_get_boottime_ns();
	memcpy(tx_pkt->data, &boottime, sizeof(boottime));

	crc = nanohub_crc32(hub->tx_buf, sizeof(*tx_pkt) + sizeof(boottime), ~0);
	put_unaligned_le32(crc, &tx_pkt->data[sizeof(boottime)]);

	nanohub_wakeup_assert(hub);

	memset(&xfer, 0, sizeof(xfer));
	xfer.tx_buf = hub->tx_buf;
	xfer.rx_buf = hub->rx_buf;
	xfer.len = step1_len;
	xfer.speed_hz = 8000000;

	spi_message_init_with_transfers(&msg, &xfer, 1);
	ret = spi_sync(hub->spi, &msg);
	if (ret < 0) {
		nanohub_wakeup_deassert(hub);
		mutex_unlock(&hub->spi_lock);
		return ret;
	}

	/* Search for ACK packet in Step 1 */
	ack_pos = nanohub_find_packet(hub->rx_buf, step1_len, 0, &ack_pkt);
	if (ack_pos >= 0) {
		uint32_t reason = le32_to_cpu(ack_pkt->reason);
		if (reason == CMD_COMMS_ACK) {
			/* Check if message packet was also shifted out during Step 1 */
			int next_pos = ack_pos + sizeof(*ack_pkt) + ack_pkt->len + sizeof(struct nanohub_packet_crc);
			msg_pos = nanohub_find_packet(hub->rx_buf, step1_len, next_pos, &msg_pkt);
			if (msg_pos >= 0 && msg_pkt) {
				uint32_t msg_reason = le32_to_cpu(msg_pkt->reason);
				if (msg_reason == CMD_COMMS_ACK || msg_reason == CMD_COMMS_NACK || msg_reason == CMD_COMMS_BUSY)
					msg_pkt = NULL;
			}
		} else {
			/* NACK or BUSY */
			nanohub_wakeup_deassert(hub);
			mutex_unlock(&hub->spi_lock);
			return 0;
		}
	} else {
		msg_pos = -1;
	}

	/* If message packet not found in Step 1, issue Step 2 transfer */
	if (!msg_pkt) {
		usleep_range(50, 100);

		memset(hub->tx_buf, 0xFF, step2_len);
		memset(hub->rx_buf, 0, step2_len);

		memset(&xfer, 0, sizeof(xfer));
		xfer.tx_buf = hub->tx_buf;
		xfer.rx_buf = hub->rx_buf;
		xfer.len = step2_len;
		xfer.speed_hz = 8000000;

		spi_message_init_with_transfers(&msg, &xfer, 1);
		ret = spi_sync(hub->spi, &msg);

		/* Flush STM32L4 SPI TX FIFO with dummy 48 bytes */
		nanohub_spi_dummy(hub);

		nanohub_wakeup_deassert(hub);
		mutex_unlock(&hub->spi_lock);

		if (ret < 0)
			return ret;

		/* Search for message packet in Step 2 rx_buf */
		msg_pos = nanohub_find_packet(hub->rx_buf, step2_len, 0, &msg_pkt);
		if (msg_pos >= 0 && msg_pkt) {
			uint32_t msg_reason = le32_to_cpu(msg_pkt->reason);
			if (msg_reason == CMD_COMMS_ACK || msg_reason == CMD_COMMS_NACK || msg_reason == CMD_COMMS_BUSY)
				msg_pkt = NULL;
		}
	} else {
		/* Flush STM32L4 SPI TX FIFO */
		nanohub_spi_dummy(hub);

		nanohub_wakeup_deassert(hub);
		mutex_unlock(&hub->spi_lock);
	}

	if (!msg_pkt) {
		/* Queue empty */
		return 0;
	}

	nanohub_handle_rx_packet(hub, msg_pkt);
	return sizeof(*msg_pkt) + msg_pkt->len + sizeof(struct nanohub_packet_crc);
}

/* Background kthread for processing MCU interrupts */
static int nanohub_worker_thread(void *data)
{
	struct htc_nanohub *hub = data;

	while (!kthread_should_stop()) {
		wait_event_interruptible(hub->kthread_wait,
					 atomic_read(&hub->kthread_run) || kthread_should_stop());

		if (kthread_should_stop())
			break;

		atomic_set(&hub->kthread_run, 0);

		/* Read queued messages from MCU */
		int read_count = 0;
		while (!kthread_should_stop() && read_count++ < 32) {
			int ret = nanohub_spi_read_data(hub);
			if (ret <= 0)
				break;
		}
	}

	return 0;
}

static irqreturn_t nanohub_irq_handler(int irq, void *dev_id)
{
	struct htc_nanohub *hub = dev_id;

	if (hub->debug)
		dev_info(hub->dev, "Nanohub IRQ triggered!\n");

	atomic_set(&hub->kthread_run, 1);
	wake_up_interruptible(&hub->kthread_wait);

	return IRQ_HANDLED;
}

/* Hardware reset routine */
static void nanohub_hw_reset(struct htc_nanohub *hub)
{
	dev_info(hub->dev, "Performing STM32L4 hardware reset...\n");

	if (hub->gpiod_boot0)
		gpiod_set_value_cansleep(hub->gpiod_boot0, 0); /* User flash mode */

	/* Pulse Sentons SNT8100 controller reset */
	if (hub->gpiod_snt_reset) {
		dev_info(hub->dev, "Resetting Sentons SNT8100 controller...\n");
		gpiod_direction_output(hub->gpiod_snt_reset, 1); /* Active reset (HIGH) */
		msleep(100);
		gpiod_direction_output(hub->gpiod_snt_reset, 0); /* Release reset (LOW / normal) */
		msleep(50);
	}

	if (hub->gpiod_reset) {
		gpiod_direction_output(hub->gpiod_reset, 1); /* Assert reset (LOW) */
		msleep(20);
		gpiod_direction_input(hub->gpiod_reset);     /* Release reset to pullup */
	}

	/* Wait 700ms for STM32L4 boot & self-test */
	msleep(700);

	dev_info(hub->dev, "STM32L4 hardware reset complete.\n");
}

/* Initialize HTC Edge Sense firmware settings */
static int nanohub_init_edge_sense(struct htc_nanohub *hub)
{
	struct edge_cfg_data edwk_cfg;
	struct edge_ultra_cfg_data ultra_cfg;
	int ret;

	dev_info(hub->dev, "Configuring Edge Sense sensorhub channels...\n");

	/* Query versions and apps first */
	nanohub_query_firmware(hub);
	nanohub_query_apps(hub);

	/* Clear any pending interrupts and unmask IRQ channels */
	nanohub_clr_get_intr(hub, 0x00000006);
	nanohub_unmask_irq(hub, 1);
	nanohub_unmask_irq(hub, 2);

	/* 1. Send SENS_TYPE_HTC_EDWK configuration */
	memset(&edwk_cfg, 0, sizeof(edwk_cfg));
	edwk_cfg.threshold = cpu_to_le32(0);
	edwk_cfg.usb_status = 255;
	edwk_cfg.edge_status = AFTER_EVT5; /* 5 */
	edwk_cfg.header = cpu_to_le32(0x69326340); /* "i2c@" */
	edwk_cfg.i2c_switch = cpu_to_le32(hub->i2c_switch_mode);

	ret = nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDWK, CONFIG_CMD_CFG_DATA,
				      0, &edwk_cfg, sizeof(edwk_cfg));
	if (ret)
		dev_warn(hub->dev, "Failed to send SENS_TYPE_HTC_EDWK cfg: %d\n", ret);

	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDWK_LEGACY, CONFIG_CMD_CFG_DATA,
				0, &edwk_cfg, sizeof(edwk_cfg));

	/* 2. Send SENS_TYPE_HTC_EDGE configuration */
	ret = nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE, CONFIG_CMD_CFG_DATA,
				      0, &edwk_cfg, sizeof(edwk_cfg));
	if (ret)
		dev_warn(hub->dev, "Failed to send SENS_TYPE_HTC_EDGE cfg: %d\n", ret);

	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_LEGACY, CONFIG_CMD_CFG_DATA,
				0, &edwk_cfg, sizeof(edwk_cfg));

	/* 3. Send SENS_TYPE_HTC_EDGE_ULTRA configuration */
	memset(&ultra_cfg, 0, sizeof(ultra_cfg));
	ultra_cfg.threshold = 0;
	ultra_cfg.vol_key_can_wake = 0x03;
	ultra_cfg.quick_launch_cam = cpu_to_le16(500);
	ultra_cfg.dynamic_power_ctrl = 1;
	ultra_cfg.normal_mode = 0;
	ultra_cfg.display_status = 1;
	ultra_cfg.usb_status = 255;
	ultra_cfg.temperature = cpu_to_le32(25000);

	ret = nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_ULTRA, CONFIG_CMD_CFG_DATA,
				      0, &ultra_cfg, sizeof(ultra_cfg));
	if (ret)
		dev_warn(hub->dev, "Failed to send SENS_TYPE_HTC_EDGE_ULTRA cfg: %d\n", ret);

	/* 4. Enable SENS_TYPE_HTC_EDGE sensor: both on-change and 50Hz */
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE, CONFIG_CMD_ENABLE, SENSOR_RATE_ONCHANGE, NULL, 0);
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE, CONFIG_CMD_ENABLE, SENSOR_HZ(50), NULL, 0);

	/* 5. Enable SENS_TYPE_HTC_EDGE_ULTRA sensor */
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_ULTRA, CONFIG_CMD_ENABLE, SENSOR_RATE_ONCHANGE, NULL, 0);
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_ULTRA, CONFIG_CMD_ENABLE, SENSOR_HZ(50), NULL, 0);

	/* 6. Enable SENS_TYPE_HTC_EDWK sensor */
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDWK, CONFIG_CMD_ENABLE, SENSOR_RATE_ONCHANGE, NULL, 0);

	/* 7. Also enable legacy sensor IDs */
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_LEGACY, CONFIG_CMD_ENABLE, SENSOR_RATE_ONCHANGE, NULL, 0);
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_LEGACY, CONFIG_CMD_ENABLE, SENSOR_HZ(50), NULL, 0);

	/* 8. Clear interrupts and unmask interrupt 2 on MCU */
	nanohub_clr_get_intr(hub, 0x00000006);
	nanohub_unmask_irq(hub, 2);

	dev_info(hub->dev, "Edge Sense channels configured and enabled!\n");
	return 0;
}

/* /dev/nanohub file operations */
static int nanohub_dev_open(struct inode *inode, struct file *file)
{
	struct htc_nanohub *hub = container_of(file->private_data, struct htc_nanohub, misc_dev);
	file->private_data = hub;
	return 0;
}

static ssize_t nanohub_dev_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct htc_nanohub *hub = file->private_data;
	struct nanohub_user_buf *entry;
	unsigned long flags;
	size_t copy_len;
	int ret = 0;

	if (hub->ring_head == hub->ring_tail) {
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(hub->read_wait, (hub->ring_head != hub->ring_tail));
		if (ret)
			return ret;
	}

	spin_lock_irqsave(&hub->ring_lock, flags);
	if (hub->ring_head == hub->ring_tail) {
		spin_unlock_irqrestore(&hub->ring_lock, flags);
		return -EAGAIN;
	}

	entry = &hub->ring_buf[hub->ring_tail];
	copy_len = min(count, (size_t)entry->len);

	if (copy_to_user(buf, entry->data, copy_len)) {
		spin_unlock_irqrestore(&hub->ring_lock, flags);
		return -EFAULT;
	}

	hub->ring_tail = (hub->ring_tail + 1) % RING_BUF_SIZE;
	spin_unlock_irqrestore(&hub->ring_lock, flags);

	return copy_len;
}

static ssize_t nanohub_dev_write(struct file *file, const char __user *buf, size_t count, loff_t *ppos)
{
	struct htc_nanohub *hub = file->private_data;
	uint8_t *kbuf;
	int ret;

	if (count > MAX_PAYLOAD_LEN)
		return -EINVAL;

	kbuf = memdup_user(buf, count);
	if (IS_ERR(kbuf))
		return PTR_ERR(kbuf);

	ret = nanohub_spi_write_packet(hub, CMD_COMMS_WRITE, kbuf, count);
	kfree(kbuf);

	return ret ? ret : count;
}

static __poll_t nanohub_dev_poll(struct file *file, poll_table *wait)
{
	struct htc_nanohub *hub = file->private_data;
	__poll_t mask = 0;

	poll_wait(file, &hub->read_wait, wait);

	if (hub->ring_head != hub->ring_tail)
		mask |= EPOLLIN | EPOLLRDNORM;
	mask |= EPOLLOUT | EPOLLWRNORM;

	return mask;
}

static const struct file_operations nanohub_fops = {
	.owner		= THIS_MODULE,
	.open		= nanohub_dev_open,
	.read		= nanohub_dev_read,
	.write		= nanohub_dev_write,
	.poll		= nanohub_dev_poll,
	.llseek		= noop_llseek,
};

static inline struct htc_nanohub *to_htc_nanohub(struct device *dev)
{
	struct miscdevice *misc = dev_get_drvdata(dev);
	return container_of(misc, struct htc_nanohub, misc_dev);
}

static ssize_t debug_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	return sysfs_emit(buf, "%d\n", hub->debug);
}

static ssize_t debug_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	bool val;
	if (kstrtobool(buf, &val))
		return -EINVAL;
	hub->debug = val;
	return count;
}
static DEVICE_ATTR_RW(debug);

static ssize_t reset_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	nanohub_hw_reset(hub);
	nanohub_init_edge_sense(hub);
	return count;
}
static DEVICE_ATTR_WO(reset);

static ssize_t i2c_switch_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	return sysfs_emit(buf, "%d\n", hub->i2c_switch_mode);
}

static ssize_t i2c_switch_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	u8 val;
	struct edge_cfg_data edwk_cfg;

	if (kstrtou8(buf, 0, &val))
		return -EINVAL;

	hub->i2c_switch_mode = val;
	memset(&edwk_cfg, 0, sizeof(edwk_cfg));
	edwk_cfg.threshold = 0;
	edwk_cfg.usb_status = 255;
	edwk_cfg.edge_status = AFTER_EVT5;
	edwk_cfg.header = cpu_to_le32(0x69326340);
	edwk_cfg.i2c_switch = cpu_to_le32(val);

	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDWK, CONFIG_CMD_CFG_DATA, 0, &edwk_cfg, sizeof(edwk_cfg));
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE, CONFIG_CMD_CFG_DATA, 0, &edwk_cfg, sizeof(edwk_cfg));
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDWK_LEGACY, CONFIG_CMD_CFG_DATA, 0, &edwk_cfg, sizeof(edwk_cfg));
	nanohub_send_config_cmd(hub, SENS_TYPE_HTC_EDGE_LEGACY, CONFIG_CMD_CFG_DATA, 0, &edwk_cfg, sizeof(edwk_cfg));

	dev_info(hub->dev, "Switched i2c_switch to %u\n", val);
	return count;
}
static DEVICE_ATTR_RW(i2c_switch);

static ssize_t snt_reset_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	int val = -1;
	if (hub->gpiod_snt_reset)
		val = gpiod_get_value_cansleep(hub->gpiod_snt_reset);
	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t snt_reset_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	struct htc_nanohub *hub = to_htc_nanohub(dev);
	int val;
	if (kstrtoint(buf, 0, &val))
		return -EINVAL;
	if (hub->gpiod_snt_reset) {
		gpiod_direction_output(hub->gpiod_snt_reset, val ? 1 : 0);
		dev_info(hub->dev, "Manual SNT8100 reset line set to %d\n", val ? 1 : 0);
	}
	return count;
}
static DEVICE_ATTR_RW(snt_reset);

static struct attribute *nanohub_attrs[] = {
	&dev_attr_debug.attr,
	&dev_attr_reset.attr,
	&dev_attr_i2c_switch.attr,
	&dev_attr_snt_reset.attr,
	NULL,
};
ATTRIBUTE_GROUPS(nanohub);

static int nanohub_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct htc_nanohub *hub;
	int ret;

	dev_info(dev, "Probing HTC U12+ Nanohub Edge Sense driver (rev2)...\n");

	hub = devm_kzalloc(dev, sizeof(*hub), GFP_KERNEL);
	if (!hub)
		return -ENOMEM;

	hub->spi = spi;
	hub->dev = dev;
	hub->debug = false;
	hub->i2c_switch_mode = 0; /* default I2C_TO_ACPU (0) matching vendor kernel */
	spi_set_drvdata(spi, hub);

	mutex_init(&hub->spi_lock);
	init_waitqueue_head(&hub->kthread_wait);
	init_waitqueue_head(&hub->read_wait);
	spin_lock_init(&hub->ring_lock);
	atomic_set(&hub->kthread_run, 0);

	hub->tx_buf = devm_kmalloc(dev, 1024, GFP_KERNEL | GFP_DMA);
	hub->rx_buf = devm_kmalloc(dev, 1024, GFP_KERNEL | GFP_DMA);
	if (!hub->tx_buf || !hub->rx_buf)
		return -ENOMEM;

	/* Acquire GPIO lines */
	hub->gpiod_reset = devm_gpiod_get_optional(dev, "reset", GPIOD_IN);
	if (IS_ERR(hub->gpiod_reset))
		return dev_err_probe(dev, PTR_ERR(hub->gpiod_reset), "Failed to get reset-gpio\n");

	hub->gpiod_wakeup = devm_gpiod_get_optional(dev, "wakeup", GPIOD_OUT_HIGH);
	if (IS_ERR(hub->gpiod_wakeup))
		return dev_err_probe(dev, PTR_ERR(hub->gpiod_wakeup), "Failed to get wakeup-gpio\n");

	hub->gpiod_boot0 = devm_gpiod_get_optional(dev, "boot0", GPIOD_OUT_LOW);
	if (IS_ERR(hub->gpiod_boot0))
		return dev_err_probe(dev, PTR_ERR(hub->gpiod_boot0), "Failed to get boot0-gpio\n");

	hub->gpiod_handshaking = devm_gpiod_get_optional(dev, "handshaking", GPIOD_IN);
	if (IS_ERR(hub->gpiod_handshaking))
		return dev_err_probe(dev, PTR_ERR(hub->gpiod_handshaking), "Failed to get handshaking-gpio\n");

	hub->gpiod_irq2 = devm_gpiod_get_optional(dev, "irq2", GPIOD_IN);
	if (IS_ERR(hub->gpiod_irq2))
		return dev_err_probe(dev, PTR_ERR(hub->gpiod_irq2), "Failed to get irq2-gpio\n");

	hub->gpiod_snt_reset = devm_gpiod_get_optional(dev, "snt-reset", GPIOD_OUT_LOW);
	if (IS_ERR(hub->gpiod_snt_reset))
		return dev_err_probe(dev, PTR_ERR(hub->gpiod_snt_reset), "Failed to get snt-reset-gpio\n");

	if (!hub->gpiod_snt_reset && hub->gpiod_reset) {
		struct gpio_chip *chip = gpiod_to_chip(hub->gpiod_reset);
		if (chip && chip->base >= 0) {
			int gpio21 = chip->base + 21;
			dev_info(dev, "TLMM gpiochip found: label=%s base=%d -> requesting gpio %d for snt-reset\n",
				 chip->label ? chip->label : "none", chip->base, gpio21);
			ret = devm_gpio_request_one(dev, gpio21, GPIOF_OUT_INIT_LOW, "snt-reset");
			if (!ret) {
				hub->gpiod_snt_reset = gpio_to_desc(gpio21);
				dev_info(dev, "Acquired TLMM GPIO 21 for SNT8100 reset!\n");
			} else {
				dev_warn(dev, "Failed to request TLMM GPIO 21 (%d): %d\n", gpio21, ret);
			}
		}
	}

	/* SPI setup */
	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = 8000000;
	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to setup SPI\n");

	/* Register input device */
	hub->input = devm_input_allocate_device(dev);
	if (!hub->input)
		return -ENOMEM;

	hub->input->name = INPUT_DEVICE_NAME;
	hub->input->phys = "nanohub/input0";
	hub->input->id.bustype = BUS_HOST;

	input_set_capability(hub->input, EV_KEY, KEY_VOICECOMMAND);
	input_set_capability(hub->input, EV_KEY, BTN_TOUCH);
	input_set_capability(hub->input, EV_ABS, ABS_PRESSURE);
	input_set_abs_params(hub->input, ABS_PRESSURE, 0, 4095, 0, 0);

	/* Dual pressure strips (left & right bars) */
	input_set_abs_params(hub->input, ABS_MT_POSITION_X, 0, 1, 0, 0);
	input_set_abs_params(hub->input, ABS_MT_POSITION_Y, 0, 4095, 0, 0);
	input_set_abs_params(hub->input, ABS_MT_PRESSURE, 0, 4095, 0, 0);
	ret = input_mt_init_slots(hub->input, 2, INPUT_MT_DIRECT);
	if (ret)
		dev_warn(dev, "Failed to initialize MT slots: %d\n", ret);

	ret = input_register_device(hub->input);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register input device\n");

	/* Register /dev/nanohub misc device */
	hub->misc_dev.minor = MISC_DYNAMIC_MINOR;
	hub->misc_dev.name = "nanohub";
	hub->misc_dev.fops = &nanohub_fops;
	hub->misc_dev.parent = dev;
	hub->misc_dev.groups = nanohub_groups;

	ret = misc_register(&hub->misc_dev);
	if (ret)
		dev_warn(dev, "Failed to register /dev/nanohub misc device: %d\n", ret);

	/* Start kthread worker */
	hub->thread = kthread_run(nanohub_worker_thread, hub, "htc_nanohub");
	if (IS_ERR(hub->thread))
		return dev_err_probe(dev, PTR_ERR(hub->thread), "Failed to start kthread\n");

	/* Request IRQ 1 (Wakeup IRQ, GPIO 122) */
	hub->irq = spi->irq;
	if (hub->irq > 0) {
		ret = devm_request_threaded_irq(dev, hub->irq, NULL,
						nanohub_irq_handler,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						"htc_nanohub_irq1", hub);
		if (ret)
			dev_err(dev, "Failed to request IRQ1 %d: %d\n", hub->irq, ret);
		else
			dev_info(dev, "Nanohub IRQ1 %d requested successfully\n", hub->irq);
	}

	/* Request IRQ 2 (Non-Wakeup IRQ, GPIO 129) */
	if (hub->gpiod_irq2) {
		hub->irq2 = gpiod_to_irq(hub->gpiod_irq2);
		if (hub->irq2 > 0) {
			ret = devm_request_threaded_irq(dev, hub->irq2, NULL,
							nanohub_irq_handler,
							IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
							"htc_nanohub_irq2", hub);
			if (ret)
				dev_warn(dev, "Failed to request IRQ2 %d: %d\n", hub->irq2, ret);
			else
				dev_info(dev, "Nanohub IRQ2 %d requested successfully\n", hub->irq2);
		}
	}

	/* Perform hardware reset & initial channel configuration */
	nanohub_hw_reset(hub);
	nanohub_init_edge_sense(hub);

	dev_info(dev, "HTC U12+ Nanohub Edge Sense driver probed successfully!\n");
	return 0;
}

static void nanohub_remove(struct spi_device *spi)
{
	struct htc_nanohub *hub = spi_get_drvdata(spi);

	if (hub->thread) {
		atomic_set(&hub->kthread_run, 1);
		wake_up_interruptible(&hub->kthread_wait);
		kthread_stop(hub->thread);
	}

	misc_deregister(&hub->misc_dev);
}

static const struct of_device_id nanohub_of_match[] = {
	{ .compatible = "htc,nanohub-edge" },
	{ .compatible = "htc,nanohub" },
	{ .compatible = "nanohub" },
	{ }
};
MODULE_DEVICE_TABLE(of, nanohub_of_match);

static const struct spi_device_id nanohub_spi_ids[] = {
	{ "nanohub-edge", 0 },
	{ "nanohub", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, nanohub_spi_ids);

static struct spi_driver htc_nanohub_driver = {
	.driver = {
		.name		= DRIVER_NAME,
		.of_match_table	= nanohub_of_match,
	},
	.probe		= nanohub_probe,
	.remove		= nanohub_remove,
	.id_table	= nanohub_spi_ids,
};

module_spi_driver(htc_nanohub_driver);

MODULE_AUTHOR("Antigravity / PostmarketOS Project");
MODULE_DESCRIPTION("HTC U12+ STM32L4 Nanohub Edge Sense Mainline Driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("spi:nanohub-edge");
