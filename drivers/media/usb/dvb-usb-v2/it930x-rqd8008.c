// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * USB DVB driver for the Runqida RQD8008 DVB-S/S2/S2X receivers
 * (ITE IT9303 USB bridge + Dual Montage M88RS6060 or Availink AVL6261 + RT710).
 *
 * Copyright (C) 2026 DVB-IP Project
 *
 * IT9303 mailbox and firmware download protocol derived from Antti Palosaari's
 * af9035 driver and the community it930x/avl6381-usb bridge drivers.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/usb.h>

#include <media/dmxdev.h>
#include <media/dvb_demux.h>
#include <media/dvb_frontend.h>
#include <media/dvbdev.h>

#include "avl6261.h"
#include "m88rs6060.h"
#include "rt710.h"

#define RQD8008_USB_VID			0x048d
#define RQD8008_USB_PID			0x9306

#define RQD8008_EP_CTRL_OUT		0x02
#define RQD8008_EP_CTRL_IN		0x81
#define RQD8008_EP_TS_IN		0x84

#define RQD8008_IT9303_FIRMWARE		"dvb-usb-it9303-01.fw"

/* IT9303 I2C master bus 1 clock register: 0x06 => ~400 kHz */
#define RQD8008_I2C_BUS			0x01
#define RQD8008_I2C_SPEED_400K		0x06
#define RQD8008_I2C_MAX_CHUNK		56
#define RQD8008_I2C_WR_MAX		52

#define RQD8008_DEMOD0_ADDR		0x69
#define RQD8008_DEMOD1_ADDR		0x6b
#define RQD8008_TUNER_ADDR		0x2c
#define RQD8008_DEMOD_CLK		27000000
#define RQD8008_M88RS6060_CHIP_ID	0xe2

#define RQD8008_AVL6261_ADDR0		0x14
#define RQD8008_AVL6261_ADDR1		0x15
#define RQD8008_RT710_ADDR		0x7a

#define RQD8008_NUM_ADAPTERS		2
#define RQD8008_NUM_URBS		4
#define RQD8008_TS_PKT_LEN		188
#define RQD8008_HS_URB_PKTS		816
#define RQD8008_FS_URB_PKTS		5

#define RQD8008_SYNC_PORT0		0x47
#define RQD8008_SYNC_PORT4		0x57

#define MAX_XFER_SIZE			64
#define CTRL_BUF_LEN			256
#define CTRL_TIMEOUT_MS			2000

/* IT9303 USB mailbox commands */
#define CMD_MEM_RD			0x00
#define CMD_MEM_WR			0x01
#define CMD_FW_DL			0x21
#define CMD_FW_QUERYINFO		0x22
#define CMD_FW_BOOT			0x23
#define CMD_FW_DL_BEGIN			0x24
#define CMD_FW_DL_END			0x25
#define CMD_FW_SCATTER_WR		0x29
#define CMD_GENERIC_I2C_RD		0x2a
#define CMD_GENERIC_I2C_WR		0x2b

DVB_DEFINE_MOD_OPT_ADAPTER_NR(adapter_nr);

enum it9303_gpio {
	GPIOH1 = 0, GPIOH2, GPIOH3, GPIOH4, GPIOH5, GPIOH6, GPIOH7, GPIOH8,
	GPIOH9, GPIOH10, GPIOH11, GPIOH12, GPIOH13, GPIOH14, GPIOH15, GPIOH16,
};

enum it9303_gpio_mode {
	GPIO_MODE_IN = 0,
	GPIO_MODE_OUT = 1,
};

enum it9303_gpio_enable {
	GPIO_DISABLE = 0,
	GPIO_ENABLE = 1,
};

enum it9303_gpio_level {
	GPIO_LOW = 0,
	GPIO_HIGH = 1,
};

struct it9303_usb_req {
	u8 cmd;
	u8 mbox;
	u8 wlen;
	const u8 *wbuf;
	u8 rlen;
	u8 *rbuf;
};

enum rqd8008_fe_type {
	RQD8008_FE_NONE = 0,
	RQD8008_FE_M88RS6060,
	RQD8008_FE_AVL6261,
};

struct rqd8008_dev;

struct rqd8008_adapter {
	struct rqd8008_dev *dev;
	unsigned int index;
	enum rqd8008_fe_type fe_type;
	bool present;
	bool active;
	u8 demod_addr;
	u8 ts_clk_pol;
	u8 sync_byte;
	u32 ts_en_reg;

	struct dvb_adapter dvb_adap;
	struct dvb_demux demux;
	struct dmxdev dmxdev;
	struct dvb_frontend *fe;
	struct i2c_client *i2c_client;
	int feed_count;
};

struct rqd8008_dev {
	struct usb_device *udev;
	struct usb_interface *intf;

	struct mutex usb_mutex;
	struct mutex i2c_mutex;
	struct mutex stream_mutex;

	u8 ctrl_buf[CTRL_BUF_LEN];
	u8 seq;
	u8 prechip_version;
	u8 chip_version;
	u16 chip_type;

	struct i2c_adapter i2c_adap;
	bool i2c_registered;

	struct rqd8008_adapter adap[RQD8008_NUM_ADAPTERS];

	/* Shared Bulk-IN URB pool on EP 0x84, refcounted across adapters */
	struct urb *urbs[RQD8008_NUM_URBS];
	u8 *urb_bufs[RQD8008_NUM_URBS];
	size_t urb_buf_size;
	int stream_users;
	bool disconnected;
};

/* --- IT9303 mailbox & register access --- */

static u16 it9303_checksum(const u8 *buf, size_t len)
{
	size_t i;
	u16 checksum = 0;

	for (i = 1; i < len; i++) {
		if (i % 2)
			checksum += buf[i] << 8;
		else
			checksum += buf[i];
	}

	return ~checksum;
}

static int it9303_ctrl_msg(struct rqd8008_dev *dev, struct it9303_usb_req *req)
{
#define REQ_HDR_LEN	4
#define ACK_HDR_LEN	3
#define CHECKSUM_LEN	2
	int ret, wlen, rlen, actual;
	u16 checksum, tmp_checksum;

	mutex_lock(&dev->usb_mutex);

	if (req->wlen > (CTRL_BUF_LEN - REQ_HDR_LEN - CHECKSUM_LEN) ||
	    req->rlen > (CTRL_BUF_LEN - ACK_HDR_LEN - CHECKSUM_LEN)) {
		dev_err(&dev->udev->dev, "ctrl msg too large: wlen=%u rlen=%u\n",
			req->wlen, req->rlen);
		ret = -EINVAL;
		goto out;
	}

	dev->ctrl_buf[0] = REQ_HDR_LEN + req->wlen + CHECKSUM_LEN - 1;
	dev->ctrl_buf[1] = req->mbox;
	dev->ctrl_buf[2] = req->cmd;
	dev->ctrl_buf[3] = dev->seq++;
	if (req->wlen)
		memcpy(&dev->ctrl_buf[REQ_HDR_LEN], req->wbuf, req->wlen);

	wlen = REQ_HDR_LEN + req->wlen + CHECKSUM_LEN;
	rlen = ACK_HDR_LEN + req->rlen + CHECKSUM_LEN;

	checksum = it9303_checksum(dev->ctrl_buf, dev->ctrl_buf[0] - 1);
	dev->ctrl_buf[dev->ctrl_buf[0] - 1] = checksum >> 8;
	dev->ctrl_buf[dev->ctrl_buf[0]] = checksum & 0xff;

	ret = usb_bulk_msg(dev->udev,
			   usb_sndbulkpipe(dev->udev, RQD8008_EP_CTRL_OUT),
			   dev->ctrl_buf, wlen, &actual, CTRL_TIMEOUT_MS);
	if (ret) {
		dev_dbg(&dev->udev->dev, "bulk write cmd=0x%02x failed=%d\n",
			req->cmd, ret);
		goto out;
	}

	/* Firmware download packets do not return an ACK */
	if (req->cmd == CMD_FW_DL)
		goto out;

	ret = usb_bulk_msg(dev->udev,
			   usb_rcvbulkpipe(dev->udev, RQD8008_EP_CTRL_IN),
			   dev->ctrl_buf, rlen, &actual, CTRL_TIMEOUT_MS);
	if (ret) {
		dev_dbg(&dev->udev->dev, "bulk read cmd=0x%02x failed=%d\n",
			req->cmd, ret);
		goto out;
	}

	if (actual != rlen) {
		dev_err(&dev->udev->dev, "cmd=0x%02x short reply (%d != %d)\n",
			req->cmd, actual, rlen);
		ret = -EIO;
		goto out;
	}

	checksum = it9303_checksum(dev->ctrl_buf, rlen - 2);
	tmp_checksum = (dev->ctrl_buf[rlen - 2] << 8) | dev->ctrl_buf[rlen - 1];
	if (tmp_checksum != checksum) {
		dev_err(&dev->udev->dev,
			"cmd=0x%02x checksum mismatch (0x%04x != 0x%04x)\n",
			req->cmd, tmp_checksum, checksum);
		ret = -EIO;
		goto out;
	}

	if (dev->ctrl_buf[2]) {
		dev_dbg(&dev->udev->dev, "cmd=0x%02x fw error=%u\n",
			req->cmd, dev->ctrl_buf[2]);
		ret = -EREMOTEIO;
		goto out;
	}

	if (req->rlen)
		memcpy(req->rbuf, &dev->ctrl_buf[ACK_HDR_LEN], req->rlen);

out:
	mutex_unlock(&dev->usb_mutex);
	return ret;
}

static int it9303_wr_regs(struct rqd8008_dev *dev, u32 reg,
			  const u8 *val, int len)
{
	u8 wbuf[MAX_XFER_SIZE];
	u8 mbox = (reg >> 16) & 0xff;
	struct it9303_usb_req req = {
		.cmd = CMD_MEM_WR,
		.mbox = mbox,
		.wlen = 6 + len,
		.wbuf = wbuf,
	};

	if (6 + len > sizeof(wbuf))
		return -EOPNOTSUPP;

	wbuf[0] = len;
	wbuf[1] = 2;
	wbuf[2] = 0;
	wbuf[3] = 0;
	wbuf[4] = (reg >> 8) & 0xff;
	wbuf[5] = reg & 0xff;
	memcpy(&wbuf[6], val, len);

	return it9303_ctrl_msg(dev, &req);
}

static int it9303_rd_regs(struct rqd8008_dev *dev, u32 reg, u8 *val, int len)
{
	u8 wbuf[] = { len, 2, 0, 0, (reg >> 8) & 0xff, reg & 0xff };
	u8 mbox = (reg >> 16) & 0xff;
	struct it9303_usb_req req = {
		.cmd = CMD_MEM_RD,
		.mbox = mbox,
		.wlen = sizeof(wbuf),
		.wbuf = wbuf,
		.rlen = len,
		.rbuf = val,
	};

	return it9303_ctrl_msg(dev, &req);
}

static int it9303_wr_reg(struct rqd8008_dev *dev, u32 reg, u8 val)
{
	return it9303_wr_regs(dev, reg, &val, 1);
}

static int it9303_rd_reg(struct rqd8008_dev *dev, u32 reg, u8 *val)
{
	return it9303_rd_regs(dev, reg, val, 1);
}

static int it9303_wr_reg_mask(struct rqd8008_dev *dev, u32 reg, u8 val, u8 mask)
{
	int ret;
	u8 tmp;

	if (mask != 0xff) {
		ret = it9303_rd_reg(dev, reg, &tmp);
		if (ret)
			return ret;

		val &= mask;
		tmp &= ~mask;
		val |= tmp;
	}

	return it9303_wr_reg(dev, reg, val);
}

/* --- IT9303 GPIO helpers --- */

static int it9303_set_gpio_mode(struct rqd8008_dev *dev, enum it9303_gpio gpio,
				enum it9303_gpio_mode mode)
{
	static const u32 regs[] = {
		0xd8b0, 0xd8b8, 0xd8b4, 0xd8c0, 0xd8bc, 0xd8c8, 0xd8c4,
		0xd8d0, 0xd8cc, 0xd8d8, 0xd8d4, 0xd8e0, 0xd8dc, 0xd8e4,
		0xd8e8, 0xd8ec,
	};

	return it9303_wr_reg(dev, regs[gpio], mode);
}

static int it9303_enable_gpio(struct rqd8008_dev *dev, enum it9303_gpio gpio,
			      enum it9303_gpio_enable enable)
{
	static const u32 regs[] = {
		0xd8b1, 0xd8b9, 0xd8b5, 0xd8c1, 0xd8bd, 0xd8c9, 0xd8c5,
		0xd8d1, 0xd8cd, 0xd8d9, 0xd8d5, 0xd8e1, 0xd8dd, 0xd8e5,
		0xd8e9, 0xd8ed,
	};

	return it9303_wr_reg(dev, regs[gpio], enable == GPIO_ENABLE ? 1 : 0);
}

static int it9303_write_gpio(struct rqd8008_dev *dev, enum it9303_gpio gpio,
			     enum it9303_gpio_level level)
{
	static const u32 regs[] = {
		0xd8af, 0xd8b7, 0xd8b3, 0xd8bf, 0xd8bb, 0xd8c7, 0xd8c3,
		0xd8cf, 0xd8cb, 0xd8d7, 0xd8d3, 0xd8df, 0xd8db, 0xd8e3,
		0xd8e7, 0xd8eb,
	};

	return it9303_wr_reg(dev, regs[gpio], level == GPIO_HIGH ? 1 : 0);
}

/* --- IT9303 I2C master bus 1 --- */

static int it9303_i2c_master_xfer(struct i2c_adapter *adap,
				  struct i2c_msg msg[], int num)
{
	struct rqd8008_dev *dev = i2c_get_adapdata(adap);
	int ret, i;

	for (i = 0; i < num; i++) {
		if (msg[i].addr > 0x7f ||
		    (msg[i].flags & ~(I2C_M_RD | I2C_M_DMA_SAFE)))
			return -EOPNOTSUPP;
	}
	if (num == 2 && msg[0].addr != msg[1].addr)
		return -EOPNOTSUPP;

	if (mutex_lock_interruptible(&dev->i2c_mutex) < 0)
		return -EAGAIN;

	if (num == 2 && !(msg[0].flags & I2C_M_RD) &&
	    (msg[1].flags & I2C_M_RD)) {
		u8 wbuf[RQD8008_I2C_MAX_CHUNK];
		u8 rbuf[3];
		struct it9303_usb_req wreq = {
			.cmd = CMD_GENERIC_I2C_WR,
			.wlen = 3 + msg[0].len,
			.wbuf = wbuf,
		};
		struct it9303_usb_req rreq = {
			.cmd = CMD_GENERIC_I2C_RD,
			.wlen = sizeof(rbuf),
			.wbuf = rbuf,
			.rlen = msg[1].len,
			.rbuf = msg[1].buf,
		};

		if (msg[0].len > RQD8008_I2C_MAX_CHUNK - 3 ||
		    msg[1].len > RQD8008_I2C_MAX_CHUNK) {
			ret = -EOPNOTSUPP;
		} else {
			wbuf[0] = msg[0].len;
			wbuf[1] = RQD8008_I2C_BUS;
			wbuf[2] = msg[0].addr << 1;
			memcpy(&wbuf[3], msg[0].buf, msg[0].len);
			ret = it9303_ctrl_msg(dev, &wreq);
			if (!ret) {
				rbuf[0] = msg[1].len;
				rbuf[1] = RQD8008_I2C_BUS;
				rbuf[2] = msg[1].addr << 1;
				ret = it9303_ctrl_msg(dev, &rreq);
			}
		}
	} else if (num == 1 && !(msg[0].flags & I2C_M_RD)) {
		u8 buf[RQD8008_I2C_MAX_CHUNK];
		struct it9303_usb_req req = {
			.cmd = CMD_GENERIC_I2C_WR,
			.wlen = 3 + msg[0].len,
			.wbuf = buf,
		};

		if (msg[0].len > RQD8008_I2C_MAX_CHUNK - 3) {
			ret = -EOPNOTSUPP;
		} else {
			buf[0] = msg[0].len;
			buf[1] = RQD8008_I2C_BUS;
			buf[2] = msg[0].addr << 1;
			memcpy(&buf[3], msg[0].buf, msg[0].len);
			ret = it9303_ctrl_msg(dev, &req);
		}
	} else if (num == 1 && (msg[0].flags & I2C_M_RD)) {
		u8 buf[3];
		struct it9303_usb_req req = {
			.cmd = CMD_GENERIC_I2C_RD,
			.wlen = sizeof(buf),
			.wbuf = buf,
			.rlen = msg[0].len,
			.rbuf = msg[0].buf,
		};

		if (msg[0].len > RQD8008_I2C_MAX_CHUNK) {
			ret = -EOPNOTSUPP;
		} else {
			buf[0] = msg[0].len;
			buf[1] = RQD8008_I2C_BUS;
			buf[2] = msg[0].addr << 1;
			ret = it9303_ctrl_msg(dev, &req);
		}
	} else {
		ret = -EOPNOTSUPP;
	}

	mutex_unlock(&dev->i2c_mutex);

	return ret < 0 ? ret : num;
}

static u32 it9303_i2c_functionality(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C;
}

static const struct i2c_algorithm it9303_i2c_algo = {
	.master_xfer = it9303_i2c_master_xfer,
	.functionality = it9303_i2c_functionality,
};

/* --- IT9303 firmware download --- */

static int it9303_download_firmware_old(struct rqd8008_dev *dev,
					const struct firmware *fw)
{
	int ret, j, len;
	size_t i;
	struct it9303_usb_req req = { };
	struct it9303_usb_req req_fw_dl = { .cmd = CMD_FW_DL };
	u8 hdr_core;
	u16 hdr_data_len;
	const int max_data = 58;
	const size_t hdr_size = 7;

	for (i = fw->size; i >= hdr_size;) {
		hdr_core = fw->data[fw->size - i + 0];
		hdr_data_len = (fw->data[fw->size - i + 3] << 8) |
			       fw->data[fw->size - i + 4];

		if ((hdr_core != 1 && hdr_core != 2) ||
		    hdr_data_len > i - hdr_size)
			return -EINVAL;

		req.cmd = CMD_FW_DL_BEGIN;
		ret = it9303_ctrl_msg(dev, &req);
		if (ret < 0)
			return ret;

		for (j = hdr_size + hdr_data_len; j > 0; j -= max_data) {
			len = min(j, max_data);
			req_fw_dl.wlen = len;
			req_fw_dl.wbuf = &fw->data[fw->size - i +
						   hdr_size + hdr_data_len - j];
			ret = it9303_ctrl_msg(dev, &req_fw_dl);
			if (ret < 0)
				return ret;
		}

		req.cmd = CMD_FW_DL_END;
		ret = it9303_ctrl_msg(dev, &req);
		if (ret < 0)
			return ret;

		i -= hdr_data_len + hdr_size;
	}

	return i ? -EINVAL : 0;
}

static int it9303_download_firmware_scatter(struct rqd8008_dev *dev,
					    const struct firmware *fw)
{
	int ret;
	size_t i, i_prev;
	struct it9303_usb_req req_fw_dl = { .cmd = CMD_FW_SCATTER_WR };

	if (fw->size < 7)
		return -EINVAL;

	for (i = 7, i_prev = 0; i <= fw->size; i++) {
		if (i == fw->size ||
		    (i + 2 < fw->size && fw->data[i] == 0x03 &&
		     (fw->data[i + 1] == 0x00 || fw->data[i + 1] == 0x01) &&
		     fw->data[i + 2] == 0x00)) {
			if (i - i_prev > CTRL_BUF_LEN - 6)
				return -EINVAL;
			req_fw_dl.wlen = i - i_prev;
			req_fw_dl.wbuf = &fw->data[i_prev];
			i_prev = i;
			ret = it9303_ctrl_msg(dev, &req_fw_dl);
			if (ret < 0)
				return ret;
		}
	}

	return 0;
}

static int it9303_load_firmware(struct rqd8008_dev *dev)
{
	const struct firmware *fw;
	u8 wbuf[1] = { 1 };
	u8 rbuf[4];
	struct it9303_usb_req req_ver = {
		.cmd = CMD_FW_QUERYINFO,
		.wlen = sizeof(wbuf),
		.wbuf = wbuf,
		.rlen = sizeof(rbuf),
		.rbuf = rbuf,
	};
	struct it9303_usb_req req_boot = { .cmd = CMD_FW_BOOT };
	int ret;

	ret = it9303_rd_regs(dev, 0x1222, rbuf, 3);
	if (ret < 0)
		return ret;

	dev->chip_version = rbuf[0];
	dev->chip_type = (rbuf[2] << 8) | rbuf[1];

	ret = it9303_rd_reg(dev, 0x384f, &dev->prechip_version);
	if (ret < 0)
		return ret;

	if (dev->chip_type != 0x9306) {
		dev_dbg(&dev->udev->dev, "unsupported chip_type=0x%04x\n",
			dev->chip_type);
		return -ENODEV;
	}

	ret = it9303_ctrl_msg(dev, &req_ver);
	if (ret < 0)
		return ret;

	if (rbuf[0] || rbuf[1] || rbuf[2] || rbuf[3]) {
		dev_info(&dev->udev->dev,
			 "IT9303 warm, firmware version %u.%u.%u.%u\n",
			 rbuf[0], rbuf[1], rbuf[2], rbuf[3]);
		return 0;
	}

	ret = request_firmware(&fw, RQD8008_IT9303_FIRMWARE, &dev->udev->dev);
	if (ret) {
		dev_err(&dev->udev->dev, "failed to load firmware '%s' (%d)\n",
			RQD8008_IT9303_FIRMWARE, ret);
		return ret;
	}

	if (!fw->size) {
		release_firmware(fw);
		return -EINVAL;
	}

	if (fw->data[0] == 0x01)
		ret = it9303_download_firmware_old(dev, fw);
	else
		ret = it9303_download_firmware_scatter(dev, fw);

	release_firmware(fw);
	if (ret < 0)
		return ret;

	ret = it9303_ctrl_msg(dev, &req_boot);
	if (ret < 0)
		return ret;

	ret = it9303_ctrl_msg(dev, &req_ver);
	if (ret < 0)
		return ret;

	if (!(rbuf[0] || rbuf[1] || rbuf[2] || rbuf[3])) {
		dev_err(&dev->udev->dev, "IT9303 firmware did not boot\n");
		return -ENODEV;
	}

	dev_info(&dev->udev->dev,
		 "IT9303 booted, firmware version %u.%u.%u.%u\n",
		 rbuf[0], rbuf[1], rbuf[2], rbuf[3]);

	return 0;
}

/* --- RQD8008 board GPIO reset & IT9303 TS path configuration --- */

static int rqd8008_board_gpio_init(struct rqd8008_dev *dev)
{
	int ret = 0;
	enum it9303_gpio g;

	/* Assert GPIOH1 (demod #0 reset) and GPIOH14 (demod #1 reset) LOW */
	ret |= it9303_set_gpio_mode(dev, GPIOH1, GPIO_MODE_OUT);
	ret |= it9303_enable_gpio(dev, GPIOH1, GPIO_ENABLE);
	ret |= it9303_write_gpio(dev, GPIOH1, GPIO_LOW);

	ret |= it9303_set_gpio_mode(dev, GPIOH14, GPIO_MODE_OUT);
	ret |= it9303_enable_gpio(dev, GPIOH14, GPIO_ENABLE);
	ret |= it9303_write_gpio(dev, GPIOH14, GPIO_LOW);

	/* Set GPIOH2 and GPIOH3 output LOW */
	ret |= it9303_set_gpio_mode(dev, GPIOH2, GPIO_MODE_OUT);
	ret |= it9303_enable_gpio(dev, GPIOH2, GPIO_ENABLE);
	ret |= it9303_write_gpio(dev, GPIOH2, GPIO_LOW);

	ret |= it9303_set_gpio_mode(dev, GPIOH3, GPIO_MODE_OUT);
	ret |= it9303_enable_gpio(dev, GPIOH3, GPIO_ENABLE);
	ret |= it9303_write_gpio(dev, GPIOH3, GPIO_LOW);

	/* Enable outputs on GPIOH4..GPIOH7 */
	for (g = GPIOH4; g <= GPIOH7; g++) {
		ret |= it9303_set_gpio_mode(dev, g, GPIO_MODE_OUT);
		ret |= it9303_enable_gpio(dev, g, GPIO_ENABLE);
	}

	/* Configure GPIOH15..GPIOH16 as inputs */
	ret |= it9303_set_gpio_mode(dev, GPIOH15, GPIO_MODE_IN);
	ret |= it9303_enable_gpio(dev, GPIOH15, GPIO_ENABLE);
	ret |= it9303_set_gpio_mode(dev, GPIOH16, GPIO_MODE_IN);
	ret |= it9303_enable_gpio(dev, GPIOH16, GPIO_ENABLE);
	if (ret)
		return ret;

	msleep(50);

	/* Release GPIOH1 and GPIOH14 HIGH */
	ret |= it9303_write_gpio(dev, GPIOH1, GPIO_HIGH);
	ret |= it9303_write_gpio(dev, GPIOH14, GPIO_HIGH);
	if (ret)
		return ret;

	/* Pulse MP2IF reset */
	ret |= it9303_wr_reg(dev, 0xda1d, 0x01);
	msleep(10);
	ret |= it9303_wr_reg(dev, 0xda1d, 0x00);
	if (ret)
		return ret;

	/* Configure I2C master bus 1 clock (~400 kHz) */
	ret = it9303_wr_reg(dev, 0xf103, RQD8008_I2C_SPEED_400K);
	if (ret)
		return ret;

	/* Allow M88RS6060 demods to settle out of reset */
	msleep(20);

	return 0;
}

static int rqd8008_probe_m88rs6060_id(struct rqd8008_dev *dev, u8 addr)
{
	u8 reg = 0x00;
	u8 val = 0x00;
	struct i2c_msg msgs[2] = {
		{ .addr = addr, .flags = 0, .len = 1, .buf = &reg },
		{ .addr = addr, .flags = I2C_M_RD, .len = 1, .buf = &val },
	};
	int ret;

	ret = i2c_transfer(&dev->i2c_adap, msgs, 2);
	if (ret != 2)
		return -ENODEV;

	if (val != RQD8008_M88RS6060_CHIP_ID)
		return -ENODEV;

	return 0;
}

static int rqd8008_probe_avl6261_id(struct rqd8008_dev *dev, u8 addr)
{
	u8 abuf[3] = {
		(AVL6261_REG_FAMILY_ID >> 16) & 0xff,
		(AVL6261_REG_FAMILY_ID >> 8) & 0xff,
		AVL6261_REG_FAMILY_ID & 0xff,
	};
	u8 dbuf[4] = { };
	struct i2c_msg msgs[2] = {
		{ .addr = addr, .flags = 0, .len = sizeof(abuf), .buf = abuf },
		{ .addr = addr, .flags = I2C_M_RD, .len = sizeof(dbuf), .buf = dbuf },
	};
	u32 family_id;
	int ret;

	ret = i2c_transfer(&dev->i2c_adap, msgs, 2);
	if (ret != 2)
		return -ENODEV;

	family_id = ((u32)dbuf[0] << 24) | ((u32)dbuf[1] << 16) |
		    ((u32)dbuf[2] << 8) | dbuf[3];
	if (family_id != AVL6261_FAMILY_ID)
		return -ENODEV;

	return 0;
}

static int rqd8008_init_ts_bridge(struct rqd8008_dev *dev)
{
	u16 frame_size;
	u8 packet_size;
	u8 buf[2];
	int ret = 0;

	frame_size = (dev->udev->speed == USB_SPEED_FULL ?
		      RQD8008_FS_URB_PKTS : RQD8008_HS_URB_PKTS) *
		     RQD8008_TS_PKT_LEN / 4;
	packet_size = (dev->udev->speed == USB_SPEED_FULL ? 64 : 512) / 4;

	/* I2C bus clocks */
	ret |= it9303_wr_reg(dev, 0xf6a7, RQD8008_I2C_SPEED_400K);
	ret |= it9303_wr_reg(dev, 0xf103, RQD8008_I2C_SPEED_400K);

	/* Ignore sync byte: no */
	ret |= it9303_wr_reg(dev, 0xda1a, 0x00);

	/* DVB-T interrupt & mode enable, MPEG full speed */
	ret |= it9303_wr_reg_mask(dev, 0xf41f, 0x04, 0x04);
	ret |= it9303_wr_reg_mask(dev, 0xda10, 0x00, 0x01);
	ret |= it9303_wr_reg_mask(dev, 0xf41a, 0x01, 0x05);

	/* Hold MP2IF in reset while configuring EP4 */
	ret |= it9303_wr_reg_mask(dev, 0xda1d, 0x01, 0x01);

	/* Enable EP4 bulk-in, disable NAK (bit 5 = 0x20) */
	ret |= it9303_wr_reg_mask(dev, 0xdd11, 0x00, 0x20);
	ret |= it9303_wr_reg_mask(dev, 0xdd13, 0x00, 0x20);
	ret |= it9303_wr_reg_mask(dev, 0xdd11, 0x20, 0x20);

	buf[0] = frame_size & 0xff;
	buf[1] = (frame_size >> 8) & 0xff;
	ret |= it9303_wr_regs(dev, 0xdd88, buf, 2);
	ret |= it9303_wr_reg(dev, 0xdd0c, packet_size);

	ret |= it9303_wr_reg_mask(dev, 0xda05, 0x00, 0x01);
	ret |= it9303_wr_reg_mask(dev, 0xda06, 0x00, 0x01);
	ret |= it9303_wr_reg_mask(dev, 0xda1d, 0x00, 0x01);

	/* Reverse: no; pad drive strength */
	ret |= it9303_wr_reg(dev, 0xd920, 0x00);
	ret |= it9303_wr_reg(dev, 0xd833, 0x01);
	ret |= it9303_wr_reg(dev, 0xd830, 0x01);
	ret |= it9303_wr_reg(dev, 0xd831, 0x01);
	ret |= it9303_wr_reg(dev, 0xd832, 0x01);
	ret |= it9303_wr_reg(dev, 0x4976, 0x01);

	msleep(20);

	/* TS_PORT_0 (Frontend 0): serial, 188B, sync-byte remap -> 0x47 */
	ret |= it9303_wr_reg_mask(dev, 0xda58, 0x00, 0x01);
	ret |= it9303_wr_reg(dev, 0xda51, 0x00);
	ret |= it9303_wr_reg(dev, 0xda73, 0x01);
	ret |= it9303_wr_reg(dev, 0xda78, RQD8008_SYNC_PORT0);
	ret |= it9303_wr_reg(dev, 0xda4c, 0x00);

	/* TS_PORT_4 (Frontend 1): serial-only, 188B, sync-byte remap -> 0x57 */
	ret |= it9303_wr_reg(dev, 0xda55, 0x00);
	ret |= it9303_wr_reg(dev, 0xda77, 0x01);
	ret |= it9303_wr_reg(dev, 0xda7c, RQD8008_SYNC_PORT4);
	ret |= it9303_wr_reg(dev, 0xda50, 0x00);

	/* Ignore TS fail errors */
	ret |= it9303_wr_reg(dev, 0xda5a, 0x1f);

	return ret;
}

/* --- Shared EP 0x84 URB pool and sync-byte demuxing --- */

static void rqd8008_urb_complete(struct urb *urb)
{
	struct rqd8008_dev *dev = urb->context;
	u8 *buf = urb->transfer_buffer;
	int len = urb->actual_length;
	int pos = 0;
	int ret;

	switch (urb->status) {
	case 0:
	case -ETIMEDOUT:
		break;
	case -ECONNRESET:
	case -ENOENT:
	case -ESHUTDOWN:
		return;
	default:
		dev_dbg_ratelimited(&dev->udev->dev, "URB status=%d\n",
				    urb->status);
		goto resubmit;
	}

	while (pos + RQD8008_TS_PKT_LEN <= len) {
		u8 *pkt = &buf[pos];

		if (pkt[0] == RQD8008_SYNC_PORT0) {
			if (READ_ONCE(dev->adap[0].active))
				dvb_dmx_swfilter_packets(&dev->adap[0].demux,
							 pkt, 1);
			pos += RQD8008_TS_PKT_LEN;
		} else if (pkt[0] == RQD8008_SYNC_PORT4) {
			pkt[0] = 0x47;
			if (READ_ONCE(dev->adap[1].active))
				dvb_dmx_swfilter_packets(&dev->adap[1].demux,
							 pkt, 1);
			pos += RQD8008_TS_PKT_LEN;
		} else {
			pos++;
		}
	}

resubmit:
	if (READ_ONCE(dev->disconnected))
		return;

	ret = usb_submit_urb(urb, GFP_ATOMIC);
	if (ret && ret != -ENODEV && ret != -ENOENT && ret != -ESHUTDOWN)
		dev_err_ratelimited(&dev->udev->dev,
				    "failed to resubmit EP 0x84 URB (%d)\n",
				    ret);
}

static int rqd8008_alloc_urbs(struct rqd8008_dev *dev)
{
	int i;

	dev->urb_buf_size = (dev->udev->speed == USB_SPEED_FULL ?
			     RQD8008_FS_URB_PKTS : RQD8008_HS_URB_PKTS) *
			    RQD8008_TS_PKT_LEN;

	for (i = 0; i < RQD8008_NUM_URBS; i++) {
		dev->urbs[i] = usb_alloc_urb(0, GFP_KERNEL);
		if (!dev->urbs[i])
			goto err;

		dev->urb_bufs[i] = kmalloc(dev->urb_buf_size, GFP_KERNEL);
		if (!dev->urb_bufs[i])
			goto err;

		usb_fill_bulk_urb(dev->urbs[i], dev->udev,
				  usb_rcvbulkpipe(dev->udev, RQD8008_EP_TS_IN),
				  dev->urb_bufs[i], dev->urb_buf_size,
				  rqd8008_urb_complete, dev);
	}

	return 0;

err:
	while (--i >= 0) {
		usb_free_urb(dev->urbs[i]);
		dev->urbs[i] = NULL;
		kfree(dev->urb_bufs[i]);
		dev->urb_bufs[i] = NULL;
	}
	return -ENOMEM;
}

static void rqd8008_kill_urbs(struct rqd8008_dev *dev)
{
	int i;

	for (i = 0; i < RQD8008_NUM_URBS; i++) {
		if (dev->urbs[i])
			usb_kill_urb(dev->urbs[i]);
	}
}

static void rqd8008_free_urbs(struct rqd8008_dev *dev)
{
	int i;

	rqd8008_kill_urbs(dev);
	for (i = 0; i < RQD8008_NUM_URBS; i++) {
		usb_free_urb(dev->urbs[i]);
		dev->urbs[i] = NULL;
		kfree(dev->urb_bufs[i]);
		dev->urb_bufs[i] = NULL;
	}
}

static int rqd8008_submit_urbs(struct rqd8008_dev *dev)
{
	int i, ret;

	for (i = 0; i < RQD8008_NUM_URBS; i++) {
		ret = usb_submit_urb(dev->urbs[i], GFP_KERNEL);
		if (ret) {
			dev_err(&dev->udev->dev,
				"failed to submit EP 0x84 URB %d (%d)\n",
				i, ret);
			while (--i >= 0)
				usb_kill_urb(dev->urbs[i]);
			return ret;
		}
	}

	return 0;
}

static int rqd8008_start_feed(struct dvb_demux_feed *feed)
{
	struct rqd8008_adapter *adap = feed->demux->priv;
	struct rqd8008_dev *dev = adap->dev;
	int ret = 0;

	mutex_lock(&dev->stream_mutex);

	if (dev->disconnected) {
		ret = -ENODEV;
		goto out;
	}

	if (adap->feed_count++ > 0)
		goto out;

	WRITE_ONCE(adap->active, true);

	if (dev->stream_users == 0) {
		ret = rqd8008_submit_urbs(dev);
		if (ret) {
			WRITE_ONCE(adap->active, false);
			adap->feed_count--;
			goto out;
		}
	}
	dev->stream_users++;

	ret = it9303_wr_reg(dev, adap->ts_en_reg, 0x01);
	if (ret) {
		dev_err(&dev->udev->dev,
			"failed to enable TS port for adapter %u (%d)\n",
			adap->index, ret);
		WRITE_ONCE(adap->active, false);
		adap->feed_count--;
		if (--dev->stream_users == 0)
			rqd8008_kill_urbs(dev);
	}

out:
	mutex_unlock(&dev->stream_mutex);
	return ret;
}

static int rqd8008_stop_feed(struct dvb_demux_feed *feed)
{
	struct rqd8008_adapter *adap = feed->demux->priv;
	struct rqd8008_dev *dev = adap->dev;

	mutex_lock(&dev->stream_mutex);

	if (adap->feed_count <= 0)
		goto out;

	if (--adap->feed_count > 0)
		goto out;

	WRITE_ONCE(adap->active, false);

	if (!dev->disconnected)
		it9303_wr_reg(dev, adap->ts_en_reg, 0x00);

	if (dev->stream_users > 0 && --dev->stream_users == 0)
		rqd8008_kill_urbs(dev);

out:
	mutex_unlock(&dev->stream_mutex);
	return 0;
}

/* --- Adapter & frontend registration --- */

static int rqd8008_register_adapter(struct rqd8008_adapter *adap)
{
	struct rqd8008_dev *dev = adap->dev;
	int ret;

	ret = dvb_register_adapter(&adap->dvb_adap, KBUILD_MODNAME,
				   THIS_MODULE, &dev->udev->dev, adapter_nr);
	if (ret < 0)
		return ret;

	adap->dvb_adap.priv = adap;

	adap->demux.dmx.capabilities = DMX_TS_FILTERING | DMX_SECTION_FILTERING;
	adap->demux.priv = adap;
	adap->demux.filternum = 256;
	adap->demux.feednum = 256;
	adap->demux.start_feed = rqd8008_start_feed;
	adap->demux.stop_feed = rqd8008_stop_feed;

	ret = dvb_dmx_init(&adap->demux);
	if (ret < 0)
		goto err_unreg_adap;

	adap->dmxdev.filternum = 256;
	adap->dmxdev.demux = &adap->demux.dmx;
	adap->dmxdev.capabilities = 0;

	ret = dvb_dmxdev_init(&adap->dmxdev, &adap->dvb_adap);
	if (ret < 0)
		goto err_dmx_release;

	if (adap->fe_type == RQD8008_FE_M88RS6060) {
		struct m88rs6060_cfg fe_cfg = {
			.fe = &adap->fe,
			.demod_adr = adap->demod_addr,
			.tuner_adr = RQD8008_TUNER_ADDR,
			.ts_mode = MtFeTsOutMode_Serial,
			.ts_pinswitch = false,
			.ts_autoclock = true,
			.ts_clk_pol = adap->ts_clk_pol,
			.clk = RQD8008_DEMOD_CLK,
			.i2c_wr_max = RQD8008_I2C_WR_MAX,
			.envelope_mode = 0,
			.repeater_value = 0x11,
			.disable_22k = false,
			.num = adap->index,
		};

		adap->i2c_client = dvb_module_probe("m88rs6060", NULL,
						    &dev->i2c_adap,
						    adap->demod_addr, &fe_cfg);
		if (!adap->i2c_client || !adap->fe) {
			dev_err(&dev->udev->dev,
				"failed to attach M88RS6060 at I2C 0x%02x (adapter %u)\n",
				adap->demod_addr, adap->index);
			ret = -ENODEV;
			goto err_dmxdev_release;
		}
	} else if (adap->fe_type == RQD8008_FE_AVL6261) {
		struct avl6261_config avl_cfg = {
			.i2c_addr = adap->demod_addr,
			.xtal_idx = 1, /* 27 MHz */
			.ts_clk_pol = 0, /* falling edge per RQD8008 */
			.agc_pol = 1,
			.agc_pwm_min = 0x41f0, /* 2450 mV for RT710/RT720 */
			.use_gpio_lnb = true,  /* Pin3=LNB_PWR, Pin4=13V/18V */
		};
		struct rt710_config rt_cfg = {
			.xtal = 27000,
			.loop_through = false,
			.clock_out = false,
			.signal_output_mode = RT710_SIGNAL_OUTPUT_DIFFERENTIAL,
			.agc_mode = RT710_AGC_NEGATIVE,
			.vga_atten_mode = RT710_VGA_ATTEN_OFF,
			.fine_gain = RT710_FINE_GAIN_3DB,
			.scan_mode = RT710_SCAN_MANUAL,
		};

		adap->fe = dvb_attach(avl6261_attach, &avl_cfg, &dev->i2c_adap);
		if (!adap->fe) {
			dev_err(&dev->udev->dev,
				"failed to attach AVL6261 at I2C 0x%02x (adapter %u)\n",
				adap->demod_addr, adap->index);
			ret = -ENODEV;
			goto err_dmxdev_release;
		}

		if (!dvb_attach(rt710_attach, adap->fe, &dev->i2c_adap,
				RQD8008_RT710_ADDR, &rt_cfg)) {
			dev_err(&dev->udev->dev,
				"failed to attach RT710 at I2C 0x%02x (adapter %u)\n",
				RQD8008_RT710_ADDR, adap->index);
			dvb_frontend_detach(adap->fe);
			adap->fe = NULL;
			ret = -ENODEV;
			goto err_dmxdev_release;
		}
	} else {
		ret = -ENODEV;
		goto err_dmxdev_release;
	}

	ret = dvb_register_frontend(&adap->dvb_adap, adap->fe);
	if (ret < 0)
		goto err_fe_release;

	adap->present = true;
	dev_info(&dev->udev->dev,
		 "registered adapter %u: %s @ 0x%02x (sync=0x%02x)\n",
		 adap->index,
		 adap->fe_type == RQD8008_FE_M88RS6060 ? "M88RS6060" : "AVL6261+RT710",
		 adap->demod_addr, adap->sync_byte);

	return 0;

err_fe_release:
	if (adap->i2c_client) {
		dvb_module_release(adap->i2c_client);
		adap->i2c_client = NULL;
	} else if (adap->fe) {
		dvb_frontend_detach(adap->fe);
	}
	adap->fe = NULL;
err_dmxdev_release:
	dvb_dmxdev_release(&adap->dmxdev);
err_dmx_release:
	dvb_dmx_release(&adap->demux);
err_unreg_adap:
	dvb_unregister_adapter(&adap->dvb_adap);
	return ret;
}

static void rqd8008_unregister_adapter(struct rqd8008_adapter *adap)
{
	if (!adap->present)
		return;

	WRITE_ONCE(adap->active, false);
	if (adap->fe)
		dvb_unregister_frontend(adap->fe);
	if (adap->i2c_client) {
		dvb_module_release(adap->i2c_client);
		adap->i2c_client = NULL;
	} else if (adap->fe) {
		dvb_frontend_detach(adap->fe);
	}
	adap->fe = NULL;
	dvb_dmxdev_release(&adap->dmxdev);
	dvb_dmx_release(&adap->demux);
	dvb_unregister_adapter(&adap->dvb_adap);
	adap->present = false;
}

/* --- USB driver probe & disconnect --- */

static int rqd8008_probe(struct usb_interface *intf,
			 const struct usb_device_id *id)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	struct rqd8008_dev *dev;
	bool fe0_found, fe1_found;
	int ret, registered = 0;

	dev = kzalloc(sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->udev = usb_get_dev(udev);
	dev->intf = intf;
	mutex_init(&dev->usb_mutex);
	mutex_init(&dev->i2c_mutex);
	mutex_init(&dev->stream_mutex);

	/* Static per-adapter hardware routing */
	dev->adap[0].dev = dev;
	dev->adap[0].index = 0;
	dev->adap[0].demod_addr = RQD8008_DEMOD0_ADDR;
	dev->adap[0].ts_clk_pol = 0; /* rising edge: reg 0xfd = 0x86 */
	dev->adap[0].sync_byte = RQD8008_SYNC_PORT0;
	dev->adap[0].ts_en_reg = 0xda4c; /* TS_PORT_0 enable */

	dev->adap[1].dev = dev;
	dev->adap[1].index = 1;
	dev->adap[1].demod_addr = RQD8008_DEMOD1_ADDR;
	dev->adap[1].ts_clk_pol = 1; /* falling edge: reg 0xfd = 0xc6 */
	dev->adap[1].sync_byte = RQD8008_SYNC_PORT4;
	dev->adap[1].ts_en_reg = 0xda50; /* TS_PORT_4 enable */

	ret = it9303_load_firmware(dev);
	if (ret)
		goto err_put_dev;

	ret = rqd8008_board_gpio_init(dev);
	if (ret)
		goto err_put_dev;

	/* Register IT9303 I2C master bus 1 */
	strscpy(dev->i2c_adap.name, "IT9303 RQD8008 I2C",
		sizeof(dev->i2c_adap.name));
	dev->i2c_adap.algo = &it9303_i2c_algo;
	dev->i2c_adap.owner = THIS_MODULE;
	dev->i2c_adap.dev.parent = &udev->dev;
	i2c_set_adapdata(&dev->i2c_adap, dev);

	ret = i2c_add_adapter(&dev->i2c_adap);
	if (ret)
		goto err_put_dev;
	dev->i2c_registered = true;

	/*
	 * Coexistence check for shared USB ID 048d:9306 (e.g. AVL6381 DTMB):
	 * detect either Montage M88RS6060 (0x69/0x6b) or Availink AVL6261
	 * (0x14/0x15, family 0x62615ca8).
	 */
	fe0_found = (rqd8008_probe_m88rs6060_id(dev, RQD8008_DEMOD0_ADDR) == 0);
	fe1_found = (rqd8008_probe_m88rs6060_id(dev, RQD8008_DEMOD1_ADDR) == 0);
	if (fe0_found || fe1_found) {
		if (fe0_found) {
			dev->adap[0].fe_type = RQD8008_FE_M88RS6060;
			dev->adap[0].demod_addr = RQD8008_DEMOD0_ADDR;
		}
		if (fe1_found) {
			dev->adap[1].fe_type = RQD8008_FE_M88RS6060;
			dev->adap[1].demod_addr = RQD8008_DEMOD1_ADDR;
		}
	} else {
		/* Allow Availink demods up to 150 ms total out of reset */
		msleep(130);
		fe0_found = (rqd8008_probe_avl6261_id(dev, RQD8008_AVL6261_ADDR0) == 0);
		fe1_found = (rqd8008_probe_avl6261_id(dev, RQD8008_AVL6261_ADDR1) == 0);
		if (fe0_found) {
			dev->adap[0].fe_type = RQD8008_FE_AVL6261;
			dev->adap[0].demod_addr = RQD8008_AVL6261_ADDR0;
		}
		if (fe1_found) {
			dev->adap[1].fe_type = RQD8008_FE_AVL6261;
			dev->adap[1].demod_addr = RQD8008_AVL6261_ADDR1;
		}
	}

	if (!fe0_found && !fe1_found) {
		dev_dbg(&udev->dev,
			"no M88RS6060 (0x%02x/0x%02x) or AVL6261 (0x%02x/0x%02x) found, declining device\n",
			RQD8008_DEMOD0_ADDR, RQD8008_DEMOD1_ADDR,
			RQD8008_AVL6261_ADDR0, RQD8008_AVL6261_ADDR1);
		ret = -ENODEV;
		goto err_del_i2c;
	}

	ret = rqd8008_init_ts_bridge(dev);
	if (ret)
		goto err_del_i2c;

	ret = rqd8008_alloc_urbs(dev);
	if (ret)
		goto err_del_i2c;

	if (fe0_found) {
		ret = rqd8008_register_adapter(&dev->adap[0]);
		if (ret == 0)
			registered++;
		else
			dev_warn(&udev->dev,
				 "adapter 0 init failed (%d)\n", ret);
	}

	if (fe1_found) {
		ret = rqd8008_register_adapter(&dev->adap[1]);
		if (ret == 0)
			registered++;
		else
			dev_warn(&udev->dev,
				 "adapter 1 init failed (%d)\n", ret);
	}

	if (!registered) {
		ret = -ENODEV;
		goto err_free_urbs;
	}

	usb_set_intfdata(intf, dev);
	dev_info(&udev->dev,
		 "Runqida RQD8008 initialized (%d DVB-S/S2/S2X adapter%s)\n",
		 registered, registered == 1 ? "" : "s");

	return 0;

err_free_urbs:
	rqd8008_free_urbs(dev);
err_del_i2c:
	if (dev->i2c_registered)
		i2c_del_adapter(&dev->i2c_adap);
err_put_dev:
	usb_put_dev(dev->udev);
	kfree(dev);
	return ret;
}

static void rqd8008_disconnect(struct usb_interface *intf)
{
	struct rqd8008_dev *dev = usb_get_intfdata(intf);
	int i;

	if (!dev)
		return;

	usb_set_intfdata(intf, NULL);

	mutex_lock(&dev->stream_mutex);
	WRITE_ONCE(dev->disconnected, true);
	rqd8008_kill_urbs(dev);
	dev->stream_users = 0;
	mutex_unlock(&dev->stream_mutex);

	for (i = RQD8008_NUM_ADAPTERS - 1; i >= 0; i--)
		rqd8008_unregister_adapter(&dev->adap[i]);

	rqd8008_free_urbs(dev);

	if (dev->i2c_registered)
		i2c_del_adapter(&dev->i2c_adap);

	usb_put_dev(dev->udev);
	kfree(dev);
}

static const struct usb_device_id rqd8008_id_table[] = {
	{ USB_DEVICE(RQD8008_USB_VID, RQD8008_USB_PID) },
	{ }
};
MODULE_DEVICE_TABLE(usb, rqd8008_id_table);

static struct usb_driver rqd8008_usb_driver = {
	.name = KBUILD_MODNAME,
	.id_table = rqd8008_id_table,
	.probe = rqd8008_probe,
	.disconnect = rqd8008_disconnect,
	.no_dynamic_id = 0,
	.soft_unbind = 1,
};

module_usb_driver(rqd8008_usb_driver);

MODULE_SOFTDEP("pre: m88rs6060 avl6261 rt710");
MODULE_DESCRIPTION("Runqida RQD8008 DVB-S/S2/S2X USB driver (IT9303 + M88RS6060 / AVL6261+RT710)");
MODULE_AUTHOR("DVB-IP Project");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(RQD8008_IT9303_FIRMWARE);
