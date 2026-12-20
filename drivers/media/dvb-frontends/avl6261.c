// SPDX-License-Identifier: GPL-2.0-only
/*
 * Availink AVL6221A/C and AVL6261A/C (family 0x62615ca8) DVB-S/S2/S2X
 * demodulator driver.
 *
 * Derived from the GPL-2.0 udtv-avl62x1 driver.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>

#include <media/dvb_frontend.h>

#include "avl6261.h"

#define AVL6261_FIRMWARE		"dvb-demod-avl62x1-dvbsx.fw"

/* Core identification and boot/ready registers */
#define AVL6261_REG_CHIP_ID		0x100084
#define AVL6261_REG_READY_WORD		0x0000a0
#define AVL6261_REG_PATCH_VER		0x0000a8
#define AVL6261_REG_CORE_RESET_B	0x110840
#define AVL6261_READY_MAGIC		0x5aa57ff7

/* DMA engine registers used by Patch VM v3 */
#define AVL6261_REG_DMA_STATUS		0x110048
#define AVL6261_REG_DMA_START_ADDR	0x110050

/* Command mailboxes (16-bit big-endian) */
#define AVL6261_REG_RXOP_CMD		0x000200
#define AVL6261_REG_XTAL_IDX		0x000205
#define AVL6261_REG_PATCH_ARG_PTR	0x000258

#define AVL6261_CMD_BOOT		0x01
#define AVL6261_CMD_ACQUIRE		0x02
#define AVL6261_CMD_HALT		0x03
#define AVL6261_CMD_PATCH_OP3		0x15
#define AVL6261_CMD_PATCH_CRC		0x16
#define AVL6261_CMD_PATCH_OP1		0x17
#define AVL6261_CMD_PATCH_DECOMP	0x18

/* Demodulator status and configuration registers */
#define AVL6261_REG_RSSI		0x0000e8
#define AVL6261_REG_LOCK_STATUS		0x000408
#define AVL6261_REG_SNR_CDB		0x000412

#define AVL6261_REG_SYMBOL_RATE		0x000804
#define AVL6261_REG_AGC_POL		0x00080f
#define AVL6261_REG_RF_CFG0		0x00082d
#define AVL6261_REG_SPEC_INV		0x00082e
#define AVL6261_REG_RF_CFG1		0x00082f
#define AVL6261_REG_CARRIER_OFFSET	0x000830
#define AVL6261_REG_SYS_CLK		0x00083c
#define AVL6261_REG_FEC_CLK		0x000840
#define AVL6261_REG_MPEG_CLK		0x000848
#define AVL6261_REG_LOCK_MANUAL		0x000851
#define AVL6261_REG_LOCK_AUTO_IQ	0x000852
#define AVL6261_REG_PL_SCRAM_KEY	0x00085c
#define AVL6261_REG_AGC_PWM_MAX		0x000864
#define AVL6261_REG_AGC_PWM_MIN		0x000866

#define AVL6261_PL_SCRAM_AUTO		0x00800000U
#define AVL6261_PL_SCRAM_XSTATE		0x00040000U
#define AVL6261_PL_SCRAM_MASK		0x0003ffffU

/* Stream processor / TS output registers */
#define AVL6261_REG_TS_ERR_POL		0xa00209
#define AVL6261_REG_TS_CTRL0		0xa0020a
#define AVL6261_REG_TS_CLK_POL		0xa0020b
#define AVL6261_REG_TS_MODE		0xa0020c
#define AVL6261_REG_TS_SER_PIN		0xa0020f
#define AVL6261_REG_TS_CLK_MODE		0xa00235
#define AVL6261_REG_TS_CTRL1		0xa00236
#define AVL6261_REG_TS_FORMAT		0xa00237

#define AVL6261_REG_SP_STREAM_TYPE	0xa00605
#define AVL6261_REG_SP_PLP_ID		0xa00606
#define AVL6261_REG_SP_ISI		0xa0060a
#define AVL6261_REG_SP_T2MI_PID		0xa0061a

#define AVL6261_REG_TS_TRISTATE_8	0xb08410
#define AVL6261_REG_TS_TRISTATE_32	0xb08420

/* Tuner I2C repeater registers */
#define AVL6261_I2C_RESET		0x118000
#define AVL6261_I2C_CTRL		0x118004
#define AVL6261_I2C_CLK_DIV		0x118018
#define AVL6261_I2C_GATE		0x11801c

/* Pinmux / GPIO registers */
#define AVL6261_PIN_AGC0		0x120000
#define AVL6261_PIN_LNB_POL		0x120008	/* GPIO Pin 4: 0=13V(V), 1=18V(H) */
#define AVL6261_PIN_LNB_PWR		0x12000c	/* GPIO Pin 3: 0=OFF, 1=ON */
#define AVL6261_PIN_AGC1		0x120010
#define AVL6261_PIN_TUNER_I2C0		0x120014
#define AVL6261_PIN_TUNER_I2C1		0x120018
#define AVL6261_PIN_TUNER_I2C2		0x12009c
#define AVL6261_PIN_TUNER_I2C3		0x1200a0
#define AVL6261_REG_AGC_PWM_EN		0x160900

/* DiSEqC registers */
#define AVL6261_DISEQC_TX_CTRL		0x16c000
#define AVL6261_DISEQC_TONE_FRAC_N	0x16c004
#define AVL6261_DISEQC_TONE_FRAC_D	0x16c008
#define AVL6261_DISEQC_TX_ST		0x16c00c
#define AVL6261_DISEQC_RX_TIMEOUT	0x16c014
#define AVL6261_DISEQC_RX_CTRL		0x16c01c
#define AVL6261_DISEQC_SRST		0x16c020
#define AVL6261_DISEQC_SAMP_FRAC_N	0x16c028
#define AVL6261_DISEQC_SAMP_FRAC_D	0x16c02c
#define AVL6261_DISEQC_TX_FIFO		0x16c080

#define AVL6261_TARGET_MPEG_CLK_HZ	130000000U
#define AVL6261_DEFAULT_SR_HZ		27500000U
#define AVL6261_LOW_SR_THRESH_HZ	15000000U
#define AVL6261_I2C_CHUNK_LEN		48	/* 3 + 48 = 51B <= IT9303 53B */
#define AVL6261_PATCH_VAR_COUNT		32
#define AVL6261_SNR_MAX_CDB		2500U

enum avl6261_diseqc_state {
	AVL6261_DOS_UNINIT = 0,
	AVL6261_DOS_INIT = 1,
	AVL6261_DOS_CONTINUOUS = 2,
	AVL6261_DOS_TONE = 3,
	AVL6261_DOS_MODULATION = 4,
};

struct avl6261_priv {
	struct i2c_adapter *i2c;
	struct avl6261_config cfg;
	u32 chip_id;
	struct dvb_frontend fe;
	struct mutex lock;

	const struct firmware *fw;

	u32 sys_clk_hz;
	u32 fec_clk_hz;
	u32 mpeg_clk_hz;

	enum avl6261_diseqc_state diseqc_state;
	enum fe_sec_voltage lnb_voltage;
	bool inited;
};

static u32 avl6261_be32(const u8 *p)
{
	return ((u32)p[0] << 24) | ((u32)p[1] << 16) |
	       ((u32)p[2] << 8) | p[3];
}

static u16 avl6261_be16(const u8 *p)
{
	return ((u16)p[0] << 8) | p[1];
}

static u16 avl6261_scale_relative(u32 val, u32 max_val)
{
	if (val >= max_val)
		return 65535;
	return div_u64((u64)val * 65535, max_val);
}

static int avl6261_i2c_wr(struct avl6261_priv *priv, const u8 *buf, int len)
{
	struct i2c_msg msg = {
		.addr = priv->cfg.i2c_addr,
		.flags = 0,
		.buf = (u8 *)buf,
		.len = len,
	};
	int ret = i2c_transfer(priv->i2c, &msg, 1);

	return ret == 1 ? 0 : (ret < 0 ? ret : -EREMOTEIO);
}

static int avl6261_wr_reg(struct avl6261_priv *priv, u32 addr,
			  u32 data, int size)
{
	u8 buf[3 + 4];
	int i;

	buf[0] = (addr >> 16) & 0xff;
	buf[1] = (addr >> 8) & 0xff;
	buf[2] = addr & 0xff;
	for (i = 0; i < size; i++)
		buf[3 + i] = (data >> (8 * (size - 1 - i))) & 0xff;

	return avl6261_i2c_wr(priv, buf, 3 + size);
}

static int avl6261_rd_reg(struct avl6261_priv *priv, u32 addr,
			  u32 *data, int size)
{
	u8 abuf[3] = { (addr >> 16) & 0xff, (addr >> 8) & 0xff, addr & 0xff };
	u8 dbuf[4];
	struct i2c_msg msgs[2] = {
		{
			.addr = priv->cfg.i2c_addr,
			.flags = 0,
			.buf = abuf,
			.len = sizeof(abuf),
		},
		{
			.addr = priv->cfg.i2c_addr,
			.flags = I2C_M_RD,
			.buf = dbuf,
			.len = size,
		},
	};
	int ret, i;

	ret = i2c_transfer(priv->i2c, msgs, 2);
	if (ret != 2)
		return ret < 0 ? ret : -EREMOTEIO;

	*data = 0;
	for (i = 0; i < size; i++)
		*data |= (u32)dbuf[i] << (8 * (size - 1 - i));
	return 0;
}

#define A62_WR8(_p, _a, _v)	avl6261_wr_reg(_p, _a, _v, 1)
#define A62_WR16(_p, _a, _v)	avl6261_wr_reg(_p, _a, _v, 2)
#define A62_WR32(_p, _a, _v)	avl6261_wr_reg(_p, _a, _v, 4)
#define A62_RD8(_p, _a, _v)	avl6261_rd_reg(_p, _a, _v, 1)
#define A62_RD16(_p, _a, _v)	avl6261_rd_reg(_p, _a, _v, 2)
#define A62_RD32(_p, _a, _v)	avl6261_rd_reg(_p, _a, _v, 4)

static int avl6261_wr_mem(struct avl6261_priv *priv, u32 dest_addr,
			  const u8 *src, size_t len)
{
	u8 buf[3 + AVL6261_I2C_CHUNK_LEN];
	size_t off = 0;
	int ret;

	while (off < len) {
		size_t chunk = min_t(size_t, len - off, AVL6261_I2C_CHUNK_LEN);
		u32 addr = dest_addr + off;

		buf[0] = (addr >> 16) & 0xff;
		buf[1] = (addr >> 8) & 0xff;
		buf[2] = addr & 0xff;
		memcpy(&buf[3], src + off, chunk);

		ret = avl6261_i2c_wr(priv, buf, 3 + chunk);
		if (ret)
			return ret;
		off += chunk;
	}
	return 0;
}

static int avl6261_send_cmd(struct avl6261_priv *priv, u32 reg, u8 cmd)
{
	u32 val = 0;
	int tries, ret;

	for (tries = 0; tries < 51; tries++) {
		ret = A62_RD16(priv, reg, &val);
		if (ret)
			return ret;
		if (!val)
			break;
		usleep_range(9000, 11000);
	}
	if (val)
		return -ETIMEDOUT;

	ret = A62_WR16(priv, reg, cmd);
	if (ret)
		return ret;

	for (tries = 0; tries < 51; tries++) {
		ret = A62_RD16(priv, reg, &val);
		if (ret)
			return ret;
		if (!val)
			return 0;
		usleep_range(9000, 11000);
	}
	return -ETIMEDOUT;
}

static int avl6261_rxop(struct avl6261_priv *priv, u8 cmd)
{
	return avl6261_send_cmd(priv, AVL6261_REG_RXOP_CMD, cmd);
}

static bool avl6261_read_word(const struct firmware *fw, size_t *idx, u32 *out)
{
	if (*idx + 4 > fw->size)
		return false;
	*out = avl6261_be32(fw->data + *idx);
	*idx += 4;
	return true;
}

static int avl6261_validate_fw(const struct firmware *fw)
{
	u32 ver, total_words, data_start, meta_words, script_len, family;
	size_t hdr_words;

	if (!fw || fw->size < 40 || (fw->size & 3))
		return -EINVAL;

	ver = avl6261_be32(fw->data + 0);
	total_words = avl6261_be32(fw->data + 4);
	data_start = avl6261_be32(fw->data + 16);
	meta_words = avl6261_be32(fw->data + 20);

	if (((ver >> 8) & 0xff) != 3)
		return -EINVAL;
	if ((size_t)total_words * 4 != fw->size)
		return -EINVAL;
	if (meta_words < 2 || (6 + (size_t)meta_words + 1) * 4 > fw->size)
		return -EINVAL;

	family = avl6261_be32(fw->data + 28);
	if (family != AVL6261_FAMILY_ID)
		return -EINVAL;

	hdr_words = 6 + meta_words + 1;
	script_len = avl6261_be32(fw->data + (hdr_words - 1) * 4);
	if (hdr_words + script_len != data_start ||
	    (size_t)data_start * 4 > fw->size)
		return -EINVAL;

	return 0;
}

static int avl6261_parse_patch(struct avl6261_priv *priv,
			       const struct firmware *fw)
{
	u32 vars[AVL6261_PATCH_VAR_COUNT] = {};
	u32 arg_buf, data_start, meta_words, script_len;
	size_t idx, script_end;
	int ret;

	arg_buf = avl6261_be32(fw->data + 12);
	data_start = avl6261_be32(fw->data + 16);
	meta_words = avl6261_be32(fw->data + 20);

	idx = (6 + meta_words) * 4;
	if (!avl6261_read_word(fw, &idx, &script_len))
		return -EINVAL;
	script_end = idx + (size_t)script_len * 4;
	if (script_end > fw->size)
		return -EINVAL;

	while (idx < script_end) {
		size_t cmd_start = idx;
		u32 block_words, cond_cnt, opcode;

		if (!avl6261_read_word(fw, &idx, &block_words) ||
		    !avl6261_read_word(fw, &idx, &cond_cnt))
			return -EINVAL;

		if (cond_cnt > 0) {
			u32 acc = 0, i;

			for (i = 0; i < cond_cnt; i++) {
				u32 cop, val, uop, bop;

				if (!avl6261_read_word(fw, &idx, &cop) ||
				    !avl6261_read_word(fw, &idx, &val))
					return -EINVAL;

				bop = cop & 0xff;
				uop = (cop >> 8) & 0xff;

				if ((cop & 0x30000) == 0 && bop != 6) {
					if (val >= AVL6261_PATCH_VAR_COUNT)
						return -EINVAL;
					val = vars[val];
				}

				if (uop == 1)
					val = !val;
				else if (uop == 2)
					val = ~val;

				switch (bop) {
				case 0:
					acc = val;
					break;
				case 1:
					acc = acc && val;
					break;
				case 2:
					acc = acc || val;
					break;
				case 3:
					acc &= val;
					break;
				case 4:
					acc |= val;
					break;
				case 5:
					acc = (acc == val);
					break;
				case 6:
					if (val >= AVL6261_PATCH_VAR_COUNT)
						return -EINVAL;
					vars[val] = acc;
					break;
				case 7:
					acc = (acc != val);
					break;
				default:
					return -EINVAL;
				}
			}

			if (!acc) {
				size_t next = cmd_start + (size_t)block_words * 4;

				if (next <= cmd_start || next > script_end)
					return -EINVAL;
				idx = next;
				continue;
			}
		}

		if (!avl6261_read_word(fw, &idx, &opcode))
			return -EINVAL;

		switch (opcode) {
		case 0: {
			u32 exp_crc, start, len, skip, dst_var, got_crc = 0;

			if (!avl6261_read_word(fw, &idx, &exp_crc) ||
			    !avl6261_read_word(fw, &idx, &start) ||
			    !avl6261_read_word(fw, &idx, &len) ||
			    !avl6261_read_word(fw, &idx, &skip) ||
			    !avl6261_read_word(fw, &idx, &dst_var) ||
			    dst_var >= AVL6261_PATCH_VAR_COUNT)
				return -EINVAL;

			ret = A62_WR32(priv, AVL6261_REG_PATCH_ARG_PTR, arg_buf);
			ret |= A62_WR32(priv, arg_buf + 0, start);
			ret |= A62_WR32(priv, arg_buf + 4, len);
			if (!ret)
				ret = avl6261_rxop(priv, AVL6261_CMD_PATCH_CRC);
			if (!ret)
				ret = A62_RD32(priv, arg_buf + 8, &got_crc);
			if (ret)
				return ret;

			vars[dst_var] = (got_crc == exp_crc);
			if (skip > 1)
				idx += (size_t)(skip - 1) * 4;
			break;
		}
		case 1: {
			u32 skip, dst_var;

			if (!avl6261_read_word(fw, &idx, &skip) ||
			    !avl6261_read_word(fw, &idx, &dst_var) ||
			    dst_var >= AVL6261_PATCH_VAR_COUNT)
				return -EINVAL;

			ret = avl6261_rxop(priv, AVL6261_CMD_PATCH_OP1);
			vars[dst_var] = (ret == 0);
			if (skip > 1)
				idx += (size_t)(skip - 1) * 4;
			break;
		}
		case 2: {
			u32 word_cnt, dst_addr, data_woff, skip;
			size_t src_off, byte_len;

			if (!avl6261_read_word(fw, &idx, &word_cnt) ||
			    !avl6261_read_word(fw, &idx, &dst_addr) ||
			    !avl6261_read_word(fw, &idx, &data_woff) ||
			    !avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;

			src_off = (size_t)(data_start + data_woff) * 4;
			byte_len = (size_t)word_cnt * 4;
			if (src_off > fw->size || byte_len > fw->size - src_off)
				return -EINVAL;

			ret = avl6261_wr_mem(priv, dst_addr,
					     fw->data + src_off, byte_len);
			if (ret)
				return ret;
			idx += (size_t)skip * 4;
			break;
		}
		case 3: {
			u32 dst_addr, n_triples, skip;
			size_t byte_len;

			if (!avl6261_read_word(fw, &idx, &dst_addr) ||
			    !avl6261_read_word(fw, &idx, &n_triples))
				return -EINVAL;

			byte_len = (size_t)n_triples * 12;
			if (byte_len > script_end - idx)
				return -EINVAL;

			ret = avl6261_wr_mem(priv, dst_addr,
					     fw->data + idx, byte_len);
			idx += byte_len;
			if (!avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;
			if (!ret)
				ret = A62_WR32(priv, AVL6261_REG_PATCH_ARG_PTR,
					       dst_addr);
			if (!ret)
				ret = avl6261_rxop(priv, AVL6261_CMD_PATCH_OP3);
			if (ret)
				return ret;
			idx += (size_t)skip * 4;
			break;
		}
		case 4: {
			u32 mode, a1, a2, a3 = 0, a4 = 0, skip;

			if (!avl6261_read_word(fw, &idx, &mode) ||
			    !avl6261_read_word(fw, &idx, &a1) ||
			    !avl6261_read_word(fw, &idx, &a2))
				return -EINVAL;
			if (mode == 0 &&
			    (!avl6261_read_word(fw, &idx, &a3) ||
			     !avl6261_read_word(fw, &idx, &a4)))
				return -EINVAL;
			if (!avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;

			ret = A62_WR32(priv, AVL6261_REG_PATCH_ARG_PTR, arg_buf);
			ret |= A62_WR32(priv, arg_buf + 0, mode);
			ret |= A62_WR32(priv, arg_buf + 4, a1);
			ret |= A62_WR32(priv, arg_buf + 8, a2);
			if (mode == 0) {
				ret |= A62_WR32(priv, arg_buf + 12, a3);
				ret |= A62_WR32(priv, arg_buf + 16, a4);
			}
			if (!ret)
				ret = avl6261_rxop(priv, AVL6261_CMD_PATCH_DECOMP);
			if (ret)
				return ret;
			idx += (size_t)skip * 4;
			break;
		}
		case 5:
		case 6: {
			u32 skip;

			if (!avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;
			ret = A62_WR32(priv, AVL6261_REG_CORE_RESET_B,
				       opcode == 5 ? 1 : 0);
			if (ret)
				return ret;
			idx += (size_t)skip * 4;
			break;
		}
		case 7: {
			u32 size, addr, val, skip;

			if (!avl6261_read_word(fw, &idx, &size) ||
			    !avl6261_read_word(fw, &idx, &addr) ||
			    !avl6261_read_word(fw, &idx, &val) ||
			    !avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;
			if (size != 1 && size != 2 && size != 4)
				return -EINVAL;

			ret = avl6261_wr_reg(priv, addr, val, size);
			if (ret)
				return ret;
			idx += (size_t)skip * 4;
			break;
		}
		case 8: {
			u32 size, addr, skip, dst_var, val = 0;

			if (!avl6261_read_word(fw, &idx, &size) ||
			    !avl6261_read_word(fw, &idx, &addr) ||
			    !avl6261_read_word(fw, &idx, &skip) ||
			    !avl6261_read_word(fw, &idx, &dst_var) ||
			    dst_var >= AVL6261_PATCH_VAR_COUNT)
				return -EINVAL;
			if (size != 1 && size != 2 && size != 4)
				return -EINVAL;

			ret = avl6261_rd_reg(priv, addr, &val, size);
			if (ret)
				return ret;
			vars[dst_var] = val;
			if (skip > 1)
				idx += (size_t)(skip - 1) * 4;
			break;
		}
		case 9: {
			u32 dma_addr, n_triples, skip, st = 0;
			size_t byte_len;
			int tries;

			if (!avl6261_read_word(fw, &idx, &dma_addr) ||
			    !avl6261_read_word(fw, &idx, &n_triples))
				return -EINVAL;

			byte_len = (size_t)n_triples * 12;
			if (byte_len > script_end - idx)
				return -EINVAL;

			ret = avl6261_wr_mem(priv, dma_addr,
					     fw->data + idx, byte_len);
			idx += byte_len;
			if (!avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;
			if (ret)
				return ret;

			for (tries = 0; tries < 21; tries++) {
				ret = A62_RD32(priv, AVL6261_REG_DMA_STATUS, &st);
				if (ret)
					return ret;
				if (st & BIT(0))
					break;
				usleep_range(9000, 11000);
			}
			if (!(st & BIT(0)))
				return -ETIMEDOUT;

			ret = A62_WR32(priv, AVL6261_REG_DMA_START_ADDR, dma_addr);
			if (ret)
				return ret;

			for (tries = 0; tries < 21; tries++) {
				ret = A62_RD32(priv, AVL6261_REG_DMA_STATUS, &st);
				if (ret)
					return ret;
				if (!(st & BIT(8)))
					break;
				usleep_range(9000, 11000);
			}
			if (st & BIT(8))
				return -ETIMEDOUT;

			idx += (size_t)skip * 4;
			break;
		}
		case 10: {
			u32 val, skip, dst_var;

			if (!avl6261_read_word(fw, &idx, &val) ||
			    !avl6261_read_word(fw, &idx, &skip) ||
			    !avl6261_read_word(fw, &idx, &dst_var) ||
			    dst_var >= AVL6261_PATCH_VAR_COUNT)
				return -EINVAL;

			vars[dst_var] = val;
			if (skip > 1)
				idx += (size_t)(skip - 1) * 4;
			break;
		}
		case 11: {
			u32 skip;

			if (!avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;
			return 0;
		}
		case 12: {
			u32 size, addr, exp, tries, skip, val = 0;
			u32 max_tries, t;

			if (!avl6261_read_word(fw, &idx, &size) ||
			    !avl6261_read_word(fw, &idx, &addr) ||
			    !avl6261_read_word(fw, &idx, &exp) ||
			    !avl6261_read_word(fw, &idx, &tries) ||
			    !avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;
			if (size != 1 && size != 2 && size != 4)
				return -EINVAL;

			max_tries = clamp_t(u32, tries, 1U, 500U);
			for (t = 0; t < max_tries; t++) {
				ret = avl6261_rd_reg(priv, addr, &val, size);
				if (ret)
					return ret;
				if (val == exp)
					break;
				usleep_range(9000, 11000);
			}
			if (val != exp)
				return -ETIMEDOUT;

			idx += (size_t)skip * 4;
			break;
		}
		case 13: {
			u32 unused, data_woff, skip, base;
			u16 n_chunks, c;
			size_t off;

			if (!avl6261_read_word(fw, &idx, &unused) ||
			    !avl6261_read_word(fw, &idx, &data_woff) ||
			    !avl6261_read_word(fw, &idx, &skip))
				return -EINVAL;

			off = (size_t)(data_start + data_woff) * 4;
			if (off + 8 > fw->size)
				return -EINVAL;
			n_chunks = avl6261_be16(fw->data + off + 2);
			base = avl6261_be32(fw->data + off + 4);
			off += 8;

			for (c = 0; c < n_chunks; c++) {
				u16 rel_off, clen;

				if (off + 4 > fw->size)
					return -EINVAL;
				rel_off = avl6261_be16(fw->data + off);
				clen = avl6261_be16(fw->data + off + 2);
				off += 4;
				if (clen > fw->size - off)
					return -EINVAL;

				ret = avl6261_wr_mem(priv, base + rel_off,
						     fw->data + off, clen);
				if (ret)
					return ret;
				off += clen;
			}

			idx += (size_t)skip * 4;
			break;
		}
		default:
			dev_err(&priv->i2c->dev,
				"avl6261: unsupported patch op %u\n", opcode);
			return -EOPNOTSUPP;
		}
	}

	return 0;
}

static int avl6261_wait_ready(struct avl6261_priv *priv, int retries)
{
	u32 rst = 1, magic = 0;
	int i, ret;

	for (i = 0; i < retries; i++) {
		ret = A62_RD32(priv, AVL6261_REG_CORE_RESET_B, &rst);
		if (!ret)
			ret = A62_RD32(priv, AVL6261_REG_READY_WORD, &magic);
		if (ret)
			return ret;
		if (rst != 1 && magic == AVL6261_READY_MAGIC)
			return 0;
		msleep(50);
	}
	return -ETIMEDOUT;
}

static int avl6261_init_tuner_i2c(struct avl6261_priv *priv)
{
	u32 val = 0;
	u32 div = 42U * (priv->sys_clk_hz / 1000) / 240000U;
	int ret;

	ret = A62_WR32(priv, AVL6261_I2C_RESET, 1);
	ret |= A62_WR32(priv, AVL6261_I2C_RESET, 0);
	if (!ret)
		ret = A62_RD32(priv, AVL6261_I2C_CTRL, &val);
	if (!ret)
		ret = A62_WR32(priv, AVL6261_I2C_CTRL, val & ~1U);
	ret |= A62_WR32(priv, AVL6261_I2C_GATE, 0x06);
	ret |= A62_WR32(priv, AVL6261_I2C_CLK_DIV, div ?: 1);

	/* Route tuner I2C pins to internal repeater */
	ret |= A62_WR32(priv, AVL6261_PIN_TUNER_I2C1, 7);
	ret |= A62_WR32(priv, AVL6261_PIN_TUNER_I2C0, 8);
	ret |= A62_WR32(priv, AVL6261_PIN_TUNER_I2C2, 6);
	ret |= A62_WR32(priv, AVL6261_PIN_TUNER_I2C3, 5);
	return ret;
}

static int avl6261_config_rf_agc_ts(struct avl6261_priv *priv)
{
	u32 reg = 0;
	int ret;

	/* RF base and normal IQ spectrum */
	ret = A62_WR8(priv, AVL6261_REG_RF_CFG0, 0x00);
	ret |= A62_WR8(priv, AVL6261_REG_RF_CFG1, 0x01);
	ret |= A62_WR8(priv, AVL6261_REG_SPEC_INV, 0x00);

	/* AGC PWM configuration */
	ret |= A62_WR8(priv, AVL6261_REG_AGC_POL, priv->cfg.agc_pol);
	ret |= A62_WR16(priv, AVL6261_REG_AGC_PWM_MIN,
			priv->cfg.agc_pwm_min ? priv->cfg.agc_pwm_min : 0x07c1);
	ret |= A62_WR16(priv, AVL6261_REG_AGC_PWM_MAX, 0xf83e);
	if (!ret)
		ret = A62_RD32(priv, AVL6261_REG_AGC_PWM_EN, &reg);
	if (!ret)
		ret = A62_WR32(priv, AVL6261_REG_AGC_PWM_EN, reg | BIT(1));
	ret |= A62_WR32(priv, AVL6261_PIN_AGC0, 6);
	ret |= A62_WR32(priv, AVL6261_PIN_AGC1, 6);

	/* Serial TS output on DATA0 */
	ret |= A62_WR8(priv, AVL6261_REG_TS_MODE, 0x01);
	ret |= A62_WR8(priv, AVL6261_REG_TS_ERR_POL, 0x00);
	ret |= A62_WR8(priv, AVL6261_REG_TS_CLK_POL, priv->cfg.ts_clk_pol);
	ret |= A62_WR8(priv, AVL6261_REG_TS_FORMAT, 0x00);
	ret |= A62_WR8(priv, AVL6261_REG_TS_CLK_MODE, 0x01);
	ret |= A62_WR8(priv, AVL6261_REG_TS_SER_PIN, 0x00);
	ret |= A62_WR8(priv, AVL6261_REG_TS_CTRL0, 0x01);
	ret |= A62_WR8(priv, AVL6261_REG_TS_CTRL1, 0x03);

	/* Un-tristate TS output pads */
	ret |= A62_WR8(priv, AVL6261_REG_TS_TRISTATE_8, 0x00);
	ret |= A62_WR32(priv, AVL6261_REG_TS_TRISTATE_32, 0x00000000);
	return ret;
}

static int avl6261_diseqc_init(struct avl6261_priv *priv)
{
	u32 reg = 0;
	int ret;

	ret = A62_WR32(priv, AVL6261_DISEQC_SRST, 1);
	ret |= A62_WR32(priv, AVL6261_DISEQC_SAMP_FRAC_N, 2000000);
	ret |= A62_WR32(priv, AVL6261_DISEQC_SAMP_FRAC_D, priv->sys_clk_hz);
	ret |= A62_WR32(priv, AVL6261_DISEQC_TONE_FRAC_N, 44);
	ret |= A62_WR32(priv, AVL6261_DISEQC_TONE_FRAC_D,
			priv->sys_clk_hz / 1000);
	if (!ret)
		ret = A62_RD32(priv, AVL6261_DISEQC_TX_CTRL, &reg);
	if (!ret) {
		reg = (reg & 0x300U) | 0x28U;
		ret = A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg & ~0x20U);
	}
	ret |= A62_WR32(priv, AVL6261_DISEQC_RX_CTRL, 0x0a);
	ret |= A62_WR32(priv, AVL6261_DISEQC_RX_TIMEOUT, 0x00);
	ret |= A62_WR32(priv, AVL6261_DISEQC_SRST, 0);
	if (!ret)
		priv->diseqc_state = AVL6261_DOS_INIT;
	return ret;
}

static int avl6261_apply_lnb_voltage(struct avl6261_priv *priv,
				     enum fe_sec_voltage voltage)
{
	int ret = 0;

	switch (voltage) {
	case SEC_VOLTAGE_13:
	case SEC_VOLTAGE_18:
	case SEC_VOLTAGE_OFF:
		break;
	default:
		return -EINVAL;
	}

	if (priv->cfg.set_voltage) {
		ret = priv->cfg.set_voltage(priv->cfg.lnb_ctx, voltage);
		if (ret)
			return ret;
	} else if (priv->cfg.use_gpio_lnb) {
		if (voltage == SEC_VOLTAGE_OFF) {
			ret = A62_WR32(priv, AVL6261_PIN_LNB_PWR, 0);
		} else {
			u32 pol = (voltage == SEC_VOLTAGE_18) ? 1 : 0;

			ret = A62_WR32(priv, AVL6261_PIN_LNB_POL, pol);
			ret |= A62_WR32(priv, AVL6261_PIN_LNB_PWR, 1);
		}
		if (ret)
			return ret;
	}

	priv->lnb_voltage = voltage;
	return 0;
}

static int avl6261_boot(struct avl6261_priv *priv)
{
	u32 patch_ver = 0;
	int ret;

	priv->inited = false;
	priv->diseqc_state = AVL6261_DOS_UNINIT;

	ret = avl6261_parse_patch(priv, priv->fw);
	if (ret) {
		dev_err(&priv->i2c->dev,
			"avl6261: firmware upload failed (%d)\n", ret);
		return ret;
	}

	ret = A62_WR32(priv, AVL6261_REG_MPEG_CLK, AVL6261_TARGET_MPEG_CLK_HZ);
	ret |= A62_WR8(priv, AVL6261_REG_XTAL_IDX, priv->cfg.xtal_idx);
	if (!ret)
		ret = avl6261_rxop(priv, AVL6261_CMD_BOOT);
	if (ret) {
		dev_err(&priv->i2c->dev,
			"avl6261: boot command failed (%d)\n", ret);
		return ret;
	}

	ret = A62_RD32(priv, AVL6261_REG_FEC_CLK, &priv->fec_clk_hz);
	ret |= A62_RD32(priv, AVL6261_REG_SYS_CLK, &priv->sys_clk_hz);
	ret |= A62_RD32(priv, AVL6261_REG_MPEG_CLK, &priv->mpeg_clk_hz);
	if (ret)
		return ret;

	ret = avl6261_wait_ready(priv, 100);
	if (ret) {
		dev_err(&priv->i2c->dev,
			"avl6261: firmware ready timeout (%d)\n", ret);
		return ret;
	}

	ret = avl6261_init_tuner_i2c(priv);
	if (!ret)
		ret = avl6261_config_rf_agc_ts(priv);
	if (!ret)
		ret = avl6261_diseqc_init(priv);
	if (!ret)
		ret = avl6261_apply_lnb_voltage(priv, priv->lnb_voltage);
	if (ret) {
		dev_err(&priv->i2c->dev,
			"avl6261: post-boot init failed (%d)\n", ret);
		return ret;
	}

	if (!A62_RD32(priv, AVL6261_REG_PATCH_VER, &patch_ver))
		dev_info(&priv->i2c->dev,
			 "avl6261: fw v%u.%u.%u sys=%u Hz fec=%u Hz mpeg=%u Hz\n",
			 (patch_ver >> 24) & 0xff, (patch_ver >> 16) & 0xff,
			 patch_ver & 0xffff, priv->sys_clk_hz,
			 priv->fec_clk_hz, priv->mpeg_clk_hz);

	priv->inited = true;
	return 0;
}

static int avl6261_i2c_gate_ctrl(struct dvb_frontend *fe, int enable)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	u32 val = enable ? 0x07 : 0x06;
	int i, ret = 0;

	if (!priv)
		return -ENODEV;

	for (i = 0; i < 3; i++)
		ret |= A62_WR32(priv, AVL6261_I2C_GATE, val);
	return ret;
}

static void avl6261_clear_stats(struct dtv_frontend_properties *c)
{
	c->strength.len = 1;
	c->strength.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
	c->cnr.len = 1;
	c->cnr.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
	c->pre_bit_error.len = 1;
	c->pre_bit_error.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
	c->pre_bit_count.len = 1;
	c->pre_bit_count.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
	c->block_error.len = 1;
	c->block_error.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
	c->block_count.len = 1;
	c->block_count.stat[0].scale = FE_SCALE_NOT_AVAILABLE;
}

static int avl6261_read_status(struct dvb_frontend *fe, enum fe_status *status)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	u32 lock_val = 0, rssi_raw = 0, snr_raw = 0;
	int ret;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);
	*status = 0;
	avl6261_clear_stats(c);

	if (!priv->inited) {
		ret = 0;
		goto out;
	}

	ret = A62_RD8(priv, AVL6261_REG_LOCK_STATUS, &lock_val);
	if (ret)
		goto out;

	if (!A62_RD16(priv, AVL6261_REG_RSSI, &rssi_raw)) {
		u32 pct;

		if (rssi_raw <= 25000)
			pct = 100;
		else if (rssi_raw >= 55000)
			pct = 10;
		else
			pct = 10 + ((55000U - rssi_raw) * 90U) / 30000U;

		c->strength.stat[0].scale = FE_SCALE_RELATIVE;
		c->strength.stat[0].uvalue = avl6261_scale_relative(pct, 100);
	}

	if (!lock_val)
		goto out;

	*status = FE_HAS_SIGNAL | FE_HAS_CARRIER | FE_HAS_VITERBI |
		  FE_HAS_SYNC | FE_HAS_LOCK;

	if (!A62_RD16(priv, AVL6261_REG_SNR_CDB, &snr_raw)) {
		s16 snr_cdb = (s16)(u16)snr_raw;
		u32 cdb = snr_cdb > 0 ? (u32)snr_cdb : 0;

		c->cnr.stat[0].scale = FE_SCALE_RELATIVE;
		c->cnr.stat[0].uvalue =
			avl6261_scale_relative(cdb, AVL6261_SNR_MAX_CDB);
	}

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int avl6261_read_signal_strength(struct dvb_frontend *fe, u16 *strength)
{
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;

	if (c->strength.len && c->strength.stat[0].scale == FE_SCALE_RELATIVE) {
		*strength = c->strength.stat[0].uvalue;
		return 0;
	}
	*strength = 0;
	return 0;
}

static int avl6261_read_snr(struct dvb_frontend *fe, u16 *snr)
{
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;

	if (c->cnr.len && c->cnr.stat[0].scale == FE_SCALE_RELATIVE) {
		*snr = c->cnr.stat[0].uvalue;
		return 0;
	}
	*snr = 0;
	return 0;
}

static int avl6261_set_frontend(struct dvb_frontend *fe)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	u32 saved_freq, saved_sr, sr_hz, carrier_offset_hz = 0;
	u32 pl_scram = AVL6261_PL_SCRAM_AUTO;
	int ret = 0;

	if (!priv)
		return -ENODEV;

	if (c->delivery_system != SYS_DVBS && c->delivery_system != SYS_DVBS2)
		return -EINVAL;

	sr_hz = c->symbol_rate ?: AVL6261_DEFAULT_SR_HZ;

	mutex_lock(&priv->lock);
	avl6261_clear_stats(c);

	if (!priv->inited) {
		ret = avl6261_boot(priv);
		if (ret)
			goto out;
	}

	ret = avl6261_rxop(priv, AVL6261_CMD_HALT);
	if (ret)
		goto out;

	saved_freq = c->frequency;
	saved_sr = c->symbol_rate;
	if (sr_hz < AVL6261_LOW_SR_THRESH_HZ) {
		u32 bw_hz = (u32)div_u64((u64)sr_hz * 135, 100) + 5125000U;
		u32 shift_khz = bw_hz / 2000U;

		if (c->frequency > shift_khz) {
			c->frequency -= shift_khz;
			carrier_offset_hz = bw_hz / 2;
			c->symbol_rate = sr_hz * 2;
		}
	}

	if (fe->ops.tuner_ops.set_params)
		ret = fe->ops.tuner_ops.set_params(fe);

	c->frequency = saved_freq;
	c->symbol_rate = saved_sr;
	if (ret)
		goto out;

	if (c->stream_id != NO_STREAM_ID_FILTER &&
	    (c->stream_id & 0x0fffff00U)) {
		u32 pls_code = (c->stream_id >> 8) & AVL6261_PL_SCRAM_MASK;
		u32 pls_mode = (c->stream_id >> 26) & 0x3U;

		if (pls_mode == 0)
			pl_scram = AVL6261_PL_SCRAM_XSTATE | pls_code;
		else
			pl_scram = pls_code;
	} else if (c->scrambling_sequence_index) {
		pl_scram = c->scrambling_sequence_index & AVL6261_PL_SCRAM_MASK;
	}

	ret = avl6261_rxop(priv, AVL6261_CMD_HALT);
	ret |= A62_WR8(priv, AVL6261_REG_LOCK_MANUAL, 0x00);
	ret |= A62_WR8(priv, AVL6261_REG_LOCK_AUTO_IQ, 0x01);
	ret |= A62_WR32(priv, AVL6261_REG_SYMBOL_RATE, sr_hz);
	ret |= A62_WR32(priv, AVL6261_REG_CARRIER_OFFSET, carrier_offset_hz);
	ret |= A62_WR32(priv, AVL6261_REG_PL_SCRAM_KEY, pl_scram);

	if (c->stream_id != NO_STREAM_ID_FILTER &&
	    (c->stream_id & 0xffU) != 0xffU) {
		ret |= A62_WR8(priv, AVL6261_REG_SP_STREAM_TYPE, 0x03);
		ret |= A62_WR8(priv, AVL6261_REG_SP_ISI, c->stream_id & 0xff);
		ret |= A62_WR8(priv, AVL6261_REG_SP_PLP_ID, 0x00);
		ret |= A62_WR16(priv, AVL6261_REG_SP_T2MI_PID, 0x0000);
	} else {
		ret |= A62_WR8(priv, AVL6261_REG_SP_STREAM_TYPE, 0xff);
		ret |= A62_WR8(priv, AVL6261_REG_SP_ISI, 0x00);
	}

	if (!ret)
		ret = avl6261_rxop(priv, AVL6261_CMD_ACQUIRE);

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int avl6261_diseqc_wait_tx(struct avl6261_priv *priv)
{
	u32 st = 0;
	int tries, ret;

	for (tries = 0; tries < 500; tries++) {
		ret = A62_RD32(priv, AVL6261_DISEQC_TX_ST, &st);
		if (ret)
			return ret;
		if (st & BIT(6))
			return 0;
		usleep_range(2000, 3000);
	}
	return -ETIMEDOUT;
}

static int avl6261_ensure_ready_locked(struct avl6261_priv *priv)
{
	if (!priv->inited)
		return avl6261_boot(priv);
	if (priv->diseqc_state == AVL6261_DOS_UNINIT)
		return avl6261_diseqc_init(priv);
	return 0;
}

static int avl6261_set_voltage(struct dvb_frontend *fe,
			       enum fe_sec_voltage voltage)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	int ret;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);
	ret = avl6261_apply_lnb_voltage(priv, voltage);
	mutex_unlock(&priv->lock);
	return ret;
}

static int avl6261_set_tone(struct dvb_frontend *fe,
			    enum fe_sec_tone_mode tone)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	u32 reg = 0;
	int ret;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);
	ret = avl6261_ensure_ready_locked(priv);
	if (ret)
		goto out;

	if (priv->diseqc_state == AVL6261_DOS_MODULATION ||
	    priv->diseqc_state == AVL6261_DOS_TONE) {
		ret = avl6261_diseqc_wait_tx(priv);
		if (ret)
			goto out;
	}

	ret = A62_RD32(priv, AVL6261_DISEQC_TX_CTRL, &reg);
	if (ret)
		goto out;

	switch (tone) {
	case SEC_TONE_ON:
		reg = (reg & ~0x7U) | 0x3U;
		ret = A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		reg |= BIT(10);
		ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		if (!ret)
			priv->diseqc_state = AVL6261_DOS_CONTINUOUS;
		break;
	case SEC_TONE_OFF:
		reg &= ~0x0c00U;
		ret = A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		if (!ret)
			priv->diseqc_state = AVL6261_DOS_INIT;
		break;
	default:
		ret = -EINVAL;
		break;
	}

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int avl6261_diseqc_send_master_cmd(struct dvb_frontend *fe,
					  struct dvb_diseqc_master_cmd *cmd)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	bool was_cont = false;
	u32 reg = 0, rx_ctrl = 0;
	int i, ret;

	if (!priv)
		return -ENODEV;
	if (cmd->msg_len == 0 || cmd->msg_len > 6)
		return -EINVAL;

	mutex_lock(&priv->lock);
	ret = avl6261_ensure_ready_locked(priv);
	if (ret)
		goto out;

	if (priv->diseqc_state == AVL6261_DOS_MODULATION ||
	    priv->diseqc_state == AVL6261_DOS_TONE) {
		ret = avl6261_diseqc_wait_tx(priv);
		if (ret)
			goto out;
	}

	ret = A62_RD32(priv, AVL6261_DISEQC_TX_CTRL, &reg);
	if (ret)
		goto out;

	if (priv->diseqc_state == AVL6261_DOS_CONTINUOUS && (reg & BIT(10))) {
		was_cont = true;
		reg &= ~0x0c00U;
		ret = A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		if (ret)
			goto out;
		msleep(20);
	}

	ret = A62_RD32(priv, AVL6261_DISEQC_RX_CTRL, &rx_ctrl);
	ret |= A62_WR32(priv, AVL6261_DISEQC_RX_CTRL, rx_ctrl | 0x01);
	ret |= A62_WR32(priv, AVL6261_DISEQC_RX_CTRL, rx_ctrl & ~0x01U);

	reg &= ~0x07U;
	ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
	for (i = 0; i < cmd->msg_len && !ret; i++)
		ret = A62_WR32(priv, AVL6261_DISEQC_TX_FIFO, cmd->msg[i]);
	reg |= BIT(2);
	ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
	if (ret)
		goto out;

	priv->diseqc_state = AVL6261_DOS_MODULATION;
	usleep_range(1000, 1500);
	ret = avl6261_diseqc_wait_tx(priv);
	if (ret)
		goto out;
	msleep(20);

	if (was_cont) {
		ret = A62_RD32(priv, AVL6261_DISEQC_TX_CTRL, &reg);
		reg = (reg & ~0x07U) | 0x03U;
		ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		reg |= BIT(10);
		ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		if (!ret)
			priv->diseqc_state = AVL6261_DOS_CONTINUOUS;
	}

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int avl6261_diseqc_send_burst(struct dvb_frontend *fe,
				     enum fe_sec_mini_cmd burst)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	bool was_cont = false;
	u32 reg = 0;
	int ret;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);
	ret = avl6261_ensure_ready_locked(priv);
	if (ret)
		goto out;

	if (priv->diseqc_state == AVL6261_DOS_MODULATION ||
	    priv->diseqc_state == AVL6261_DOS_TONE) {
		ret = avl6261_diseqc_wait_tx(priv);
		if (ret)
			goto out;
	}

	ret = A62_RD32(priv, AVL6261_DISEQC_TX_CTRL, &reg);
	if (ret)
		goto out;

	if (priv->diseqc_state == AVL6261_DOS_CONTINUOUS && (reg & BIT(10))) {
		was_cont = true;
		reg &= ~0x0c00U;
		ret = A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		if (ret)
			goto out;
		msleep(20);
	}

	reg = (reg & ~0x07U) | (burst == SEC_MINI_A ? 0x02U : 0x01U);
	ret = A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
	ret |= A62_WR32(priv, AVL6261_DISEQC_TX_FIFO, 1);
	reg |= BIT(2);
	ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
	if (ret)
		goto out;

	priv->diseqc_state = AVL6261_DOS_TONE;
	usleep_range(1000, 1500);
	ret = avl6261_diseqc_wait_tx(priv);
	if (ret)
		goto out;
	msleep(20);

	if (was_cont) {
		ret = A62_RD32(priv, AVL6261_DISEQC_TX_CTRL, &reg);
		reg = (reg & ~0x07U) | 0x03U;
		ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		reg |= BIT(10);
		ret |= A62_WR32(priv, AVL6261_DISEQC_TX_CTRL, reg);
		if (!ret)
			priv->diseqc_state = AVL6261_DOS_CONTINUOUS;
	}

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static enum dvbfe_algo avl6261_get_frontend_algo(struct dvb_frontend *fe)
{
	return DVBFE_ALGO_HW;
}

static int avl6261_tune(struct dvb_frontend *fe, bool re_tune,
			unsigned int mode_flags, unsigned int *delay,
			enum fe_status *status)
{
	int ret;

	*delay = HZ / 5;
	*status = 0;
	if (re_tune) {
		ret = avl6261_set_frontend(fe);
		if (ret)
			return ret;
	}
	return avl6261_read_status(fe, status);
}

static int avl6261_init(struct dvb_frontend *fe)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	int ret = 0;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);
	avl6261_clear_stats(&fe->dtv_property_cache);
	if (!priv->inited)
		ret = avl6261_boot(priv);
	mutex_unlock(&priv->lock);
	return ret;
}

static int avl6261_sleep(struct dvb_frontend *fe)
{
	struct avl6261_priv *priv = fe->demodulator_priv;
	int ret = 0;

	if (!priv)
		return -ENODEV;

	mutex_lock(&priv->lock);
	avl6261_clear_stats(&fe->dtv_property_cache);
	if (priv->inited)
		ret = avl6261_rxop(priv, AVL6261_CMD_HALT);
	mutex_unlock(&priv->lock);
	return ret;
}

static void avl6261_release(struct dvb_frontend *fe)
{
	struct avl6261_priv *priv = fe->demodulator_priv;

	if (!priv)
		return;

	fe->demodulator_priv = NULL;
	release_firmware(priv->fw);
	mutex_destroy(&priv->lock);
	kfree(priv);
}

static const struct dvb_frontend_ops avl6261_ops = {
	.delsys = {
		SYS_DVBS,
		SYS_DVBS2,
	},
	.info = {
		.name = "Availink AVL6261",
		.frequency_min_hz = 950 * MHz,
		.frequency_max_hz = 2150 * MHz,
		.symbol_rate_min = 1000000,
		.symbol_rate_max = 45000000,
		.caps = FE_CAN_FEC_1_2 |
			FE_CAN_FEC_2_3 |
			FE_CAN_FEC_3_4 |
			FE_CAN_FEC_4_5 |
			FE_CAN_FEC_5_6 |
			FE_CAN_FEC_6_7 |
			FE_CAN_FEC_7_8 |
			FE_CAN_FEC_8_9 |
			FE_CAN_FEC_AUTO |
			FE_CAN_QPSK |
			FE_CAN_INVERSION_AUTO |
			FE_CAN_2G_MODULATION |
			FE_CAN_MULTISTREAM |
			FE_CAN_RECOVER |
			FE_CAN_MUTE_TS,
	},
	.init = avl6261_init,
	.sleep = avl6261_sleep,
	.release = avl6261_release,
	.i2c_gate_ctrl = avl6261_i2c_gate_ctrl,
	.set_frontend = avl6261_set_frontend,
	.get_frontend_algo = avl6261_get_frontend_algo,
	.tune = avl6261_tune,
	.read_status = avl6261_read_status,
	.read_signal_strength = avl6261_read_signal_strength,
	.read_snr = avl6261_read_snr,
	.set_voltage = avl6261_set_voltage,
	.set_tone = avl6261_set_tone,
	.diseqc_send_master_cmd = avl6261_diseqc_send_master_cmd,
	.diseqc_send_burst = avl6261_diseqc_send_burst,
};

struct dvb_frontend *avl6261_attach(const struct avl6261_config *config,
				    struct i2c_adapter *i2c)
{
	struct avl6261_priv *priv;
	u32 family_id = 0, chip_id = 0;
	const char *chip_name;
	int ret;

	if (!config || !i2c)
		return NULL;

	priv = kzalloc(sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return NULL;

	priv->i2c = i2c;
	priv->cfg = *config;
	priv->lnb_voltage = SEC_VOLTAGE_OFF;
	mutex_init(&priv->lock);

	ret = A62_RD32(priv, AVL6261_REG_FAMILY_ID, &family_id);
	if (!ret)
		ret = A62_RD32(priv, AVL6261_REG_CHIP_ID, &chip_id);
	if (ret || family_id != AVL6261_FAMILY_ID) {
		dev_err(&i2c->dev,
			"avl6261: unexpected family=0x%08x chip=0x%08x (ret=%d)\n",
			family_id, chip_id, ret);
		goto err_free;
	}

	switch (chip_id) {
	case AVL6221C_CHIP_ID:
		chip_name = "AVL6221C";
		break;
	case AVL6221A_CHIP_ID:
		chip_name = "AVL6221A";
		break;
	case AVL6261C_CHIP_ID:
		chip_name = "AVL6261C";
		break;
	case AVL6261A_CHIP_ID:
		chip_name = "AVL6261A";
		break;
	default:
		dev_err(&i2c->dev,
			"avl6261: unsupported chip id 0x%08x\n", chip_id);
		goto err_free;
	}

	priv->chip_id = chip_id;

	ret = request_firmware(&priv->fw, AVL6261_FIRMWARE, &i2c->dev);
	if (ret || avl6261_validate_fw(priv->fw)) {
		dev_err(&i2c->dev, "avl6261: failed to load %s (%d)\n",
			AVL6261_FIRMWARE, ret);
		goto err_fw;
	}

	priv->fe.ops = avl6261_ops;
	snprintf(priv->fe.ops.info.name, sizeof(priv->fe.ops.info.name),
		 "Availink %s DVB-S/S2/S2X", chip_name);
	priv->fe.demodulator_priv = priv;

	ret = avl6261_boot(priv);
	if (ret)
		goto err_fw;

	dev_info(&i2c->dev, "Availink %s (chip 0x%02x) attached at 0x%02x\n",
		 chip_name, chip_id, config->i2c_addr);
	return &priv->fe;

err_fw:
	release_firmware(priv->fw);
err_free:
	mutex_destroy(&priv->lock);
	kfree(priv);
	return NULL;
}
EXPORT_SYMBOL_GPL(avl6261_attach);

MODULE_DESCRIPTION("Availink AVL6221/AVL6261 DVB-S/S2/S2X demodulator driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(AVL6261_FIRMWARE);
