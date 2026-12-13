// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rafael Micro RT710 / RT720 satellite silicon tuner driver
 *
 * Adapted for Linux DVB frontend subsystem from nns779's px4_drv RT710 driver
 * (Copyright (c) 2018-2021 nns779, GPL-2.0-only).
 */

#include <linux/bitrev.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "rt710.h"

#define RT710_NUM_REGS		0x10

enum rt710_chip_type {
	RT710_CHIP_TYPE_UNKNOWN = 0,
	RT710_CHIP_TYPE_RT710,
	RT710_CHIP_TYPE_RT720,
};

struct rt710_bandwidth_param {
	u8 coarse;
	u8 fine;
};

struct rt710_state {
	struct i2c_adapter *i2c;
	u8 addr;
	struct rt710_config config;
	struct mutex lock;
	enum rt710_chip_type chip;
	u32 freq_khz;
};

static const u8 rt710_init_regs[RT710_NUM_REGS] = {
	0x40, 0x1d, 0x20, 0x10, 0x41, 0x50, 0xed, 0x25,
	0x07, 0x58, 0x39, 0x64, 0x38, 0xe7, 0x90, 0x35
};

static const u8 rt720_init_regs[RT710_NUM_REGS] = {
	0x00, 0x1c, 0x00, 0x10, 0x41, 0x48, 0xda, 0x4b,
	0x07, 0x58, 0x38, 0x40, 0x37, 0xe7, 0x4c, 0x59
};

static const u8 rt710_sleep_regs[RT710_NUM_REGS] = {
	0xff, 0x5c, 0x88, 0x30, 0x41, 0xc8, 0xed, 0x25,
	0x47, 0xfc, 0x48, 0xa2, 0x08, 0x0f, 0xf3, 0x59
};

static const struct {
	u32 bandwidth;
	struct rt710_bandwidth_param param;
} rt710_bandwidth_params[] = {
	{ 50000,  { 0, 0 } },
	{ 73000,  { 0, 1 } },
	{ 96000,  { 1, 0 } },
	{ 104000, { 1, 1 } },
	{ 116000, { 2, 0 } },
	{ 126000, { 2, 1 } },
	{ 134000, { 3, 0 } },
	{ 146000, { 3, 1 } },
	{ 158000, { 4, 0 } },
	{ 170000, { 4, 1 } },
	{ 178000, { 5, 0 } },
	{ 190000, { 5, 1 } },
	{ 202000, { 6, 0 } },
	{ 212000, { 6, 1 } },
	{ 218000, { 7, 0 } },
	{ 234000, { 7, 1 } },
	{ 244000, { 9, 1 } },
	{ 246000, { 10, 0 } },
	{ 262000, { 10, 1 } },
	{ 266000, { 11, 0 } },
	{ 282000, { 11, 1 } },
	{ 298000, { 12, 1 } },
	{ 318000, { 13, 1 } },
	{ 340000, { 14, 1 } },
	{ 358000, { 15, 1 } },
	{ 379999, { 16, 1 } },
};

static const u16 rt710_lna_acc_gain[] = {
	0, 26, 42, 74, 103, 129, 158, 181,
	188, 200, 220, 248, 280, 312, 341, 352,
	366, 389, 409
};

static const u16 rt720_lna_acc_gain[] = {
	0, 27, 53, 81, 109, 134, 156, 176,
	194, 202, 211, 221, 232, 245, 258, 271,
	285, 307, 326, 341, 357, 374, 393, 410,
	428, 439, 445, 470, 476, 479, 495, 507
};

static int rt710_read_regs(struct dvb_frontend *fe, u8 reg, u8 *buf, int len)
{
	struct rt710_state *state = fe->tuner_priv;
	u8 wbuf[1] = { 0x00 };
	u8 rbuf[RT710_NUM_REGS];
	struct i2c_msg msgs[2] = {
		{
			.addr = state->addr,
			.flags = 0,
			.buf = wbuf,
			.len = 1,
		},
		{
			.addr = state->addr,
			.flags = I2C_M_RD,
			.buf = rbuf,
			.len = reg + len,
		},
	};
	int ret, gate_ret, i;

	if (!buf || len <= 0 || reg + len > RT710_NUM_REGS)
		return -EINVAL;

	if (fe->ops.i2c_gate_ctrl) {
		ret = fe->ops.i2c_gate_ctrl(fe, 1);
		if (ret)
			return ret;
	}

	ret = i2c_transfer(state->i2c, msgs, 2);

	if (fe->ops.i2c_gate_ctrl) {
		gate_ret = fe->ops.i2c_gate_ctrl(fe, 0);
		if (ret == 2 && gate_ret)
			return gate_ret;
	}

	if (ret != 2) {
		dev_err(&state->i2c->dev,
			"rt710: read reg 0x%02x len %d failed (%d)\n",
			reg, len, ret);
		return ret < 0 ? ret : -EREMOTEIO;
	}

	for (i = 0; i < len; i++)
		buf[i] = bitrev8(rbuf[reg + i]);

	return 0;
}

static int rt710_write_regs(struct dvb_frontend *fe, u8 reg,
			    const u8 *buf, int len)
{
	struct rt710_state *state = fe->tuner_priv;
	u8 wbuf[1 + RT710_NUM_REGS];
	struct i2c_msg msg = {
		.addr = state->addr,
		.flags = 0,
		.buf = wbuf,
		.len = 1 + len,
	};
	int ret, gate_ret;

	if (!buf || len <= 0 || reg + len > RT710_NUM_REGS)
		return -EINVAL;

	wbuf[0] = reg;
	memcpy(&wbuf[1], buf, len);

	if (fe->ops.i2c_gate_ctrl) {
		ret = fe->ops.i2c_gate_ctrl(fe, 1);
		if (ret)
			return ret;
	}

	ret = i2c_transfer(state->i2c, &msg, 1);

	if (fe->ops.i2c_gate_ctrl) {
		gate_ret = fe->ops.i2c_gate_ctrl(fe, 0);
		if (ret == 1 && gate_ret)
			return gate_ret;
	}

	if (ret != 1) {
		dev_err(&state->i2c->dev,
			"rt710: write reg 0x%02x len %d failed (%d)\n",
			reg, len, ret);
		return ret < 0 ? ret : -EREMOTEIO;
	}

	return 0;
}

static int rt710_set_pll(struct dvb_frontend *fe, u8 *regs, u32 freq_khz)
{
	struct rt710_state *state = fe->tuner_priv;
	u32 xtal = state->config.xtal;
	u32 vco_min = 2350000;
	u32 vco_max = vco_min * 2;
	u32 vco_freq, vco_fra;
	u16 nsdm = 2, sdm = 0;
	u8 mix_div = 2, div_num, nint, ni, si;
	int ret;

	vco_freq = freq_khz * mix_div;
	state->freq_khz = 0;

	while (mix_div <= 16) {
		if (vco_freq >= vco_min && vco_freq <= vco_max)
			break;
		mix_div *= 2;
		vco_freq = freq_khz * mix_div;
	}

	switch (mix_div) {
	case 2:
		div_num = 1;
		break;
	case 4:
		div_num = 0;
		break;
	case 8:
		div_num = 2;
		break;
	case 16:
		div_num = 3;
		break;
	default:
		div_num = 0;
		break;
	}

	regs[0x04] = (regs[0x04] & 0xfe) | (div_num & 0x01);
	ret = rt710_write_regs(fe, 0x04, &regs[0x04], 1);
	if (ret)
		return ret;

	if (state->chip == RT710_CHIP_TYPE_RT720) {
		regs[0x08] = (regs[0x08] & 0xef) | ((div_num << 3) & 0x10);
		ret = rt710_write_regs(fe, 0x08, &regs[0x08], 1);
		if (ret)
			return ret;

		regs[0x04] &= 0x3f;
		if (div_num <= 1) {
			regs[0x04] |= 0x40;
			regs[0x0c] |= 0x10;
		} else {
			regs[0x04] |= 0x80;
			regs[0x0c] &= 0xef;
		}

		ret = rt710_write_regs(fe, 0x04, &regs[0x04], 1);
		if (ret)
			return ret;

		ret = rt710_write_regs(fe, 0x0c, &regs[0x0c], 1);
		if (ret)
			return ret;
	}

	nint = (vco_freq / 2) / xtal;
	vco_fra = vco_freq - (xtal * 2 * nint);

	if (vco_fra < (xtal / 64)) {
		vco_fra = 0;
	} else if (vco_fra > (xtal * 127 / 64)) {
		vco_fra = 0;
		nint++;
	} else if ((vco_fra > (xtal * 127 / 128)) && (vco_fra < xtal)) {
		vco_fra = xtal * 127 / 128;
	} else if ((vco_fra > xtal) && (vco_fra < (xtal * 129 / 128))) {
		vco_fra = xtal * 129 / 128;
	}

	ni = (nint - 13) / 4;
	si = nint - (ni * 4) - 13;

	regs[0x05] = (ni & 0x3f) | ((si << 6) & 0xc0);
	ret = rt710_write_regs(fe, 0x05, &regs[0x05], 1);
	if (ret)
		return ret;

	if (!vco_fra)
		regs[0x04] |= 0x02;

	ret = rt710_write_regs(fe, 0x04, &regs[0x04], 1);
	if (ret)
		return ret;

	while (vco_fra > 1) {
		u32 step = (xtal * 2) / nsdm;

		if (vco_fra > step) {
			sdm += (0x8000 / (nsdm / 2));
			vco_fra -= step;
			if (nsdm >= 0x8000)
				break;
		}
		nsdm *= 2;
	}

	regs[0x07] = (sdm >> 8) & 0xff;
	regs[0x06] = sdm & 0xff;

	ret = rt710_write_regs(fe, 0x07, &regs[0x07], 1);
	if (ret)
		return ret;

	ret = rt710_write_regs(fe, 0x06, &regs[0x06], 1);
	if (ret)
		return ret;

	state->freq_khz = freq_khz;
	return 0;
}

static int rt710_sleep(struct dvb_frontend *fe)
{
	struct rt710_state *state = fe->tuner_priv;
	u8 regs[RT710_NUM_REGS];
	int ret;

	memcpy(regs, rt710_sleep_regs, sizeof(regs));

	mutex_lock(&state->lock);

	if (state->chip == RT710_CHIP_TYPE_RT720) {
		regs[0x01] = 0x5e;
		regs[0x03] |= 0x20;
	} else if (state->config.clock_out) {
		regs[0x03] = 0x20;
	}

	ret = rt710_write_regs(fe, 0x00, regs, RT710_NUM_REGS);

	mutex_unlock(&state->lock);
	return ret;
}

static int rt710_set_params(struct dvb_frontend *fe)
{
	struct rt710_state *state = fe->tuner_priv;
	struct dtv_frontend_properties *c = &fe->dtv_property_cache;
	u8 regs[RT710_NUM_REGS];
	u32 freq = c->frequency; /* kHz for DVB-S/S2 */
	u32 symbol_rate = (c->symbol_rate ?: 27500000U) / 1000U; /* ksps */
	u32 rolloff;
	u32 bandwidth;
	struct rt710_bandwidth_param bw_param = { };
	u8 status = 0;
	int ret;

	switch (c->rolloff) {
	case ROLLOFF_20:
		rolloff = 1;
		break;
	case ROLLOFF_25:
		rolloff = 2;
		break;
	case ROLLOFF_35:
	case ROLLOFF_AUTO:
	default:
		rolloff = 4;
		break;
	}

	memcpy(regs,
	       (state->chip == RT710_CHIP_TYPE_RT710) ? rt710_init_regs
						      : rt720_init_regs,
	       sizeof(regs));

	if (state->config.loop_through)
		regs[0x01] &= 0xfb;
	else
		regs[0x01] |= 0x04;

	if (state->config.clock_out)
		regs[0x03] &= 0xef;
	else
		regs[0x03] |= 0x10;

	if (state->config.signal_output_mode == RT710_SIGNAL_OUTPUT_DIFFERENTIAL)
		regs[0x0b] &= 0xef;
	else
		regs[0x0b] |= 0x10;

	if (state->config.agc_mode == RT710_AGC_POSITIVE)
		regs[0x0d] |= 0x10;
	else
		regs[0x0d] &= 0xef;

	if (state->config.vga_atten_mode == RT710_VGA_ATTEN_ON)
		regs[0x0b] |= 0x08;
	else
		regs[0x0b] &= 0xf7;

	if (state->chip == RT710_CHIP_TYPE_RT710) {
		regs[0x0e] = (regs[0x0e] & 0xfc) |
			     (state->config.fine_gain & 0x03);
	} else {
		if (state->config.fine_gain == RT710_FINE_GAIN_3DB ||
		    state->config.fine_gain == RT710_FINE_GAIN_2DB)
			regs[0x0e] &= 0xfe;
		else
			regs[0x0e] |= 0x01;
		regs[0x03] &= 0xf0;
	}

	mutex_lock(&state->lock);

	ret = rt710_write_regs(fe, 0x00, regs, RT710_NUM_REGS);
	if (ret)
		goto out;

	ret = rt710_set_pll(fe, regs, freq);
	if (ret)
		goto out;

	msleep(10);

	if (state->chip == RT710_CHIP_TYPE_RT710) {
		if ((freq - 1600000U) >= 350000U) {
			regs[0x02] &= 0xbf;
			regs[0x08] &= 0x7f;
			if (freq >= 1950000U)
				regs[0x0a] = 0x38;
		} else {
			regs[0x02] |= 0x40;
			regs[0x08] |= 0x80;
		}

		ret = rt710_write_regs(fe, 0x0a, &regs[0x0a], 1);
		if (ret)
			goto out;
		ret = rt710_write_regs(fe, 0x02, &regs[0x02], 1);
		if (ret)
			goto out;
		ret = rt710_write_regs(fe, 0x08, &regs[0x08], 1);
		if (ret)
			goto out;

		regs[0x0e] &= 0xf3;
		if (freq >= 2000000U)
			regs[0x0e] |= 0x08;

		ret = rt710_write_regs(fe, 0x0e, &regs[0x0e], 1);
		if (ret)
			goto out;
	} else {
		if (state->config.scan_mode == RT710_SCAN_AUTO) {
			regs[0x0b] |= 0x02;
			symbol_rate += 10000;
		} else {
			regs[0x0b] &= 0xfc;
			if (symbol_rate >= 15000)
				symbol_rate += 6000;
		}

		ret = rt710_write_regs(fe, 0x0b, &regs[0x0b], 1);
		if (ret)
			goto out;
	}

	bandwidth = (symbol_rate * (115U + (rolloff * 5U))) / 10U;
	if (!bandwidth) {
		ret = -EINVAL;
		goto out;
	}

	if (state->chip == RT710_CHIP_TYPE_RT710) {
		if (bandwidth >= 380000U) {
			u32 extra = bandwidth - 380000U;

			if (extra % 17400U)
				bw_param.coarse++;
			bw_param.coarse += ((extra / 17400U) & 0xff) + 0x10;
			bw_param.fine = 1;
		} else {
			int i;

			for (i = 0; i < ARRAY_SIZE(rt710_bandwidth_params); i++) {
				if (bandwidth <= rt710_bandwidth_params[i].bandwidth) {
					bw_param = rt710_bandwidth_params[i].param;
					break;
				}
			}
		}
	} else {
		u32 range, s;

		bw_param.fine = (rolloff > 1) ? 1 : 0;
		range = bw_param.fine * 20000U;
		s = symbol_rate * 12U;

		if (s <= (88000U + range)) {
			bw_param.coarse = 0;
		} else if (s <= (368000U + range)) {
			bw_param.coarse = (s - 88000U - range) / 20000U;
			if ((s - 88000U - range) % 20000U)
				bw_param.coarse++;
			if (bw_param.coarse > 6)
				bw_param.coarse++;
		} else if (s <= (764000U + range)) {
			bw_param.coarse = ((s - 368000U - range) / 20000U) + 15;
			if ((s + 25216U - range) % 20000U)
				bw_param.coarse++;

			if (bw_param.coarse >= 33)
				bw_param.coarse += 3;
			else if (bw_param.coarse >= 29)
				bw_param.coarse += 2;
			else if (bw_param.coarse >= 27)
				bw_param.coarse += 3;
			else if (bw_param.coarse >= 24)
				bw_param.coarse += 2;
			else if (bw_param.coarse >= 19)
				bw_param.coarse++;
		} else {
			bw_param.coarse = 42;
		}
	}

	regs[0x0f] = ((bw_param.coarse << 2) & 0xfc) | (bw_param.fine & 0x03);
	ret = rt710_write_regs(fe, 0x0f, &regs[0x0f], 1);
	if (ret)
		goto out;

	if (!rt710_read_regs(fe, 0x02, &status, 1))
		dev_dbg(&state->i2c->dev,
			"rt710: tuned freq=%u kHz sr=%u ksps pll_lock=%u\n",
			freq, symbol_rate, !!(status & 0x80));

out:
	mutex_unlock(&state->lock);
	return ret;
}

static int rt710_get_frequency(struct dvb_frontend *fe, u32 *frequency)
{
	struct rt710_state *state = fe->tuner_priv;

	*frequency = state->freq_khz;
	return 0;
}

static int rt710_get_rf_strength(struct dvb_frontend *fe, u16 *strength)
{
	struct rt710_state *state = fe->tuner_priv;
	u8 tmp = 0, g, gain = 0;
	s32 dbm_x10;
	int ret;

	mutex_lock(&state->lock);
	ret = rt710_read_regs(fe, 0x01, &tmp, 1);
	mutex_unlock(&state->lock);
	if (ret)
		return ret;

	g = ((tmp & 0xf0) >> 4) | ((tmp & 0x01) << 4);

	if (state->chip == RT710_CHIP_TYPE_RT710) {
		if (g <= 2)
			gain = 0;
		else if (g <= 9)
			gain = g - 2;
		else if (g <= 12)
			gain = 7;
		else if (g <= 22)
			gain = g - 5;
		else
			gain = 18;

		if (state->freq_khz < 1200000U)
			dbm_x10 = 190 + rt710_lna_acc_gain[gain];
		else if (state->freq_khz < 1800000U)
			dbm_x10 = 170 + rt710_lna_acc_gain[gain];
		else
			dbm_x10 = 140 + rt710_lna_acc_gain[gain];
	} else {
		gain = min_t(u8, g, ARRAY_SIZE(rt720_lna_acc_gain) - 1);
		dbm_x10 = 70 + rt720_lna_acc_gain[gain];
	}

	/* Map roughly -100 dBm .. -10 dBm (dbm_x10 1000..100) to 0..65535 */
	if (dbm_x10 >= 1000)
		*strength = 0;
	else if (dbm_x10 <= 100)
		*strength = 65535;
	else
		*strength = (u16)(((1000 - dbm_x10) * 65535) / 900);

	return 0;
}

static void rt710_release(struct dvb_frontend *fe)
{
	struct rt710_state *state = fe->tuner_priv;

	if (!state)
		return;

	mutex_destroy(&state->lock);
	kfree(state);
	fe->tuner_priv = NULL;
}

static const struct dvb_tuner_ops rt710_ops = {
	.info = {
		.name = "Rafael Micro RT710",
		.frequency_min_hz = 950 * MHz,
		.frequency_max_hz = 2150 * MHz,
	},
	.release = rt710_release,
	.sleep = rt710_sleep,
	.set_params = rt710_set_params,
	.get_frequency = rt710_get_frequency,
	.get_rf_strength = rt710_get_rf_strength,
};

struct dvb_frontend *rt710_attach(struct dvb_frontend *fe,
				  struct i2c_adapter *i2c, u8 addr,
				  const struct rt710_config *config)
{
	struct rt710_state *state;
	u8 reg3 = 0;
	int ret;

	if (!fe || !i2c || !config)
		return NULL;

	state = kzalloc(sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;

	state->i2c = i2c;
	state->addr = addr;
	state->config = *config;
	if (!state->config.xtal)
		state->config.xtal = 16000;
	mutex_init(&state->lock);

	fe->tuner_priv = state;

	ret = rt710_read_regs(fe, 0x03, &reg3, 1);
	if (ret) {
		fe->tuner_priv = NULL;
		mutex_destroy(&state->lock);
		kfree(state);
		return NULL;
	}

	state->chip = ((reg3 & 0xf0) == 0x70) ? RT710_CHIP_TYPE_RT710
					      : RT710_CHIP_TYPE_RT720;

	memcpy(&fe->ops.tuner_ops, &rt710_ops, sizeof(fe->ops.tuner_ops));
	if (state->chip == RT710_CHIP_TYPE_RT720)
		strscpy(fe->ops.tuner_ops.info.name, "Rafael Micro RT720",
			sizeof(fe->ops.tuner_ops.info.name));

	dev_info(&i2c->dev, "Rafael Micro %s detected at 0x%02x (reg3=0x%02x, xtal=%u kHz)\n",
		 state->chip == RT710_CHIP_TYPE_RT710 ? "RT710" : "RT720",
		 addr, reg3, state->config.xtal);

	return fe;
}
EXPORT_SYMBOL_GPL(rt710_attach);

MODULE_DESCRIPTION("Rafael Micro RT710/RT720 satellite silicon tuner driver");
MODULE_AUTHOR("nns779");
MODULE_LICENSE("GPL");
