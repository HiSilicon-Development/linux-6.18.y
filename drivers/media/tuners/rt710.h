/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Rafael Micro RT710 / RT720 satellite silicon tuner driver
 *
 * Based on nns779's px4_drv RT710 driver (GPL-2.0-only).
 */

#ifndef _RT710_H_
#define _RT710_H_

#include <linux/i2c.h>
#include <media/dvb_frontend.h>

enum rt710_signal_output_mode {
	RT710_SIGNAL_OUTPUT_SINGLE = 0,
	RT710_SIGNAL_OUTPUT_DIFFERENTIAL,
};

enum rt710_agc_mode {
	RT710_AGC_NEGATIVE = 0,
	RT710_AGC_POSITIVE,
};

enum rt710_vga_attenuate_mode {
	RT710_VGA_ATTEN_OFF = 0,
	RT710_VGA_ATTEN_ON,
};

enum rt710_fine_gain {
	RT710_FINE_GAIN_3DB = 0,
	RT710_FINE_GAIN_2DB,
	RT710_FINE_GAIN_1DB,
	RT710_FINE_GAIN_0DB,
};

enum rt710_scan_mode {
	RT710_SCAN_MANUAL = 0,
	RT710_SCAN_AUTO,
};

struct rt710_config {
	/* Crystal frequency in kHz (e.g. 16000, 24000, 27000) */
	u32 xtal;
	bool loop_through;
	bool clock_out;
	enum rt710_signal_output_mode signal_output_mode;
	enum rt710_agc_mode agc_mode;
	enum rt710_vga_attenuate_mode vga_atten_mode;
	enum rt710_fine_gain fine_gain;
	enum rt710_scan_mode scan_mode; /* RT720 only */
};

#if IS_REACHABLE(CONFIG_MEDIA_TUNER_RT710)
struct dvb_frontend *rt710_attach(struct dvb_frontend *fe,
				  struct i2c_adapter *i2c, u8 addr,
				  const struct rt710_config *config);
#else
static inline struct dvb_frontend *
rt710_attach(struct dvb_frontend *fe, struct i2c_adapter *i2c, u8 addr,
	     const struct rt710_config *config)
{
	dev_warn(&i2c->dev, "%s: driver disabled by Kconfig\n", __func__);
	return NULL;
}
#endif

#endif /* _RT710_H_ */
