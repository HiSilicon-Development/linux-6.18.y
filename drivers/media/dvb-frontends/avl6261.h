/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Availink AVL6221A/C and AVL6261A/C (family 0x62615ca8) DVB-S/S2/S2X
 * demodulator driver.
 */

#ifndef _AVL6261_H_
#define _AVL6261_H_

#include <linux/i2c.h>
#include <media/dvb_frontend.h>

#define AVL6261_FAMILY_ID		0x62615ca8U
#define AVL6221C_CHIP_ID		0x00000007U
#define AVL6221A_CHIP_ID		0x0000000dU
#define AVL6261C_CHIP_ID		0x0000000eU
#define AVL6261A_CHIP_ID		0x0000000fU

#define AVL6261_REG_FAMILY_ID		0x040000U

struct avl6261_config {
	u8 i2c_addr;
	u8 xtal_idx;		/* 0=16MHz, 1=27MHz (default), 2=30MHz */
	u8 ts_clk_pol;		/* 0=falling, 1=rising (default) */
	u8 agc_pol;		/* 0=normal, 1=inverted (default) */
	u16 agc_pwm_min;	/* 0=default 0x07c1 (RDA5815); RT710/720=0x41f0 */
	bool use_gpio_lnb;	/* internal GPIO Pin3=LNB_PWR Pin4=13V/18V */
	int (*set_voltage)(void *ctx, enum fe_sec_voltage voltage);
	void *lnb_ctx;
};

#if IS_REACHABLE(CONFIG_DVB_AVL6261)
struct dvb_frontend *avl6261_attach(const struct avl6261_config *config,
				    struct i2c_adapter *i2c);
#else
static inline struct dvb_frontend *
avl6261_attach(const struct avl6261_config *config, struct i2c_adapter *i2c)
{
	dev_warn(&i2c->dev, "%s: driver disabled by Kconfig\n", __func__);
	return NULL;
}
#endif

#endif /* _AVL6261_H_ */
