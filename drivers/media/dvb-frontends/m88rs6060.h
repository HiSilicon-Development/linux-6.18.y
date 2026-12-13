/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Montage Technology M88RS6060 DVB-S/S2/S2X demodulator and tuner driver
 *
 * Copyright (C) 2021 Davin Zhang <Davin@tbsdtv.com>
 */

#ifndef _M88RS6060_H_
#define _M88RS6060_H_

#include <linux/dvb/frontend.h>
#include <linux/i2c.h>

#define MT_FE_MCLK_KHZ	96000

enum m88rs6060_ts_mode {
	MtFeTsOutMode_Unknown = 0,
	MtFeTsOutMode_Serial,
	MtFeTsOutMode_Parallel,
	MtFeTsOutMode_Common,
};

enum MT_FE_CODE_RATE {
	MtFeCodeRate_Undef = 0,
	MtFeCodeRate_1_4,
	MtFeCodeRate_1_3,
	MtFeCodeRate_2_5,
	MtFeCodeRate_1_2,
	MtFeCodeRate_3_5,
	MtFeCodeRate_2_3,
	MtFeCodeRate_3_4,
	MtFeCodeRate_4_5,
	MtFeCodeRate_5_6,
	MtFeCodeRate_7_8,
	MtFeCodeRate_8_9,
	MtFeCodeRate_9_10,
	MtFeCodeRate_5_9,
	MtFeCodeRate_7_9,
	MtFeCodeRate_4_15,
	MtFeCodeRate_7_15,
	MtFeCodeRate_8_15,
	MtFeCodeRate_11_15,
	MtFeCodeRate_13_18,
	MtFeCodeRate_9_20,
	MtFeCodeRate_11_20,
	MtFeCodeRate_23_36,
	MtFeCodeRate_25_36,
	MtFeCodeRate_11_45,
	MtFeCodeRate_13_45,
	MtFeCodeRate_14_45,
	MtFeCodeRate_26_45,
	MtFeCodeRate_28_45,
	MtFeCodeRate_29_45,
	MtFeCodeRate_31_45,
	MtFeCodeRate_32_45,
	MtFeCodeRate_77_90,
};

enum MT_FE_ROLL_OFF {
	MtFeRollOff_Undef = 0,
	MtFeRollOff_0p35,
	MtFeRollOff_0p25,
	MtFeRollOff_0p20,
	MtFeRollOff_0p15,
	MtFeRollOff_0p10,
	MtFeRollOff_0p05,
};

enum MT_FE_SPECTRUM_MODE {
	MtFeSpectrum_Undef = 0,
	MtFeSpectrum_Normal,
	MtFeSpectrum_Inversion,
};

enum MT_FE_TYPE {
	MtFeType_Undef = 0,
	MtFeType_DVBC = 0x10,
	MtFeType_DVBT = 0x20,
	MtFeType_DVBT2 = 0x21,
	MtFeType_DTMB = 0x30,
	MtFeType_DvbS = 0x40,
	MtFeType_DvbS2 = 0x41,
	MtFeType_DvbS2X = 0x42,
	MtFeType_ABS = 0x50,
	MtFeType_TMS = 0x51,
	MtFeType_DTV_Unknown = 0xFE,
	MtFeType_DTV_Checked = 0xFF,
};

enum MT_FE_MOD_MODE {
	MtFeModMode_Undef = 0,
	MtFeModMode_4Qam,
	MtFeModMode_4QamNr,
	MtFeModMode_16Qam,
	MtFeModMode_32Qam,
	MtFeModMode_64Qam,
	MtFeModMode_128Qam,
	MtFeModMode_256Qam,
	MtFeModMode_Qpsk,
	MtFeModMode_8psk,
	MtFeModMode_16Apsk,
	MtFeModMode_32Apsk,
	MtFeModMode_64Apsk,
	MtFeModMode_128Apsk,
	MtFeModMode_256Apsk,
	MtFeModMode_8Apsk_L,
	MtFeModMode_16Apsk_L,
	MtFeModMode_32Apsk_L,
	MtFeModMode_64Apsk_L,
	MtFeModMode_128Apsk_L,
	MtFeModMode_256Apsk_L,
	MtFeModMode_Auto,
};

enum MT_FE_LOCK_STATE {
	MtFeLockState_Undef = 0,
	MtFeLockState_Unlocked,
	MtFeLockState_Locked,
	MtFeLockState_Waiting,
};

struct m88rs6060_cfg {
	struct dvb_frontend **fe;
	u8 demod_adr;
	u8 tuner_adr;
	enum m88rs6060_ts_mode ts_mode;
	bool ts_pinswitch;
	bool ts_autoclock;
	/* TS clock polarity: 0 = rising edge (reg 0xfd=0x86), 1 = falling edge (reg 0xfd=0xc6) */
	u8 ts_clk_pol;
	u32 clk;
	u16 i2c_wr_max;
	u8 envelope_mode;
	u8 repeater_value;
	bool disable_22k;
	u8 num;
	bool HAS_CI;
	int clk_port;

	int (*SetCIClock)(struct i2c_adapter *i2c, int tuner);
	void (*SetTimes)(struct i2c_adapter *i2c, int tuner, int times);
	void (*write_properties)(struct i2c_adapter *i2c, u8 reg, u32 buf);
	void (*read_properties)(struct i2c_adapter *i2c, u8 reg, u32 *buf);
	void (*write_eeprom)(struct i2c_adapter *i2c, u8 reg, u8 buf);
	void (*read_eeprom)(struct i2c_adapter *i2c, u8 reg, u8 *buf);
	void (*RF_switch)(struct i2c_adapter *i2c, u8 rf_in, u8 flag);
	void (*TS_switch)(struct i2c_adapter *i2c, u8 flag);
	void (*LED_switch)(struct i2c_adapter *i2c, u8 flag);
};

#endif /* _M88RS6060_H_ */
