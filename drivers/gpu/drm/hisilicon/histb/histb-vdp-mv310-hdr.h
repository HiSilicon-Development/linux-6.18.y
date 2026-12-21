/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef HISTB_VDP_MV310_HDR_H
#define HISTB_VDP_MV310_HDR_H

#include <linux/types.h>

#define HISTB_MV310_HDR_COEF_SIZE	4096

enum histb_mv310_vhdr_mode {
	HISTB_MV310_VHDR_OFF = 0,
	HISTB_MV310_VHDR_HDR10_TO_SDR,
	HISTB_MV310_VHDR_HLG_TO_SDR,
	HISTB_MV310_VHDR_SDR_TO_HDR10,
	HISTB_MV310_VHDR_SDR_TO_HLG,
	HISTB_MV310_VHDR_HDR10_TO_HLG,
	HISTB_MV310_VHDR_HLG_TO_HDR10,
};

enum histb_mv310_ghdr_mode {
	HISTB_MV310_GHDR_OFF = 0,
	HISTB_MV310_GHDR_SDR_TO_HDR10,
	HISTB_MV310_GHDR_SDR_TO_HLG,
};

void histb_mv310_vhdr_program(void __iomem *base, void *coef_cpu,
			      dma_addr_t coef_dma,
			      enum histb_mv310_vhdr_mode mode);
void histb_mv310_vhdr_disable(void __iomem *base);

void histb_mv310_ghdr_program(void __iomem *base, void *coef_cpu,
			      dma_addr_t coef_dma,
			      enum histb_mv310_ghdr_mode mode);
void histb_mv310_ghdr_disable(void __iomem *base);

#endif
