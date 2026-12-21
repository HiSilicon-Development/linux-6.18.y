/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __HISTB_VDP_PQ_H__
#define __HISTB_VDP_PQ_H__

#include <linux/io.h>
#include <linux/types.h>

struct device;

#define HISTB_PQ_DCI_SD_GAIN	32
#define HISTB_PQ_DCI_HD_GAIN	38

enum histb_vdp_sharpen_profile {
	HISTB_PQ_SHARPEN_OFF,
	HISTB_PQ_SHARPEN_SD,
	HISTB_PQ_SHARPEN_HD,
};

enum histb_vdp_acm_profile {
	HISTB_PQ_ACM_OFF,
	HISTB_PQ_ACM_RECOMMENDED,
	HISTB_PQ_ACM_BLUE,
	HISTB_PQ_ACM_GREEN,
	HISTB_PQ_ACM_BLUE_GREEN,
};

/* Effective SDR configuration for a commit, after checking V0 and VP0. */
struct histb_vdp_pq_state {
	u16 dci_width;
	u16 dci_height;
	u8 dci_gain;
	u8 sharpen;
	u8 acm;
	bool acc;
};

struct histb_vdp_pq {
	dma_addr_t coefficients;
	struct histb_vdp_pq_state applied;
	bool valid;
};

int histb_vdp_pq_init(struct device *dev, struct histb_vdp_pq *pq, bool mv310);
bool histb_vdp_pq_stage(void __iomem *base, struct histb_vdp_pq *pq,
			const struct histb_vdp_pq_state *state, bool mv310);

#endif
