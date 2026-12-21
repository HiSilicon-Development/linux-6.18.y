// SPDX-License-Identifier: GPL-2.0-only
/* HiSTB VDP SDR picture quality blocks. */

#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/kernel.h>

#include "histb-vdp-pq.h"

#define PQ_ENABLE			BIT(31)
#define PQ_SHARPEN_ENABLE		BIT(1)
#define PQ_10BIT_TRIPLE(a, b, c)		((u32)(a) | ((u32)(b) << 10) | ((u32)(c) << 20))

#define CV200_SPCTRL			0x6200
#define CV200_SPGAIN			0x621c
#define CV200_V0_PARAUP			0x0840
#define CV200_V0_DCICOEFAD		0x084c
#define CV200_DCI_COEF_UP		BIT(4)
#define CV200_VP0_ACM_CAD		0x6014
#define CV200_VP0_PARAUP		0x601c
#define CV200_ACM_COEF_UP		BIT(0)
#define CV200_DCI_CTRL			0x6100
#define CV200_DCI_SCENE_CHANGE		BIT(28)
#define CV200_DCI_HPOS			0x6104
#define CV200_DCI_VPOS			0x6108
#define CV200_DCI_GAIN			0x612c
#define CV200_DCI_GAIN_FIELDS		GENMASK(31, 14)
#define CV200_DCI_OUT_HREGION		0x61b0
#define CV200_DCI_OUT_VREGION		0x61b4
#define CV200_DCI_END			GENMASK(19, 8)
#define CV200_ACM_CTRL			0x61f0
#define CV200_ACM_ADJ			0x61f4
#define CV200_ACM_STRETCH		BIT(29)
#define CV200_ACM_CLIP_RANGE		BIT(28)

#define MV310_SPCTRL			0x7000
#define MV310_VHD_SHARP_ADDR		0x0e24
#define MV310_VHD_PARAUP		0x0f00
#define MV310_SHARP_COEF_UP		BIT(4)
#define MV310_ACC_THD1			0x7200
#define MV310_ACC_THD2			0x7204
#define MV310_ACC_DEMO			0x7208
#define MV310_ACC_LUT			0x720c
#define MV310_ACM_U0			0xb800
#define MV310_ACM_ENABLES		GENMASK(31, 28)
#define MV310_ACM_FIRST_HUE		GENMASK(23, 20)
#define MV310_ACM_SECOND_HUE		GENMASK(27, 24)

struct histb_pq_reg {
	u32 mask;
	u32 value;
};

#include "histb-vdp-pq-tables.h"

#define CV200_ACM_SIZE			(884 * 16)
#define MV310_SHARPEN_SLOT_SIZE		ALIGN(sizeof(mv310_sharpen[0].coeff), 64)

static void histb_pq_rmw(void __iomem *addr, u32 mask, u32 value)
{
	writel((readl(addr) & ~mask) | value, addr);
}

static u32 cv200_dci_gain(u8 gain)
{
	return (u32)gain << 26 | (u32)gain << 20 | (u32)gain << 14;
}

static void cv200_pack_acm(__le32 *dst)
{
	/* Each parity bank pair occupies a sequence of 128-bit DMA records.
	 * The two banks in each pair occupy two words apiece in a record.
	 */
	static const unsigned int bank_start[] = { 0, 264, 476, 704 };
	unsigned int index[8] = {};
	unsigned int y, s, h;

	for (h = 0; h < ARRAY_SIZE(cv200_acm_hue); h++) {
		for (s = 0; s < ARRAY_SIZE(cv200_acm_luma); s++) {
			for (y = 0; y < ARRAY_SIZE(cv200_acm_sat_index); y++) {
				unsigned int bank = (y & 1) | (s & 1) << 1 | (h & 1) << 2;
				unsigned int i = index[bank]++;
				unsigned int row = cv200_acm_sat_index[y][s];
				u32 val;

				val = ((u32)cv200_acm_hue[h] & 0x7f) << 24 |
				      ((u32)cv200_acm_sat[row][h] & 0x1ff) << 12 |
				      ((u32)cv200_acm_luma[s][h] & 0x1ff);
				dst[(bank_start[bank & 3] + i / 2) * 4 +
				    (bank >> 2) * 2 + (i & 1)] = cpu_to_le32(val);
			}
		}
	}
}

int histb_vdp_pq_init(struct device *dev, struct histb_vdp_pq *pq, bool mv310)
{
	size_t size = mv310 ? ARRAY_SIZE(mv310_sharpen) * MV310_SHARPEN_SLOT_SIZE :
			      CV200_ACM_SIZE + sizeof(cv200_dci_lut);
	unsigned int i, j;
	void *cpu;

	cpu = dmam_alloc_coherent(dev, size, &pq->coefficients, GFP_KERNEL);
	if (!cpu)
		return -ENOMEM;
	if (!IS_ALIGNED(pq->coefficients, 64) || pq->coefficients > U32_MAX - (size - 1))
		return -EINVAL;

	if (mv310) {
		for (i = 0; i < ARRAY_SIZE(mv310_sharpen); i++) {
			__le32 *dst = cpu + i * MV310_SHARPEN_SLOT_SIZE;

			for (j = 0; j < ARRAY_SIZE(mv310_sharpen[i].coeff); j++)
				dst[j] = cpu_to_le32(mv310_sharpen[i].coeff[j]);
		}
	} else {
		__le32 *dci = cpu + CV200_ACM_SIZE;

		cv200_pack_acm(cpu);
		for (i = 0; i < ARRAY_SIZE(cv200_dci_lut); i++)
			dci[i] = cpu_to_le32(cv200_dci_lut[i]);
	}
	return 0;
}

static void cv200_program_sharpen(void __iomem *base, u8 profile)
{
	unsigned int i;

	if (!profile) {
		histb_pq_rmw(base + CV200_SPCTRL, PQ_SHARPEN_ENABLE, 0);
		return;
	}

	for (i = 1; i < ARRAY_SIZE(cv200_sharpen); i++) {
		u32 reg = CV200_SPCTRL + i * 4;
		u32 val = cv200_sharpen[i].value;

		if (reg == CV200_SPGAIN && profile == HISTB_PQ_SHARPEN_HD)
			val = cv200_sharpen_hd_gain;
		histb_pq_rmw(base + reg, cv200_sharpen[i].mask, val);
	}
	histb_pq_rmw(base + CV200_SPCTRL, cv200_sharpen[0].mask,
		     cv200_sharpen[0].value | PQ_SHARPEN_ENABLE);
}

static void cv200_program_acm(void __iomem *base, dma_addr_t dma, bool enable)
{
	if (!enable) {
		histb_pq_rmw(base + CV200_ACM_CTRL, PQ_ENABLE, 0);
		return;
	}

	dma_wmb();
	writel(lower_32_bits(dma), base + CV200_VP0_ACM_CAD);
	writel(CV200_ACM_COEF_UP, base + CV200_VP0_PARAUP);
	writel(PQ_10BIT_TRIPLE(80, 80, 80), base + CV200_ACM_ADJ);
	writel(PQ_ENABLE | CV200_ACM_STRETCH | CV200_ACM_CLIP_RANGE,
	       base + CV200_ACM_CTRL);
}

static void cv200_program_dci(void __iomem *base, dma_addr_t dma,
			      const struct histb_vdp_pq_state *state, u8 old_gain)
{
	u32 hpos, vpos;
	unsigned int i;

	if (!state->dci_gain) {
		histb_pq_rmw(base + CV200_DCI_CTRL, PQ_ENABLE | CV200_DCI_SCENE_CHANGE, 0);
		return;
	}

	hpos = FIELD_PREP(CV200_DCI_END, state->dci_width);
	vpos = FIELD_PREP(CV200_DCI_END, state->dci_height);
	writel(hpos, base + CV200_DCI_HPOS);
	writel(vpos, base + CV200_DCI_VPOS);
	writel(hpos, base + CV200_DCI_OUT_HREGION);
	writel(vpos, base + CV200_DCI_OUT_VREGION);

	if (!old_gain) {
		for (i = 0; i < ARRAY_SIZE(cv200_dci_regs); i++) {
			histb_pq_rmw(base + cv200_dci_regs[i].offset,
				     cv200_dci_regs[i].reg.mask, cv200_dci_regs[i].reg.value);
		}
		dma_wmb();
		writel(lower_32_bits(dma + CV200_ACM_SIZE), base + CV200_V0_DCICOEFAD);
		histb_pq_rmw(base + CV200_V0_PARAUP, CV200_DCI_COEF_UP, CV200_DCI_COEF_UP);
	}
	if (state->dci_gain != old_gain)
		histb_pq_rmw(base + CV200_DCI_GAIN, CV200_DCI_GAIN_FIELDS,
			     cv200_dci_gain(state->dci_gain));

	/* SPC061 always sets the scene flag, regardless of its SW detector. */
	histb_pq_rmw(base + CV200_DCI_CTRL, PQ_ENABLE | CV200_DCI_SCENE_CHANGE,
		     PQ_ENABLE | CV200_DCI_SCENE_CHANGE);
}

static void mv310_program_sharpen(void __iomem *base, dma_addr_t dma, u8 profile)
{
	unsigned int slot;
	u32 ctrl;

	if (!profile) {
		histb_pq_rmw(base + MV310_SPCTRL, PQ_SHARPEN_ENABLE, 0);
		return;
	}

	slot = profile - 1;
	/* The HAL enables detection for the normal (non-demo) profile. */
	ctrl = mv310_sharpen[slot].ctrl | PQ_SHARPEN_ENABLE | BIT(21);
	dma_wmb();
	writel(lower_32_bits(dma + slot * MV310_SHARPEN_SLOT_SIZE),
	       base + MV310_VHD_SHARP_ADDR);
	histb_pq_rmw(base + MV310_VHD_PARAUP, MV310_SHARP_COEF_UP, MV310_SHARP_COEF_UP);
	histb_pq_rmw(base + MV310_SPCTRL, mv310_sharpen_ctrl_mask, ctrl);
}

static void mv310_program_acc(void __iomem *base, bool enable)
{
	/* Normal SDR profile, level 50. The three curves use nine knots each. */
	static const u16 lut[] = {
		0, 139, 279, 414, 549, 647, 793, 911, 1023,
		0, 109, 226, 362, 511, 665, 804, 917, 1023,
		0, 114, 236, 356, 484, 614, 771, 911, 1023,
	};
	unsigned int i;

	if (!enable) {
		histb_pq_rmw(base + MV310_ACC_THD1, PQ_ENABLE, 0);
		return;
	}

	writel(740, base + MV310_ACC_THD2);
	writel(0, base + MV310_ACC_DEMO);
	for (i = 0; i < ARRAY_SIZE(lut); i += 3)
		writel(PQ_10BIT_TRIPLE(lut[i], lut[i + 1], lut[i + 2]),
		       base + MV310_ACC_LUT + i / 3 * 4);
	writel(PQ_ENABLE | PQ_10BIT_TRIPLE(400, 620, 280), base + MV310_ACC_THD1);
}

static void mv310_program_acm(void __iomem *base, u8 profile)
{
	static const struct {
		u8 first, second;
		s8 u[4], v[4];
	} sectors[] = {
		{ 9, 7, { 3, 0, 2, 5 }, { -3, 0, 0, -5 } },
		{ 6, 7, { -4, -4, -2, -1 }, { -8, -6, -5, -1 } },
	};
	u8 selected[2];
	u32 u[2] = {}, v[2] = {};
	unsigned int count, i, j;

	if (!profile) {
		histb_pq_rmw(base + MV310_ACM_U0, MV310_ACM_ENABLES, 0);
		return;
	}

	selected[0] = profile == HISTB_PQ_ACM_GREEN;
	selected[1] = 1;
	count = 1 + (profile == HISTB_PQ_ACM_BLUE_GREEN);
	for (i = 0; i < count; i++) {
		unsigned int s = selected[i];

		u[i] = FIELD_PREP(MV310_ACM_FIRST_HUE, sectors[s].first) |
		       FIELD_PREP(MV310_ACM_SECOND_HUE, sectors[s].second);
		for (j = 0; j < 4; j++) {
			u[i] |= ((u32)sectors[s].u[j] & 0x1f) << (5 * j);
			v[i] |= ((u32)sectors[s].v[j] & 0x1f) << (5 * j);
		}
	}

	writel(v[0], base + MV310_ACM_U0 + 4);
	writel(u[1], base + MV310_ACM_U0 + 8);
	writel(v[1], base + MV310_ACM_U0 + 12);
	writel(u[0] | FIELD_PREP(MV310_ACM_ENABLES, (1U << count) - 1),
	       base + MV310_ACM_U0);
}

bool histb_vdp_pq_stage(void __iomem *base, struct histb_vdp_pq *pq,
			const struct histb_vdp_pq_state *state, bool mv310)
{
	const struct histb_vdp_pq_state *old = &pq->applied;
	bool sharpen = !pq->valid || state->sharpen != old->sharpen;
	bool acm = !pq->valid || state->acm != old->acm;
	bool contrast;

	if (mv310) {
		contrast = !pq->valid || state->acc != old->acc;
		if (sharpen)
			mv310_program_sharpen(base, pq->coefficients, state->sharpen);
		if (acm)
			mv310_program_acm(base, state->acm);
		if (contrast)
			mv310_program_acc(base, state->acc);
	} else {
		contrast = !pq->valid || state->dci_gain != old->dci_gain ||
			   state->dci_width != old->dci_width || state->dci_height != old->dci_height;
		if (sharpen)
			cv200_program_sharpen(base, state->sharpen);
		if (acm)
			cv200_program_acm(base, pq->coefficients, state->acm);
		if (contrast)
			cv200_program_dci(base, pq->coefficients, state,
					  pq->valid ? old->dci_gain : 0);
	}
	if (!(sharpen || acm || contrast))
		return false;

	pq->applied = *state;
	pq->valid = true;
	return true;
}
