// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798CV200 VDP HDR and 10-bit pixel format helpers.
 *
 * Linear 10-bit SP420 (NV15) packs four 10-bit samples LSB-first into five
 * bytes with 16-byte aligned row strides. Separate low-2-bit planes are used
 * only for tiled fetch, not linear NV15.
 *
 * BT.2020 limited-range YCbCr to full-range RGB conversion uses Q13 fixed-
 * point coefficients and 14-bit internal DC offsets. Matching HDR10/HLG
 * pass-through bypasses transfer/tone-mapping stages while applying the
 * nonlinear YCbCr-to-RGB matrix for RGB HDMI output.
 * Neither HDR transfer needs a LUT in this route. SDR graphics GDM, HDR
 * tone mapping and HDR10/HLG cross-conversion are deliberately not enabled.
 */

#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "histb-vdp-hdr.h"

#define CV200_V0_CSC_IDC		0x0880
#define CV200_COMPOSER_CTRL	0x3000
#define CV200_COMPOSER_UPD	0x3004
#define CV200_COMPOSER_US_CLIP	0x3008
#define CV200_NLDQ_CTRL		0x3080
#define CV200_POLY_CTRL		0x3100
#define CV200_BL_PIVOT_Y0	0x3104
#define CV200_BL_PIVOT_Y1	0x3108
#define CV200_BL_POLY_ORDER_Y	0x3128
#define CV200_BL_COEF_Y00	0x312c
#define CV200_BL_COEF_Y01	0x3130
#define CV200_BL_COEF_Y02	0x3134
#define CV200_MMR_CTRL		0x3200
#define CV200_BL_PIVOT_U0	0x3204
#define CV200_BL_PIVOT_U1	0x3208
#define CV200_BL_POLY_ORDER_U	0x3218
#define CV200_BL_COEF_U00	0x321c
#define CV200_BL_COEF_U01	0x3220
#define CV200_BL_COEF_U02	0x3224
#define CV200_BL_PIVOT_V0	0x32a8
#define CV200_BL_PIVOT_V1	0x32ac
#define CV200_BL_POLY_ORDER_V	0x32bc
#define CV200_BL_COEF_V00	0x32c0
#define CV200_BL_COEF_V01	0x32c4
#define CV200_BL_COEF_V02	0x32c8
#define CV200_VDM_CTRL		0x3400
#define CV200_VDM_IN_RANGEMIN	0x3404
#define CV200_VDM_IN_RANGE	0x3408
#define CV200_VDM_IN_RANGEINV	0x340c
#define CV200_VDM_IMAP_IPTOFF0	0x3410
#define CV200_VDM_IMAP_IPTSCALE	0x341c
#define CV200_VDM_PARA_UP	0x3428
#define CV200_VDM_COEFAD	0x342c
#define CV200_VDM_COEFAD1	0x3430
#define CV200_VDM_YUV2RGB_CTRL	0x3500
#define CV200_VDM_YUV2RGB_COEF	0x3504
#define CV200_VDM_YUV2RGB_SCALE	0x354c
#define CV200_VDM_YUV2RGB_IN_DC	0x3550
#define CV200_VDM_YUV2RGB_OUT_DC	0x355c
#define CV200_VDM_RGB2LMS_CTRL	0x3600
#define CV200_VDM_RGB2LMS_COEF	0x3604
#define CV200_VDM_RGB2LMS_SCALE	0x3628
#define CV200_VDM_RGB2LMS_MIN	0x362c
#define CV200_VDM_RGB2LMS_MAX	0x3630
#define CV200_GDM_CTRL		0x3700
#define CV200_GDM_COEFF_UPD	0x3704
#define CV200_GDM_DEGAMM_ADDR	0x3708
#define CV200_GDM_GAMM_ADDR	0x370c
#define CV200_GDM_DEGAMMA_STEP	0x3740
#define CV200_GDM_DEGAMMA_POS	0x3744
#define CV200_GDM_DEGAMMA_NUM	0x3750
#define CV200_GDM_GAMMA_STEP	0x3780
#define CV200_GDM_GAMMA_POS0	0x3784
#define CV200_GDM_GAMMA_POS1	0x3788 /* HW maps POS1 to segment x3_pos */
#define CV200_GDM_GAMMA_NUM	0x3794
#define CV200_GDM_GAMMA_POS2	0x3798 /* HW maps POS2 to segment x2_pos */
#define CV200_GDM_GAMMA_POS3	0x379c
#define CV200_GDM_RGB2LMS_CTRL	0x3800
#define CV200_GDM_RGB2LMS_COEF	0x3804
#define CV200_GDM_RGB2LMS_SCALE	0x3828
#define CV200_GDM_RGB2LMS_MIN	0x382c
#define CV200_GDM_RGB2LMS_MAX	0x3830
#define CV200_GDM_RGB2LMS_OUT_DC	0x3834
#define CV200_CVM_CTRL		0x3900
#define CV200_CVM1_OMAP_IPTOFF0	0x3904
#define CV200_CVM1_OMAP_IPTSCALE	0x3910
#define CV200_CVM1_OUT_RANGEOVER	0x3914
#define CV200_CVM1_OUT_RANGEMIN	0x3918
#define CV200_CVM1_PARA_UP	0x3920
#define CV200_CVM1_GAMMA_COEFAD	0x3924
#define CV200_CVM1_VCVM_COEFAD	0x3928
#define CV200_CVM1_DEGAMMA_COEFAD	0x392c
#define CV200_CVM1_LMS2IPT_CTRL	0x3a00
#define CV200_CVM1_LMS2IPT_COEF	0x3a04
#define CV200_CVM1_LMS2IPT_SCALE	0x3a28
#define CV200_CVM1_LMS2IPT_MIN	0x3a2c
#define CV200_CVM1_LMS2IPT_MAX	0x3a30
#define CV200_CVM1_LMS2IPT_OUT_DC	0x3a34
#define CV200_CVM1_IPT2LMS_CTRL	0x3b00
#define CV200_CVM1_IPT2LMS_COEF	0x3b04
#define CV200_CVM1_IPT2LMS_SCALE	0x3b28
#define CV200_CVM1_IPT2LMS_MIN	0x3b2c
#define CV200_CVM1_IPT2LMS_MAX	0x3b30
#define CV200_CVM1_LMS2RGB_CTRL	0x3c00
#define CV200_CVM1_LMS2RGB_COEF	0x3c04
#define CV200_CVM1_LMS2RGB_SCALE	0x3c28
#define CV200_CVM1_LMS2RGB_MIN	0x3c2c
#define CV200_CVM1_LMS2RGB_MAX	0x3c30
#define CV200_CVM1_RGB2YUV_CTRL	0x3d00
#define CV200_CVM1_RGB2YUV_COEF	0x3d04
#define CV200_CVM1_RGB2YUV_SCALE	0x3d28
#define CV200_CVM1_RGB2YUV_OUT_DC	0x3d2c
#define CV200_CVM2_RGB2YUV_CTRL	0x3e00
#define CV200_CVM2_RGB2YUV_COEF	0x3e04
#define CV200_CVM2_RGB2YUV_SCALE	0x3e28
#define CV200_CVM2_RGB2YUV_MIN	0x3e2c
#define CV200_CVM2_RGB2YUV_MAX	0x3e30
#define CV200_HDR_DS_CTRL	0x3f00
#define CV200_HDR_DS_CLIP	0x3f04
#define CV200_HDR_METADATA_CTRL	0x3f08
#define CV200_HDR_METADATA_HEAD	0x3f0c
#define CV200_METADATA_PARA_UP	0x3f18
#define CV200_METADATA_COEFAD	0x3f1c
#define CV200_HDR_CTRL		0x3f80
#define CV200_HDR_UPD		0x3f84
#define CV200_MIXG0_MIX_BYPASS	0xb20c
#define CV200_DHD0_CTRL		0xc000
#define CV200_DHD0_HDMI_MODE	BIT(14)
#define CV200_DHD0_NXG_SWAP	BIT(27)

/* Coherent DMA buffer layout inside the 24 KiB CV200 HDR coefficient pool. */
#define CV200_HDR_OFF_GDM_DEGMM		0x0000
#define CV200_HDR_OFF_GDM_GMM		0x1000
#define CV200_HDR_OFF_VDM_DEGMM		0x2000
#define CV200_HDR_OFF_VDM_GMM		0x3000
#define CV200_HDR_OFF_CVM_GMM		0x3800
#define CV200_HDR_OFF_CVM_DEGMM		0x4000
#define CV200_HDR_OFF_CVM_VCVM		0x5000

#define CV200_HDR_LINEAR_MAX_10K	2621440000U	/* 10000 nits in Q18 */
#define CV200_HDR_LINEAR_MAX_100	26214400U	/* 100 nits in Q18 */

void histb_vdp_cv200_p010_to_nv15(u8 *dst, u32 dst_pitch,
			       const u8 *src, u32 src_pitch,
			       u32 width, u32 rows)
{
	u32 y;

	for (y = 0; y < rows; y++) {
		const u8 *in = src;
		u8 *out = dst;
		u32 x = 0;

		for (; x + 4 <= width; x += 4) {
			u32 a = get_unaligned_le16(in) >> 6;
			u32 b = get_unaligned_le16(in + 2) >> 6;
			u32 c = get_unaligned_le16(in + 4) >> 6;
			u32 d = get_unaligned_le16(in + 6) >> 6;

			put_unaligned_le32(a | b << 10 | c << 20 | d << 30,
					   out);
			out[4] = d >> 2;
			in += 8;
			out += 5;
		}
		/* SP420 has even width: the only partial group has two samples. */
		if (x < width) {
			u32 a = get_unaligned_le16(in) >> 6;
			u32 b = get_unaligned_le16(in + 2) >> 6;

			put_unaligned_le32(a | b << 10, out);
			out[4] = 0;
		}
		src += src_pitch;
		dst += dst_pitch;
	}
}

void histb_vdp_cv200_hdr_bt2020_csc(void __iomem *base)
{
	static const s16 q10[9] = {
		1192, 0, 1719,
		1192, -192, -666,
		1192, 2193, 0,
	};
	static const s16 dc[3] = { -1024, -8192, -8192 };
	unsigned int i;

	for (i = 0; i < 9; i++)
		writel((q10[i] * 8) & 0xffff,
		       base + CV200_VDM_YUV2RGB_COEF + i * 4);
	writel(13, base + CV200_VDM_YUV2RGB_SCALE);
	for (i = 0; i < 3; i++) {
		writel(dc[i] & 0x3fff, base + CV200_VDM_YUV2RGB_IN_DC + i * 4);
		writel(0, base + CV200_VDM_YUV2RGB_OUT_DC + i * 4);
	}
	writel(0, base + CV200_V0_CSC_IDC);
	writel(BIT(0) | BIT(1), base + CV200_VDM_YUV2RGB_CTRL);
	/* VDM + YCbCr input + internal 14-bit; transfer/normalization OFF. */
	writel(BIT(0) | BIT(4) | BIT(6), base + CV200_VDM_CTRL);
}

void histb_vdp_cv200_dv_enable(void __iomem *base)
{
	u32 dhd0;

	/*
	 * Configure Composer for 10-bit BL -> 12-bit VDR identity polynomial
	 * (single segment [0..1023], order 1, slope 1.0 in Q23 = 1 << 23).
	 */
	writel(0, base + CV200_COMPOSER_CTRL);
	writel((16383u << 16) | 0u, base + CV200_COMPOSER_US_CLIP);
	writel(0, base + CV200_NLDQ_CTRL);
	writel(BIT(0) | BIT(1), base + CV200_POLY_CTRL);
	writel(0, base + CV200_BL_PIVOT_Y0);
	writel(1023, base + CV200_BL_PIVOT_Y1);
	writel(0, base + CV200_BL_POLY_ORDER_Y);
	writel(0, base + CV200_BL_COEF_Y00);
	writel(1u << 23, base + CV200_BL_COEF_Y01);
	writel(0, base + CV200_BL_COEF_Y02);
	writel(BIT(0), base + CV200_MMR_CTRL);
	writel(0, base + CV200_BL_PIVOT_U0);
	writel(1023, base + CV200_BL_PIVOT_U1);
	writel(0, base + CV200_BL_POLY_ORDER_U);
	writel(0, base + CV200_BL_COEF_U00);
	writel(1u << 23, base + CV200_BL_COEF_U01);
	writel(0, base + CV200_BL_COEF_U02);
	writel(0, base + CV200_BL_PIVOT_V0);
	writel(1023, base + CV200_BL_PIVOT_V1);
	writel(0, base + CV200_BL_POLY_ORDER_V);
	writel(0, base + CV200_BL_COEF_V00);
	writel(1u << 23, base + CV200_BL_COEF_V01);
	writel(0, base + CV200_BL_COEF_V02);
	writel(1, base + CV200_COMPOSER_UPD);

	/* Bypass V0 CSC, VDM YUV2RGB/RGB2LMS, CVM1/2, and GDM transforms. */
	writel(0, base + CV200_V0_CSC_IDC);
	writel(0, base + CV200_VDM_YUV2RGB_CTRL);
	writel(0, base + CV200_VDM_RGB2LMS_CTRL);
	writel(0, base + CV200_VDM_RGB2LMS_MIN);
	writel(0x9c400000, base + CV200_VDM_RGB2LMS_MAX);
	/* VDM enabled in 12-bit YCbCr pass-through mode (v_in_bits=0, v_in_color=1). */
	writel(BIT(0) | BIT(6), base + CV200_VDM_CTRL);
	/* Keep GDM auth enabled while graphics DM stays disabled. */
	writel(BIT(3), base + CV200_GDM_CTRL);
	writel(0, base + CV200_GDM_RGB2LMS_CTRL);
	/* Select cvm_en=1, cvm_sel=1, vcvm_en=1, 12-bit YCbCr output, matrices OFF. */
	writel(BIT(0) | BIT(1) | BIT(2) | BIT(7) | (2u << 8),
	       base + CV200_CVM_CTRL);
	writel(0, base + CV200_CVM1_LMS2IPT_CTRL);
	writel(0x8001, base + CV200_CVM1_LMS2IPT_MIN);
	writel(0x7fff, base + CV200_CVM1_LMS2IPT_MAX);
	writel(0, base + CV200_CVM1_IPT2LMS_CTRL);
	writel(0, base + CV200_CVM1_IPT2LMS_MIN);
	writel(0xffff, base + CV200_CVM1_IPT2LMS_MAX);
	writel(0, base + CV200_CVM1_LMS2RGB_CTRL);
	writel(0, base + CV200_CVM1_LMS2RGB_MIN);
	writel(0xffffffff, base + CV200_CVM1_LMS2RGB_MAX);
	writel(0, base + CV200_CVM1_RGB2YUV_CTRL);
	writel(0, base + CV200_CVM2_RGB2YUV_CTRL);
	writel(0x8001, base + CV200_CVM2_RGB2YUV_MIN);
	writel(0x7fff, base + CV200_CVM2_RGB2YUV_MAX);

	/* Enable 12-bit 4:4:4->4:2:2 downsampler with full 0..4095 clip range. */
	writel((4095u << 16) | 0u, base + CV200_HDR_DS_CLIP);
	writel(BIT(0), base + CV200_HDR_DS_CTRL);
	/* Enable HDR top path (hdr_en=1, edr_en=0). */
	writel(BIT(31), base + CV200_HDR_CTRL);

	/* Enable DHD0 NXG data swap and HDMI mode for RGB 8-bit tunneling. */
	dhd0 = readl(base + CV200_DHD0_CTRL);
	dhd0 |= CV200_DHD0_HDMI_MODE | CV200_DHD0_NXG_SWAP;
	writel(dhd0 | BIT(0), base + CV200_DHD0_CTRL);
}

void histb_vdp_cv200_dv_update_meta(void __iomem *base, dma_addr_t dma,
				    u32 len, u8 md_id)
{
	/* no_md=0, md_ver=0, md_type=0, md_id=md_buf[0], md_eos=0. */
	writel((u32)md_id << 8, base + CV200_HDR_METADATA_HEAD);
	writel(BIT(0) | ((len & 0x3ffu) << 4), base + CV200_HDR_METADATA_CTRL);
	writel(lower_32_bits(dma), base + CV200_METADATA_COEFAD);
	writel(BIT(0), base + CV200_METADATA_PARA_UP);
	writel(BIT(0), base + CV200_HDR_UPD);
}

void histb_vdp_cv200_dv_disable(void __iomem *base)
{
	u32 dhd0;

	writel(0, base + CV200_POLY_CTRL);
	writel(0, base + CV200_NLDQ_CTRL);
	writel(1, base + CV200_COMPOSER_UPD);
	writel(0, base + CV200_HDR_METADATA_CTRL);
	writel(0, base + CV200_HDR_DS_CTRL);
	writel(0, base + CV200_HDR_CTRL);
	dhd0 = readl(base + CV200_DHD0_CTRL);
	dhd0 &= ~CV200_DHD0_NXG_SWAP;
	writel(dhd0 | BIT(0), base + CV200_DHD0_CTRL);
	writel(BIT(0), base + CV200_HDR_UPD);
}

/* ---- Standalone GDM (SDR RGB OSD -> HDR10 PQ / HLG BT.2020) ---- */

static const u16 cv200_gdm_degmm_lut[64] = {
	8602,  9591,  9648, 10439, 11118, 11709, 12232, 12708,
	13139, 13535, 13904, 14254, 14574, 14881, 15171, 15443,
	15706, 15954, 16193, 16423, 16641, 16858, 17057, 17256,
	17448, 17629, 17810, 17984, 18149, 18314, 18476, 18627,
	18778, 18928, 19072, 19210, 19348, 19485, 19614, 19740,
	21495, 22867, 23993, 24950, 25785, 26528, 27198, 27807,
	28364, 28878, 29357, 29805, 30227, 30624, 30997, 31356,
	31693, 32016, 32326, 32620, 32906, 33177, 33441, 33694,
};

static const u16 cv200_gdm_gmm_hdr10[64] = {
	0,     7698,  9827, 11247, 12334, 13224, 13980, 14641,
	15229, 15759, 16243, 16688, 17100, 17485, 17846, 18186,
	18507, 18811, 19894, 20812, 21612, 22320, 22957, 23537,
	24068, 24560, 25017, 25444, 25845, 26224, 26582, 26921,
	27245, 27554, 27849, 28132, 29158, 30051, 30842, 31551,
	32196, 32786, 33330, 33835, 34307, 34749, 35165, 35558,
	35931, 36285, 36622, 36945, 37253, 37549, 37833, 38106,
	38369, 38623, 39558, 40385, 41127, 41800, 42416, 42767,
};

static const u16 cv200_gdm_gmm_hlg[64] = {
	0,     2538,  3589,  4396,  5076,  5675,  6217,  6715,
	7179,  7614,  8026,  8418,  8792,  9151,  9497,  9830,
	10153, 10465, 11631, 12691, 13668, 14581, 15439, 16252,
	17026, 17767, 18478, 19163, 19824, 20463, 21084, 21686,
	22272, 22843, 23401, 23945, 26008, 27920, 29708, 31395,
	32995, 34444, 35733, 36895, 37952, 38921, 39817, 40648,
	41425, 42153, 42839, 43487, 44100, 44684, 45239, 45770,
	46277, 46764, 48530, 50064, 51420, 52636, 53737, 54361,
};

/* 100-nit linear LMS -> PQ LUT for GP0 GDM->CVM2(LMS2IPT) blending under hdr_en=1. */
static const u16 cv200_gdm_gmm_ipt[64] = {
	0,      4485,  5927,  6921,  7698,  8343,  8898,  9388,
	9827,  10226, 10592, 10931, 11247, 11543, 11821, 12085,
	12334, 12572, 13424, 14154, 14794, 15366, 15884, 16358,
	16794, 17199, 17578, 17933, 18268, 18584, 18885, 19171,
	19444, 19705, 19956, 20196, 21074, 21842, 22527, 23145,
	23708, 24226, 24706, 25154, 25572, 25966, 26338, 26690,
	27025, 27343, 27648, 27939, 28218, 28486, 28744, 28993,
	29233, 29465, 30321, 31083, 31770, 32395, 32969, 33500,
};

static void cv200_write_mat3x3(void __iomem *base, u32 off, const s16 m[9])
{
	unsigned int i;

	for (i = 0; i < 9; i++)
		writel((u16)m[i], base + off + i * 4);
}

void histb_vdp_cv200_ghdr_disable(void __iomem *base)
{
	writel(0, base + CV200_GDM_CTRL);
	writel(0, base + CV200_GDM_RGB2LMS_CTRL);
	writel(0, base + CV200_MIXG0_MIX_BYPASS);
}

void histb_vdp_cv200_ghdr_program(void __iomem *base, void *coef_cpu,
				  dma_addr_t coef_dma,
				  enum histb_cv200_ghdr_mode mode)
{
	/* Linear BT.709 RGB -> BT.2020 RGB gamut matrix (Q14). */
	static const s16 m709_to_2020[9] = {
		10279,  5396,   710,
		 1134, 15064,   187,
		  268,  1442, 14673,
	};
	const u16 *gmm_lut;
	__le16 *degmm_dst, *gmm_dst;
	unsigned int i;

	if (mode == HISTB_CV200_GHDR_OFF || !coef_cpu) {
		histb_vdp_cv200_ghdr_disable(base);
		return;
	}

	gmm_lut = (mode == HISTB_CV200_GHDR_SDR_TO_HLG) ?
		  cv200_gdm_gmm_hlg : cv200_gdm_gmm_hdr10;

	degmm_dst = coef_cpu + CV200_HDR_OFF_GDM_DEGMM;
	gmm_dst = coef_cpu + CV200_HDR_OFF_GDM_GMM;
	for (i = 0; i < 64; i++) {
		degmm_dst[i] = cpu_to_le16(cv200_gdm_degmm_lut[i]);
		gmm_dst[i] = cpu_to_le16(gmm_lut[i]);
	}
	dma_wmb();

	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_GDM_DEGMM),
	       base + CV200_GDM_DEGAMM_ADDR);
	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_GDM_GMM),
	       base + CV200_GDM_GAMM_ADDR);
	writel(BIT(0) | BIT(1), base + CV200_GDM_COEFF_UPD);

	/* GDM piecewise-linear DeGamma & Gamma segments (POS1/POS2 HW swapped). */
	writel(0xfcc08040u, base + CV200_GDM_DEGAMMA_POS);
	writel(0x00002222u, base + CV200_GDM_DEGAMMA_STEP);
	writel(0x0f101010u, base + CV200_GDM_DEGAMMA_NUM);
	writel(557056u, base + CV200_GDM_GAMMA_POS0);
	writel(2916352u, base + CV200_GDM_GAMMA_POS2);
	writel(14450688u, base + CV200_GDM_GAMMA_POS1);
	writel(29130752u, base + CV200_GDM_GAMMA_POS3);
	writel(0x1513110fu, base + CV200_GDM_GAMMA_STEP);
	writel(0x07161211u, base + CV200_GDM_GAMMA_NUM);

	cv200_write_mat3x3(base, CV200_GDM_RGB2LMS_COEF, m709_to_2020);
	writel(14, base + CV200_GDM_RGB2LMS_SCALE);
	writel(0, base + CV200_GDM_RGB2LMS_MIN);
	writel(CV200_HDR_LINEAR_MAX_100, base + CV200_GDM_RGB2LMS_MAX);
	for (i = 0; i < 3; i++)
		writel(0, base + CV200_GDM_RGB2LMS_OUT_DC + i * 4);
	writel(1, base + CV200_GDM_RGB2LMS_CTRL);

	/* Enable GDM (en | degamma | gamma | auth) and bypass premultiply. */
	writel(BIT(0) | BIT(1) | BIT(2) | BIT(3), base + CV200_GDM_CTRL);
	writel(BIT(1), base + CV200_MIXG0_MIX_BYPASS);
}

/* ---- Full VDM + CVM1 HiHDR Video Tone Mapping & Cross-Conversion ---- */

/*
 * 33-point normalized ST.2084 PQ EOTF anchors (input 0..1 -> linear nits/10000
 * scaled to Q18 nits [0..2621440000]). Linearly interpolated to 1024 entries.
 */
static const u32 cv200_pq_eotf_33[33] = {
	0u,          473u,        2829u,       9454u,
	25096u,      58040u,      122668u,     242796u,
	457050u,     827160u,     1449600u,    2473960u,
	4129900u,    6766100u,    10913400u,   17368000u,
	27323000u,   42559000u,   65694000u,   100642000u,
	153210000u,  232005000u,  349780000u,  525440000u,
	786960000u,  1175800000u, 1753400000u, 2000000000u,
	2140000000u, 2260000000u, 2380000000u, 2500000000u,
	CV200_HDR_LINEAR_MAX_10K,
};

/* 33-point normalized HLG EOTF anchors (0..1 -> 0..1000 nits in Q18). */
static const u32 cv200_hlg_eotf_33[33] = {
	0u,          85333u,      341333u,     768000u,
	1365333u,    2133333u,    3072000u,    4181333u,
	5461333u,    6912000u,    8533333u,    10325333u,
	12288000u,   14421333u,   16725333u,   19200000u,
	21845333u,   25102000u,   29100000u,   33970000u,
	39880000u,   47050000u,   55750000u,   66300000u,
	79100000u,   94650000u,   113500000u,  136400000u,
	164150000u,  197850000u,  238750000u,  262144000u,
	262144000u,
};

/* 33-point BT.1886 Gamma 2.4 EOTF anchors (0..1 -> 0..100 nits in Q18). */
static const u32 cv200_gamma24_eotf_33[33] = {
	0u,         6380u,      33700u,     89200u,
	178000u,    305000u,    474000u,    689000u,
	953000u,    1270000u,   1642000u,   2073000u,
	2565000u,   3121000u,   3744000u,   4436000u,
	5200000u,   6038000u,   6953000u,   7947000u,
	9023000u,   10183000u,  11428000u,  12762000u,
	14186000u,  15703000u,  17315000u,  19023000u,
	20831000u,  22739000u,  24751000u,  25500000u,
	CV200_HDR_LINEAR_MAX_100,
};

static u32 cv200_interp_33(const u32 anchors[33], u32 idx, u32 max_idx)
{
	u64 pos = (u64)idx * 32;
	u32 seg = div_u64(pos, max_idx);
	u32 rem = pos - (u64)seg * max_idx;
	u64 a, b;

	if (seg >= 32)
		return anchors[32];
	a = anchors[seg];
	b = anchors[seg + 1];
	return (u32)(a + div_u64((b - a) * rem, max_idx));
}

static void cv200_fill_degamma_lut(__le32 *dst, const u32 anchors[33])
{
	unsigned int i;

	for (i = 0; i < 1024; i++) {
		u32 v = anchors ? cv200_interp_33(anchors, i, 1023) :
				  (u32)div_u64((u64)i * CV200_HDR_LINEAR_MAX_10K, 1023);
		dst[i] = cpu_to_le32(v);
	}
}

/*
 * Pack 128-entry piecewise-linear Gamma LUT ({X:u32, A:u28, B:u16}) where
 * HW evaluates y = B[k] + ((x - X[k]) * A[k]) >> 25 for y in [0..65535].
 * Constructed by inverting a monotone EOTF anchor table (or 1:1 linear).
 */
static void cv200_fill_gamma_lut(u8 *dst, const u32 inv_eotf[33])
{
	u32 x[128], b[128];
	unsigned int i;

	for (i = 0; i < 128; i++) {
		b[i] = (i * 65535u + 63u) / 127u;
		x[i] = inv_eotf ? cv200_interp_33(inv_eotf, i, 127) :
				  (u32)div_u64((u64)i * CV200_HDR_LINEAR_MAX_10K, 127);
		if (i > 0 && x[i] <= x[i - 1])
			x[i] = x[i - 1] + 1;
	}

	for (i = 0; i < 128; i++) {
		__le32 *w = (__le32 *)(dst + i * 16);
		u32 a = 0;

		if (i < 127) {
			u32 dx = x[i + 1] - x[i];
			u32 db = b[i + 1] - b[i];
			u64 slope = div_u64(((u64)db << 25) + (dx >> 1), dx);

			a = min_t(u64, slope, 0x0fffffffu);
		}
		w[0] = cpu_to_le32(x[i]);
		w[1] = cpu_to_le32(a | ((b[i] & 0xfu) << 28));
		w[2] = cpu_to_le32(b[i] >> 4);
		w[3] = 0;
	}
}

/*
 * Pack 512-entry VCVM TM/SM LUT in HW interleaved order:
 * 256 bursts x {TM_I[2k], SM_I[2k], TM_S[2k], SM_S[2k], TM_I[2k+1], ...}.
 */
static void cv200_fill_vcvm_lut(u8 *dst, enum histb_cv200_vhdr_mode mode)
{
	unsigned int k;

	for (k = 0; k < 256; k++) {
		__le32 *w = (__le32 *)(dst + k * 16);
		u16 tmi[2], smi[2], tms[2], sms[2];
		unsigned int p;

		for (p = 0; p < 2; p++) {
			u32 idx = 2 * k + p;
			/* Normalized input intensity in Q12 [0..4095]. */
			u32 in_q12 = (idx * 4095u + 255u) / 511u;
			u32 out_q12 = in_q12;
			u32 sat_q12 = 4096u;

			switch (mode) {
			case HISTB_CV200_VHDR_HDR10_TO_SDR:
				/*
				 * CVM1_DEGAMMA is PQ EOTF (0..10000 nits) and
				 * CVM1_LMS2RGB_MAX clips at 100 nits (PQ=2080/4095).
				 * Compress 0..10000 nits PQ smoothly into 0..2080 and
				 * match chroma ratio so 10000-nit primaries stay clean.
				 */
				out_q12 = min_t(u32, (in_q12 * 2550u) / (in_q12 + 950u),
						2080u);
				sat_q12 = in_q12 ?
					  min_t(u32, (out_q12 * 3600u) / in_q12,
						idx > 100 ? 2800u : 4096u) :
					  4096u;
				break;
			case HISTB_CV200_VHDR_HLG_TO_SDR:
				/* Input HLG (0..1000 nits) sits in PQ 0..3080 -> 0..2080. */
				out_q12 = min_t(u32, (in_q12 * 2650u) / (in_q12 + 845u),
						2080u);
				sat_q12 = in_q12 ?
					  min_t(u32, (out_q12 * 4096u) / in_q12, 4096u) :
					  4096u;
				break;
			case HISTB_CV200_VHDR_SDR_TO_HDR10:
				/* Map SDR 0..100 nits (PQ 0..2080) to ~250-nit PQ ceiling. */
				out_q12 = min_t(u32, (in_q12 * 2475u) / 2080u, 4095u);
				break;
			case HISTB_CV200_VHDR_SDR_TO_HLG:
				/* Map SDR 0..100 nits (PQ 0..2080) to ~75% HLG (~203 nits). */
				out_q12 = min_t(u32, (in_q12 * 2380u) / 2080u, 3080u);
				break;
			case HISTB_CV200_VHDR_HDR10_TO_HLG:
				/* Compress 10000-nit PQ into 1000-nit HLG (PQ 0..3080). */
				out_q12 = min_t(u32, (in_q12 * 3700u) / (in_q12 + 820u),
						3080u);
				break;
			case HISTB_CV200_VHDR_HLG_TO_HDR10:
				/* Preserve 0..1000 nits HLG linearly in PQ space. */
				out_q12 = min_t(u32, in_q12, 4095u);
				break;
			default:
				break;
			}
			tmi[p] = (u16)out_q12;
			smi[p] = (u16)sat_q12;
			tms[p] = 4096u;
			sms[p] = 4096u;
		}
		w[0] = cpu_to_le32((u32)tmi[0] | ((u32)smi[0] << 16));
		w[1] = cpu_to_le32((u32)tms[0] | ((u32)sms[0] << 16));
		w[2] = cpu_to_le32((u32)tmi[1] | ((u32)smi[1] << 16));
		w[3] = cpu_to_le32((u32)tms[1] | ((u32)sms[1] << 16));
	}
}

void histb_vdp_cv200_vhdr_disable(void __iomem *base)
{
	static const s16 eye1[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
	static const s16 eye14[9] = { 0x4000, 0, 0, 0, 0x4000, 0, 0, 0, 0x4000 };
	unsigned int i;

	writel(0, base + CV200_HDR_CTRL);
	writel(0, base + CV200_HDR_DS_CTRL);
	/* Keep CVM_CTRL.cvm_en=1 so CVM2 stays active for GP0 RGB identity. */
	writel(BIT(0), base + CV200_CVM_CTRL);
	writel(0, base + CV200_CVM1_IPT2LMS_CTRL);
	writel(0, base + CV200_CVM1_LMS2RGB_CTRL);
	writel(0, base + CV200_CVM1_RGB2YUV_CTRL);

	/* Restore GDM off and CVM2 GP0 EC-CSC unity (Q14, scale 15|BIT(5)). */
	histb_vdp_cv200_ghdr_disable(base);
	cv200_write_mat3x3(base, CV200_CVM2_RGB2YUV_COEF, eye14);
	writel(15 | BIT(5), base + CV200_CVM2_RGB2YUV_SCALE);
	writel(0, base + CV200_CVM2_RGB2YUV_MIN);
	writel(0x7fff, base + CV200_CVM2_RGB2YUV_MAX);
	writel(1, base + CV200_CVM2_RGB2YUV_CTRL);
	/* Restore V0 EC-CSC identity chain. */
	cv200_write_mat3x3(base, CV200_VDM_RGB2LMS_COEF, eye1);
	writel(0, base + CV200_VDM_RGB2LMS_SCALE);
	writel(1, base + CV200_VDM_RGB2LMS_CTRL);
	cv200_write_mat3x3(base, CV200_CVM1_LMS2IPT_COEF, eye14);
	writel(15 | BIT(5), base + CV200_CVM1_LMS2IPT_SCALE);
	writel(0, base + CV200_CVM1_LMS2IPT_MIN);
	writel(0x7fff, base + CV200_CVM1_LMS2IPT_MAX);
	for (i = 0; i < 3; i++)
		writel(0, base + CV200_CVM1_LMS2IPT_OUT_DC + i * 4);
	writel(1, base + CV200_CVM1_LMS2IPT_CTRL);
}

void histb_vdp_cv200_vhdr_program(void __iomem *base, void *coef_cpu,
				  dma_addr_t coef_dma,
				  enum histb_cv200_vhdr_mode mode)
{
	/* BT.2020 and BT.709 limited YCbCr -> full RGB (Q13). */
	static const s16 y2r_2020[9] = {
		9567,     0, 13792,
		9567, -1539, -5344,
		9567, 17597,     0,
	};
	static const s16 y2r_709[9] = {
		9567,     0, 14702,
		9567, -1747, -4370,
		9567, 17329,     0,
	};
	/* BT.2020 / BT.709 linear RGB -> LMS (Q14). */
	static const s16 rgb2lms_2020[9] = {
		7222,  8771,   390,
		2653, 12429,  1300,
		   0,   422, 15961,
	};
	static const s16 rgb2lms_709[9] = {
		5890,  9626,   868,
		2595, 12490,  1299,
		 257,  1451, 14676,
	};
	/* LMS -> IPT (Q13) and IPT -> LMS (Q15). */
	static const s16 lms2ipt[9] = {
		 1638,   1638,   819,
		18248, -19870,  1622,
		 3300,   1463, -4763,
	};
	static const s16 ipt2lms[9] = {
		32767,  3196,   6725,
		32767, -3731,   4365,
		32767,  1069, -22180,
	};
	/* LMS -> BT.709 linear RGB (Q12) and LMS -> BT.2020 linear RGB (Q12). */
	static const s16 lms2rgb_709[9] = {
		22415, -19014,   695,
		-4609,   9393,  -688,
		  122,   -791,  4765,
	};
	static const s16 lms2rgb_2020[9] = {
		14074, -10265,   287,
		-2998,   7518,  -424,
		  -15,   -198,  4309,
	};
	static const s32 out_dc_2020[3] = { 122423345, -46449400, 153501460 };
	static const s32 out_dc_709[3] = { 130457954, -40428057, 151979767 };
	static const s16 rgb_eye14[9] = {
		16384, 0, 0,
		0, 16384, 0,
		0, 0, 16384,
	};
	const s32 *y2r_out_dc;
	const u32 *in_degmm = cv200_pq_eotf_33;
	const u32 *out_gmm_inv = cv200_gamma24_eotf_33;
	u32 lms2rgb_max = CV200_HDR_LINEAR_MAX_100;
	bool in_sdr = false, out_2020 = false;
	unsigned int i;

	if (mode == HISTB_CV200_VHDR_OFF || !coef_cpu) {
		histb_vdp_cv200_vhdr_disable(base);
		return;
	}

	switch (mode) {
	case HISTB_CV200_VHDR_HDR10_TO_SDR:
		in_degmm = cv200_pq_eotf_33;
		out_gmm_inv = cv200_gamma24_eotf_33;
		lms2rgb_max = CV200_HDR_LINEAR_MAX_100;
		break;
	case HISTB_CV200_VHDR_HLG_TO_SDR:
		in_degmm = cv200_hlg_eotf_33;
		out_gmm_inv = cv200_gamma24_eotf_33;
		lms2rgb_max = CV200_HDR_LINEAR_MAX_100;
		break;
	case HISTB_CV200_VHDR_SDR_TO_HDR10:
		in_sdr = true;
		out_2020 = true;
		in_degmm = cv200_gamma24_eotf_33;
		out_gmm_inv = cv200_pq_eotf_33;
		lms2rgb_max = CV200_HDR_LINEAR_MAX_10K;
		break;
	case HISTB_CV200_VHDR_SDR_TO_HLG:
		in_sdr = true;
		out_2020 = true;
		in_degmm = cv200_gamma24_eotf_33;
		out_gmm_inv = cv200_hlg_eotf_33;
		lms2rgb_max = 262144000u; /* 1000 nits in Q18 */
		break;
	case HISTB_CV200_VHDR_HDR10_TO_HLG:
		out_2020 = true;
		in_degmm = cv200_pq_eotf_33;
		out_gmm_inv = cv200_hlg_eotf_33;
		lms2rgb_max = 262144000u; /* 1000 nits in Q18 */
		break;
	case HISTB_CV200_VHDR_HLG_TO_HDR10:
		out_2020 = true;
		in_degmm = cv200_hlg_eotf_33;
		out_gmm_inv = cv200_pq_eotf_33;
		lms2rgb_max = CV200_HDR_LINEAR_MAX_10K;
		break;
	default:
		histb_vdp_cv200_vhdr_disable(base);
		return;
	}

	/* Build all 5 VDM/CVM1 DMA LUT buffers before asserting PARA_UP. */
	cv200_fill_degamma_lut(coef_cpu + CV200_HDR_OFF_VDM_DEGMM, in_degmm);
	cv200_fill_gamma_lut(coef_cpu + CV200_HDR_OFF_VDM_GMM, cv200_pq_eotf_33);
	cv200_fill_vcvm_lut(coef_cpu + CV200_HDR_OFF_CVM_VCVM, mode);
	cv200_fill_degamma_lut(coef_cpu + CV200_HDR_OFF_CVM_DEGMM, cv200_pq_eotf_33);
	cv200_fill_gamma_lut(coef_cpu + CV200_HDR_OFF_CVM_GMM, out_gmm_inv);
	dma_wmb();

	/* Composer upsample full 14-bit clip range, bypass polynomial. */
	writel((16383u << 16) | 0u, base + CV200_COMPOSER_US_CLIP);
	writel(0, base + CV200_POLY_CTRL);
	writel(0, base + CV200_NLDQ_CTRL);
	writel(1, base + CV200_COMPOSER_UPD);

	/* VDM YUV -> RGB (V0), bypass V0 legacy CSC; enable vdm_v0_gamma_en. */
	writel(0, base + CV200_V0_CSC_IDC);
	cv200_write_mat3x3(base, CV200_VDM_YUV2RGB_COEF,
			   in_sdr ? y2r_709 : y2r_2020);
	writel(13, base + CV200_VDM_YUV2RGB_SCALE);
	y2r_out_dc = in_sdr ? out_dc_709 : out_dc_2020;
	for (i = 0; i < 3; i++) {
		writel(0, base + CV200_VDM_YUV2RGB_IN_DC + i * 4);
		writel((u32)y2r_out_dc[i], base + CV200_VDM_YUV2RGB_OUT_DC + i * 4);
	}
	writel(BIT(0) | BIT(1) | BIT(8), base + CV200_VDM_YUV2RGB_CTRL);

	/* VDM RGB -> LMS. */
	cv200_write_mat3x3(base, CV200_VDM_RGB2LMS_COEF,
			   in_sdr ? rgb2lms_709 : rgb2lms_2020);
	writel(14, base + CV200_VDM_RGB2LMS_SCALE);
	writel(0, base + CV200_VDM_RGB2LMS_MIN);
	writel(CV200_HDR_LINEAR_MAX_10K, base + CV200_VDM_RGB2LMS_MAX);
	writel(1, base + CV200_VDM_RGB2LMS_CTRL);

	/* VDM input normalization & DMA LUTs. */
	writel(0, base + CV200_VDM_IN_RANGEMIN);
	writel(16383, base + CV200_VDM_IN_RANGE);
	writel(65540, base + CV200_VDM_IN_RANGEINV);
	writel(64, base + CV200_VDM_IMAP_IPTOFF0);
	writel(512, base + CV200_VDM_IMAP_IPTOFF0 + 4);
	writel(512, base + CV200_VDM_IMAP_IPTOFF0 + 8);
	writel(4902930u, base + CV200_VDM_IMAP_IPTSCALE);
	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_VDM_DEGMM),
	       base + CV200_VDM_COEFAD);
	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_VDM_GMM),
	       base + CV200_VDM_COEFAD1);
	writel(BIT(0) | BIT(1), base + CV200_VDM_PARA_UP);
	/* VDM: en | norm | degamma | gamma | 10-bit | YUV in | PQ/HiHDR EOTF. */
	writel(BIT(0) | BIT(1) | BIT(2) | BIT(3) | BIT(4) | BIT(6) | BIT(7),
	       base + CV200_VDM_CTRL);

	/* CVM1: LMS -> IPT -> VCVM TM/SM -> LMS -> RGB (direct RGB to CBM1). */
	cv200_write_mat3x3(base, CV200_CVM1_LMS2IPT_COEF, lms2ipt);
	writel(13, base + CV200_CVM1_LMS2IPT_SCALE);
	writel((u16)(-((1 << 15) - 1)), base + CV200_CVM1_LMS2IPT_MIN);
	writel((1 << 15) - 1, base + CV200_CVM1_LMS2IPT_MAX);
	for (i = 0; i < 3; i++)
		writel(0, base + CV200_CVM1_LMS2IPT_OUT_DC + i * 4);
	writel(1, base + CV200_CVM1_LMS2IPT_CTRL);

	cv200_write_mat3x3(base, CV200_CVM1_IPT2LMS_COEF, ipt2lms);
	writel(15, base + CV200_CVM1_IPT2LMS_SCALE);
	writel(0, base + CV200_CVM1_IPT2LMS_MIN);
	writel(0xffff, base + CV200_CVM1_IPT2LMS_MAX);
	writel(1, base + CV200_CVM1_IPT2LMS_CTRL);

	cv200_write_mat3x3(base, CV200_CVM1_LMS2RGB_COEF,
			   out_2020 ? lms2rgb_2020 : lms2rgb_709);
	writel(12, base + CV200_CVM1_LMS2RGB_SCALE);
	writel(0, base + CV200_CVM1_LMS2RGB_MIN);
	writel(lms2rgb_max, base + CV200_CVM1_LMS2RGB_MAX);
	writel(1, base + CV200_CVM1_LMS2RGB_CTRL);

	/* CVM1_RGB2YUV uses Q14 unity (16384 >> 14 = 1.0) for full-range RGB to CBM1. */
	cv200_write_mat3x3(base, CV200_CVM1_RGB2YUV_COEF, rgb_eye14);
	writel(14, base + CV200_CVM1_RGB2YUV_SCALE);
	for (i = 0; i < 3; i++)
		writel(0, base + CV200_CVM1_RGB2YUV_OUT_DC + i * 4);
	writel(1, base + CV200_CVM1_RGB2YUV_CTRL);
	writel(0, base + CV200_HDR_DS_CTRL);
	writel(0, base + CV200_CVM1_OUT_RANGEMIN);
	writel(0x0000fff0u, base + CV200_CVM1_OUT_RANGEOVER);
	writel(0, base + CV200_CVM1_OMAP_IPTOFF0);
	writel(0, base + CV200_CVM1_OMAP_IPTOFF0 + 4);
	writel(0, base + CV200_CVM1_OMAP_IPTOFF0 + 8);
	writel(4095u, base + CV200_CVM1_OMAP_IPTSCALE);

	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_CVM_GMM),
	       base + CV200_CVM1_GAMMA_COEFAD);
	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_CVM_VCVM),
	       base + CV200_CVM1_VCVM_COEFAD);
	writel(lower_32_bits(coef_dma + CV200_HDR_OFF_CVM_DEGMM),
	       base + CV200_CVM1_DEGAMMA_COEFAD);
	writel(BIT(0) | BIT(1) | BIT(2), base + CV200_CVM1_PARA_UP);

	/*
	 * Under hdr_en=1, CBM_MIX1 blends V0 and GP0 in IPT space before
	 * CVM1_IPT2LMS -> CVM1_DEGAMMA -> CVM1_LMS2RGB -> CVM1_GAMMA.
	 * Configure GDM (sRGB DeGamma -> BT.709 RGB2LMS Q15 -> 100-nit PQ
	 * Gamma) + CVM2 (LMS2IPT Q13) per SDK VDP_DRV_SetHisiGdm() so SDR
	 * graphics OSD renders accurately in both SDR and HDR10/HLG outputs.
	 */
	{
		static const s16 gdm_rgb2lms_709[9] = {
			10290, 20954,  1524,
			 5092, 24832,  2842,
			  580,  3586, 28600,
		};
		__le16 *g_degmm = coef_cpu + CV200_HDR_OFF_GDM_DEGMM;
		__le16 *g_gmm = coef_cpu + CV200_HDR_OFF_GDM_GMM;

		for (i = 0; i < 64; i++) {
			g_degmm[i] = cpu_to_le16(cv200_gdm_degmm_lut[i]);
			g_gmm[i] = cpu_to_le16(cv200_gdm_gmm_ipt[i]);
		}
		dma_wmb();

		writel(lower_32_bits(coef_dma + CV200_HDR_OFF_GDM_DEGMM),
		       base + CV200_GDM_DEGAMM_ADDR);
		writel(lower_32_bits(coef_dma + CV200_HDR_OFF_GDM_GMM),
		       base + CV200_GDM_GAMM_ADDR);
		writel(BIT(0) | BIT(1), base + CV200_GDM_COEFF_UPD);
		writel(0xfcc08040u, base + CV200_GDM_DEGAMMA_POS);
		writel(0x00002222u, base + CV200_GDM_DEGAMMA_STEP);
		writel(0x0f101010u, base + CV200_GDM_DEGAMMA_NUM);
		writel(557056u, base + CV200_GDM_GAMMA_POS0);
		writel(2916352u, base + CV200_GDM_GAMMA_POS2);
		writel(14450688u, base + CV200_GDM_GAMMA_POS1);
		writel(29130752u, base + CV200_GDM_GAMMA_POS3);
		writel(0x1513110fu, base + CV200_GDM_GAMMA_STEP);
		writel(0x07161211u, base + CV200_GDM_GAMMA_NUM);
		cv200_write_mat3x3(base, CV200_GDM_RGB2LMS_COEF, gdm_rgb2lms_709);
		writel(15, base + CV200_GDM_RGB2LMS_SCALE);
		writel(0, base + CV200_GDM_RGB2LMS_MIN);
		writel((1u << 25) - 1, base + CV200_GDM_RGB2LMS_MAX);
		for (i = 0; i < 3; i++)
			writel(0, base + CV200_GDM_RGB2LMS_OUT_DC + i * 4);
		writel(1, base + CV200_GDM_RGB2LMS_CTRL);
		writel(BIT(0) | BIT(1) | BIT(2) | BIT(3), base + CV200_GDM_CTRL);
		writel(BIT(1), base + CV200_MIXG0_MIX_BYPASS);

		cv200_write_mat3x3(base, CV200_CVM2_RGB2YUV_COEF, lms2ipt);
		writel(13, base + CV200_CVM2_RGB2YUV_SCALE);
		writel(0x8001, base + CV200_CVM2_RGB2YUV_MIN);
		writel(0x7fff, base + CV200_CVM2_RGB2YUV_MAX);
		writel(1, base + CV200_CVM2_RGB2YUV_CTRL);
	}
	/*
	 * CVM: en | vcvm | out_degamma | out_gamma | denorm | out_color=1
	 * (enables CVM1_RGB2YUV output stage) | 12-bit output.
	 */
	writel(BIT(0) | BIT(2) | BIT(3) | BIT(4) | BIT(5) | BIT(7) | (2u << 8),
	       base + CV200_CVM_CTRL);
	/* Enable top-level HDR path (hdr_en=1, edr_en=0). */
	writel(BIT(31), base + CV200_HDR_CTRL);
}
