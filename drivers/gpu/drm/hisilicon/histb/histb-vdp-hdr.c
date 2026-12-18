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
#define CV200_VDM_YUV2RGB_CTRL	0x3500
#define CV200_VDM_YUV2RGB_COEF	0x3504
#define CV200_VDM_YUV2RGB_SCALE	0x354c
#define CV200_VDM_YUV2RGB_IN_DC	0x3550
#define CV200_VDM_YUV2RGB_OUT_DC	0x355c
#define CV200_VDM_RGB2LMS_CTRL	0x3600
#define CV200_VDM_RGB2LMS_MIN	0x362c
#define CV200_VDM_RGB2LMS_MAX	0x3630
#define CV200_GDM_CTRL		0x3700
#define CV200_GDM_RGB2LMS_CTRL	0x3800
#define CV200_CVM_CTRL		0x3900
#define CV200_CVM1_LMS2IPT_CTRL	0x3a00
#define CV200_CVM1_LMS2IPT_MIN	0x3a2c
#define CV200_CVM1_LMS2IPT_MAX	0x3a30
#define CV200_CVM1_IPT2LMS_CTRL	0x3b00
#define CV200_CVM1_IPT2LMS_MIN	0x3b2c
#define CV200_CVM1_IPT2LMS_MAX	0x3b30
#define CV200_CVM1_LMS2RGB_CTRL	0x3c00
#define CV200_CVM1_LMS2RGB_MIN	0x3c2c
#define CV200_CVM1_LMS2RGB_MAX	0x3c30
#define CV200_CVM1_RGB2YUV_CTRL	0x3d00
#define CV200_CVM2_RGB2YUV_CTRL	0x3e00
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
#define CV200_DHD0_CTRL		0xc000
#define CV200_DHD0_HDMI_MODE	BIT(14)
#define CV200_DHD0_NXG_SWAP	BIT(27)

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
