// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798MV310 / Goke GK6323V100C VDP HiHDR_V (video HDR) and
 * GHDR (graphics/OSD HDR) hardware pipeline support.
 *
 * Register layout and PQ coefficient tables match the Hi3798MV310 VDP HAL
 * (hi_reg_vdp.h, vdp_drv_ip_hihdr_v.c, vdp_drv_gfx_hdr.c, pq_hal_hdr.c,
 * pq_hal_gfxhdr.c). Always enables the module clock-gate bit in VHDR_CTRL /
 * GHDR_CTRL before accessing downstream sub-block registers.
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/string.h>

#include "histb-vdp-mv310-hdr.h"

/* Parameter DMA channel registers (S_VDP_REGS_TYPE) */
#define MV310_PARA_ADDR_VHDR_D		0x0e4c
#define MV310_PARA_ADDR_VHDR_S		0x0e54
#define MV310_PARA_ADDR_GHDR_TMP	0x0e74
#define MV310_PARA_ADDR_GHDR_GMM	0x0e7c
#define MV310_PARA_UP_VHD		0x0f00

#define MV310_VHDR_D_OFF		0x000
#define MV310_VHDR_S_OFF		0x200
#define MV310_GHDR_TMP_OFF		0x400
#define MV310_GHDR_GMM_OFF		0x600

/* HIHDR_V registers (0xb100..0xb748) */
#define MV310_VHDR_CTRL			0xb100
#define MV310_VHDR_DEGAMMA_CTRL		0xb200
#define MV310_VHDR_DEGAMMA_STEP1	0xb20c
#define MV310_VHDR_DEGAMMA_STEP2	0xb210
#define MV310_VHDR_DEGAMMA_POS1		0xb214
#define MV310_VHDR_DEGAMMA_NUM1		0xb224
#define MV310_VHDR_DEGAMMA_NUM2		0xb228
#define MV310_VHDR_GAMUT_CTRL		0xb300
#define MV310_VHDR_GAMUT_COEF00		0xb304
#define MV310_VHDR_GAMUT_SCALE		0xb328
#define MV310_VHDR_GAMUT_IDC0		0xb32c
#define MV310_VHDR_GAMUT_CLIP_MIN	0xb344
#define MV310_VHDR_GAMUT_CLIP_MAX	0xb348
#define MV310_VHDR_TONEMAP_CTRL		0xb400
#define MV310_VHDR_TONEMAP_STEP1	0xb410
#define MV310_VHDR_TONEMAP_STEP2	0xb414
#define MV310_VHDR_TONEMAP_POS1		0xb418
#define MV310_VHDR_TONEMAP_NUM1		0xb438
#define MV310_VHDR_TONEMAP_NUM2		0xb43c
#define MV310_VHDR_TONEMAP_SM_STEP1	0xb440
#define MV310_VHDR_TONEMAP_SM_STEP2	0xb444
#define MV310_VHDR_TONEMAP_SM_POS1	0xb448
#define MV310_VHDR_TONEMAP_SM_NUM1	0xb468
#define MV310_VHDR_TONEMAP_SM_NUM2	0xb46c
#define MV310_VHDR_TONEMAP_LUMA_COEF0	0xb470
#define MV310_VHDR_TONEMAP_LUMA_SCALE	0xb47c
#define MV310_VHDR_TONEMAP_COEF_SCALE	0xb480
#define MV310_VHDR_TONEMAP_CLIP_MIN	0xb484
#define MV310_VHDR_TONEMAP_CLIP_MAX	0xb488
#define MV310_VHDR_TONEMAP_OUT_DC0	0xb48c
#define MV310_VHDR_TONEMAP_ALPHA	0xb498
#define MV310_VHDR_GAMMA_CTRL		0xb500
#define MV310_VHDR_GAMMA_STEP1		0xb50c
#define MV310_VHDR_GAMMA_STEP2		0xb510
#define MV310_VHDR_GAMMA_POS1		0xb514
#define MV310_VHDR_GAMMA_NUM1		0xb534
#define MV310_VHDR_GAMMA_NUM2		0xb538
#define MV310_VHDR_DITHER_CTRL		0xb600
#define MV310_VHDR_DITHER_THR		0xb604
#define MV310_VHDR_DITHER_SED_Y0	0xb608
#define MV310_VHDR_RGB2YUV_CTRL		0xb700
#define MV310_VHDR_RGB2YUV_COEF0	0xb704
#define MV310_VHDR_RGB2YUV_SCALE2P	0xb728
#define MV310_VHDR_RGB2YUV_IDC0		0xb72c
#define MV310_VHDR_RGB2YUV_MIN		0xb744
#define MV310_VHDR_RGB2YUV_MAX		0xb748

/* GHDR registers (0xd000..0xd548) */
#define MV310_GHDR_CTRL			0xd000
#define MV310_GHDR_GAMUT_CTRL		0xd100
#define MV310_GHDR_GAMUT_COEF00		0xd104
#define MV310_GHDR_GAMUT_SCALE		0xd128
#define MV310_GHDR_GAMUT_CLIP_MIN	0xd12c
#define MV310_GHDR_GAMUT_CLIP_MAX	0xd130
#define MV310_GHDR_TONEMAP_CTRL		0xd200
#define MV310_GHDR_TONEMAP_STEP		0xd20c
#define MV310_GHDR_TONEMAP_POS1		0xd210
#define MV310_GHDR_TONEMAP_NUM		0xd220
#define MV310_GHDR_TONEMAP_LUMA_COEF0	0xd224
#define MV310_GHDR_TONEMAP_LUMA_SCALE	0xd230
#define MV310_GHDR_TONEMAP_COEF_SCALE	0xd234
#define MV310_GHDR_TONEMAP_CLIP_MIN	0xd238
#define MV310_GHDR_TONEMAP_CLIP_MAX	0xd23c
#define MV310_GHDR_GAMMA_CTRL		0xd300
#define MV310_GHDR_GAMMA_STEP1		0xd30c
#define MV310_GHDR_GAMMA_STEP2		0xd310
#define MV310_GHDR_GAMMA_POS1		0xd314
#define MV310_GHDR_GAMMA_NUM1		0xd324
#define MV310_GHDR_GAMMA_NUM2		0xd328
#define MV310_GHDR_DITHER_CTRL		0xd400
#define MV310_GHDR_DITHER_THR		0xd404
#define MV310_GHDR_DITHER_SED_Y0	0xd408
#define MV310_GHDR_RGB2YUV_CTRL		0xd500
#define MV310_GHDR_RGB2YUV_COEF0	0xd504
#define MV310_GHDR_RGB2YUV_SCALE2P	0xd528
#define MV310_GHDR_RGB2YUV_IDC0		0xd52c
#define MV310_GHDR_RGB2YUV_MIN		0xd544
#define MV310_GHDR_RGB2YUV_MAX		0xd548

#define MV310_DITHER_SEED0		2147483647U
#define MV310_DITHER_SEED1		2140000000U

/* ---- VHDR DeGamma LUTs (64 x 21-bit) ---- */
static const u32 vhdr_degmm_pq[64] = {
	0, 0, 0, 1, 1, 3, 5, 7,
	11, 15, 21, 28, 36, 46, 58, 87,
	125, 174, 238, 317, 416, 537, 686, 867,
	1085, 1346, 1659, 2031, 2472, 2993, 3607, 4328,
	5173, 6163, 7317, 8663, 10229, 12048, 14160, 16607,
	19440, 22718, 26507, 30884, 35936, 41765, 48488, 56239,
	65172, 87326, 116731, 155767, 207621, 276578, 368425, 491012,
	655041, 875176, 1012329, 1171636, 1356864, 1572464, 1823705, 2097151,
};

static const u32 vhdr_degmm_hlg[64] = {
	0, 11, 43, 96, 171, 385, 684, 1069,
	1539, 2095, 2736, 3463, 4275, 5173, 6156, 8379,
	10944, 13851, 17100, 20691, 24624, 28899, 33516, 38475,
	43776, 49419, 55404, 61731, 68400, 75411, 82764, 90459,
	98496, 106875, 115596, 124659, 134064, 143811, 153900, 164331,
	175105, 186562, 199066, 212713, 227607, 243862, 261603, 280966,
	302098, 350333, 407789, 476226, 557745, 654846, 770507, 908276,
	1072379, 1267850, 1379179, 1500683, 1633293, 1778022, 1935979, 2097151,
};

static const u32 vhdr_degmm_24[64] = {
	0, 3, 18, 49, 97, 257, 513, 877,
	1358, 1966, 2709, 3594, 4627, 5817, 7168, 10377,
	14297, 18967, 24424, 30701, 37831, 45844, 54768, 64630,
	75458, 87276, 100108, 113979, 128910, 144925, 162043, 180286,
	199675, 220228, 241965, 264904, 289065, 314464, 341120, 369049,
	398269, 428795, 460644, 493832, 528375, 564287, 601585, 640282,
	680393, 764917, 855269, 951557, 1053890, 1162369, 1277098, 1398174,
	1525694, 1659752, 1729263, 1800442, 1873302, 1947853, 2024107, 2097151,
};

/* ---- VHDR ToneMapping LUTs (64 x 16-bit) ---- */
static const u32 vhdr_tm_hdr2sdr[64] = {
	0, 1968, 2606, 3022, 3464, 4607, 5057, 5072,
	5021, 5004, 5013, 5027, 5049, 5022, 4996, 5049,
	5119, 5142, 5088, 5000, 4998, 5022, 5059, 5066,
	5038, 5053, 5069, 5086, 5102, 5158, 5049, 4838,
	4638, 4441, 4229, 4036, 3850, 3237, 2800, 2485,
	2237, 2039, 1867, 1717, 1586, 1472, 1371, 1282,
	1206, 1138, 1078, 1024, 976, 819, 703, 616,
	548, 494, 449, 411, 379, 351, 328, 307,
};

static const u32 vhdr_tm_hlg2sdr[64] = {
	1982, 1982, 2276, 2467, 2613, 2995, 3242, 3427,
	3575, 3700, 3807, 3901, 4191, 4398, 4684, 4879,
	5023, 5135, 5304, 5429, 5528, 5611, 5683, 5907,
	6078, 6220, 6341, 6449, 6544, 6630, 6708, 6778,
	6843, 6902, 6956, 7006, 7052, 7202, 7310, 7385,
	7435, 7464, 7476, 7474, 7460, 7437, 7404, 7364,
	7318, 7266, 7210, 7150, 7086, 6807, 6505, 6195,
	5888, 5589, 5302, 5029, 4772, 4531, 4306, 4096,
};

static const u32 vhdr_tm_sdr2hdr1000[64] = {
	10820, 10820, 5410, 3743, 4522, 6551, 6799, 6947,
	6926, 6905, 6889, 6853, 6774, 6714, 6604, 6510,
	6474, 6434, 6354, 6285, 6236, 6201, 6175, 6092,
	6070, 6040, 6019, 6024, 6030, 6038, 6047, 6056,
	6064, 6093, 6105, 6131, 6159, 6248, 6370, 6475,
	6600, 6745, 6877, 7033, 7176, 7338, 7508, 7668,
	7855, 8037, 8212, 8418, 8610, 9475, 10474, 11620,
	12945, 14521, 16321, 18500, 21081, 24253, 28346, 32733,
};

static const u32 vhdr_tm_sdr2hlg[64] = {
	10339, 10339, 10339, 5169, 3554, 4814, 4702, 4549,
	4354, 4208, 4105, 3991, 3685, 3488, 3207, 3021,
	2895, 2794, 2634, 2515, 2424, 2351, 2291, 2118,
	2012, 1931, 1867, 1821, 1783, 1750, 1721, 1696,
	1674, 1658, 1640, 1627, 1616, 1576, 1553, 1535,
	1525, 1523, 1521, 1525, 1529, 1537, 1547, 1556,
	1571, 1585, 1599, 1617, 1634, 1717, 1819, 1940,
	2081, 2250, 2441, 2671, 2939, 3262, 3672, 4096,
};

static const u32 vhdr_tm_hdr2hlg[64] = {
	11074, 11074, 9866, 9221, 8790, 7831, 7319, 6976,
	6722, 6521, 6355, 6215, 5809, 5537, 5175, 4933,
	4753, 4611, 4395, 4234, 4108, 4004, 3915, 3660,
	3488, 3361, 3260, 3178, 3108, 3047, 2994, 2947,
	2905, 2866, 2831, 2799, 2769, 2668, 2588, 2341,
	2048, 1820, 1638, 1489, 1365, 1260, 1170, 1092,
	1024, 964, 910, 862, 819, 683, 585, 512,
	455, 410, 372, 341, 315, 293, 273, 256,
};

static const u32 vhdr_tm_hlg2hdr[64] = {
	2853, 2853, 3277, 3554, 3764, 4324, 4689, 4967,
	5193, 5386, 5555, 5705, 6187, 6554, 7107, 7528,
	7872, 8164, 8648, 9042, 9378, 9672, 9933, 10773,
	11411, 11931, 12374, 12762, 13107, 13420, 13705, 13969,
	14214, 14444, 14659, 14863, 15056, 15743, 16328, 16839,
	17295, 17707, 18084, 18432, 18756, 19059, 19343, 19612,
	19867, 20109, 20340, 20562, 20774, 21545, 22220, 22821,
	23365, 23863, 24322, 24749, 25148, 25524, 25878, 26214,
};

/* ---- VHDR Saturation Mapping LUTs (32 x 10-bit) ---- */
static const u32 vhdr_sm_linear[32] = {
	256, 256, 256, 256, 256, 256, 256, 256,
	256, 256, 256, 256, 256, 256, 256, 256,
	256, 256, 256, 256, 256, 256, 256, 256,
	256, 256, 256, 256, 256, 256, 256, 256,
};

static const u32 vhdr_sm_hdr2sdr[32] = {
	167, 227, 260, 289, 292, 289, 276, 269,
	263, 261, 261, 263, 263, 258, 244, 222,
	209, 203, 200, 194, 190, 187, 185, 182,
	180, 179, 175, 174, 173, 173, 174, 174,
};

static const u32 vhdr_sm_sdr2hdr[32] = {
	77, 128, 144, 169, 188, 205, 242, 246,
	251, 254, 256, 256, 256, 256, 256, 256,
	256, 255, 251, 183, 179, 179, 179, 179,
	179, 179, 179, 179, 179, 179, 179, 179,
};

/* ---- VHDR Gamma LUTs (64 x 12-bit) ---- */
static const u32 vhdr_gmm_22[64] = {
	0, 26, 36, 44, 50, 68, 82, 93,
	103, 112, 120, 128, 154, 175, 211, 240,
	266, 289, 329, 364, 396, 425, 451, 543,
	618, 684, 744, 798, 847, 894, 938, 979,
	1019, 1057, 1093, 1128, 1161, 1285, 1396, 1498,
	1591, 1679, 1761, 1839, 1913, 1984, 2052, 2118,
	2181, 2242, 2301, 2358, 2413, 2622, 2812, 2988,
	3153, 3307, 3454, 3593, 3726, 3854, 3977, 4095,
};

static const u32 vhdr_gmm_pq1000[64] = {
	0, 108, 151, 181, 206, 278, 327, 367,
	400, 429, 454, 477, 551, 609, 697, 765,
	820, 867, 945, 1008, 1061, 1108, 1149, 1279,
	1376, 1454, 1519, 1575, 1624, 1668, 1708, 1744,
	1778, 1809, 1838, 1865, 1891, 1980, 2054, 2118,
	2173, 2222, 2267, 2307, 2344, 2378, 2410, 2440,
	2467, 2494, 2518, 2542, 2564, 2644, 2712, 2771,
	2823, 2869, 2912, 2950, 2986, 3019, 3050, 3079,
};

static const u32 vhdr_gmm_pq1250[64] = {
	0, 121, 167, 201, 227, 304, 358, 400,
	435, 466, 493, 517, 596, 657, 749, 820,
	878, 927, 1008, 1074, 1129, 1177, 1220, 1354,
	1454, 1533, 1600, 1657, 1708, 1753, 1794, 1831,
	1865, 1897, 1926, 1954, 1980, 2071, 2146, 2210,
	2267, 2317, 2361, 2402, 2440, 2474, 2506, 2536,
	2564, 2591, 2616, 2639, 2662, 2742, 2810, 2869,
	2922, 2969, 3011, 3050, 3086, 3119, 3150, 3178,
};

static const u32 vhdr_gmm_hlg[64] = {
	0, 28, 39, 48, 55, 78, 96, 111,
	124, 136, 147, 157, 192, 222, 271, 313,
	350, 384, 443, 496, 543, 586, 627, 768,
	887, 991, 1086, 1173, 1254, 1330, 1402, 1470,
	1536, 1598, 1659, 1717, 1773, 1982, 2165, 2313,
	2436, 2541, 2633, 2714, 2788, 2854, 2916, 2972,
	3024, 3073, 3119, 3162, 3203, 3346, 3466, 3569,
	3660, 3740, 3812, 3878, 3939, 3995, 4047, 4095,
};

/* ---- GHDR LUTs ---- */
static const u32 ghdr_tm_sdr2hdr1500[32] = {
	0, 4080, 3996, 3952, 3940, 3930, 3937, 3944,
	3953, 3974, 3983, 4002, 4023, 4043, 4074, 4094,
	4126, 4173, 4225, 4284, 4351, 4414, 4474, 4533,
	4611, 4899, 5221, 5943, 6835, 7914, 9252, 10923,
};

static const u32 ghdr_gmm_pq1500[64] = {
	0, 132, 181, 217, 246, 327, 384, 429,
	466, 498, 526, 551, 634, 697, 794, 867,
	927, 978, 1061, 1129, 1186, 1235, 1279, 1417,
	1519, 1600, 1668, 1727, 1778, 1824, 1865, 1903,
	1938, 1970, 2000, 2028, 2054, 2146, 2222, 2287,
	2344, 2394, 2440, 2481, 2518, 2553, 2586, 2616,
	2644, 2671, 2696, 2720, 2742, 2823, 2891, 2950,
	3003, 3050, 3092, 3131, 3167, 3200, 3231, 3260,
};

/* ---- 3x3 Gamut Matrices (S1.14) ---- */
static const s16 gamut_2020_to_709[9] = {
	19842, -3458, 0,
	-2028, 18412, 0,
	-300, -1618, 18302,
};

static const s16 gamut_709_to_2020[9] = {
	10279, 5396, 710,
	1134, 15064, 187,
	268, 1442, 14673,
};

static const s16 gamut_identity[9] = {
	16384, 0, 0,
	0, 16384, 0,
	0, 0, 16384,
};

static u8 *mv310_pack_lut128(u8 *dst, const u32 *lut, unsigned int len,
			     unsigned int bit_len, unsigned int cycle_num)
{
	unsigned int bursts = DIV_ROUND_UP(len, cycle_num);
	u32 mask = bit_len >= 32 ? U32_MAX : ((1U << bit_len) - 1);
	unsigned int k, m;

	for (k = 0; k < bursts; k++) {
		u32 w[4] = {};
		unsigned int depth = 0;

		for (m = 0; m < cycle_num; m++) {
			unsigned int idx = k * cycle_num + m;
			u32 val = (idx < len ? lut[idx] : 0) & mask;
			unsigned int wi = depth >> 5;
			unsigned int sh = depth & 31;

			if (wi < 4) {
				w[wi] |= val << sh;
				if (sh + bit_len > 32 && wi + 1 < 4)
					w[wi + 1] |= val >> (32 - sh);
			}
			depth += bit_len;
		}
		memcpy(dst, w, sizeof(w));
		dst += sizeof(w);
	}
	return dst;
}

static inline u32 pack4_byte(u32 a, u32 b, u32 c, u32 d)
{
	return (a & 0xff) | ((b & 0xff) << 8) | ((c & 0xff) << 16) | ((d & 0xff) << 24);
}

void histb_mv310_vhdr_disable(void __iomem *base)
{
	/* Enable clock gate before clearing sub-blocks, then disable VHDR. */
	writel(BIT(2), base + MV310_VHDR_CTRL);
	readl(base + MV310_VHDR_CTRL);
	writel(0, base + MV310_VHDR_DEGAMMA_CTRL);
	writel(0, base + MV310_VHDR_GAMUT_CTRL);
	writel(0, base + MV310_VHDR_TONEMAP_CTRL);
	writel(0, base + MV310_VHDR_GAMMA_CTRL);
	writel(0, base + MV310_VHDR_DITHER_CTRL);
	writel(0, base + MV310_VHDR_RGB2YUV_CTRL);
	writel(0, base + MV310_VHDR_CTRL);
}

void histb_mv310_vhdr_program(void __iomem *base, void *coef_cpu,
			      dma_addr_t coef_dma,
			      enum histb_mv310_vhdr_mode mode)
{
	static const u32 degmm_pos[8] = { 0, 0, 16, 96, 640, 928, 1023, 1023 };
	static const u32 tmap_pos[8] = {
		128, 1024, 2048, 6144, 16384, 131072, 655360, 2097151,
	};
	static const u32 smap_pos[8] = {
		4, 28, 92, 220, 476, 4060, 18396, 65535,
	};
	static const u16 luma_2020[3] = { 1076, 2777, 243 };
	static const u16 luma_709[3] = { 871, 2929, 296 };
	const u32 *degmm_lut, *tm_lut, *sm_lut, *gmm_lut;
	const s16 *gamut;
	const u16 *luma;
	u32 tm_scale, mix_alpha = 0, out_dc = 0;
	u8 *p;
	unsigned int i;

	if (mode == HISTB_MV310_VHDR_OFF || !coef_cpu) {
		histb_mv310_vhdr_disable(base);
		return;
	}

	switch (mode) {
	case HISTB_MV310_VHDR_HDR10_TO_SDR:
		degmm_lut = vhdr_degmm_pq;
		tm_lut = vhdr_tm_hdr2sdr;
		sm_lut = vhdr_sm_hdr2sdr;
		gmm_lut = vhdr_gmm_22;
		gamut = gamut_2020_to_709;
		luma = luma_2020;
		tm_scale = 8;
		mix_alpha = 64;
		break;
	case HISTB_MV310_VHDR_HLG_TO_SDR:
		degmm_lut = vhdr_degmm_hlg;
		tm_lut = vhdr_tm_hlg2sdr;
		sm_lut = vhdr_sm_linear;
		gmm_lut = vhdr_gmm_22;
		gamut = gamut_2020_to_709;
		luma = luma_2020;
		tm_scale = 12;
		out_dc = 514;
		break;
	case HISTB_MV310_VHDR_SDR_TO_HDR10:
		degmm_lut = vhdr_degmm_24;
		tm_lut = vhdr_tm_sdr2hdr1000;
		sm_lut = vhdr_sm_sdr2hdr;
		gmm_lut = vhdr_gmm_pq1000;
		gamut = gamut_709_to_2020;
		luma = luma_709;
		tm_scale = 15;
		break;
	case HISTB_MV310_VHDR_SDR_TO_HLG:
		degmm_lut = vhdr_degmm_24;
		tm_lut = vhdr_tm_sdr2hlg;
		sm_lut = vhdr_sm_linear;
		gmm_lut = vhdr_gmm_hlg;
		gamut = gamut_709_to_2020;
		luma = luma_709;
		tm_scale = 12;
		break;
	case HISTB_MV310_VHDR_HDR10_TO_HLG:
		degmm_lut = vhdr_degmm_pq;
		tm_lut = vhdr_tm_hdr2hlg;
		sm_lut = vhdr_sm_linear;
		gmm_lut = vhdr_gmm_hlg;
		gamut = gamut_identity;
		luma = luma_2020;
		tm_scale = 8;
		break;
	case HISTB_MV310_VHDR_HLG_TO_HDR10:
		degmm_lut = vhdr_degmm_hlg;
		tm_lut = vhdr_tm_hlg2hdr;
		sm_lut = vhdr_sm_linear;
		gmm_lut = vhdr_gmm_pq1250;
		gamut = gamut_identity;
		luma = luma_2020;
		tm_scale = 15;
		break;
	default:
		histb_mv310_vhdr_disable(base);
		return;
	}

	/* Pack VHDR_D (TMAP 64x16 + SMAP 32x10) and VHDR_S (DeGmm 64x21 + Gmm 64x12). */
	p = (u8 *)coef_cpu + MV310_VHDR_D_OFF;
	p = mv310_pack_lut128(p, tm_lut, 64, 16, 8);
	mv310_pack_lut128(p, sm_lut, 32, 10, 8);

	p = (u8 *)coef_cpu + MV310_VHDR_S_OFF;
	p = mv310_pack_lut128(p, degmm_lut, 64, 21, 6);
	mv310_pack_lut128(p, gmm_lut, 64, 12, 10);
	dma_wmb();

	/* CRITICAL: ungate VHDR clock BEFORE writing 0xb200..0xb748. */
	writel(BIT(2) | BIT(1) | BIT(0), base + MV310_VHDR_CTRL);
	readl(base + MV310_VHDR_CTRL);

	/* DeGamma */
	writel(pack4_byte(0, 1, 2, 3), base + MV310_VHDR_DEGAMMA_STEP1);
	writel(pack4_byte(4, 5, 4, 0), base + MV310_VHDR_DEGAMMA_STEP2);
	for (i = 0; i < 4; i++)
		writel((degmm_pos[i * 2] & 0x3ff) |
		       ((degmm_pos[i * 2 + 1] & 0x3ff) << 16),
		       base + MV310_VHDR_DEGAMMA_POS1 + i * 4);
	writel(pack4_byte(0, 0, 4, 14), base + MV310_VHDR_DEGAMMA_NUM1);
	writel(pack4_byte(48, 57, 63, 63), base + MV310_VHDR_DEGAMMA_NUM2);
	writel(BIT(0), base + MV310_VHDR_DEGAMMA_CTRL);

	/* Gamut 3x3 (S1.14, scale = 14 & 7 = 6) */
	for (i = 0; i < 9; i++)
		writel(gamut[i] & 0xffff, base + MV310_VHDR_GAMUT_COEF00 + i * 4);
	writel(14 & 7, base + MV310_VHDR_GAMUT_SCALE);
	for (i = 0; i < 6; i++)
		writel(0, base + MV310_VHDR_GAMUT_IDC0 + i * 4);
	writel(0, base + MV310_VHDR_GAMUT_CLIP_MIN);
	writel(2097151, base + MV310_VHDR_GAMUT_CLIP_MAX);
	writel(BIT(0), base + MV310_VHDR_GAMUT_CTRL);

	/* ToneMap + Saturation Map */
	writel(pack4_byte(5, 7, 9, 10), base + MV310_VHDR_TONEMAP_STEP1);
	writel(pack4_byte(11, 13, 15, 17), base + MV310_VHDR_TONEMAP_STEP2);
	for (i = 0; i < 8; i++)
		writel(tmap_pos[i], base + MV310_VHDR_TONEMAP_POS1 + i * 4);
	writel(pack4_byte(4, 11, 13, 17), base + MV310_VHDR_TONEMAP_NUM1);
	writel(pack4_byte(22, 36, 52, 63), base + MV310_VHDR_TONEMAP_NUM2);

	writel(pack4_byte(1, 3, 5, 6), base + MV310_VHDR_TONEMAP_SM_STEP1);
	writel(pack4_byte(7, 9, 11, 13), base + MV310_VHDR_TONEMAP_SM_STEP2);
	for (i = 0; i < 8; i++)
		writel(smap_pos[i], base + MV310_VHDR_TONEMAP_SM_POS1 + i * 4);
	writel(pack4_byte(2, 5, 7, 9), base + MV310_VHDR_TONEMAP_SM_NUM1);
	writel(pack4_byte(11, 18, 25, 31), base + MV310_VHDR_TONEMAP_SM_NUM2);

	for (i = 0; i < 3; i++)
		writel(luma[i], base + MV310_VHDR_TONEMAP_LUMA_COEF0 + i * 4);
	writel(12 & 7, base + MV310_VHDR_TONEMAP_LUMA_SCALE);
	writel(tm_scale & 0xf, base + MV310_VHDR_TONEMAP_COEF_SCALE);
	writel(0, base + MV310_VHDR_TONEMAP_CLIP_MIN);
	writel(2097151, base + MV310_VHDR_TONEMAP_CLIP_MAX);
	for (i = 0; i < 3; i++)
		writel(out_dc & 0x1fff, base + MV310_VHDR_TONEMAP_OUT_DC0 + i * 4);
	writel(mix_alpha & 0xff, base + MV310_VHDR_TONEMAP_ALPHA);
	writel(BIT(0), base + MV310_VHDR_TONEMAP_CTRL);

	/* Gamma (same 8-segment grid as ToneMap) */
	writel(pack4_byte(5, 7, 9, 10), base + MV310_VHDR_GAMMA_STEP1);
	writel(pack4_byte(11, 13, 15, 17), base + MV310_VHDR_GAMMA_STEP2);
	for (i = 0; i < 8; i++)
		writel(tmap_pos[i], base + MV310_VHDR_GAMMA_POS1 + i * 4);
	writel(pack4_byte(4, 11, 13, 17), base + MV310_VHDR_GAMMA_NUM1);
	writel(pack4_byte(22, 36, 52, 63), base + MV310_VHDR_GAMMA_NUM2);
	writel(BIT(0), base + MV310_VHDR_GAMMA_CTRL);

	/* Dither: en=1 (BIT5), round=1 (BIT3), domain_mode=1 (BIT2) */
	writel(0xffff0000U, base + MV310_VHDR_DITHER_THR);
	for (i = 0; i < 4; i++) {
		writel(MV310_DITHER_SEED0, base + MV310_VHDR_DITHER_SED_Y0 + i * 4);
		writel(MV310_DITHER_SEED1, base + MV310_VHDR_DITHER_SED_Y0 + (i + 4) * 4);
	}
	writel(BIT(5) | BIT(3) | BIT(2), base + MV310_VHDR_DITHER_CTRL);

	/* R2Y identity RF2RF (Q13 = 8192, scale2p = 13 & 7 = 5, output stays RGB 10-bit) */
	for (i = 0; i < 9; i++)
		writel(i % 4 == 0 ? 8192 : 0, base + MV310_VHDR_RGB2YUV_COEF0 + i * 4);
	writel(13 & 7, base + MV310_VHDR_RGB2YUV_SCALE2P);
	for (i = 0; i < 6; i++)
		writel(0, base + MV310_VHDR_RGB2YUV_IDC0 + i * 4);
	writel(0, base + MV310_VHDR_RGB2YUV_MIN);
	writel(0x3ff | (0x3ff << 10), base + MV310_VHDR_RGB2YUV_MAX);
	writel(BIT(0), base + MV310_VHDR_RGB2YUV_CTRL);

	/* Upload DMA LUTs on CHN09 (VHDR_D) and CHN10 (VHDR_S) */
	writel(lower_32_bits(coef_dma + MV310_VHDR_D_OFF),
	       base + MV310_PARA_ADDR_VHDR_D);
	writel(lower_32_bits(coef_dma + MV310_VHDR_S_OFF),
	       base + MV310_PARA_ADDR_VHDR_S);
	writel(BIT(9) | BIT(10), base + MV310_PARA_UP_VHD);
}

void histb_mv310_ghdr_disable(void __iomem *base)
{
	/* Enable clock gate before clearing sub-blocks, then disable GHDR. */
	writel(BIT(2), base + MV310_GHDR_CTRL);
	readl(base + MV310_GHDR_CTRL);
	writel(0, base + MV310_GHDR_GAMUT_CTRL);
	writel(0, base + MV310_GHDR_TONEMAP_CTRL);
	writel(0, base + MV310_GHDR_GAMMA_CTRL);
	writel(0, base + MV310_GHDR_DITHER_CTRL);
	writel(0, base + MV310_GHDR_RGB2YUV_CTRL);
	writel(0, base + MV310_GHDR_CTRL);
}

void histb_mv310_ghdr_program(void __iomem *base, void *coef_cpu,
			      dma_addr_t coef_dma,
			      enum histb_mv310_ghdr_mode mode)
{
	static const u32 tmap_pos[4] = { 8192, 16384, 24576, 65535 };
	static const u32 gmm_pos[8] = {
		4, 32, 64, 192, 512, 4096, 20480, 65535,
	};
	static const u16 luma_2020[3] = { 1076, 2777, 243 };
	const u32 *tm_lut, *gmm_lut;
	u32 tm_scale;
	unsigned int i;

	if (mode == HISTB_MV310_GHDR_OFF || !coef_cpu) {
		histb_mv310_ghdr_disable(base);
		return;
	}

	if (mode == HISTB_MV310_GHDR_SDR_TO_HDR10) {
		tm_lut = ghdr_tm_sdr2hdr1500;
		gmm_lut = ghdr_gmm_pq1500;
		tm_scale = 15;
	} else {
		tm_lut = vhdr_sm_linear; /* 32 x 256 -> unity at scale 8 */
		gmm_lut = vhdr_gmm_hlg;
		tm_scale = 8;
	}

	mv310_pack_lut128((u8 *)coef_cpu + MV310_GHDR_TMP_OFF, tm_lut, 32, 16, 8);
	mv310_pack_lut128((u8 *)coef_cpu + MV310_GHDR_GMM_OFF, gmm_lut, 64, 12, 10);
	dma_wmb();

	/* CRITICAL: ungate GHDR clock BEFORE writing 0xd100..0xd548. */
	writel(BIT(2) | BIT(1) | BIT(0), base + MV310_GHDR_CTRL);
	readl(base + MV310_GHDR_CTRL);

	/* Gamut 709 -> 2020 (S1.14, scale = 14 & 7 = 6) */
	for (i = 0; i < 9; i++)
		writel(gamut_709_to_2020[i] & 0xffff,
		       base + MV310_GHDR_GAMUT_COEF00 + i * 4);
	writel(14 & 7, base + MV310_GHDR_GAMUT_SCALE);
	writel(0, base + MV310_GHDR_GAMUT_CLIP_MIN);
	writel(65535, base + MV310_GHDR_GAMUT_CLIP_MAX);
	writel(BIT(0), base + MV310_GHDR_GAMUT_CTRL);

	/* ToneMap */
	writel(pack4_byte(9, 10, 12, 13), base + MV310_GHDR_TONEMAP_STEP);
	for (i = 0; i < 4; i++)
		writel(tmap_pos[i], base + MV310_GHDR_TONEMAP_POS1 + i * 4);
	writel(pack4_byte(16, 8, 2, 5), base + MV310_GHDR_TONEMAP_NUM);
	for (i = 0; i < 3; i++)
		writel(luma_2020[i], base + MV310_GHDR_TONEMAP_LUMA_COEF0 + i * 4);
	writel(12, base + MV310_GHDR_TONEMAP_LUMA_SCALE);
	writel(tm_scale & 0xf, base + MV310_GHDR_TONEMAP_COEF_SCALE);
	writel(0, base + MV310_GHDR_TONEMAP_CLIP_MIN);
	writel(65535, base + MV310_GHDR_TONEMAP_CLIP_MAX);
	writel(BIT(0), base + MV310_GHDR_TONEMAP_CTRL);

	/* Gamma */
	writel(pack4_byte(0, 2, 4, 5), base + MV310_GHDR_GAMMA_STEP1);
	writel(pack4_byte(6, 8, 10, 12), base + MV310_GHDR_GAMMA_STEP2);
	for (i = 0; i < 4; i++)
		writel((gmm_pos[i * 2] & 0xffff) |
		       ((gmm_pos[i * 2 + 1] & 0xffff) << 16),
		       base + MV310_GHDR_GAMMA_POS1 + i * 4);
	writel(pack4_byte(4, 11, 13, 17), base + MV310_GHDR_GAMMA_NUM1);
	writel(pack4_byte(22, 36, 52, 63), base + MV310_GHDR_GAMMA_NUM2);
	writel(BIT(0), base + MV310_GHDR_GAMMA_CTRL);

	/* Dither: en=1 (BIT5), mode=1 (BIT4), round=1 (BIT3) */
	writel(0xffff0000U, base + MV310_GHDR_DITHER_THR);
	for (i = 0; i < 4; i++) {
		writel(MV310_DITHER_SEED0, base + MV310_GHDR_DITHER_SED_Y0 + i * 4);
		writel(MV310_DITHER_SEED1, base + MV310_GHDR_DITHER_SED_Y0 + (i + 4) * 4);
	}
	writel(BIT(5) | BIT(4) | BIT(3), base + MV310_GHDR_DITHER_CTRL);

	/*
	 * R2Y identity RF2RF: coef is 15-bit signed (max +16383), so use
	 * Q13 unity (8192, scale2p = 13 & 7 = 5) just like VHDR RF2RF;
	 * 16384 would sign-extend to -16384 and clip output to black.
	 */
	for (i = 0; i < 9; i++)
		writel(i % 4 == 0 ? 8192 : 0, base + MV310_GHDR_RGB2YUV_COEF0 + i * 4);
	writel(13 & 7, base + MV310_GHDR_RGB2YUV_SCALE2P);
	for (i = 0; i < 6; i++)
		writel(0, base + MV310_GHDR_RGB2YUV_IDC0 + i * 4);
	writel(0, base + MV310_GHDR_RGB2YUV_MIN);
	writel(0x3ff, base + MV310_GHDR_RGB2YUV_MAX);
	writel(BIT(0), base + MV310_GHDR_RGB2YUV_CTRL);

	/* Upload DMA LUTs on CHN14 (GHDR_TMP) and CHN15 (GHDR_GMM) */
	writel(lower_32_bits(coef_dma + MV310_GHDR_TMP_OFF),
	       base + MV310_PARA_ADDR_GHDR_TMP);
	writel(lower_32_bits(coef_dma + MV310_GHDR_GMM_OFF),
	       base + MV310_PARA_ADDR_GHDR_GMM);
	writel(BIT(14) | BIT(15), base + MV310_PARA_UP_VHD);
}
