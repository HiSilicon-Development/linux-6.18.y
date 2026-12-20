// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) FCIE5 eMMC Host Controller Driver
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <soc/mstar/miu.h>

/* FCIE5 registers (16-bit registers at 32-bit RIU stride, base 0x1f222600) */
#define FCIE_MIE_EVENT			0x000
#define  BIT_DMA_END			BIT(0)
#define  BIT_SD_CMD_END			BIT(1)
#define  BIT_ERR_STS			BIT(2)
#define  BIT_SD_DATA_END		BIT(3)
#define  BIT_BUSY_END_INT		BIT(4)
#define  BIT_ALL_CARD_INT_EVENTS	(BIT_DMA_END | BIT_SD_CMD_END | \
					 BIT_ERR_STS | BIT_BUSY_END_INT)

#define FCIE_MIE_INT_EN			0x004
#define FCIE_MMA_PRI_REG		0x008
#define  BIT_MIU_SEL_MASK		GENMASK(3, 2)
#define  BIT_MIU_SEL_MIU0		(0 << 2)
#define  BIT_MIU_SEL_MIU1		(1 << 2)

#define FCIE_MIU_DMA_ADDR_15_0		0x00c
#define FCIE_MIU_DMA_ADDR_31_16		0x010
#define FCIE_MIU_DMA_LEN_15_0		0x014
#define FCIE_MIU_DMA_LEN_31_16		0x018

#define FCIE_MIE_FUNC_CTL		0x01c
#define  BIT_EMMC_ACTIVE		BIT(1)
#define  BIT_EMMC_EN			BIT(12)

#define FCIE_JOB_BL_CNT			0x020
#define FCIE_BLK_SIZE			0x024
#define FCIE_CMD_RSP_SIZE		0x028
#define  CMD_SIZE_SHIFT			8
#define  RSP_SIZE_MASK			GENMASK(5, 0)

#define FCIE_SD_MODE			0x02c
#define  BIT_SD_CLK_EN			BIT(0)
#define  BIT_SD_DATA_WIDTH_1		(0 << 1)
#define  BIT_SD_DATA_WIDTH_4		(1 << 1)
#define  BIT_SD_DATA_WIDTH_8		(2 << 1)
#define  BIT_SD_DATA_WIDTH_MASK		GENMASK(2, 1)
#define  BIT_SD_CS_EN			BIT(4)

#define FCIE_SD_CTRL			0x030
#define  BIT_SD_RSPR2_EN		BIT(0)
#define  BIT_SD_RSP_EN			BIT(1)
#define  BIT_SD_CMD_EN			BIT(2)
#define  BIT_SD_DTRX_EN			BIT(3)
#define  BIT_SD_DAT_DIR_W		BIT(4)
#define  BIT_ADMA_EN			BIT(5)
#define  BIT_JOB_START			BIT(6)
#define  BIT_CHK_CMD			BIT(7)
#define  BIT_BUSY_DET_ON		BIT(8)
#define  BIT_ERR_DET_ON			BIT(9)

#define FCIE_SD_STATUS			0x034
#define  BIT_DAT_RD_CERR		BIT(0)
#define  BIT_DAT_WR_CERR		BIT(1)
#define  BIT_DAT_WR_TOUT		BIT(2)
#define  BIT_SD_NORSP			BIT(3)
#define  BIT_SD_CMDRSP_CERR		BIT(4)
#define  BIT_DAT_RD_TOUT		BIT(5)
#define  BIT_SD_R_CRCERR		(BIT_DAT_RD_CERR | BIT_DAT_RD_TOUT)
#define  BIT_SD_W_FAIL			(BIT_DAT_WR_CERR | BIT_DAT_WR_TOUT)
#define  BIT_SD_CARD_D0			BIT(8)

#define FCIE_DDR_MODE			0x03c
#define  BIT_DDR_MODE_CLEAR_MASK	0x0a7f
#define  BIT_BYPASS_MODE_EN		0xe400
#define  BIT_8BIT_SDR_MACRO_EN		0x0080
#define  BIT_8BIT_DDR_MACRO_EN		0x0180
#define  BIT_32BIT_HS200_MACRO_EN	0x1000
#define  BIT_32BIT_HS400_MACRO_EN	0x1100

#define FCIE_RD_SBIT_TIMER		0x05c
#define FCIE_WR_SBIT_TIMER		0x060
#define FCIE_CMDFIFO_BASE		0x080
#define FCIE_RST			0x0fc
#define  BIT_FCIE_SOFT_RST_N		BIT(0)
#define  BIT_RST_STS_MASK		GENMASK(3, 1)

/* MSO9385 MIU physical-to-bus address offsets */
#define MSTAR_MIU0_BUS_BASE		0x20000000ULL
#define MSTAR_MIU1_BUS_BASE		0xc0000000ULL

#define MSTAR_FCIE_BOUNCE_SIZE		(64 * 1024)
#define MSTAR_FCIE_ADMA_MAX_SEGS	32
#define MSTAR_FCIE_ADMA_MAX_BLKS	8191
#define MSTAR_FCIE_TIMEOUT_MS		2000

enum mstar_fcie_pad_mode {
	FCIE_PAD_BYPASS = 1,
	FCIE_PAD_8BIT_SDR = 2,
	FCIE_PAD_8BIT_DDR = 3,
	FCIE_PAD_32BIT_HS200 = 5,
};

struct mstar_fcie_adma_desc {
	u8 flags;	/* BIT(0)=END, BITS[2:1]=MIU_SEL */
	u8 rsvd;
	__le16 job_cnt;
	__le32 miu_addr;
	__le32 dma_len;
	__le32 rsvd2;
} __packed;

struct mstar_fcie_pll_entry {
	u32 freq_khz;
	u16 syn_lo;
	u16 syn_hi;
	u8 post_div;
	bool low_20m;
};

static const struct mstar_fcie_pll_entry fcie_pll_table[] = {
	{  20000, 0x3333, 0x002b, 7, true  },
	{  40000, 0x3333, 0x002b, 4, false },
	{  48000, 0x0000, 0x0048, 2, false },
	{  52000, 0x7627, 0x0042, 2, false },
	{  80000, 0x3333, 0x002b, 2, false },
	{ 100000, 0x1eb8, 0x0045, 1, false },
	{ 120000, 0x9999, 0x0039, 1, false },
	{ 140000, 0x5f15, 0x0031, 1, false },
	{ 160000, 0x3333, 0x002b, 1, false },
	{ 200000, 0x03d8, 0x0024, 1, false },
};

struct mstar_fcie_host {
	struct mmc_host *mmc;
	struct device *dev;
	void __iomem *base;
	void __iomem *clkgen;
	void __iomem *clkgen_syn;
	void __iomem *emmc_pll;
	void __iomem *chiptop;
	int irq;

	struct completion done;
	spinlock_t lock;
	u16 mie_event;
	u16 sd_mode;
	enum mstar_fcie_pad_mode pad_mode;
	unsigned char bus_width;
	bool tuning;

	void *bounce_buf;
	dma_addr_t bounce_dma;

	struct mstar_fcie_adma_desc *adma_desc;
	dma_addr_t adma_dma;
};

static inline u16 fcie_read(struct mstar_fcie_host *host, u32 reg)
{
	return readw(host->base + reg);
}

static inline void fcie_write(struct mstar_fcie_host *host, u32 reg, u16 val)
{
	writew(val, host->base + reg);
}

static void fcie_clear_events(struct mstar_fcie_host *host)
{
	u16 ev = fcie_read(host, FCIE_MIE_EVENT);

	if (ev)
		fcie_write(host, FCIE_MIE_EVENT, ev);
	fcie_write(host, FCIE_SD_STATUS, 0x007f);
}

static void fcie_platform_init(struct mstar_fcie_host *host)
{
	u16 val;

	if (!host->emmc_pll)
		return;
	val = readw(host->emmc_pll + 0x068);
	if (!(val & BIT(0))) {
		writew(val | BIT(0), host->emmc_pll + 0x068);
		writew(val | BIT(0) | BIT(2), host->emmc_pll + 0x068);
		val = readw(host->emmc_pll + 0x114);
		writew((val & ~0x0fff) | 0x000f, host->emmc_pll + 0x114);
	}
}

static void fcie_set_skew4(struct mstar_fcie_host *host, u8 skew)
{
	if (!host->emmc_pll)
		return;
	writew(readw(host->emmc_pll + 0x00c) & 0x0fff, host->emmc_pll + 0x00c);
	if (skew > 8) {
		skew -= 9;
		writew(readw(host->emmc_pll + 0x008) | BIT(14), host->emmc_pll + 0x008);
		writew(readw(host->emmc_pll + 0x1b0) | BIT(7), host->emmc_pll + 0x1b0);
	} else {
		writew(readw(host->emmc_pll + 0x008) & ~BIT(14), host->emmc_pll + 0x008);
		writew(readw(host->emmc_pll + 0x1b0) & ~BIT(7), host->emmc_pll + 0x1b0);
	}
	writew(readw(host->emmc_pll + 0x00c) | ((skew & 0xf) << 12),
	       host->emmc_pll + 0x00c);
}

static void fcie_pads_switch(struct mstar_fcie_host *host,
			     enum mstar_fcie_pad_mode mode)
{
	bool width8 = (host->bus_width == MMC_BUS_WIDTH_8);
	u16 val;

	host->pad_mode = mode;

	/* Route eMMC pads to FCIE5 in CHIPTOP */
	if (host->chiptop) {
		val = readw(host->chiptop + 0x020);
		val = (val & ~0x03f0) | 0x0001;
		writew(val, host->chiptop + 0x020);

		val = readw(host->chiptop + 0x140);
		writew(val & ~0x8000, host->chiptop + 0x140);
	}

	val = fcie_read(host, FCIE_DDR_MODE) & BIT_DDR_MODE_CLEAR_MASK;
	switch (mode) {
	case FCIE_PAD_8BIT_SDR:
		val |= BIT_8BIT_SDR_MACRO_EN;
		break;
	case FCIE_PAD_8BIT_DDR:
		val |= BIT_8BIT_DDR_MACRO_EN;
		break;
	case FCIE_PAD_32BIT_HS200:
		val |= BIT_32BIT_HS200_MACRO_EN;
		break;
	default:
		val |= BIT_BYPASS_MODE_EN;
		break;
	}
	fcie_write(host, FCIE_DDR_MODE, val);

	if (!host->emmc_pll)
		return;

	/* Common EMMC_PLL clears */
	writew(readw(host->emmc_pll + 0x080) & ~0x0600, host->emmc_pll + 0x080);
	writew(readw(host->emmc_pll + 0x068) & ~0x0430, host->emmc_pll + 0x068);
	writew(readw(host->emmc_pll + 0x070) & ~0x0300, host->emmc_pll + 0x070);
	writew(readw(host->emmc_pll + 0x18c) & ~0x0001, host->emmc_pll + 0x18c);
	writew(readw(host->emmc_pll + 0x1a0) & ~0x0003, host->emmc_pll + 0x1a0);
	writew(readw(host->emmc_pll + 0x1a4) & ~0x00f8, host->emmc_pll + 0x1a4);
	writew(readw(host->emmc_pll + 0x1a8) & ~0x0003, host->emmc_pll + 0x1a8);
	writew(0x0000, host->emmc_pll + 0x1ac);
	writew(readw(host->emmc_pll + 0x1b4) & ~0x0001, host->emmc_pll + 0x1b4);
	writew(readw(host->emmc_pll + 0x1c0) & ~0x0d00, host->emmc_pll + 0x1c0);
	writew(0xffff, host->emmc_pll + 0x1c4);
	writew(0xffff, host->emmc_pll + 0x1cc);
	writew(readw(host->emmc_pll + 0x1fc) & ~0x010e, host->emmc_pll + 0x1fc);

	switch (mode) {
	case FCIE_PAD_BYPASS:
		writew(readw(host->emmc_pll + 0x068) | 0x0400, host->emmc_pll + 0x068);
		break;
	case FCIE_PAD_8BIT_SDR:
		writew(readw(host->emmc_pll + 0x070) | 0x0200, host->emmc_pll + 0x070);
		writew(readw(host->emmc_pll + 0x1a0) | 0x0001, host->emmc_pll + 0x1a0);
		break;
	case FCIE_PAD_8BIT_DDR:
		writew(readw(host->emmc_pll + 0x070) | 0x0200, host->emmc_pll + 0x070);
		writew(readw(host->emmc_pll + 0x1a0) | 0x0001, host->emmc_pll + 0x1a0);
		writew(readw(host->emmc_pll + 0x1a8) | (width8 ? 2 : 1),
		       host->emmc_pll + 0x1a8);
		writew(width8 ? 0x0113 : 0x0213, host->emmc_pll + 0x1ac);
		writew(readw(host->emmc_pll + 0x1b4) | 0x0001, host->emmc_pll + 0x1b4);
		break;
	case FCIE_PAD_32BIT_HS200:
		writew(readw(host->emmc_pll + 0x00c) & 0xf000, host->emmc_pll + 0x00c);
		writew(readw(host->emmc_pll + 0x068) | 0x0430, host->emmc_pll + 0x068);
		writew(readw(host->emmc_pll + 0x070) | 0x0100, host->emmc_pll + 0x070);
		writew(readw(host->emmc_pll + 0x080) | 0x0600, host->emmc_pll + 0x080);
		writew(readw(host->emmc_pll + 0x1a0) | 0x0001, host->emmc_pll + 0x1a0);
		writew((readw(host->emmc_pll + 0x1a4) & ~0x00f8) | 0x0040,
		       host->emmc_pll + 0x1a4);
		writew(readw(host->emmc_pll + 0x1a8) | (width8 ? 2 : 1),
		       host->emmc_pll + 0x1a8);
		writew(width8 ? 0x0213 : 0x0413, host->emmc_pll + 0x1ac);
		writew(readw(host->emmc_pll + 0x1c0) | 0x0100, host->emmc_pll + 0x1c0);
		writew(readw(host->emmc_pll + 0x1c0) | 0x0c00, host->emmc_pll + 0x1c0);
		writew(0xf800, host->emmc_pll + 0x1c4);
		writew(0xfd00, host->emmc_pll + 0x1cc);
		break;
	}

	writew((readw(host->emmc_pll + 0x1bc) & ~0x0003) | 0x0003,
	       host->emmc_pll + 0x1bc);
}

static void fcie_pll_set_freq(struct mstar_fcie_host *host, u32 target_khz)
{
	const struct mstar_fcie_pll_entry *e = &fcie_pll_table[0];
	unsigned int i;
	u16 val;

	for (i = 0; i < ARRAY_SIZE(fcie_pll_table); i++) {
		if (fcie_pll_table[i].freq_khz <= target_khz)
			e = &fcie_pll_table[i];
	}

	writew(readw(host->emmc_pll + 0x018) | BIT(0), host->emmc_pll + 0x018);
	writew(readw(host->emmc_pll + 0x018) & ~BIT(0), host->emmc_pll + 0x018);
	writew(e->syn_lo, host->emmc_pll + 0x060);
	writew(e->syn_hi, host->emmc_pll + 0x064);
	writew(0x0006, host->emmc_pll + 0x010);
	val = (readw(host->emmc_pll + 0x014) & ~0x7) | e->post_div;
	writew(val, host->emmc_pll + 0x014);
	val = readw(host->emmc_pll + 0x01c);
	if (e->low_20m)
		val |= BIT(10);
	else
		val &= ~BIT(10);
	writew(val, host->emmc_pll + 0x01c);
	udelay(100);
}

static int fcie_reset_ip(struct mstar_fcie_host *host)
{
	u16 val;
	int ret;

	fcie_write(host, FCIE_SD_CTRL, 0);
	fcie_write(host, FCIE_MIE_INT_EN, 0);
	fcie_write(host, FCIE_MIE_FUNC_CTL, BIT_EMMC_EN | BIT_EMMC_ACTIVE);

	/* Assert active-low reset */
	val = fcie_read(host, FCIE_RST) & ~BIT_FCIE_SOFT_RST_N;
	fcie_write(host, FCIE_RST, val);

	ret = readw_poll_timeout_atomic(host->base + FCIE_RST, val,
					(val & BIT_RST_STS_MASK) == BIT_RST_STS_MASK,
					1, 5000);
	if (ret) {
		dev_err(host->dev, "FCIE reset assert timeout (0x%04x)\n", val);
		return ret;
	}

	/* De-assert active-low reset */
	val = fcie_read(host, FCIE_RST) | BIT_FCIE_SOFT_RST_N;
	fcie_write(host, FCIE_RST, val);

	ret = readw_poll_timeout_atomic(host->base + FCIE_RST, val,
					(val & BIT_RST_STS_MASK) == 0,
					1, 5000);
	if (ret) {
		dev_err(host->dev, "FCIE reset release timeout (0x%04x)\n", val);
		return ret;
	}

	fcie_write(host, FCIE_MIE_FUNC_CTL, BIT_EMMC_EN | BIT_EMMC_ACTIVE);
	fcie_write(host, FCIE_CMD_RSP_SIZE, (5 << CMD_SIZE_SHIFT));
	fcie_write(host, FCIE_BLK_SIZE, 512);
	fcie_write(host, FCIE_RD_SBIT_TIMER,
		   host->pad_mode == FCIE_PAD_BYPASS ? 0x805c : 0x817e);
	fcie_write(host, FCIE_WR_SBIT_TIMER,
		   host->pad_mode == FCIE_PAD_BYPASS ? 0x805c : 0x817e);
	if (host->pad_mode == FCIE_PAD_BYPASS)
		fcie_pads_switch(host, FCIE_PAD_BYPASS);
	else
		fcie_write(host, FCIE_DDR_MODE,
			   (fcie_read(host, FCIE_DDR_MODE) & BIT_DDR_MODE_CLEAR_MASK) |
			   (host->pad_mode == FCIE_PAD_32BIT_HS200 ? BIT_32BIT_HS200_MACRO_EN :
			    host->pad_mode == FCIE_PAD_8BIT_DDR ? BIT_8BIT_DDR_MACRO_EN :
			    BIT_8BIT_SDR_MACRO_EN));
	fcie_write(host, FCIE_SD_MODE, host->sd_mode);
	fcie_clear_events(host);

	return 0;
}

static int fcie_wait_d0_high(struct mstar_fcie_host *host, unsigned int timeout_us)
{
	u16 sts;

	return readw_poll_timeout(host->base + FCIE_SD_STATUS, sts,
				  (sts & BIT_SD_CARD_D0), 10, timeout_us);
}

static int fcie_translate_dma_addr(struct mstar_fcie_host *host,
				   dma_addr_t dma_addr, u32 *miu_out)
{
	u16 pri = fcie_read(host, FCIE_MMA_PRI_REG) & ~BIT_MIU_SEL_MASK;
	u64 miu_addr;

	if (dma_addr >= MSTAR_MIU1_BUS_BASE) {
		pri |= BIT_MIU_SEL_MIU1;
		miu_addr = dma_addr - MSTAR_MIU1_BUS_BASE;
	} else if (dma_addr >= MSTAR_MIU0_BUS_BASE) {
		pri |= BIT_MIU_SEL_MIU0;
		miu_addr = dma_addr - MSTAR_MIU0_BUS_BASE;
	} else {
		dev_err(host->dev, "DMA address %pad below MIU0 base\n", &dma_addr);
		return -ERANGE;
	}

	if (miu_addr > U32_MAX)
		return -ERANGE;

	fcie_write(host, FCIE_MMA_PRI_REG, pri);
	*miu_out = (u32)miu_addr;
	return 0;
}

static irqreturn_t mstar_fcie_irq(int irq, void *dev_id)
{
	struct mstar_fcie_host *host = dev_id;
	unsigned long flags;
	u16 ev, en, active;

	spin_lock_irqsave(&host->lock, flags);
	ev = fcie_read(host, FCIE_MIE_EVENT);
	en = fcie_read(host, FCIE_MIE_INT_EN);
	active = ev & en;
	if (!active) {
		spin_unlock_irqrestore(&host->lock, flags);
		return IRQ_NONE;
	}

	host->mie_event |= active;
	fcie_write(host, FCIE_MIE_EVENT, active);
	fcie_write(host, FCIE_MIE_INT_EN, 0);
	spin_unlock_irqrestore(&host->lock, flags);
	complete(&host->done);

	return IRQ_HANDLED;
}

static int fcie_wait_event(struct mstar_fcie_host *host, u16 wait_mask,
			   unsigned int timeout_ms)
{
	unsigned long flags, left;

	timeout_ms = max(timeout_ms, MSTAR_FCIE_TIMEOUT_MS);
	left = wait_for_completion_timeout(&host->done,
					   msecs_to_jiffies(timeout_ms));
	if (!left) {
		u16 ev;

		spin_lock_irqsave(&host->lock, flags);
		ev = fcie_read(host, FCIE_MIE_EVENT);
		fcie_write(host, FCIE_MIE_INT_EN, 0);
		if (ev & wait_mask) {
			host->mie_event |= ev & wait_mask;
			fcie_write(host, FCIE_MIE_EVENT, ev & wait_mask);
			spin_unlock_irqrestore(&host->lock, flags);
			return 0;
		}
		spin_unlock_irqrestore(&host->lock, flags);
		if (!host->tuning)
			dev_err(host->dev, "event timeout wait=0x%04x ev=0x%04x sts=0x%04x\n",
				wait_mask, ev, fcie_read(host, FCIE_SD_STATUS));
		fcie_reset_ip(host);
		return -ETIMEDOUT;
	}

	return 0;
}

static void fcie_read_response(struct mstar_fcie_host *host, struct mmc_command *cmd)
{
	u8 buf[16];
	int i;

	if (!(cmd->flags & MMC_RSP_PRESENT))
		return;

	for (i = 0; i < 8; i++) {
		u16 w = fcie_read(host, FCIE_CMDFIFO_BASE + i * 4);

		buf[i * 2] = w & 0xff;
		buf[i * 2 + 1] = (w >> 8) & 0xff;
	}

	if (cmd->flags & MMC_RSP_136) {
		/* R2 response: 128-bit CID/CSD payload starts at byte 1 */
		cmd->resp[0] = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
		cmd->resp[1] = (buf[5] << 24) | (buf[6] << 16) | (buf[7] << 8) | buf[8];
		cmd->resp[2] = (buf[9] << 24) | (buf[10] << 16) | (buf[11] << 8) | buf[12];
		cmd->resp[3] = (buf[13] << 24) | (buf[14] << 16) | (buf[15] << 8);
	} else {
		cmd->resp[0] = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
	}
}

static void fcie_set_clock(struct mstar_fcie_host *host, unsigned int clock,
			   enum mstar_fcie_pad_mode mode)
{
	bool use_pll = (mode != FCIE_PAD_BYPASS) && host->emmc_pll && host->clkgen_syn;
	u16 reg;

	/* Disable card clock while switching divider */
	host->sd_mode &= ~BIT_SD_CLK_EN;
	fcie_write(host, FCIE_SD_MODE, host->sd_mode);

	if (!clock)
		return;

	if (host->clkgen) {
		reg = readw(host->clkgen);
		reg &= ~BIT(6);
		writew(reg, host->clkgen);
		(void)readw(host->clkgen);
		udelay(7);
		reg &= ~0x003f;

		if (use_pll) {
			u32 pll_khz = (mode == FCIE_PAD_32BIT_HS200) ?
				      (clock / 1000) : (clock / 1000) * 4;
			u16 syn = readw(host->clkgen_syn);

			if ((syn & 0xf) != 0x4)
				writew((syn & ~0xf) | 0x4, host->clkgen_syn);
			pll_khz = clamp_t(u32, pll_khz, 20000, 200000);
			fcie_pll_set_freq(host, pll_khz);
			host->mmc->actual_clock = (mode == FCIE_PAD_32BIT_HS200) ?
				(pll_khz * 1000) : (pll_khz * 250);
			reg |= 0x002c; /* EMMC_PLL_1X (0x0b << 2) */
		} else {
			u16 sel;

			if (clock <= 400000) {
				sel = 0x0d << 2;
				host->mmc->actual_clock = 300000;
			} else if (clock <= 12000000) {
				sel = 0x00 << 2;
				host->mmc->actual_clock = 12000000;
			} else if (clock <= 20000000) {
				sel = 0x01 << 2;
				host->mmc->actual_clock = 20000000;
			} else if (clock <= 26000000) {
				sel = 0x0e << 2;
				host->mmc->actual_clock = 24000000;
			} else if (clock <= 32000000) {
				sel = 0x02 << 2;
				host->mmc->actual_clock = 32000000;
			} else if (clock <= 40000000) {
				sel = 0x04 << 2;
				host->mmc->actual_clock = 40000000;
			} else {
				sel = 0x0f << 2;
				host->mmc->actual_clock = 48000000;
			}
			reg |= sel;
		}

		writew(reg, host->clkgen);
		reg |= BIT(6);
		writew(reg, host->clkgen);
	}

	fcie_write(host, FCIE_RD_SBIT_TIMER, use_pll ? 0x817e : 0x805c);
	fcie_write(host, FCIE_WR_SBIT_TIMER, use_pll ? 0x817e : 0x805c);
	host->sd_mode |= BIT_SD_CLK_EN;
	fcie_write(host, FCIE_SD_MODE, host->sd_mode);
}

static void mstar_fcie_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);
	enum mstar_fcie_pad_mode mode = FCIE_PAD_BYPASS;

	host->bus_width = ios->bus_width;
	host->sd_mode &= ~BIT_SD_DATA_WIDTH_MASK;
	switch (ios->bus_width) {
	case MMC_BUS_WIDTH_8:
		host->sd_mode |= BIT_SD_DATA_WIDTH_8;
		break;
	case MMC_BUS_WIDTH_4:
		host->sd_mode |= BIT_SD_DATA_WIDTH_4;
		break;
	default:
		host->sd_mode |= BIT_SD_DATA_WIDTH_1;
		break;
	}

	if (host->emmc_pll && host->clkgen_syn) {
		switch (ios->timing) {
		case MMC_TIMING_MMC_HS200:
			mode = FCIE_PAD_32BIT_HS200;
			break;
		case MMC_TIMING_MMC_DDR52:
			mode = FCIE_PAD_8BIT_DDR;
			break;
		default:
			mode = FCIE_PAD_BYPASS;
			break;
		}
	}

	if (mode != host->pad_mode)
		fcie_pads_switch(host, mode);
	fcie_write(host, FCIE_SD_MODE, host->sd_mode);
	fcie_set_clock(host, ios->clock, mode);
}

static int mstar_fcie_execute_tuning(struct mmc_host *mmc, u32 opcode)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);
	bool pass[18] = { false };
	int best_start = -1, best_len = 0;
	int cur_start = -1, cur_len = 0;
	int i, chosen;

	if (!host->emmc_pll || host->pad_mode != FCIE_PAD_32BIT_HS200)
		return 0;

	host->tuning = true;
	for (i = 0; i < 18; i++) {
		fcie_set_skew4(host, i);
		pass[i] = (mmc_send_tuning(mmc, opcode, NULL) == 0);
	}
	host->tuning = false;

	/* Find longest contiguous passing window across wrap-around 0..17 */
	for (i = 0; i < 36; i++) {
		if (pass[i % 18]) {
			if (cur_start < 0)
				cur_start = i;
			cur_len++;
			if (cur_len > 18)
				cur_len = 18;
			if (cur_len > best_len) {
				best_len = cur_len;
				best_start = cur_start;
			}
		} else {
			cur_start = -1;
			cur_len = 0;
		}
	}

	if (best_len == 0) {
		dev_err(host->dev, "HS200 skew4 tuning found no passing window\n");
		return -EIO;
	}

	chosen = (best_start + best_len / 2) % 18;
	fcie_set_skew4(host, chosen);
	dev_info(host->dev, "HS200 tuned skew4=%d (window=%d/18)\n",
		 chosen, best_len);
	return 0;
}

static int fcie_setup_adma(struct mstar_fcie_host *host, struct mmc_data *data,
			   int *sg_mapped)
{
	enum dma_data_direction dir = (data->flags & MMC_DATA_WRITE) ?
				      DMA_TO_DEVICE : DMA_FROM_DEVICE;
	struct scatterlist *sg;
	int i, nents;

	if (!host->adma_desc || data->blksz != 512 ||
	    data->sg_len > MSTAR_FCIE_ADMA_MAX_SEGS)
		return 0;

	nents = dma_map_sg(host->dev, data->sg, data->sg_len, dir);
	if (!nents)
		return -ENOMEM;

	for_each_sg(data->sg, sg, nents, i) {
		dma_addr_t addr = sg_dma_address(sg);
		unsigned int len = sg_dma_len(sg);
		u8 miu_sel;
		u64 miu_addr;

		if ((addr & 15) || (len & 511) || len == 0 ||
		    (len / data->blksz) > 0xffff) {
			dma_unmap_sg(host->dev, data->sg, data->sg_len, dir);
			return 0;
		}
		if (addr >= MSTAR_MIU1_BUS_BASE) {
			miu_sel = 1;
			miu_addr = addr - MSTAR_MIU1_BUS_BASE;
		} else if (addr >= MSTAR_MIU0_BUS_BASE) {
			miu_sel = 0;
			miu_addr = addr - MSTAR_MIU0_BUS_BASE;
		} else {
			dma_unmap_sg(host->dev, data->sg, data->sg_len, dir);
			return 0;
		}
		if (miu_addr > U32_MAX) {
			dma_unmap_sg(host->dev, data->sg, data->sg_len, dir);
			return 0;
		}
		host->adma_desc[i].flags = (miu_sel << 1) |
					   (i == nents - 1 ? BIT(0) : 0);
		host->adma_desc[i].rsvd = 0;
		host->adma_desc[i].job_cnt = cpu_to_le16(len / data->blksz);
		host->adma_desc[i].miu_addr = cpu_to_le32((u32)miu_addr);
		host->adma_desc[i].dma_len = cpu_to_le32(len);
		host->adma_desc[i].rsvd2 = 0;
	}

	dma_wmb();
	mstar_flush_miu_pipe();
	*sg_mapped = nents;
	return 1;
}

static int fcie_exec_cmd(struct mstar_fcie_host *host, struct mmc_command *cmd,
			 struct mmc_data *data)
{
	u16 sd_ctrl = BIT_SD_CMD_EN;
	u16 int_mask = BIT_SD_CMD_END;
	u16 rsp_len = 0;
	u16 sts;
	u32 total_bytes = 0;
	u32 miu_addr = 0;
	unsigned int timeout_ms = MSTAR_FCIE_TIMEOUT_MS;
	unsigned int busy_us = 1000000;
	bool use_adma = false;
	int sg_mapped = 0;
	int ret;

	if (cmd->busy_timeout)
		busy_us = max(busy_us, cmd->busy_timeout * 1000U);

	if (data) {
		total_bytes = data->blksz * data->blocks;
		if (!total_bytes) {
			data->error = -EINVAL;
			cmd->error = -EINVAL;
			return -EINVAL;
		}
		if (data->timeout_ns)
			timeout_ms = max_t(unsigned int, timeout_ms,
					   DIV_ROUND_UP(data->timeout_ns, NSEC_PER_MSEC));
		ret = fcie_setup_adma(host, data, &sg_mapped);
		if (ret < 0) {
			data->error = ret;
			cmd->error = ret;
			return ret;
		}
		use_adma = (ret > 0);
		if (!use_adma && total_bytes > MSTAR_FCIE_BOUNCE_SIZE) {
			data->error = -EINVAL;
			cmd->error = -EINVAL;
			return -EINVAL;
		}
	}

	if (cmd->opcode != MMC_STOP_TRANSMISSION) {
		ret = fcie_wait_d0_high(host, 500000);
		if (ret) {
			cmd->error = -ETIMEDOUT;
			goto unmap;
		}
	}

	if (cmd->flags & MMC_RSP_PRESENT) {
		sd_ctrl |= BIT_SD_RSP_EN;
		if (cmd->flags & MMC_RSP_136) {
			sd_ctrl |= BIT_SD_RSPR2_EN;
			rsp_len = 16;
		} else {
			rsp_len = 5;
		}
	}

	/* Load 40-bit command packet into CMDFIFO (little-endian 16-bit words) */
	fcie_write(host, FCIE_CMD_RSP_SIZE, (5 << CMD_SIZE_SHIFT) | rsp_len);
	fcie_write(host, FCIE_SD_MODE, host->sd_mode | BIT_SD_CLK_EN);
	fcie_write(host, FCIE_CMDFIFO_BASE + 0,
		   (0x40 | (cmd->opcode & 0x3f)) | (((cmd->arg >> 24) & 0xff) << 8));
	fcie_write(host, FCIE_CMDFIFO_BASE + 4,
		   ((cmd->arg >> 16) & 0xff) | (((cmd->arg >> 8) & 0xff) << 8));
	fcie_write(host, FCIE_CMDFIFO_BASE + 8, cmd->arg & 0xff);

	if (data) {
		if (use_adma) {
			if (!(data->flags & MMC_DATA_WRITE)) {
				sd_ctrl |= BIT_SD_DTRX_EN | BIT_ADMA_EN | BIT_ERR_DET_ON;
				int_mask = BIT_DMA_END | BIT_ERR_STS;
			}
			ret = fcie_translate_dma_addr(host, host->adma_dma, &miu_addr);
			if (ret) {
				data->error = ret;
				cmd->error = ret;
				goto unmap;
			}
			fcie_write(host, FCIE_JOB_BL_CNT, 1);
			fcie_write(host, FCIE_BLK_SIZE, data->blksz);
			fcie_write(host, FCIE_MIU_DMA_ADDR_15_0, miu_addr & 0xffff);
			fcie_write(host, FCIE_MIU_DMA_ADDR_31_16, (miu_addr >> 16) & 0xffff);
			fcie_write(host, FCIE_MIU_DMA_LEN_15_0, sizeof(*host->adma_desc));
			fcie_write(host, FCIE_MIU_DMA_LEN_31_16, 0);
		} else {
			if (data->flags & MMC_DATA_WRITE) {
				sg_copy_to_buffer(data->sg, data->sg_len,
						  host->bounce_buf, total_bytes);
				dma_wmb();
				(void)READ_ONCE(*(volatile u32 *)(host->bounce_buf +
								  ((total_bytes - 1) & ~3U)));
				mstar_flush_miu_pipe();
			} else {
				sd_ctrl |= BIT_SD_DTRX_EN | BIT_ERR_DET_ON;
				int_mask = BIT_DMA_END | BIT_ERR_STS;
			}

			ret = fcie_translate_dma_addr(host, host->bounce_dma, &miu_addr);
			if (ret) {
				data->error = ret;
				cmd->error = ret;
				goto unmap;
			}
			fcie_write(host, FCIE_JOB_BL_CNT, data->blocks);
			fcie_write(host, FCIE_BLK_SIZE, data->blksz);
			fcie_write(host, FCIE_MIU_DMA_ADDR_15_0, miu_addr & 0xffff);
			fcie_write(host, FCIE_MIU_DMA_ADDR_31_16, (miu_addr >> 16) & 0xffff);
			fcie_write(host, FCIE_MIU_DMA_LEN_15_0, total_bytes & 0xffff);
			fcie_write(host, FCIE_MIU_DMA_LEN_31_16, (total_bytes >> 16) & 0xffff);
		}
	}

	reinit_completion(&host->done);
	host->mie_event = 0;
	fcie_clear_events(host);
	fcie_write(host, FCIE_MIE_INT_EN, int_mask);
	fcie_write(host, FCIE_SD_CTRL, sd_ctrl);
	fcie_write(host, FCIE_SD_CTRL, sd_ctrl | BIT_JOB_START);

	ret = fcie_wait_event(host, int_mask, timeout_ms);
	if (ret) {
		cmd->error = ret;
		if (data)
			data->error = ret;
		goto unmap;
	}

	sts = fcie_read(host, FCIE_SD_STATUS);
	if ((cmd->flags & MMC_RSP_PRESENT) && (sts & BIT_SD_NORSP)) {
		cmd->error = -ETIMEDOUT;
		goto unmap;
	}
	if ((cmd->flags & MMC_RSP_CRC) && (sts & BIT_SD_CMDRSP_CERR)) {
		cmd->error = -EILSEQ;
		goto unmap;
	}

	fcie_read_response(host, cmd);

	if (data && (data->flags & MMC_DATA_WRITE)) {
		u16 wctrl = BIT_SD_DTRX_EN | BIT_SD_DAT_DIR_W | BIT_ERR_DET_ON |
			    (use_adma ? BIT_ADMA_EN : 0);

		ret = fcie_wait_d0_high(host, 500000);
		if (ret) {
			data->error = -ETIMEDOUT;
			goto unmap;
		}

		reinit_completion(&host->done);
		host->mie_event = 0;
		fcie_clear_events(host);
		fcie_write(host, FCIE_MIE_INT_EN, BIT_DMA_END | BIT_ERR_STS);
		fcie_write(host, FCIE_SD_CTRL, wctrl);
		fcie_write(host, FCIE_SD_CTRL, wctrl | BIT_JOB_START);

		ret = fcie_wait_event(host, BIT_DMA_END | BIT_ERR_STS, timeout_ms);
		if (ret) {
			data->error = ret;
			goto unmap;
		}

		sts = fcie_read(host, FCIE_SD_STATUS);
	}

	if (data) {
		if (sts & (BIT_DAT_RD_TOUT | BIT_DAT_WR_TOUT)) {
			data->error = -ETIMEDOUT;
			goto unmap;
		}
		if (sts & (BIT_DAT_RD_CERR | BIT_DAT_WR_CERR)) {
			data->error = -EILSEQ;
			goto unmap;
		}

		if (data->flags & MMC_DATA_READ) {
			dma_rmb();
			if (!use_adma)
				sg_copy_from_buffer(data->sg, data->sg_len,
						    host->bounce_buf, total_bytes);
		} else {
			ret = fcie_wait_d0_high(host, busy_us);
			if (ret) {
				data->error = ret;
				goto unmap;
			}
		}
		data->bytes_xfered = total_bytes;
	}

	if (cmd->flags & MMC_RSP_BUSY) {
		ret = fcie_wait_d0_high(host, busy_us);
		if (ret)
			cmd->error = ret;
	}

unmap:
	if (sg_mapped)
		dma_unmap_sg(host->dev, data->sg, data->sg_len,
			     (data->flags & MMC_DATA_WRITE) ?
			     DMA_TO_DEVICE : DMA_FROM_DEVICE);
	return cmd->error ?: (data ? data->error : 0);
}

static void mstar_fcie_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);
	int ret;

	if (mrq->sbc) {
		if (fcie_exec_cmd(host, mrq->sbc, NULL))
			goto out;
	}

	ret = fcie_exec_cmd(host, mrq->cmd, mrq->data);

	if (mrq->stop && ret != -ETIMEDOUT)
		fcie_exec_cmd(host, mrq->stop, NULL);

out:
	mmc_request_done(mmc, mrq);
}

static int mstar_fcie_card_busy(struct mmc_host *mmc)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);

	return !(fcie_read(host, FCIE_SD_STATUS) & BIT_SD_CARD_D0);
}

static const struct mmc_host_ops mstar_fcie_ops = {
	.request = mstar_fcie_request,
	.set_ios = mstar_fcie_set_ios,
	.card_busy = mstar_fcie_card_busy,
	.execute_tuning = mstar_fcie_execute_tuning,
};

static int mstar_fcie_probe(struct platform_device *pdev)
{
	struct mstar_fcie_host *host;
	struct mmc_host *mmc;
	struct resource *res;
	int ret;

	mmc = devm_mmc_alloc_host(&pdev->dev, sizeof(*host));
	if (!mmc)
		return -ENOMEM;

	host = mmc_priv(mmc);
	host->mmc = mmc;
	host->dev = &pdev->dev;
	spin_lock_init(&host->lock);
	init_completion(&host->done);

	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return PTR_ERR(host->base);

	/* Optional CLKGEN0 FCIE clock register (0x1f201790) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		host->clkgen = devm_ioremap(&pdev->dev, res->start,
					    resource_size(res));
		if (!host->clkgen)
			return -ENOMEM;
	}

	/* Optional EMMC_PLL block (0x1f247e00) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (res) {
		host->emmc_pll = devm_ioremap(&pdev->dev, res->start,
					      resource_size(res));
		if (!host->emmc_pll)
			return -ENOMEM;
	}

	/* Optional CHIPTOP block (0x1f203c00) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		host->chiptop = devm_ioremap(&pdev->dev, res->start,
					     resource_size(res));
		if (!host->chiptop)
			return -ENOMEM;
	}

	/* Optional CLKGEN0 FCIE syn clock register (0x1f2014f0) for EMMC_PLL */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	if (res) {
		host->clkgen_syn = devm_ioremap(&pdev->dev, res->start,
						resource_size(res));
		if (!host->clkgen_syn)
			return -ENOMEM;
	}

	host->irq = platform_get_irq(pdev, 0);
	if (host->irq < 0)
		return host->irq;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	host->bounce_buf = dmam_alloc_coherent(&pdev->dev,
					       MSTAR_FCIE_BOUNCE_SIZE,
					       &host->bounce_dma, GFP_KERNEL);
	if (!host->bounce_buf)
		return -ENOMEM;

	host->adma_desc = dmam_alloc_coherent(&pdev->dev,
					      sizeof(*host->adma_desc) *
					      MSTAR_FCIE_ADMA_MAX_SEGS,
					      &host->adma_dma, GFP_KERNEL);
	if (!host->adma_desc)
		return -ENOMEM;

	host->pad_mode = FCIE_PAD_BYPASS;
	fcie_platform_init(host);
	ret = fcie_reset_ip(host);
	if (ret)
		return ret;

	ret = devm_request_irq(&pdev->dev, host->irq, mstar_fcie_irq, 0,
			       dev_name(&pdev->dev), host);
	if (ret)
		return ret;

	mmc->ops = &mstar_fcie_ops;
	mmc->f_min = 300000;
	mmc->f_max = (host->emmc_pll && host->clkgen_syn) ? 200000000 : 48000000;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34 | MMC_VDD_165_195;
	mmc->caps = MMC_CAP_4_BIT_DATA | MMC_CAP_8_BIT_DATA |
		    MMC_CAP_MMC_HIGHSPEED | MMC_CAP_NONREMOVABLE;
	mmc->caps2 = MMC_CAP2_NO_SD | MMC_CAP2_NO_SDIO;
	if (host->emmc_pll && host->clkgen_syn) {
		mmc->caps |= MMC_CAP_1_8V_DDR;
		mmc->caps2 |= MMC_CAP2_HS200_1_8V_SDR;
	}
	mmc->max_segs = MSTAR_FCIE_ADMA_MAX_SEGS;
	mmc->max_blk_size = 512;
	mmc->max_blk_count = MSTAR_FCIE_ADMA_MAX_BLKS;
	mmc->max_req_size = MSTAR_FCIE_ADMA_MAX_BLKS * 512;
	mmc->max_seg_size = MSTAR_FCIE_ADMA_MAX_BLKS * 512;

	ret = mmc_of_parse(mmc);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, host);

	ret = mmc_add_host(mmc);
	if (ret)
		return ret;

	dev_info(&pdev->dev, "MStar FCIE5 eMMC host initialized (irq %d)\n",
		 host->irq);
	return 0;
}

static void mstar_fcie_remove(struct platform_device *pdev)
{
	struct mstar_fcie_host *host = platform_get_drvdata(pdev);

	mmc_remove_host(host->mmc);
}

static const struct of_device_id mstar_fcie_of_match[] = {
	{ .compatible = "mstar,mso9385-fcie" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mstar_fcie_of_match);

static struct platform_driver mstar_fcie_driver = {
	.driver = {
		.name = "mstar-fcie",
		.of_match_table = mstar_fcie_of_match,
	},
	.probe = mstar_fcie_probe,
	.remove = mstar_fcie_remove,
};
module_platform_driver(mstar_fcie_driver);

MODULE_DESCRIPTION("MStar MSO9385 FCIE5 eMMC host driver");
MODULE_LICENSE("GPL");
