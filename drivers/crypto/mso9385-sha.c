// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) unified CRYPTO_DMA accelerator driver.
 *
 * Drives the non-secure command FIFO at 0x1f341600 for both symmetric
 * block/stream ciphers (AES-128/192/256 ECB/CBC/CTR, DES ECB/CBC, 2-key TDES
 * ECB/CBC with 3-key fallback) via MIU0 DRAM DMA and cryptographic hashes
 * (SHA-1, SHA-256, MD5) via DRAM DMA for multi-block transfers and inline FIFO
 * for single blocks. Linux's HMAC template automatically builds hmac(sha1),
 * hmac(sha256), and hmac(md5) on top of the registered shash algorithms.
 *
 * Note on MIU0 memory protection: MBoot enables MIU0 write protection over
 * general Linux RAM and does not whitelist CRYPTO_DMA (client ID 0x13).
 * Cipher DMA therefore requires a reserved memory-region in the unprotected
 * MIU0 DMA gap (e.g. vdec_dma); hash DMA only reads DRAM and works either way.
 */

#include <crypto/aes.h>
#include <crypto/internal/des.h>
#include <crypto/internal/hash.h>
#include <crypto/internal/skcipher.h>
#include <crypto/md5.h>
#include <crypto/scatterwalk.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <linux/align.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/refcount.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/swab.h>
#include <linux/unaligned.h>
#include <soc/mstar/miu.h>

/* Core CRYPTO_DMA register offsets (0x1f341600, size 0x108) */
#define MSO9385_CONTROL		0x008
#define MSO9385_EXCEPTION	0x014
#define MSO9385_HASH_REPORT	0x02c
#define MSO9385_HASH_DATA	0x034
#define MSO9385_DMA_REPORT	0x054
#define MSO9385_CLOCK		0x0bc
#define MSO9385_FIFO_FREE	0x100
#define MSO9385_FIFO_DATA	0x104

/* CLKGEN0 offsets relative to 0x1f201528 */
#define MSO9385_CLKGEN_CA	0x000	/* 0x1f201528 */
#define MSO9385_CLKGEN_CRYPTO	0x004	/* 0x1f20152c */

#define MSO9385_RESET		BIT(0)
#define MSO9385_RESET_EXC	BIT(19)
#define MSO9385_REPORT_VALID	BIT(31)
#define MSO9385_CLOCK_MASK	0x0f010000U
#define MSO9385_CLOCK_VALUE	0x04010000U
#define MSO9385_FIFO_WORDS	128U
#define MSO9385_INLINE_TIMEOUT	1000U		/* 1 ms for single inline block */
#define MSO9385_DMA_TIMEOUT	50000U		/* 50 ms for 16 KiB DMA chunk */

/* Pre-allocated coherent DMA bounce buffer (16 KiB src + 16 KiB dst) */
#define MSO9385_DMA_CHUNK_SIZE	SZ_16K
#define MSO9385_DMA_TOTAL_SIZE	(MSO9385_DMA_CHUNK_SIZE * 2)

/* DMA CMD_CTRL0 bitfields */
#define MSO9385_DMA_DIV		BIT(6)
#define MSO9385_DMA_DK		BIT(7)
#define MSO9385_DMA_SUB_SHIFT	15
#define MSO9385_DMA_MAIN_SHIFT	19
#define MSO9385_DMA_CMD_SHIFT	27
#define MSO9385_DMA_KSIZE_SHIFT	30

#define MSO9385_MAIN_AES	1U
#define MSO9385_MAIN_DES	2U
#define MSO9385_MAIN_TDES	3U

#define MSO9385_SUB_ECB		0U
#define MSO9385_SUB_CBC		1U
#define MSO9385_SUB_CTR		2U

#define MSO9385_CMD_ENCRYPT	2U
#define MSO9385_CMD_DECRYPT	3U

#define MSO9385_KSIZE_128	0U
#define MSO9385_KSIZE_256	1U
#define MSO9385_KSIZE_192	2U

/* DMA CMD_CTRL1 fixed flags: CAVid=0x0f, bit22=1, Dst=DRAM(0), Src=DRAM(1) */
#define MSO9385_DMA_CTRL1_BASE	((1U << 25) | (1U << 22) | (0x0fU << 16))

/* HASH CMD_CTRL0 bitfields */
#define MSO9385_HASH_IWC	BIT(7)
#define MSO9385_HASH_HOS	BIT(9)
#define MSO9385_HASH_SRC_DRAM	(0U << 20)
#define MSO9385_HASH_SRC_INLINE	(3U << 20)
#define MSO9385_HASH_IV_DEFAULT	(0U << 23)
#define MSO9385_HASH_IV_INLINE	(1U << 23)
#define MSO9385_HASH_ALGO_SHIFT	25
#define MSO9385_HASH_CMD_TYPE	(6U << 27)
#define MSO9385_HASH_CAVID	(0x0fU << 16)

#define MSO9385_HASH_ALGO_SHA1		0U
#define MSO9385_HASH_ALGO_SHA256	1U
#define MSO9385_HASH_ALGO_MD5		2U

#define MSO9385_HASH_BLOCK_SIZE		64U
#define MSO9385_HASH_MAX_WORDS		SHA256_STATE_WORDS

#define MSO9385_CRYPTO_PRIORITY		350

struct mso9385_crypto;

struct mso9385_shash_entry {
	struct mso9385_crypto *cdev;
	u8 hw_algo;
	u8 state_words;
	bool le_len;
	bool registered;
	bool destroyed;
	struct shash_alg alg;
};

struct mso9385_skcipher_entry {
	struct mso9385_crypto *cdev;
	u8 main_algo;
	u8 sub_algo;
	bool has_iv;
	bool is_ctr;
	bool is_des3;
	bool registered;
	bool destroyed;
	struct skcipher_alg alg;
};

struct mso9385_hash_state {
	/* Raw HASH_DATA register words (HOS=1); LE bytes form canonical digest */
	u32 state[MSO9385_HASH_MAX_WORDS];
	u64 count;
};

struct mso9385_skcipher_ctx {
	u8 key[AES_MAX_KEY_SIZE];
	unsigned int keylen;
	bool use_fallback;
	struct crypto_sync_skcipher *fallback;
};

enum {
	MSO9385_SHASH_SHA1 = 0,
	MSO9385_SHASH_SHA256,
	MSO9385_SHASH_MD5,
	MSO9385_SHASH_COUNT,
};

enum {
	MSO9385_SKCIPHER_AES_ECB = 0,
	MSO9385_SKCIPHER_AES_CBC,
	MSO9385_SKCIPHER_AES_CTR,
	MSO9385_SKCIPHER_DES_ECB,
	MSO9385_SKCIPHER_DES_CBC,
	MSO9385_SKCIPHER_TDES_ECB,
	MSO9385_SKCIPHER_TDES_CBC,
	MSO9385_SKCIPHER_COUNT,
};

struct mso9385_crypto {
	struct device *dev;
	void __iomem *base;
	void __iomem *clkgen;
	void __iomem *miu_en;
	void *dma_buf;
	dma_addr_t dma_addr;
	spinlock_t lock;
	refcount_t refs;
	u32 saved_clock;
	u16 hash_cmd_id;
	u16 dma_cmd_id;
	bool online;
	bool faulted;
	bool dma_ready;
	bool cipher_dma_ready;
	struct mso9385_shash_entry shashes[MSO9385_SHASH_COUNT];
	struct mso9385_skcipher_entry skciphers[MSO9385_SKCIPHER_COUNT];
};

static void mso9385_crypto_put(struct mso9385_crypto *cdev)
{
	if (refcount_dec_and_test(&cdev->refs))
		kfree(cdev);
}

static void mso9385_shash_destroy(struct crypto_alg *alg)
{
	struct shash_alg *shash = container_of(alg, struct shash_alg, base);
	struct mso9385_shash_entry *entry =
		container_of(shash, struct mso9385_shash_entry, alg);

	WRITE_ONCE(entry->destroyed, true);
	mso9385_crypto_put(entry->cdev);
}

static void mso9385_skcipher_destroy(struct crypto_alg *alg)
{
	struct skcipher_alg *sk = container_of(alg, struct skcipher_alg, base);
	struct mso9385_skcipher_entry *entry =
		container_of(sk, struct mso9385_skcipher_entry, alg);

	WRITE_ONCE(entry->destroyed, true);
	mso9385_crypto_put(entry->cdev);
}

static void mso9385_crypto_clocks_init(struct mso9385_crypto *cdev)
{
	u32 v;

	if (cdev->clkgen) {
		v = readl(cdev->clkgen + MSO9385_CLKGEN_CRYPTO);
		if ((v & 0x1dU) != 0x10U) {
			writel(v | 0x01U, cdev->clkgen + MSO9385_CLKGEN_CRYPTO);
			writel((v & ~0x1cU) | 0x01U,
			       cdev->clkgen + MSO9385_CLKGEN_CRYPTO);
			writel((v & ~0x1cU) | 0x11U,
			       cdev->clkgen + MSO9385_CLKGEN_CRYPTO);
			writel((v & ~0x1dU) | 0x10U,
			       cdev->clkgen + MSO9385_CLKGEN_CRYPTO);
		}
	}

	v = readl(cdev->base + MSO9385_CLOCK);
	cdev->saved_clock = v & MSO9385_CLOCK_MASK;
	if (cdev->saved_clock != MSO9385_CLOCK_VALUE) {
		u32 base_clk = v & 0xf0ffffffU;

		writel(base_clk | 0x04000000U, cdev->base + MSO9385_CLOCK);
		writel(base_clk | MSO9385_CLOCK_VALUE, cdev->base + MSO9385_CLOCK);
	}

	if (cdev->clkgen) {
		v = readl(cdev->clkgen + MSO9385_CLKGEN_CA);
		if ((v & 0x3dU) != 0x30U) {
			writel(v | 0x01U, cdev->clkgen + MSO9385_CLKGEN_CA);
			writel((v & ~0x3cU) | 0x01U,
			       cdev->clkgen + MSO9385_CLKGEN_CA);
			writel((v & ~0x3cU) | 0x31U,
			       cdev->clkgen + MSO9385_CLKGEN_CA);
			writel((v & ~0x3dU) | 0x30U,
			       cdev->clkgen + MSO9385_CLKGEN_CA);
		}
	}
}

static void mso9385_crypto_clock_restore(struct mso9385_crypto *cdev)
{
	u32 v = readl(cdev->base + MSO9385_CLOCK);

	v &= ~MSO9385_CLOCK_MASK;
	v |= cdev->saved_clock;
	writel(v, cdev->base + MSO9385_CLOCK);
}

static void mso9385_crypto_enable_miu(struct mso9385_crypto *cdev)
{
	if (cdev->miu_en)
		writel(readl(cdev->miu_en) | 0x0fU, cdev->miu_en);
}

static int mso9385_crypto_reset_locked(struct mso9385_crypto *cdev)
{
	u32 ctrl, free, exc;
	int ret;

	ctrl = readl(cdev->base + MSO9385_CONTROL);
	writel(ctrl | MSO9385_RESET_EXC, cdev->base + MSO9385_CONTROL);
	writel(ctrl & ~MSO9385_RESET_EXC, cdev->base + MSO9385_CONTROL);

	ctrl = readl(cdev->base + MSO9385_CONTROL);
	writel(ctrl | MSO9385_RESET, cdev->base + MSO9385_CONTROL);
	udelay(5);
	writel(ctrl & ~MSO9385_RESET, cdev->base + MSO9385_CONTROL);

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_FIFO_FREE, free,
					free == MSO9385_FIFO_WORDS,
					1, MSO9385_INLINE_TIMEOUT);
	exc = readl(cdev->base + MSO9385_EXCEPTION);
	if (ret || exc) {
		cdev->faulted = true;
		return ret ? ret : -EIO;
	}

	cdev->faulted = false;
	return 0;
}

static u16 mso9385_next_cmd_id(u16 *counter, u32 cur_report)
{
	u16 cur = (u16)cur_report;
	u16 id = *counter;

	do {
		id = (id == 0xffffU) ? 1U : (id + 1U);
	} while (id == cur || id == 0U);

	*counter = id;
	return id;
}

/* =========================================================================
 * Hash engine (SHA-1, SHA-256, MD5) — inline FIFO + DRAM DMA fast path
 * ========================================================================= */

static int mso9385_hash_exec_locked(struct mso9385_crypto *cdev,
				    const struct mso9385_shash_entry *entry,
				    struct mso9385_hash_state *state,
				    const u8 *inline_data,
				    dma_addr_t dma_addr,
				    unsigned int len)
{
	bool use_dma = (inline_data == NULL);
	bool chain = (state->count != 0);
	unsigned int words;
	u32 ctrl0, free, report;
	u16 id;
	int i, ret;

	if (!cdev->online)
		return -ENODEV;
	if (cdev->faulted || readl(cdev->base + MSO9385_EXCEPTION))
		return -EIO;

	/*
	 * Hash cmd_len equals the exact total number of words written to FIFO:
	 * 4 base words + 1 IWC + (1 msg_addr if DRAM) + (8 IV if chain) +
	 * (16 msg words if inline).
	 */
	words = 4U + 1U + (use_dma ? 1U : 16U) + (chain ? 8U : 0U);

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_FIFO_FREE, free,
					free == MSO9385_FIFO_WORDS,
					1, MSO9385_INLINE_TIMEOUT);
	if (ret)
		return -EBUSY;

	mso9385_crypto_enable_miu(cdev);
	if (use_dma) {
		dma_wmb();
		mstar_flush_miu_pipe();
	}

	id = mso9385_next_cmd_id(&cdev->hash_cmd_id,
				 readl(cdev->base + MSO9385_HASH_REPORT));

	ctrl0 = words |
		MSO9385_HASH_IWC |
		MSO9385_HASH_HOS |
		(use_dma ? MSO9385_HASH_SRC_DRAM : MSO9385_HASH_SRC_INLINE) |
		(chain ? MSO9385_HASH_IV_INLINE : MSO9385_HASH_IV_DEFAULT) |
		((u32)entry->hw_algo << MSO9385_HASH_ALGO_SHIFT) |
		MSO9385_HASH_CMD_TYPE;

	writel(ctrl0, cdev->base + MSO9385_FIFO_DATA);
	writel(MSO9385_HASH_CAVID | id, cdev->base + MSO9385_FIFO_DATA);
	writel(0, cdev->base + MSO9385_FIFO_DATA);
	writel(len, cdev->base + MSO9385_FIFO_DATA);
	if (use_dma)
		writel((u32)dma_addr, cdev->base + MSO9385_FIFO_DATA);
	writel((u32)(state->count / sizeof(u32)),
	       cdev->base + MSO9385_FIFO_DATA);

	if (chain) {
		for (i = 0; i < MSO9385_HASH_MAX_WORDS; i++) {
			u32 iv_w = (i < entry->state_words) ?
				   swab32(state->state[i]) : 0U;
			writel(iv_w, cdev->base + MSO9385_FIFO_DATA);
		}
	}

	if (!use_dma) {
		for (i = 0; i < MSO9385_HASH_BLOCK_SIZE; i += sizeof(u32))
			writel(get_unaligned_be32(inline_data + i),
			       cdev->base + MSO9385_FIFO_DATA);
	}

	writel(free - words, cdev->base + MSO9385_FIFO_FREE);

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_HASH_REPORT,
					report,
					(u16)report == id ||
					readl(cdev->base + MSO9385_EXCEPTION),
					1,
					use_dma ? MSO9385_DMA_TIMEOUT :
						  MSO9385_INLINE_TIMEOUT);
	if (ret)
		goto fault;
	if ((u16)report != id || !(report & MSO9385_REPORT_VALID) ||
	    readl(cdev->base + MSO9385_EXCEPTION)) {
		ret = -EIO;
		goto fault;
	}

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_FIFO_FREE, free,
					free == MSO9385_FIFO_WORDS,
					1, MSO9385_INLINE_TIMEOUT);
	if (ret)
		goto fault;

	for (i = 0; i < entry->state_words; i++)
		state->state[i] = readl(cdev->base + MSO9385_HASH_DATA +
					i * sizeof(u32));
	return 0;

fault:
	mso9385_crypto_reset_locked(cdev);
	return ret;
}

static int mso9385_hash_blocks(const struct mso9385_shash_entry *entry,
			       struct mso9385_hash_state *state,
			       const u8 *data, unsigned int len)
{
	struct mso9385_crypto *cdev = entry->cdev;
	unsigned long flags;
	int ret;

	while (len >= MSO9385_HASH_BLOCK_SIZE) {
		unsigned int chunk;

		if (cdev->dma_ready && len >= MSO9385_HASH_BLOCK_SIZE * 2U) {
			chunk = min(len, (unsigned int)MSO9385_DMA_CHUNK_SIZE);
			chunk = round_down(chunk, MSO9385_HASH_BLOCK_SIZE);

			spin_lock_irqsave(&cdev->lock, flags);
			if (!cdev->online) {
				spin_unlock_irqrestore(&cdev->lock, flags);
				return -ENODEV;
			}
			memcpy(cdev->dma_buf, data, chunk);
			ret = mso9385_hash_exec_locked(cdev, entry, state,
						       NULL, cdev->dma_addr,
						       chunk);
			spin_unlock_irqrestore(&cdev->lock, flags);
		} else {
			chunk = MSO9385_HASH_BLOCK_SIZE;
			spin_lock_irqsave(&cdev->lock, flags);
			ret = mso9385_hash_exec_locked(cdev, entry, state,
						       data, 0, chunk);
			spin_unlock_irqrestore(&cdev->lock, flags);
		}

		if (ret)
			return ret;

		state->count += chunk;
		data += chunk;
		len -= chunk;
	}

	return 0;
}

static struct mso9385_shash_entry *mso9385_shash_entry(struct shash_desc *desc)
{
	return container_of(crypto_shash_alg(desc->tfm),
			    struct mso9385_shash_entry, alg);
}

static int mso9385_hash_init(struct shash_desc *desc)
{
	struct mso9385_hash_state *state = shash_desc_ctx(desc);

	memset(state, 0, sizeof(*state));
	return 0;
}

static int mso9385_hash_update(struct shash_desc *desc, const u8 *data,
			       unsigned int len)
{
	struct mso9385_shash_entry *entry = mso9385_shash_entry(desc);
	struct mso9385_hash_state *state = shash_desc_ctx(desc);
	unsigned int nblocks_bytes;
	int ret;

	if (len > (U64_MAX >> 3) - state->count)
		return -EOVERFLOW;

	nblocks_bytes = round_down(len, MSO9385_HASH_BLOCK_SIZE);
	if (nblocks_bytes) {
		ret = mso9385_hash_blocks(entry, state, data, nblocks_bytes);
		if (ret)
			return ret;
	}

	/* CRYPTO_AHASH_ALG_BLOCK_ONLY retains trailing < 64 bytes in core. */
	return len - nblocks_bytes;
}

static int mso9385_hash_finup(struct shash_desc *desc, const u8 *data,
			      unsigned int len, u8 *out)
{
	struct mso9385_shash_entry *entry = mso9385_shash_entry(desc);
	struct mso9385_hash_state *state = shash_desc_ctx(desc);
	u8 block[MSO9385_HASH_BLOCK_SIZE] = {};
	u64 bits;
	int i, ret;

	if (len > (U64_MAX >> 3) - state->count)
		return -EOVERFLOW;

	bits = (state->count + len) * 8ULL;
	memcpy(block, data, len);
	block[len] = 0x80;

	if (len >= MSO9385_HASH_BLOCK_SIZE - sizeof(bits)) {
		ret = mso9385_hash_blocks(entry, state, block,
					  MSO9385_HASH_BLOCK_SIZE);
		if (ret)
			goto out;
		memset(block, 0, sizeof(block));
	}

	if (entry->le_len)
		put_unaligned_le64(bits,
				   block + MSO9385_HASH_BLOCK_SIZE - sizeof(bits));
	else
		put_unaligned_be64(bits,
				   block + MSO9385_HASH_BLOCK_SIZE - sizeof(bits));

	ret = mso9385_hash_blocks(entry, state, block, MSO9385_HASH_BLOCK_SIZE);
	if (!ret) {
		for (i = 0; i < entry->state_words; i++)
			put_unaligned_le32(state->state[i],
					   out + i * sizeof(u32));
	}

out:
	memzero_explicit(block, sizeof(block));
	return ret;
}

/* =========================================================================
 * Skcipher engine (AES ECB/CBC/CTR, DES ECB/CBC, TDES ECB/CBC)
 * ========================================================================= */

static struct mso9385_skcipher_entry *
mso9385_skcipher_entry(struct crypto_skcipher *tfm)
{
	return container_of(crypto_skcipher_alg(tfm),
			    struct mso9385_skcipher_entry, alg);
}

static void mso9385_ctr_inc(u8 *iv, u32 nblocks)
{
	u64 lo = get_unaligned_be64(iv + 8);
	u64 hi = get_unaligned_be64(iv);
	u64 new_lo = lo + nblocks;

	if (new_lo < lo)
		hi++;
	put_unaligned_be64(hi, iv);
	put_unaligned_be64(new_lo, iv + 8);
}

static int mso9385_dma_exec_locked(struct mso9385_crypto *cdev,
				   const struct mso9385_skcipher_entry *entry,
				   const struct mso9385_skcipher_ctx *ctx,
				   const u8 *iv, unsigned int ivlen,
				   unsigned int len, bool decrypt)
{
	u32 ctrl0, ctrl1, free, report, ksize = MSO9385_KSIZE_128;
	unsigned int key_words = 4U;
	unsigned int total_words, cmd_len;
	dma_addr_t src_dma = cdev->dma_addr;
	dma_addr_t dst_dma = cdev->dma_addr + MSO9385_DMA_CHUNK_SIZE;
	u16 id;
	int i, ret;

	if (!cdev->online)
		return -ENODEV;
	if (cdev->faulted || readl(cdev->base + MSO9385_EXCEPTION))
		return -EIO;

	if (entry->main_algo == MSO9385_MAIN_AES) {
		switch (ctx->keylen) {
		case AES_KEYSIZE_128:
			ksize = MSO9385_KSIZE_128;
			key_words = 4U;
			break;
		case AES_KEYSIZE_192:
			ksize = MSO9385_KSIZE_192;
			key_words = 8U;
			break;
		case AES_KEYSIZE_256:
			ksize = MSO9385_KSIZE_256;
			key_words = 8U;
			break;
		default:
			return -EINVAL;
		}
	}

	/*
	 * DMA cmd_len is total_words_written - 1 (from HAL_CIPHER_DMA_Start):
	 *   8 fixed words + (4 IV words if DIV) + (4 or 8 key words if DK).
	 */
	total_words = 8U + (entry->has_iv ? 4U : 0U) + key_words;
	cmd_len = total_words - 1U;

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_FIFO_FREE, free,
					free == MSO9385_FIFO_WORDS,
					1, MSO9385_INLINE_TIMEOUT);
	if (ret)
		return -EBUSY;

	mso9385_crypto_enable_miu(cdev);
	dma_wmb();
	mstar_flush_miu_pipe();

	id = mso9385_next_cmd_id(&cdev->dma_cmd_id,
				 readl(cdev->base + MSO9385_DMA_REPORT));

	ctrl0 = cmd_len |
		(entry->has_iv ? MSO9385_DMA_DIV : 0U) |
		MSO9385_DMA_DK |
		((u32)entry->sub_algo << MSO9385_DMA_SUB_SHIFT) |
		((u32)entry->main_algo << MSO9385_DMA_MAIN_SHIFT) |
		((decrypt ? MSO9385_CMD_DECRYPT : MSO9385_CMD_ENCRYPT)
		 << MSO9385_DMA_CMD_SHIFT) |
		(ksize << MSO9385_DMA_KSIZE_SHIFT);

	ctrl1 = MSO9385_DMA_CTRL1_BASE | id;

	/* 8 fixed header/descriptor words (out_end is inclusive) */
	writel(ctrl0, cdev->base + MSO9385_FIFO_DATA);
	writel(ctrl1, cdev->base + MSO9385_FIFO_DATA);
	writel(0, cdev->base + MSO9385_FIFO_DATA);
	writel(0, cdev->base + MSO9385_FIFO_DATA);
	writel((u32)src_dma, cdev->base + MSO9385_FIFO_DATA);
	writel(len, cdev->base + MSO9385_FIFO_DATA);
	writel((u32)dst_dma, cdev->base + MSO9385_FIFO_DATA);
	writel((u32)(dst_dma + len - 1U), cdev->base + MSO9385_FIFO_DATA);

	/* Optional 4 BE32 IV words (DES/TDES 8B IV zero-padded in words 2..3) */
	if (entry->has_iv) {
		for (i = 0; i < 4; i++) {
			u32 w = (i * 4U < ivlen) ?
				get_unaligned_be32(iv + i * 4U) : 0U;
			writel(w, cdev->base + MSO9385_FIFO_DATA);
		}
	}

	/* Inline key words (BE32); AES-192 writes 2 zero words first */
	if (entry->main_algo == MSO9385_MAIN_AES &&
	    ctx->keylen == AES_KEYSIZE_192) {
		writel(0, cdev->base + MSO9385_FIFO_DATA);
		writel(0, cdev->base + MSO9385_FIFO_DATA);
		for (i = 0; i < 6; i++)
			writel(get_unaligned_be32(ctx->key + i * 4U),
			       cdev->base + MSO9385_FIFO_DATA);
	} else {
		unsigned int kbytes = (entry->main_algo == MSO9385_MAIN_TDES) ?
				      16U : ctx->keylen;

		for (i = 0; i < (int)key_words; i++) {
			u32 w = (i * 4U < kbytes) ?
				get_unaligned_be32(ctx->key + i * 4U) : 0U;
			writel(w, cdev->base + MSO9385_FIFO_DATA);
		}
	}

	/* Doorbell: hardware expects (free - cmd_len) */
	writel(free - cmd_len, cdev->base + MSO9385_FIFO_FREE);

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_DMA_REPORT,
					report,
					(u16)report == id ||
					readl(cdev->base + MSO9385_EXCEPTION),
					1, MSO9385_DMA_TIMEOUT);
	if (ret)
		goto fault;
	if ((u16)report != id || !(report & MSO9385_REPORT_VALID) ||
	    readl(cdev->base + MSO9385_EXCEPTION)) {
		ret = -EIO;
		goto fault;
	}

	ret = readl_poll_timeout_atomic(cdev->base + MSO9385_FIFO_FREE, free,
					free == MSO9385_FIFO_WORDS,
					1, MSO9385_INLINE_TIMEOUT);
	if (ret)
		goto fault;

	dma_rmb();
	return 0;

fault:
	mso9385_crypto_reset_locked(cdev);
	return ret;
}

static int mso9385_skcipher_crypt(struct skcipher_request *req, bool decrypt)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct mso9385_skcipher_entry *entry = mso9385_skcipher_entry(tfm);
	struct mso9385_skcipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct mso9385_crypto *cdev = entry->cdev;
	unsigned int blocksize = entry->is_ctr ? AES_BLOCK_SIZE :
				 crypto_skcipher_blocksize(tfm);
	unsigned int ivsize = crypto_skcipher_ivsize(tfm);
	unsigned int remaining = req->cryptlen;
	unsigned int offset = 0;
	u8 iv[AES_BLOCK_SIZE] = {};
	u8 next_iv[AES_BLOCK_SIZE] = {};
	int ret = 0;

	if (!remaining)
		return 0;

	if (entry->is_des3 && ctx->use_fallback) {
		SYNC_SKCIPHER_REQUEST_ON_STACK(subreq, ctx->fallback);

		skcipher_request_set_sync_tfm(subreq, ctx->fallback);
		skcipher_request_set_callback(subreq, req->base.flags,
					      NULL, NULL);
		skcipher_request_set_crypt(subreq, req->src, req->dst,
					   req->cryptlen, req->iv);
		ret = decrypt ? crypto_skcipher_decrypt(subreq) :
				crypto_skcipher_encrypt(subreq);
		skcipher_request_zero(subreq);
		return ret;
	}

	if (!entry->is_ctr && !IS_ALIGNED(remaining, blocksize))
		return -EINVAL;

	if (ivsize)
		memcpy(iv, req->iv, ivsize);

	while (remaining) {
		unsigned int chunk = min(remaining,
					 (unsigned int)MSO9385_DMA_CHUNK_SIZE);
		unsigned int dma_len;
		unsigned long flags;

		if (entry->is_ctr) {
			/*
			 * Split before 32-bit counter wraparound so software
			 * handles the full 128-bit big-endian carry cleanly.
			 */
			u32 ctr32 = get_unaligned_be32(iv + 12);
			u64 to_wrap = (u64)U32_MAX - ctr32 + 1ULL;
			u32 max_blocks = min_t(u64, to_wrap,
					       MSO9385_DMA_CHUNK_SIZE /
					       AES_BLOCK_SIZE);
			unsigned int max_bytes = max_blocks * AES_BLOCK_SIZE;

			if (chunk > max_bytes)
				chunk = max_bytes;
			dma_len = ALIGN(chunk, AES_BLOCK_SIZE);
		} else {
			dma_len = chunk;
		}

		spin_lock_irqsave(&cdev->lock, flags);
		if (!cdev->online) {
			spin_unlock_irqrestore(&cdev->lock, flags);
			ret = -ENODEV;
			goto out;
		}

		scatterwalk_map_and_copy(cdev->dma_buf, req->src,
					 offset, chunk, 0);
		if (dma_len > chunk)
			memset((u8 *)cdev->dma_buf + chunk, 0, dma_len - chunk);

		if (entry->sub_algo == MSO9385_SUB_CBC && decrypt)
			memcpy(next_iv,
			       (u8 *)cdev->dma_buf + chunk - ivsize, ivsize);

		ret = mso9385_dma_exec_locked(cdev, entry, ctx, iv, ivsize,
					      dma_len,
					      entry->is_ctr ? false : decrypt);
		if (!ret) {
			u8 *dst_buf = (u8 *)cdev->dma_buf +
				      MSO9385_DMA_CHUNK_SIZE;

			if (entry->sub_algo == MSO9385_SUB_CBC && !decrypt)
				memcpy(next_iv, dst_buf + chunk - ivsize,
				       ivsize);

			scatterwalk_map_and_copy(dst_buf, req->dst,
						 offset, chunk, 1);
		}
		spin_unlock_irqrestore(&cdev->lock, flags);

		if (ret)
			goto out;

		if (entry->sub_algo == MSO9385_SUB_CBC)
			memcpy(iv, next_iv, ivsize);
		else if (entry->is_ctr)
			mso9385_ctr_inc(iv, dma_len / AES_BLOCK_SIZE);

		offset += chunk;
		remaining -= chunk;
	}

	if (ivsize)
		memcpy(req->iv, iv, ivsize);

out:
	memzero_explicit(iv, sizeof(iv));
	memzero_explicit(next_iv, sizeof(next_iv));
	return ret;
}

static int mso9385_skcipher_encrypt(struct skcipher_request *req)
{
	return mso9385_skcipher_crypt(req, false);
}

static int mso9385_skcipher_decrypt(struct skcipher_request *req)
{
	return mso9385_skcipher_crypt(req, true);
}

static int mso9385_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			      unsigned int keylen)
{
	struct mso9385_skcipher_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (keylen != AES_KEYSIZE_128 &&
	    keylen != AES_KEYSIZE_192 &&
	    keylen != AES_KEYSIZE_256)
		return -EINVAL;

	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	ctx->use_fallback = false;
	return 0;
}

static int mso9385_des_setkey(struct crypto_skcipher *tfm, const u8 *key,
			      unsigned int keylen)
{
	struct mso9385_skcipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	int err;

	if (keylen != DES_KEY_SIZE)
		return -EINVAL;

	err = verify_skcipher_des_key(tfm, key);
	if (err)
		return err;

	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	ctx->use_fallback = false;
	return 0;
}

static int mso9385_des3_setkey(struct crypto_skcipher *tfm, const u8 *key,
			       unsigned int keylen)
{
	struct mso9385_skcipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	int err;

	if (keylen != DES3_EDE_KEY_SIZE)
		return -EINVAL;

	err = verify_skcipher_des3_key(tfm, key);
	if (err)
		return err;

	crypto_sync_skcipher_clear_flags(ctx->fallback, CRYPTO_TFM_REQ_MASK);
	crypto_sync_skcipher_set_flags(ctx->fallback,
				       crypto_skcipher_get_flags(tfm) &
				       CRYPTO_TFM_REQ_MASK);
	err = crypto_sync_skcipher_setkey(ctx->fallback, key, keylen);
	if (err)
		return err;

	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	/* Direct-key HW TDES supports 2-key (K1 == K3); 3-key uses fallback */
	ctx->use_fallback = memcmp(key, key + 16, DES_KEY_SIZE) != 0;
	return 0;
}

static int mso9385_des3_init_tfm(struct crypto_skcipher *tfm)
{
	struct mso9385_skcipher_ctx *ctx = crypto_skcipher_ctx(tfm);
	const char *name = crypto_tfm_alg_name(crypto_skcipher_tfm(tfm));

	ctx->fallback = crypto_alloc_sync_skcipher(name, 0,
						   CRYPTO_ALG_NEED_FALLBACK);
	if (IS_ERR(ctx->fallback))
		return PTR_ERR(ctx->fallback);

	return 0;
}

static void mso9385_skcipher_exit_tfm(struct crypto_skcipher *tfm)
{
	struct mso9385_skcipher_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (ctx->fallback)
		crypto_free_sync_skcipher(ctx->fallback);
	memzero_explicit(ctx, sizeof(*ctx));
}

/* =========================================================================
 * Algorithm templates
 * ========================================================================= */

static const struct mso9385_shash_entry mso9385_shash_templates[MSO9385_SHASH_COUNT] = {
	[MSO9385_SHASH_SHA1] = {
		.hw_algo = MSO9385_HASH_ALGO_SHA1,
		.state_words = SHA1_DIGEST_SIZE / sizeof(u32),
		.le_len = false,
		.alg = {
			.init = mso9385_hash_init,
			.update = mso9385_hash_update,
			.finup = mso9385_hash_finup,
			.descsize = sizeof(struct mso9385_hash_state),
			.digestsize = SHA1_DIGEST_SIZE,
			.base = {
				.cra_name = "sha1",
				.cra_driver_name = "sha1-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_flags = CRYPTO_AHASH_ALG_BLOCK_ONLY,
				.cra_blocksize = SHA1_BLOCK_SIZE,
				.cra_destroy = mso9385_shash_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SHASH_SHA256] = {
		.hw_algo = MSO9385_HASH_ALGO_SHA256,
		.state_words = SHA256_STATE_WORDS,
		.le_len = false,
		.alg = {
			.init = mso9385_hash_init,
			.update = mso9385_hash_update,
			.finup = mso9385_hash_finup,
			.descsize = sizeof(struct mso9385_hash_state),
			.digestsize = SHA256_DIGEST_SIZE,
			.base = {
				.cra_name = "sha256",
				.cra_driver_name = "sha256-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_flags = CRYPTO_AHASH_ALG_BLOCK_ONLY,
				.cra_blocksize = SHA256_BLOCK_SIZE,
				.cra_destroy = mso9385_shash_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SHASH_MD5] = {
		.hw_algo = MSO9385_HASH_ALGO_MD5,
		.state_words = MD5_HASH_WORDS,
		.le_len = true,
		.alg = {
			.init = mso9385_hash_init,
			.update = mso9385_hash_update,
			.finup = mso9385_hash_finup,
			.descsize = sizeof(struct mso9385_hash_state),
			.digestsize = MD5_DIGEST_SIZE,
			.base = {
				.cra_name = "md5",
				.cra_driver_name = "md5-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_flags = CRYPTO_AHASH_ALG_BLOCK_ONLY,
				.cra_blocksize = MD5_BLOCK_SIZE,
				.cra_destroy = mso9385_shash_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
};

static const struct mso9385_skcipher_entry
mso9385_skcipher_templates[MSO9385_SKCIPHER_COUNT] = {
	[MSO9385_SKCIPHER_AES_ECB] = {
		.main_algo = MSO9385_MAIN_AES,
		.sub_algo = MSO9385_SUB_ECB,
		.alg = {
			.setkey = mso9385_aes_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.base = {
				.cra_name = "ecb(aes)",
				.cra_driver_name = "ecb-aes-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_blocksize = AES_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SKCIPHER_AES_CBC] = {
		.main_algo = MSO9385_MAIN_AES,
		.sub_algo = MSO9385_SUB_CBC,
		.has_iv = true,
		.alg = {
			.setkey = mso9385_aes_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.ivsize = AES_BLOCK_SIZE,
			.base = {
				.cra_name = "cbc(aes)",
				.cra_driver_name = "cbc-aes-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_blocksize = AES_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SKCIPHER_AES_CTR] = {
		.main_algo = MSO9385_MAIN_AES,
		.sub_algo = MSO9385_SUB_CTR,
		.has_iv = true,
		.is_ctr = true,
		.alg = {
			.setkey = mso9385_aes_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = AES_MIN_KEY_SIZE,
			.max_keysize = AES_MAX_KEY_SIZE,
			.ivsize = AES_BLOCK_SIZE,
			.chunksize = AES_BLOCK_SIZE,
			.base = {
				.cra_name = "ctr(aes)",
				.cra_driver_name = "ctr-aes-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_blocksize = 1,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SKCIPHER_DES_ECB] = {
		.main_algo = MSO9385_MAIN_DES,
		.sub_algo = MSO9385_SUB_ECB,
		.alg = {
			.setkey = mso9385_des_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = DES_KEY_SIZE,
			.max_keysize = DES_KEY_SIZE,
			.base = {
				.cra_name = "ecb(des)",
				.cra_driver_name = "ecb-des-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_blocksize = DES_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SKCIPHER_DES_CBC] = {
		.main_algo = MSO9385_MAIN_DES,
		.sub_algo = MSO9385_SUB_CBC,
		.has_iv = true,
		.alg = {
			.setkey = mso9385_des_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = DES_KEY_SIZE,
			.max_keysize = DES_KEY_SIZE,
			.ivsize = DES_BLOCK_SIZE,
			.base = {
				.cra_name = "cbc(des)",
				.cra_driver_name = "cbc-des-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_blocksize = DES_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SKCIPHER_TDES_ECB] = {
		.main_algo = MSO9385_MAIN_TDES,
		.sub_algo = MSO9385_SUB_ECB,
		.is_des3 = true,
		.alg = {
			.setkey = mso9385_des3_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.init = mso9385_des3_init_tfm,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = DES3_EDE_KEY_SIZE,
			.max_keysize = DES3_EDE_KEY_SIZE,
			.base = {
				.cra_name = "ecb(des3_ede)",
				.cra_driver_name = "ecb-des3-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_flags = CRYPTO_ALG_NEED_FALLBACK,
				.cra_blocksize = DES3_EDE_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
	[MSO9385_SKCIPHER_TDES_CBC] = {
		.main_algo = MSO9385_MAIN_TDES,
		.sub_algo = MSO9385_SUB_CBC,
		.has_iv = true,
		.is_des3 = true,
		.alg = {
			.setkey = mso9385_des3_setkey,
			.encrypt = mso9385_skcipher_encrypt,
			.decrypt = mso9385_skcipher_decrypt,
			.init = mso9385_des3_init_tfm,
			.exit = mso9385_skcipher_exit_tfm,
			.min_keysize = DES3_EDE_KEY_SIZE,
			.max_keysize = DES3_EDE_KEY_SIZE,
			.ivsize = DES3_EDE_BLOCK_SIZE,
			.base = {
				.cra_name = "cbc(des3_ede)",
				.cra_driver_name = "cbc-des3-mso9385",
				.cra_priority = MSO9385_CRYPTO_PRIORITY,
				.cra_flags = CRYPTO_ALG_NEED_FALLBACK,
				.cra_blocksize = DES3_EDE_BLOCK_SIZE,
				.cra_ctxsize = sizeof(struct mso9385_skcipher_ctx),
				.cra_destroy = mso9385_skcipher_destroy,
				.cra_module = THIS_MODULE,
			},
		},
	},
};

static void mso9385_crypto_unregister_all(struct mso9385_crypto *cdev)
{
	int i;

	for (i = 0; i < MSO9385_SKCIPHER_COUNT; i++) {
		if (cdev->skciphers[i].registered) {
			crypto_unregister_skcipher(&cdev->skciphers[i].alg);
			cdev->skciphers[i].registered = false;
		}
	}

	for (i = 0; i < MSO9385_SHASH_COUNT; i++) {
		if (cdev->shashes[i].registered) {
			crypto_unregister_shash(&cdev->shashes[i].alg);
			cdev->shashes[i].registered = false;
		}
	}
}

static void mso9385_crypto_offline(struct mso9385_crypto *cdev)
{
	unsigned long flags;

	spin_lock_irqsave(&cdev->lock, flags);
	cdev->online = false;
	mso9385_crypto_clock_restore(cdev);
	spin_unlock_irqrestore(&cdev->lock, flags);
}

static void mso9385_crypto_release_rmem(void *data)
{
	of_reserved_mem_device_release(data);
}

static int mso9385_crypto_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_crypto *cdev;
	struct resource *res;
	bool has_rmem = false;
	int i, ret;

	cdev = kzalloc(sizeof(*cdev), GFP_KERNEL);
	if (!cdev)
		return -ENOMEM;

	cdev->dev = dev;
	spin_lock_init(&cdev->lock);
	refcount_set(&cdev->refs, 1);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < MSO9385_FIFO_DATA + sizeof(u32)) {
		ret = -EINVAL;
		goto err_put;
	}
	cdev->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(cdev->base)) {
		ret = PTR_ERR(cdev->base);
		goto err_put;
	}

	/*
	 * CLKGEN0 (0x1f201528) and MIU/IMI enable (0x1f2c2600) sit inside
	 * shared RIU banks mapped by gpu-pm / gop / otp; use devm_ioremap().
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		if (resource_size(res) < MSO9385_CLKGEN_CRYPTO + sizeof(u32)) {
			ret = -EINVAL;
			goto err_put;
		}
		cdev->clkgen = devm_ioremap(dev, res->start,
					    resource_size(res));
		if (!cdev->clkgen) {
			ret = -ENOMEM;
			goto err_put;
		}
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (res) {
		if (resource_size(res) < sizeof(u32)) {
			ret = -EINVAL;
			goto err_put;
		}
		cdev->miu_en = devm_ioremap(dev, res->start,
					    resource_size(res));
		if (!cdev->miu_en) {
			ret = -ENOMEM;
			goto err_put;
		}
	}

	mso9385_crypto_clocks_init(cdev);

	/* Admit an idle, non-secure interface; reset stale state if needed. */
	if (readl(cdev->base + MSO9385_CONTROL) ||
	    readl(cdev->base + MSO9385_EXCEPTION) ||
	    readl(cdev->base + MSO9385_FIFO_FREE) != MSO9385_FIFO_WORDS) {
		dev_warn(dev, "CRYPTO_DMA not idle at probe, attempting reset\n");
		ret = mso9385_crypto_reset_locked(cdev);
		if (ret) {
			mso9385_crypto_clock_restore(cdev);
			ret = -EBUSY;
			goto err_put;
		}
	}

	cdev->hash_cmd_id = (u16)readl(cdev->base + MSO9385_HASH_REPORT);
	cdev->dma_cmd_id = (u16)readl(cdev->base + MSO9385_DMA_REPORT);

	/*
	 * Attach unprotected MIU0 reserved DMA pool when declared in DT so
	 * CRYPTO_DMA (client 0x13) can write AESDMA outputs without hitting
	 * MBoot's MIU0_PROT blocks over general Linux RAM.
	 */
	if (of_reserved_mem_device_init(dev) == 0) {
		ret = devm_add_action_or_reset(dev, mso9385_crypto_release_rmem,
					       dev);
		if (ret) {
			mso9385_crypto_clock_restore(cdev);
			goto err_put;
		}
		has_rmem = true;
	}

	/* MIU0 bus addresses differ from CPU physical addresses. */
	if (dev->dma_range_map && !dma_set_mask_and_coherent(dev, DMA_BIT_MASK(31)))
		cdev->dma_buf = dmam_alloc_coherent(dev, MSO9385_DMA_TOTAL_SIZE,
						    &cdev->dma_addr, GFP_KERNEL);
	cdev->dma_ready = !!cdev->dma_buf;
	cdev->cipher_dma_ready = cdev->dma_ready && has_rmem;
	if (!cdev->dma_ready)
		dev_warn(dev, "MIU0 DMA unavailable; using inline hash only\n");
	else if (!cdev->cipher_dma_ready)
		dev_info(dev, "no unprotected memory-region; registering hash only\n");

	cdev->online = true;

	for (i = 0; i < MSO9385_SHASH_COUNT; i++) {
		cdev->shashes[i] = mso9385_shash_templates[i];
		cdev->shashes[i].cdev = cdev;
		refcount_inc(&cdev->refs);
		ret = crypto_register_shash(&cdev->shashes[i].alg);
		if (ret) {
			if (!READ_ONCE(cdev->shashes[i].destroyed))
				mso9385_crypto_put(cdev);
			dev_err(dev, "failed to register %s: %d\n",
				cdev->shashes[i].alg.base.cra_name, ret);
			goto err_unreg;
		}
		cdev->shashes[i].registered = true;
	}

	if (cdev->cipher_dma_ready) {
		for (i = 0; i < MSO9385_SKCIPHER_COUNT; i++) {
			cdev->skciphers[i] = mso9385_skcipher_templates[i];
			cdev->skciphers[i].cdev = cdev;
			refcount_inc(&cdev->refs);
			ret = crypto_register_skcipher(&cdev->skciphers[i].alg);
			if (ret) {
				if (!READ_ONCE(cdev->skciphers[i].destroyed))
					mso9385_crypto_put(cdev);
				dev_err(dev, "failed to register %s: %d\n",
					cdev->skciphers[i].alg.base.cra_name,
					ret);
				goto err_unreg;
			}
			cdev->skciphers[i].registered = true;
		}
	}

	platform_set_drvdata(pdev, cdev);
	dev_info(dev, "MStar MSO9385 CRYPTO_DMA ready (SHA-1/SHA-256/MD5%s, %s)\n",
		 cdev->cipher_dma_ready ? ", AES/DES/TDES" : "",
		 cdev->dma_ready ? "DMA and inline FIFO" : "inline FIFO only");
	return 0;

err_unreg:
	mso9385_crypto_offline(cdev);
	mso9385_crypto_unregister_all(cdev);
err_put:
	mso9385_crypto_put(cdev);
	return ret;
}

static void mso9385_crypto_remove(struct platform_device *pdev)
{
	struct mso9385_crypto *cdev = platform_get_drvdata(pdev);

	mso9385_crypto_offline(cdev);
	mso9385_crypto_unregister_all(cdev);
	mso9385_crypto_put(cdev);
}

static const struct of_device_id mso9385_crypto_of_match[] = {
	{ .compatible = "mstar,mso9385-crypto" },
	{ .compatible = "mstar,mso9385-sha" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_crypto_of_match);

static struct platform_driver mso9385_crypto_driver = {
	.probe = mso9385_crypto_probe,
	.remove = mso9385_crypto_remove,
	.driver = {
		.name = "mso9385-sha",
		.of_match_table = mso9385_crypto_of_match,
	},
};
module_platform_driver(mso9385_crypto_driver);

MODULE_DESCRIPTION("MStar MSO9385 CRYPTO_DMA hash and cipher accelerator");
MODULE_LICENSE("GPL");
