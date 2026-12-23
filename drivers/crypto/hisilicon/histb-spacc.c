// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798MV310 / Goke GK6323V100C SPACC (SYMC_V200 + HASH_V200)
 * hardware cryptographic accelerator driver.
 *
 * Supports:
 * - skcipher: AES-128/192/256, DES, 3DES, SM4-128 (ECB/CBC/CTR)
 * - ahash: SHA-1, SHA-224, SHA-256, SHA-384, SHA-512, SM3
 */

#include <crypto/aes.h>
#include <crypto/des.h>
#include <crypto/hash.h>
#include <crypto/internal/des.h>
#include <crypto/internal/engine.h>
#include <crypto/internal/hash.h>
#include <crypto/internal/skcipher.h>
#include <crypto/scatterwalk.h>
#include <crypto/sha1.h>
#include <crypto/sha2.h>
#include <crypto/sm3.h>
#include <crypto/sm4.h>
#include <linux/bottom_half.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rcupdate.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

/* ---------------- Common SPACC Registers (0xF9A00000) ---------------- */
#define SPACC_IVOUT(id)			(0x0000 + 0x10 * (id))
#define SPACC_KEY(id)			(0x0100 + 0x20 * (id))
#define SPACC_ODD_EVEN_KEY_SEL		0x0290
#define SPACC_VERSION			0x0308
#define SPACC_CALC_ERR			0x0320
#define SPACC_HASH_STATE_VAL(id)	(0x0340 + 0x08 * (id))
#define SPACC_HASH_STATE_ADDR(id)	(0x0344 + 0x08 * (id))

/* ---------------- SYMC_V200 Registers ---------------- */
#define SYMC2_INT_RAW			0x040c
#define SYMC2_IN_SMMU_EN		0x0410
#define SYMC2_OUT_SMMU_EN		0x0414

#define SYMC2_CH_BASE(id)		(0x0400 + 0x80 * (id))
#define SYMC2_CH_CTRL			0x00
#define SYMC2_CH_IN_NODE_CFG		0x04
#define SYMC2_CH_IN_START_ADDR		0x08
#define SYMC2_CH_OUT_NODE_CFG		0x30
#define SYMC2_CH_OUT_START_ADDR		0x34
#define SYMC2_CH_IN_START_HIGH		0x60
#define SYMC2_CH_OUT_START_HIGH		0x70
#define SYMC2_CH_KEY_FLEX_ADDR		0x78

#define SYMC2_MODE_ECB			0
#define SYMC2_MODE_CBC			1
#define SYMC2_MODE_CTR			4

#define SYMC2_ALG_DES			0
#define SYMC2_ALG_3DES			1
#define SYMC2_ALG_AES			2
#define SYMC2_ALG_SM4			3

#define SYMC2_KLEN_DEFAULT		0 /* AES-128 / DES / 3DES-3KEY / SM4 */
#define SYMC2_KLEN_AES192		1
#define SYMC2_KLEN_AES256		2

#define SYMC2_CTRL_MODE_SHIFT		1
#define SYMC2_CTRL_ALG_SHIFT		4
#define SYMC2_CTRL_DECRYPT		BIT(7)
#define SYMC2_CTRL_KLEN_SHIFT		10
#define SYMC2_CTRL_WEIGHT_SHIFT		22

#define SYMC2_RING_DEPTH		16
#define SYMC2_CHN_ID			1

/* ---------------- HASH_V200 Registers ---------------- */
#define HASH2_INT_RAW			0x080c
#define HASH2_IN_SMMU_EN		0x0810

#define HASH2_CH_BASE(id)		(0x0800 + 0x80 * (id))
#define HASH2_CH_CTRL			0x00
#define HASH2_CH_IN_NODE_CFG		0x04
#define HASH2_CH_IN_START_ADDR		0x08
#define HASH2_CH_IN_START_HIGH		0x20

#define HASH2_ALG_SHA1			0
#define HASH2_ALG_SHA224		1
#define HASH2_ALG_SHA256		2
#define HASH2_ALG_SHA384		3
#define HASH2_ALG_SHA512		4
#define HASH2_ALG_SM3			5

#define HASH2_RING_DEPTH		16
#define HASH2_CHN_ID			1

#define SPACC_BOUNCE_SIZE		SZ_64K
#define SPACC_SMMU_MASK(ch)		(BIT((ch) - 1) | BIT(16 + (ch) - 1))

struct symc_v200_entry_in {
	__le32 ctrl; /* bits [14:8] = sym_ctrl (BIT(8)=FIRST, BIT(9)=LAST) */
	__le32 start_high;
	__le32 start_addr;
	__le32 alg_length;
	__le32 iv[4];
};

struct symc_v200_entry_out {
	__le32 ctrl; /* bits [11:8] = aes_ctrl (BIT(9)=LAST) */
	__le32 start_addr;
	__le32 alg_length;
	__le32 hash_rslt_addr;
	__le32 tag[4]; /* tag[0] = upper_32_bits(out_dma) */
};

struct hash_v200_entry_in {
	__le32 ctrl; /* bits [13:8] = hash_ctrl (BIT(8)=FIRST, BIT(9)=LAST) */
	__le32 start_addr;
	__le32 alg_length;
	__le32 start_high;
};

struct histb_spacc_dev {
	struct device *dev;
	void __iomem *base;
	struct crypto_engine *engine;
	bool stopping;
	bool faulted;

	struct symc_v200_entry_in *symc_in;
	dma_addr_t symc_in_dma;
	struct symc_v200_entry_out *symc_out;
	dma_addr_t symc_out_dma;
	u8 *symc_src;
	dma_addr_t symc_src_dma;
	u8 *symc_dst;
	dma_addr_t symc_dst_dma;
	u32 symc_in_wptr;
	u32 symc_out_wptr;

	struct hash_v200_entry_in *hash_in;
	dma_addr_t hash_in_dma;
	u8 *hash_buf;
	dma_addr_t hash_buf_dma;
	u32 hash_wptr;
};

struct histb_spacc_symc_ctx {
	u8 key[AES_MAX_KEY_SIZE];
	unsigned int keylen;
};

struct histb_spacc_symc_reqctx {
	u32 alg;
	u32 mode;
	bool decrypt;
};

enum histb_spacc_hash_op {
	SPACC_HASH_UPDATE,
	SPACC_HASH_FINAL,
	SPACC_HASH_FINUP,
};

struct histb_spacc_hash_reqctx {
	u32 state[16]; /* Big-endian byte order words as expected by HASH_V200 */
	u64 total_bytes;
	u8 tail[SHA512_BLOCK_SIZE];
	unsigned int tail_len;
	u32 alg;
	unsigned int block_size;
	unsigned int state_words;
	unsigned int digest_size;
	enum histb_spacc_hash_op op;
};

#define SPACC_HASH_STATESIZE offsetof(struct histb_spacc_hash_reqctx, op)

static DEFINE_MUTEX(histb_spacc_devices_lock);
static struct histb_spacc_dev __rcu *g_spacc;

static int histb_spacc_wait(struct histb_spacc_dev *sp, unsigned int reg,
			    u32 mask)
{
	u32 raw, err;
	int ret;

	/* Firmware can leave the top-level interrupt gate unavailable. */
	ret = readl_poll_timeout(sp->base + reg, raw, raw & mask, 10, 500000);
	if (ret) {
		dev_err(sp->dev, "SPACC timeout at %#x: raw=%#x err=%#x\n",
			reg, raw, readl(sp->base + SPACC_CALC_ERR));
		goto fault;
	}
	writel(mask, sp->base + reg);

	err = readl(sp->base + SPACC_CALC_ERR);
	if (!err)
		return 0;

	dev_err(sp->dev, "SPACC calc_err=%#x at %#x\n", err, reg);
	ret = -EIO;
fault:
	/* Do not overwrite descriptors while timed-out DMA may be active. */
	sp->faulted = true;
	return ret;
}

/* ==================== SYMC_V200 ==================== */

static int histb_spacc_symc_chunk(struct histb_spacc_dev *sp,
				  const struct histb_spacc_symc_ctx *ctx,
				  u32 alg, u32 mode, bool decrypt,
				  u8 *iv, unsigned int ivlen,
				  unsigned int len)
{
	void __iomem *ch = sp->base + SYMC2_CH_BASE(SYMC2_CHN_ID);
	struct symc_v200_entry_in *in;
	struct symc_v200_entry_out *out;
	u32 klen_enc = SYMC2_KLEN_DEFAULT;
	u32 ctrl, cfg;
	u32 next_in, next_out;
	unsigned int i;
	int ret;

	if (alg == SYMC2_ALG_AES) {
		if (ctx->keylen == AES_KEYSIZE_192)
			klen_enc = SYMC2_KLEN_AES192;
		else if (ctx->keylen == AES_KEYSIZE_256)
			klen_enc = SYMC2_KLEN_AES256;
	}

	ctrl = (mode << SYMC2_CTRL_MODE_SHIFT) |
	       (alg << SYMC2_CTRL_ALG_SHIFT) |
	       (decrypt ? SYMC2_CTRL_DECRYPT : 0) |
	       (klen_enc << SYMC2_CTRL_KLEN_SHIFT) |
	       (1U << SYMC2_CTRL_WEIGHT_SHIFT);
	writel(ctrl, ch + SYMC2_CH_CTRL);

	writel(0, sp->base + SPACC_ODD_EVEN_KEY_SEL);
	for (i = 0; i < AES_MAX_KEY_SIZE; i += sizeof(u32)) {
		u32 word = i < ctx->keylen ? get_unaligned_le32(ctx->key + i) : 0;

		writel(word, sp->base + SPACC_KEY(SYMC2_CHN_ID) + i);
	}

	in = &sp->symc_in[sp->symc_in_wptr];
	memset(in, 0, sizeof(*in));
	in->ctrl = cpu_to_le32((mode != SYMC2_MODE_ECB ? BIT(8) : 0) | BIT(9));
	in->start_high = cpu_to_le32(upper_32_bits(sp->symc_src_dma));
	in->start_addr = cpu_to_le32(lower_32_bits(sp->symc_src_dma));
	in->alg_length = cpu_to_le32(len);
	if (mode != SYMC2_MODE_ECB && iv && ivlen) {
		u32 ivw[4] = { 0 };

		memcpy(ivw, iv, min_t(unsigned int, ivlen, 16));
		for (i = 0; i < 4; i++)
			in->iv[i] = cpu_to_le32(ivw[i]);
	}

	out = &sp->symc_out[sp->symc_out_wptr];
	memset(out, 0, sizeof(*out));
	out->ctrl = cpu_to_le32(BIT(9));
	out->start_addr = cpu_to_le32(lower_32_bits(sp->symc_dst_dma));
	out->alg_length = cpu_to_le32(len);
	out->tag[0] = cpu_to_le32(upper_32_bits(sp->symc_dst_dma));

	next_in = (sp->symc_in_wptr + 1) % SYMC2_RING_DEPTH;
	next_out = (sp->symc_out_wptr + 1) % SYMC2_RING_DEPTH;

	writel(BIT(8 + SYMC2_CHN_ID), sp->base + SYMC2_INT_RAW);

	dma_wmb();
	cfg = (SYMC2_RING_DEPTH << 24) | (next_out << 16) | 1U;
	writel(cfg, ch + SYMC2_CH_OUT_NODE_CFG);
	cfg = (SYMC2_RING_DEPTH << 24) | (next_in << 16) | 1U;
	writel(cfg, ch + SYMC2_CH_IN_NODE_CFG);

	sp->symc_in_wptr = next_in;
	sp->symc_out_wptr = next_out;

	ret = histb_spacc_wait(sp, SYMC2_INT_RAW, BIT(8 + SYMC2_CHN_ID));
	if (ret)
		return ret;
	dma_rmb();

	if (mode != SYMC2_MODE_ECB && iv && ivlen) {
		u32 ivout[4];

		for (i = 0; i < 4; i++)
			ivout[i] = readl(sp->base + SPACC_IVOUT(SYMC2_CHN_ID) + i * 4);
		memcpy(iv, ivout, min_t(unsigned int, ivlen, 16));
	}
	return 0;
}

static int histb_spacc_crypt(struct histb_spacc_dev *sp,
			    struct skcipher_request *req)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct histb_spacc_symc_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct histb_spacc_symc_reqctx *rctx = skcipher_request_ctx(req);
	u32 mode = rctx->mode;
	unsigned int bsize = crypto_skcipher_blocksize(tfm);
	unsigned int ivsize = crypto_skcipher_ivsize(tfm);
	unsigned int remaining = req->cryptlen;
	unsigned int offset = 0;
	u8 iv[16] = { 0 };
	int ret = 0;

	if (sp->faulted)
		return -EIO;
	if (!remaining)
		return 0;
	if (mode != SYMC2_MODE_CTR && (remaining % bsize))
		return -EINVAL;

	if (ivsize && req->iv)
		memcpy(iv, req->iv, ivsize);

	while (remaining) {
		unsigned int chunk = min_t(unsigned int, remaining, SPACC_BOUNCE_SIZE);
		unsigned int hw_len = chunk;

		if (READ_ONCE(sp->stopping))
			return -ESHUTDOWN;
		if (mode == SYMC2_MODE_CTR)
			hw_len = ALIGN(chunk, AES_BLOCK_SIZE);

		scatterwalk_map_and_copy(sp->symc_src, req->src, offset, chunk, 0);
		if (hw_len > chunk)
			memset(sp->symc_src + chunk, 0, hw_len - chunk);

		ret = histb_spacc_symc_chunk(sp, ctx, rctx->alg, mode,
					     rctx->decrypt, iv, ivsize, hw_len);
		if (ret)
			break;

		scatterwalk_map_and_copy(sp->symc_dst, req->dst, offset, chunk, 1);
		offset += chunk;
		remaining -= chunk;
	}
	if (!ret && ivsize && req->iv)
		memcpy(req->iv, iv, ivsize);
	return ret;
}

static int spacc_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct histb_spacc_symc_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (keylen != AES_KEYSIZE_128 && keylen != AES_KEYSIZE_192 &&
	    keylen != AES_KEYSIZE_256)
		return -EINVAL;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int spacc_sm4_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct histb_spacc_symc_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (keylen != SM4_KEY_SIZE)
		return -EINVAL;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int spacc_des_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct histb_spacc_symc_ctx *ctx = crypto_skcipher_ctx(tfm);
	int ret = verify_skcipher_des_key(tfm, key);

	if (ret)
		return ret;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int spacc_des3_setkey(struct crypto_skcipher *tfm, const u8 *key,
			     unsigned int keylen)
{
	struct histb_spacc_symc_ctx *ctx = crypto_skcipher_ctx(tfm);
	int ret = verify_skcipher_des3_key(tfm, key);

	if (ret)
		return ret;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int spacc_symc_do_request(struct crypto_engine *engine, void *areq)
{
	struct skcipher_request *req = skcipher_request_cast(areq);
	int ret = histb_spacc_crypt(engine->priv_data, req);

	local_bh_disable();
	crypto_finalize_skcipher_request(engine, req, ret);
	local_bh_enable();
	return 0;
}

static int spacc_symc_submit(struct skcipher_request *req, u32 alg, u32 mode,
			     bool decrypt)
{
	struct histb_spacc_symc_reqctx *rctx = skcipher_request_ctx(req);
	struct histb_spacc_dev *sp;
	int ret = -ENODEV;

	rctx->alg = alg;
	rctx->mode = mode;
	rctx->decrypt = decrypt;

	rcu_read_lock();
	sp = rcu_dereference(g_spacc);
	if (sp)
		ret = crypto_transfer_skcipher_request_to_engine(sp->engine, req);
	rcu_read_unlock();
	return ret;
}

#define SPACC_SKCIPHER_OPS(name, alg_id, mode_id) \
static int spacc_##name##_enc(struct skcipher_request *req) \
{ return spacc_symc_submit(req, alg_id, mode_id, false); } \
static int spacc_##name##_dec(struct skcipher_request *req) \
{ return spacc_symc_submit(req, alg_id, mode_id, true); }

SPACC_SKCIPHER_OPS(ecb_aes, SYMC2_ALG_AES, SYMC2_MODE_ECB)
SPACC_SKCIPHER_OPS(cbc_aes, SYMC2_ALG_AES, SYMC2_MODE_CBC)
SPACC_SKCIPHER_OPS(ctr_aes, SYMC2_ALG_AES, SYMC2_MODE_CTR)
SPACC_SKCIPHER_OPS(ecb_sm4, SYMC2_ALG_SM4, SYMC2_MODE_ECB)
SPACC_SKCIPHER_OPS(cbc_sm4, SYMC2_ALG_SM4, SYMC2_MODE_CBC)
SPACC_SKCIPHER_OPS(ctr_sm4, SYMC2_ALG_SM4, SYMC2_MODE_CTR)
SPACC_SKCIPHER_OPS(ecb_des, SYMC2_ALG_DES, SYMC2_MODE_ECB)
SPACC_SKCIPHER_OPS(cbc_des, SYMC2_ALG_DES, SYMC2_MODE_CBC)
SPACC_SKCIPHER_OPS(ecb_des3, SYMC2_ALG_3DES, SYMC2_MODE_ECB)
SPACC_SKCIPHER_OPS(cbc_des3, SYMC2_ALG_3DES, SYMC2_MODE_CBC)

#define SPACC_SKCIPHER_ALG(mode, name, driver, ops, key, min, max, block, iv, chunk) \
	{ \
		.base = { \
			.base.cra_name = mode "(" name ")", \
			.base.cra_driver_name = mode "-" driver "-histb-spacc", \
			.base.cra_priority = 300, \
			.base.cra_flags = CRYPTO_ALG_ASYNC, \
			.base.cra_blocksize = block, \
			.base.cra_ctxsize = sizeof(struct histb_spacc_symc_ctx), \
			.base.cra_reqsize = sizeof(struct histb_spacc_symc_reqctx), \
			.base.cra_module = THIS_MODULE, \
			.min_keysize = min, .max_keysize = max, \
			.ivsize = iv, .chunksize = chunk, \
			.setkey = spacc_##key##_setkey, \
			.encrypt = spacc_##ops##_enc, \
			.decrypt = spacc_##ops##_dec, \
		}, \
		.op.do_one_request = spacc_symc_do_request, \
	}

static struct skcipher_engine_alg histb_spacc_skciphers[] = {
	SPACC_SKCIPHER_ALG("ecb", "aes", "aes", ecb_aes, aes,
			  AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE, 0, 0),
	SPACC_SKCIPHER_ALG("cbc", "aes", "aes", cbc_aes, aes,
			  AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE, AES_BLOCK_SIZE, 0),
	SPACC_SKCIPHER_ALG("ctr", "aes", "aes", ctr_aes, aes,
			  AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, 1, AES_BLOCK_SIZE, AES_BLOCK_SIZE),
	SPACC_SKCIPHER_ALG("ecb", "sm4", "sm4", ecb_sm4, sm4,
			  SM4_KEY_SIZE, SM4_KEY_SIZE, SM4_BLOCK_SIZE, 0, 0),
	SPACC_SKCIPHER_ALG("cbc", "sm4", "sm4", cbc_sm4, sm4,
			  SM4_KEY_SIZE, SM4_KEY_SIZE, SM4_BLOCK_SIZE, SM4_BLOCK_SIZE, 0),
	SPACC_SKCIPHER_ALG("ctr", "sm4", "sm4", ctr_sm4, sm4,
			  SM4_KEY_SIZE, SM4_KEY_SIZE, 1, SM4_BLOCK_SIZE, SM4_BLOCK_SIZE),
	SPACC_SKCIPHER_ALG("ecb", "des", "des", ecb_des, des,
			  DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, 0, 0),
	SPACC_SKCIPHER_ALG("cbc", "des", "des", cbc_des, des,
			  DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, DES_BLOCK_SIZE, 0),
	SPACC_SKCIPHER_ALG("ecb", "des3_ede", "des3", ecb_des3, des3,
			  DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE, 0, 0),
	SPACC_SKCIPHER_ALG("cbc", "des3_ede", "des3", cbc_des3, des3,
			  DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE,
			  DES3_EDE_BLOCK_SIZE, 0),
};

/* ==================== HASH_V200 ==================== */

static int histb_spacc_hash_compress(struct histb_spacc_dev *sp,
				     struct histb_spacc_hash_reqctx *rctx,
				     unsigned int len)
{
	void __iomem *ch = sp->base + HASH2_CH_BASE(HASH2_CHN_ID);
	struct hash_v200_entry_in *in;
	u32 next_wptr, cfg;
	unsigned int i;
	int ret;

	writel(rctx->alg << 1, ch + HASH2_CH_CTRL);
	for (i = 0; i < 16; i++) {
		writel(i, sp->base + SPACC_HASH_STATE_ADDR(HASH2_CHN_ID));
		writel(rctx->state[i], sp->base + SPACC_HASH_STATE_VAL(HASH2_CHN_ID));
	}

	in = &sp->hash_in[sp->hash_wptr];
	in->ctrl = cpu_to_le32(BIT(8) | BIT(9)); /* FIRST | LAST */
	in->start_addr = cpu_to_le32(lower_32_bits(sp->hash_buf_dma));
	in->alg_length = cpu_to_le32(len);
	in->start_high = cpu_to_le32(upper_32_bits(sp->hash_buf_dma));

	next_wptr = (sp->hash_wptr + 1) % HASH2_RING_DEPTH;
	writel(BIT(18 + HASH2_CHN_ID), sp->base + HASH2_INT_RAW);

	dma_wmb();
	cfg = (HASH2_RING_DEPTH << 24) | (next_wptr << 16) | 1U;
	writel(cfg, ch + HASH2_CH_IN_NODE_CFG);
	sp->hash_wptr = next_wptr;

	ret = histb_spacc_wait(sp, HASH2_INT_RAW, BIT(18 + HASH2_CHN_ID));
	if (ret)
		return ret;

	for (i = 0; i < rctx->state_words; i++) {
		writel(i, sp->base + SPACC_HASH_STATE_ADDR(HASH2_CHN_ID));
		rctx->state[i] = readl(sp->base + SPACC_HASH_STATE_VAL(HASH2_CHN_ID));
	}
	return 0;
}

static void spacc_hash_set_iv32(struct histb_spacc_hash_reqctx *rctx,
				const u32 *iv, unsigned int words)
{
	unsigned int i;

	for (i = 0; i < words; i++)
		rctx->state[i] = (__force u32)cpu_to_be32(iv[i]);
}

static void spacc_hash_set_iv64(struct histb_spacc_hash_reqctx *rctx,
				const u64 *iv)
{
	unsigned int i;

	for (i = 0; i < 8; i++) {
		rctx->state[2 * i] = (__force u32)cpu_to_be32((u32)(iv[i] >> 32));
		rctx->state[2 * i + 1] = (__force u32)cpu_to_be32((u32)iv[i]);
	}
}

static int spacc_sha1_init(struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	static const u32 iv[5] = { SHA1_H0, SHA1_H1, SHA1_H2, SHA1_H3, SHA1_H4 };

	memset(rctx, 0, sizeof(*rctx));
	spacc_hash_set_iv32(rctx, iv, 5);
	rctx->alg = HASH2_ALG_SHA1;
	rctx->block_size = SHA1_BLOCK_SIZE;
	rctx->state_words = 5;
	rctx->digest_size = SHA1_DIGEST_SIZE;
	return 0;
}

static int spacc_sha224_init(struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	static const u32 iv[8] = {
		SHA224_H0, SHA224_H1, SHA224_H2, SHA224_H3,
		SHA224_H4, SHA224_H5, SHA224_H6, SHA224_H7
	};

	memset(rctx, 0, sizeof(*rctx));
	spacc_hash_set_iv32(rctx, iv, 8);
	rctx->alg = HASH2_ALG_SHA224;
	rctx->block_size = SHA224_BLOCK_SIZE;
	rctx->state_words = 8;
	rctx->digest_size = SHA224_DIGEST_SIZE;
	return 0;
}

static int spacc_sha256_init(struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	static const u32 iv[8] = {
		SHA256_H0, SHA256_H1, SHA256_H2, SHA256_H3,
		SHA256_H4, SHA256_H5, SHA256_H6, SHA256_H7
	};

	memset(rctx, 0, sizeof(*rctx));
	spacc_hash_set_iv32(rctx, iv, 8);
	rctx->alg = HASH2_ALG_SHA256;
	rctx->block_size = SHA256_BLOCK_SIZE;
	rctx->state_words = 8;
	rctx->digest_size = SHA256_DIGEST_SIZE;
	return 0;
}

static int spacc_sha384_init(struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	static const u64 iv[8] = {
		SHA384_H0, SHA384_H1, SHA384_H2, SHA384_H3,
		SHA384_H4, SHA384_H5, SHA384_H6, SHA384_H7
	};

	memset(rctx, 0, sizeof(*rctx));
	spacc_hash_set_iv64(rctx, iv);
	rctx->alg = HASH2_ALG_SHA384;
	rctx->block_size = SHA384_BLOCK_SIZE;
	rctx->state_words = 16;
	rctx->digest_size = SHA384_DIGEST_SIZE;
	return 0;
}

static int spacc_sha512_init(struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	static const u64 iv[8] = {
		SHA512_H0, SHA512_H1, SHA512_H2, SHA512_H3,
		SHA512_H4, SHA512_H5, SHA512_H6, SHA512_H7
	};

	memset(rctx, 0, sizeof(*rctx));
	spacc_hash_set_iv64(rctx, iv);
	rctx->alg = HASH2_ALG_SHA512;
	rctx->block_size = SHA512_BLOCK_SIZE;
	rctx->state_words = 16;
	rctx->digest_size = SHA512_DIGEST_SIZE;
	return 0;
}

static int spacc_sm3_init(struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	static const u32 iv[8] = {
		SM3_IVA, SM3_IVB, SM3_IVC, SM3_IVD,
		SM3_IVE, SM3_IVF, SM3_IVG, SM3_IVH
	};

	memset(rctx, 0, sizeof(*rctx));
	spacc_hash_set_iv32(rctx, iv, 8);
	rctx->alg = HASH2_ALG_SM3;
	rctx->block_size = SM3_BLOCK_SIZE;
	rctx->state_words = 8;
	rctx->digest_size = SM3_DIGEST_SIZE;
	return 0;
}

static void spacc_hash_copy(struct ahash_request *req, void *dst,
			    unsigned int offset, unsigned int len)
{
	if (ahash_request_isvirt(req))
		memcpy(dst, req->svirt + offset, len);
	else
		scatterwalk_map_and_copy(dst, req->src, offset, len, 0);
}

static int spacc_hash_update(struct histb_spacc_dev *sp, struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	unsigned int bsize = rctx->block_size;
	unsigned int remaining = req->nbytes;
	unsigned int offset = 0;
	int ret = 0;

	if (!remaining)
		return 0;

	rctx->total_bytes += remaining;

	if (remaining < bsize - rctx->tail_len) {
		spacc_hash_copy(req, rctx->tail + rctx->tail_len, 0, remaining);
		rctx->tail_len += remaining;
		return 0;
	}

	while (remaining >= bsize - rctx->tail_len) {
		unsigned int take = min_t(unsigned int,
					  SPACC_BOUNCE_SIZE - rctx->tail_len,
					  remaining);
		unsigned int total = rctx->tail_len + take;
		unsigned int blocks = round_down(total, bsize);
		unsigned int from_src = blocks - rctx->tail_len;

		if (READ_ONCE(sp->stopping))
			return -ESHUTDOWN;
		if (rctx->tail_len)
			memcpy(sp->hash_buf, rctx->tail, rctx->tail_len);
		spacc_hash_copy(req, sp->hash_buf + rctx->tail_len, offset, from_src);
		rctx->tail_len = 0;
		offset += from_src;
		remaining -= from_src;

		ret = histb_spacc_hash_compress(sp, rctx, blocks);
		if (ret)
			break;
	}
	if (!ret && remaining) {
		spacc_hash_copy(req, rctx->tail, offset, remaining);
		rctx->tail_len = remaining;
	}
	return ret;
}

static int spacc_hash_final(struct histb_spacc_dev *sp, struct ahash_request *req)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	unsigned int bsize = rctx->block_size;
	unsigned int len_field = (bsize == SHA512_BLOCK_SIZE) ? 16 : 8;
	unsigned int pad_len;
	int ret;

	pad_len = (rctx->tail_len + 1 + len_field <= bsize) ? bsize : bsize * 2;

	memcpy(sp->hash_buf, rctx->tail, rctx->tail_len);
	sp->hash_buf[rctx->tail_len] = 0x80;
	memset(sp->hash_buf + rctx->tail_len + 1, 0,
	       pad_len - rctx->tail_len - 1 - len_field);
	if (len_field == 16) {
		put_unaligned_be64(rctx->total_bytes >> 61,
				   sp->hash_buf + pad_len - 16);
		put_unaligned_be64(rctx->total_bytes << 3,
				   sp->hash_buf + pad_len - 8);
	} else {
		put_unaligned_be64(rctx->total_bytes << 3,
				   sp->hash_buf + pad_len - 8);
	}
	ret = histb_spacc_hash_compress(sp, rctx, pad_len);

	if (!ret)
		memcpy(req->result, rctx->state, rctx->digest_size);
	return ret;
}

static int spacc_hash_do_request(struct crypto_engine *engine, void *areq)
{
	struct histb_spacc_dev *sp = engine->priv_data;
	struct ahash_request *req = ahash_request_cast(areq);
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	int ret = 0;

	if (READ_ONCE(sp->stopping))
		ret = -ESHUTDOWN;
	else if (sp->faulted)
		ret = -EIO;
	else if (rctx->op != SPACC_HASH_FINAL)
		ret = spacc_hash_update(sp, req);
	if (!ret && rctx->op != SPACC_HASH_UPDATE)
		ret = spacc_hash_final(sp, req);

	local_bh_disable();
	crypto_finalize_hash_request(engine, req, ret);
	local_bh_enable();
	return 0;
}

static int spacc_hash_submit(struct ahash_request *req, enum histb_spacc_hash_op op)
{
	struct histb_spacc_hash_reqctx *rctx = ahash_request_ctx(req);
	struct histb_spacc_dev *sp;
	int ret = -ENODEV;

	rctx->op = op;
	rcu_read_lock();
	sp = rcu_dereference(g_spacc);
	if (sp)
		ret = crypto_transfer_hash_request_to_engine(sp->engine, req);
	rcu_read_unlock();
	return ret;
}

static int spacc_hash_queue_update(struct ahash_request *req)
{
	return spacc_hash_submit(req, SPACC_HASH_UPDATE);
}

static int spacc_hash_queue_final(struct ahash_request *req)
{
	return spacc_hash_submit(req, SPACC_HASH_FINAL);
}

static int spacc_hash_queue_finup(struct ahash_request *req)
{
	return spacc_hash_submit(req, SPACC_HASH_FINUP);
}

static int spacc_hash_digest(struct ahash_request *req)
{
	int ret = crypto_ahash_init(req);

	return ret ? ret : spacc_hash_queue_finup(req);
}

static int spacc_hash_export(struct ahash_request *req, void *out)
{
	memcpy(out, ahash_request_ctx(req), SPACC_HASH_STATESIZE);
	return 0;
}

static int spacc_hash_import(struct ahash_request *req, const void *in)
{
	memcpy(ahash_request_ctx(req), in, SPACC_HASH_STATESIZE);
	return 0;
}

#define SPACC_AHASH_ALG(name, init_fn, dsize, bsize) \
	{ \
		.base = { \
			.init = init_fn, \
			.update = spacc_hash_queue_update, \
			.final = spacc_hash_queue_final, \
			.finup = spacc_hash_queue_finup, \
			.digest = spacc_hash_digest, \
			.export = spacc_hash_export, \
			.import = spacc_hash_import, \
			.halg.digestsize = dsize, \
			.halg.statesize = SPACC_HASH_STATESIZE, \
			.halg.base = { \
				.cra_name = name, \
				.cra_driver_name = name "-histb-spacc", \
				.cra_priority = 300, \
				.cra_flags = CRYPTO_ALG_ASYNC | CRYPTO_ALG_REQ_VIRT | \
					     CRYPTO_ALG_NO_FALLBACK, \
				.cra_blocksize = bsize, \
				.cra_reqsize = sizeof(struct histb_spacc_hash_reqctx), \
				.cra_module = THIS_MODULE, \
			}, \
		}, \
		.op.do_one_request = spacc_hash_do_request, \
	}

static struct ahash_engine_alg histb_spacc_hashes[] = {
	SPACC_AHASH_ALG("sha1", spacc_sha1_init, SHA1_DIGEST_SIZE, SHA1_BLOCK_SIZE),
	SPACC_AHASH_ALG("sha224", spacc_sha224_init, SHA224_DIGEST_SIZE, SHA224_BLOCK_SIZE),
	SPACC_AHASH_ALG("sha256", spacc_sha256_init, SHA256_DIGEST_SIZE, SHA256_BLOCK_SIZE),
	SPACC_AHASH_ALG("sha384", spacc_sha384_init, SHA384_DIGEST_SIZE, SHA384_BLOCK_SIZE),
	SPACC_AHASH_ALG("sha512", spacc_sha512_init, SHA512_DIGEST_SIZE, SHA512_BLOCK_SIZE),
	SPACC_AHASH_ALG("sm3", spacc_sm3_init, SM3_DIGEST_SIZE, SM3_BLOCK_SIZE),
};

static void histb_spacc_reset(void *data)
{
	reset_control_assert(data);
}

static void histb_spacc_stop(struct histb_spacc_dev *sp)
{
	WRITE_ONCE(sp->stopping, true);
	RCU_INIT_POINTER(g_spacc, NULL);
	synchronize_rcu();
	crypto_engine_exit(sp->engine);
}

static int histb_spacc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_spacc_dev *sp;
	struct reset_control *rst;
	struct resource *res;
	struct clk *clk;
	void __iomem *sch, *hch;
	u32 ver, cfg;
	int ret;

	guard(mutex)(&histb_spacc_devices_lock);
	if (rcu_access_pointer(g_spacc))
		return -EBUSY;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < HASH2_CH_BASE(HASH2_CHN_ID) +
					 HASH2_CH_IN_START_HIGH + sizeof(u32))
		return -EINVAL;

	sp = devm_kzalloc(dev, sizeof(*sp), GFP_KERNEL);
	if (!sp)
		return -ENOMEM;
	sp->dev = dev;

	sp->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(sp->base))
		return PTR_ERR(sp->base);

	clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	sp->symc_in = dmam_alloc_coherent(dev, SYMC2_RING_DEPTH * sizeof(*sp->symc_in),
					  &sp->symc_in_dma, GFP_KERNEL);
	sp->symc_out = dmam_alloc_coherent(dev, SYMC2_RING_DEPTH * sizeof(*sp->symc_out),
					   &sp->symc_out_dma, GFP_KERNEL);
	sp->symc_src = dmam_alloc_coherent(dev, SPACC_BOUNCE_SIZE,
					   &sp->symc_src_dma, GFP_KERNEL);
	sp->symc_dst = dmam_alloc_coherent(dev, SPACC_BOUNCE_SIZE,
					   &sp->symc_dst_dma, GFP_KERNEL);
	sp->hash_in = dmam_alloc_coherent(dev, HASH2_RING_DEPTH * sizeof(*sp->hash_in),
					  &sp->hash_in_dma, GFP_KERNEL);
	sp->hash_buf = dmam_alloc_coherent(dev, SPACC_BOUNCE_SIZE,
					   &sp->hash_buf_dma, GFP_KERNEL);
	if (!sp->symc_in || !sp->symc_out || !sp->symc_src || !sp->symc_dst ||
	    !sp->hash_in || !sp->hash_buf)
		return -ENOMEM;

	rst = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	if (rst) {
		ret = reset_control_assert(rst);
		if (ret)
			return ret;
		udelay(10);
		ret = reset_control_deassert(rst);
		if (ret)
			return ret;
		ret = devm_add_action_or_reset(dev, histb_spacc_reset, rst);
		if (ret)
			return ret;
	}

	ver = readl(sp->base + SPACC_VERSION);
	if (!ver || ver == U32_MAX)
		return dev_err_probe(dev, -ENODEV, "SPACC version unreadable (0x%08x)\n", ver);

	/* Only configure DMA translation for the channels used here. */
	writel(readl(sp->base + SYMC2_IN_SMMU_EN) & ~SPACC_SMMU_MASK(SYMC2_CHN_ID),
	       sp->base + SYMC2_IN_SMMU_EN);
	writel(readl(sp->base + SYMC2_OUT_SMMU_EN) & ~SPACC_SMMU_MASK(SYMC2_CHN_ID),
	       sp->base + SYMC2_OUT_SMMU_EN);
	writel(readl(sp->base + HASH2_IN_SMMU_EN) & ~SPACC_SMMU_MASK(HASH2_CHN_ID),
	       sp->base + HASH2_IN_SMMU_EN);

	/* Configure SYMC_V200 channel 1. */
	sch = sp->base + SYMC2_CH_BASE(SYMC2_CHN_ID);
	writel(lower_32_bits(sp->symc_in_dma), sch + SYMC2_CH_IN_START_ADDR);
	writel(upper_32_bits(sp->symc_in_dma), sch + SYMC2_CH_IN_START_HIGH);
	writel(lower_32_bits(sp->symc_out_dma), sch + SYMC2_CH_OUT_START_ADDR);
	writel(upper_32_bits(sp->symc_out_dma), sch + SYMC2_CH_OUT_START_HIGH);
	writel(SYMC2_CHN_ID, sch + SYMC2_CH_KEY_FLEX_ADDR);
	cfg = readl(sch + SYMC2_CH_IN_NODE_CFG);
	sp->symc_in_wptr = ((cfg >> 16) & 0x7f) % SYMC2_RING_DEPTH;
	writel((SYMC2_RING_DEPTH << 24) | (sp->symc_in_wptr << 16),
	       sch + SYMC2_CH_IN_NODE_CFG);
	cfg = readl(sch + SYMC2_CH_OUT_NODE_CFG);
	sp->symc_out_wptr = ((cfg >> 16) & 0x7f) % SYMC2_RING_DEPTH;
	writel((SYMC2_RING_DEPTH << 24) | (sp->symc_out_wptr << 16),
	       sch + SYMC2_CH_OUT_NODE_CFG);

	/* Configure HASH_V200 channel 1. */
	hch = sp->base + HASH2_CH_BASE(HASH2_CHN_ID);
	writel(lower_32_bits(sp->hash_in_dma), hch + HASH2_CH_IN_START_ADDR);
	writel(upper_32_bits(sp->hash_in_dma), hch + HASH2_CH_IN_START_HIGH);
	cfg = readl(hch + HASH2_CH_IN_NODE_CFG);
	sp->hash_wptr = ((cfg >> 16) & 0x7f) % HASH2_RING_DEPTH;
	writel((HASH2_RING_DEPTH << 24) | (sp->hash_wptr << 16),
	       hch + HASH2_CH_IN_NODE_CFG);

	/* SYMC and HASH share the calculation-error status register. */
	sp->engine = crypto_engine_alloc_init(dev, false);
	if (!sp->engine)
		return -ENOMEM;
	sp->engine->priv_data = sp;
	ret = crypto_engine_start(sp->engine);
	if (ret) {
		crypto_engine_exit(sp->engine);
		return ret;
	}

	platform_set_drvdata(pdev, sp);
	rcu_assign_pointer(g_spacc, sp);

	ret = crypto_engine_register_skciphers(histb_spacc_skciphers,
					       ARRAY_SIZE(histb_spacc_skciphers));
	if (ret) {
		histb_spacc_stop(sp);
		return ret;
	}
	ret = crypto_engine_register_ahashes(histb_spacc_hashes,
					     ARRAY_SIZE(histb_spacc_hashes));
	if (ret) {
		histb_spacc_stop(sp);
		crypto_engine_unregister_skciphers(histb_spacc_skciphers,
						   ARRAY_SIZE(histb_spacc_skciphers));
		return ret;
	}

	dev_info(dev, "HiSTB SPACC v0x%08x initialized (AES/DES/3DES/SM4 + SHA/SM3)\n",
		 ver);
	return 0;
}

static void histb_spacc_remove(struct platform_device *pdev)
{
	struct histb_spacc_dev *sp = platform_get_drvdata(pdev);

	guard(mutex)(&histb_spacc_devices_lock);
	histb_spacc_stop(sp);
	crypto_engine_unregister_ahashes(histb_spacc_hashes,
					 ARRAY_SIZE(histb_spacc_hashes));
	crypto_engine_unregister_skciphers(histb_spacc_skciphers,
					   ARRAY_SIZE(histb_spacc_skciphers));
}

static const struct of_device_id histb_spacc_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-spacc" },
	{ .compatible = "goke,gk6323v100c-spacc" },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_spacc_match);

static struct platform_driver histb_spacc_driver = {
	.probe = histb_spacc_probe,
	.remove = histb_spacc_remove,
	.driver = {
		.name = "histb-spacc",
		.of_match_table = histb_spacc_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(histb_spacc_driver);

MODULE_DESCRIPTION("Hi3798MV310 / GK6323V100C SPACC crypto driver");
MODULE_LICENSE("GPL");
