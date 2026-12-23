// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200 SYMC_V100 (AES/DES/3DES) and HASH_V100 (SHA-1/224/256)
 * hardware cryptographic accelerator driver.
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
#include <linux/bottom_half.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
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

/* ---------------- SYMC_V100 Registers (0xF9A00000) ---------------- */
#define SYMC_IVOUT(id)			(0x0010 + 0x10 * (id))
#define SYMC_KEY(id)			(0x0090 + 0x20 * (id))
#define SYMC_HL_APP_LEN			0x082c

#define SYMC_CH_BASE(id)		(0x1000 + 0x80 * (id))
#define SYMC_CH_IBUF_NUM		0x00
#define SYMC_CH_IBUF_CNT		0x04
#define SYMC_CH_IEMPTY_CNT		0x08
#define SYMC_CH_CTRL			0x10
#define SYMC_CH_SRC_LST_SADDR		0x14
#define SYMC_CH_SRC_LST_RADDR		0x20
#define SYMC_CH_OBUF_NUM		0x3c
#define SYMC_CH_OBUF_CNT		0x40
#define SYMC_CH_OFULL_CNT		0x44
#define SYMC_CH_INT_OCNTCFG		0x48
#define SYMC_CH_DEST_LST_SADDR		0x4c
#define SYMC_CH_DEST_LST_RADDR		0x58

#define SYMC_INT_STATUS			0x1400
#define SYMC_INT_EN			0x1404
#define SYMC_INT_RAW			0x1408
#define SYMC_RD_SMMU_BYPASS		0x1418
#define SYMC_WR_SMMU_BYPASS		0x141c

#define SYMC_CTRL_DECRYPT		BIT(0)
#define SYMC_CTRL_MODE_SHIFT		1
#define SYMC_CTRL_ALG_SHIFT		4
#define SYMC_CTRL_WIDTH_SHIFT		6
#define SYMC_CTRL_KLEN_SHIFT		9
#define SYMC_CTRL_KEY_ADDER_SHIFT	14
#define SYMC_CTRL_WEIGHT_SHIFT		22

#define SYMC_ALG_DES			0
#define SYMC_ALG_3DES			1
#define SYMC_ALG_AES			2

#define SYMC_MODE_ECB			0
#define SYMC_MODE_CBC			1
#define SYMC_MODE_CTR			4

#define SYMC_KLEN_DEFAULT		0 /* AES-128 / DES / 3DES-3KEY */
#define SYMC_KLEN_AES192		1
#define SYMC_KLEN_AES256		2

#define SYMC_NODE_DUMM			BIT(20)
#define SYMC_NODE_IVSET			BIT(21)
#define SYMC_NODE_EOL			BIT(22)

#define SYMC_CHN_ID			1
#define SYMC_RING_DEPTH			16
#define SYMC_BOUNCE_SIZE		SZ_64K

struct symc_v100_entry {
	__le32 phy_addr;
	__le32 flags;
	__le32 length;
	__le32 iv_addr;
};

struct histb_symc_dev {
	struct device *dev;
	void __iomem *base;
	struct crypto_engine *engine;
	struct completion done;
	int irq;
	bool stopping;
	bool faulted;

	struct symc_v100_entry *in_ring;
	dma_addr_t in_ring_dma;
	struct symc_v100_entry *out_ring;
	dma_addr_t out_ring_dma;
	u8 *iv_buf;
	dma_addr_t iv_dma;
	u8 *src_buf;
	dma_addr_t src_dma;
	u8 *dst_buf;
	dma_addr_t dst_dma;
	u32 id_in;
	u32 id_out;
};

struct histb_symc_ctx {
	u8 key[AES_MAX_KEY_SIZE];
	unsigned int keylen;
};

struct histb_symc_reqctx {
	u32 alg;
	u32 mode;
	bool decrypt;
};

static DEFINE_MUTEX(histb_v100_devices_lock);
static struct histb_symc_dev __rcu *g_symc_dev;

static irqreturn_t histb_symc_irq(int irq, void *data)
{
	struct histb_symc_dev *sdev = data;
	u32 status = readl(sdev->base + SYMC_INT_STATUS);
	u32 mask = BIT(8 + SYMC_CHN_ID);

	if (!(status & mask))
		return IRQ_NONE;

	writel(mask, sdev->base + SYMC_INT_RAW);
	complete(&sdev->done);
	return IRQ_HANDLED;
}

static int histb_symc_run_chunk(struct histb_symc_dev *sdev,
				const struct histb_symc_ctx *ctx,
				u32 alg, u32 mode, bool decrypt,
				u8 *iv, unsigned int ivlen,
				unsigned int len)
{
	void __iomem *ch = sdev->base + SYMC_CH_BASE(SYMC_CHN_ID);
	u32 klen_enc = SYMC_KLEN_DEFAULT;
	u32 ctrl, proc, raw;
	unsigned int i;
	int ret;

	if (alg == SYMC_ALG_AES) {
		if (ctx->keylen == AES_KEYSIZE_192)
			klen_enc = SYMC_KLEN_AES192;
		else if (ctx->keylen == AES_KEYSIZE_256)
			klen_enc = SYMC_KLEN_AES256;
	}

	for (i = 0; i < AES_MAX_KEY_SIZE; i += sizeof(u32)) {
		u32 word = i < ctx->keylen ? get_unaligned_le32(ctx->key + i) : 0;

		writel(word, sdev->base + SYMC_KEY(SYMC_CHN_ID) + i);
	}

	ctrl = (decrypt ? SYMC_CTRL_DECRYPT : 0) |
	       (mode << SYMC_CTRL_MODE_SHIFT) |
	       (alg << SYMC_CTRL_ALG_SHIFT) |
	       (klen_enc << SYMC_CTRL_KLEN_SHIFT) |
	       (SYMC_CHN_ID << SYMC_CTRL_KEY_ADDER_SHIFT) |
	       (1U << SYMC_CTRL_WEIGHT_SHIFT);
	writel(ctrl, ch + SYMC_CH_CTRL);

	if (mode != SYMC_MODE_ECB && iv && ivlen) {
		u8 *slot_iv = sdev->iv_buf + sdev->id_in * 16;

		memset(slot_iv, 0, 16);
		memcpy(slot_iv, iv, min_t(unsigned int, ivlen, 16));
	}

	sdev->in_ring[sdev->id_in].phy_addr = cpu_to_le32(lower_32_bits(sdev->src_dma));
	sdev->in_ring[sdev->id_in].length = cpu_to_le32(len);
	sdev->in_ring[sdev->id_in].flags = cpu_to_le32(SYMC_NODE_DUMM | SYMC_NODE_EOL |
		(mode != SYMC_MODE_ECB ? SYMC_NODE_IVSET : 0));

	sdev->out_ring[sdev->id_out].phy_addr = cpu_to_le32(lower_32_bits(sdev->dst_dma));
	sdev->out_ring[sdev->id_out].length = cpu_to_le32(len);
	sdev->out_ring[sdev->id_out].flags = cpu_to_le32(SYMC_NODE_DUMM | SYMC_NODE_EOL);

	sdev->id_in = (sdev->id_in + 1) % SYMC_RING_DEPTH;
	sdev->id_out = (sdev->id_out + 1) % SYMC_RING_DEPTH;

	reinit_completion(&sdev->done);
	writel(BIT(8 + SYMC_CHN_ID), sdev->base + SYMC_INT_RAW);
	writel(SYMC_CHN_ID, sdev->base + SYMC_HL_APP_LEN);
	writel(1, ch + SYMC_CH_INT_OCNTCFG);
	dma_wmb();
	writel(1, ch + SYMC_CH_OBUF_CNT);
	writel(1, ch + SYMC_CH_IBUF_CNT);

	if (sdev->irq > 0) {
		if (!wait_for_completion_timeout(&sdev->done, msecs_to_jiffies(1000))) {
			raw = readl(sdev->base + SYMC_INT_RAW);
			if (!(raw & BIT(8 + SYMC_CHN_ID))) {
				dev_err(sdev->dev, "SYMC timeout raw=%08x raddr=%u/%u\n",
					raw, readl(ch + SYMC_CH_SRC_LST_RADDR),
					readl(ch + SYMC_CH_DEST_LST_RADDR));
				goto timeout;
			}
			writel(BIT(8 + SYMC_CHN_ID), sdev->base + SYMC_INT_RAW);
			synchronize_irq(sdev->irq);
		}
	} else {
		ret = readl_poll_timeout(sdev->base + SYMC_INT_RAW, raw,
					raw & BIT(8 + SYMC_CHN_ID), 10, 500000);
		if (ret)
			goto timeout;
		writel(BIT(8 + SYMC_CHN_ID), sdev->base + SYMC_INT_RAW);
	}
	dma_rmb();

	proc = readl(ch + SYMC_CH_OFULL_CNT);
	if (proc) {
		writel(proc, ch + SYMC_CH_IEMPTY_CNT);
		writel(proc, ch + SYMC_CH_OFULL_CNT);
	}

	if (mode != SYMC_MODE_ECB && iv && ivlen) {
		u32 ivout[4];

		for (i = 0; i < 4; i++)
			ivout[i] = readl(sdev->base + SYMC_IVOUT(SYMC_CHN_ID) + i * 4);
		memcpy(iv, ivout, min_t(unsigned int, ivlen, 16));
	}

	return 0;

timeout:
	/* Do not overwrite descriptors while the timed-out DMA may be active. */
	sdev->faulted = true;
	return -ETIMEDOUT;
}

static int histb_symc_crypt(struct histb_symc_dev *sdev,
			   struct skcipher_request *req)
{
	struct crypto_skcipher *tfm = crypto_skcipher_reqtfm(req);
	struct histb_symc_ctx *ctx = crypto_skcipher_ctx(tfm);
	struct histb_symc_reqctx *rctx = skcipher_request_ctx(req);
	u32 mode = rctx->mode;
	unsigned int bsize = crypto_skcipher_blocksize(tfm);
	unsigned int ivsize = crypto_skcipher_ivsize(tfm);
	unsigned int remaining = req->cryptlen;
	unsigned int offset = 0;
	u8 iv[16] = { 0 };
	int ret = 0;

	if (sdev->faulted)
		return -EIO;
	if (!remaining)
		return 0;
	if (mode != SYMC_MODE_CTR && (remaining % bsize))
		return -EINVAL;

	if (ivsize && req->iv)
		memcpy(iv, req->iv, ivsize);

	while (remaining) {
		unsigned int chunk = min_t(unsigned int, remaining, SYMC_BOUNCE_SIZE);
		unsigned int hw_len = chunk;

		if (READ_ONCE(sdev->stopping))
			return -ESHUTDOWN;
		if (mode == SYMC_MODE_CTR)
			hw_len = ALIGN(chunk, AES_BLOCK_SIZE);

		scatterwalk_map_and_copy(sdev->src_buf, req->src, offset, chunk, 0);
		if (hw_len > chunk)
			memset(sdev->src_buf + chunk, 0, hw_len - chunk);

		ret = histb_symc_run_chunk(sdev, ctx, rctx->alg, mode,
					   rctx->decrypt, iv, ivsize, hw_len);
		if (ret)
			break;

		scatterwalk_map_and_copy(sdev->dst_buf, req->dst, offset, chunk, 1);
		offset += chunk;
		remaining -= chunk;
	}
	if (!ret && ivsize && req->iv)
		memcpy(req->iv, iv, ivsize);

	return ret;
}

static int histb_aes_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct histb_symc_ctx *ctx = crypto_skcipher_ctx(tfm);

	if (keylen != AES_KEYSIZE_128 && keylen != AES_KEYSIZE_192 &&
	    keylen != AES_KEYSIZE_256)
		return -EINVAL;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int histb_des_setkey(struct crypto_skcipher *tfm, const u8 *key,
			    unsigned int keylen)
{
	struct histb_symc_ctx *ctx = crypto_skcipher_ctx(tfm);
	int ret;

	ret = verify_skcipher_des_key(tfm, key);
	if (ret)
		return ret;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int histb_des3_setkey(struct crypto_skcipher *tfm, const u8 *key,
			     unsigned int keylen)
{
	struct histb_symc_ctx *ctx = crypto_skcipher_ctx(tfm);
	int ret;

	ret = verify_skcipher_des3_key(tfm, key);
	if (ret)
		return ret;
	memcpy(ctx->key, key, keylen);
	ctx->keylen = keylen;
	return 0;
}

static int histb_symc_do_request(struct crypto_engine *engine, void *areq)
{
	struct skcipher_request *req = skcipher_request_cast(areq);
	int ret = histb_symc_crypt(engine->priv_data, req);

	local_bh_disable();
	crypto_finalize_skcipher_request(engine, req, ret);
	local_bh_enable();
	return 0;
}

static int histb_symc_submit(struct skcipher_request *req, u32 alg, u32 mode,
			     bool decrypt)
{
	struct histb_symc_reqctx *rctx = skcipher_request_ctx(req);
	struct histb_symc_dev *sdev;
	int ret = -ENODEV;

	rctx->alg = alg;
	rctx->mode = mode;
	rctx->decrypt = decrypt;

	rcu_read_lock();
	sdev = rcu_dereference(g_symc_dev);
	if (sdev)
		ret = crypto_transfer_skcipher_request_to_engine(sdev->engine, req);
	rcu_read_unlock();
	return ret;
}

#define HISTB_SKCIPHER_OPS(name, alg_id, mode_id) \
static int histb_##name##_encrypt(struct skcipher_request *req) \
{ return histb_symc_submit(req, alg_id, mode_id, false); } \
static int histb_##name##_decrypt(struct skcipher_request *req) \
{ return histb_symc_submit(req, alg_id, mode_id, true); }

HISTB_SKCIPHER_OPS(ecb_aes, SYMC_ALG_AES, SYMC_MODE_ECB)
HISTB_SKCIPHER_OPS(cbc_aes, SYMC_ALG_AES, SYMC_MODE_CBC)
HISTB_SKCIPHER_OPS(ctr_aes, SYMC_ALG_AES, SYMC_MODE_CTR)
HISTB_SKCIPHER_OPS(ecb_des, SYMC_ALG_DES, SYMC_MODE_ECB)
HISTB_SKCIPHER_OPS(cbc_des, SYMC_ALG_DES, SYMC_MODE_CBC)
HISTB_SKCIPHER_OPS(ecb_des3, SYMC_ALG_3DES, SYMC_MODE_ECB)
HISTB_SKCIPHER_OPS(cbc_des3, SYMC_ALG_3DES, SYMC_MODE_CBC)

#define HISTB_SKCIPHER_ALG(mode, name, driver, ops, key, min, max, block, iv, chunk) \
	{ \
		.base = { \
			.base.cra_name = mode "(" name ")", \
			.base.cra_driver_name = mode "-" driver "-histb-v100", \
			.base.cra_priority = 300, \
			.base.cra_flags = CRYPTO_ALG_ASYNC, \
			.base.cra_blocksize = block, \
			.base.cra_ctxsize = sizeof(struct histb_symc_ctx), \
			.base.cra_reqsize = sizeof(struct histb_symc_reqctx), \
			.base.cra_module = THIS_MODULE, \
			.min_keysize = min, .max_keysize = max, \
			.ivsize = iv, .chunksize = chunk, \
			.setkey = histb_##key##_setkey, \
			.encrypt = histb_##ops##_encrypt, \
			.decrypt = histb_##ops##_decrypt, \
		}, \
		.op.do_one_request = histb_symc_do_request, \
	}

static struct skcipher_engine_alg histb_symc_algs[] = {
	HISTB_SKCIPHER_ALG("ecb", "aes", "aes", ecb_aes, aes,
			  AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE, 0, 0),
	HISTB_SKCIPHER_ALG("cbc", "aes", "aes", cbc_aes, aes,
			  AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, AES_BLOCK_SIZE, AES_BLOCK_SIZE, 0),
	HISTB_SKCIPHER_ALG("ctr", "aes", "aes", ctr_aes, aes,
			  AES_MIN_KEY_SIZE, AES_MAX_KEY_SIZE, 1, AES_BLOCK_SIZE, AES_BLOCK_SIZE),
	HISTB_SKCIPHER_ALG("ecb", "des", "des", ecb_des, des,
			  DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, 0, 0),
	HISTB_SKCIPHER_ALG("cbc", "des", "des", cbc_des, des,
			  DES_KEY_SIZE, DES_KEY_SIZE, DES_BLOCK_SIZE, DES_BLOCK_SIZE, 0),
	HISTB_SKCIPHER_ALG("ecb", "des3_ede", "des3", ecb_des3, des3,
			  DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE, 0, 0),
	HISTB_SKCIPHER_ALG("cbc", "des3_ede", "des3", cbc_des3, des3,
			  DES3_EDE_KEY_SIZE, DES3_EDE_KEY_SIZE, DES3_EDE_BLOCK_SIZE,
			  DES3_EDE_BLOCK_SIZE, 0),
};

static void histb_symc_stop(struct histb_symc_dev *sdev)
{
	WRITE_ONCE(sdev->stopping, true);
	RCU_INIT_POINTER(g_symc_dev, NULL);
	synchronize_rcu();
	crypto_engine_exit(sdev->engine);
	if (sdev->irq > 0)
		writel(readl(sdev->base + SYMC_INT_EN) & ~BIT(8 + SYMC_CHN_ID),
		       sdev->base + SYMC_INT_EN);
}

static int histb_symc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_symc_dev *sdev;
	struct reset_control *rst;
	struct resource *res;
	struct clk *clk;
	void __iomem *ch;
	unsigned int i;
	int ret;

	guard(mutex)(&histb_v100_devices_lock);
	if (rcu_access_pointer(g_symc_dev))
		return -EBUSY;

	sdev = devm_kzalloc(dev, sizeof(*sdev), GFP_KERNEL);
	if (!sdev)
		return -ENOMEM;
	sdev->dev = dev;
	init_completion(&sdev->done);
	sdev->irq = platform_get_irq_optional(pdev, 0);
	if (sdev->irq == -EPROBE_DEFER)
		return sdev->irq;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < SYMC_WR_SMMU_BYPASS + sizeof(u32))
		return -EINVAL;
	/* Non-exclusive mapping to coexist with HDMI HDCP1.4 on Ch0. */
	sdev->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!sdev->base)
		return -ENOMEM;

	clk = devm_clk_get_optional_enabled(dev, "smmu");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	sdev->in_ring = dmam_alloc_coherent(dev, SYMC_RING_DEPTH * sizeof(*sdev->in_ring),
					    &sdev->in_ring_dma, GFP_KERNEL);
	sdev->out_ring = dmam_alloc_coherent(dev, SYMC_RING_DEPTH * sizeof(*sdev->out_ring),
					     &sdev->out_ring_dma, GFP_KERNEL);
	sdev->iv_buf = dmam_alloc_coherent(dev, SYMC_RING_DEPTH * 16,
					   &sdev->iv_dma, GFP_KERNEL);
	sdev->src_buf = dmam_alloc_coherent(dev, SYMC_BOUNCE_SIZE,
					    &sdev->src_dma, GFP_KERNEL);
	sdev->dst_buf = dmam_alloc_coherent(dev, SYMC_BOUNCE_SIZE,
					    &sdev->dst_dma, GFP_KERNEL);
	if (!sdev->in_ring || !sdev->out_ring || !sdev->iv_buf ||
	    !sdev->src_buf || !sdev->dst_buf)
		return -ENOMEM;

	rst = devm_reset_control_get_optional_shared_deasserted(dev, "smmu");
	if (IS_ERR(rst))
		return PTR_ERR(rst);
	rst = devm_reset_control_get_optional_shared_deasserted(dev, "cipher");
	if (IS_ERR(rst))
		return PTR_ERR(rst);

	for (i = 0; i < SYMC_RING_DEPTH; i++)
		sdev->in_ring[i].iv_addr = cpu_to_le32(lower_32_bits(sdev->iv_dma + i * 16));

	/* Only channel 1 uses this driver's coherent DMA addresses. */
	writel(readl(sdev->base + SYMC_RD_SMMU_BYPASS) | BIT(SYMC_CHN_ID - 1),
	       sdev->base + SYMC_RD_SMMU_BYPASS);
	writel(readl(sdev->base + SYMC_WR_SMMU_BYPASS) | BIT(SYMC_CHN_ID - 1),
	       sdev->base + SYMC_WR_SMMU_BYPASS);

	ch = sdev->base + SYMC_CH_BASE(SYMC_CHN_ID);
	writel(SYMC_RING_DEPTH, ch + SYMC_CH_IBUF_NUM);
	writel(SYMC_RING_DEPTH, ch + SYMC_CH_OBUF_NUM);
	writel(lower_32_bits(sdev->in_ring_dma), ch + SYMC_CH_SRC_LST_SADDR);
	writel(lower_32_bits(sdev->out_ring_dma), ch + SYMC_CH_DEST_LST_SADDR);
	sdev->id_in = readl(ch + SYMC_CH_SRC_LST_RADDR) % SYMC_RING_DEPTH;
	sdev->id_out = readl(ch + SYMC_CH_DEST_LST_RADDR) % SYMC_RING_DEPTH;

	sdev->engine = crypto_engine_alloc_init(dev, false);
	if (!sdev->engine)
		return -ENOMEM;
	sdev->engine->priv_data = sdev;
	ret = crypto_engine_start(sdev->engine);
	if (ret) {
		crypto_engine_exit(sdev->engine);
		return ret;
	}

	if (sdev->irq > 0) {
		ret = devm_request_irq(dev, sdev->irq, histb_symc_irq,
				       IRQF_SHARED, dev_name(dev), sdev);
		if (ret) {
			dev_warn(dev, "IRQ %d request failed (%d), using polling\n",
				 sdev->irq, ret);
			sdev->irq = 0;
		} else {
			writel(BIT(8 + SYMC_CHN_ID), sdev->base + SYMC_INT_RAW);
			writel(readl(sdev->base + SYMC_INT_EN) |
			       BIT(8 + SYMC_CHN_ID) | BIT(31),
			       sdev->base + SYMC_INT_EN);
		}
	}

	platform_set_drvdata(pdev, sdev);
	rcu_assign_pointer(g_symc_dev, sdev);

	ret = crypto_engine_register_skciphers(histb_symc_algs,
					       ARRAY_SIZE(histb_symc_algs));
	if (ret) {
		histb_symc_stop(sdev);
		return ret;
	}

	dev_info(dev, "Hi3798CV200 SYMC_V100 initialized (irq=%d)\n", sdev->irq);
	return 0;
}

static void histb_symc_remove(struct platform_device *pdev)
{
	struct histb_symc_dev *sdev = platform_get_drvdata(pdev);

	guard(mutex)(&histb_v100_devices_lock);
	histb_symc_stop(sdev);
	crypto_engine_unregister_skciphers(histb_symc_algs,
					   ARRAY_SIZE(histb_symc_algs));
}

/* ---------------- HASH_V100 Registers (0xF9A20000) ---------------- */
#define HASH_TOTALLEN_LOW		0x00
#define HASH_TOTALLEN_HIGH		0x04
#define HASH_STATUS			0x08
#define HASH_CTRL			0x0c
#define HASH_START			0x10
#define HASH_DMA_START_ADDR		0x14
#define HASH_DMA_LEN			0x18
#define HASH_OUT(i)			(0x30 + 4 * (i))
#define HASH_INIT_UPDATE(i)		(0x90 + 4 * (i))

#define HASH_STAT_HASH_RDY		BIT(0)
#define HASH_STAT_REC_RDY		BIT(3)
#define HASH_STAT_LEN_ERR		BIT(6)

#define HASH_CTRL_SMALL_ENDIAN		BIT(5)
#define HASH_CTRL_INIT_UPDATE		BIT(6)
#define HASH_CTRL_SHA1			(HASH_CTRL_SMALL_ENDIAN | HASH_CTRL_INIT_UPDATE)
#define HASH_CTRL_SHA256		(HASH_CTRL_SHA1 | BIT(1))

#define HASH_BLOCK_SIZE			64
#define HASH_BOUNCE_SIZE		SZ_64K

struct histb_hash_dev {
	void __iomem *base;
	struct crypto_engine *engine;
	bool stopping;
	bool faulted;
	u8 *buf;
	dma_addr_t buf_dma;
};

enum histb_hash_op {
	HISTB_HASH_UPDATE,
	HISTB_HASH_FINAL,
	HISTB_HASH_FINUP,
};

struct histb_hash_reqctx {
	u32 state[8]; /* Host-order H0..H7 for INIT_UPDATE */
	u64 total_bytes;
	u8 tail[HASH_BLOCK_SIZE];
	unsigned int tail_len;
	u32 ctrl;
	unsigned int digest_words;
	enum histb_hash_op op;
};

static struct histb_hash_dev __rcu *g_hash_dev;

static int histb_hash_compress(struct histb_hash_dev *hdev,
			       struct histb_hash_reqctx *rctx,
			       unsigned int len)
{
	u32 st;
	unsigned int i;
	int ret;

	ret = readl_poll_timeout(hdev->base + HASH_STATUS, st,
				 st & HASH_STAT_HASH_RDY, 10, 200000);
	if (ret)
		goto timeout;

	writel(rctx->ctrl, hdev->base + HASH_CTRL);
	for (i = 0; i < 8; i++)
		writel(rctx->state[i], hdev->base + HASH_INIT_UPDATE(i));
	writel(len, hdev->base + HASH_TOTALLEN_LOW);
	writel(0, hdev->base + HASH_TOTALLEN_HIGH);
	writel(1, hdev->base + HASH_START);
	writel(lower_32_bits(hdev->buf_dma), hdev->base + HASH_DMA_START_ADDR);
	dma_wmb();
	writel(len, hdev->base + HASH_DMA_LEN);

	ret = readl_poll_timeout(hdev->base + HASH_STATUS, st,
				 st & HASH_STAT_REC_RDY, 10, 500000);
	if (ret)
		goto timeout;
	if (st & HASH_STAT_LEN_ERR)
		return -EIO;

	for (i = 0; i < 8; i++)
		rctx->state[i] = swab32(readl(hdev->base + HASH_OUT(i)));
	return 0;

timeout:
	hdev->faulted = true;
	return ret;
}

static int histb_hash_init_common(struct ahash_request *req, u32 ctrl,
				  const u32 *iv, unsigned int state_words,
				  unsigned int digest_words)
{
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);

	memset(rctx, 0, sizeof(*rctx));
	memcpy(rctx->state, iv, state_words * sizeof(u32));
	rctx->ctrl = ctrl;
	rctx->digest_words = digest_words;
	return 0;
}

static int histb_sha1_init(struct ahash_request *req)
{
	static const u32 iv[5] = {
		SHA1_H0, SHA1_H1, SHA1_H2, SHA1_H3, SHA1_H4
	};
	return histb_hash_init_common(req, HASH_CTRL_SHA1, iv, ARRAY_SIZE(iv), 5);
}

static int histb_sha224_init(struct ahash_request *req)
{
	static const u32 iv[8] = {
		SHA224_H0, SHA224_H1, SHA224_H2, SHA224_H3,
		SHA224_H4, SHA224_H5, SHA224_H6, SHA224_H7
	};
	return histb_hash_init_common(req, HASH_CTRL_SHA256, iv, ARRAY_SIZE(iv), 7);
}

static int histb_sha256_init(struct ahash_request *req)
{
	static const u32 iv[8] = {
		SHA256_H0, SHA256_H1, SHA256_H2, SHA256_H3,
		SHA256_H4, SHA256_H5, SHA256_H6, SHA256_H7
	};
	return histb_hash_init_common(req, HASH_CTRL_SHA256, iv, ARRAY_SIZE(iv), 8);
}

static void histb_hash_copy(struct ahash_request *req, void *dst,
			    unsigned int offset, unsigned int len)
{
	if (ahash_request_isvirt(req))
		memcpy(dst, req->svirt + offset, len);
	else
		scatterwalk_map_and_copy(dst, req->src, offset, len, 0);
}

static int histb_hash_update(struct histb_hash_dev *hdev, struct ahash_request *req)
{
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);
	unsigned int remaining = req->nbytes;
	unsigned int offset = 0;
	int ret = 0;

	if (!remaining)
		return 0;

	rctx->total_bytes += remaining;

	if (remaining < HASH_BLOCK_SIZE - rctx->tail_len) {
		histb_hash_copy(req, rctx->tail + rctx->tail_len, 0, remaining);
		rctx->tail_len += remaining;
		return 0;
	}

	while (remaining >= HASH_BLOCK_SIZE - rctx->tail_len) {
		unsigned int take = min_t(unsigned int,
					  HASH_BOUNCE_SIZE - rctx->tail_len,
					  remaining);
		unsigned int total = rctx->tail_len + take;
		unsigned int blocks = round_down(total, HASH_BLOCK_SIZE);
		unsigned int from_src = blocks - rctx->tail_len;

		if (READ_ONCE(hdev->stopping))
			return -ESHUTDOWN;
		if (rctx->tail_len)
			memcpy(hdev->buf, rctx->tail, rctx->tail_len);
		histb_hash_copy(req, hdev->buf + rctx->tail_len, offset, from_src);
		rctx->tail_len = 0;
		offset += from_src;
		remaining -= from_src;

		ret = histb_hash_compress(hdev, rctx, blocks);
		if (ret)
			break;
	}
	if (!ret && remaining) {
		histb_hash_copy(req, rctx->tail, offset, remaining);
		rctx->tail_len = remaining;
	}
	return ret;
}

static int histb_hash_final(struct histb_hash_dev *hdev, struct ahash_request *req)
{
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);
	unsigned int pad_len;
	unsigned int i;
	int ret;

	pad_len = (rctx->tail_len + 9 <= HASH_BLOCK_SIZE) ?
		  HASH_BLOCK_SIZE : HASH_BLOCK_SIZE * 2;

	memcpy(hdev->buf, rctx->tail, rctx->tail_len);
	hdev->buf[rctx->tail_len] = 0x80;
	memset(hdev->buf + rctx->tail_len + 1, 0, pad_len - rctx->tail_len - 9);
	put_unaligned_be64(rctx->total_bytes << 3, hdev->buf + pad_len - 8);
	ret = histb_hash_compress(hdev, rctx, pad_len);
	if (!ret) {
		for (i = 0; i < rctx->digest_words; i++)
			put_unaligned_be32(rctx->state[i], req->result + i * sizeof(u32));
	}
	return ret;
}

static int histb_hash_do_request(struct crypto_engine *engine, void *areq)
{
	struct histb_hash_dev *hdev = engine->priv_data;
	struct ahash_request *req = ahash_request_cast(areq);
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);
	int ret = 0;

	if (READ_ONCE(hdev->stopping))
		ret = -ESHUTDOWN;
	else if (hdev->faulted)
		ret = -EIO;
	else if (rctx->op != HISTB_HASH_FINAL)
		ret = histb_hash_update(hdev, req);
	if (!ret && rctx->op != HISTB_HASH_UPDATE)
		ret = histb_hash_final(hdev, req);

	local_bh_disable();
	crypto_finalize_hash_request(engine, req, ret);
	local_bh_enable();
	return 0;
}

static int histb_hash_submit(struct ahash_request *req, enum histb_hash_op op)
{
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);
	struct histb_hash_dev *hdev;
	int ret = -ENODEV;

	rctx->op = op;
	rcu_read_lock();
	hdev = rcu_dereference(g_hash_dev);
	if (hdev)
		ret = crypto_transfer_hash_request_to_engine(hdev->engine, req);
	rcu_read_unlock();
	return ret;
}

static int histb_hash_queue_update(struct ahash_request *req)
{
	return histb_hash_submit(req, HISTB_HASH_UPDATE);
}

static int histb_hash_queue_final(struct ahash_request *req)
{
	return histb_hash_submit(req, HISTB_HASH_FINAL);
}

static int histb_hash_queue_finup(struct ahash_request *req)
{
	return histb_hash_submit(req, HISTB_HASH_FINUP);
}

static int histb_hash_digest(struct ahash_request *req)
{
	int ret = crypto_ahash_init(req);

	return ret ? ret : histb_hash_queue_finup(req);
}

/* Use the same serialized state as the synchronous SHA fallback. */
struct histb_hash_layout {
	unsigned int state_bytes;
	unsigned int count_offset;
	unsigned int buf_offset;
	unsigned int partial_offset;
};

static struct histb_hash_layout histb_hash_layout(unsigned int digestsize)
{
	if (digestsize == SHA1_DIGEST_SIZE)
		return (struct histb_hash_layout) {
			SHA1_DIGEST_SIZE, offsetof(struct sha1_ctx, bytecount),
			offsetof(struct sha1_ctx, buf), sizeof(struct sha1_ctx),
		};
	return (struct histb_hash_layout) {
		SHA256_DIGEST_SIZE, offsetof(struct __sha256_ctx, bytecount),
		offsetof(struct __sha256_ctx, buf), sizeof(struct __sha256_ctx),
	};
}

static int histb_hash_export_state(struct ahash_request *req, void *out, bool core)
{
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);
	struct histb_hash_layout layout =
		histb_hash_layout(crypto_ahash_digestsize(crypto_ahash_reqtfm(req)));
	u8 *p = out;

	memset(p, 0, core ? layout.buf_offset : layout.partial_offset + 1);
	memcpy(p, rctx->state, layout.state_bytes);
	put_unaligned(rctx->total_bytes - rctx->tail_len,
		      (u64 *)(p + layout.count_offset));
	if (!core) {
		memcpy(p + layout.buf_offset, rctx->tail, rctx->tail_len);
		p[layout.partial_offset] = rctx->tail_len;
	}
	return 0;
}

static int histb_hash_import_state(struct ahash_request *req, const void *in, bool core)
{
	struct histb_hash_reqctx *rctx = ahash_request_ctx(req);
	unsigned int digestsize = crypto_ahash_digestsize(crypto_ahash_reqtfm(req));
	struct histb_hash_layout layout = histb_hash_layout(digestsize);
	const u8 *p = in;
	unsigned int partial = core ? 0 : p[layout.partial_offset];

	if (partial >= HASH_BLOCK_SIZE)
		return -EINVAL;
	memcpy(rctx->state, p, layout.state_bytes);
	if (digestsize == SHA1_DIGEST_SIZE)
		memset(rctx->state + 5, 0, sizeof(rctx->state) - SHA1_DIGEST_SIZE);
	rctx->total_bytes = get_unaligned((const u64 *)(p + layout.count_offset)) + partial;
	if (partial)
		memcpy(rctx->tail, p + layout.buf_offset, partial);
	rctx->tail_len = partial;
	rctx->ctrl = digestsize == SHA1_DIGEST_SIZE ? HASH_CTRL_SHA1 : HASH_CTRL_SHA256;
	rctx->digest_words = digestsize / sizeof(u32);
	return 0;
}

static int histb_hash_export(struct ahash_request *req, void *out)
{
	return histb_hash_export_state(req, out, false);
}

static int histb_hash_import(struct ahash_request *req, const void *in)
{
	return histb_hash_import_state(req, in, false);
}

static int histb_hash_export_core(struct ahash_request *req, void *out)
{
	return histb_hash_export_state(req, out, true);
}

static int histb_hash_import_core(struct ahash_request *req, const void *in)
{
	return histb_hash_import_state(req, in, true);
}

#define HISTB_HASH_ALG(name, init_fn, dsize, bsize, state_type) \
	{ \
		.base = { \
			.init = init_fn, \
			.update = histb_hash_queue_update, \
			.final = histb_hash_queue_final, \
			.finup = histb_hash_queue_finup, \
			.digest = histb_hash_digest, \
			.export = histb_hash_export, \
			.import = histb_hash_import, \
			.export_core = histb_hash_export_core, \
			.import_core = histb_hash_import_core, \
			.halg.digestsize = dsize, \
			.halg.statesize = sizeof(state_type) + 1, \
			.halg.base = { \
				.cra_name = name, \
				.cra_driver_name = name "-histb-v100", \
				.cra_priority = 300, \
				.cra_flags = CRYPTO_ALG_ASYNC | CRYPTO_ALG_REQ_VIRT | \
					     CRYPTO_ALG_NEED_FALLBACK, \
				.cra_blocksize = bsize, \
				.cra_reqsize = sizeof(struct histb_hash_reqctx), \
				.cra_module = THIS_MODULE, \
			}, \
		}, \
		.op.do_one_request = histb_hash_do_request, \
	}

static struct ahash_engine_alg histb_hash_algs[] = {
	HISTB_HASH_ALG("sha1", histb_sha1_init, SHA1_DIGEST_SIZE, SHA1_BLOCK_SIZE,
		       struct sha1_ctx),
	HISTB_HASH_ALG("sha224", histb_sha224_init, SHA224_DIGEST_SIZE, SHA224_BLOCK_SIZE,
		       struct __sha256_ctx),
	HISTB_HASH_ALG("sha256", histb_sha256_init, SHA256_DIGEST_SIZE, SHA256_BLOCK_SIZE,
		       struct __sha256_ctx),
};

static void histb_hash_reset(void *data)
{
	reset_control_assert(data);
}

static void histb_hash_stop(struct histb_hash_dev *hdev)
{
	WRITE_ONCE(hdev->stopping, true);
	RCU_INIT_POINTER(g_hash_dev, NULL);
	synchronize_rcu();
	crypto_engine_exit(hdev->engine);
}

static int histb_hash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_hash_dev *hdev;
	struct reset_control *rst;
	struct resource *res;
	struct clk *clk;
	u32 st;
	int ret;

	guard(mutex)(&histb_v100_devices_lock);
	if (rcu_access_pointer(g_hash_dev))
		return -EBUSY;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < HASH_INIT_UPDATE(7) + sizeof(u32))
		return -EINVAL;

	hdev = devm_kzalloc(dev, sizeof(*hdev), GFP_KERNEL);
	if (!hdev)
		return -ENOMEM;

	hdev->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(hdev->base))
		return PTR_ERR(hdev->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	hdev->buf = dmam_alloc_coherent(dev, HASH_BOUNCE_SIZE, &hdev->buf_dma, GFP_KERNEL);
	if (!hdev->buf)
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
		ret = devm_add_action_or_reset(dev, histb_hash_reset, rst);
		if (ret)
			return ret;
	}

	ret = readl_poll_timeout(hdev->base + HASH_STATUS, st,
				 st & HASH_STAT_HASH_RDY, 10, 200000);
	if (ret)
		return dev_err_probe(dev, ret, "HASH_V100 not ready (status=0x%x)\n", st);

	hdev->engine = crypto_engine_alloc_init(dev, false);
	if (!hdev->engine)
		return -ENOMEM;
	hdev->engine->priv_data = hdev;
	ret = crypto_engine_start(hdev->engine);
	if (ret) {
		crypto_engine_exit(hdev->engine);
		return ret;
	}

	platform_set_drvdata(pdev, hdev);
	rcu_assign_pointer(g_hash_dev, hdev);

	ret = crypto_engine_register_ahashes(histb_hash_algs, ARRAY_SIZE(histb_hash_algs));
	if (ret) {
		histb_hash_stop(hdev);
		return ret;
	}

	dev_info(dev, "Hi3798CV200 HASH_V100 initialized (status=0x%x)\n", st);
	return 0;
}

static void histb_hash_remove(struct platform_device *pdev)
{
	struct histb_hash_dev *hdev = platform_get_drvdata(pdev);

	guard(mutex)(&histb_v100_devices_lock);
	histb_hash_stop(hdev);
	crypto_engine_unregister_ahashes(histb_hash_algs, ARRAY_SIZE(histb_hash_algs));
}

static const struct of_device_id histb_symc_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-symc" },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_symc_match);

static struct platform_driver histb_symc_driver = {
	.probe = histb_symc_probe,
	.remove = histb_symc_remove,
	.driver = {
		.name = "histb-symc-v100",
		.of_match_table = histb_symc_match,
		.suppress_bind_attrs = true,
	},
};

static const struct of_device_id histb_hash_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-hash" },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_hash_match);

static struct platform_driver histb_hash_driver = {
	.probe = histb_hash_probe,
	.remove = histb_hash_remove,
	.driver = {
		.name = "histb-hash-v100",
		.of_match_table = histb_hash_match,
		.suppress_bind_attrs = true,
	},
};

static int __init histb_crypto_v100_init(void)
{
	int ret;

	ret = platform_driver_register(&histb_symc_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&histb_hash_driver);
	if (ret)
		platform_driver_unregister(&histb_symc_driver);
	return ret;
}

static void __exit histb_crypto_v100_exit(void)
{
	platform_driver_unregister(&histb_hash_driver);
	platform_driver_unregister(&histb_symc_driver);
}

module_init(histb_crypto_v100_init);
module_exit(histb_crypto_v100_exit);

MODULE_DESCRIPTION("HiSilicon Hi3798CV200 SYMC_V100 and HASH_V100 crypto driver");
MODULE_LICENSE("GPL");
