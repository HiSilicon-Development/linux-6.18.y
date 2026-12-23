// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798 / Goke GK6323 2D engine, single-source DMA blit.
 *
 * CV200 uses the TDE V1 AQ format. MV310 uses the V3 register-image
 * format in the SDK's tde_v2_0 HAL; the GK6323 factory TDE uses that same
 * layout. On V3 the TDE and GFX2D compositor share one command engine.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#define TDE_V1_RESET		0x0804
#define TDE_V1_START		0x0808
#define TDE_V1_STATUS		0x0814
#define TDE_V1_IRQ		0x0818
#define TDE_V1_AQ_CTRL		0x082c
#define TDE_V1_AQ_ENABLE	BIT(24)
#define TDE_V1_AQ_RESUME_LINE	BIT(22)
#define TDE_V1_AQ_NEXT		0x0830
#define TDE_V1_AQ_UPDATE_LO	0x0834
#define TDE_V1_BUS_LIMITER	0x0844
#define TDE_V1_AQ_UPDATE_HI	0x085c
#define TDE_V1_REQ_THRESHOLD	0x0868
#define TDE_V1_AXI_ID		0x086c
#define TDE_V1_IRQ_NODE		BIT(17)
#define TDE_V1_IRQ_ERROR	BIT(31)
#define TDE_V1_IRQ_CLEAR	0x800f001f

#define TDE_V3_AQ_NEXT		0x04fc
#define TDE_V3_START		0x0500
#define TDE_V3_IRQ		0x0504
#define TDE_V3_IRQ_ACK		0x0508
#define TDE_V3_MISC		0x0514
#define TDE_V3_OUTSTANDING	0x0600
#define TDE_V3_STATUS		0x4000
#define TDE_V3_IRQ_NODE		BIT(0)
#define TDE_V3_IRQ_TIMEOUT	BIT(1)
#define TDE_V3_IRQ_BUS		BIT(2)
#define TDE_V3_IRQ_MASK		GENMASK(2, 0)
#define TDE_V3_RESET_STATUS	0x174
#define TDE_V3_RESET_DONE	BIT(5)

#define TDE_BUSY		BIT(0)
#define TDE_TIMEOUT_MS		250
#define TDE_MAX_DIM		4095U

/*
 * The V1 AQ updates 42 consecutive words, followed by a zero next-node
 * address and two zero update masks. V3 fetches a full register image
 * through the 0x4f8 interrupt mask, followed by a zero next-node address.
 */
#define TDE_NODE_HEAD		16
#define TDE_NODE_TAIL		12
#define TDE_V1_NODE_SIZE	(42 * sizeof(u32))
#define TDE_V3_NODE_SIZE	0x4fc
#define TDE_V1_NODE_INS		0x00
#define TDE_V1_NODE_SRC_ADDR	0x04
#define TDE_V1_NODE_SRC_TYPE	0x08
#define TDE_V1_NODE_SRC_XY	0x0c
#define TDE_V1_NODE_DST_ADDR	0x28
#define TDE_V1_NODE_DST_TYPE	0x2c
#define TDE_V1_NODE_SIZE_XY	0x34
#define TDE_V1_INS_QUICK_COPY	5
#define TDE_V1_INS_CAS_PROT	BIT(10)
#define TDE_V1_INS_NODE_IRQ	BIT(21)
#define TDE_V1_INS_LIST_IRQ	BIT(22)
#define TDE_V1_TYPE_ALPHA_255	BIT(21)
#define TDE_V1_TYPE_BYPASS	BIT(31)
#define TDE_V1_ALPHA_THRESHOLD	0xf000f000

#define TDE_V3_NODE_SRC_CTRL	0x000
#define TDE_V3_NODE_SRC_ADDR	0x004
#define TDE_V3_NODE_SRC_STRIDE	0x00c
#define TDE_V3_NODE_SRC_SIZE	0x014
#define TDE_V3_NODE_DST_CTRL	0x1c0
#define TDE_V3_NODE_DST_ADDR	0x1c4
#define TDE_V3_NODE_DST_STRIDE	0x1cc
#define TDE_V3_NODE_DST_SIZE	0x1d4
#define TDE_V3_NODE_DST_ALPHA	0x1d8
#define TDE_V3_NODE_MMU		0x1fc
#define TDE_V3_NODE_IRQ_MASK	0x4f8
#define TDE_V3_SRC_DMA		BIT(29)
#define TDE_V3_SRC_ENABLE	BIT(31)
#define TDE_V3_DST_BYPASS	BIT(28)
#define TDE_V3_DST_ENABLE	BIT(31)
#define TDE_V3_SRC_BYPASS	BIT(0)
#define TDE_V3_MMU_PROT		0xffff0000

struct tde_fmt {
	u32 fourcc;
	u8 cpp;
	u8 v1_fmt;
	u8 v3_fmt;
};

static const struct tde_fmt tde_formats[] = {
	{ V4L2_PIX_FMT_ABGR32, 4, 7, 0 }, /* Little-endian ARGB words. */
	{ V4L2_PIX_FMT_RGB565, 2, 2, 8 },
};

struct tde_dev {
	struct device *dev;
	void __iomem *regs;
	struct regmap *crg;
	struct clk_bulk_data clocks[2];
	unsigned int num_clocks;
	struct reset_control *core_reset;
	struct reset_control *smmu_reset;
	bool v3;
	int irq;
	u32 irq_status;
	struct completion done;
	__le32 *node;
	dma_addr_t node_dma;
	struct mutex lock;
	struct list_head contexts;
	struct v4l2_device v4l2;
	struct video_device video;
	struct v4l2_m2m_dev *m2m;
	bool removing;
};

struct tde_ctx {
	struct tde_dev *tde;
	struct v4l2_fh fh;
	struct list_head list;
	struct work_struct work;
	const struct tde_fmt *fmt;
	struct v4l2_pix_format src;
	struct v4l2_pix_format dst;
	struct v4l2_rect crop;
	u32 sequence[2];
};

static int tde_assert_core(struct tde_dev *tde)
{
	u32 val;
	int ret;

	ret = reset_control_assert(tde->core_reset);
	if (ret)
		return ret;
	if (!tde->v3) {
		udelay(2);
		return 0;
	}
	return regmap_read_poll_timeout(tde->crg, TDE_V3_RESET_STATUS, val,
					val & TDE_V3_RESET_DONE, 1, 1000);
}

static int tde_power_on(struct tde_dev *tde)
{
	int ret;

	ret = clk_bulk_prepare_enable(tde->num_clocks, tde->clocks);
	if (ret)
		return ret;
	ret = tde_assert_core(tde);
	if (ret)
		goto disable;
	ret = reset_control_deassert(tde->core_reset);
	if (ret)
		goto disable;
	ret = reset_control_deassert(tde->smmu_reset);
	if (!ret)
		return 0;
	reset_control_assert(tde->core_reset);
disable:
	clk_bulk_disable_unprepare(tde->num_clocks, tde->clocks);
	return ret;
}

static void tde_node_write(struct tde_dev *tde, unsigned int offset, u32 value)
{
	tde->node[offset / sizeof(*tde->node)] = cpu_to_le32(value);
}

static void tde_setup_v1(struct tde_ctx *ctx, u32 src, u32 dst)
{
	struct tde_dev *tde = ctx->tde;
	u32 type = (ctx->fmt->v1_fmt << 16) | TDE_V1_TYPE_ALPHA_255 |
		   TDE_V1_TYPE_BYPASS;

	tde_node_write(tde, TDE_V1_NODE_INS, TDE_V1_INS_QUICK_COPY |
		       TDE_V1_INS_CAS_PROT | TDE_V1_INS_NODE_IRQ | TDE_V1_INS_LIST_IRQ);
	tde_node_write(tde, TDE_V1_NODE_SRC_ADDR, src);
	tde_node_write(tde, TDE_V1_NODE_SRC_TYPE, type | ctx->src.bytesperline);
	tde_node_write(tde, TDE_V1_NODE_SRC_XY, ctx->crop.left | (ctx->crop.top << 16));
	tde_node_write(tde, TDE_V1_NODE_DST_ADDR, dst);
	tde_node_write(tde, TDE_V1_NODE_DST_TYPE, type | ctx->dst.bytesperline);
	tde_node_write(tde, TDE_V1_NODE_SIZE_XY, TDE_V1_ALPHA_THRESHOLD |
		       ctx->dst.width | (ctx->dst.height << 16));

	writel(U32_MAX, tde->regs + TDE_V1_RESET);
	writel(TDE_V1_IRQ_CLEAR, tde->regs + TDE_V1_IRQ);
	writel(0x01fef7cf, tde->regs + TDE_V1_REQ_THRESHOLD);
	writel(0x80770000, tde->regs + TDE_V1_BUS_LIMITER);
	writel(0, tde->regs + TDE_V1_AQ_NEXT);
	writel(TDE_V1_AQ_ENABLE | TDE_V1_AQ_RESUME_LINE, tde->regs + TDE_V1_AQ_CTRL);
	writel(0x3010, tde->regs + TDE_V1_AXI_ID);
	writel(U32_MAX, tde->regs + TDE_V1_AQ_UPDATE_LO);
	writel(0x3ff, tde->regs + TDE_V1_AQ_UPDATE_HI);
	dma_wmb();
	writel(lower_32_bits(tde->node_dma), tde->regs + TDE_V1_AQ_NEXT);
}

static void tde_setup_v3(struct tde_ctx *ctx, u32 src, u32 dst)
{
	struct tde_dev *tde = ctx->tde;
	u32 size = (ctx->dst.width - 1) | ((ctx->dst.height - 1) << 16);

	src += ctx->crop.top * ctx->src.bytesperline + ctx->crop.left * ctx->fmt->cpp;
	tde_node_write(tde, TDE_V3_NODE_SRC_CTRL, ctx->fmt->v3_fmt |
		       TDE_V3_SRC_DMA | TDE_V3_SRC_ENABLE);
	tde_node_write(tde, TDE_V3_NODE_SRC_ADDR, src);
	tde_node_write(tde, TDE_V3_NODE_SRC_STRIDE, ctx->src.bytesperline);
	tde_node_write(tde, TDE_V3_NODE_SRC_SIZE, size);
	tde_node_write(tde, TDE_V3_NODE_DST_CTRL, ctx->fmt->v3_fmt |
		       TDE_V3_DST_BYPASS | TDE_V3_DST_ENABLE);
	tde_node_write(tde, TDE_V3_NODE_DST_ADDR, dst);
	tde_node_write(tde, TDE_V3_NODE_DST_STRIDE, ctx->dst.bytesperline);
	tde_node_write(tde, TDE_V3_NODE_DST_SIZE, size);
	tde_node_write(tde, TDE_V3_NODE_DST_ALPHA, 0xff);
	tde_node_write(tde, TDE_V3_NODE_MMU, TDE_V3_MMU_PROT | TDE_V3_SRC_BYPASS);
	tde_node_write(tde, TDE_V3_NODE_IRQ_MASK, TDE_V3_IRQ_MASK);

	writel(TDE_V3_IRQ_MASK, tde->regs + TDE_V3_IRQ_ACK);
	writel(0, tde->regs + TDE_V3_AQ_NEXT);
	writel(0x03006466, tde->regs + TDE_V3_MISC);
	writel(0x66, tde->regs + TDE_V3_OUTSTANDING);
	dma_wmb();
	writel(lower_32_bits(tde->node_dma), tde->regs + TDE_V3_AQ_NEXT);
}

static irqreturn_t tde_irq(int irq, void *priv)
{
	struct tde_dev *tde = priv;
	u32 status;

	if (tde->v3) {
		status = readl(tde->regs + TDE_V3_IRQ) & TDE_V3_IRQ_MASK;
		if (!status)
			return IRQ_NONE;
		writel(status, tde->regs + TDE_V3_IRQ_ACK);
	} else {
		status = readl(tde->regs + TDE_V1_IRQ) & TDE_V1_IRQ_CLEAR;
		if (!status)
			return IRQ_NONE;
		writel(status, tde->regs + TDE_V1_IRQ);
	}
	tde->irq_status |= status;
	/* A V1 list event alone need not signal completion of the node. */
	if (tde->irq_status & (tde->v3 ? TDE_V3_IRQ_MASK :
			       TDE_V1_IRQ_NODE | TDE_V1_IRQ_ERROR))
		complete(&tde->done);
	return IRQ_HANDLED;
}

static int tde_blit(struct tde_ctx *ctx, u32 src, u32 dst)
{
	struct tde_dev *tde = ctx->tde;
	unsigned int status_reg = tde->v3 ? TDE_V3_STATUS : TDE_V1_STATUS;
	u32 errs = tde->v3 ? TDE_V3_IRQ_TIMEOUT | TDE_V3_IRQ_BUS : TDE_V1_IRQ_ERROR;
	u32 status;
	int ret, reset_ret;

	ret = tde_power_on(tde);
	if (ret)
		return ret;

	if (tde->v3)
		tde_setup_v3(ctx, src, dst);
	else
		tde_setup_v1(ctx, src, dst);

	reinit_completion(&tde->done);
	tde->irq_status = 0;
	enable_irq(tde->irq);
	writel(1, tde->regs + (tde->v3 ? TDE_V3_START : TDE_V1_START));
	if (!wait_for_completion_timeout(&tde->done, msecs_to_jiffies(TDE_TIMEOUT_MS)))
		ret = -ETIMEDOUT;
	else
		ret = readl_poll_timeout(tde->regs + status_reg, status,
					 !(status & TDE_BUSY), 5, 2000);
	disable_irq(tde->irq);
	if (tde->irq_status & errs)
		ret = -EIO;

	/* Stop the DMA engine before returning buffers, also on error. */
	reset_ret = tde_assert_core(tde);
	reset_control_assert(tde->smmu_reset);
	clk_bulk_disable_unprepare(tde->num_clocks, tde->clocks);
	return reset_ret ?: ret;
}

static void tde_run(struct work_struct *work)
{
	struct tde_ctx *ctx = container_of(work, struct tde_ctx, work);
	struct tde_dev *tde = ctx->tde;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	u64 sa = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	u64 da = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	int ret;

	/* Quick copy does not support arbitrary aliasing of imported surfaces. */
	if (sa < da + ctx->dst.sizeimage && da < sa + ctx->src.sizeimage)
		goto finish;
	ret = tde_blit(ctx, lower_32_bits(sa), lower_32_bits(da));
	if (!ret)
		state = VB2_BUF_STATE_DONE;
	else
		dev_err_ratelimited(tde->dev, "blit failed: %d\n", ret);
finish:
	v4l2_m2m_buf_copy_metadata(src, dst, false);
	src->sequence = ctx->sequence[0]++;
	dst->sequence = ctx->sequence[1]++;
	vb2_set_plane_payload(&dst->vb2_buf, 0,
			      state == VB2_BUF_STATE_DONE ? ctx->dst.sizeimage : 0);
	v4l2_m2m_buf_done_and_job_finish(tde->m2m, m2m, state);
}

static void tde_device_run(void *priv)
{
	struct tde_ctx *ctx = priv;

	queue_work(system_unbound_wq, &ctx->work);
}

static const struct v4l2_m2m_ops tde_m2m_ops = {
	.device_run = tde_device_run,
};

static const struct v4l2_pix_format *tde_queue_format(struct tde_ctx *ctx, u32 type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int tde_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	const struct v4l2_pix_format *fmt = tde_queue_format(vb2_get_drv_priv(q), q->type);

	if (*nplanes)
		return *nplanes == 1 && sizes[0] >= fmt->sizeimage ? 0 : -EINVAL;
	*nplanes = 1;
	sizes[0] = fmt->sizeimage;
	return 0;
}

static int tde_buf_prepare(struct vb2_buffer *buf)
{
	struct tde_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	const struct v4l2_pix_format *fmt = tde_queue_format(ctx, buf->type);
	u64 addr = vb2_dma_contig_plane_dma_addr(buf, 0);

	if (vb2_plane_size(buf, 0) < fmt->sizeimage ||
	    !IS_ALIGNED(addr, ctx->fmt->cpp) || addr + fmt->sizeimage - 1 > U32_MAX)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(buf->type)) {
		if (vb2_get_plane_payload(buf, 0) < fmt->sizeimage)
			return -EINVAL;
		to_vb2_v4l2_buffer(buf)->field = V4L2_FIELD_NONE;
	}
	return 0;
}

static void tde_buf_queue(struct vb2_buffer *buf)
{
	struct tde_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(buf));
}

static int tde_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct tde_ctx *ctx = vb2_get_drv_priv(q);

	ctx->sequence[!V4L2_TYPE_IS_OUTPUT(q->type)] = 0;
	return 0;
}

static void tde_stop_streaming(struct vb2_queue *q)
{
	struct tde_ctx *ctx = vb2_get_drv_priv(q);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *buf;

	while ((buf = V4L2_TYPE_IS_OUTPUT(q->type) ? v4l2_m2m_src_buf_remove(m2m) :
						   v4l2_m2m_dst_buf_remove(m2m)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops tde_qops = {
	.queue_setup = tde_queue_setup,
	.buf_prepare = tde_buf_prepare,
	.buf_queue = tde_buf_queue,
	.start_streaming = tde_start_streaming,
	.stop_streaming = tde_stop_streaming,
};

static int tde_init_queue(struct tde_ctx *ctx, struct vb2_queue *q, u32 type)
{
	q->type = type;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = ctx;
	q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	q->ops = &tde_qops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &ctx->tde->lock;
	q->dev = ctx->tde->dev;
	return vb2_queue_init(q);
}

static int tde_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	int ret;

	ret = tde_init_queue(priv, src, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	return ret ?: tde_init_queue(priv, dst, V4L2_BUF_TYPE_VIDEO_CAPTURE);
}

static const struct tde_fmt *tde_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(tde_formats); i++)
		if (tde_formats[i].fourcc == fourcc)
			return &tde_formats[i];
	return &tde_formats[0];
}

static void tde_stride(struct v4l2_pix_format *pix, unsigned int cpp)
{
	pix->bytesperline = ALIGN(clamp(pix->bytesperline, pix->width * cpp,
					 round_down(U16_MAX, cpp)), cpp);
	pix->sizeimage = pix->bytesperline * pix->height;
}

static void tde_format_src(struct v4l2_pix_format *pix, const struct tde_fmt *fmt)
{
	pix->width = clamp(pix->width, 1U, TDE_MAX_DIM);
	pix->height = clamp(pix->height, 1U, TDE_MAX_DIM);
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_SRGB;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->flags = 0;
	pix->priv = 0;
	tde_stride(pix, fmt->cpp);
}

static void tde_format_dst(struct tde_ctx *ctx, struct v4l2_pix_format *pix)
{
	u32 stride = pix->bytesperline;

	*pix = ctx->src;
	pix->width = ctx->crop.width;
	pix->height = ctx->crop.height;
	pix->bytesperline = stride;
	tde_stride(pix, ctx->fmt->cpp);
}

static int tde_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	struct tde_dev *tde = video_drvdata(file);

	strscpy(cap->driver, "histb-tde", sizeof(cap->driver));
	strscpy(cap->card, "HiSTB 2D engine", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", dev_name(tde->dev));
	return 0;
}

static struct tde_ctx *tde_file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct tde_ctx, fh);
}

static int tde_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	struct tde_ctx *ctx = tde_file_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(f->type)) {
		if (f->index)
			return -EINVAL;
		f->pixelformat = ctx->fmt->fourcc;
	} else {
		if (f->index >= ARRAY_SIZE(tde_formats))
			return -EINVAL;
		f->pixelformat = tde_formats[f->index].fourcc;
	}
	return 0;
}

static int tde_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct tde_ctx *ctx = tde_file_ctx(file);

	f->fmt.pix = *tde_queue_format(ctx, f->type);
	return 0;
}

static int tde_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct tde_ctx *ctx = tde_file_ctx(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		tde_format_src(&f->fmt.pix, tde_find_format(f->fmt.pix.pixelformat));
	else
		tde_format_dst(ctx, &f->fmt.pix);
	return 0;
}

static int tde_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct tde_ctx *ctx = tde_file_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)) ||
	    (V4L2_TYPE_IS_OUTPUT(f->type) && vb2_is_busy(v4l2_m2m_get_src_vq(m2m))))
		return -EBUSY;
	tde_try_fmt(file, priv, f);
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->src = f->fmt.pix;
		ctx->fmt = tde_find_format(ctx->src.pixelformat);
		ctx->crop = (struct v4l2_rect){ .width = ctx->src.width, .height = ctx->src.height };
		ctx->dst.bytesperline = 0;
		tde_format_dst(ctx, &ctx->dst);
	} else {
		ctx->dst = f->fmt.pix;
	}
	return 0;
}

static int tde_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct tde_ctx *ctx = tde_file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		s->r = (struct v4l2_rect){ .width = ctx->src.width, .height = ctx->src.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int tde_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct tde_ctx *ctx = tde_file_ctx(file);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	const struct v4l2_rect *r = &s->r;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP ||
	    (s->flags & ~(V4L2_SEL_FLAG_GE | V4L2_SEL_FLAG_LE)))
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_dst_vq(m2m)) || vb2_is_busy(v4l2_m2m_get_src_vq(m2m)))
		return -EBUSY;
	if (r->left < 0 || r->top < 0 || !r->width || !r->height ||
	    (u64)r->left + r->width > ctx->src.width ||
	    (u64)r->top + r->height > ctx->src.height)
		return -ERANGE;
	ctx->crop = *r;
	ctx->dst.bytesperline = 0;
	tde_format_dst(ctx, &ctx->dst);
	return 0;
}

static const struct v4l2_ioctl_ops tde_ioctl_ops = {
	.vidioc_querycap = tde_querycap,
	.vidioc_enum_fmt_vid_cap = tde_enum_fmt,
	.vidioc_enum_fmt_vid_out = tde_enum_fmt,
	.vidioc_g_fmt_vid_cap = tde_g_fmt,
	.vidioc_g_fmt_vid_out = tde_g_fmt,
	.vidioc_try_fmt_vid_cap = tde_try_fmt,
	.vidioc_try_fmt_vid_out = tde_try_fmt,
	.vidioc_s_fmt_vid_cap = tde_s_fmt,
	.vidioc_s_fmt_vid_out = tde_s_fmt,
	.vidioc_g_selection = tde_g_selection,
	.vidioc_s_selection = tde_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int tde_open(struct file *file)
{
	struct tde_dev *tde = video_drvdata(file);
	struct tde_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->tde = tde;
	ctx->fmt = &tde_formats[0];
	ctx->src.width = 640;
	ctx->src.height = 480;
	tde_format_src(&ctx->src, ctx->fmt);
	ctx->crop = (struct v4l2_rect){ .width = ctx->src.width, .height = ctx->src.height };
	ctx->dst = ctx->src;
	INIT_WORK(&ctx->work, tde_run);
	v4l2_fh_init(&ctx->fh, &tde->video);

	mutex_lock(&tde->lock);
	if (tde->removing) {
		ret = -ENODEV;
		goto free_ctx;
	}
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(tde->m2m, ctx, tde_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_ctx;
	}
	list_add(&ctx->list, &tde->contexts);
	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&tde->lock);
	return 0;

free_ctx:
	mutex_unlock(&tde->lock);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int tde_release(struct file *file)
{
	struct tde_ctx *ctx = tde_file_ctx(file);

	mutex_lock(&ctx->tde->lock);
	list_del(&ctx->list);
	/* Quiesce scheduling, then wait for job_finish's reschedule check. */
	v4l2_m2m_streamoff(file, ctx->fh.m2m_ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT);
	flush_work(&ctx->work);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&ctx->tde->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations tde_fops = {
	.owner = THIS_MODULE,
	.open = tde_open,
	.release = tde_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static void tde_v4l2_release(struct v4l2_device *v4l2)
{
	struct tde_dev *tde = container_of(v4l2, struct tde_dev, v4l2);

	v4l2_m2m_release(tde->m2m);
	put_device(tde->dev);
	kfree(tde);
}

static int tde_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tde_dev *tde;
	struct resource *res;
	size_t node_size;
	dma_addr_t dma;
	void *node;
	int ret;

	if (device_iommu_mapped(dev))
		return dev_err_probe(dev, -EINVAL, "TDE requires untranslated DMA\n");
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	tde = kzalloc(sizeof(*tde), GFP_KERNEL);
	if (!tde)
		return -ENOMEM;
	tde->dev = get_device(dev);
	tde->v3 = of_device_get_match_data(dev) != NULL;
	node_size = tde->v3 ? TDE_V3_NODE_SIZE : TDE_V1_NODE_SIZE;
	node_size += TDE_NODE_HEAD + TDE_NODE_TAIL;
	tde->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(tde->regs)) {
		ret = PTR_ERR(tde->regs);
		goto free_tde;
	}
	if (resource_size(res) < (tde->v3 ? TDE_V3_STATUS : TDE_V1_AXI_ID) + sizeof(u32)) {
		ret = -EINVAL;
		goto free_tde;
	}
	if (tde->v3) {
		tde->crg = syscon_regmap_lookup_by_phandle(dev->of_node, "hisilicon,crg");
		if (IS_ERR(tde->crg)) {
			ret = PTR_ERR(tde->crg);
			goto free_tde;
		}
		tde->clocks[0].id = "smmu";
		tde->smmu_reset = devm_reset_control_get_exclusive(dev, "smmu");
		if (IS_ERR(tde->smmu_reset)) {
			ret = PTR_ERR(tde->smmu_reset);
			goto free_tde;
		}
	}
	tde->num_clocks = tde->v3 ? 2 : 1;
	tde->clocks[tde->num_clocks - 1].id = "core";
	ret = devm_clk_bulk_get(dev, tde->num_clocks, tde->clocks);
	if (ret)
		goto free_tde;
	tde->core_reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(tde->core_reset)) {
		ret = PTR_ERR(tde->core_reset);
		goto free_tde;
	}

	node = dmam_alloc_coherent(dev, node_size, &dma, GFP_KERNEL);
	if (!node) {
		ret = -ENOMEM;
		goto free_tde;
	}
	/* Unused registers and the terminating next-node words stay zero. */
	memset(node, 0, node_size);
	tde->node = node + TDE_NODE_HEAD;
	tde->node_dma = dma + TDE_NODE_HEAD;
	init_completion(&tde->done);
	mutex_init(&tde->lock);
	INIT_LIST_HEAD(&tde->contexts);
	tde->irq = platform_get_irq(pdev, 0);
	if (tde->irq < 0) {
		ret = tde->irq;
		goto free_tde;
	}
	ret = devm_request_irq(dev, tde->irq, tde_irq, IRQF_NO_AUTOEN, dev_name(dev), tde);
	if (ret)
		goto free_tde;

	ret = v4l2_device_register(dev, &tde->v4l2);
	if (ret)
		goto free_irq;
	tde->m2m = v4l2_m2m_init(&tde_m2m_ops);
	if (IS_ERR(tde->m2m)) {
		ret = PTR_ERR(tde->m2m);
		goto unregister_v4l2;
	}
	platform_set_drvdata(pdev, tde);
	tde->v4l2.release = tde_v4l2_release;
	strscpy(tde->video.name, "histb-tde", sizeof(tde->video.name));
	tde->video.v4l2_dev = &tde->v4l2;
	tde->video.fops = &tde_fops;
	tde->video.ioctl_ops = &tde_ioctl_ops;
	tde->video.release = video_device_release_empty;
	tde->video.lock = &tde->lock;
	tde->video.vfl_dir = VFL_DIR_M2M;
	tde->video.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&tde->video, tde);
	ret = video_register_device(&tde->video, VFL_TYPE_VIDEO, -1);
	if (!ret)
		return 0;
	v4l2_m2m_release(tde->m2m);
unregister_v4l2:
	v4l2_device_unregister(&tde->v4l2);
free_irq:
	devm_free_irq(dev, tde->irq, tde);
free_tde:
	put_device(tde->dev);
	kfree(tde);
	return dev_err_probe(dev, ret, "failed to initialize TDE\n");
}

static void tde_remove(struct platform_device *pdev)
{
	struct tde_dev *tde = platform_get_drvdata(pdev);
	struct tde_ctx *ctx;

	mutex_lock(&tde->lock);
	tde->removing = true;
	video_unregister_device(&tde->video);
	v4l2_m2m_suspend(tde->m2m);
	list_for_each_entry(ctx, &tde->contexts, list) {
		flush_work(&ctx->work);
		vb2_queue_error(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx));
		vb2_queue_error(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
	}
	devm_free_irq(tde->dev, tde->irq, tde);
	mutex_unlock(&tde->lock);
	v4l2_device_unregister(&tde->v4l2);
	v4l2_device_put(&tde->v4l2);
}

static int tde_suspend(struct device *dev)
{
	struct tde_dev *tde = dev_get_drvdata(dev);

	mutex_lock(&tde->lock);
	v4l2_m2m_suspend(tde->m2m);
	mutex_unlock(&tde->lock);
	return 0;
}

static int tde_resume(struct device *dev)
{
	struct tde_dev *tde = dev_get_drvdata(dev);

	v4l2_m2m_resume(tde->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(tde_pm_ops, tde_suspend, tde_resume);

static const struct of_device_id tde_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-tde" },
	{ .compatible = "hisilicon,hi3798mv310-tde", .data = (void *)1 },
	{ .compatible = "goke,gk6323v100c-tde", .data = (void *)1 },
	{ }
};
MODULE_DEVICE_TABLE(of, tde_of_match);

static struct platform_driver tde_driver = {
	.probe = tde_probe,
	.remove = tde_remove,
	.driver = {
		.name = "histb-tde",
		.of_match_table = tde_of_match,
		.pm = pm_sleep_ptr(&tde_pm_ops),
	},
};
module_platform_driver(tde_driver);

MODULE_DESCRIPTION("HiSTB TDE 2D memory-to-memory blitter");
MODULE_LICENSE("GPL");
