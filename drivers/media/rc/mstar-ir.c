// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) PM IR receiver
 */

#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <media/rc-core.h>

/* PM IR registers relative to 0x1f007b00 */
#define IR_CTRL			0x000
#define  IR_CTRL_ENABLE		BIT(0)
#define  IR_CTRL_RX_CONFIG	0x01bf
#define IR_CLKDIV		0x040
#define  IR_CLKDIV_DEFAULT	0x9f31
#define IR_MODE			0x044
#define  IR_MODE_FULL_DECODE	0x0f00
#define  IR_MODE_SHOT_EN	BIT(6)
#define  IR_MODE_BOTH_EDGES	GENMASK(13, 12)
#define  IR_MODE_SHOT_FIFO	BIT(14)
#define  IR_MODE_FIFO_CLEAR	BIT(15)
#define IR_CCODE		0x048
#define IR_CODEBYTE		0x04c
#define  IR_CODEBYTE_DEFAULT	0x3804
#define  IR_CODEBYTE_SW_DECODE	0x1804
#define IR_KEY			0x050
#define  IR_KEY_RAW_DIV		0x00cf
#define IR_SHOT_LO		0x054
#define  IR_SHOT_LO_MASK	GENMASK(15, 0)
#define IR_STATUS		0x058
#define  IR_STATUS_REPEAT	BIT(0)
#define  IR_STATUS_SHOT_HI	GENMASK(3, 0)
#define  IR_STATUS_SHOT_SPACE	BIT(4)
#define  IR_STATUS_FIFO_EMPTY	BIT(9)
#define IR_FIFO_CTRL		0x060
#define  IR_FIFO_READ_PULSE	BIT(0)
#define  IR_FIFO_IRQ_CLEAR	BIT(5)
#define IR_CCODE2		0x080
#define IR_GLHRM_NUM		0x084
#define  IR_GLHRM_EN		BIT(0)

#define MSTAR_IR_DEFAULT_HEADER	0x7f80
#define MSTAR_IR_FIFO_DEPTH	16

static bool raw;
module_param(raw, bool, 0444);
MODULE_PARM_DESC(raw, "Receive raw IR pulses and spaces instead of hardware NEC scancodes");

struct mstar_ir {
	struct rc_dev *rc;
	void __iomem *base;
	u16 header_code;
};

static void mstar_ir_pop_fifo(struct mstar_ir *ir)
{
	writel(readl(ir->base + IR_FIFO_CTRL) | IR_FIFO_READ_PULSE,
	       ir->base + IR_FIFO_CTRL);
}

static void mstar_ir_clear_fifo(struct mstar_ir *ir)
{
	int i;

	for (i = 0; i < MSTAR_IR_FIFO_DEPTH; i++) {
		if (readl(ir->base + IR_STATUS) & IR_STATUS_FIFO_EMPTY)
			break;
		(void)readl(ir->base + IR_KEY);
		mstar_ir_pop_fifo(ir);
	}
}

static void mstar_ir_hw_disable(void *data)
{
	struct mstar_ir *ir = data;

	writel(readl(ir->base + IR_CTRL) & ~IR_CTRL_ENABLE,
	       ir->base + IR_CTRL);
}

static void mstar_ir_nec_init(struct mstar_ir *ir)
{
	u16 swapped = ((ir->header_code & 0xff) << 8) | ((ir->header_code >> 8) & 0xff);
	u32 val;

	/* Program primary NEC header code (byte-swapped for MStar HW) */
	writel(swapped, ir->base + IR_CCODE);
	writel(0, ir->base + IR_CCODE2);

	/* Disable IR while configuring timing and decode mode */
	val = readl(ir->base + IR_CTRL) & 0xff00;
	writel(val, ir->base + IR_CTRL);

	writel(IR_MODE_FULL_DECODE, ir->base + IR_MODE);
	writel(readl(ir->base + IR_GLHRM_NUM) | IR_GLHRM_EN, ir->base + IR_GLHRM_NUM);
	writel(IR_CODEBYTE_DEFAULT, ir->base + IR_CODEBYTE);
	writel(IR_CLKDIV_DEFAULT, ir->base + IR_CLKDIV);
	writel(0x000c, ir->base + IR_KEY);
	writel(readl(ir->base + IR_FIFO_CTRL) | IR_FIFO_IRQ_CLEAR,
	       ir->base + IR_FIFO_CTRL);
	writel(IR_CTRL_RX_CONFIG, ir->base + IR_CTRL);

	mstar_ir_clear_fifo(ir);
}

static void mstar_ir_raw_init(struct mstar_ir *ir)
{
	u32 mode;

	/*
	 * The vendor's software-decode mode records both edges. Its hardware
	 * "raw decode" mode produces NEC bytes, not pulse durations.
	 */
	writel(readl(ir->base + IR_CTRL) & 0xff00, ir->base + IR_CTRL);
	writel(readl(ir->base + IR_MODE) | IR_MODE_FIFO_CLEAR,
	       ir->base + IR_MODE);
	mode = readl(ir->base + IR_MODE) & 0xff;
	writel(mode, ir->base + IR_MODE);

	writel(IR_CTRL_RX_CONFIG, ir->base + IR_CTRL);
	writel(0x000c, ir->base + IR_KEY);
	writel(IR_CODEBYTE_SW_DECODE, ir->base + IR_CODEBYTE);
	mode |= IR_MODE_BOTH_EDGES;
	writel(mode, ir->base + IR_MODE);
	mode |= IR_MODE_SHOT_FIFO;
	writel(mode, ir->base + IR_MODE);
	writel(IR_KEY_RAW_DIV, ir->base + IR_KEY);
	writel(mode | IR_MODE_SHOT_EN, ir->base + IR_MODE);

	mstar_ir_clear_fifo(ir);
}

static irqreturn_t mstar_ir_raw_irq(int irq, void *dev_id)
{
	struct mstar_ir *ir = dev_id;
	int count;

	for (count = 0; count < MSTAR_IR_FIFO_DEPTH; count++) {
		u32 status = readl(ir->base + IR_STATUS);
		struct ir_raw_event ev = {};

		if (status & IR_STATUS_FIFO_EMPTY)
			break;

		/* The 20-bit shot counter is in microseconds in SW decode mode. */
		ev.duration = ((status & IR_STATUS_SHOT_HI) << 16) |
			      (readl(ir->base + IR_SHOT_LO) & IR_SHOT_LO_MASK);
		ev.pulse = !(status & IR_STATUS_SHOT_SPACE);
		mstar_ir_pop_fifo(ir);

		if (ev.duration)
			ir_raw_event_store_with_timeout(ir->rc, &ev);
	}

	return count ? IRQ_HANDLED : IRQ_NONE;
}

static irqreturn_t mstar_ir_nec_irq(int irq, void *dev_id)
{
	struct mstar_ir *ir = dev_id;
	bool handled = false;
	int count = 0;

	while (count++ < MSTAR_IR_FIFO_DEPTH) {
		u32 status = readl(ir->base + IR_STATUS);
		u32 key, scancode;

		if (status & IR_STATUS_FIFO_EMPTY)
			break;

		key = readl(ir->base + IR_KEY) & 0xff;
		mstar_ir_pop_fifo(ir);

		scancode = ((u32)(ir->header_code & 0xff) << 8) | key;
		if (status & IR_STATUS_REPEAT)
			rc_repeat(ir->rc);
		else
			rc_keydown(ir->rc, RC_PROTO_NEC, scancode, 0);

		handled = true;
	}

	writel(readl(ir->base + IR_FIFO_CTRL) | IR_FIFO_IRQ_CLEAR,
	       ir->base + IR_FIFO_CTRL);

	return handled ? IRQ_HANDLED : IRQ_NONE;
}

static int mstar_ir_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mstar_ir *ir;
	int irq, ret;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;

	ir->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ir->base))
		return PTR_ERR(ir->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ir->rc = devm_rc_allocate_device(dev, raw ? RC_DRIVER_IR_RAW :
						  RC_DRIVER_SCANCODE);
	if (!ir->rc)
		return -ENOMEM;

	ir->rc->device_name = "MStar MSO9385 IR";
	ir->rc->input_phys = "mstar-ir/input0";
	ir->rc->map_name = of_get_property(dev->of_node, "linux,rc-map-name", NULL) ?:
			   RC_MAP_EMPTY;
	ir->rc->driver_name = "mstar-ir";
	if (raw) {
		ir->rc->allowed_protocols = RC_PROTO_BIT_ALL_IR_DECODER;
		ir->rc->rx_resolution = 1;
	} else {
		u32 hdr = MSTAR_IR_DEFAULT_HEADER;

		of_property_read_u32(dev->of_node, "mstar,ir-header-code", &hdr);
		ir->header_code = hdr;
		ir->rc->allowed_protocols = RC_PROTO_BIT_NEC;
	}

	ret = devm_rc_register_device(dev, ir->rc);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, irq, raw ? mstar_ir_raw_irq : mstar_ir_nec_irq,
			       IRQF_NO_AUTOEN, dev_name(dev), ir);
	if (ret)
		return ret;

	if (raw)
		mstar_ir_raw_init(ir);
	else
		mstar_ir_nec_init(ir);

	ret = devm_add_action_or_reset(dev, mstar_ir_hw_disable, ir);
	if (ret)
		return ret;

	enable_irq(irq);
	return 0;
}

static const struct of_device_id mstar_ir_of_match[] = {
	{ .compatible = "mstar,mso9385-ir" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mstar_ir_of_match);

static struct platform_driver mstar_ir_driver = {
	.driver = {
		.name = "mstar-ir",
		.of_match_table = mstar_ir_of_match,
	},
	.probe = mstar_ir_probe,
};
module_platform_driver(mstar_ir_driver);

MODULE_DESCRIPTION("MStar MSO9385 PM IR receiver driver");
MODULE_LICENSE("GPL");
