// SPDX-License-Identifier: GPL-2.0-only
/*
 * Real time clock driver for MStar/SigmaStar SoCs.
 * Based on "Real Time Clock driver for msb252x." that was contained
 * in various MStar kernels.
 *
 * (C) 2019 Daniel Palmer
 * (C) 2021 Romain Perier
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/spinlock.h>

/* Registers */
#define REG_RTC_CTRL		0x00
#define REG_RTC_FREQ_CW_L	0x04
#define REG_RTC_FREQ_CW_H	0x08
#define REG_RTC_LOAD_VAL_L	0x0C
#define REG_RTC_LOAD_VAL_H	0x10
#define REG_RTC_MATCH_VAL_L	0x14
#define REG_RTC_MATCH_VAL_H	0x18
#define REG_RTC_STATUS_INT	0x1C
#define REG_RTC_CNT_VAL_L	0x20
#define REG_RTC_CNT_VAL_H	0x24

/* Control bits for REG_RTC_CTRL */
#define SOFT_RSTZ_BIT		BIT(0)
#define CNT_EN_BIT		BIT(1)
#define WRAP_EN_BIT		BIT(2)
#define LOAD_EN_BIT		BIT(3)
#define READ_EN_BIT		BIT(4)
#define INT_MASK_BIT		BIT(5)
#define INT_FORCE_BIT		BIT(6)
#define INT_CLEAR_BIT		BIT(7)

/* Control bits for REG_RTC_STATUS_INT */
#define RAW_INT_BIT		BIT(0)
#define ALM_INT_BIT		BIT(1)

/* MSO9385 PM register for the RTC crystal input. */
#define MSO9385_RTC_CLK_SEL	GENMASK(4, 2)

struct msc313_rtc {
	struct rtc_device *rtc_dev;
	void __iomem *rtc_base;
	spinlock_t lock;
};

/* Caller holds priv->lock once the alarm handler is registered. */
static void msc313_rtc_update_ctrl(struct msc313_rtc *priv, u16 mask, u16 value)
{
	u16 reg = readw(priv->rtc_base + REG_RTC_CTRL);

	writew((reg & ~mask) | value, priv->rtc_base + REG_RTC_CTRL);
}

static int msc313_rtc_trigger(struct msc313_rtc *priv, u16 bit)
{
	unsigned long flags;
	u16 reg;
	int ret;

	spin_lock_irqsave(&priv->lock, flags);
	msc313_rtc_update_ctrl(priv, bit, bit);
	ret = readw_poll_timeout_atomic(priv->rtc_base + REG_RTC_CTRL, reg,
					!(reg & bit), 1, 1000);
	spin_unlock_irqrestore(&priv->lock, flags);

	return ret;
}

static int msc313_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct msc313_rtc *priv = dev_get_drvdata(dev);
	u32 seconds;

	seconds = readw(priv->rtc_base + REG_RTC_MATCH_VAL_L) |
		  ((u32)readw(priv->rtc_base + REG_RTC_MATCH_VAL_H) << 16);

	rtc_time64_to_tm(seconds, &alarm->time);

	alarm->enabled = !(readw(priv->rtc_base + REG_RTC_CTRL) & INT_MASK_BIT);
	alarm->pending = !!(readw(priv->rtc_base + REG_RTC_STATUS_INT) & RAW_INT_BIT);

	return 0;
}

static int msc313_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct msc313_rtc *priv = dev_get_drvdata(dev);
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	msc313_rtc_update_ctrl(priv, INT_MASK_BIT, enabled ? 0 : INT_MASK_BIT);
	spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static void msc313_rtc_disable_alarm(void *dev)
{
	msc313_rtc_alarm_irq_enable(dev, 0);
}

static int msc313_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct msc313_rtc *priv = dev_get_drvdata(dev);
	u32 seconds = rtc_tm_to_time64(&alarm->time);
	unsigned long flags;

	msc313_rtc_alarm_irq_enable(dev, 0);
	spin_lock_irqsave(&priv->lock, flags);
	msc313_rtc_update_ctrl(priv, INT_CLEAR_BIT | INT_FORCE_BIT, INT_CLEAR_BIT);
	writew(seconds & 0xffff, priv->rtc_base + REG_RTC_MATCH_VAL_L);
	writew(seconds >> 16, priv->rtc_base + REG_RTC_MATCH_VAL_H);
	spin_unlock_irqrestore(&priv->lock, flags);

	if (alarm->enabled)
		msc313_rtc_alarm_irq_enable(dev, 1);

	return 0;
}

static int msc313_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct msc313_rtc *priv = dev_get_drvdata(dev);
	u32 seconds;
	int ret;

	if (!(readw(priv->rtc_base + REG_RTC_CTRL) & CNT_EN_BIT))
		return -EINVAL;

	ret = msc313_rtc_trigger(priv, READ_EN_BIT);
	if (ret)
		return ret;

	seconds = readw(priv->rtc_base + REG_RTC_CNT_VAL_L) |
		  ((u32)readw(priv->rtc_base + REG_RTC_CNT_VAL_H) << 16);

	rtc_time64_to_tm(seconds, tm);

	return 0;
}

static int msc313_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct msc313_rtc *priv = dev_get_drvdata(dev);
	u32 seconds = rtc_tm_to_time64(tm);
	unsigned long flags;
	int ret;

	writew(seconds & 0xffff, priv->rtc_base + REG_RTC_LOAD_VAL_L);
	writew(seconds >> 16, priv->rtc_base + REG_RTC_LOAD_VAL_H);

	ret = msc313_rtc_trigger(priv, LOAD_EN_BIT);
	if (ret)
		return ret;

	spin_lock_irqsave(&priv->lock, flags);
	msc313_rtc_update_ctrl(priv, CNT_EN_BIT, CNT_EN_BIT);
	spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static const struct rtc_class_ops msc313_rtc_ops = {
	.read_time = msc313_rtc_read_time,
	.set_time = msc313_rtc_set_time,
	.read_alarm = msc313_rtc_read_alarm,
	.set_alarm = msc313_rtc_set_alarm,
	.alarm_irq_enable = msc313_rtc_alarm_irq_enable,
};

static irqreturn_t msc313_rtc_interrupt(s32 irq, void *dev_id)
{
	struct msc313_rtc *priv = dev_id;
	unsigned long flags;

	spin_lock_irqsave(&priv->lock, flags);
	if (!(readw(priv->rtc_base + REG_RTC_STATUS_INT) & ALM_INT_BIT)) {
		spin_unlock_irqrestore(&priv->lock, flags);
		return IRQ_NONE;
	}

	msc313_rtc_update_ctrl(priv, INT_CLEAR_BIT | INT_FORCE_BIT, INT_CLEAR_BIT);
	spin_unlock_irqrestore(&priv->lock, flags);

	rtc_update_irq(priv->rtc_dev, 1, RTC_IRQF | RTC_AF);

	return IRQ_HANDLED;
}

static int msc313_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msc313_rtc *priv;
	void __iomem *pm_clk = NULL;
	unsigned long rate;
	struct clk *clk;
	int ret;
	int irq;

	priv = devm_kzalloc(&pdev->dev, sizeof(struct msc313_rtc), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	spin_lock_init(&priv->lock);
	priv->rtc_base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->rtc_base))
		return PTR_ERR(priv->rtc_base);

	if (of_device_is_compatible(dev->of_node, "mstar,mso9385-rtc")) {
		struct resource *res;

		/* Both instances select the same crystal through this PM register. */
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "pm-clock");
		if (!res)
			return -EINVAL;
		pm_clk = devm_ioremap(dev, res->start, resource_size(res));
		if (!pm_clk)
			return -ENOMEM;
	}

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	priv->rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc_dev))
		return PTR_ERR(priv->rtc_dev);

	priv->rtc_dev->ops = &msc313_rtc_ops;
	priv->rtc_dev->range_max = U32_MAX;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "No input reference clock\n");

	platform_set_drvdata(pdev, priv);

	if (pm_clk) {
		writew(readw(pm_clk) & ~MSO9385_RTC_CLK_SEL, pm_clk);
		/* Preserve a running counter, but do not inherit a pending alarm. */
		msc313_rtc_update_ctrl(priv,
				       SOFT_RSTZ_BIT | INT_MASK_BIT | INT_CLEAR_BIT | INT_FORCE_BIT,
				       SOFT_RSTZ_BIT | INT_MASK_BIT | INT_CLEAR_BIT);
	}

	rate = clk_get_rate(clk);
	writew(rate & 0xffff, priv->rtc_base + REG_RTC_FREQ_CW_L);
	writew(rate >> 16, priv->rtc_base + REG_RTC_FREQ_CW_H);

	ret = devm_request_irq(dev, irq, msc313_rtc_interrupt, IRQF_SHARED,
			       dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "Could not request IRQ\n");

	ret = devm_add_action_or_reset(dev, msc313_rtc_disable_alarm, dev);
	if (ret)
		return ret;

	return devm_rtc_register_device(priv->rtc_dev);
}

static const struct of_device_id msc313_rtc_of_match_table[] = {
	{ .compatible = "mstar,msc313-rtc" },
	{ .compatible = "mstar,mso9385-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, msc313_rtc_of_match_table);

static struct platform_driver msc313_rtc_driver = {
	.probe = msc313_rtc_probe,
	.driver = {
		.name = "msc313-rtc",
		.of_match_table = msc313_rtc_of_match_table,
	},
};

module_platform_driver(msc313_rtc_driver);

MODULE_AUTHOR("Daniel Palmer <daniel@thingy.jp>");
MODULE_AUTHOR("Romain Perier <romain.perier@gmail.com>");
MODULE_DESCRIPTION("MStar RTC Driver");
MODULE_LICENSE("GPL v2");
