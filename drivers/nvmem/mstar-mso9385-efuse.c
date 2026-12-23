// SPDX-License-Identifier: GPL-2.0-only
/* MStar MSO9385 (C2P) read-only PM eFuse AVS calibration. */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>

#define MSO9385_PM_EFUSE_CTRL		0x00
#define MSO9385_PM_EFUSE_DATA0		0x10
#define MSO9385_PM_EFUSE_DATA1		0x14
#define MSO9385_PM_EFUSE_TRIG		BIT(13)
#define MSO9385_PM_EFUSE_AVS		0x1ac

struct mso9385_efuse {
	void __iomem *base;
	struct mutex lock;
};

static int mso9385_efuse_reg_read(void *context, unsigned int offset,
				  void *val, size_t bytes)
{
	struct mso9385_efuse *priv = context;
	u16 ctrl;
	u32 word;
	int ret;

	if (offset != MSO9385_PM_EFUSE_AVS || bytes != sizeof(word))
		return -EACCES;

	mutex_lock(&priv->lock);
	ret = readw_poll_timeout(priv->base + MSO9385_PM_EFUSE_CTRL, ctrl,
				 !(ctrl & MSO9385_PM_EFUSE_TRIG), 10, 10000);
	if (ret)
		goto unlock;

	writew(offset, priv->base + MSO9385_PM_EFUSE_CTRL);
	writew(offset | MSO9385_PM_EFUSE_TRIG,
	       priv->base + MSO9385_PM_EFUSE_CTRL);

	ret = readw_poll_timeout(priv->base + MSO9385_PM_EFUSE_CTRL, ctrl,
				 !(ctrl & MSO9385_PM_EFUSE_TRIG), 10, 10000);
	if (ret)
		goto unlock;
	/* The read command clears the address field when it completes. */
	word = readw(priv->base + MSO9385_PM_EFUSE_DATA0);
	word |= (u32)readw(priv->base + MSO9385_PM_EFUSE_DATA1) << 16;
	put_unaligned_le32(word, val);

unlock:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mso9385_efuse_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nvmem_config config = {
		.dev = dev,
		.name = "mso9385-pm-efuse",
		.id = NVMEM_DEVID_AUTO,
		.owner = THIS_MODULE,
		.type = NVMEM_TYPE_OTP,
		.read_only = true,
		.root_only = true,
		.stride = 1,
		.word_size = 1,
		.size = MSO9385_PM_EFUSE_AVS + sizeof(u32),
		.reg_read = mso9385_efuse_reg_read,
	};
	struct mso9385_efuse *priv;
	struct resource *res;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < MSO9385_PM_EFUSE_DATA1 + sizeof(u16))
		return -EINVAL;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	mutex_init(&priv->lock);
	config.priv = priv;

	return PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));
}

static const struct of_device_id mso9385_efuse_of_match[] = {
	{ .compatible = "mstar,mso9385-pm-efuse" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_efuse_of_match);

static struct platform_driver mso9385_efuse_driver = {
	.probe = mso9385_efuse_probe,
	.driver = {
		.name = "mstar-mso9385-efuse",
		.of_match_table = mso9385_efuse_of_match,
	},
};
module_platform_driver(mso9385_efuse_driver);

MODULE_DESCRIPTION("MStar MSO9385 read-only PM eFuse AVS calibration");
MODULE_LICENSE("GPL");
