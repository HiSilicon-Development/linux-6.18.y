// SPDX-License-Identifier: GPL-2.0-only
/* HiSTB OTPv200 calibration reads. Programming is not exposed. */
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/unaligned.h>

#define MV310_OTP_MODE		0x20
#define MV310_OTP_CALIB_SIZE	0x450
#define CV200_OTP_CALIB_SIZE	0x25c

struct mv310_otp {
	void __iomem *base;
	struct mutex lock;
};

static int mv310_otp_read_word(struct mv310_otp *otp, unsigned int addr,
			       u32 *val)
{
	u32 channel, control, address, mode, status;
	int ret;

	ret = readl_poll_timeout(otp->base + 0xc, status,
				status & BIT(0), 10, 100000);
	if (ret)
		return ret;
	if (status & BIT(4))
		return -EACCES;

	channel = readl(otp->base);
	control = readl(otp->base + 4);
	address = readl(otp->base + 0x18);
	mode = readl(otp->base + MV310_OTP_MODE);
	if (control & BIT(2))
		return -EBUSY;

	writel((channel & ~3U) | 2, otp->base);
	writel((control & ~0x37U) | 0x22, otp->base + 4);
	writel(mode | 0x34f, otp->base + MV310_OTP_MODE);
	writel(addr, otp->base + 0x18);
	readl(otp->base + 0x18);
	usleep_range(1000, 1100);
	ret = readl_poll_timeout(otp->base + 0xc, status,
				status & BIT(0), 10, 100000);
	if (!ret) {
		if (status & BIT(4))
			ret = -EACCES;
		else
			*val = readl(otp->base + 0x10);
	}
	writel(0, otp->base + 4);
	writel(address, otp->base + 0x18);
	writel(mode, otp->base + MV310_OTP_MODE);
	writel(channel, otp->base);
	writel(control, otp->base + 4);
	readl(otp->base + 4);
	return ret;
}

static int mv310_otp_read(void *context, unsigned int offset, void *buf,
			  size_t bytes)
{
	struct mv310_otp *otp = context;
	bool temp_cell = offset == 0x258 && bytes == sizeof(u32);
	bool voltage_cell = (offset == 0x44c || offset == 0x44e || offset == 0x44f) &&
			    bytes == sizeof(u8);
	u32 word;
	int ret;

	if (!temp_cell && !voltage_cell)
		return -EACCES;

	mutex_lock(&otp->lock);
	ret = mv310_otp_read_word(otp, offset, &word);
	mutex_unlock(&otp->lock);
	if (ret)
		return ret;

	if (temp_cell)
		put_unaligned_le32(word, buf);
	else
		*(u8 *)buf = word;

	return 0;
}

static int mv310_otp_probe(struct platform_device *pdev)
{
	struct nvmem_config config = {
		.dev = &pdev->dev,
		.name = "hi3798mv310-calibration",
		.owner = THIS_MODULE,
		.type = NVMEM_TYPE_OTP,
		.read_only = true,
		.add_legacy_fixed_of_cells = true,
		.root_only = true,
		.stride = 1,
		.word_size = 1,
		.size = MV310_OTP_CALIB_SIZE,
		.reg_read = mv310_otp_read,
	};
	struct mv310_otp *otp;
	struct resource *res;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || resource_size(res) < MV310_OTP_MODE + sizeof(u32))
		return -EINVAL;

	otp = devm_kzalloc(&pdev->dev, sizeof(*otp), GFP_KERNEL);
	if (!otp)
		return -ENOMEM;
	otp->base = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(otp->base))
		return PTR_ERR(otp->base);
	mutex_init(&otp->lock);
	if (of_device_is_compatible(pdev->dev.of_node, "hisilicon,hi3798cv200-otp")) {
		config.name = "hi3798cv200-calibration";
		config.size = CV200_OTP_CALIB_SIZE;
	}
	config.priv = otp;
	return PTR_ERR_OR_ZERO(devm_nvmem_register(&pdev->dev, &config));
}

static const struct of_device_id mv310_otp_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-otp" },
	{ .compatible = "hisilicon,hi3798mv310-otp" },
	{ .compatible = "goke,gk6323v100c-otp" },
	{ }
};
MODULE_DEVICE_TABLE(of, mv310_otp_match);

static struct platform_driver mv310_otp_driver = {
	.probe = mv310_otp_probe,
	.driver = {
		.name = "hi3798mv310-otp",
		.of_match_table = mv310_otp_match,
	},
};
module_platform_driver(mv310_otp_driver);
MODULE_DESCRIPTION("HiSTB read-only calibration OTP");
MODULE_LICENSE("GPL");
