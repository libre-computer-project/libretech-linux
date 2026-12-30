// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xilinx Zynq-7000 PS eFuse driver, read only
 *
 * The controller maps each fuse to bit 0 of its own 32-bit word, in an array
 * that follows the control registers. In redundant mode, which is the reset
 * default and what the boot ROM uses, the second half of the array mirrors the
 * first, so the device has 512 distinct bits. They are presented packed, least
 * significant bit first: fuse n is bit (n % 8) of byte (n / 8).
 *
 *   fuse 8-9      write protection
 *   fuse 10       boot ROM 128 KiB CRC check enable
 *   fuse 11       RSA authentication enable
 *   fuse 12-13    DFT JTAG disable, DFT mode disable
 *   fuse 32-351   RSA key hash with ECC and reserved test bits
 *   fuse 368-369  boot ROM UART status enable, non-secure INIT_B signalling
 *
 * Writing a word of the array programs that fuse for good. This driver never
 * writes to the array, never sets the programming enable, and keeps the write
 * disable set.
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>

#define ZYNQ_EFUSE_WR_LOCK		0x00
#define ZYNQ_EFUSE_WR_UNLOCK		0x04
#define ZYNQ_EFUSE_WR_LOCKSTA		0x08
#define ZYNQ_EFUSE_CFG			0x0c
#define ZYNQ_EFUSE_CONTROL		0x14
#define ZYNQ_EFUSE_ARRAY		0x1000

#define ZYNQ_EFUSE_LOCK_KEY		0x767b
#define ZYNQ_EFUSE_UNLOCK_KEY		0xdf0d
#define ZYNQ_EFUSE_LOCKSTA_LOCKED	BIT(0)

#define ZYNQ_EFUSE_CFG_REDUNDANCY	BIT(16)

#define ZYNQ_EFUSE_CONTROL_RD_DIS	BIT(0)
#define ZYNQ_EFUSE_CONTROL_WR_DIS	BIT(1)
#define ZYNQ_EFUSE_CONTROL_PS_EN	BIT(4)

#define ZYNQ_EFUSE_NUM_BITS		512
#define ZYNQ_EFUSE_MAP_SIZE		0x2000

struct zynq_efuse {
	void __iomem *base;
	struct mutex lock;	/* one read sequence at a time */
};

static int zynq_efuse_read(void *context, unsigned int offset, void *val,
			   size_t bytes)
{
	struct zynq_efuse *efuse = context;
	void __iomem *array = efuse->base + ZYNQ_EFUSE_ARRAY;
	u32 control;
	u8 *buf = val;
	int ret = 0;
	size_t i;
	int bit;

	guard(mutex)(&efuse->lock);

	writel(ZYNQ_EFUSE_UNLOCK_KEY, efuse->base + ZYNQ_EFUSE_WR_UNLOCK);
	if (readl(efuse->base + ZYNQ_EFUSE_WR_LOCKSTA) & ZYNQ_EFUSE_LOCKSTA_LOCKED)
		return -EIO;

	control = readl(efuse->base + ZYNQ_EFUSE_CONTROL);
	control &= ~(ZYNQ_EFUSE_CONTROL_PS_EN | ZYNQ_EFUSE_CONTROL_RD_DIS);
	control |= ZYNQ_EFUSE_CONTROL_WR_DIS;
	writel(control, efuse->base + ZYNQ_EFUSE_CONTROL);

	if (readl(efuse->base + ZYNQ_EFUSE_CONTROL) & ZYNQ_EFUSE_CONTROL_RD_DIS) {
		ret = -EIO;
		goto out;
	}

	for (i = 0; i < bytes; i++) {
		buf[i] = 0;
		for (bit = 0; bit < 8; bit++)
			if (readl(array + ((offset + i) * 8 + bit) * 4) & BIT(0))
				buf[i] |= BIT(bit);
	}

out:
	writel(control | ZYNQ_EFUSE_CONTROL_RD_DIS,
	       efuse->base + ZYNQ_EFUSE_CONTROL);
	writel(ZYNQ_EFUSE_LOCK_KEY, efuse->base + ZYNQ_EFUSE_WR_LOCK);

	return ret;
}

static int zynq_efuse_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nvmem_config config = {
		.dev = dev,
		.name = "zynq-efuse",
		.id = NVMEM_DEVID_NONE,
		.owner = THIS_MODULE,
		.type = NVMEM_TYPE_OTP,
		.read_only = true,
		.root_only = true,
		.stride = 1,
		.word_size = 1,
		.size = ZYNQ_EFUSE_NUM_BITS / 8,
		.reg_read = zynq_efuse_read,
	};
	struct zynq_efuse *efuse;
	struct resource *res;
	int ret;

	efuse = devm_kzalloc(dev, sizeof(*efuse), GFP_KERNEL);
	if (!efuse)
		return -ENOMEM;

	efuse->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(efuse->base))
		return PTR_ERR(efuse->base);

	if (resource_size(res) < ZYNQ_EFUSE_MAP_SIZE)
		return dev_err_probe(dev, -EINVAL, "registers do not cover the fuse array\n");

	/* The layout above, and the read timing, are the reset configuration */
	if (!(readl(efuse->base + ZYNQ_EFUSE_CFG) & ZYNQ_EFUSE_CFG_REDUNDANCY))
		return dev_err_probe(dev, -EINVAL, "controller is not in redundant mode\n");

	ret = devm_mutex_init(dev, &efuse->lock);
	if (ret)
		return ret;

	config.priv = efuse;

	return PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));
}

static const struct of_device_id zynq_efuse_of_match[] = {
	{ .compatible = "xlnx,zynq-efuse" },
	{ }
};
MODULE_DEVICE_TABLE(of, zynq_efuse_of_match);

static struct platform_driver zynq_efuse_driver = {
	.probe = zynq_efuse_probe,
	.driver = {
		.name = "zynq-efuse",
		.of_match_table = zynq_efuse_of_match,
	},
};
module_platform_driver(zynq_efuse_driver);

MODULE_DESCRIPTION("Xilinx Zynq-7000 PS eFuse driver");
MODULE_LICENSE("GPL");
