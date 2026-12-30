// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rockchip RK3588 hardware decompressor (DECOM) driver.
 * Supports LZ4, GZIP and ZLIB decompression over 32-bit DMA buffers.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/uaccess.h>
#include <uapi/linux/rockchip-decom.h>

#define DECOM_CTRL			0x00
#define DECOM_ENR			0x04
#define DECOM_RADDR			0x08
#define DECOM_WADDR			0x0c
#define DECOM_STAT			0x24
#define DECOM_ISR			0x28
#define DECOM_IEN			0x2c
#define DECOM_TSIZEL			0x34
#define DECOM_TSIZEH			0x38
#define DECOM_LMTSL			0x50
#define DECOM_LMTSH			0x54

#define DECOM_CTRL_LZ4			0x0
#define DECOM_CTRL_LZ4_HEAD_CSUM	BIT(1)
#define DECOM_CTRL_LZ4_BLOCK_CSUM	BIT(2)
#define DECOM_CTRL_LZ4_CONT_CSUM	BIT(3)
#define DECOM_CTRL_DEFLATE		BIT(0)
#define DECOM_CTRL_GZIP			BIT(4)
#define DECOM_CTRL_ZLIB			BIT(5)

#define DECOM_ENR_ENABLE		BIT(0)
#define DECOM_STAT_COMPLETE		BIT(0)
#define DECOM_ISR_STOP			BIT(0)
#define DECOM_INT_MASK			GENMASK(19, 0)

#define DECOM_TIMEOUT_MS		5000

struct rk_decom {
	struct device *dev;
	void __iomem *regs;
	struct clk_bulk_data *clocks;
	int num_clocks;
	struct reset_control *reset;
	struct mutex lock;
	struct completion done;
	struct miscdevice misc;
	u32 isr;
	u32 stat;
	u64 out_len;
};

static irqreturn_t rk_decom_irq(int irq, void *data)
{
	struct rk_decom *dec = data;
	u32 isr;

	isr = readl(dec->regs + DECOM_ISR);
	if (!isr)
		return IRQ_NONE;

	writel(isr, dec->regs + DECOM_ISR);
	dec->isr = isr;
	dec->stat = readl(dec->regs + DECOM_STAT);

	if (isr & DECOM_ISR_STOP) {
		u64 hi = readl(dec->regs + DECOM_TSIZEH);
		u64 lo = readl(dec->regs + DECOM_TSIZEL);

		dec->out_len = (hi << 32) | lo;
		writel(0, dec->regs + DECOM_IEN);
		complete(&dec->done);
	}

	return IRQ_HANDLED;
}

static int rk_decom_run(struct rk_decom *dec, struct rk_decom_req *req)
{
	void *src_cpu = NULL, *dst_cpu = NULL;
	dma_addr_t src_dma = 0, dst_dma = 0;
	u32 ctrl, isr;
	int ret;

	if (req->flags)
		return -EINVAL;
	if (!req->src_len || !req->dst_cap ||
	    req->src_len > RK_DECOM_MAX_BYTES ||
	    req->dst_cap > RK_DECOM_MAX_BYTES)
		return -EINVAL;

	switch (req->mode) {
	case RK_DECOM_MODE_LZ4:
		ctrl = DECOM_CTRL_LZ4 | DECOM_CTRL_LZ4_HEAD_CSUM |
		       DECOM_CTRL_LZ4_BLOCK_CSUM | DECOM_CTRL_LZ4_CONT_CSUM;
		break;
	case RK_DECOM_MODE_GZIP:
		ctrl = DECOM_CTRL_DEFLATE | DECOM_CTRL_GZIP;
		break;
	case RK_DECOM_MODE_ZLIB:
		ctrl = DECOM_CTRL_DEFLATE | DECOM_CTRL_ZLIB;
		break;
	default:
		return -EINVAL;
	}

	src_cpu = dma_alloc_coherent(dec->dev, req->src_len, &src_dma, GFP_KERNEL);
	if (!src_cpu)
		return -ENOMEM;

	dst_cpu = dma_alloc_coherent(dec->dev, req->dst_cap, &dst_dma, GFP_KERNEL);
	if (!dst_cpu) {
		ret = -ENOMEM;
		goto free_src;
	}

	if (copy_from_user(src_cpu, u64_to_user_ptr(req->src_ptr), req->src_len)) {
		ret = -EFAULT;
		goto free_dst;
	}

	mutex_lock(&dec->lock);

	ret = clk_bulk_prepare_enable(dec->num_clocks, dec->clocks);
	if (ret)
		goto unlock;

	if (dec->reset) {
		reset_control_assert(dec->reset);
		udelay(10);
		reset_control_deassert(dec->reset);
	}

	isr = readl(dec->regs + DECOM_ISR);
	if (isr)
		writel(isr, dec->regs + DECOM_ISR);

	reinit_completion(&dec->done);
	dec->isr = 0;
	dec->stat = 0;
	dec->out_len = 0;

	writel(ctrl, dec->regs + DECOM_CTRL);
	writel(lower_32_bits(src_dma), dec->regs + DECOM_RADDR);
	writel(lower_32_bits(dst_dma), dec->regs + DECOM_WADDR);
	writel(req->dst_cap, dec->regs + DECOM_LMTSL);
	writel(0, dec->regs + DECOM_LMTSH);
	writel(DECOM_INT_MASK, dec->regs + DECOM_IEN);
	writel(DECOM_ENR_ENABLE, dec->regs + DECOM_ENR);

	if (!wait_for_completion_timeout(&dec->done,
					 msecs_to_jiffies(DECOM_TIMEOUT_MS))) {
		writel(0, dec->regs + DECOM_ENR);
		writel(0, dec->regs + DECOM_IEN);
		dev_err(dec->dev, "decompression timed out (stat=0x%x isr=0x%x)\n",
			readl(dec->regs + DECOM_STAT),
			readl(dec->regs + DECOM_ISR));
		ret = -ETIMEDOUT;
		goto disable_clk;
	}

	if (!(dec->stat & DECOM_STAT_COMPLETE) || dec->out_len > req->dst_cap) {
		dev_err(dec->dev, "decompression failed (isr=0x%x stat=0x%x len=%llu)\n",
			dec->isr, dec->stat, dec->out_len);
		ret = -EIO;
		goto disable_clk;
	}

	req->out_len = dec->out_len;

disable_clk:
	clk_bulk_disable_unprepare(dec->num_clocks, dec->clocks);
unlock:
	mutex_unlock(&dec->lock);

	if (!ret && copy_to_user(u64_to_user_ptr(req->dst_ptr), dst_cpu, req->out_len))
		ret = -EFAULT;

free_dst:
	dma_free_coherent(dec->dev, req->dst_cap, dst_cpu, dst_dma);
free_src:
	dma_free_coherent(dec->dev, req->src_len, src_cpu, src_dma);
	return ret;
}

static long rk_decom_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct miscdevice *misc = filp->private_data;
	struct rk_decom *dec = container_of(misc, struct rk_decom, misc);
	struct rk_decom_req req;
	int ret;

	if (cmd != RK_DECOM_IOC_RUN)
		return -ENOTTY;

	if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
		return -EFAULT;

	ret = rk_decom_run(dec, &req);
	if (ret)
		return ret;

	if (copy_to_user((void __user *)arg, &req, sizeof(req)))
		return -EFAULT;

	return 0;
}

static const struct file_operations rk_decom_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = rk_decom_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int rk_decom_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rk_decom *dec;
	int irq, ret;

	dec = devm_kzalloc(dev, sizeof(*dec), GFP_KERNEL);
	if (!dec)
		return -ENOMEM;

	dec->dev = dev;
	mutex_init(&dec->lock);
	init_completion(&dec->done);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set 32-bit DMA mask\n");

	dec->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dec->regs))
		return PTR_ERR(dec->regs);

	dec->num_clocks = devm_clk_bulk_get_all(dev, &dec->clocks);
	if (dec->num_clocks < 0)
		return dev_err_probe(dev, dec->num_clocks, "failed to get clocks\n");

	dec->reset = devm_reset_control_get_optional_exclusive(dev, "dresetn");
	if (IS_ERR(dec->reset))
		return dev_err_probe(dev, PTR_ERR(dec->reset), "failed to get reset\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, rk_decom_irq, 0, dev_name(dev), dec);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	dec->misc.minor = MISC_DYNAMIC_MINOR;
	dec->misc.name = "rk-decom";
	dec->misc.fops = &rk_decom_fops;
	dec->misc.parent = dev;

	ret = misc_register(&dec->misc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register misc device\n");

	platform_set_drvdata(pdev, dec);
	return 0;
}

static void rk_decom_remove(struct platform_device *pdev)
{
	struct rk_decom *dec = platform_get_drvdata(pdev);

	misc_deregister(&dec->misc);
}

static const struct of_device_id rk_decom_of_match[] = {
	{ .compatible = "rockchip,rk3588-decom" },
	{ }
};
MODULE_DEVICE_TABLE(of, rk_decom_of_match);

static struct platform_driver rk_decom_driver = {
	.probe = rk_decom_probe,
	.remove = rk_decom_remove,
	.driver = {
		.name = "rockchip-decom",
		.of_match_table = rk_decom_of_match,
	},
};
module_platform_driver(rk_decom_driver);

MODULE_DESCRIPTION("Rockchip RK3588 hardware decompressor driver");
MODULE_LICENSE("GPL");
