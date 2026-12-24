// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm Camera Post Processor (CPP) 5.x, as found on MSM8994
 *
 * The CPP is a microcontroller-driven memory-to-memory engine (scaling,
 * wavelet noise reduction, sharpening). The host talks to its firmware
 * through a pair of FIFOs; frames are described by firmware messages.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include <uapi/linux/qcom-cpp.h>
#include <linux/sizes.h>

#define CPP_HW_VERSION			0x00
#define CPP_IRQGEN_STAT			0x04
#define CPP_IRQGEN_CLR			0x08
#define CPP_IRQGEN_MASK			0x0c
#define CPP_FIFO_TX_DATA		0x10
#define CPP_FIFO_TX_STAT		0x14
#define CPP_FIFO_RX_DATA		0x18
#define CPP_FIFO_RX_STAT		0x1c
#define CPP_BOOT_START			0x20
#define CPP_CLKEN_CTL			0x30

#define CPP_FIFO_NOT_EMPTY		BIT(1)
#define CPP_RX_FIFO_LEVEL		512

#define CPP_CMD_GET_BOOTLOADER_VER	0x1
#define CPP_CMD_FW_LOAD			0x2
#define CPP_CMD_EXEC_JUMP		0x3
#define CPP_CMD_GET_FW_VER		0xb
#define CPP_CMD_PROCESS_FRAME		0x6

#define CPP_MSG_CMD			0x3e646d63	/* "cmd>" */
#define CPP_MSG_OK			0x0a0a4b4f
#define CPP_MSG_TRAILER			0xabcdefaa
#define CPP_MSG_JUMP_ACK		0x1
#define CPP_MSG_FW_VER			0xc
#define CPP_MSG_FRAME_ACK		0x2
#define CPP_MSG_FRAME_NACK		0x3

/* Firmware 1.8 frame message: header and plane words, then 48 per stripe */
#define CPP_MSG_STRIPE_BASE		493
#define CPP_MSG_STRIPE_SIZE		48
#define CPP_MSG_MAX_WORDS		4096
#define CPP_STRIPE_RD_PNTR		8
#define CPP_STRIPE_WR_PNTR		20
#define CPP_PLANE_CFG			478
#define CPP_PLANE_CFG_TNR		BIT(6)

#define CPP_IRQ_TX_READY		BIT(3)
#define CPP_IRQ_ERRORS			0x7c0
#define CPP_FRAME_TIMEOUT_MS		300

#define CPP_START_ADDRESS		0x0
#define CPP_JUMP_ADDRESS		0x20

#define CPP_IRQ_MASK_DEFAULT		0x7c8

#define CPP_CORE_RATE			480000000

static const char * const cpp_clk_names[] = {
	"top_ahb", "ahb", "micro_ahb", "cpp_ahb", "cpp_axi", "core",
};

struct cpp_dev {
	struct device *dev;
	void __iomem *base;
	void __iomem *vbif;
	void __iomem *hw;
	struct clk_bulk_data clks[ARRAY_SIZE(cpp_clk_names)];
	struct clk *core_clk;
	struct reset_control *reset;
	struct icc_path *icc;
	const char *fw_name;
	int irq;

	struct mutex lock;
	bool fw_loaded;
	u32 hw_version;
	u32 fw_version;
	struct completion frame_done;
	u32 frame_status;
	u32 tx[64];

	struct miscdevice misc;
};

static void cpp_write(struct cpp_dev *cpp, u32 val)
{
	writel_relaxed(val, cpp->base + CPP_FIFO_RX_DATA);
}

/* One word from the firmware, or -ETIMEDOUT */
static int cpp_read(struct cpp_dev *cpp, u32 *val)
{
	u32 stat;
	int ret;

	ret = readl_relaxed_poll_timeout(cpp->base + CPP_FIFO_TX_STAT, stat,
					 stat & CPP_FIFO_NOT_EMPTY, 10, 2000);
	if (ret)
		return ret;

	*val = readl_relaxed(cpp->base + CPP_FIFO_TX_DATA);
	return 0;
}

/* Wait for the firmware to send @expect, skipping anything else */
static int cpp_poll(struct cpp_dev *cpp, u32 expect)
{
	unsigned int i;
	u32 val = 0;

	for (i = 0; i < 200; i++) {
		if (!cpp_read(cpp, &val) && val == expect)
			return 0;
		usleep_range(1000, 2000);
	}

	dev_err(cpp->dev, "expected %#x from the firmware, last %#x\n",
		expect, val);
	return -ETIMEDOUT;
}

static int cpp_wait_rx_empty(struct cpp_dev *cpp)
{
	u32 stat;

	return readl_relaxed_poll_timeout(cpp->base + CPP_FIFO_RX_STAT, stat,
					  !(stat & CPP_FIFO_NOT_EMPTY), 200, 100000);
}

static int cpp_load_fw(struct cpp_dev *cpp)
{
	const struct firmware *fw;
	const __le32 *words;
	u32 bl_version;
	size_t i;
	int ret;

	ret = request_firmware(&fw, cpp->fw_name, cpp->dev);
	if (ret) {
		dev_err(cpp->dev, "no firmware %s: %d\n", cpp->fw_name, ret);
		return ret;
	}

	if (!fw->size || fw->size % 4 || fw->size > SZ_64K) {
		dev_err(cpp->dev, "bad firmware size %zu\n", fw->size);
		ret = -EINVAL;
		goto out;
	}

	/* Boot the microcontroller into its loader */
	writel_relaxed(1, cpp->base + CPP_CLKEN_CTL);
	writel(1, cpp->base + CPP_BOOT_START);
	ret = cpp_poll(cpp, CPP_MSG_CMD);
	if (ret)
		goto out;

	writel(1, cpp->base + CPP_BOOT_START);
	ret = cpp_poll(cpp, CPP_MSG_CMD);
	if (ret)
		goto out;
	writel(0xffffffff, cpp->base + CPP_IRQGEN_CLR);

	cpp_write(cpp, CPP_CMD_FW_LOAD);
	cpp_write(cpp, fw->size);
	cpp_write(cpp, CPP_START_ADDRESS);

	ret = cpp_wait_rx_empty(cpp);
	words = (const __le32 *)fw->data;
	for (i = 0; !ret && i < fw->size / 4; i++) {
		cpp_write(cpp, le32_to_cpu(words[i]));
		if (i % CPP_RX_FIFO_LEVEL == 0)
			ret = cpp_wait_rx_empty(cpp);
	}
	if (ret) {
		dev_err(cpp->dev, "firmware upload stalled at word %zu\n", i);
		goto out;
	}

	writel(0, cpp->hw + 0xc);
	ret = cpp_poll(cpp, CPP_MSG_OK);
	if (!ret)
		ret = cpp_poll(cpp, CPP_MSG_CMD);
	if (ret)
		goto out;

	/* Run it */
	cpp_write(cpp, CPP_CMD_EXEC_JUMP);
	cpp_write(cpp, CPP_JUMP_ADDRESS);
	ret = cpp_poll(cpp, CPP_MSG_CMD);
	if (!ret)
		ret = cpp_poll(cpp, 0x1);
	if (!ret)
		ret = cpp_poll(cpp, CPP_MSG_JUMP_ACK);
	if (!ret)
		ret = cpp_poll(cpp, CPP_MSG_TRAILER);
	if (ret)
		goto out;

	cpp_write(cpp, CPP_CMD_GET_BOOTLOADER_VER);
	if (cpp_read(cpp, &bl_version))
		bl_version = 0;

	cpp_write(cpp, CPP_CMD_GET_FW_VER);
	cpp_write(cpp, CPP_MSG_CMD);
	cpp_write(cpp, 0x1);
	cpp_write(cpp, CPP_CMD_GET_FW_VER);
	cpp_write(cpp, CPP_MSG_TRAILER);
	ret = cpp_poll(cpp, CPP_MSG_CMD);
	if (!ret)
		ret = cpp_poll(cpp, 0x2);
	if (!ret)
		ret = cpp_poll(cpp, CPP_MSG_FW_VER);
	if (!ret)
		ret = cpp_read(cpp, &cpp->fw_version);
	if (!ret)
		ret = cpp_poll(cpp, CPP_MSG_TRAILER);
	if (ret)
		goto out;

	writel(CPP_IRQ_MASK_DEFAULT, cpp->base + CPP_IRQGEN_MASK);
	writel(0xffff, cpp->base + CPP_IRQGEN_CLR);

	cpp->fw_loaded = true;
	dev_info(cpp->dev, "HW %#010x, bootloader %#x, firmware %#010x\n",
		 cpp->hw_version, bl_version, cpp->fw_version);
out:
	release_firmware(fw);
	return ret;
}

static void cpp_handle_replies(struct cpp_dev *cpp)
{
	unsigned int n = readl_relaxed(cpp->base + CPP_FIFO_TX_STAT) >> 2;
	unsigned int i;

	n = min_t(unsigned int, n, ARRAY_SIZE(cpp->tx));
	for (i = 0; i < n; i++)
		cpp->tx[i] = readl_relaxed(cpp->base + CPP_FIFO_TX_DATA);

	/* "cmd>", length, message id, payload..., trailer */
	for (i = 0; i + 2 < n; i++) {
		if (cpp->tx[i] != CPP_MSG_CMD)
			continue;
		if (cpp->tx[i + 2] == CPP_MSG_FRAME_ACK ||
		    cpp->tx[i + 2] == CPP_MSG_FRAME_NACK) {
			cpp->frame_status = cpp->tx[i + 2];
			complete(&cpp->frame_done);
		} else {
			dev_dbg(cpp->dev, "firmware message %#x\n", cpp->tx[i + 2]);
		}
	}
}

static irqreturn_t cpp_irq(int irq, void *data)
{
	struct cpp_dev *cpp = data;
	u32 stat = readl_relaxed(cpp->base + CPP_IRQGEN_STAT);

	if (!stat)
		return IRQ_NONE;

	if (cpp->fw_loaded && (stat & CPP_IRQ_TX_READY))
		cpp_handle_replies(cpp);
	if (stat & CPP_IRQ_ERRORS)
		dev_err_ratelimited(cpp->dev, "error interrupt %#x\n", stat);

	writel_relaxed(stat, cpp->base + CPP_IRQGEN_CLR);
	return IRQ_HANDLED;
}

/*
 * Send one frame message. The stripe pointer words hold offsets into the
 * input and output buffers; the buffer addresses are added here.
 */
static int cpp_process_frame(struct cpp_dev *cpp, u32 *msg, size_t words,
			     u32 in_addr, u32 out_addr)
{
	unsigned int stripes, i;
	unsigned long left;
	int ret;

	if (words < CPP_MSG_STRIPE_BASE + CPP_MSG_STRIPE_SIZE + 1 ||
	    (words - CPP_MSG_STRIPE_BASE - 1) % CPP_MSG_STRIPE_SIZE ||
	    msg[0] != CPP_MSG_CMD || msg[words - 1] != CPP_MSG_TRAILER)
		return -EINVAL;

	for (i = 0; i < 3; i++)
		if (msg[CPP_PLANE_CFG + 5 * i] & CPP_PLANE_CFG_TNR)
			return -EINVAL;

	stripes = (words - CPP_MSG_STRIPE_BASE - 1) / CPP_MSG_STRIPE_SIZE;
	msg[1] = CPP_MSG_STRIPE_BASE - 2 + stripes * CPP_MSG_STRIPE_SIZE;

	for (i = 0; i < stripes; i++) {
		u32 *s = msg + CPP_MSG_STRIPE_BASE + i * CPP_MSG_STRIPE_SIZE;
		unsigned int j;

		s[CPP_STRIPE_RD_PNTR] += in_addr;
		for (j = 0; j < 4; j++)
			s[CPP_STRIPE_WR_PNTR + j] += out_addr;
	}

	reinit_completion(&cpp->frame_done);
	cpp->frame_status = 0;

	cpp_write(cpp, CPP_CMD_PROCESS_FRAME);
	for (i = 0; i < words; i++) {
		if (i % CPP_RX_FIFO_LEVEL == 0) {
			ret = cpp_wait_rx_empty(cpp);
			if (ret)
				return ret;
		}
		cpp_write(cpp, msg[i]);
	}

	left = wait_for_completion_timeout(&cpp->frame_done,
					   msecs_to_jiffies(CPP_FRAME_TIMEOUT_MS));
	if (!left) {
		dev_err(cpp->dev, "frame timed out\n");
		cpp->fw_loaded = false;
		return -ETIMEDOUT;
	}

	return cpp->frame_status == CPP_MSG_FRAME_ACK ? 0 : -EIO;
}

static int cpp_runtime_resume(struct device *dev)
{
	struct cpp_dev *cpp = dev_get_drvdata(dev);
	int ret;

	ret = icc_set_bw(cpp->icc, 0, MBps_to_icc(1000));
	if (ret)
		return ret;

	/* The microcontroller needs 10 ms in reset to clear its registers */
	reset_control_assert(cpp->reset);
	usleep_range(10000, 12000);
	reset_control_deassert(cpp->reset);
	usleep_range(1000, 1200);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(cpp->clks), cpp->clks);
	if (ret)
		goto err_icc;

	cpp->hw_version = readl(cpp->hw + 0x0);
	writel(1, cpp->vbif + 0x4);
	cpp->fw_loaded = false;
	return 0;

err_icc:
	icc_set_bw(cpp->icc, 0, 0);
	return ret;
}

static int cpp_runtime_suspend(struct device *dev)
{
	struct cpp_dev *cpp = dev_get_drvdata(dev);

	writel(0, cpp->base + CPP_IRQGEN_MASK);
	clk_bulk_disable_unprepare(ARRAY_SIZE(cpp->clks), cpp->clks);
	icc_set_bw(cpp->icc, 0, 0);
	cpp->fw_loaded = false;
	return 0;
}

struct cpp_dmabuf {
	struct dma_buf *buf;
	struct dma_buf_attachment *att;
	struct sg_table *sgt;
};

static void cpp_dmabuf_put(struct cpp_dmabuf *d)
{
	if (d->sgt)
		dma_buf_unmap_attachment_unlocked(d->att, d->sgt, DMA_BIDIRECTIONAL);
	if (d->att)
		dma_buf_detach(d->buf, d->att);
	if (d->buf)
		dma_buf_put(d->buf);
}

/* Map a dma-buf through the CPP SMMU; returns its device address */
static int cpp_dmabuf_get(struct cpp_dev *cpp, int fd, u32 offset,
			  struct cpp_dmabuf *d, u32 *addr)
{
	dma_addr_t base;

	d->buf = dma_buf_get(fd);
	if (IS_ERR(d->buf)) {
		int ret = PTR_ERR(d->buf);

		d->buf = NULL;
		return ret;
	}
	if (offset >= d->buf->size)
		return -EINVAL;

	d->att = dma_buf_attach(d->buf, cpp->dev);
	if (IS_ERR(d->att)) {
		int ret = PTR_ERR(d->att);

		d->att = NULL;
		return ret;
	}

	d->sgt = dma_buf_map_attachment_unlocked(d->att, DMA_BIDIRECTIONAL);
	if (IS_ERR(d->sgt)) {
		int ret = PTR_ERR(d->sgt);

		d->sgt = NULL;
		return ret;
	}

	/* the SMMU maps the whole buffer at one contiguous address range */
	base = sg_dma_address(d->sgt->sgl);
	if (upper_32_bits(base) || sg_dma_len(d->sgt->sgl) < d->buf->size)
		return -EINVAL;

	*addr = lower_32_bits(base) + offset;
	return 0;
}

static long cpp_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct cpp_dev *cpp = container_of(f->private_data, struct cpp_dev, misc);
	struct cpp_dmabuf in = {}, out = {};
	struct qcom_cpp_frame frame;
	u32 in_addr, out_addr;
	u32 *msg;
	int ret;

	if (cmd != QCOM_CPP_IOC_PROCESS)
		return -ENOTTY;
	if (copy_from_user(&frame, (void __user *)arg, sizeof(frame)))
		return -EFAULT;
	if (!frame.words || frame.words > QCOM_CPP_MSG_MAX_WORDS || frame.reserved)
		return -EINVAL;

	msg = memdup_array_user(u64_to_user_ptr(frame.msg), frame.words, sizeof(u32));
	if (IS_ERR(msg))
		return PTR_ERR(msg);

	ret = cpp_dmabuf_get(cpp, frame.in_fd, frame.in_offset, &in, &in_addr);
	if (!ret)
		ret = cpp_dmabuf_get(cpp, frame.out_fd, frame.out_offset, &out, &out_addr);
	if (ret)
		goto out;

	mutex_lock(&cpp->lock);
	ret = pm_runtime_resume_and_get(cpp->dev);
	if (!ret) {
		if (!cpp->fw_loaded)
			ret = cpp_load_fw(cpp);
		if (!ret)
			ret = cpp_process_frame(cpp, msg, frame.words, in_addr, out_addr);
		pm_runtime_mark_last_busy(cpp->dev);
		pm_runtime_put_autosuspend(cpp->dev);
	}
	mutex_unlock(&cpp->lock);

out:
	cpp_dmabuf_put(&out);
	cpp_dmabuf_put(&in);
	kfree(msg);
	return ret;
}

static const struct file_operations cpp_misc_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = cpp_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int cpp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct cpp_dev *cpp;
	unsigned int i;
	int ret;

	cpp = devm_kzalloc(dev, sizeof(*cpp), GFP_KERNEL);
	if (!cpp)
		return -ENOMEM;
	cpp->dev = dev;
	mutex_init(&cpp->lock);
	init_completion(&cpp->frame_done);
	platform_set_drvdata(pdev, cpp);

	/* The CPP takes one address a buffer: do not split the mappings */
	dma_set_max_seg_size(dev, UINT_MAX);

	cpp->base = devm_platform_ioremap_resource_byname(pdev, "cpp");
	if (IS_ERR(cpp->base))
		return PTR_ERR(cpp->base);
	cpp->vbif = devm_platform_ioremap_resource_byname(pdev, "vbif");
	if (IS_ERR(cpp->vbif))
		return PTR_ERR(cpp->vbif);
	cpp->hw = devm_platform_ioremap_resource_byname(pdev, "hw");
	if (IS_ERR(cpp->hw))
		return PTR_ERR(cpp->hw);

	for (i = 0; i < ARRAY_SIZE(cpp_clk_names); i++)
		cpp->clks[i].id = cpp_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(cpp->clks), cpp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "clocks\n");
	cpp->core_clk = cpp->clks[ARRAY_SIZE(cpp_clk_names) - 1].clk;

	ret = clk_set_rate(cpp->core_clk, CPP_CORE_RATE);
	if (ret)
		return dev_err_probe(dev, ret, "core clock rate\n");

	cpp->reset = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(cpp->reset))
		return dev_err_probe(dev, PTR_ERR(cpp->reset), "reset\n");

	cpp->icc = devm_of_icc_get(dev, NULL);
	if (IS_ERR(cpp->icc))
		return dev_err_probe(dev, PTR_ERR(cpp->icc), "interconnect\n");

	if (of_property_read_string(dev->of_node, "firmware-name", &cpp->fw_name))
		cpp->fw_name = "qcom/msm8994/cpp_firmware_v1_8_0.fw";

	cpp->irq = platform_get_irq(pdev, 0);
	if (cpp->irq < 0)
		return cpp->irq;
	ret = devm_request_irq(dev, cpp->irq, cpp_irq, 0, dev_name(dev), cpp);
	if (ret)
		return ret;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	cpp->misc.minor = MISC_DYNAMIC_MINOR;
	cpp->misc.name = "qcom-cpp";
	cpp->misc.fops = &cpp_misc_fops;
	cpp->misc.parent = dev;
	return misc_register(&cpp->misc);
}

static void cpp_remove(struct platform_device *pdev)
{
	struct cpp_dev *cpp = platform_get_drvdata(pdev);

	misc_deregister(&cpp->misc);
}

static const struct dev_pm_ops cpp_pm_ops = {
	RUNTIME_PM_OPS(cpp_runtime_suspend, cpp_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id cpp_of_match[] = {
	{ .compatible = "qcom,msm8994-cpp" },
	{ }
};
MODULE_DEVICE_TABLE(of, cpp_of_match);

static struct platform_driver cpp_driver = {
	.probe = cpp_probe,
	.remove = cpp_remove,
	.driver = {
		.name = "qcom-cpp",
		.of_match_table = cpp_of_match,
		.pm = pm_ptr(&cpp_pm_ops),
	},
};
module_platform_driver(cpp_driver);

MODULE_DESCRIPTION("Qualcomm Camera Post Processor driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
