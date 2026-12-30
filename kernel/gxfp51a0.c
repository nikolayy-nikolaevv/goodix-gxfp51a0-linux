// SPDX-License-Identifier: GPL-2.0
/*
 * gxfp51a0 - Goodix GXFP51A0 (Milan-SPI) kernel transport driver
 *
 * Dynamically binds to ACPI device GXFP51A0 on SPI, resolves IRQ and reset
 * GPIOs from ACPI _CRS (no hardcoded GPIO numbers), configures SPI_MODE_0 |
 * SPI_CS_HIGH at up to 10 MHz, and exposes a mutex-serialized /dev/gxfp51a0
 * character device with poll()-able IRQ notification and S3 suspend/resume PM.
 */

#include <linux/acpi.h>
#include <linux/atomic.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include "gxfp51a0_uapi.h"

#define GXFP51A0_DEFAULT_MAX_SPEED_HZ	10000000U
#define GXFP51A0_RESET_MIN_MS		1U
#define GXFP51A0_RESET_MAX_MS		500U
#define GXFP51A0_RESET_DEFAULT_MS	10U
#define GXFP51A0_BOOT_SETTLE_MS		150U

struct gxfp51a0_dev {
	struct spi_device	*spi;
	struct miscdevice	misc;
	struct gpio_desc	*irq_gpio;
	struct gpio_desc	*reset_gpio;
	int			irq;

	struct mutex		io_lock;
	spinlock_t		irq_lock;
	wait_queue_head_t	irq_wq;
	atomic_t		irq_count;
	atomic_t		suspend_count;
	bool			irq_masked;
	bool			irq_pending;

	u8			*tx_buf;
	u8			*rx_buf;
};

static int gxfp51a0_read_irq_level(struct gxfp51a0_dev *g)
{
	if (!g->irq_gpio)
		return -ENODEV;
	return gpiod_get_value_cansleep(g->irq_gpio);
}

static void gxfp51a0_irq_enable_if_needed(struct gxfp51a0_dev *g)
{
	unsigned long flags;
	bool do_enable = false;

	if (g->irq < 0)
		return;

	spin_lock_irqsave(&g->irq_lock, flags);
	if (g->irq_masked) {
		g->irq_masked = false;
		g->irq_pending = false;
		do_enable = true;
	}
	spin_unlock_irqrestore(&g->irq_lock, flags);

	if (do_enable)
		enable_irq(g->irq);
}

static void gxfp51a0_irq_disable_sync(struct gxfp51a0_dev *g)
{
	unsigned long flags;
	bool do_disable = false;

	if (g->irq < 0)
		return;

	spin_lock_irqsave(&g->irq_lock, flags);
	if (!g->irq_masked) {
		g->irq_masked = true;
		do_disable = true;
	}
	spin_unlock_irqrestore(&g->irq_lock, flags);

	if (do_disable)
		disable_irq(g->irq);
}

/*
 * ACPI GpioInt is Level, ActiveHigh. Mask the IRQ immediately on assertion to
 * avoid an IRQ storm while userspace schedules its SPI read; it is re-enabled
 * once the line returns LOW or when userspace polls/waits for the next event.
 */
static irqreturn_t gxfp51a0_isr(int irq, void *dev_id)
{
	struct gxfp51a0_dev *g = dev_id;
	unsigned long flags;

	atomic_inc(&g->irq_count);

	spin_lock_irqsave(&g->irq_lock, flags);
	g->irq_pending = true;
	if (!g->irq_masked) {
		g->irq_masked = true;
		disable_irq_nosync(irq);
	}
	spin_unlock_irqrestore(&g->irq_lock, flags);

	wake_up_interruptible(&g->irq_wq);
	return IRQ_HANDLED;
}

static void gxfp51a0_hw_reset_locked(struct gxfp51a0_dev *g, u32 pulse_ms)
{
	if (!g->reset_gpio)
		return;

	if (pulse_ms < GXFP51A0_RESET_MIN_MS)
		pulse_ms = GXFP51A0_RESET_DEFAULT_MS;
	if (pulse_ms > GXFP51A0_RESET_MAX_MS)
		pulse_ms = GXFP51A0_RESET_MAX_MS;

	gxfp51a0_irq_disable_sync(g);

	/* Active-HIGH reset: drive HIGH to assert reset, LOW to run. */
	gpiod_set_value_cansleep(g->reset_gpio, 1);
	msleep(pulse_ms);
	gpiod_set_value_cansleep(g->reset_gpio, 0);
	msleep(GXFP51A0_BOOT_SETTLE_MS);

	if (gxfp51a0_read_irq_level(g) == 0)
		gxfp51a0_irq_enable_if_needed(g);
}

static int gxfp51a0_do_xfer_locked(struct gxfp51a0_dev *g,
				   const struct gxfp51a0_xfer *xf)
{
	struct spi_transfer t = { 0 };
	struct spi_message m;
	int ret;

	if (xf->len == 0 || xf->len > GXFP51A0_MAX_XFER_LEN)
		return -EINVAL;
	if (!xf->tx_buf && !xf->rx_buf)
		return -EINVAL;

	if (xf->tx_buf) {
		if (copy_from_user(g->tx_buf,
				   (const void __user *)(uintptr_t)xf->tx_buf,
				   xf->len))
			return -EFAULT;
		t.tx_buf = g->tx_buf;
	}

	if (xf->rx_buf) {
		memset(g->rx_buf, 0, xf->len);
		t.rx_buf = g->rx_buf;
	}

	t.len = xf->len;
	t.speed_hz = xf->speed_hz ? min(xf->speed_hz, g->spi->max_speed_hz)
				  : g->spi->max_speed_hz;
	t.bits_per_word = g->spi->bits_per_word;
	if (xf->delay_usecs) {
		t.delay.value = xf->delay_usecs;
		t.delay.unit = SPI_DELAY_UNIT_USECS;
	}

	spi_message_init(&m);
	spi_message_add_tail(&t, &m);
	ret = spi_sync(g->spi, &m);
	if (ret)
		return ret;

	if (xf->rx_buf) {
		if (copy_to_user((void __user *)(uintptr_t)xf->rx_buf,
				 g->rx_buf, xf->len))
			return -EFAULT;
	}

	return 0;
}

static int gxfp51a0_wait_irq(struct gxfp51a0_dev *g,
			     struct gxfp51a0_irq_wait *w)
{
	unsigned long deadline;
	int lvl;
	long ret;

	if (w->want_level > 1)
		return -EINVAL;

	if (w->timeout_ms == 0) {
		lvl = gxfp51a0_read_irq_level(g);
		if (lvl < 0)
			return lvl;
		w->level = (u32)lvl;
		w->irq_count = (u32)atomic_read(&g->irq_count);
		return (lvl == (int)w->want_level) ? 0 : -ETIMEDOUT;
	}

	if (w->want_level == 0) {
		deadline = jiffies + msecs_to_jiffies(w->timeout_ms);
		for (;;) {
			lvl = gxfp51a0_read_irq_level(g);
			if (lvl < 0)
				return lvl;
			if (lvl == 0) {
				gxfp51a0_irq_enable_if_needed(g);
				w->level = 0;
				w->irq_count = (u32)atomic_read(&g->irq_count);
				return 0;
			}
			if (time_after_eq(jiffies, deadline)) {
				w->level = (u32)lvl;
				w->irq_count = (u32)atomic_read(&g->irq_count);
				return -ETIMEDOUT;
			}
			if (msleep_interruptible(1))
				return -ERESTARTSYS;
		}
	}

	/* want_level == 1: check current level first, then sleep on waitqueue */
	lvl = gxfp51a0_read_irq_level(g);
	if (lvl > 0) {
		w->level = 1;
		w->irq_count = (u32)atomic_read(&g->irq_count);
		return 0;
	}

	if (g->irq >= 0) {
		gxfp51a0_irq_enable_if_needed(g);
		ret = wait_event_interruptible_timeout(
			g->irq_wq,
			g->irq_pending || gxfp51a0_read_irq_level(g) > 0,
			msecs_to_jiffies(w->timeout_ms));
		if (ret < 0)
			return (int)ret;
		lvl = gxfp51a0_read_irq_level(g);
		w->level = (lvl >= 0) ? (u32)lvl : (g->irq_pending ? 1U : 0U);
		w->irq_count = (u32)atomic_read(&g->irq_count);
		return (w->level == 1) ? 0 : -ETIMEDOUT;
	}

	/* Fallback polling if no IRQ number was allocated */
	deadline = jiffies + msecs_to_jiffies(w->timeout_ms);
	for (;;) {
		lvl = gxfp51a0_read_irq_level(g);
		if (lvl < 0)
			return lvl;
		if (lvl > 0) {
			w->level = 1;
			w->irq_count = (u32)atomic_read(&g->irq_count);
			return 0;
		}
		if (time_after_eq(jiffies, deadline)) {
			w->level = 0;
			w->irq_count = (u32)atomic_read(&g->irq_count);
			return -ETIMEDOUT;
		}
		if (msleep_interruptible(1))
			return -ERESTARTSYS;
	}
}

static long gxfp51a0_ioctl(struct file *file, unsigned int cmd,
			   unsigned long arg)
{
	struct gxfp51a0_dev *g = container_of(file->private_data,
					      struct gxfp51a0_dev, misc);
	void __user *uarg = (void __user *)arg;
	int ret;

	switch (cmd) {
	case GXFP51A0_IOC_XFER: {
		struct gxfp51a0_xfer xf;

		if (copy_from_user(&xf, uarg, sizeof(xf)))
			return -EFAULT;
		if (mutex_lock_interruptible(&g->io_lock))
			return -ERESTARTSYS;
		ret = gxfp51a0_do_xfer_locked(g, &xf);
		mutex_unlock(&g->io_lock);
		return ret;
	}

	case GXFP51A0_IOC_RESET: {
		u32 pulse_ms = GXFP51A0_RESET_DEFAULT_MS;

		if (uarg && copy_from_user(&pulse_ms, uarg, sizeof(pulse_ms)))
			return -EFAULT;
		if (mutex_lock_interruptible(&g->io_lock))
			return -ERESTARTSYS;
		gxfp51a0_hw_reset_locked(g, pulse_ms);
		mutex_unlock(&g->io_lock);
		return 0;
	}

	case GXFP51A0_IOC_GET_INFO: {
		struct gxfp51a0_info info = { 0 };
		int lvl = gxfp51a0_read_irq_level(g);

		info.max_speed_hz = g->spi->max_speed_hz;
		info.mode = g->spi->mode;
		info.bits_per_word = g->spi->bits_per_word;
		info.irq_gpio = g->irq_gpio ? desc_to_gpio(g->irq_gpio) : -1;
		info.reset_gpio = g->reset_gpio ? desc_to_gpio(g->reset_gpio) : -1;
		info.irq = g->irq;
		info.irq_count = (u32)atomic_read(&g->irq_count);
		info.irq_level = (lvl >= 0) ? (u32)lvl : 0xFFFFFFFFU;
		info.suspend_count = (u32)atomic_read(&g->suspend_count);
		if (copy_to_user(uarg, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}

	case GXFP51A0_IOC_WAIT_IRQ: {
		struct gxfp51a0_irq_wait w;

		if (copy_from_user(&w, uarg, sizeof(w)))
			return -EFAULT;
		ret = gxfp51a0_wait_irq(g, &w);
		if (copy_to_user(uarg, &w, sizeof(w)))
			return -EFAULT;
		return ret;
	}

	case GXFP51A0_IOC_GET_IRQ_LEVEL: {
		int lvl = gxfp51a0_read_irq_level(g);
		u32 val;

		if (lvl < 0)
			return lvl;
		val = (u32)lvl;
		if (copy_to_user(uarg, &val, sizeof(val)))
			return -EFAULT;
		return 0;
	}

	default:
		return -ENOTTY;
	}
}

static __poll_t gxfp51a0_poll(struct file *file, poll_table *wait)
{
	struct gxfp51a0_dev *g = container_of(file->private_data,
					      struct gxfp51a0_dev, misc);
	int lvl;

	poll_wait(file, &g->irq_wq, wait);

	lvl = gxfp51a0_read_irq_level(g);
	if (lvl > 0)
		return EPOLLIN | EPOLLRDNORM;

	/* Line is LOW; re-arm IRQ so the next rising/high event wakes poll() */
	gxfp51a0_irq_enable_if_needed(g);

	if (gxfp51a0_read_irq_level(g) > 0)
		return EPOLLIN | EPOLLRDNORM;

	return 0;
}

static const struct file_operations gxfp51a0_fops = {
	.owner		= THIS_MODULE,
	.unlocked_ioctl	= gxfp51a0_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.poll		= gxfp51a0_poll,
};

static int gxfp51a0_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct acpi_device *adev = ACPI_COMPANION(dev);
	struct gxfp51a0_dev *g;
	int ret, i;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;

	g->spi = spi;
	g->irq = -ENODEV;
	mutex_init(&g->io_lock);
	spin_lock_init(&g->irq_lock);
	init_waitqueue_head(&g->irq_wq);
	atomic_set(&g->irq_count, 0);
	atomic_set(&g->suspend_count, 0);

	g->tx_buf = devm_kzalloc(dev, GXFP51A0_MAX_XFER_LEN, GFP_KERNEL);
	g->rx_buf = devm_kzalloc(dev, GXFP51A0_MAX_XFER_LEN, GFP_KERNEL);
	if (!g->tx_buf || !g->rx_buf)
		return -ENOMEM;

	spi_set_drvdata(spi, g);

	/*
	 * Milan-SPI requires SPI_MODE_0 | SPI_CS_HIGH, 8 bits/word, up to 10 MHz.
	 */
	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0 | SPI_CS_HIGH;
	if (!spi->max_speed_hz || spi->max_speed_hz > GXFP51A0_DEFAULT_MAX_SPEED_HZ)
		spi->max_speed_hz = GXFP51A0_DEFAULT_MAX_SPEED_HZ;

	ret = spi_setup(spi);
	if (ret) {
		dev_err(dev, "spi_setup(mode=0x%x, max_speed=%u) failed: %d\n",
			spi->mode, spi->max_speed_hz, ret);
		return ret;
	}

	/*
	 * Dynamically resolve GPIOs from ACPI _CRS:
	 *   index 0: GpioInt (IRQ, level active-HIGH)
	 *   index 1: GpioIo  (Reset, output, active-HIGH; LOW = normal run)
	 * Never hardcode platform-specific GPIO numbers.
	 */
	for (i = 0; i < 2; i++) {
		struct gpio_desc *d;
		int dir;

		d = devm_gpiod_get_index_optional(dev, NULL, i, GPIOD_ASIS);
		if (IS_ERR(d)) {
			dev_warn(dev, "ACPI GPIO index %d error: %ld\n",
				 i, PTR_ERR(d));
			continue;
		}
		if (!d)
			continue;

		dir = gpiod_get_direction(d);
		dev_info(dev, "ACPI GPIO index %d: gpio=%d dir=%s val=%d\n",
			 i, desc_to_gpio(d),
			 dir == 0 ? "out" : (dir == 1 ? "in" : "unknown"),
			 gpiod_get_value_cansleep(d));

		if (i == 1 && !g->reset_gpio)
			g->reset_gpio = d;
		else if (i == 0 && !g->irq_gpio)
			g->irq_gpio = d;
	}

	if (!g->reset_gpio) {
		dev_err(dev, "failed to acquire reset GPIO (ACPI index 1)\n");
		return -ENODEV;
	}

	/* Hold reset LOW during normal operation so the STM32F411 MCU runs. */
	ret = gpiod_direction_output(g->reset_gpio, 0);
	if (ret) {
		dev_err(dev, "failed to set reset GPIO low: %d\n", ret);
		return ret;
	}

	if (g->irq_gpio) {
		ret = gpiod_direction_input(g->irq_gpio);
		if (ret)
			dev_warn(dev, "failed to set IRQ GPIO as input: %d\n", ret);
	}

	g->irq = spi->irq > 0 ? spi->irq
			      : (adev ? acpi_dev_gpio_irq_get(adev, 0) : -ENODEV);
	if (g->irq > 0) {
		/* Request masked initially; enable once line is verified LOW. */
		g->irq_masked = true;
		ret = devm_request_threaded_irq(dev, g->irq, NULL,
						gxfp51a0_isr,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						GXFP51A0_DEV_NAME, g);
		if (ret) {
			dev_warn(dev, "request_threaded_irq(%d) failed: %d\n",
				 g->irq, ret);
			g->irq = -ENODEV;
			g->irq_masked = false;
		} else if (gxfp51a0_read_irq_level(g) == 0) {
			gxfp51a0_irq_enable_if_needed(g);
		}
	} else {
		dev_warn(dev, "no ACPI GpioInt IRQ available (%d); using GPIO polling\n",
			 g->irq);
		g->irq = -ENODEV;
	}

	g->misc.minor = MISC_DYNAMIC_MINOR;
	g->misc.name = GXFP51A0_DEV_NAME;
	g->misc.fops = &gxfp51a0_fops;
	g->misc.parent = dev;

	ret = misc_register(&g->misc);
	if (ret) {
		dev_err(dev, "misc_register(/dev/%s) failed: %d\n",
			GXFP51A0_DEV_NAME, ret);
		return ret;
	}

	dev_info(dev,
		 "probed %s: mode=0x%x bits=%u max_speed=%u Hz reset_gpio=%d irq_gpio=%d irq=%d irq_lvl=%d -> /dev/%s\n",
		 adev ? acpi_dev_name(adev) : dev_name(dev),
		 spi->mode, spi->bits_per_word, spi->max_speed_hz,
		 desc_to_gpio(g->reset_gpio),
		 g->irq_gpio ? desc_to_gpio(g->irq_gpio) : -1,
		 g->irq, gxfp51a0_read_irq_level(g),
		 GXFP51A0_DEV_NAME);

	return 0;
}

static void gxfp51a0_remove(struct spi_device *spi)
{
	struct gxfp51a0_dev *g = spi_get_drvdata(spi);

	gxfp51a0_irq_disable_sync(g);
	misc_deregister(&g->misc);
	dev_info(&spi->dev, "removed /dev/%s\n", GXFP51A0_DEV_NAME);
}

static int gxfp51a0_suspend(struct device *dev)
{
	struct gxfp51a0_dev *g = dev_get_drvdata(dev);

	mutex_lock(&g->io_lock);
	gxfp51a0_irq_disable_sync(g);
	/* Assert active-HIGH reset to cleanly park MCU during S3 suspend. */
	if (g->reset_gpio)
		gpiod_set_value_cansleep(g->reset_gpio, 1);
	mutex_unlock(&g->io_lock);

	dev_info(dev, "suspended (reset asserted)\n");
	return 0;
}

static int gxfp51a0_resume(struct device *dev)
{
	struct gxfp51a0_dev *g = dev_get_drvdata(dev);

	mutex_lock(&g->io_lock);
	if (g->reset_gpio) {
		gpiod_set_value_cansleep(g->reset_gpio, 0);
		msleep(20);
	}
	atomic_inc(&g->suspend_count);
	if (gxfp51a0_read_irq_level(g) == 0)
		gxfp51a0_irq_enable_if_needed(g);
	mutex_unlock(&g->io_lock);

	dev_info(dev, "resumed (reset released, suspend_count=%d, irq_lvl=%d)\n",
		 atomic_read(&g->suspend_count), gxfp51a0_read_irq_level(g));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(gxfp51a0_pm_ops,
				gxfp51a0_suspend, gxfp51a0_resume);

static const struct acpi_device_id gxfp51a0_acpi_match[] = {
	{ "GXFP51A0", 0 },
	{ }
};
MODULE_DEVICE_TABLE(acpi, gxfp51a0_acpi_match);

static struct spi_driver gxfp51a0_spi_driver = {
	.driver = {
		.name			= GXFP51A0_DEV_NAME,
		.acpi_match_table	= gxfp51a0_acpi_match,
		.pm			= pm_sleep_ptr(&gxfp51a0_pm_ops),
	},
	.probe	= gxfp51a0_probe,
	.remove	= gxfp51a0_remove,
};
module_spi_driver(gxfp51a0_spi_driver);

MODULE_AUTHOR("Huawei MateBook D 14 GXFP51A0 Linux Driver");
MODULE_DESCRIPTION("Goodix GXFP51A0 Milan-SPI fingerprint transport driver");
MODULE_LICENSE("GPL");
MODULE_VERSION("1.0.0");
