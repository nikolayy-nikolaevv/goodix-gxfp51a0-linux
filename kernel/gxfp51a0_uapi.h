/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * Userspace ABI for the Goodix GXFP51A0 (Milan-SPI) kernel transport driver.
 */
#ifndef _UAPI_GXFP51A0_H
#define _UAPI_GXFP51A0_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define GXFP51A0_DEV_NAME	"gxfp51a0"
#define GXFP51A0_DEV_PATH	"/dev/gxfp51a0"
#define GXFP51A0_MAX_XFER_LEN	32768U

#define GXFP51A0_IOC_MAGIC	'G'

struct gxfp51a0_xfer {
	__u64 tx_buf;		/* userspace TX buffer pointer, or 0 */
	__u64 rx_buf;		/* userspace RX buffer pointer, or 0 */
	__u32 len;		/* transfer length in bytes (1..GXFP51A0_MAX_XFER_LEN) */
	__u32 speed_hz;		/* 0 = use device default speed */
	__u16 delay_usecs;	/* optional delay after transfer */
	__u16 reserved;
};

struct gxfp51a0_info {
	__u32 max_speed_hz;
	__u32 mode;
	__u32 bits_per_word;
	__s32 irq_gpio;		/* resolved global GPIO number, or -1 */
	__s32 reset_gpio;	/* resolved global GPIO number, or -1 */
	__s32 irq;		/* resolved Linux IRQ number, or -1 */
	__u32 irq_count;	/* total IRQ events observed */
	__u32 irq_level;	/* current IRQ line level (0/1), or 0xFFFFFFFF */
	__u32 suspend_count;	/* incremented on each S3 resume */
	__u32 reserved;
};

struct gxfp51a0_irq_wait {
	__u32 timeout_ms;	/* max wait time in milliseconds */
	__u32 want_level;	/* 1 = wait for HIGH (data ready), 0 = wait for LOW */
	__u32 level;		/* out: observed level */
	__u32 irq_count;	/* out: current IRQ count */
};

#define GXFP51A0_IOC_XFER		_IOWR(GXFP51A0_IOC_MAGIC, 1, struct gxfp51a0_xfer)
#define GXFP51A0_IOC_RESET		_IOW(GXFP51A0_IOC_MAGIC, 2, __u32)
#define GXFP51A0_IOC_GET_INFO		_IOR(GXFP51A0_IOC_MAGIC, 3, struct gxfp51a0_info)
#define GXFP51A0_IOC_WAIT_IRQ		_IOWR(GXFP51A0_IOC_MAGIC, 4, struct gxfp51a0_irq_wait)
#define GXFP51A0_IOC_GET_IRQ_LEVEL	_IOR(GXFP51A0_IOC_MAGIC, 5, __u32)

#endif /* _UAPI_GXFP51A0_H */
