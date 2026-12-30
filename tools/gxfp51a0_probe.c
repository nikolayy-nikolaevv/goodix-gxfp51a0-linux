/*
 * gxfp51a0_probe - Safe hardware probe for Goodix GXFP51A0 via /dev/gxfp51a0
 *
 * Executes ONLY safe read/query commands (NOP, 0xA8 GetEvkVersion, and
 * optionally 0x82 Chip ID). NEVER sends 0xF0 (firmware upgrade).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "../kernel/gxfp51a0_uapi.h"

static void sleep_us(long usec)
{
	struct timespec ts = {
		.tv_sec = usec / 1000000L,
		.tv_nsec = (usec % 1000000L) * 1000L,
	};
	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

static uint8_t body_checksum(const uint8_t *buf, size_t len)
{
	uint8_t sum = 0;
	for (size_t i = 0; i < len; i++)
		sum = (uint8_t)(sum + buf[i]);
	return (uint8_t)(0xAAU - sum);
}

static void hexdump(const char *label, const uint8_t *buf, size_t len)
{
	printf("%s (%zu bytes):", label, len);
	for (size_t i = 0; i < len && i < 64; i++)
		printf(" %02x", buf[i]);
	if (len > 64)
		printf(" ...");
	printf("\n");
}

static int spi_tx(int fd, const uint8_t *buf, size_t len, uint32_t speed_hz)
{
	struct gxfp51a0_xfer xf = {
		.tx_buf = (uintptr_t)buf,
		.rx_buf = 0,
		.len = (uint32_t)len,
		.speed_hz = speed_hz,
	};
	return ioctl(fd, GXFP51A0_IOC_XFER, &xf);
}

static int spi_rx(int fd, uint8_t *buf, size_t len, uint32_t speed_hz)
{
	struct gxfp51a0_xfer xf = {
		.tx_buf = 0,
		.rx_buf = (uintptr_t)buf,
		.len = (uint32_t)len,
		.speed_hz = speed_hz,
	};
	return ioctl(fd, GXFP51A0_IOC_XFER, &xf);
}

/*
 * Milan-SPI outer frame:
 *   TX #1 (4 bytes): [type (0xA0)] [len_lo] [len_hi] [(b0+b1+b2) & 0xFF]
 *   2 ms gap
 *   TX #2 (len bytes): inner message body
 */
static int send_frame(int fd, uint8_t type, const uint8_t *body, size_t len,
		      uint32_t speed_hz)
{
	uint8_t hdr[4];

	/* Safety guardrail: NEVER allow 0xF0 firmware upgrade command */
	if (len > 0 && body[0] == 0xF0) {
		fprintf(stderr, "REFUSED: 0xF0 firmware upgrade command is forbidden!\n");
		return -1;
	}

	hdr[0] = type;
	hdr[1] = (uint8_t)(len & 0xFFU);
	hdr[2] = (uint8_t)((len >> 8) & 0xFFU);
	hdr[3] = (uint8_t)(hdr[0] + hdr[1] + hdr[2]);

	if (spi_tx(fd, hdr, sizeof(hdr), speed_hz) < 0) {
		perror("spi_tx(hdr)");
		return -1;
	}
	sleep_us(2000);
	if (spi_tx(fd, body, len, speed_hz) < 0) {
		perror("spi_tx(body)");
		return -1;
	}
	return 0;
}

static int wait_irq_poll(int fd, int timeout_ms)
{
	struct pollfd pfd = {
		.fd = fd,
		.events = POLLIN,
	};
	int r = poll(&pfd, 1, timeout_ms);
	if (r < 0) {
		perror("poll");
		return -1;
	}
	if (r == 0)
		return -ETIMEDOUT;
	return 0;
}

static int recv_frame(int fd, uint8_t *type_out, uint8_t *body, size_t cap,
		      size_t *len_out, uint32_t speed_hz, int timeout_ms)
{
	uint8_t hdr[4] = { 0 };
	size_t blen;
	int r;

	r = wait_irq_poll(fd, timeout_ms);
	if (r < 0)
		return r;

	if (spi_rx(fd, hdr, sizeof(hdr), speed_hz) < 0) {
		perror("spi_rx(hdr)");
		return -1;
	}

	if (hdr[0] == 0xFF && hdr[1] == 0xFF && hdr[2] == 0xFF && hdr[3] == 0xFF) {
		fprintf(stderr, "rx hdr: ff ff ff ff (idle wire)\n");
		return -2;
	}

	if ((uint8_t)(hdr[0] + hdr[1] + hdr[2]) != hdr[3]) {
		fprintf(stderr, "rx hdr bad checksum: %02x %02x %02x %02x\n",
			hdr[0], hdr[1], hdr[2], hdr[3]);
		return -3;
	}

	blen = (size_t)hdr[1] | ((size_t)hdr[2] << 8);
	if (blen == 0 || blen > cap) {
		fprintf(stderr, "rx hdr invalid len %zu\n", blen);
		return -4;
	}

	for (size_t off = 0; off < blen; ) {
		size_t chunk = (blen - off > 4096) ? 4096 : (blen - off);
		if (spi_rx(fd, body + off, chunk, speed_hz) < 0) {
			perror("spi_rx(body)");
			return -1;
		}
		off += chunk;
	}

	/* Wait briefly for IRQ line to return LOW after draining body */
	struct gxfp51a0_irq_wait w = { .timeout_ms = 50, .want_level = 0 };
	(void)ioctl(fd, GXFP51A0_IOC_WAIT_IRQ, &w);

	*type_out = hdr[0];
	*len_out = blen;
	return 0;
}

int main(int argc, char **argv)
{
	uint32_t speed_hz = 1000000;
	int do_reset = 0;
	int do_chipid = 0;

	for (int i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--reset") == 0) {
			do_reset = 1;
		} else if (strcmp(argv[i], "--chip-id") == 0) {
			do_chipid = 1;
		} else if (strcmp(argv[i], "--speed") == 0 && i + 1 < argc) {
			speed_hz = (uint32_t)strtoul(argv[++i], NULL, 0);
		} else {
			fprintf(stderr, "Usage: %s [--reset] [--chip-id] [--speed HZ]\n",
				argv[0]);
			return 2;
		}
	}

	int fd = open(GXFP51A0_DEV_PATH, O_RDWR);
	if (fd < 0) {
		perror("open " GXFP51A0_DEV_PATH);
		return 1;
	}

	struct gxfp51a0_info info = { 0 };
	if (ioctl(fd, GXFP51A0_IOC_GET_INFO, &info) < 0) {
		perror("GXFP51A0_IOC_GET_INFO");
		close(fd);
		return 1;
	}

	printf("Device info:\n");
	printf("  SPI mode       : 0x%x (bits=%u, max_speed=%u Hz, probe_speed=%u Hz)\n",
	       info.mode, info.bits_per_word, info.max_speed_hz, speed_hz);
	printf("  Reset GPIO     : %d\n", info.reset_gpio);
	printf("  IRQ GPIO       : %d (linux irq=%d, level=%u, count=%u)\n",
	       info.irq_gpio, info.irq, info.irq_level, info.irq_count);
	printf("  Suspend count  : %u\n", info.suspend_count);

	if (do_reset) {
		uint32_t pulse_ms = 10;
		printf("Performing hardware reset (%u ms pulse)...\n", pulse_ms);
		if (ioctl(fd, GXFP51A0_IOC_RESET, &pulse_ms) < 0) {
			perror("GXFP51A0_IOC_RESET");
			close(fd);
			return 1;
		}
		if (ioctl(fd, GXFP51A0_IOC_GET_INFO, &info) == 0)
			printf("  Post-reset IRQ level=%u count=%u\n",
			       info.irq_level, info.irq_count);
	}

	/* 1. Send NOP (no ACK expected) */
	static const uint8_t nop_body[] = { 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA5 };
	printf("Sending NOP...\n");
	if (send_frame(fd, 0xA0, nop_body, sizeof(nop_body), speed_hz) < 0) {
		close(fd);
		return 1;
	}
	sleep_us(5000);

	/* 2. Send 0xA8 GetEvkVersion */
	static const uint8_t ver_body[] = { 0xA8, 0x03, 0x00, 0x00, 0x00, 0xFF };
	printf("Sending 0xA8 (GetEvkVersion)...\n");
	if (send_frame(fd, 0xA0, ver_body, sizeof(ver_body), speed_hz) < 0) {
		close(fd);
		return 1;
	}

	uint8_t type = 0;
	uint8_t rx[512];
	size_t rxlen = 0;
	int got_version = 0;

	for (int attempt = 0; attempt < 4; attempt++) {
		int r = recv_frame(fd, &type, rx, sizeof(rx), &rxlen, speed_hz, 1200);
		if (r < 0) {
			fprintf(stderr, "recv_frame #%d failed: %d\n", attempt + 1, r);
			break;
		}
		hexdump("RX frame", rx, rxlen);
		if (rxlen >= 4) {
			uint8_t expected_ck = body_checksum(rx, rxlen - 1);
			if (rx[rxlen - 1] != expected_ck) {
				printf("  (body checksum mismatch: got 0x%02x expected 0x%02x)\n",
				       rx[rxlen - 1], expected_ck);
			}
		}
		if (rxlen == 6 && rx[0] == 0xB0) {
			printf("  -> ACK for cmd 0x%02x, status=0x%02x\n", rx[3], rx[4]);
			continue;
		}
		if (rxlen >= 4 && rx[0] == 0xA8) {
			size_t slen = rxlen - 4;
			char fw[256];
			if (slen >= sizeof(fw))
				slen = sizeof(fw) - 1;
			memcpy(fw, rx + 3, slen);
			fw[slen] = '\0';
			printf("  -> Firmware version: \"%s\"\n", fw);
			got_version = 1;
			break;
		}
	}

	if (do_chipid && got_version) {
		static const uint8_t chipid_body[] = {
			0x82, 0x06, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x1E
		};
		printf("Sending 0x82 (Chip ID)...\n");
		if (send_frame(fd, 0xA0, chipid_body, sizeof(chipid_body), speed_hz) == 0) {
			for (int attempt = 0; attempt < 4; attempt++) {
				int r = recv_frame(fd, &type, rx, sizeof(rx), &rxlen, speed_hz, 1200);
				if (r < 0)
					break;
				hexdump("RX chipid", rx, rxlen);
				if (rxlen == 6 && rx[0] == 0xB0)
					continue;
				if (rxlen == 8 && rx[0] == 0x82) {
					uint16_t chip_id = (uint16_t)rx[4] | ((uint16_t)rx[5] << 8);
					printf("  -> Chip ID: 0x%04x\n", chip_id);
					break;
				}
			}
		}
	}

	if (ioctl(fd, GXFP51A0_IOC_GET_INFO, &info) == 0)
		printf("Final IRQ count=%u, level=%u\n", info.irq_count, info.irq_level);

	close(fd);
	return got_version ? 0 : 1;
}
