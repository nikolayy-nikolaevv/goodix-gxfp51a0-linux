/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _GNU_SOURCE
#include "gxfp_proto.h"
#include "../kernel/gxfp51a0_uapi.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

/* Verified 256-byte base sensor configuration for GXFP51A0 (ChicagoHS / GF3658) */
static const uint8_t GXFP_BASE_CONFIG[GXFP_CONFIG_LEN] = {
	0x70,0x11,0x60,0x71,0x2c,0x9d,0x2c,0xc9,0x1c,0xe5,0x18,0xfd,0x00,0xfd,0x00,0xfd,
	0x03,0xba,0x00,0x01,0x80,0xca,0x00,0x04,0x00,0x84,0x00,0x15,0xb3,0x86,0x00,0x00,
	0xc4,0x88,0x00,0x00,0xba,0x8a,0x00,0x00,0xb2,0x8c,0x00,0x00,0xaa,0x8e,0x00,0x00,
	0xc1,0x90,0x00,0xbb,0xbb,0x92,0x00,0xb1,0xb1,0x94,0x00,0x00,0xa8,0x96,0x00,0x00,
	0xb6,0x98,0x00,0x00,0x00,0x9a,0x00,0x00,0x00,0xd2,0x00,0x00,0x00,0xd4,0x00,0x00,
	0x00,0xd6,0x00,0x00,0x00,0xd8,0x00,0x00,0x00,0x50,0x00,0x01,0x05,0xd0,0x00,0x00,
	0x00,0x70,0x00,0x00,0x00,0x72,0x00,0x78,0x56,0x74,0x00,0x34,0x12,0x20,0x00,0x10,
	0x40,0x2a,0x01,0x02,0x04,0x22,0x00,0x01,0x20,0x24,0x00,0x32,0x00,0x80,0x00,0x01,
	0x00,0x5c,0x00,0x80,0x00,0x56,0x00,0x24,0x20,0x58,0x00,0x03,0x02,0x32,0x00,0x0c,
	0x02,0x66,0x00,0x03,0x00,0x7c,0x00,0x00,0x58,0x82,0x00,0x80,0x15,0x2a,0x01,0x82,
	0x03,0x22,0x00,0x01,0x20,0x24,0x00,0x14,0x00,0x80,0x00,0x01,0x00,0x5c,0x00,0x00,
	0x01,0x56,0x00,0x04,0x20,0x58,0x00,0x03,0x02,0x32,0x00,0x0c,0x02,0x66,0x00,0x03,
	0x00,0x7c,0x00,0x00,0x58,0x82,0x00,0x80,0x21,0x2a,0x01,0x08,0x00,0x5c,0x00,0x80,
	0x00,0x54,0x00,0x10,0x01,0x62,0x00,0x04,0x03,0x64,0x00,0x19,0x00,0x66,0x00,0x03,
	0x00,0x7c,0x00,0x01,0x58,0x2a,0x01,0x08,0x00,0x5c,0x00,0xe0,0x00,0x52,0x00,0x08,
	0x00,0x54,0x00,0x00,0x01,0x66,0x00,0x03,0x00,0x7c,0x00,0x01,0x58,0x00,0x88,0x2e,
};

static const uint8_t FDT_BOOT[12] = {
	0xb2,0xb2,0xc2,0xc2,0xa7,0xa7,0xb6,0xb6,0xa6,0xa6,0xb6,0xb6
};
static const uint8_t FDT_BACKGROUND[12] = {
	0x80,0xb0,0x80,0xc0,0x80,0xa4,0x80,0xb4,0x80,0xa3,0x80,0xb4
};
static const uint8_t FDT_FINGER_MODE[12] = {
	0x80,0xb1,0x80,0xc1,0x80,0xa6,0x80,0xb6,0x80,0xa5,0x80,0xb6
};
static const uint8_t FDT_CAPTURE_DOWN[12] = {
	0x80,0xb2,0x80,0xc2,0x80,0xa7,0x80,0xb6,0x80,0xa6,0x80,0xb6
};
static const uint8_t FDT_UP[12] = {
	0x80,0x90,0x80,0x9a,0x80,0x7b,0x80,0x95,0x80,0x8c,0x80,0xa3
};
static const uint8_t FDT_POST_DOWN[12] = {
	0x80,0xa7,0x80,0xb9,0x80,0xa3,0x80,0xb5,0x80,0xa4,0x80,0xb6
};

static const uint8_t PKT_NOP[]       = { 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0xA5 };
static const uint8_t PKT_ENABLE[]    = { 0x96, 0x03, 0x00, 0x01, 0x00, 0x10 };
static const uint8_t PKT_FW_VER[]    = { 0xA8, 0x03, 0x00, 0x00, 0x00, 0xFF };
static const uint8_t PKT_SOFT_RST[]  = { 0xA2, 0x03, 0x00, 0x01, 0x14, 0xF0 };
static const uint8_t PKT_CHIP_ID[]   = { 0x82, 0x06, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x1E };
static const uint8_t PKT_READ_OTP[]  = { 0xA6, 0x03, 0x00, 0x00, 0x00, 0x01 };
static const uint8_t PKT_IDLE[]      = { 0x70, 0x03, 0x00, 0x14, 0x00, 0x23 };
static const uint8_t PKT_REQ_TLS[]   = { 0xD0, 0x03, 0x00, 0x00, 0x00, 0xD7 };
static const uint8_t PKT_TLS_OK[]    = { 0xD4, 0x03, 0x00, 0x00, 0x00, 0xD3 };
static const uint8_t PKT_E4_HASH[]   = { 0xE4, 0x09, 0x00, 0x03, 0x00, 0x02, 0xBB, 0x00, 0x00, 0x00, 0x00, 0xFD };

static void sleep_us(long usec)
{
	struct timespec ts = {
		.tv_sec = usec / 1000000L,
		.tv_nsec = (usec % 1000000L) * 1000L,
	};
	while (nanosleep(&ts, &ts) < 0 && errno == EINTR)
		;
}

uint8_t gxfp_body_checksum(const uint8_t *buf, size_t len)
{
	uint8_t sum = 0;
	for (size_t i = 0; i < len; i++)
		sum = (uint8_t)(sum + buf[i]);
	return (uint8_t)(0xAAU - sum);
}

static bool body_matches(const uint8_t *body, size_t len, uint8_t cmd, size_t payload_len)
{
	uint16_t inner_len;
	if (!body || len != payload_len + 4U || body[0] != cmd)
		return false;
	inner_len = (uint16_t)body[1] | ((uint16_t)body[2] << 8);
	if (inner_len != payload_len + 1U)
		return false;
	return body[len - 1U] == gxfp_body_checksum(body, len - 1U);
}

static bool parse_ack(const uint8_t *body, size_t len, uint8_t expected_cmd, uint8_t *status)
{
	if (!body_matches(body, len, GXFP_CMD_ACK, 2U) || body[3] != expected_cmd)
		return false;
	if (status)
		*status = body[4];
	return (body[4] & 0x01U) != 0U;
}

static int spi_tx(struct gxfp_transport *tr, const uint8_t *buf, size_t len)
{
	struct gxfp51a0_xfer xf = {
		.tx_buf = (uintptr_t)buf,
		.rx_buf = 0,
		.len = (uint32_t)len,
		.speed_hz = tr->speed_hz,
	};
	return ioctl(tr->fd, GXFP51A0_IOC_XFER, &xf);
}

static int spi_rx(struct gxfp_transport *tr, uint8_t *buf, size_t len)
{
	struct gxfp51a0_xfer xf = {
		.tx_buf = 0,
		.rx_buf = (uintptr_t)buf,
		.len = (uint32_t)len,
		.speed_hz = tr->speed_hz,
	};
	return ioctl(tr->fd, GXFP51A0_IOC_XFER, &xf);
}

int gxfp_transport_open(struct gxfp_transport *tr, const char *dev_path, uint32_t speed_hz)
{
	struct gxfp51a0_info info = { 0 };
	const char *path = (dev_path && *dev_path) ? dev_path : GXFP51A0_DEV_PATH;

	memset(tr, 0, sizeof(*tr));
	tr->fd = open(path, O_RDWR | O_CLOEXEC);
	if (tr->fd < 0)
		return -errno;

	tr->speed_hz = speed_hz ? speed_hz : 1000000U;
	if (ioctl(tr->fd, GXFP51A0_IOC_GET_INFO, &info) == 0)
		tr->last_suspend_count = info.suspend_count;

	return 0;
}

void gxfp_transport_close(struct gxfp_transport *tr)
{
	if (tr->fd >= 0) {
		close(tr->fd);
		tr->fd = -1;
	}
	tr->tls_rx_len = 0;
	tr->tls_rx_pos = 0;
}

int gxfp_transport_reset(struct gxfp_transport *tr, uint32_t pulse_ms)
{
	uint32_t p = pulse_ms ? pulse_ms : 10U;
	tr->tls_rx_len = 0;
	tr->tls_rx_pos = 0;
	if (ioctl(tr->fd, GXFP51A0_IOC_RESET, &p) < 0)
		return -errno;
	return 0;
}

bool gxfp_transport_check_suspended(struct gxfp_transport *tr)
{
	struct gxfp51a0_info info = { 0 };
	if (tr->fd < 0 || ioctl(tr->fd, GXFP51A0_IOC_GET_INFO, &info) < 0)
		return false;
	if (info.suspend_count != tr->last_suspend_count) {
		tr->last_suspend_count = info.suspend_count;
		return true;
	}
	return false;
}

int gxfp_wait_irq(struct gxfp_transport *tr, uint32_t timeout_ms, uint32_t want_level)
{
	struct gxfp51a0_irq_wait w = {
		.timeout_ms = timeout_ms,
		.want_level = want_level,
	};
	if (ioctl(tr->fd, GXFP51A0_IOC_WAIT_IRQ, &w) < 0)
		return -errno;
	return 0;
}

int gxfp_write_frame(struct gxfp_transport *tr, uint8_t type, const uint8_t *body, size_t len)
{
	uint8_t hdr[4];

	if (!body || len == 0 || len > GXFP_RX_MAX)
		return -EINVAL;

	/* Hard safety guardrail: NEVER transmit 0xF0 (firmware upgrade). */
	if (type == GXFP_PKT_PLAIN && body[0] == 0xF0U)
		return -EPERM;

	hdr[0] = type;
	hdr[1] = (uint8_t)(len & 0xFFU);
	hdr[2] = (uint8_t)((len >> 8) & 0xFFU);
	hdr[3] = (uint8_t)(hdr[0] + hdr[1] + hdr[2]);

	if (spi_tx(tr, hdr, sizeof(hdr)) < 0)
		return -errno;

	/* Mandatory 2 ms inter-transaction gap between 4-byte header and body */
	sleep_us(2000);

	if (spi_tx(tr, body, len) < 0)
		return -errno;

	return 0;
}

int gxfp_read_frame(struct gxfp_transport *tr, uint8_t *type_out,
		    uint8_t *body, size_t cap, int timeout_ms)
{
	uint8_t hdr[4] = { 0 };
	size_t len;
	int r;

	if (timeout_ms > 0) {
		struct pollfd pfd = { .fd = tr->fd, .events = POLLIN };
		r = poll(&pfd, 1, timeout_ms);
		if (r < 0)
			return -errno;
		if (r == 0)
			return -ETIMEDOUT;
	}

	if (spi_rx(tr, hdr, sizeof(hdr)) < 0)
		return -errno;

	if (hdr[0] == 0xFF && hdr[1] == 0xFF && hdr[2] == 0xFF && hdr[3] == 0xFF)
		return -EAGAIN;

	if ((uint8_t)(hdr[0] + hdr[1] + hdr[2]) != hdr[3])
		return -EBADMSG;

	if ((hdr[0] & 0xF0U) != GXFP_PKT_PLAIN && (hdr[0] & 0xF0U) != GXFP_PKT_TLS)
		return -EPROTO;

	len = (size_t)hdr[1] | ((size_t)hdr[2] << 8);
	if (len == 0 || len > cap)
		return -EMSGSIZE;

	for (size_t off = 0; off < len; ) {
		size_t chunk = (len - off > 4096U) ? 4096U : (len - off);
		if (spi_rx(tr, body + off, chunk) < 0)
			return -errno;
		off += chunk;
	}

	/* Allow MCU to drop IRQ line LOW before next transaction */
	(void)gxfp_wait_irq(tr, 50, 0);

	if (type_out)
		*type_out = hdr[0];
	return (int)len;
}

bool gxfp_send_plain_ack(struct gxfp_transport *tr, const uint8_t *body, size_t len,
			 uint8_t expected_cmd, uint8_t *status_out)
{
	uint8_t rx[128];
	uint8_t ty = 0;

	for (int attempt = 0; attempt < 2; attempt++) {
		if (gxfp_write_frame(tr, GXFP_PKT_PLAIN, body, len) < 0)
			return false;

		int n = gxfp_read_frame(tr, &ty, rx, sizeof(rx), 500);
		if (n > 0 && ty == GXFP_PKT_PLAIN &&
		    parse_ack(rx, (size_t)n, expected_cmd, status_out))
			return true;

		sleep_us(15000);
	}
	return false;
}

static bool read_plain_response(struct gxfp_transport *tr, uint8_t *rx, size_t cap, int *len_out)
{
	uint8_t ty = 0;
	int n = gxfp_read_frame(tr, &ty, rx, cap, 1200);
	if (n <= 0 || ty != GXFP_PKT_PLAIN)
		return false;
	*len_out = n;
	return true;
}

bool gxfp_send_plain_drain(struct gxfp_transport *tr, const uint8_t *body, size_t len)
{
	uint8_t scratch[GXFP_RX_MAX];
	uint8_t cmd = body[0];
	int expected_plain = 0;
	int attempts = (cmd == GXFP_CMD_IMAGE) ? 2 : 1;

	switch (cmd) {
	case GXFP_CMD_FDT_DOWN:  expected_plain = 2; break;
	case GXFP_CMD_FDT_UP:    expected_plain = 2; break;
	case GXFP_CMD_FDT_MODE:  expected_plain = 2; break;
	case GXFP_CMD_NAV:       expected_plain = 2; break;
	case GXFP_CMD_REG_WRITE: expected_plain = 1; break;
	case GXFP_CMD_REG_READ:  expected_plain = 2; break;
	case GXFP_CMD_MCU_STATE: expected_plain = 2; break;
	default: break;
	}

	for (int attempt = 0; attempt < attempts; attempt++) {
		bool ack_seen = false, tls_seen = false;
		int plain_got = 0, misses = 0;
		int no_reply_limit = (cmd == GXFP_CMD_IMAGE) ? 100 : (cmd == GXFP_CMD_MCU_STATE ? 12 : 25);
		int post_reply_limit = (cmd == GXFP_CMD_FDT_DOWN) ? 10 : 4;

		if (gxfp_write_frame(tr, GXFP_PKT_PLAIN, body, len) < 0)
			return false;

		if (cmd == GXFP_CMD_NOP)
			return true;

		sleep_us(8000);

		for (int i = 0; i < 120; i++) {
			uint8_t ty = 0;
			int n = gxfp_read_frame(tr, &ty, scratch, sizeof(scratch), 10);
			if (n == -ETIMEDOUT || n == -EAGAIN) {
				misses++;
				if (plain_got == 0 && !tls_seen) {
					if (misses >= no_reply_limit)
						break;
				} else {
					if (misses >= post_reply_limit)
						break;
				}
				continue;
			}
			if (n < 0)
				return false;

			misses = 0;
			if (ty == GXFP_PKT_TLS) {
				if ((size_t)n <= sizeof(tr->tls_rx)) {
					memcpy(tr->tls_rx, scratch, (size_t)n);
					tr->tls_rx_len = (size_t)n;
					tr->tls_rx_pos = 0;
					tls_seen = true;
				}
				if (cmd == GXFP_CMD_IMAGE)
					return true;
				continue;
			}

			plain_got++;
			if (parse_ack(scratch, (size_t)n, cmd, NULL))
				ack_seen = true;

			if (expected_plain > 0 && plain_got >= expected_plain)
				return true;
		}

		if (ack_seen || tls_seen || plain_got > 0)
			return true;
	}
	return false;
}

int gxfp_take_tls_frame(struct gxfp_transport *tr, uint8_t *out, size_t cap, int timeout_ms)
{
	if (tr->tls_rx_len > tr->tls_rx_pos) {
		size_t avail = tr->tls_rx_len - tr->tls_rx_pos;
		if (avail > cap)
			return -EMSGSIZE;
		memcpy(out, tr->tls_rx + tr->tls_rx_pos, avail);
		tr->tls_rx_len = 0;
		tr->tls_rx_pos = 0;
		return (int)avail;
	}

	int polls = (timeout_ms > 0) ? ((timeout_ms + 19) / 20) : 200;
	for (int i = 0; i < polls; i++) {
		uint8_t ty = 0;
		int n = gxfp_read_frame(tr, &ty, out, cap, 20);
		if (n == -ETIMEDOUT || n == -EAGAIN)
			continue;
		if (n < 0)
			return n;
		if (ty == GXFP_PKT_TLS)
			return n;
	}
	return -ETIMEDOUT;
}

/* ---- Packet builders ---- */

static void build_payload_cmd(uint8_t cmd, const uint8_t *payload, size_t plen,
			      struct gxfp_packet *p)
{
	p->body[0] = cmd;
	p->body[1] = (uint8_t)((plen + 1U) & 0xFFU);
	p->body[2] = (uint8_t)(((plen + 1U) >> 8) & 0xFFU);
	if (plen)
		memcpy(p->body + 3, payload, plen);
	p->body[3 + plen] = gxfp_body_checksum(p->body, 3 + plen);
	p->len = plen + 4U;
}

static void build_reg_write(uint16_t addr, uint16_t val, struct gxfp_packet *p)
{
	uint8_t payload[5] = {
		0x00, (uint8_t)addr, (uint8_t)(addr >> 8),
		(uint8_t)val, (uint8_t)(val >> 8)
	};
	build_payload_cmd(GXFP_CMD_REG_WRITE, payload, sizeof(payload), p);
}

static void build_reg_read(uint16_t addr, uint16_t rlen, struct gxfp_packet *p)
{
	uint8_t payload[5] = {
		0x00, (uint8_t)addr, (uint8_t)(addr >> 8),
		(uint8_t)rlen, (uint8_t)(rlen >> 8)
	};
	build_payload_cmd(GXFP_CMD_REG_READ, payload, sizeof(payload), p);
}

static void build_fdt_cmd(uint8_t state, const uint8_t zones[12], struct gxfp_packet *p)
{
	uint8_t cmd = (state == 0x0C) ? GXFP_CMD_FDT_DOWN
		    : (state == 0x0D) ? GXFP_CMD_FDT_MODE
				      : GXFP_CMD_FDT_UP;
	uint8_t payload[14];
	payload[0] = state;
	payload[1] = 0x01;
	memcpy(payload + 2, zones, 12);
	build_payload_cmd(cmd, payload, sizeof(payload), p);
}

static void build_nav(struct gxfp_packet *p)
{
	static const uint8_t pl[2] = { 0x01, 0x00 };
	build_payload_cmd(GXFP_CMD_NAV, pl, sizeof(pl), p);
}

static void build_get_image(struct gxfp_packet *p)
{
	static const uint8_t pl[2] = { 0x01, 0x00 };
	build_payload_cmd(GXFP_CMD_IMAGE, pl, sizeof(pl), p);
}

static void build_mcu_state(struct gxfp_packet *p)
{
	static const uint8_t pl[1] = { 0x55 };
	build_payload_cmd(GXFP_CMD_MCU_STATE, pl, sizeof(pl), p);
}

/* ---- OTP CRC8 and config patching ---- */

static uint8_t crc8_goodix(const uint8_t *data, size_t len)
{
	uint8_t crc = 0;
	for (size_t i = 0; i < len; i++) {
		crc ^= data[i];
		for (unsigned b = 0; b < 8; b++)
			crc = (uint8_t)((crc & 0x80U) ? (((unsigned)crc << 1) ^ 0x07U) : ((unsigned)crc << 1));
	}
	return crc;
}

static uint8_t otp_crc_join(const uint8_t otp[64], const uint8_t *idx, size_t n)
{
	uint8_t tmp[32];
	for (size_t i = 0; i < n; i++)
		tmp[i] = otp[idx[i]];
	return (uint8_t)~crc8_goodix(tmp, n);
}

static bool derive_calibration(const uint8_t otp[64], struct gxfp_calibration *cal)
{
	static const uint8_t cp_idx[] = { 0,1,2,3,4,5,6,7,8,9,10,36,37,38,39 };
	static const uint8_t mt_idx[] = {
		20,21,22,23,24,25,26,27,29,30,31,32,33,34,35,
		40,41,42,43,44,45,46,47,48,49,54,55
	};
	static const uint8_t ft_idx[] = {
		11,12,13,14,15,16,17,18,19,28,50,51,52,53,56,57,58,59,62
	};

	if (otp_crc_join(otp, cp_idx, sizeof(cp_idx)) != otp[60] ||
	    otp_crc_join(otp, mt_idx, sizeof(mt_idx)) != otp[63] ||
	    otp_crc_join(otp, ft_idx, sizeof(ft_idx)) != otp[61] ||
	    (uint8_t)~crc8_goodix(otp + 50, 4U) != otp[62] ||
	    (uint8_t)~crc8_goodix(otp + 46, 4U) != otp[22] ||
	    memcmp(otp + 46, otp + 50, 4U) != 0)
		return false;
	if (otp[42] == 0U || otp[42] != (uint8_t)~otp[43])
		return false;

	uint16_t tcode = (uint16_t)(((otp[42] >> 4) + 1U) * 16U + 64U);
	unsigned raw_delta = (unsigned)(((otp[42] & 0x0FU) + 2U) * 25600U / tcode / 3U);
	uint8_t a = otp[27] & 3U, b = (otp[27] >> 2) & 3U, c = (otp[27] >> 4) & 3U;

	cal->fdt_offset = (a == c || a == b) ? a : (c == b ? c : 0U);
	cal->tcode = tcode;
	cal->fdt_delta = (uint8_t)((raw_delta >> 4) & 0xFFU);
	cal->dac_main = (uint16_t)(((uint16_t)otp[46] << 4) | 8U);
	cal->dac1 = otp[47];
	cal->dac2 = otp[48];
	cal->dac3 = otp[49];
	return true;
}

static uint16_t config_checksum(const uint8_t cfg[GXFP_CONFIG_LEN])
{
	uint32_t sum = 0xA5A5U;
	for (size_t i = 0; i < GXFP_CONFIG_LEN - 2U; i += 2U)
		sum += (uint32_t)cfg[i] | ((uint32_t)cfg[i + 1U] << 8);
	return (uint16_t)(0U - sum);
}

static bool config_patch_tag(uint8_t cfg[GXFP_CONFIG_LEN], unsigned section,
			     uint16_t tag, uint16_t val)
{
	size_t table = 1U + section * 2U;
	size_t base = cfg[table], size = cfg[table + 1U];
	if ((size % 4U) != 0 || base + size > GXFP_CONFIG_LEN - 2U)
		return false;
	for (size_t off = base; off + 3U < base + size; off += 4U) {
		uint16_t found = (uint16_t)cfg[off] | ((uint16_t)cfg[off + 1U] << 8);
		if (found == tag) {
			cfg[off + 2U] = (uint8_t)val;
			cfg[off + 3U] = (uint8_t)(val >> 8);
			return true;
		}
	}
	return false;
}

static bool patch_config(uint8_t cfg[GXFP_CONFIG_LEN], const struct gxfp_calibration *cal)
{
	if (!config_patch_tag(cfg, 2U, 0x005CU, cal->tcode) ||
	    !config_patch_tag(cfg, 3U, 0x005CU, cal->tcode) ||
	    !config_patch_tag(cfg, 4U, 0x005CU, cal->tcode) ||
	    !config_patch_tag(cfg, 2U, 0x0082U, (uint16_t)(((uint16_t)cal->fdt_delta << 8) | 0x80U)))
		return false;
	uint16_t ck = config_checksum(cfg);
	cfg[GXFP_CONFIG_LEN - 2U] = (uint8_t)ck;
	cfg[GXFP_CONFIG_LEN - 1U] = (uint8_t)(ck >> 8);
	return true;
}

/* ---- High-level commands ---- */

bool gxfp_cmd_fw_version(struct gxfp_transport *tr, char *out, size_t cap)
{
	uint8_t rx[128];
	uint8_t ty = 0;

	/* Send NOP + Enable + NOP + 0xA8 */
	(void)gxfp_write_frame(tr, GXFP_PKT_PLAIN, PKT_NOP, sizeof(PKT_NOP));
	sleep_us(5000);
	(void)gxfp_send_plain_ack(tr, PKT_ENABLE, sizeof(PKT_ENABLE), GXFP_CMD_ENABLE_CHIP, NULL);
	sleep_us(5000);
	(void)gxfp_write_frame(tr, GXFP_PKT_PLAIN, PKT_NOP, sizeof(PKT_NOP));
	sleep_us(5000);

	if (gxfp_write_frame(tr, GXFP_PKT_PLAIN, PKT_FW_VER, sizeof(PKT_FW_VER)) < 0)
		return false;

	for (int i = 0; i < 4; i++) {
		int n = gxfp_read_frame(tr, &ty, rx, sizeof(rx), 1200);
		if (n <= 0 || ty != GXFP_PKT_PLAIN)
			return false;
		if (parse_ack(rx, (size_t)n, GXFP_CMD_FW_VERSION, NULL))
			continue;
		if (n >= 4 && rx[0] == GXFP_CMD_FW_VERSION) {
			size_t slen = (size_t)n - 4U;
			if (slen >= cap)
				slen = cap - 1U;
			memcpy(out, rx + 3, slen);
			out[slen] = '\0';
			return true;
		}
	}
	return false;
}

static bool do_soft_reset(struct gxfp_transport *tr)
{
	uint8_t rx[64];
	int n = 0;
	if (!gxfp_send_plain_ack(tr, PKT_SOFT_RST, sizeof(PKT_SOFT_RST), GXFP_CMD_SOFT_RESET, NULL))
		return false;
	if (!read_plain_response(tr, rx, sizeof(rx), &n))
		return false;
	return body_matches(rx, (size_t)n, GXFP_CMD_SOFT_RESET, 3U);
}

bool gxfp_cmd_configure_sensor(struct gxfp_transport *tr, struct gxfp_calibration *cal_out)
{
	struct gxfp_packet p;
	struct gxfp_calibration cal = { 0 };
	uint8_t rx[512], otp[64], cfg[GXFP_CONFIG_LEN];
	int n = 0;

	if (!do_soft_reset(tr))
		return false;

	/* Read Chip ID (expect 0x2504) */
	if (!gxfp_send_plain_ack(tr, PKT_CHIP_ID, sizeof(PKT_CHIP_ID), GXFP_CMD_REG_READ, NULL) ||
	    !read_plain_response(tr, rx, sizeof(rx), &n) ||
	    !body_matches(rx, (size_t)n, GXFP_CMD_REG_READ, 4U))
		return false;
	uint16_t chip_id = (uint16_t)rx[4] | ((uint16_t)rx[5] << 8);
	if (chip_id != GXFP_EXPECTED_CHIP_ID)
		return false;

	/* Read 64-byte OTP and derive calibration */
	if (!gxfp_send_plain_ack(tr, PKT_READ_OTP, sizeof(PKT_READ_OTP), GXFP_CMD_READ_OTP, NULL) ||
	    !read_plain_response(tr, rx, sizeof(rx), &n) ||
	    !body_matches(rx, (size_t)n, GXFP_CMD_READ_OTP, 64U))
		return false;
	memcpy(otp, rx + 3, 64U);
	if (!derive_calibration(otp, &cal))
		return false;

	memcpy(cfg, GXFP_BASE_CONFIG, sizeof(cfg));
	if (!patch_config(cfg, &cal))
		return false;

	/* Second soft reset + IDLE + DAC register writes + 0x90 config upload */
	if (!do_soft_reset(tr))
		return false;
	if (!gxfp_send_plain_ack(tr, PKT_IDLE, sizeof(PKT_IDLE), GXFP_CMD_IDLE, NULL))
		return false;

	build_reg_write(0x0220U, cal.dac_main, &p);
	if (!gxfp_send_plain_ack(tr, p.body, p.len, GXFP_CMD_REG_WRITE, NULL))
		return false;
	build_reg_write(0x0236U, cal.dac1, &p);
	if (!gxfp_send_plain_ack(tr, p.body, p.len, GXFP_CMD_REG_WRITE, NULL))
		return false;
	build_reg_write(0x0238U, cal.dac2, &p);
	if (!gxfp_send_plain_ack(tr, p.body, p.len, GXFP_CMD_REG_WRITE, NULL))
		return false;
	build_reg_write(0x023AU, cal.dac3, &p);
	if (!gxfp_send_plain_ack(tr, p.body, p.len, GXFP_CMD_REG_WRITE, NULL))
		return false;

	/* Upload 256-byte sensor config via 0x90 */
	p.body[0] = GXFP_CMD_UPLOAD_CFG;
	p.body[1] = 0x01;
	p.body[2] = 0x01; /* inner_len = 257 = 256 + 1 */
	memcpy(p.body + 3, cfg, GXFP_CONFIG_LEN);
	p.body[3 + GXFP_CONFIG_LEN] = gxfp_body_checksum(p.body, 3 + GXFP_CONFIG_LEN);
	p.len = GXFP_CONFIG_LEN + 4U;

	if (!gxfp_send_plain_ack(tr, p.body, p.len, GXFP_CMD_UPLOAD_CFG, NULL) ||
	    !read_plain_response(tr, rx, sizeof(rx), &n) ||
	    !body_matches(rx, (size_t)n, GXFP_CMD_UPLOAD_CFG, 2U) ||
	    rx[3] != 0x01U)
		return false;

	if (cal_out)
		*cal_out = cal;
	return true;
}

bool gxfp_cmd_request_tls(struct gxfp_transport *tr)
{
	sleep_us(8000);
	return gxfp_send_plain_ack(tr, PKT_REQ_TLS, sizeof(PKT_REQ_TLS), GXFP_CMD_REQ_TLS, NULL);
}

bool gxfp_cmd_tls_ok(struct gxfp_transport *tr)
{
	sleep_us(8000);
	return gxfp_send_plain_ack(tr, PKT_TLS_OK, sizeof(PKT_TLS_OK), GXFP_CMD_TLS_OK, NULL);
}

bool gxfp_cmd_fdt_probe(struct gxfp_transport *tr, uint8_t *touchflag,
			int zones[GXFP_FDT_ZONE_COUNT])
{
	struct gxfp_packet p;
	uint8_t rx[128];
	uint8_t ty = 0;

	build_fdt_cmd(0x0DU, FDT_FINGER_MODE, &p);
	if (!gxfp_send_plain_ack(tr, p.body, p.len, GXFP_CMD_FDT_MODE, NULL))
		return false;

	int n = gxfp_read_frame(tr, &ty, rx, sizeof(rx), 250);
	if (n < 20 || ty != GXFP_PKT_PLAIN || rx[0] != GXFP_CMD_FDT_MODE)
		return false;

	uint16_t wire_len = (uint16_t)rx[1] | ((uint16_t)rx[2] << 8);
	if ((size_t)wire_len + 3U != (size_t)n || wire_len < 17U ||
	    rx[n - 1] != gxfp_body_checksum(rx, (size_t)n - 1U))
		return false;

	if (touchflag)
		*touchflag = rx[5];
	if (zones) {
		for (unsigned i = 0; i < GXFP_FDT_ZONE_COUNT; i++)
			zones[i] = (int)((uint16_t)rx[7 + 2 * i] | ((uint16_t)rx[8 + 2 * i] << 8));
	}
	return true;
}

bool gxfp_cmd_staging_read(struct gxfp_transport *tr, uint32_t selector, uint32_t req_len,
			   uint8_t *out, size_t out_cap, size_t *out_len)
{
	uint8_t body[12], echo[8], rx[GXFP_MEM_READ_MAX + 32];
	uint8_t ty = 0;

	if (selector < 0x08000000U || req_len == 0 || req_len > GXFP_MEM_READ_MAX)
		return false;

	uint32_t wire_addr = selector - 0x08000000U;
	echo[0] = (uint8_t)(wire_addr);
	echo[1] = (uint8_t)(wire_addr >> 8);
	echo[2] = (uint8_t)(wire_addr >> 16);
	echo[3] = (uint8_t)(wire_addr >> 24);
	echo[4] = (uint8_t)(req_len);
	echo[5] = (uint8_t)(req_len >> 8);
	echo[6] = (uint8_t)(req_len >> 16);
	echo[7] = (uint8_t)(req_len >> 24);

	body[0] = GXFP_CMD_MEM_READ;
	body[1] = 0x09;
	body[2] = 0x00;
	memcpy(body + 3, echo, sizeof(echo));
	body[11] = gxfp_body_checksum(body, 11U);

	if (gxfp_write_frame(tr, GXFP_PKT_PLAIN, body, sizeof(body)) < 0)
		return false;

	int n = gxfp_read_frame(tr, &ty, rx, sizeof(rx), 500);
	if (n <= 0 || ty != GXFP_PKT_PLAIN || !parse_ack(rx, (size_t)n, GXFP_CMD_MEM_READ, NULL))
		return false;

	for (int i = 0; i < 3; i++) {
		sleep_us(i == 0 ? 8000 : 5000);
		n = gxfp_read_frame(tr, &ty, rx, sizeof(rx), 500);
		if (n <= 0 || ty != GXFP_PKT_PLAIN)
			return false;

		/* Echo-only frame (12 bytes): read next frame */
		if (n == 12 && body_matches(rx, 12U, GXFP_CMD_MEM_READ, 8U) &&
		    memcmp(rx + 3, echo, 8U) == 0)
			continue;

		if (n > 12) {
			size_t stale_len = (size_t)n - 12U;
			if (stale_len <= out_cap &&
			    body_matches(rx, (size_t)n, GXFP_CMD_MEM_READ, stale_len + 8U) &&
			    memcmp(rx + 3, echo, 8U) == 0) {
				memcpy(out, rx + 11, stale_len);
				*out_len = stale_len;
				return true;
			}
		}
		return false;
	}
	return false;
}

bool gxfp_cmd_factory_e4_sanity(struct gxfp_transport *tr)
{
	uint8_t rx[128];
	int n = 0;

	if (!gxfp_send_plain_ack(tr, PKT_E4_HASH, sizeof(PKT_E4_HASH), GXFP_CMD_FACTORY_HASH, NULL) ||
	    !read_plain_response(tr, rx, sizeof(rx), &n) ||
	    !body_matches(rx, (size_t)n, GXFP_CMD_FACTORY_HASH, 41U) ||
	    rx[3] != 0x00U)
		return false;

	uint32_t dtype = (uint32_t)rx[4] | ((uint32_t)rx[5] << 8) |
			 ((uint32_t)rx[6] << 16) | ((uint32_t)rx[7] << 24);
	uint32_t dlen  = (uint32_t)rx[8] | ((uint32_t)rx[9] << 8) |
			 ((uint32_t)rx[10] << 16) | ((uint32_t)rx[11] << 24);
	return dtype == 0x0000AAAAU && dlen == 32U;
}

static bool run_step(struct gxfp_transport *tr, const struct gxfp_packet *p)
{
	if (!gxfp_send_plain_drain(tr, p->body, p->len))
		return false;
	sleep_us(6000);
	return true;
}

bool gxfp_run_background_recipe(struct gxfp_transport *tr, const struct gxfp_calibration *cal,
				bool warm)
{
	struct gxfp_packet p;

	if (!gxfp_send_plain_drain(tr, PKT_NOP, sizeof(PKT_NOP))) return false;
	sleep_us(8000);
	build_mcu_state(&p); if (!run_step(tr, &p)) return false;
	build_fdt_cmd(0x0DU, FDT_BOOT, &p); if (!run_step(tr, &p)) return false;
	build_nav(&p); if (!run_step(tr, &p)) return false;
	build_fdt_cmd(0x0DU, FDT_BACKGROUND, &p); if (!run_step(tr, &p)) return false;

	if (!warm && cal) {
		build_reg_read(0x0082U, 2U, &p); if (!run_step(tr, &p)) return false;
		build_reg_write(0x0220U, cal->dac_main, &p); if (!run_step(tr, &p)) return false;
		build_reg_write(0x0236U, cal->dac1, &p); if (!run_step(tr, &p)) return false;
		build_reg_write(0x0238U, cal->dac2, &p); if (!run_step(tr, &p)) return false;
		build_reg_write(0x023AU, cal->dac3, &p); if (!run_step(tr, &p)) return false;
	}

	build_get_image(&p);
	return run_step(tr, &p);
}

bool gxfp_run_finger_recipe(struct gxfp_transport *tr)
{
	struct gxfp_packet p;

	build_fdt_cmd(0x0DU, FDT_FINGER_MODE, &p); if (!run_step(tr, &p)) return false;
	build_fdt_cmd(0x0CU, FDT_FINGER_MODE, &p); if (!run_step(tr, &p)) return false;
	if (!gxfp_send_plain_drain(tr, PKT_NOP, sizeof(PKT_NOP))) return false;
	sleep_us(8000);
	build_mcu_state(&p); if (!run_step(tr, &p)) return false;
	build_fdt_cmd(0x0CU, FDT_CAPTURE_DOWN, &p); if (!run_step(tr, &p)) return false;
	build_get_image(&p);
	return run_step(tr, &p);
}

bool gxfp_run_cleanup_recipe(struct gxfp_transport *tr,
			     bool (*consume_tls_img)(void *user, const uint8_t *rec, size_t len),
			     void *user)
{
	struct gxfp_packet p;
	uint8_t rec[GXFP_RX_MAX];

	build_fdt_cmd(0x0EU, FDT_UP, &p); if (!run_step(tr, &p)) return false;

	build_get_image(&p);
	if (!gxfp_send_plain_drain(tr, p.body, p.len))
		return false;
	int raw = gxfp_take_tls_frame(tr, rec, sizeof(rec), 4000);
	if (raw <= 0 || (consume_tls_img && !consume_tls_img(user, rec, (size_t)raw)))
		return false;
	sleep_us(8000);

	build_nav(&p); if (!run_step(tr, &p)) return false;
	build_fdt_cmd(0x0CU, FDT_POST_DOWN, &p);
	return run_step(tr, &p);
}
