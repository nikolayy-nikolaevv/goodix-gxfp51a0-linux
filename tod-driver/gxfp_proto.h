/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Goodix GXFP51A0 (Milan-SPI) userspace transport and protocol layer.
 * Communicates via /dev/gxfp51a0 (gxfp51a0.ko).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GXFP_PKT_PLAIN		0xA0U
#define GXFP_PKT_TLS		0xB0U

#define GXFP_CMD_NOP		0x00U
#define GXFP_CMD_IMAGE		0x20U
#define GXFP_CMD_FDT_DOWN	0x32U
#define GXFP_CMD_FDT_UP		0x34U
#define GXFP_CMD_FDT_MODE	0x36U
#define GXFP_CMD_NAV		0x50U
#define GXFP_CMD_SLEEP		0x60U
#define GXFP_CMD_IDLE		0x70U
#define GXFP_CMD_REG_WRITE	0x80U
#define GXFP_CMD_REG_READ	0x82U
#define GXFP_CMD_UPLOAD_CFG	0x90U
#define GXFP_CMD_ENABLE_CHIP	0x96U
#define GXFP_CMD_SOFT_RESET	0xA2U
#define GXFP_CMD_READ_OTP	0xA6U
#define GXFP_CMD_FW_VERSION	0xA8U
#define GXFP_CMD_MCU_STATE	0xAEU
#define GXFP_CMD_ACK		0xB0U
#define GXFP_CMD_REQ_TLS	0xD0U
#define GXFP_CMD_TLS_OK		0xD4U
#define GXFP_CMD_FACTORY_HASH	0xE4U
#define GXFP_CMD_MEM_READ	0xF2U
/* NEVER send 0xF0 (firmware upgrade)! */

#define GXFP_CONFIG_LEN		256U
#define GXFP_FDT_ZONE_COUNT	6U
#define GXFP_MEM_READ_MAX	256U
#define GXFP_RX_MAX		24000U
#define GXFP_EXPECTED_CHIP_ID	0x2504U
#define GXFP_EXPECTED_FW	"GF_ST411SEC_APP_14115"

struct gxfp_calibration {
	uint16_t tcode;
	uint8_t  fdt_delta;
	uint8_t  fdt_offset;
	uint16_t dac_main;
	uint8_t  dac1, dac2, dac3;
};

struct gxfp_packet {
	uint8_t body[GXFP_CONFIG_LEN + 16];
	size_t  len;
};

struct gxfp_transport {
	int      fd;
	uint32_t speed_hz;
	uint32_t last_suspend_count;

	/* Stashed TLS frame received during plain-command draining */
	uint8_t  tls_rx[GXFP_RX_MAX];
	size_t   tls_rx_len;
	size_t   tls_rx_pos;
};

/* Transport lifecycle */
int  gxfp_transport_open(struct gxfp_transport *tr, const char *dev_path, uint32_t speed_hz);
void gxfp_transport_close(struct gxfp_transport *tr);
int  gxfp_transport_reset(struct gxfp_transport *tr, uint32_t pulse_ms);
bool gxfp_transport_check_suspended(struct gxfp_transport *tr);

/* Low-level framing */
uint8_t gxfp_body_checksum(const uint8_t *buf, size_t len);
int  gxfp_wait_irq(struct gxfp_transport *tr, uint32_t timeout_ms, uint32_t want_level);
int  gxfp_write_frame(struct gxfp_transport *tr, uint8_t type, const uint8_t *body, size_t len);
int  gxfp_read_frame(struct gxfp_transport *tr, uint8_t *type_out,
		     uint8_t *body, size_t cap, int timeout_ms);
bool gxfp_send_plain_ack(struct gxfp_transport *tr, const uint8_t *body, size_t len,
			 uint8_t expected_cmd, uint8_t *status_out);
bool gxfp_send_plain_drain(struct gxfp_transport *tr, const uint8_t *body, size_t len);
int  gxfp_take_tls_frame(struct gxfp_transport *tr, uint8_t *out, size_t cap, int timeout_ms);

/* High-level Milan-SPI protocol commands */
bool gxfp_cmd_fw_version(struct gxfp_transport *tr, char *out, size_t cap);
bool gxfp_cmd_configure_sensor(struct gxfp_transport *tr, struct gxfp_calibration *cal_out);
bool gxfp_cmd_request_tls(struct gxfp_transport *tr);
bool gxfp_cmd_tls_ok(struct gxfp_transport *tr);
bool gxfp_cmd_fdt_probe(struct gxfp_transport *tr, uint8_t *touchflag, int zones[GXFP_FDT_ZONE_COUNT]);
bool gxfp_cmd_staging_read(struct gxfp_transport *tr, uint32_t selector, uint32_t req_len,
			   uint8_t *out, size_t out_cap, size_t *out_len);
bool gxfp_cmd_factory_e4_sanity(struct gxfp_transport *tr);

/* Capture recipes */
bool gxfp_run_background_recipe(struct gxfp_transport *tr, const struct gxfp_calibration *cal,
				bool warm);
bool gxfp_run_finger_recipe(struct gxfp_transport *tr);
bool gxfp_run_cleanup_recipe(struct gxfp_transport *tr,
			     bool (*consume_tls_img)(void *user, const uint8_t *rec, size_t len),
			     void *user);
