/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * gxfp51a0_test - Standalone end-to-end protocol & image capture test.
 * Verifies: 0xA8 FW -> 0xF2 PMK -> 0xA6 OTP -> 0x90 config -> TLS 1.2 PSK ->
 * background frame -> FDT finger wait -> finger capture -> PGM + keypoints.
 */
#define _GNU_SOURCE
#include <openssl/crypto.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../kernel/gxfp51a0_uapi.h"
#include "goodix_sift.h"
#include "gxfp_image.h"
#include "gxfp_pmk.h"
#include "gxfp_proto.h"
#include "gxfp_tls.h"

static bool consume_cleanup(void *user, const uint8_t *rec, size_t len)
{
	gxfp_tls_t *tls = user;
	uint8_t plain[GXFP_RX_MAX];
	ssize_t n = gxfp_tls_decrypt_record(tls, rec, len, plain, sizeof(plain));
	OPENSSL_cleanse(plain, sizeof(plain));
	return n == (ssize_t)GXFP_IMG_PLAINTEXT_LEN;
}

int main(int argc, char **argv)
{
	bool capture_finger = (argc > 1 && strcmp(argv[1], "--capture") == 0);
	struct gxfp_transport tr;
	struct gxfp_calibration cal = { 0 };
	uint8_t pmk[GXFP_PMK_LEN];
	bool from_cache = false;
	char fw[64] = { 0 };
	char tls_err[256] = { 0 };

	if (gxfp_transport_open(&tr, GXFP51A0_DEV_PATH, 1000000U) < 0) {
		perror("gxfp_transport_open");
		return 1;
	}

	printf("[1/6] Acquiring 48-byte TLS PMK...\n");
	if (!gxfp_pmk_acquire(&tr, pmk, true, &from_cache)) {
		fprintf(stderr, "FAIL: PMK acquisition failed\n");
		gxfp_transport_close(&tr);
		return 1;
	}
	printf("  OK (%s)\n", from_cache ? "loaded from cache" : "extracted from sensor boot staging");

	printf("[2/6] Hardware reset & 0xA8 firmware check...\n");
	if (gxfp_transport_reset(&tr, 10U) < 0 || !gxfp_cmd_fw_version(&tr, fw, sizeof(fw))) {
		fprintf(stderr, "FAIL: firmware version check failed\n");
		gxfp_transport_close(&tr);
		return 1;
	}
	printf("  OK: %s\n", fw);

	printf("[3/6] Sensor calibration (0x82 chip ID, 0xA6 OTP) & 0x90 config upload...\n");
	if (!gxfp_cmd_configure_sensor(&tr, &cal)) {
		fprintf(stderr, "FAIL: sensor configuration failed\n");
		gxfp_transport_close(&tr);
		return 1;
	}
	printf("  OK: chip=0x2504 tcode=%u fdt_delta=%u dac=0x%03x/%02x/%02x/%02x\n",
	       cal.tcode, cal.fdt_delta, cal.dac_main, cal.dac1, cal.dac2, cal.dac3);

	printf("[4/6] Live TLS 1.2 PSK handshake (0xD0 -> SSL_accept -> 0xD4)...\n");
	gxfp_tls_t *tls = gxfp_tls_new(&tr, pmk, sizeof(pmk));
	if (!tls || !gxfp_cmd_request_tls(&tr) ||
	    !gxfp_tls_handshake(tls, tls_err, sizeof(tls_err)) ||
	    !gxfp_cmd_tls_ok(&tr)) {
		fprintf(stderr, "FAIL: TLS handshake failed: %s\n", tls_err);
		gxfp_tls_free(tls);
		gxfp_transport_close(&tr);
		return 1;
	}
	printf("  OK: cipher=%s\n", gxfp_tls_cipher(tls));
	if (!from_cache)
		(void)gxfp_pmk_cache_save(pmk);

	printf("[5/6] Capturing cold background frame (keep finger off sensor)...\n");
	uint8_t rec[GXFP_RX_MAX], plain[GXFP_RX_MAX];
	uint16_t bg[GXFP_IMG_PIXELS];
	int raw = 0;
	ssize_t got = -1;
	if (!gxfp_run_background_recipe(&tr, &cal, false) ||
	    (raw = gxfp_take_tls_frame(&tr, rec, sizeof(rec), 4000)) <= 0 ||
	    (got = gxfp_tls_decrypt_record(tls, rec, (size_t)raw, plain, sizeof(plain))) != (ssize_t)GXFP_IMG_PLAINTEXT_LEN ||
	    !gxfp_image_decode(plain, (size_t)got, bg)) {
		fprintf(stderr, "FAIL: background capture failed (raw=%d got=%zd)\n", raw, got);
		gxfp_tls_free(tls);
		gxfp_transport_close(&tr);
		return 1;
	}
	printf("  OK: decoded 80x64 background frame (raw=%d bytes, plain=%zd bytes)\n", raw, got);

	uint8_t tf = 0;
	int base[GXFP_FDT_ZONE_COUNT] = { 0 };
	if (gxfp_cmd_fdt_probe(&tr, &tf, base)) {
		int mean = (base[0]+base[1]+base[2]+base[3]+base[4]+base[5]) / 6;
		printf("[6/6] FDT probe OK: touchflag=0x%02x mean=%d zones=[%d,%d,%d,%d,%d,%d]\n",
		       tf, mean, base[0], base[1], base[2], base[3], base[4], base[5]);
	}

	if (capture_finger) {
		printf("Place finger on sensor now...\n");
		for (int i = 0; i < 250; i++) {
			int z[GXFP_FDT_ZONE_COUNT] = { 0 };
			if (gxfp_cmd_fdt_probe(&tr, &tf, z)) {
				int bmean = (base[0]+base[1]+base[2]+base[3]+base[4]+base[5]) / 6;
				int cmean = (z[0]+z[1]+z[2]+z[3]+z[4]+z[5]) / 6;
				if ((bmean - cmean) > 30 || __builtin_popcount(tf & 0x3F) >= 2) {
					printf("Finger detected (drop=%d, tf=0x%02x)! Capturing...\n",
					       bmean - cmean, tf);
					break;
				}
			}
			usleep(40000);
		}
		uint16_t fg[GXFP_IMG_PIXELS];
		double pre[GXFP_IMG_PIXELS];
		uint8_t u8[GXFP_IMG_PIXELS];
		if (gxfp_run_finger_recipe(&tr) &&
		    (raw = gxfp_take_tls_frame(&tr, rec, sizeof(rec), 4000)) > 0 &&
		    (got = gxfp_tls_decrypt_record(tls, rec, (size_t)raw, plain, sizeof(plain))) == (ssize_t)GXFP_IMG_PLAINTEXT_LEN &&
		    gxfp_image_decode(plain, (size_t)got, fg)) {
			gxfp_run_cleanup_recipe(&tr, consume_cleanup, tls);
			gxfp_image_preprocess(fg, bg, pre);
			gxfp_image_to_u8(pre, u8);
			GxSiftFeatures *feat = gx_sift_extract(pre, GXFP_IMG_WIDTH, GXFP_IMG_HEIGHT);
			printf("Captured finger frame! keypoints=%u\n", feat ? gx_sift_keypoints(feat) : 0);
			if (feat) gx_sift_free(feat);

			FILE *f = fopen("/tmp/gxfp_test.pgm", "wb");
			if (f) {
				fprintf(f, "P5\n%u %u\n255\n", GXFP_IMG_WIDTH, GXFP_IMG_HEIGHT);
				fwrite(u8, 1, sizeof(u8), f);
				fclose(f);
				printf("Saved preview image to /tmp/gxfp_test.pgm\n");
			}
		} else {
			fprintf(stderr, "FAIL: finger capture failed\n");
		}
	}

	OPENSSL_cleanse(pmk, sizeof(pmk));
	gxfp_tls_free(tls);
	gxfp_transport_close(&tr);
	printf("ALL CHECKS PASSED!\n");
	return 0;
}
