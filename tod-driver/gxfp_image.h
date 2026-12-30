/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GXFP_IMG_WIRE_WIDTH	88U
#define GXFP_IMG_WIRE_HEIGHT	80U
#define GXFP_IMG_WIDTH		80U
#define GXFP_IMG_HEIGHT		64U
#define GXFP_IMG_PIXELS		(GXFP_IMG_WIDTH * GXFP_IMG_HEIGHT)
#define GXFP_IMG_HEADER_LEN	8U
#define GXFP_IMG_PACKED_LEN	10560U
#define GXFP_IMG_TRAILER_LEN	5U
#define GXFP_IMG_PLAINTEXT_LEN	(GXFP_IMG_HEADER_LEN + GXFP_IMG_PACKED_LEN + GXFP_IMG_TRAILER_LEN)

bool gxfp_image_decode(const uint8_t *plaintext, size_t len,
		       uint16_t out[GXFP_IMG_PIXELS]);
void gxfp_image_preprocess(const uint16_t raw[GXFP_IMG_PIXELS],
			   const uint16_t bg[GXFP_IMG_PIXELS],
			   double out[GXFP_IMG_PIXELS]);
void gxfp_image_to_u8(const double img[GXFP_IMG_PIXELS],
		      uint8_t out[GXFP_IMG_PIXELS]);
