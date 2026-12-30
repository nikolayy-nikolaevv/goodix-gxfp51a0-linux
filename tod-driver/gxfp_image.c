/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "gxfp_image.h"

#include <math.h>
#include <stdlib.h>

static void decode4(const uint8_t b[6], uint16_t p[4])
{
	p[0] = (uint16_t)(((b[0] & 0x0FU) << 8) | b[1]);
	p[1] = (uint16_t)((b[3] << 4) | (b[0] >> 4));
	p[2] = (uint16_t)(((b[5] & 0x0FU) << 8) | b[2]);
	p[3] = (uint16_t)((b[4] << 4) | (b[5] >> 4));
}

bool gxfp_image_decode(const uint8_t *plaintext, size_t len,
		       uint16_t out[GXFP_IMG_PIXELS])
{
	uint16_t wire[GXFP_IMG_WIRE_WIDTH * GXFP_IMG_WIRE_HEIGHT];
	const uint8_t *packed;
	size_t o = 0;

	if (!plaintext || !out || len != GXFP_IMG_PLAINTEXT_LEN)
		return false;

	packed = plaintext + GXFP_IMG_HEADER_LEN;
	for (size_t i = 0; i < GXFP_IMG_PACKED_LEN; i += 6U) {
		uint16_t p[4];
		decode4(packed + i, p);
		wire[o++] = p[0];
		wire[o++] = p[1];
		wire[o++] = p[2];
		wire[o++] = p[3];
	}

	/* Active image is columns 0..63 x rows 0..79; transpose to 80x64 */
	for (size_t y = 0; y < GXFP_IMG_HEIGHT; y++)
		for (size_t x = 0; x < GXFP_IMG_WIDTH; x++)
			out[y * GXFP_IMG_WIDTH + x] = wire[x * GXFP_IMG_WIRE_WIDTH + y];

	return true;
}

static int cmp_double(const void *a, const void *b)
{
	double da = *(const double *)a, db = *(const double *)b;
	return (da > db) - (da < db);
}

void gxfp_image_preprocess(const uint16_t raw[GXFP_IMG_PIXELS],
			   const uint16_t bg[GXFP_IMG_PIXELS],
			   double out[GXFP_IMG_PIXELS])
{
	double sorted[GXFP_IMG_PIXELS];

	for (size_t i = 0; i < GXFP_IMG_PIXELS; i++) {
		out[i] = (double)raw[i] - (double)bg[i];
		sorted[i] = out[i];
	}

	qsort(sorted, GXFP_IMG_PIXELS, sizeof(double), cmp_double);
	double pos = 0.54 * (double)(GXFP_IMG_PIXELS - 1);
	size_t lo = (size_t)floor(pos), hi = (size_t)ceil(pos);
	double frac = pos - (double)lo;
	double p54 = sorted[lo] * (1.0 - frac) + sorted[hi] * frac;

	for (size_t i = 0; i < GXFP_IMG_PIXELS; i++) {
		double v = out[i] - p54;
		out[i] = v > 0.0 ? v : 0.0;
	}
}

void gxfp_image_to_u8(const double img[GXFP_IMG_PIXELS],
		      uint8_t out[GXFP_IMG_PIXELS])
{
	double sorted[GXFP_IMG_PIXELS];
	for (size_t i = 0; i < GXFP_IMG_PIXELS; i++)
		sorted[i] = img[i];
	qsort(sorted, GXFP_IMG_PIXELS, sizeof(double), cmp_double);

	double lo = sorted[(size_t)(0.02 * (GXFP_IMG_PIXELS - 1))];
	double hi = sorted[(size_t)(0.98 * (GXFP_IMG_PIXELS - 1))];
	double span = (hi > lo + 1e-6) ? (hi - lo) : 1.0;

	for (size_t i = 0; i < GXFP_IMG_PIXELS; i++) {
		double v = (img[i] - lo) * 255.0 / span;
		if (v < 0.0) v = 0.0;
		if (v > 255.0) v = 255.0;
		out[i] = (uint8_t)(v + 0.5);
	}
}
