/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "gxfp_proto.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/types.h>

typedef struct gxfp_tls gxfp_tls_t;

gxfp_tls_t *gxfp_tls_new(struct gxfp_transport *tr, const uint8_t *psk, size_t psk_len);
bool        gxfp_tls_handshake(gxfp_tls_t *t, char *err_buf, size_t err_cap);
const char *gxfp_tls_cipher(gxfp_tls_t *t);
ssize_t     gxfp_tls_decrypt_record(gxfp_tls_t *t, const uint8_t *raw, size_t raw_len,
				    uint8_t *out, size_t out_cap);
void        gxfp_tls_free(gxfp_tls_t *t);
