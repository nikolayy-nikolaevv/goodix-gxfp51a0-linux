/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "gxfp_proto.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define GXFP_PMK_LEN		48U
#define GXFP_PMK_CACHE_DIR	"/var/lib/fprint"
#define GXFP_PMK_CACHE_FILE	"/var/lib/fprint/.gxfp51a0-pmk"

bool gxfp_pmk_acquire(struct gxfp_transport *tr, uint8_t pmk[GXFP_PMK_LEN],
		      bool allow_cache, bool *from_cache);
bool gxfp_pmk_cache_save(const uint8_t pmk[GXFP_PMK_LEN]);
