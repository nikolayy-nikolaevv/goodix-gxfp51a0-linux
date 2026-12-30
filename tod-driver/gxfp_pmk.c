/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define _GNU_SOURCE
#include "gxfp_pmk.h"

#include <errno.h>
#include <fcntl.h>
#include <openssl/crypto.h>
#include <openssl/evp.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define GXFP_SALT_LEN		16U
#define GXFP_BODY_LEN		256U
#define GXFP_READ_LEN		80U
#define GXFP_STAGING_LEN	(GXFP_BODY_LEN - 8U)

static const uint8_t GOODIX_FALLBACK_SEED[16] = {
	0x5c, 0xba, 0x6e, 0x25, 0x81, 0x95, 0x18, 0xde,
	0x2d, 0x53, 0xe9, 0x6d, 0xc0, 0x34, 0x7a, 0xb0
};

static bool derive_factory_key(const uint8_t salt[GXFP_SALT_LEN], uint8_t key[16])
{
	uint8_t input[80] = { 0 };
	uint8_t digest[32];
	unsigned int n = 0;

	memcpy(input, salt, GXFP_SALT_LEN);
	memcpy(input + 64, GOODIX_FALLBACK_SEED, sizeof(GOODIX_FALLBACK_SEED));
	bool ok = EVP_Digest(input, sizeof(input), digest, &n, EVP_sha256(), NULL) == 1 && n == 32;
	if (ok)
		memcpy(key, digest, 16);
	OPENSSL_cleanse(digest, sizeof(digest));
	OPENSSL_cleanse(input, sizeof(input));
	return ok;
}

static bool decrypt_pmk_blob(const uint8_t *body, size_t body_len, uint8_t pmk[GXFP_PMK_LEN])
{
	EVP_CIPHER_CTX *ctx = NULL;
	uint8_t key[16], plain[GXFP_BODY_LEN - GXFP_SALT_LEN];
	int out1 = 0, out2 = 0;
	bool ok = false;

	if (!derive_factory_key(body, key))
		return false;

	ctx = EVP_CIPHER_CTX_new();
	if (!ctx)
		goto out;
	if (EVP_DecryptInit_ex(ctx, EVP_aes_128_cbc(), NULL, key, body) != 1 ||
	    EVP_CIPHER_CTX_set_padding(ctx, 0) != 1 ||
	    EVP_DecryptUpdate(ctx, plain, &out1, body + GXFP_SALT_LEN,
			      (int)(body_len - GXFP_SALT_LEN)) != 1 ||
	    EVP_DecryptFinal_ex(ctx, plain + out1, &out2) != 1)
		goto out;

	if (out1 + out2 != (int)(body_len - GXFP_SALT_LEN))
		goto out;

	uint32_t mlen = ((uint32_t)plain[2] << 24) | ((uint32_t)plain[3] << 16) |
			((uint32_t)plain[4] << 8)  | (uint32_t)plain[5];
	if (plain[0] != 0x00 || plain[1] != 0x0D || mlen != GXFP_PMK_LEN)
		goto out;

	memcpy(pmk, plain + 6, GXFP_PMK_LEN);
	ok = true;
out:
	EVP_CIPHER_CTX_free(ctx);
	OPENSSL_cleanse(plain, sizeof(plain));
	OPENSSL_cleanse(key, sizeof(key));
	if (!ok)
		OPENSSL_cleanse(pmk, GXFP_PMK_LEN);
	return ok;
}

static bool recover_first_byte(const uint8_t *damaged, size_t len, uint8_t pmk[GXFP_PMK_LEN])
{
	uint8_t cand_body[GXFP_BODY_LEN];
	uint8_t cand_pmk[GXFP_PMK_LEN];
	unsigned hits = 0;

	if (len < GXFP_READ_LEN || len > GXFP_BODY_LEN)
		return false;

	memcpy(cand_body, damaged, len);
	for (unsigned b = 0; b <= 0xFFU; b++) {
		cand_body[0] = (uint8_t)b;
		if (decrypt_pmk_blob(cand_body, len, cand_pmk)) {
			hits++;
			memcpy(pmk, cand_pmk, GXFP_PMK_LEN);
		}
	}
	OPENSSL_cleanse(cand_pmk, sizeof(cand_pmk));
	OPENSSL_cleanse(cand_body, sizeof(cand_body));
	if (hits != 1) {
		OPENSSL_cleanse(pmk, GXFP_PMK_LEN);
		return false;
	}
	return true;
}

static bool pmk_cache_load(uint8_t pmk[GXFP_PMK_LEN])
{
	struct stat st;
	if (stat(GXFP_PMK_CACHE_FILE, &st) != 0)
		return false;
	if (!S_ISREG(st.st_mode) || st.st_uid != geteuid() || (st.st_mode & 0077) != 0)
		return false;
	if (st.st_size != GXFP_PMK_LEN)
		return false;

	int fd = open(GXFP_PMK_CACHE_FILE, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return false;
	ssize_t n = read(fd, pmk, GXFP_PMK_LEN);
	close(fd);
	if (n != GXFP_PMK_LEN) {
		OPENSSL_cleanse(pmk, GXFP_PMK_LEN);
		return false;
	}
	return true;
}

bool gxfp_pmk_cache_save(const uint8_t pmk[GXFP_PMK_LEN])
{
	(void)mkdir(GXFP_PMK_CACHE_DIR, 0700);
	int fd = open(GXFP_PMK_CACHE_FILE, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
	if (fd < 0)
		return false;
	ssize_t n = write(fd, pmk, GXFP_PMK_LEN);
	(void)fchmod(fd, 0600);
	(void)fsync(fd);
	close(fd);
	return n == GXFP_PMK_LEN;
}

bool gxfp_pmk_acquire(struct gxfp_transport *tr, uint8_t pmk[GXFP_PMK_LEN],
		      bool allow_cache, bool *from_cache)
{
	if (from_cache)
		*from_cache = false;

	if (allow_cache && pmk_cache_load(pmk)) {
		if (from_cache)
			*from_cache = true;
		return true;
	}

	uint8_t staging[GXFP_STAGING_LEN];
	size_t staging_len = 0;

	for (int attempt = 0; attempt < 4; attempt++) {
		if (gxfp_transport_reset(tr, 10U) < 0)
			return false;

		if (gxfp_cmd_staging_read(tr, 0x08004000U, GXFP_BODY_LEN,
					  staging, sizeof(staging), &staging_len) &&
		    staging_len == GXFP_STAGING_LEN &&
		    recover_first_byte(staging, GXFP_READ_LEN, pmk) &&
		    gxfp_cmd_factory_e4_sanity(tr)) {
			OPENSSL_cleanse(staging, sizeof(staging));
			return true;
		}
		usleep(50000);
	}

	OPENSSL_cleanse(staging, sizeof(staging));
	OPENSSL_cleanse(pmk, GXFP_PMK_LEN);
	return false;
}
