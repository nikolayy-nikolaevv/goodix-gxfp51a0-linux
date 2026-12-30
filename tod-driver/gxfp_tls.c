/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "gxfp_tls.h"

#include <openssl/bio.h>
#include <openssl/crypto.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#include <openssl/ssl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GCM_KEY_LEN		16U
#define GCM_FIXED_IV_LEN	4U
#define GCM_EXPLICIT_NONCE_LEN	8U
#define GCM_NONCE_LEN		12U
#define GCM_TAG_LEN		16U
#define GCM_KEY_BLOCK_LEN	40U

struct gxfp_tls {
	struct gxfp_transport *tr;
	SSL_CTX    *ctx;
	SSL        *ssl;
	BIO_METHOD *biom;

	uint8_t     psk[64];
	size_t      psk_len;

	uint8_t     client_key[GCM_KEY_LEN];
	uint8_t     client_iv[GCM_FIXED_IV_LEN];
	uint64_t    read_seq;
	bool        keys_ready;
};

static int bio_write_cb(BIO *b, const char *buf, int len)
{
	gxfp_tls_t *t = BIO_get_data(b);
	const uint8_t *p = (const uint8_t *)buf;
	size_t off = 0;

	BIO_clear_retry_flags(b);
	/* Sensor requires exactly one TLS record per 0xB0 SPI frame */
	while (off + 5U <= (size_t)len) {
		size_t rec = 5U + (((size_t)p[off + 3] << 8) | p[off + 4]);
		if (off + rec > (size_t)len)
			break;
		if (gxfp_write_frame(t->tr, GXFP_PKT_TLS, p + off, rec) < 0)
			return -1;
		off += rec;
	}
	return len;
}

static int bio_read_cb(BIO *b, char *buf, int len)
{
	gxfp_tls_t *t = BIO_get_data(b);
	struct gxfp_transport *tr = t->tr;

	BIO_clear_retry_flags(b);
	if (tr->tls_rx_pos >= tr->tls_rx_len) {
		tr->tls_rx_len = 0;
		tr->tls_rx_pos = 0;
		int r = gxfp_take_tls_frame(tr, tr->tls_rx, sizeof(tr->tls_rx), 4000);
		if (r <= 0)
			return -1;
		tr->tls_rx_len = (size_t)r;
		tr->tls_rx_pos = 0;
	}

	size_t avail = tr->tls_rx_len - tr->tls_rx_pos;
	size_t take = ((size_t)len < avail) ? (size_t)len : avail;
	memcpy(buf, tr->tls_rx + tr->tls_rx_pos, take);
	tr->tls_rx_pos += take;
	return (int)take;
}

static long bio_ctrl_cb(BIO *b, int cmd, long num, void *ptr)
{
	(void)b; (void)num; (void)ptr;
	return (cmd == BIO_CTRL_FLUSH) ? 1 : 0;
}

static int bio_create_cb(BIO *b)
{
	BIO_set_init(b, 1);
	return 1;
}

static unsigned int psk_server_cb(SSL *ssl, const char *identity,
				  unsigned char *psk, unsigned int max_psk_len)
{
	gxfp_tls_t *t = SSL_get_ex_data(ssl, 0);
	if (!t || !identity || strcmp(identity, "Client_identity") != 0 ||
	    t->psk_len > max_psk_len)
		return 0;
	memcpy(psk, t->psk, t->psk_len);
	return (unsigned int)t->psk_len;
}

static void tls12_prf_sha256(const uint8_t *secret, size_t secret_len,
			     const char *label, const uint8_t *seed, size_t seed_len,
			     uint8_t *out, size_t out_len)
{
	size_t llen = strlen(label);
	uint8_t ls[128], a[EVP_MAX_MD_SIZE], tmp[256], blk[EVP_MAX_MD_SIZE];
	unsigned int alen = 0, blen = 0;
	size_t done = 0;

	memcpy(ls, label, llen);
	memcpy(ls + llen, seed, seed_len);
	HMAC(EVP_sha256(), secret, (int)secret_len, ls, llen + seed_len, a, &alen);

	while (done < out_len) {
		memcpy(tmp, a, alen);
		memcpy(tmp + alen, ls, llen + seed_len);
		HMAC(EVP_sha256(), secret, (int)secret_len, tmp, alen + llen + seed_len, blk, &blen);
		size_t take = (blen < out_len - done) ? blen : (out_len - done);
		memcpy(out + done, blk, take);
		done += take;
		HMAC(EVP_sha256(), secret, (int)secret_len, a, alen, a, &alen);
	}
	OPENSSL_cleanse(a, sizeof(a));
	OPENSSL_cleanse(blk, sizeof(blk));
	OPENSSL_cleanse(tmp, sizeof(tmp));
}

static bool derive_keys(gxfp_tls_t *t)
{
	SSL_SESSION *sess = SSL_get_session(t->ssl);
	uint8_t master[48], cr[32], sr[32], seed[64], kb[GCM_KEY_BLOCK_LEN];

	if (!sess ||
	    SSL_SESSION_get_master_key(sess, master, sizeof(master)) != sizeof(master) ||
	    SSL_get_client_random(t->ssl, cr, sizeof(cr)) != sizeof(cr) ||
	    SSL_get_server_random(t->ssl, sr, sizeof(sr)) != sizeof(sr))
		return false;

	memcpy(seed, sr, 32);
	memcpy(seed + 32, cr, 32);
	tls12_prf_sha256(master, sizeof(master), "key expansion", seed, sizeof(seed),
			 kb, sizeof(kb));
	memcpy(t->client_key, kb, GCM_KEY_LEN);
	memcpy(t->client_iv, kb + 2 * GCM_KEY_LEN, GCM_FIXED_IV_LEN);

	/* Client Finished was seq 0; first application data record is seq 1 */
	t->read_seq = 1;
	t->keys_ready = true;
	OPENSSL_cleanse(master, sizeof(master));
	OPENSSL_cleanse(kb, sizeof(kb));
	return true;
}

gxfp_tls_t *gxfp_tls_new(struct gxfp_transport *tr, const uint8_t *psk, size_t psk_len)
{
	if (!tr || !psk || psk_len == 0 || psk_len > 64)
		return NULL;
	gxfp_tls_t *t = calloc(1, sizeof(*t));
	if (!t)
		return NULL;
	t->tr = tr;
	memcpy(t->psk, psk, psk_len);
	t->psk_len = psk_len;
	return t;
}

bool gxfp_tls_handshake(gxfp_tls_t *t, char *err_buf, size_t err_cap)
{
	t->ctx = SSL_CTX_new(TLS_server_method());
	if (!t->ctx) {
		snprintf(err_buf, err_cap, "SSL_CTX_new failed");
		return false;
	}

	SSL_CTX_set_min_proto_version(t->ctx, TLS1_2_VERSION);
	SSL_CTX_set_max_proto_version(t->ctx, TLS1_2_VERSION);
	SSL_CTX_set_options(t->ctx, SSL_OP_NO_EXTENDED_MASTER_SECRET);
	SSL_CTX_set_security_level(t->ctx, 0);

	if (!SSL_CTX_set_cipher_list(t->ctx, "PSK-AES128-GCM-SHA256:@SECLEVEL=0")) {
		snprintf(err_buf, err_cap, "PSK-AES128-GCM-SHA256 unavailable");
		return false;
	}
	SSL_CTX_set_psk_server_callback(t->ctx, psk_server_cb);
	SSL_CTX_use_psk_identity_hint(t->ctx, "Client_identity");

	t->ssl = SSL_new(t->ctx);
	if (!t->ssl) {
		snprintf(err_buf, err_cap, "SSL_new failed");
		return false;
	}
	SSL_set_ex_data(t->ssl, 0, t);

	t->biom = BIO_meth_new(BIO_get_new_index() | BIO_TYPE_SOURCE_SINK, "gxfp51a0");
	BIO_meth_set_write(t->biom, bio_write_cb);
	BIO_meth_set_read(t->biom, bio_read_cb);
	BIO_meth_set_ctrl(t->biom, bio_ctrl_cb);
	BIO_meth_set_create(t->biom, bio_create_cb);

	BIO *bio = BIO_new(t->biom);
	BIO_set_data(bio, t);
	SSL_set_bio(t->ssl, bio, bio);

	t->tr->tls_rx_len = 0;
	t->tr->tls_rx_pos = 0;

	int r = SSL_accept(t->ssl);
	if (r != 1) {
		unsigned long e = ERR_get_error();
		char ebuf[192] = "";
		if (e)
			ERR_error_string_n(e, ebuf, sizeof(ebuf));
		snprintf(err_buf, err_cap, "SSL_accept failed (%d/%d): %s",
			 r, SSL_get_error(t->ssl, r), ebuf);
		return false;
	}

	if (!derive_keys(t)) {
		snprintf(err_buf, err_cap, "TLS 1.2 key derivation failed");
		return false;
	}
	return true;
}

const char *gxfp_tls_cipher(gxfp_tls_t *t)
{
	return (t && t->ssl) ? SSL_get_cipher(t->ssl) : "none";
}

ssize_t gxfp_tls_decrypt_record(gxfp_tls_t *t, const uint8_t *raw, size_t raw_len,
				uint8_t *out, size_t out_cap)
{
	if (!t || !t->keys_ready || !raw || !out || raw_len < 5U)
		return -1;
	if (raw[0] != 0x17 || raw[1] != 0x03 || raw[2] != 0x03)
		return -1;

	size_t body_len = ((size_t)raw[3] << 8) | raw[4];
	if (body_len + 5U != raw_len || body_len < GCM_EXPLICIT_NONCE_LEN + GCM_TAG_LEN)
		return -1;

	size_t cipher_len = body_len - GCM_EXPLICIT_NONCE_LEN - GCM_TAG_LEN;
	if (cipher_len > out_cap)
		return -1;

	const uint8_t *body = raw + 5;
	const uint8_t *cipher = body + GCM_EXPLICIT_NONCE_LEN;
	const uint8_t *tag = cipher + cipher_len;

	uint8_t nonce[GCM_NONCE_LEN], aad[13];
	memcpy(nonce, t->client_iv, GCM_FIXED_IV_LEN);
	memcpy(nonce + GCM_FIXED_IV_LEN, body, GCM_EXPLICIT_NONCE_LEN);

	for (int i = 0; i < 8; i++)
		aad[i] = (uint8_t)(t->read_seq >> (56 - 8 * i));
	aad[8] = raw[0];
	aad[9] = raw[1];
	aad[10] = raw[2];
	aad[11] = (uint8_t)(cipher_len >> 8);
	aad[12] = (uint8_t)cipher_len;

	EVP_CIPHER_CTX *c = EVP_CIPHER_CTX_new();
	int n = 0, fin = 0;
	ssize_t res = -1;
	if (c &&
	    EVP_DecryptInit_ex(c, EVP_aes_128_gcm(), NULL, NULL, NULL) == 1 &&
	    EVP_CIPHER_CTX_ctrl(c, EVP_CTRL_GCM_SET_IVLEN, sizeof(nonce), NULL) == 1 &&
	    EVP_DecryptInit_ex(c, NULL, NULL, t->client_key, nonce) == 1 &&
	    EVP_DecryptUpdate(c, NULL, &n, aad, sizeof(aad)) == 1 &&
	    EVP_DecryptUpdate(c, out, &n, cipher, (int)cipher_len) == 1 &&
	    EVP_CIPHER_CTX_ctrl(c, EVP_CTRL_GCM_SET_TAG, GCM_TAG_LEN, (void *)tag) == 1 &&
	    EVP_DecryptFinal_ex(c, out + n, &fin) == 1 &&
	    (size_t)(n + fin) == cipher_len) {
		t->read_seq++;
		res = (ssize_t)cipher_len;
	}

	EVP_CIPHER_CTX_free(c);
	OPENSSL_cleanse(nonce, sizeof(nonce));
	OPENSSL_cleanse(aad, sizeof(aad));
	return res;
}

void gxfp_tls_free(gxfp_tls_t *t)
{
	if (!t)
		return;
	if (t->ssl)
		SSL_free(t->ssl);
	if (t->ctx)
		SSL_CTX_free(t->ctx);
	if (t->biom)
		BIO_meth_free(t->biom);
	OPENSSL_cleanse(t->psk, sizeof(t->psk));
	OPENSSL_cleanse(t->client_key, sizeof(t->client_key));
	free(t);
}
