/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Goodix GXFP51A0 SPI libfprint-2-tod driver plugin.
 *
 * Uses /dev/gxfp51a0 (provided by gxfp51a0.ko) for SPI transport, dynamic
 * ACPI GPIO reset/IRQ, and S3 suspend/resume tracking.
 */

#define FP_COMPONENT "gxfp51a0"
#define _GNU_SOURCE

#include <drivers_api.h>
#include <glib.h>
#include <gmodule.h>
#include <math.h>
#include <openssl/crypto.h>
#include <string.h>
#include <unistd.h>

#include "../kernel/gxfp51a0_uapi.h"
#include "goodix_sift.h"
#include "gxfp_image.h"
#include "gxfp_pmk.h"
#include "gxfp_proto.h"
#include "gxfp_tls.h"

#define GXFP_ENROLL_STAGES			15
#define GXFP_MIN_KEYPOINTS			25
#define GXFP_MIN_CONTRAST_STD			50.0
#define GXFP_TOUCH_SETTLE_US			35000
#define GXFP_FDT_POLL_US			20000
#define GXFP_MATCH_THRESHOLD			7
#define GXFP_RESCUE_BEST_MIN			4
#define GXFP_RESCUE_SCORE_MIN			4
#define GXFP_RESCUE_SCORE_MAX			6
#define GXFP_RESCUE_MIN_OVERLAP			1200
#define GXFP_RESCUE_MIN_ZNCC_MILLI		700
#define GXFP_RESCUE_MIN_AGREE_PERMILLE		820
#define GXFP_ROT_MIN_OVERLAP			1200
#define GXFP_ROT_MIN_ZNCC_MILLI			650
#define GXFP_ROT_MIN_AGREE_PERMILLE		800

#define GXFP_FDT_DROP_THRESHOLD			30
#define GXFP_FDT_ABS_DEFAULT			340
#define GXFP_FDT_ABS_MARGIN			24

struct _FpiDeviceGxfp51a0 {
	FpDevice parent;

	gchar                  *dev_path;
	struct gxfp_transport   tr;
	gxfp_tls_t             *tls;
	gboolean                tls_up;

	guint8                  pmk[GXFP_PMK_LEN];
	gboolean                pmk_ready;
	gboolean                pmk_from_cache;

	struct gxfp_calibration cal;
	gboolean                have_cal;

	guint16                 bg_frame[GXFP_IMG_PIXELS];
	gboolean                have_bg;
	gboolean                bg_dirty;
	guint16                 clean_bg[GXFP_IMG_PIXELS];
	gboolean                have_clean_bg;

	int                     fdt_base[GXFP_FDT_ZONE_COUNT];
	int                     fdt_abs;
	gboolean                have_fdt;
	gboolean                needs_release;
	gboolean                cleanup_pending;
	gint64                  last_capture_ms;

	/* Active enroll / suspend-resume state */
	GPtrArray              *enroll_views;
	gint                    enroll_stage;
	GCancellable           *active_cancel;
	gboolean                worker_running;
	gboolean                suspended;
	gboolean                suspend_pending;
	GAsyncReadyCallback     paused_cb;
	GMutex                  hw_lock;
};

G_DECLARE_FINAL_TYPE(FpiDeviceGxfp51a0, fpi_device_gxfp51a0, FPI, DEVICE_GXFP51A0, FpDevice)
G_DEFINE_TYPE(FpiDeviceGxfp51a0, fpi_device_gxfp51a0, FP_TYPE_DEVICE)

static const FpIdEntry gxfp51a0_id_table[] = {
	{ .virtual_envvar = "GXFP51A0_DEVICE" },
	{ .virtual_envvar = NULL }
};

/* ---- FDT helpers ---- */

static int fdt_mean(const int z[GXFP_FDT_ZONE_COUNT])
{
	int s = 0;
	for (unsigned i = 0; i < GXFP_FDT_ZONE_COUNT; i++)
		s += z[i];
	return s / (int)GXFP_FDT_ZONE_COUNT;
}

static int fdt_drop(const int base[GXFP_FDT_ZONE_COUNT], const int cur[GXFP_FDT_ZONE_COUNT])
{
	return fdt_mean(base) - fdt_mean(cur);
}

static gboolean fdt_is_finger(FpiDeviceGxfp51a0 *self, guint8 tf,
			      const int cur[GXFP_FDT_ZONE_COUNT])
{
	guint bits = 0;
	for (guint i = 0; i < 6; i++)
		if (tf & (1U << i))
			bits++;

	if (bits >= 2)
		return TRUE;
	if (self->have_fdt && fdt_drop(self->fdt_base, cur) > GXFP_FDT_DROP_THRESHOLD)
		return TRUE;
	if (fdt_mean(cur) < self->fdt_abs)
		return TRUE;
	return FALSE;
}

/* ---- Session & capture (runs on worker thread) ---- */

static void session_teardown(FpiDeviceGxfp51a0 *self)
{
	g_clear_pointer(&self->tls, gxfp_tls_free);
	self->tls_up = FALSE;
	self->have_bg = FALSE;
	self->have_fdt = FALSE;
	self->cleanup_pending = FALSE;
}

static bool consume_cleanup_record(void *user, const uint8_t *rec, size_t len)
{
	FpiDeviceGxfp51a0 *self = user;
	g_autofree uint8_t *plain = g_malloc(GXFP_RX_MAX);
	ssize_t n = gxfp_tls_decrypt_record(self->tls, rec, len, plain, GXFP_RX_MAX);
	OPENSSL_cleanse(plain, GXFP_RX_MAX);
	return n == (ssize_t)GXFP_IMG_PLAINTEXT_LEN;
}

static gboolean capture_raw_frame(FpiDeviceGxfp51a0 *self, guint16 out[GXFP_IMG_PIXELS],
				  gboolean background, gboolean do_cleanup)
{
	g_autofree uint8_t *rec = g_malloc(GXFP_RX_MAX);
	g_autofree uint8_t *plain = g_malloc(GXFP_RX_MAX);

	bool ok = background
		? gxfp_run_background_recipe(&self->tr, &self->cal, FALSE)
		: gxfp_run_finger_recipe(&self->tr);
	if (!ok)
		return FALSE;

	int raw = gxfp_take_tls_frame(&self->tr, rec, GXFP_RX_MAX, 4000);
	if (raw <= 0)
		return FALSE;

	ssize_t got = gxfp_tls_decrypt_record(self->tls, rec, (size_t)raw, plain, GXFP_RX_MAX);
	if (got != (ssize_t)GXFP_IMG_PLAINTEXT_LEN) {
		fp_warn("GXFP51A0: TLS image decrypt failed (raw=%d, got=%zd)", raw, got);
		return FALSE;
	}

	if (!gxfp_image_decode(plain, (size_t)got, out))
		return FALSE;

	if (!background) {
		if (do_cleanup) {
			if (!gxfp_run_cleanup_recipe(&self->tr, consume_cleanup_record, self)) {
				fp_warn("GXFP51A0: post-capture cleanup failed; invalidating session");
				session_teardown(self);
			}
			self->cleanup_pending = FALSE;
		} else {
			self->cleanup_pending = TRUE;
		}
	}
	return TRUE;
}

static gboolean session_prepare_once(FpiDeviceGxfp51a0 *self, gboolean allow_cache,
				     GError **error)
{
	char fw[64] = { 0 };
	char tls_err[256] = { 0 };

	session_teardown(self);

	if (!self->pmk_ready) {
		bool from_cache = false;
		if (!gxfp_pmk_acquire(&self->tr, self->pmk, allow_cache, &from_cache)) {
			g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED,
				    "Failed to acquire 48-byte TLS PMK");
			return FALSE;
		}
		self->pmk_ready = TRUE;
		self->pmk_from_cache = from_cache;
	}

	/* Clean hardware reset boundary before init */
	if (gxfp_transport_reset(&self->tr, 10U) < 0) {
		g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED, "Hardware reset failed");
		return FALSE;
	}

	if (!gxfp_cmd_fw_version(&self->tr, fw, sizeof(fw))) {
		g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED, "0xA8 firmware query failed");
		return FALSE;
	}
	fp_info("GXFP51A0 firmware: %s", fw);

	if (!gxfp_cmd_configure_sensor(&self->tr, &self->cal)) {
		g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED,
			    "Sensor calibration / 0x90 config upload failed");
		return FALSE;
	}
	self->have_cal = TRUE;

	if (!gxfp_cmd_request_tls(&self->tr)) {
		g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED, "0xD0 TLS request rejected");
		return FALSE;
	}

	self->tls = gxfp_tls_new(&self->tr, self->pmk, GXFP_PMK_LEN);
	if (!self->tls || !gxfp_tls_handshake(self->tls, tls_err, sizeof(tls_err))) {
		g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED, "TLS handshake failed: %s",
			    tls_err[0] ? tls_err : "unknown");
		return FALSE;
	}

	if (!gxfp_cmd_tls_ok(&self->tr)) {
		g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED, "0xD4 TLS confirm rejected");
		return FALSE;
	}

	self->tls_up = TRUE;
	fp_info("GXFP51A0 TLS session established (%s)", gxfp_tls_cipher(self->tls));
	if (!self->pmk_from_cache)
		(void)gxfp_pmk_cache_save(self->pmk);

	/* Wait briefly if a finger is already resting on the sensor so we don't
	 * contaminate the background reference plane. */
	gboolean sensor_clear = FALSE;
	{
		uint8_t tf_pre = 0;
		int z[GXFP_FDT_ZONE_COUNT] = { 0 };
		for (int w = 0; w < 30; w++) {
			if (!gxfp_cmd_fdt_probe(&self->tr, &tf_pre, z))
				break;
			guint bits = (guint)__builtin_popcount(tf_pre & 0x3FU);
			int m = fdt_mean(z);
			if (bits == 0 && m >= 325) {
				sensor_clear = TRUE;
				break;
			}
			if (w == 0)
				g_message("GXFP51A0: finger on sensor during init (tf=0x%02x mean=%d); waiting for lift",
					  tf_pre, m);
			g_usleep(50000);
		}
	}

	/* Capture cold background frame (or reuse last known clean bg if finger never lifted) */
	if (sensor_clear || !self->have_clean_bg) {
		if (!capture_raw_frame(self, self->bg_frame, TRUE, TRUE)) {
			g_set_error(error, G_IO_ERROR, G_IO_ERROR_FAILED, "Background frame capture failed");
			return FALSE;
		}
	} else {
		memcpy(self->bg_frame, self->clean_bg, sizeof(self->bg_frame));
		g_message("GXFP51A0: reusing last clean background frame while finger is down");
	}
	self->have_bg = TRUE;

	/* Establish FDT baseline — NEVER overwrite baseline with a finger-down reading! */
	uint8_t tf = 0;
	int zones[GXFP_FDT_ZONE_COUNT] = { 0 };
	if (gxfp_cmd_fdt_probe(&self->tr, &tf, zones)) {
		guint bits = (guint)__builtin_popcount(tf & 0x3FU);
		int m = fdt_mean(zones);
		if (sensor_clear && bits == 0 && m >= 325) {
			memcpy(self->fdt_base, zones, sizeof(self->fdt_base));
			memcpy(self->clean_bg, self->bg_frame, sizeof(self->clean_bg));
			self->have_clean_bg = TRUE;
			self->bg_dirty = FALSE;
			self->fdt_abs = (m > GXFP_FDT_ABS_MARGIN + 50)
				      ? (m - GXFP_FDT_ABS_MARGIN)
				      : GXFP_FDT_ABS_DEFAULT;
			self->have_fdt = TRUE;
			g_message("GXFP51A0: ready (clean FDT base=%d floor=%d tf=0x%02x)",
				  m, self->fdt_abs, tf);
		} else {
			self->bg_dirty = TRUE;
			if (!self->have_fdt)
				self->fdt_abs = GXFP_FDT_ABS_DEFAULT;
			g_message("GXFP51A0: ready with dirty bg (tf=0x%02x mean=%d); will refresh on lift",
				  tf, m);
		}
	} else {
		self->bg_dirty = TRUE;
		if (!self->have_fdt)
			self->fdt_abs = GXFP_FDT_ABS_DEFAULT;
	}

	return TRUE;
}

static gboolean session_ensure_ready(FpiDeviceGxfp51a0 *self, GError **error)
{
	if (gxfp_transport_check_suspended(&self->tr)) {
		fp_info("GXFP51A0: S3 suspend/resume detected; forcing cold re-init");
		session_teardown(self);
	}

	if (self->tls_up && self->have_bg)
		return TRUE;

	GError *local_err = NULL;
	if (session_prepare_once(self, TRUE, &local_err))
		return TRUE;

	/* If cached PMK failed TLS, retry once with fresh hardware staging read */
	if (self->pmk_from_cache) {
		fp_warn("GXFP51A0: cached PMK session failed (%s); re-extracting PMK",
			local_err ? local_err->message : "unknown");
		g_clear_error(&local_err);
		OPENSSL_cleanse(self->pmk, sizeof(self->pmk));
		self->pmk_ready = FALSE;
		self->pmk_from_cache = FALSE;
		if (session_prepare_once(self, FALSE, &local_err))
			return TRUE;
	}

	g_propagate_error(error, local_err);
	return FALSE;
}

/* ---- Print serialization & matching ---- */

static GVariant *views_to_variant(GPtrArray *views)
{
	GVariantBuilder builder;
	g_variant_builder_init(&builder, G_VARIANT_TYPE("aay"));
	for (guint i = 0; i < views->len; i++) {
		GxSiftFeatures *f = g_ptr_array_index(views, i);
		g_autoptr(GByteArray) blob = gx_sift_serialize(f);
		if (!blob)
			continue;
		GVariant *item = g_variant_new_fixed_array(G_VARIANT_TYPE_BYTE,
							   blob->data, blob->len, 1);
		g_variant_builder_add_value(&builder, item);
	}
	return g_variant_builder_end(&builder);
}

static GPtrArray *views_from_print(FpPrint *print)
{
	g_autoptr(GVariant) data = NULL;
	GPtrArray *views = g_ptr_array_new_with_free_func((GDestroyNotify)gx_sift_free);
	GVariantIter iter;
	GVariant *item;

	g_object_get(print, "fpi-data", &data, NULL);
	if (!data || !g_variant_is_of_type(data, G_VARIANT_TYPE("aay")))
		return views;

	g_variant_iter_init(&iter, data);
	while ((item = g_variant_iter_next_value(&iter)) != NULL) {
		gsize len = 0;
		const guint8 *bytes = g_variant_get_fixed_array(item, &len, 1);
		GxSiftFeatures *f = (bytes && len > 0) ? gx_sift_deserialize(bytes, len) : NULL;
		if (f)
			g_ptr_array_add(views, f);
		g_variant_unref(item);
	}
	return views;
}

static int score_probe_against_views_unrotated(GPtrArray *views, const GxSiftFeatures *probe)
{
	int best = 0;
	if (!probe || !views)
		return 0;
	for (guint i = 0; i < views->len; i++) {
		int score = gx_sift_match(probe, g_ptr_array_index(views, i));
		if (score > best)
			best = score;
	}
	return best;
}

static gboolean pixel_rescue_views(GPtrArray *views, const GxSiftFeatures *probe, int best)
{
	if (best < GXFP_RESCUE_BEST_MIN || !views)
		return FALSE;
	for (guint i = 0; i < views->len; i++) {
		GxSiftFeatures *v = g_ptr_array_index(views, i);
		int score = gx_sift_match(probe, v);
		if (score < GXFP_RESCUE_SCORE_MIN || score > GXFP_RESCUE_SCORE_MAX)
			continue;
		int inliers = 0, overlap = 0, zncc = 0, agree = 0;
		if (gx_sift_pixel_overlap_metrics(probe, v, &inliers, &overlap, &zncc, &agree) &&
		    overlap >= GXFP_RESCUE_MIN_OVERLAP &&
		    zncc >= GXFP_RESCUE_MIN_ZNCC_MILLI &&
		    agree >= GXFP_RESCUE_MIN_AGREE_PERMILLE) {
			g_message("GXFP51A0 pixel rescue: base=%d overlap=%d zncc=%d agree=%d",
				  best, overlap, zncc, agree);
			return TRUE;
		}
	}
	return FALSE;
}

static gboolean rotation_rescue_views(GPtrArray *views, const GxSiftFeatures *rot,
				      double angle, int base)
{
	if (!views || !rot)
		return FALSE;
	for (guint i = 0; i < views->len; i++) {
		GxSiftFeatures *v = g_ptr_array_index(views, i);
		int score = gx_sift_match(rot, v);
		int inliers = 0, overlap = 0, zncc = 0, agree = 0;
		if (score >= GXFP_MATCH_THRESHOLD &&
		    gx_sift_pixel_overlap_metrics(rot, v, &inliers, &overlap, &zncc, &agree) &&
		    overlap >= GXFP_ROT_MIN_OVERLAP &&
		    zncc >= GXFP_ROT_MIN_ZNCC_MILLI &&
		    agree >= GXFP_ROT_MIN_AGREE_PERMILLE) {
			g_message("GXFP51A0 rotation rescue: angle=%.0f base=%d rot=%d overlap=%d zncc=%d agree=%d",
				  angle, base, score, overlap, zncc, agree);
			return TRUE;
		}
	}
	return FALSE;
}

static int score_probe_against_print(FpPrint *tmpl, const GxSiftFeatures *probe,
				     guint *out_views, int *out_base)
{
	g_autoptr(GPtrArray) views = views_from_print(tmpl);
	int best = score_probe_against_views_unrotated(views, probe);

	if (out_views)
		*out_views = views ? views->len : 0;
	if (out_base)
		*out_base = best;

	if (best >= GXFP_MATCH_THRESHOLD)
		return best;

	if (pixel_rescue_views(views, probe, best))
		return GXFP_MATCH_THRESHOLD;

	static const double angles[] = { -6.0, 6.0, -12.0, 12.0, -18.0, 18.0 };
	for (guint a = 0; a < G_N_ELEMENTS(angles); a++) {
		g_autoptr(GxSiftFeatures) rot = gx_sift_rotate_extract(probe, angles[a]);
		if (!rot || gx_sift_keypoints(rot) < GXFP_MIN_KEYPOINTS)
			continue;
		if (rotation_rescue_views(views, rot, angles[a], best))
			return GXFP_MATCH_THRESHOLD;
	}

	return best;
}

/* ---- Async capture step ---- */

static void capture_step_thread(GTask *task, gpointer src, gpointer task_data,
				GCancellable *cancellable)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(src);
	(void)task_data;
	GError *error = NULL;

	g_mutex_lock(&self->hw_lock);

	if (g_cancellable_is_cancelled(cancellable)) {
		g_mutex_unlock(&self->hw_lock);
		g_task_return_new_error(task, G_IO_ERROR, G_IO_ERROR_CANCELLED, "Cancelled");
		return;
	}

	if (!session_ensure_ready(self, &error)) {
		/* One clean retry in case MCU was still settling right after S3 resume */
		if (!g_cancellable_is_cancelled(cancellable)) {
			fp_warn("GXFP51A0: session prepare failed (%s); retrying once after reset",
				error ? error->message : "unknown");
			g_clear_error(&error);
			session_teardown(self);
			g_usleep(100000);
			if (!session_ensure_ready(self, &error)) {
				g_mutex_unlock(&self->hw_lock);
				g_task_return_error(task, error);
				return;
			}
		} else {
			g_clear_error(&error);
			g_mutex_unlock(&self->hw_lock);
			g_task_return_new_error(task, G_IO_ERROR, G_IO_ERROR_CANCELLED, "Cancelled");
			return;
		}
	}

	/* Drain deferred post-capture cleanup from previous verify/identify before polling FDT */
	if (self->cleanup_pending && self->tls_up) {
		self->cleanup_pending = FALSE;
		if (!gxfp_run_cleanup_recipe(&self->tr, consume_cleanup_record, self)) {
			fp_warn("GXFP51A0: deferred cleanup failed; re-initializing session");
			session_teardown(self);
			if (!session_ensure_ready(self, &error)) {
				g_mutex_unlock(&self->hw_lock);
				g_task_return_error(task, error);
				return;
			}
		}
	}

	/* Wait for finger lift if previous press is still on sensor */
	while (self->needs_release) {
		if (g_cancellable_is_cancelled(cancellable)) {
			g_mutex_unlock(&self->hw_lock);
			g_task_return_new_error(task, G_IO_ERROR, G_IO_ERROR_CANCELLED, "Cancelled");
			return;
		}
		uint8_t tf = 0;
		int zones[GXFP_FDT_ZONE_COUNT] = { 0 };
		if (gxfp_cmd_fdt_probe(&self->tr, &tf, zones) && !fdt_is_finger(self, tf, zones)) {
			self->needs_release = FALSE;
			break;
		}
		g_usleep(GXFP_FDT_POLL_US);
	}

	/* If background was captured while a finger was down, refresh it cleanly now */
	if (self->bg_dirty) {
		uint8_t tf = 0;
		int zones[GXFP_FDT_ZONE_COUNT] = { 0 };
		if (gxfp_cmd_fdt_probe(&self->tr, &tf, zones) &&
		    __builtin_popcount(tf & 0x3FU) == 0 && fdt_mean(zones) >= 325) {
			if (capture_raw_frame(self, self->bg_frame, TRUE, TRUE)) {
				memcpy(self->clean_bg, self->bg_frame, sizeof(self->clean_bg));
				memcpy(self->fdt_base, zones, sizeof(self->fdt_base));
				self->have_clean_bg = TRUE;
				self->have_fdt = TRUE;
				self->bg_dirty = FALSE;
				int m = fdt_mean(zones);
				self->fdt_abs = (m > GXFP_FDT_ABS_MARGIN + 50)
					      ? (m - GXFP_FDT_ABS_MARGIN)
					      : GXFP_FDT_ABS_DEFAULT;
				g_message("GXFP51A0: refreshed clean background after lift (FDT base=%d floor=%d)",
					  m, self->fdt_abs);
			}
		}
	}

	/* Wait for finger touch */
	for (;;) {
		if (g_cancellable_is_cancelled(cancellable)) {
			g_mutex_unlock(&self->hw_lock);
			g_task_return_new_error(task, G_IO_ERROR, G_IO_ERROR_CANCELLED, "Cancelled");
			return;
		}
		if (gxfp_transport_check_suspended(&self->tr)) {
			if (!session_ensure_ready(self, &error)) {
				g_mutex_unlock(&self->hw_lock);
				g_task_return_error(task, error);
				return;
			}
		}
		uint8_t tf = 0;
		int zones[GXFP_FDT_ZONE_COUNT] = { 0 };
		if (gxfp_cmd_fdt_probe(&self->tr, &tf, zones) && fdt_is_finger(self, tf, zones))
			break;
		g_usleep(GXFP_FDT_POLL_US);
	}

	gint64 t_touch_us = g_get_monotonic_time();

	/* Let the fingertip settle onto the sensor glass for crisp full contact */
	g_usleep(GXFP_TOUCH_SETTLE_US);

	/* Defer cleanup on verify/identify so match decision returns immediately */
	gboolean immediate_cleanup = (fpi_device_get_current_action(FP_DEVICE(self)) == FPI_DEVICE_ACTION_ENROLL);

	/* Capture & decode (retry once on same press if initial landing was weak) */
	GxSiftFeatures *feat = NULL;
	double best_std = 0.0;
	for (int attempt = 0; attempt < 2; attempt++) {
		guint16 raw[GXFP_IMG_PIXELS];
		double pre[GXFP_IMG_PIXELS];

		if (attempt > 0 && self->cleanup_pending) {
			self->cleanup_pending = FALSE;
			if (!gxfp_run_cleanup_recipe(&self->tr, consume_cleanup_record, self)) {
				session_teardown(self);
				break;
			}
		}

		if (!capture_raw_frame(self, raw, FALSE, immediate_cleanup)) {
			session_teardown(self);
			g_mutex_unlock(&self->hw_lock);
			g_clear_pointer(&feat, gx_sift_free);
			g_task_return_new_error(task, G_IO_ERROR, G_IO_ERROR_FAILED,
						"Finger image capture failed");
			return;
		}

		gxfp_image_preprocess(raw, self->bg_frame, pre);

		/* Contrast gate on preprocessed image (no-finger ~5, finger ~150-250) */
		double mean = 0.0, var = 0.0;
		for (size_t i = 0; i < GXFP_IMG_PIXELS; i++)
			mean += pre[i];
		mean /= (double)GXFP_IMG_PIXELS;
		for (size_t i = 0; i < GXFP_IMG_PIXELS; i++) {
			double d = pre[i] - mean;
			var += d * d;
		}
		double std = sqrt(var / (double)GXFP_IMG_PIXELS);

		if (std >= GXFP_MIN_CONTRAST_STD) {
			GxSiftFeatures *cand = gx_sift_extract(pre, GXFP_IMG_WIDTH, GXFP_IMG_HEIGHT);
			if (cand && (!feat || gx_sift_keypoints(cand) > gx_sift_keypoints(feat))) {
				g_clear_pointer(&feat, gx_sift_free);
				feat = cand;
				best_std = std;
			} else {
				g_clear_pointer(&cand, gx_sift_free);
			}
		} else if (std > best_std) {
			best_std = std;
		}

		if (feat && gx_sift_keypoints(feat) >= GXFP_MIN_KEYPOINTS)
			break;

		/* If weak landing and finger is still down, wait briefly and grab 1 settled frame */
		uint8_t tf = 0;
		int zones[GXFP_FDT_ZONE_COUNT] = { 0 };
		if (attempt == 0 && !g_cancellable_is_cancelled(cancellable)) {
			if (self->cleanup_pending) {
				self->cleanup_pending = FALSE;
				if (!gxfp_run_cleanup_recipe(&self->tr, consume_cleanup_record, self)) {
					session_teardown(self);
					break;
				}
			}
			if (gxfp_cmd_fdt_probe(&self->tr, &tf, zones) && fdt_is_finger(self, tf, zones)) {
				g_usleep(30000);
				continue;
			}
		}
		break;
	}

	self->last_capture_ms = (g_get_monotonic_time() - t_touch_us) / 1000;
	self->needs_release = TRUE;
	g_mutex_unlock(&self->hw_lock);

	if (!feat || gx_sift_keypoints(feat) < GXFP_MIN_KEYPOINTS) {
		guint kps = feat ? gx_sift_keypoints(feat) : 0;
		g_message("GXFP51A0: weak capture rejected (std=%.1f kps=%u) -> requesting retry",
			  best_std, kps);
		g_clear_pointer(&feat, gx_sift_free);
		g_task_return_error(task, fpi_device_retry_new(FP_DEVICE_RETRY_CENTER_FINGER));
		return;
	}

	g_task_return_pointer(task, feat, (GDestroyNotify)gx_sift_free);
}

static void start_capture_step(FpDevice *dev, GAsyncReadyCallback cb)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	g_clear_object(&self->active_cancel);
	self->active_cancel = g_cancellable_new();
	self->worker_running = TRUE;
	self->paused_cb = cb;

	fpi_device_report_finger_status_changes(dev, FP_FINGER_STATUS_NEEDED, FP_FINGER_STATUS_NONE);

	GTask *task = g_task_new(dev, self->active_cancel, cb, NULL);
	g_task_run_in_thread(task, capture_step_thread);
	g_object_unref(task);
}

/*
 * Returns TRUE if the worker stopped because the system is entering suspend
 * (the active action must stay paused and will be restarted in gxfp_dev_resume).
 */
static gboolean handle_suspend_pause(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);

	self->worker_running = FALSE;
	if (!self->suspended)
		return FALSE;

	g_mutex_lock(&self->hw_lock);
	session_teardown(self);
	g_mutex_unlock(&self->hw_lock);

	if (self->suspend_pending) {
		self->suspend_pending = FALSE;
		fp_info("GXFP51A0: paused active action for S3 suspend");
		fpi_device_suspend_complete(dev, NULL);
	}
	return TRUE;
}

/* ---- FpDevice callbacks ---- */

static void gxfp_dev_probe(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	const gchar *env_path = fpi_device_get_virtual_env(dev);
	const gchar *path = (env_path && *env_path) ? env_path : GXFP51A0_DEV_PATH;

	if (access(path, R_OK | W_OK) != 0) {
		fpi_device_probe_complete(dev, NULL, NULL,
					  fpi_device_error_new_msg(FP_DEVICE_ERROR_GENERAL,
								   "Cannot access %s: %s",
								   path, g_strerror(errno)));
		return;
	}

	g_free(self->dev_path);
	self->dev_path = g_strdup(path);
	fpi_device_probe_complete(dev, "gxfp51a0", "Goodix GXFP51A0 SPI Fingerprint Sensor", NULL);
}

static void open_thread(GTask *task, gpointer src, gpointer data, GCancellable *c)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(src);
	(void)data; (void)c;
	GError *error = NULL;

	g_mutex_lock(&self->hw_lock);
	if (self->tr.fd < 0) {
		int r = gxfp_transport_open(&self->tr, self->dev_path, 1000000U);
		if (r < 0) {
			g_mutex_unlock(&self->hw_lock);
			g_task_return_new_error(task, G_IO_ERROR, G_IO_ERROR_FAILED,
						"open(%s) failed: %s", self->dev_path, g_strerror(-r));
			return;
		}
	}

	if (!session_ensure_ready(self, &error)) {
		g_mutex_unlock(&self->hw_lock);
		g_task_return_error(task, error);
		return;
	}
	g_mutex_unlock(&self->hw_lock);

	g_task_return_boolean(task, TRUE);
}

static void open_done(GObject *src, GAsyncResult *res, gpointer user_data)
{
	FpDevice *dev = FP_DEVICE(src);
	(void)user_data;
	GError *error = NULL;
	g_task_propagate_boolean(G_TASK(res), &error);
	fpi_device_open_complete(dev, error);
}

static void gxfp_dev_open(FpDevice *dev)
{
	GTask *task = g_task_new(dev, NULL, open_done, NULL);
	g_task_run_in_thread(task, open_thread);
	g_object_unref(task);
}

static void gxfp_dev_close(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	g_clear_object(&self->active_cancel);
	self->paused_cb = NULL;
	/* Keep TLS + background session warm across close/open for fast unlocks;
	 * gxfp_dev_suspend(), gxfp_finalize(), and S3 suspend_count handle teardown. */
	fpi_device_close_complete(dev, NULL);
}

static void gxfp_dev_cancel(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	if (self->active_cancel)
		g_cancellable_cancel(self->active_cancel);
}

static void gxfp_dev_suspend(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);

	self->suspended = TRUE;
	if (self->worker_running) {
		/* Pause active worker cleanly before acknowledging suspend */
		self->suspend_pending = TRUE;
		if (self->active_cancel)
			g_cancellable_cancel(self->active_cancel);
		return;
	}

	g_mutex_lock(&self->hw_lock);
	session_teardown(self);
	g_mutex_unlock(&self->hw_lock);
	fpi_device_suspend_complete(dev, NULL);
}

static void gxfp_dev_resume(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	GAsyncReadyCallback cb = self->paused_cb;

	self->suspended = FALSE;
	self->suspend_pending = FALSE;
	self->needs_release = FALSE;
	fpi_device_resume_complete(dev, NULL);

	if (cb && !self->worker_running &&
	    fpi_device_get_current_action(dev) != FPI_DEVICE_ACTION_NONE) {
		if (fpi_device_action_is_cancelled(dev)) {
			self->paused_cb = NULL;
			fpi_device_action_error(dev,
						g_error_new_literal(G_IO_ERROR,
								    G_IO_ERROR_CANCELLED,
								    "Cancelled"));
		} else {
			fp_info("GXFP51A0: resuming paused action after S3 resume");
			start_capture_step(dev, cb);
		}
	}
}

/* ---- Enroll ---- */

static void enroll_step_done(GObject *src, GAsyncResult *res, gpointer user_data)
{
	FpDevice *dev = FP_DEVICE(src);
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	(void)user_data;
	GError *error = NULL;

	fpi_device_report_finger_status_changes(dev, FP_FINGER_STATUS_NONE, FP_FINGER_STATUS_NEEDED);

	GxSiftFeatures *feat = g_task_propagate_pointer(G_TASK(res), &error);
	if (handle_suspend_pause(dev)) {
		g_clear_pointer(&feat, gx_sift_free);
		g_clear_error(&error);
		return;
	}
	if (!feat) {
		if (error && error->domain == FP_DEVICE_RETRY) {
			fpi_device_enroll_progress(dev, self->enroll_stage, NULL, error);
			start_capture_step(dev, enroll_step_done);
			return;
		}
		self->paused_cb = NULL;
		g_clear_pointer(&self->enroll_views, g_ptr_array_unref);
		if (g_error_matches(error, G_IO_ERROR, G_IO_ERROR_CANCELLED)) {
			fpi_device_enroll_complete(dev, NULL, error);
		} else {
			fp_warn("GXFP51A0 enroll capture error: %s", error ? error->message : "unknown");
			fpi_device_enroll_complete(dev, NULL, error);
		}
		return;
	}

	guint kps = gx_sift_keypoints(feat);
	fp_info("GXFP51A0 enroll stage %d/%d: keypoints=%u",
		self->enroll_stage + 1, GXFP_ENROLL_STAGES, kps);

	if (kps < GXFP_MIN_KEYPOINTS) {
		gx_sift_free(feat);
		fpi_device_enroll_progress(dev, self->enroll_stage, NULL,
					   fpi_device_retry_new(FP_DEVICE_RETRY_CENTER_FINGER));
		start_capture_step(dev, enroll_step_done);
		return;
	}

	g_ptr_array_add(self->enroll_views, feat);
	self->enroll_stage++;
	fpi_device_enroll_progress(dev, self->enroll_stage, NULL, NULL);

	if (self->enroll_stage >= GXFP_ENROLL_STAGES) {
		FpPrint *print = NULL;
		fpi_device_get_enroll_data(dev, &print);
		fpi_print_set_type(print, FPI_PRINT_RAW);
		fpi_print_set_device_stored(print, FALSE);
		g_object_set(print, "fpi-data", views_to_variant(self->enroll_views), NULL);
		g_clear_pointer(&self->enroll_views, g_ptr_array_unref);
		self->paused_cb = NULL;
		fpi_device_enroll_complete(dev, g_object_ref(print), NULL);
	} else {
		start_capture_step(dev, enroll_step_done);
	}
}

static void gxfp_dev_enroll(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	g_clear_pointer(&self->enroll_views, g_ptr_array_unref);
	self->enroll_views = g_ptr_array_new_with_free_func((GDestroyNotify)gx_sift_free);
	self->enroll_stage = 0;
	self->needs_release = FALSE;
	start_capture_step(dev, enroll_step_done);
}

/* ---- Verify ---- */

static void verify_step_done(GObject *src, GAsyncResult *res, gpointer user_data)
{
	FpDevice *dev = FP_DEVICE(src);
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	(void)user_data;
	GError *error = NULL;

	fpi_device_report_finger_status_changes(dev, FP_FINGER_STATUS_NONE, FP_FINGER_STATUS_NEEDED);

	g_autoptr(GxSiftFeatures) feat = g_task_propagate_pointer(G_TASK(res), &error);
	if (handle_suspend_pause(dev)) {
		g_clear_error(&error);
		return;
	}
	self->paused_cb = NULL;
	if (!feat) {
		if (error && error->domain == FP_DEVICE_RETRY) {
			fpi_device_verify_report(dev, FPI_MATCH_ERROR, NULL, error);
			fpi_device_verify_complete(dev, NULL);
			return;
		}
		fpi_device_verify_complete(dev, error);
		return;
	}

	FpPrint *tmpl = NULL;
	guint nviews = 0;
	int base_score = 0;
	fpi_device_get_verify_data(dev, &tmpl);
	gint64 t0 = g_get_monotonic_time();
	int score = score_probe_against_print(tmpl, feat, &nviews, &base_score);
	gint64 match_ms = (g_get_monotonic_time() - t0) / 1000;
	g_message("GXFP51A0 verify: score=%d (base=%d, kps=%u, views=%u, cap=%ldms, match=%ldms) -> %s",
		  score, base_score, gx_sift_keypoints(feat), nviews,
		  (long)self->last_capture_ms, (long)match_ms,
		  score >= GXFP_MATCH_THRESHOLD ? "MATCH" : "NO-MATCH");

	fpi_device_verify_report(dev,
				 score >= GXFP_MATCH_THRESHOLD ? FPI_MATCH_SUCCESS : FPI_MATCH_FAIL,
				 NULL, NULL);
	fpi_device_verify_complete(dev, NULL);
}

static void gxfp_dev_verify(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	self->needs_release = FALSE;
	start_capture_step(dev, verify_step_done);
}

/* ---- Identify ---- */

static void identify_step_done(GObject *src, GAsyncResult *res, gpointer user_data)
{
	FpDevice *dev = FP_DEVICE(src);
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	(void)user_data;
	GError *error = NULL;

	fpi_device_report_finger_status_changes(dev, FP_FINGER_STATUS_NONE, FP_FINGER_STATUS_NEEDED);

	g_autoptr(GxSiftFeatures) feat = g_task_propagate_pointer(G_TASK(res), &error);
	if (handle_suspend_pause(dev)) {
		g_clear_error(&error);
		return;
	}
	self->paused_cb = NULL;
	if (!feat) {
		if (error && error->domain == FP_DEVICE_RETRY) {
			fpi_device_identify_report(dev, NULL, NULL, error);
			fpi_device_identify_complete(dev, NULL);
			return;
		}
		fpi_device_identify_complete(dev, error);
		return;
	}

	GPtrArray *gallery = NULL;
	fpi_device_get_identify_data(dev, &gallery);
	gint64 t0 = g_get_monotonic_time();

	guint nprints = gallery ? gallery->len : 0;
	g_autoptr(GPtrArray) all_views = g_ptr_array_new_with_free_func((GDestroyNotify)g_ptr_array_unref);
	g_autofree int *base_scores = nprints ? g_new0(int, nprints) : NULL;

	FpPrint *best_print = NULL;
	int best_score = 0, best_base = 0;
	guint best_views = 0;

	/* Pass 1: fast unrotated check across all enrolled slots */
	for (guint i = 0; i < nprints; i++) {
		FpPrint *cand = g_ptr_array_index(gallery, i);
		GPtrArray *v = views_from_print(cand);
		g_ptr_array_add(all_views, v);
		int bs = score_probe_against_views_unrotated(v, feat);
		base_scores[i] = bs;
		if (bs > best_score) {
			best_score = bs;
			best_base = bs;
			best_views = v->len;
			best_print = cand;
		}
	}

	/* Pass 2: cheap unrotated pixel-overlap rescue if no direct hit */
	if (best_score < GXFP_MATCH_THRESHOLD) {
		for (guint i = 0; i < nprints; i++) {
			GPtrArray *v = g_ptr_array_index(all_views, i);
			if (pixel_rescue_views(v, feat, base_scores[i])) {
				best_score = GXFP_MATCH_THRESHOLD;
				best_base = base_scores[i];
				best_views = v->len;
				best_print = g_ptr_array_index(gallery, i);
				break;
			}
		}
	}

	/* Pass 3: rotation rescue (compute each rotated probe ONCE across all slots) */
	if (best_score < GXFP_MATCH_THRESHOLD && nprints > 0) {
		static const double angles[] = { -6.0, 6.0, -12.0, 12.0, -18.0, 18.0 };
		for (guint a = 0; a < G_N_ELEMENTS(angles) && best_score < GXFP_MATCH_THRESHOLD; a++) {
			g_autoptr(GxSiftFeatures) rot = gx_sift_rotate_extract(feat, angles[a]);
			if (!rot || gx_sift_keypoints(rot) < GXFP_MIN_KEYPOINTS)
				continue;
			for (guint i = 0; i < nprints; i++) {
				GPtrArray *v = g_ptr_array_index(all_views, i);
				if (rotation_rescue_views(v, rot, angles[a], base_scores[i])) {
					best_score = GXFP_MATCH_THRESHOLD;
					best_base = base_scores[i];
					best_views = v->len;
					best_print = g_ptr_array_index(gallery, i);
					break;
				}
			}
		}
	}

	gint64 match_ms = (g_get_monotonic_time() - t0) / 1000;
	g_message("GXFP51A0 identify: best=%d (base=%d, kps=%u, views=%u, cap=%ldms, match=%ldms) -> %s",
		  best_score, best_base, gx_sift_keypoints(feat), best_views,
		  (long)self->last_capture_ms, (long)match_ms,
		  best_score >= GXFP_MATCH_THRESHOLD ? "MATCH" : "NO-MATCH");
	fpi_device_identify_report(dev,
				   best_score >= GXFP_MATCH_THRESHOLD ? best_print : NULL,
				   NULL, NULL);
	fpi_device_identify_complete(dev, NULL);
}

static void gxfp_dev_identify(FpDevice *dev)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(dev);
	self->needs_release = FALSE;
	start_capture_step(dev, identify_step_done);
}

/* ---- GObject boilerplate & TOD entry point ---- */

static void gxfp_finalize(GObject *obj)
{
	FpiDeviceGxfp51a0 *self = FPI_DEVICE_GXFP51A0(obj);
	g_clear_object(&self->active_cancel);
	g_clear_pointer(&self->enroll_views, g_ptr_array_unref);
	session_teardown(self);
	gxfp_transport_close(&self->tr);
	OPENSSL_cleanse(self->pmk, sizeof(self->pmk));
	g_clear_pointer(&self->dev_path, g_free);
	g_mutex_clear(&self->hw_lock);
	G_OBJECT_CLASS(fpi_device_gxfp51a0_parent_class)->finalize(obj);
}

static void fpi_device_gxfp51a0_init(FpiDeviceGxfp51a0 *self)
{
	g_mutex_init(&self->hw_lock);
	self->tr.fd = -1;
	self->fdt_abs = GXFP_FDT_ABS_DEFAULT;
}

static void fpi_device_gxfp51a0_class_init(FpiDeviceGxfp51a0Class *klass)
{
	GObjectClass *obj_class = G_OBJECT_CLASS(klass);
	FpDeviceClass *dev_class = FP_DEVICE_CLASS(klass);

	obj_class->finalize = gxfp_finalize;

	dev_class->id = "gxfp51a0";
	dev_class->full_name = "Goodix GXFP51A0 SPI Fingerprint Sensor";
	dev_class->type = FP_DEVICE_TYPE_VIRTUAL;
	dev_class->id_table = gxfp51a0_id_table;
	dev_class->nr_enroll_stages = GXFP_ENROLL_STAGES;
	dev_class->scan_type = FP_SCAN_TYPE_PRESS;
	dev_class->temp_hot_seconds = -1;

	dev_class->probe = gxfp_dev_probe;
	dev_class->open = gxfp_dev_open;
	dev_class->close = gxfp_dev_close;
	dev_class->enroll = gxfp_dev_enroll;
	dev_class->verify = gxfp_dev_verify;
	dev_class->identify = gxfp_dev_identify;
	dev_class->cancel = gxfp_dev_cancel;
	dev_class->suspend = gxfp_dev_suspend;
	dev_class->resume = gxfp_dev_resume;

	fpi_device_class_auto_initialize_features(dev_class);
}

G_MODULE_EXPORT GType
fpi_tod_shared_driver_get_type(void)
{
	return fpi_device_gxfp51a0_get_type();
}
