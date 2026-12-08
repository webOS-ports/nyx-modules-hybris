// Copyright (c) 2026 Herman van Hazendonk <github.com@herrie.org>
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// SPDX-License-Identifier: Apache-2.0

/*
 * Field order and types follow the frozen API dumps in AOSP
 * hardware/interfaces/gnss/aidl/aidl_api/android.hardware.gnss/{2,3,4}. Every
 * type used here is identical in all three versions.
 *
 * A stable AIDL parcelable is a non-null marker, a size that counts itself,
 * then the fields. Nested parcelables and the elements of parcelable arrays
 * carry their own marker and size. libgbinder's start/finish_parcelable
 * helpers read and write exactly that, and a reader started on a parcelable
 * stops at its end, so fields a newer HAL appends are skipped rather than
 * misread.
 */

#include "gnss_aidl_parcel.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static bool gnss_aidl_start(GBinderReader *reader, GBinderReader *parcelable)
{
	gboolean non_null = FALSE;

	if (!gbinder_reader_start_parcelable(reader, parcelable, &non_null))
		return false;

	if (!non_null) {
		gbinder_reader_finish_parcelable(parcelable);
		return false;
	}

	return true;
}

bool gnss_aidl_read_location(GBinderReader *reader, gnss_binder_location *out)
{
	GBinderReader p;
	gint32 flags = 0;
	gdouble altitude = 0, speed = 0, bearing = 0;
	gdouble horizontal_accuracy = 0, vertical_accuracy = 0;
	gdouble speed_accuracy = 0, bearing_accuracy = 0;
	gint64 timestamp = 0;
	bool ok;

	memset(out, 0, sizeof(*out));

	if (!gnss_aidl_start(reader, &p))
		return false;

	/*
	 * speedAccuracyMetersPerSecond and bearingAccuracyDegrees have nowhere to
	 * go in nyx, but they come before timestampMillis, so they are read
	 * anyway. elapsedRealtime, the last field, is left to finish_parcelable.
	 */
	ok = gbinder_reader_read_int32(&p, &flags) &&
	     gbinder_reader_read_double(&p, &out->latitude) &&
	     gbinder_reader_read_double(&p, &out->longitude) &&
	     gbinder_reader_read_double(&p, &altitude) &&
	     gbinder_reader_read_double(&p, &speed) &&
	     gbinder_reader_read_double(&p, &bearing) &&
	     gbinder_reader_read_double(&p, &horizontal_accuracy) &&
	     gbinder_reader_read_double(&p, &vertical_accuracy) &&
	     gbinder_reader_read_double(&p, &speed_accuracy) &&
	     gbinder_reader_read_double(&p, &bearing_accuracy) &&
	     gbinder_reader_read_int64(&p, &timestamp);

	gbinder_reader_finish_parcelable(&p);

	if (!ok) {
		memset(out, 0, sizeof(*out));
		return false;
	}

	/* The HAS_* bits are the same as in GnssLocation@1.0, and all fit in 16. */
	out->flags = (uint16_t) (flags & 0xffff);
	out->altitude = altitude;
	out->speed = (float) speed;
	out->bearing = (float) bearing;
	out->horizontal_accuracy = (float) horizontal_accuracy;
	out->vertical_accuracy = (float) vertical_accuracy;
	out->timestamp = timestamp;

	return true;
}

static bool gnss_aidl_read_sv_info(GBinderReader *reader, gnss_binder_sv_info *out)
{
	GBinderReader p;
	gint32 svid = 0, constellation = 0, sv_flag = 0;
	gfloat baseband_c_n0 = 0;
	gint64 carrier_frequency = 0;
	bool ok;

	if (!gnss_aidl_start(reader, &p))
		return false;

	ok = gbinder_reader_read_int32(&p, &svid) &&
	     gbinder_reader_read_int32(&p, &constellation) &&
	     gbinder_reader_read_float(&p, &out->c_n0_dbhz) &&
	     gbinder_reader_read_float(&p, &baseband_c_n0) &&
	     gbinder_reader_read_float(&p, &out->elevation) &&
	     gbinder_reader_read_float(&p, &out->azimuth) &&
	     gbinder_reader_read_int64(&p, &carrier_frequency) &&
	     gbinder_reader_read_int32(&p, &sv_flag);

	gbinder_reader_finish_parcelable(&p);

	if (!ok)
		return false;

	/*
	 * Android numbers the satellites of every constellation below 256, and
	 * the GnssConstellationType and GnssSvFlags values are those of @2.0, so
	 * the narrower nyx fields hold them.
	 */
	out->svid = (int16_t) svid;
	out->constellation = (uint8_t) constellation;
	out->flags = (uint8_t) sv_flag;

	return true;
}

bool gnss_aidl_read_sv_list(GBinderReader *reader, gnss_binder_sv_status *out)
{
	gint32 count = 0;
	guint32 i;

	memset(out, 0, sizeof(*out));

	if (!gbinder_reader_read_int32(reader, &count))
		return false;

	/* -1 is a null array. A non-nullable one should never be null, but it
	 * means no satellites either way. */
	if (count <= 0)
		return true;

	for (i = 0; i < (guint32) count && i < GNSS_BINDER_MAX_SVS; i++) {
		if (!gnss_aidl_read_sv_info(reader, &out->sv_list[i])) {
			memset(out, 0, sizeof(*out));
			return false;
		}
	}

	out->num_svs = i;
	return true;
}

/* A String the caller must g_free(); a null string reads back as "". */
static bool gnss_aidl_read_string(GBinderReader *reader, char **out)
{
	char *str = NULL;

	if (!gbinder_reader_read_nullable_string16(reader, &str))
		return false;

	*out = str ? str : g_strdup("");
	return true;
}

void gnss_aidl_nfw_notification_clear(gnss_binder_nfw_notification *notification)
{
	g_free((char *) notification->proxy_app_package_name);
	g_free((char *) notification->other_protocol_stack_name);
	g_free((char *) notification->requestor_id);
	memset(notification, 0, sizeof(*notification));
}

bool gnss_aidl_read_nfw_notification(GBinderReader *reader,
                                     gnss_binder_nfw_notification *out)
{
	GBinderReader p;
	char *proxy_app = NULL, *other_stack = NULL, *requestor_id = NULL;
	gint32 protocol_stack = 0, requestor = 0, response_type = 0;
	gboolean in_emergency = FALSE, cached = FALSE;
	bool ok;

	memset(out, 0, sizeof(*out));

	if (!gnss_aidl_start(reader, &p))
		return false;

	ok = gnss_aidl_read_string(&p, &proxy_app) &&
	     gbinder_reader_read_int32(&p, &protocol_stack) &&
	     gnss_aidl_read_string(&p, &other_stack) &&
	     gbinder_reader_read_int32(&p, &requestor) &&
	     gnss_aidl_read_string(&p, &requestor_id) &&
	     gbinder_reader_read_int32(&p, &response_type) &&
	     gbinder_reader_read_bool(&p, &in_emergency) &&
	     gbinder_reader_read_bool(&p, &cached);

	gbinder_reader_finish_parcelable(&p);

	out->proxy_app_package_name = proxy_app;
	out->other_protocol_stack_name = other_stack;
	out->requestor_id = requestor_id;

	if (!ok) {
		gnss_aidl_nfw_notification_clear(out);
		return false;
	}

	/* The enum values are those of @1.0's NfwNotification, all below 256. */
	out->protocol_stack = (uint8_t) protocol_stack;
	out->requestor = (uint8_t) requestor;
	out->response_type = (uint8_t) response_type;
	out->in_emergency_mode = in_emergency;
	out->is_cached_location = cached;

	return true;
}

typedef struct {
	gboolean valid;
	gdouble latitude;
	gdouble longitude;
	gfloat altitude;
	gdouble horizontal_accuracy;
	gdouble vertical_accuracy;
	gfloat age;
} gnss_aidl_position_debug;

static bool gnss_aidl_read_position_debug(GBinderReader *reader,
                                          gnss_aidl_position_debug *out)
{
	GBinderReader p;
	gfloat speed = 0, bearing = 0;
	gdouble speed_accuracy = 0, bearing_accuracy = 0;
	bool ok;

	if (!gnss_aidl_start(reader, &p))
		return false;

	ok = gbinder_reader_read_bool(&p, &out->valid) &&
	     gbinder_reader_read_double(&p, &out->latitude) &&
	     gbinder_reader_read_double(&p, &out->longitude) &&
	     gbinder_reader_read_float(&p, &out->altitude) &&
	     gbinder_reader_read_float(&p, &speed) &&
	     gbinder_reader_read_float(&p, &bearing) &&
	     gbinder_reader_read_double(&p, &out->horizontal_accuracy) &&
	     gbinder_reader_read_double(&p, &out->vertical_accuracy) &&
	     gbinder_reader_read_double(&p, &speed_accuracy) &&
	     gbinder_reader_read_double(&p, &bearing_accuracy) &&
	     gbinder_reader_read_float(&p, &out->age);

	gbinder_reader_finish_parcelable(&p);
	return ok;
}

typedef struct {
	gint64 estimate_ms;
	gfloat uncertainty_ns;
	gfloat frequency_uncertainty_ns_per_sec;
} gnss_aidl_time_debug;

static bool gnss_aidl_read_time_debug(GBinderReader *reader,
                                      gnss_aidl_time_debug *out)
{
	GBinderReader p;
	bool ok;

	if (!gnss_aidl_start(reader, &p))
		return false;

	ok = gbinder_reader_read_int64(&p, &out->estimate_ms) &&
	     gbinder_reader_read_float(&p, &out->uncertainty_ns) &&
	     gbinder_reader_read_float(&p, &out->frequency_uncertainty_ns_per_sec);

	gbinder_reader_finish_parcelable(&p);
	return ok;
}

typedef struct {
	gint32 svid;
	gint32 constellation;
	gint32 ephemeris_type;
	gint32 ephemeris_source;
	gint32 ephemeris_health;
	gfloat ephemeris_age;
} gnss_aidl_satellite_debug;

static bool gnss_aidl_read_satellite_debug(GBinderReader *reader,
                                           gnss_aidl_satellite_debug *out)
{
	GBinderReader p;
	bool ok;

	if (!gnss_aidl_start(reader, &p))
		return false;

	/* serverPredictionIsAvailable and its age follow; nothing prints them. */
	ok = gbinder_reader_read_int32(&p, &out->svid) &&
	     gbinder_reader_read_int32(&p, &out->constellation) &&
	     gbinder_reader_read_int32(&p, &out->ephemeris_type) &&
	     gbinder_reader_read_int32(&p, &out->ephemeris_source) &&
	     gbinder_reader_read_int32(&p, &out->ephemeris_health) &&
	     gbinder_reader_read_float(&p, &out->ephemeris_age);

	gbinder_reader_finish_parcelable(&p);
	return ok;
}

/* snprintf that never moves *used past the end of the buffer. */
static void gnss_aidl_append(char *dest, size_t dest_len, size_t *used,
                             const char *format, ...) G_GNUC_PRINTF(4, 5);

static void gnss_aidl_append(char *dest, size_t dest_len, size_t *used,
                             const char *format, ...)
{
	va_list args;
	int n;

	if (*used >= dest_len)
		return;

	va_start(args, format);
	n = vsnprintf(dest + *used, dest_len - *used, format, args);
	va_end(args);

	if (n < 0)
		return;

	*used = ((size_t) n >= dest_len - *used) ? dest_len : *used + (size_t) n;
}

bool gnss_aidl_format_debug_data(GBinderReader *reader, char *dest,
                                 size_t dest_len)
{
	GBinderReader p;
	gnss_aidl_position_debug pos;
	gnss_aidl_time_debug time;
	gint32 count = 0;
	size_t used = 0;
	gint32 i;

	if (!dest || dest_len == 0)
		return false;

	dest[0] = '\0';
	memset(&pos, 0, sizeof(pos));
	memset(&time, 0, sizeof(time));

	if (!gnss_aidl_start(reader, &p))
		return false;

	if (!gnss_aidl_read_position_debug(&p, &pos) ||
	    !gnss_aidl_read_time_debug(&p, &time)) {
		gbinder_reader_finish_parcelable(&p);
		return false;
	}

	gnss_aidl_append(dest, dest_len, &used,
	                 "position: %s lat=%.6f lon=%.6f alt=%.1fm "
	                 "hacc=%.1fm vacc=%.1fm age=%.1fs\n"
	                 "time: estimate=%lld uncertainty=%.0fns drift=%.3fns/s\n",
	                 pos.valid ? "valid" : "invalid",
	                 pos.latitude, pos.longitude, (double) pos.altitude,
	                 pos.horizontal_accuracy, pos.vertical_accuracy,
	                 (double) pos.age, (long long) time.estimate_ms,
	                 (double) time.uncertainty_ns,
	                 (double) time.frequency_uncertainty_ns_per_sec);

	/*
	 * The position and time are worth having even if the satellite list
	 * that follows them cannot be read.
	 */
	if (!gbinder_reader_read_int32(&p, &count) || count < 0) {
		gnss_aidl_append(dest, dest_len, &used, "satellites: not reported\n");
		gbinder_reader_finish_parcelable(&p);
		return true;
	}

	gnss_aidl_append(dest, dest_len, &used, "satellites: %d\n", count);

	for (i = 0; i < count && used < dest_len; i++) {
		gnss_aidl_satellite_debug sat;

		memset(&sat, 0, sizeof(sat));
		if (!gnss_aidl_read_satellite_debug(&p, &sat)) {
			gnss_aidl_append(dest, dest_len, &used,
			                 "  (satellite %d unreadable)\n", i);
			break;
		}

		gnss_aidl_append(dest, dest_len, &used,
		                 "  svid=%d constellation=%d ephemeris=%d "
		                 "source=%d health=%d age=%.0fs\n",
		                 sat.svid, sat.constellation, sat.ephemeris_type,
		                 sat.ephemeris_source, sat.ephemeris_health,
		                 (double) sat.ephemeris_age);
	}

	gbinder_reader_finish_parcelable(&p);
	return true;
}

void gnss_aidl_write_position_mode(GBinderWriter *writer, int32_t mode,
                                   int32_t recurrence, int32_t min_interval_ms,
                                   int32_t preferred_accuracy_m,
                                   int32_t preferred_time_ms,
                                   bool low_power_mode)
{
	GBinderWriter p;

	gbinder_writer_start_parcelable(writer, &p);
	gbinder_writer_append_int32(&p, mode);
	gbinder_writer_append_int32(&p, recurrence);
	gbinder_writer_append_int32(&p, min_interval_ms);
	gbinder_writer_append_int32(&p, preferred_accuracy_m);
	gbinder_writer_append_int32(&p, preferred_time_ms);
	gbinder_writer_append_bool(&p, low_power_mode);
	gbinder_writer_finish_parcelable(&p);
}

void gnss_aidl_write_location(GBinderWriter *writer, double latitude,
                              double longitude, float accuracy_m,
                              int64_t timestamp_ms, int64_t elapsed_realtime_ns)
{
	GBinderWriter p;
	GBinderWriter er;
	gint32 flags = GNSS_AIDL_LOCATION_HAS_LAT_LONG;

	if (accuracy_m > 0)
		flags |= GNSS_AIDL_LOCATION_HAS_HORIZONTAL_ACCURACY;

	gbinder_writer_start_parcelable(writer, &p);
	gbinder_writer_append_int32(&p, flags);
	gbinder_writer_append_double(&p, latitude);
	gbinder_writer_append_double(&p, longitude);
	gbinder_writer_append_double(&p, 0); /* altitudeMeters */
	gbinder_writer_append_double(&p, 0); /* speedMetersPerSec */
	gbinder_writer_append_double(&p, 0); /* bearingDegrees */
	gbinder_writer_append_double(&p, accuracy_m > 0 ? accuracy_m : 0);
	gbinder_writer_append_double(&p, 0); /* verticalAccuracyMeters */
	gbinder_writer_append_double(&p, 0); /* speedAccuracyMetersPerSecond */
	gbinder_writer_append_double(&p, 0); /* bearingAccuracyDegrees */
	gbinder_writer_append_int64(&p, timestamp_ms);

	gbinder_writer_start_parcelable(&p, &er);
	gbinder_writer_append_int32(&er, elapsed_realtime_ns >= 0 ?
	                            GNSS_AIDL_ELAPSED_REALTIME_HAS_TIMESTAMP_NS : 0);
	gbinder_writer_append_int64(&er, elapsed_realtime_ns >= 0 ?
	                            elapsed_realtime_ns : 0);
	gbinder_writer_append_double(&er, 0); /* timeUncertaintyNs */
	gbinder_writer_finish_parcelable(&er);

	gbinder_writer_finish_parcelable(&p);
}

void gnss_aidl_write_ref_location(GBinderWriter *writer, int32_t type,
                                  int32_t mcc, int32_t mnc, int32_t lac,
                                  int64_t cid)
{
	GBinderWriter p;
	GBinderWriter cell;

	gbinder_writer_start_parcelable(writer, &p);
	gbinder_writer_append_int32(&p, type);

	gbinder_writer_start_parcelable(&p, &cell);
	gbinder_writer_append_int32(&cell, type);
	gbinder_writer_append_int32(&cell, mcc);
	gbinder_writer_append_int32(&cell, mnc);
	gbinder_writer_append_int32(&cell, lac);
	gbinder_writer_append_int64(&cell, cid);
	/* tac, pcid and arfcn: nyx does not pass them. */
	gbinder_writer_append_int32(&cell, 0);
	gbinder_writer_append_int32(&cell, 0);
	gbinder_writer_append_int32(&cell, 0);
	gbinder_writer_finish_parcelable(&cell);

	gbinder_writer_finish_parcelable(&p);
}

void gnss_aidl_write_network_attributes(GBinderWriter *writer,
                                        int64_t network_handle, bool connected,
                                        int32_t capabilities, const char *apn)
{
	GBinderWriter p;

	gbinder_writer_start_parcelable(writer, &p);
	gbinder_writer_append_int64(&p, network_handle);
	gbinder_writer_append_bool(&p, connected);
	gbinder_writer_append_int32(&p, capabilities);
	/* apn is a non-nullable String: send "" rather than a null string. */
	gbinder_writer_append_string16(&p, apn ? apn : "");
	gbinder_writer_finish_parcelable(&p);
}

int32_t gnss_aidl_network_capabilities(int type, bool roaming)
{
	int32_t capabilities = 0;

	if (type == GNSS_AIDL_NETWORK_TYPE_WIFI)
		capabilities |= GNSS_AIDL_NETWORK_CAPABILITY_NOT_METERED;
	if (!roaming)
		capabilities |= GNSS_AIDL_NETWORK_CAPABILITY_NOT_ROAMING;

	return capabilities;
}
