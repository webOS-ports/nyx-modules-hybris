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

// gnss_aidl_parcel.c: the android.hardware.gnss AIDL types as the HAL puts
// them on the wire. Input parcels are built here byte by byte, independently
// of the code under test, in the field order of AOSP's frozen
// aidl_api/android.hardware.gnss/4.

#include <glib.h>
#include <math.h>
#include <string.h>

#include "fake_gbinder.h"
#include "gnss_aidl_parcel.h"

/* --- parcel builder ------------------------------------------------------ */

static void put_i32(GByteArray *b, gint32 v)
{
	g_byte_array_append(b, (const guint8 *) &v, 4);
}

static void put_i64(GByteArray *b, gint64 v)
{
	g_byte_array_append(b, (const guint8 *) &v, 8);
}

static void put_f32(GByteArray *b, gfloat v)
{
	g_byte_array_append(b, (const guint8 *) &v, 4);
}

static void put_f64(GByteArray *b, gdouble v)
{
	g_byte_array_append(b, (const guint8 *) &v, 8);
}

/* Plain ASCII only, which is all these tests send. */
static void put_str16(GByteArray *b, const char *s)
{
	gsize i, n;

	if (!s) {
		put_i32(b, -1);
		return;
	}

	n = strlen(s);
	put_i32(b, (gint32) n);
	for (i = 0; i <= n; i++) {
		guint16 unit = (guint8) s[i];

		g_byte_array_append(b, (const guint8 *) &unit, 2);
	}
	if (((n + 1) * 2) % 4) {
		guint16 pad = 0;

		g_byte_array_append(b, (const guint8 *) &pad, 2);
	}
}

/* Opens a non-null parcelable; returns where its size goes. */
static guint begin(GByteArray *b)
{
	put_i32(b, 1);
	put_i32(b, 0);
	return b->len - 4;
}

static void end(GByteArray *b, guint size_at)
{
	guint32 size = b->len - size_at;

	memcpy(b->data + size_at, &size, 4);
}

static void put_location(GByteArray *b, gint32 flags, double lat, double lon,
                         gint64 timestamp, gboolean extra_field)
{
	guint p = begin(b), er;

	put_i32(b, flags);
	put_f64(b, lat);
	put_f64(b, lon);
	put_f64(b, 123.5);  /* altitude */
	put_f64(b, 4.25);   /* speed */
	put_f64(b, 270.0);  /* bearing */
	put_f64(b, 3.5);    /* horizontal accuracy */
	put_f64(b, 7.0);    /* vertical accuracy */
	put_f64(b, 0.5);    /* speed accuracy */
	put_f64(b, 1.5);    /* bearing accuracy */
	put_i64(b, timestamp);
	er = begin(b);
	put_i32(b, 1);
	put_i64(b, 987654321);
	put_f64(b, 10.0);
	end(b, er);
	/* As a later interface version might append a field. */
	if (extra_field)
		put_i64(b, 0x1122334455667788LL);
	end(b, p);
}

static void put_sv(GByteArray *b, gint32 svid, gint32 constellation, float cn0,
                   gint32 flags)
{
	guint p = begin(b);

	put_i32(b, svid);
	put_i32(b, constellation);
	put_f32(b, cn0);
	put_f32(b, cn0 - 3.0f); /* basebandCN0DbHz */
	put_f32(b, 45.0f);      /* elevation */
	put_f32(b, 180.0f);     /* azimuth */
	put_i64(b, 1575420000); /* carrierFrequencyHz */
	put_i32(b, flags);
	end(b, p);
}

/* --- GnssLocation -------------------------------------------------------- */

static void test_location(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_location loc;
	gint32 after = 0;

	put_location(b, 0x00ff, 52.3702, 4.8952, 1700000000123LL, FALSE);
	put_i32(b, 0x5a5a5a5a); /* the argument after it */

	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_location(&r, &loc));
	g_assert_cmpuint(loc.flags, ==, 0x00ff);
	g_assert_cmpfloat(loc.latitude, ==, 52.3702);
	g_assert_cmpfloat(loc.longitude, ==, 4.8952);
	g_assert_cmpfloat(loc.altitude, ==, 123.5);
	g_assert_cmpfloat(loc.speed, ==, 4.25f);
	g_assert_cmpfloat(loc.bearing, ==, 270.0f);
	g_assert_cmpfloat(loc.horizontal_accuracy, ==, 3.5f);
	g_assert_cmpfloat(loc.vertical_accuracy, ==, 7.0f);
	g_assert_cmpint(loc.timestamp, ==, 1700000000123LL);

	/* The reader is left exactly past the parcelable. */
	g_assert_true(gbinder_reader_read_int32(&r, &after));
	g_assert_cmpint(after, ==, 0x5a5a5a5a);
	g_assert_cmpuint(fake_reader_remaining(&r), ==, 0);

	g_byte_array_unref(b);
}

static void test_location_newer_hal(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_location loc;
	gint32 after = 0;

	put_location(b, 0x0001, -33.8688, 151.2093, 42, TRUE);
	put_i32(b, 77);

	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_location(&r, &loc));
	g_assert_cmpfloat(loc.latitude, ==, -33.8688);
	g_assert_cmpint(loc.timestamp, ==, 42);
	g_assert_true(gbinder_reader_read_int32(&r, &after));
	g_assert_cmpint(after, ==, 77);

	g_byte_array_unref(b);
}

static void test_location_bad(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_location loc;
	guint p;

	/* Null. */
	put_i32(b, 0);
	fake_reader_init(&r, b->data, b->len);
	memset(&loc, 0xa5, sizeof(loc));
	g_assert_false(gnss_aidl_read_location(&r, &loc));
	g_assert_cmpfloat(loc.latitude, ==, 0);

	/* A size that runs past the end of the parcel. */
	g_byte_array_set_size(b, 0);
	put_location(b, 1, 1.0, 2.0, 3, FALSE);
	fake_reader_init(&r, b->data, b->len - 4);
	g_assert_false(gnss_aidl_read_location(&r, &loc));

	/* A size that stops short of the fields. */
	g_byte_array_set_size(b, 0);
	p = begin(b);
	put_i32(b, 1);
	put_f64(b, 1.0);
	end(b, p);
	put_f64(b, 2.0); /* outside the parcelable, must not be read as a field */
	fake_reader_init(&r, b->data, b->len);
	memset(&loc, 0xa5, sizeof(loc));
	g_assert_false(gnss_aidl_read_location(&r, &loc));
	g_assert_cmpfloat(loc.latitude, ==, 0);
	g_assert_cmpuint(loc.flags, ==, 0);

	/* A size smaller than the size field itself. */
	g_byte_array_set_size(b, 0);
	put_i32(b, 1);
	put_i32(b, 3);
	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_read_location(&r, &loc));

	/* Nothing at all. */
	fake_reader_init(&r, b->data, 0);
	g_assert_false(gnss_aidl_read_location(&r, &loc));

	g_byte_array_unref(b);
}

/* --- GnssSvInfo[] -------------------------------------------------------- */

static void test_sv_list(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_sv_status sv;

	put_i32(b, 3);
	put_sv(b, 5, 1, 40.5f, 0x7);     /* GPS, used in fix */
	put_sv(b, 200, 4, 22.0f, 0x1);   /* QZSS */
	put_sv(b, 12, 6, 31.0f, 0x8);    /* Galileo, carrier frequency */

	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_sv_list(&r, &sv));
	g_assert_cmpuint(sv.num_svs, ==, 3);
	g_assert_cmpint(sv.sv_list[0].svid, ==, 5);
	g_assert_cmpuint(sv.sv_list[0].constellation, ==, 1);
	g_assert_cmpfloat(sv.sv_list[0].c_n0_dbhz, ==, 40.5f);
	g_assert_cmpfloat(sv.sv_list[0].elevation, ==, 45.0f);
	g_assert_cmpfloat(sv.sv_list[0].azimuth, ==, 180.0f);
	g_assert_cmpuint(sv.sv_list[0].flags, ==, 0x7);
	g_assert_cmpint(sv.sv_list[1].svid, ==, 200);
	g_assert_cmpuint(sv.sv_list[1].constellation, ==, 4);
	g_assert_cmpuint(sv.sv_list[2].flags, ==, 0x8);
	g_assert_cmpuint(fake_reader_remaining(&r), ==, 0);

	g_byte_array_unref(b);
}

static void test_sv_list_empty(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_sv_status sv;

	put_i32(b, -1);
	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_sv_list(&r, &sv));
	g_assert_cmpuint(sv.num_svs, ==, 0);

	g_byte_array_set_size(b, 0);
	put_i32(b, 0);
	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_sv_list(&r, &sv));
	g_assert_cmpuint(sv.num_svs, ==, 0);

	fake_reader_init(&r, b->data, 0);
	g_assert_false(gnss_aidl_read_sv_list(&r, &sv));

	g_byte_array_unref(b);
}

static void test_sv_list_clamped(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_sv_status sv;
	int i;

	/* Modern multi-band receivers report well over 64 signals. */
	put_i32(b, 100);
	for (i = 0; i < 100; i++)
		put_sv(b, i + 1, 1, 30.0f, 0);

	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_sv_list(&r, &sv));
	g_assert_cmpuint(sv.num_svs, ==, GNSS_BINDER_MAX_SVS);
	g_assert_cmpint(sv.sv_list[GNSS_BINDER_MAX_SVS - 1].svid, ==,
	                GNSS_BINDER_MAX_SVS);

	g_byte_array_unref(b);
}

static void test_sv_list_bad(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_sv_status sv;

	/* Claims two, carries one. */
	put_i32(b, 2);
	put_sv(b, 9, 1, 30.0f, 0);
	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_read_sv_list(&r, &sv));
	g_assert_cmpuint(sv.num_svs, ==, 0);
	g_assert_cmpint(sv.sv_list[0].svid, ==, 0);

	/* A null element in a non-nullable array. */
	g_byte_array_set_size(b, 0);
	put_i32(b, 1);
	put_i32(b, 0);
	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_read_sv_list(&r, &sv));

	g_byte_array_unref(b);
}

/* --- NfwNotification ----------------------------------------------------- */

static void test_nfw(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_nfw_notification n;
	guint p = begin(b);

	put_str16(b, "com.example.proxy");
	put_i32(b, 1);           /* SUPL */
	put_str16(b, NULL);      /* null otherProtocolStackName */
	put_i32(b, 11);          /* MODEM_CHIPSET_VENDOR */
	put_str16(b, "req-7");
	put_i32(b, 2);           /* ACCEPTED_LOCATION_PROVIDED */
	put_i32(b, 1);           /* inEmergencyMode */
	put_i32(b, 0);           /* isCachedLocation */
	end(b, p);

	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_nfw_notification(&r, &n));
	g_assert_cmpstr(n.proxy_app_package_name, ==, "com.example.proxy");
	g_assert_cmpuint(n.protocol_stack, ==, 1);
	g_assert_cmpstr(n.other_protocol_stack_name, ==, "");
	g_assert_cmpuint(n.requestor, ==, 11);
	g_assert_cmpstr(n.requestor_id, ==, "req-7");
	g_assert_cmpuint(n.response_type, ==, 2);
	g_assert_true(n.in_emergency_mode);
	g_assert_false(n.is_cached_location);
	gnss_aidl_nfw_notification_clear(&n);
	g_assert_null(n.proxy_app_package_name);

	g_byte_array_unref(b);
}

static void test_nfw_truncated(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	gnss_binder_nfw_notification n;
	guint p = begin(b);

	/* Ends after the second string: the strings read so far must not leak. */
	put_str16(b, "com.example.proxy");
	put_i32(b, 1);
	put_str16(b, "other");
	end(b, p);

	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_read_nfw_notification(&r, &n));
	g_assert_null(n.proxy_app_package_name);
	g_assert_null(n.other_protocol_stack_name);

	/* A string length running past the parcelable. */
	g_byte_array_set_size(b, 0);
	p = begin(b);
	put_i32(b, 1000);
	end(b, p);
	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_read_nfw_notification(&r, &n));

	g_byte_array_unref(b);
}

/* --- DebugData ----------------------------------------------------------- */

static void put_debug_data(GByteArray *b, gint32 sat_count, int sats_written)
{
	guint p = begin(b), q;
	int i;

	q = begin(b);               /* PositionDebug */
	put_i32(b, 1);              /* valid */
	put_f64(b, 51.5);
	put_f64(b, -0.125);
	put_f32(b, 11.0f);          /* altitude */
	put_f32(b, 0.0f);           /* speed */
	put_f32(b, 0.0f);           /* bearing */
	put_f64(b, 4.0);            /* horizontal accuracy */
	put_f64(b, 6.0);            /* vertical accuracy */
	put_f64(b, 0.0);
	put_f64(b, 0.0);
	put_f32(b, 2.5f);           /* age */
	end(b, q);

	q = begin(b);               /* TimeDebug */
	put_i64(b, 1700000000000LL);
	put_f32(b, 25.0f);
	put_f32(b, 0.125f);
	end(b, q);

	put_i32(b, sat_count);
	for (i = 0; i < sats_written; i++) {
		q = begin(b);       /* SatelliteData */
		put_i32(b, 10 + i);
		put_i32(b, 1);
		put_i32(b, 0);
		put_i32(b, 1);
		put_i32(b, 0);
		put_f32(b, 60.0f);
		put_i32(b, 0);
		put_f32(b, 0.0f);
		end(b, q);
	}
	end(b, p);
}

static void test_debug_data(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	char text[1024];

	put_debug_data(b, 2, 2);
	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_format_debug_data(&r, text, sizeof(text)));
	g_assert_nonnull(strstr(text, "position: valid lat=51.500000 lon=-0.125000"));
	g_assert_nonnull(strstr(text, "hacc=4.0m vacc=6.0m age=2.5s"));
	g_assert_nonnull(strstr(text, "time: estimate=1700000000000 uncertainty=25ns"));
	g_assert_nonnull(strstr(text, "satellites: 2\n"));
	g_assert_nonnull(strstr(text, "  svid=10 constellation=1 ephemeris=0 source=1"));
	g_assert_nonnull(strstr(text, "  svid=11 "));
	g_assert_cmpuint(fake_reader_remaining(&r), ==, 0);

	g_byte_array_unref(b);
}

static void test_debug_data_partial(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	char text[1024];

	/* Says three, carries one: what was read is still reported. */
	put_debug_data(b, 3, 1);
	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_format_debug_data(&r, text, sizeof(text)));
	g_assert_nonnull(strstr(text, "satellites: 3\n"));
	g_assert_nonnull(strstr(text, "svid=10 "));
	g_assert_nonnull(strstr(text, "(satellite 1 unreadable)"));

	/* A null list. */
	g_byte_array_set_size(b, 0);
	put_debug_data(b, -1, 0);
	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_format_debug_data(&r, text, sizeof(text)));
	g_assert_nonnull(strstr(text, "satellites: not reported\n"));

	/* No position at all is a failure. */
	g_byte_array_set_size(b, 0);
	put_i32(b, 0);
	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_format_debug_data(&r, text, sizeof(text)));
	g_assert_cmpstr(text, ==, "");

	g_byte_array_unref(b);
}

static void test_debug_data_small_buffer(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderReader r;
	char text[40];
	gsize size;

	/* Every length up to the whole text: always terminated, never past. */
	put_debug_data(b, 2, 2);
	for (size = 1; size < sizeof(text); size++) {
		memset(text, 'X', sizeof(text));
		fake_reader_init(&r, b->data, b->len);
		g_assert_true(gnss_aidl_format_debug_data(&r, text, size));
		g_assert_cmpuint(strlen(text), ==, size - 1);
		if (size < sizeof(text))
			g_assert_cmpint(text[size], ==, 'X');
	}

	fake_reader_init(&r, b->data, b->len);
	g_assert_false(gnss_aidl_format_debug_data(&r, text, 0));
	g_assert_false(gnss_aidl_format_debug_data(&r, NULL, 10));

	g_byte_array_unref(b);
}

/* --- writers ------------------------------------------------------------- */

static gint32 i32_at(const GByteArray *b, guint offset)
{
	gint32 v;

	g_assert_cmpuint(offset + 4, <=, b->len);
	memcpy(&v, b->data + offset, 4);
	return v;
}

static gint64 i64_at(const GByteArray *b, guint offset)
{
	gint64 v;

	g_assert_cmpuint(offset + 8, <=, b->len);
	memcpy(&v, b->data + offset, 8);
	return v;
}

static gdouble f64_at(const GByteArray *b, guint offset)
{
	gdouble v;

	g_assert_cmpuint(offset + 8, <=, b->len);
	memcpy(&v, b->data + offset, 8);
	return v;
}

static void test_write_position_mode(void)
{
	static const gint32 expected[] = {
		1, 28,                  /* non-null, size: itself + 6 fields */
		1, 0, 1000, 50, 0, 0    /* MS_BASED, PERIODIC, 1 s, 50 m, 0, !lowPower */
	};
	GByteArray *b = g_byte_array_new();
	GBinderWriter w;

	fake_writer_init(&w, b);
	gnss_aidl_write_position_mode(&w, 1, 0, 1000, 50, 0, false);
	g_assert_cmpuint(b->len, ==, sizeof(expected));
	g_assert_cmpmem(b->data, b->len, expected, sizeof(expected));

	g_byte_array_set_size(b, 0);
	gnss_aidl_write_position_mode(&w, 0, 1, 0, 0, 0, true);
	g_assert_cmpint(i32_at(b, 28), ==, 1);

	g_byte_array_unref(b);
}

static void test_write_location(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderWriter w;
	GBinderReader r;
	gnss_binder_location loc;

	fake_writer_init(&w, b);
	gnss_aidl_write_location(&w, 48.8566, 2.3522, 25.0f, 1700000000000LL,
	                         5000000000LL);

	/*
	 * flag, size, flags, 9 doubles, timestamp, then ElapsedRealtime: flag,
	 * size, flags, timestampNs, timeUncertaintyNs.
	 */
	g_assert_cmpuint(b->len, ==, 4 + 4 + 4 + 9 * 8 + 8 + 4 + 4 + 4 + 8 + 8);
	g_assert_cmpint(i32_at(b, 0), ==, 1);
	g_assert_cmpint(i32_at(b, 4), ==, (gint32) b->len - 4);
	g_assert_cmpint(i32_at(b, 8), ==, GNSS_AIDL_LOCATION_HAS_LAT_LONG |
	                GNSS_AIDL_LOCATION_HAS_HORIZONTAL_ACCURACY);
	g_assert_cmpfloat(f64_at(b, 12), ==, 48.8566);
	g_assert_cmpfloat(f64_at(b, 20), ==, 2.3522);
	g_assert_cmpfloat(f64_at(b, 12 + 5 * 8), ==, 25.0);
	g_assert_cmpint(i64_at(b, 84), ==, 1700000000000LL);
	g_assert_cmpint(i32_at(b, 92), ==, 1);
	g_assert_cmpint(i32_at(b, 96), ==, 4 + 4 + 8 + 8);
	g_assert_cmpint(i32_at(b, 100), ==, GNSS_AIDL_ELAPSED_REALTIME_HAS_TIMESTAMP_NS);
	g_assert_cmpint(i64_at(b, 104), ==, 5000000000LL);

	/* And it reads back. */
	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gnss_aidl_read_location(&r, &loc));
	g_assert_cmpfloat(loc.latitude, ==, 48.8566);
	g_assert_cmpfloat(loc.horizontal_accuracy, ==, 25.0f);
	g_assert_cmpuint(fake_reader_remaining(&r), ==, 0);

	/* No accuracy, no clock. */
	g_byte_array_set_size(b, 0);
	gnss_aidl_write_location(&w, 1.0, 2.0, 0.0f, 0, -1);
	g_assert_cmpint(i32_at(b, 8), ==, GNSS_AIDL_LOCATION_HAS_LAT_LONG);
	g_assert_cmpfloat(f64_at(b, 12 + 5 * 8), ==, 0.0);
	g_assert_cmpint(i32_at(b, 100), ==, 0);
	g_assert_cmpint(i64_at(b, 104), ==, 0);

	g_byte_array_set_size(b, 0);
	gnss_aidl_write_location(&w, 1.0, 2.0, -3.0f, 0, 0);
	g_assert_cmpint(i32_at(b, 8), ==, GNSS_AIDL_LOCATION_HAS_LAT_LONG);

	g_byte_array_unref(b);
}

static void test_write_ref_location(void)
{
	static const gint32 head[] = {
		1, 4 + 4 + 44,          /* AGnssRefLocation: itself, type, cellID */
		2,                      /* UMTS_CELLID */
		1, 40,                  /* AGnssRefLocationCellID */
		2, 204, 8, 1234         /* type, mcc, mnc, lac */
	};
	GByteArray *b = g_byte_array_new();
	GBinderWriter w;

	fake_writer_init(&w, b);
	gnss_aidl_write_ref_location(&w, 2, 204, 8, 1234, 0xfffffffeU);
	g_assert_cmpuint(b->len, ==, 4 + 4 + 4 + 44);
	g_assert_cmpmem(b->data, sizeof(head), head, sizeof(head));
	/* cid is a long: a 32-bit cell id must not come out negative. */
	g_assert_cmpint(i64_at(b, sizeof(head)), ==, 0xfffffffeLL);
	g_assert_cmpint(i32_at(b, sizeof(head) + 8), ==, 0);
	g_assert_cmpint(i32_at(b, sizeof(head) + 12), ==, 0);
	g_assert_cmpint(i32_at(b, sizeof(head) + 16), ==, 0);

	g_byte_array_unref(b);
}

static void test_write_network_attributes(void)
{
	GByteArray *b = g_byte_array_new();
	GBinderWriter w;
	GBinderReader r, p;
	gboolean non_null = FALSE, connected = FALSE;
	gint64 handle = 0;
	gint32 caps = 0;
	char *apn = NULL;

	fake_writer_init(&w, b);
	gnss_aidl_write_network_attributes(&w, 2, true, 0x3, "internet");

	fake_reader_init(&r, b->data, b->len);
	g_assert_true(gbinder_reader_start_parcelable(&r, &p, &non_null));
	g_assert_true(non_null);
	g_assert_true(gbinder_reader_read_int64(&p, &handle));
	g_assert_true(gbinder_reader_read_bool(&p, &connected));
	g_assert_true(gbinder_reader_read_int32(&p, &caps));
	g_assert_true(gbinder_reader_read_nullable_string16(&p, &apn));
	g_assert_cmpint(handle, ==, 2);
	g_assert_true(connected);
	g_assert_cmpint(caps, ==, 3);
	g_assert_cmpstr(apn, ==, "internet");
	g_assert_cmpuint(fake_reader_remaining(&p), ==, 0);
	gbinder_reader_finish_parcelable(&p);
	g_free(apn);

	/* A missing APN goes out as "", not as a null string. */
	g_byte_array_set_size(b, 0);
	gnss_aidl_write_network_attributes(&w, 1, false, 0, NULL);
	g_assert_cmpint(i32_at(b, 8 + 8 + 4 + 4), ==, 0);

	g_byte_array_unref(b);
}

static void test_network_capabilities(void)
{
	g_assert_cmpint(gnss_aidl_network_capabilities(0, false), ==,
	                GNSS_AIDL_NETWORK_CAPABILITY_NOT_ROAMING);
	g_assert_cmpint(gnss_aidl_network_capabilities(0, true), ==, 0);
	g_assert_cmpint(gnss_aidl_network_capabilities(GNSS_AIDL_NETWORK_TYPE_WIFI,
	                                               false), ==,
	                GNSS_AIDL_NETWORK_CAPABILITY_NOT_ROAMING |
	                GNSS_AIDL_NETWORK_CAPABILITY_NOT_METERED);
	g_assert_cmpint(gnss_aidl_network_capabilities(GNSS_AIDL_NETWORK_TYPE_WIFI,
	                                               true), ==,
	                GNSS_AIDL_NETWORK_CAPABILITY_NOT_METERED);
}

int main(int argc, char **argv)
{
	g_test_init(&argc, &argv, NULL);

	g_test_add_func("/gnss_aidl/location", test_location);
	g_test_add_func("/gnss_aidl/location/newer_hal", test_location_newer_hal);
	g_test_add_func("/gnss_aidl/location/bad", test_location_bad);
	g_test_add_func("/gnss_aidl/sv_list", test_sv_list);
	g_test_add_func("/gnss_aidl/sv_list/empty", test_sv_list_empty);
	g_test_add_func("/gnss_aidl/sv_list/clamped", test_sv_list_clamped);
	g_test_add_func("/gnss_aidl/sv_list/bad", test_sv_list_bad);
	g_test_add_func("/gnss_aidl/nfw", test_nfw);
	g_test_add_func("/gnss_aidl/nfw/truncated", test_nfw_truncated);
	g_test_add_func("/gnss_aidl/debug_data", test_debug_data);
	g_test_add_func("/gnss_aidl/debug_data/partial", test_debug_data_partial);
	g_test_add_func("/gnss_aidl/debug_data/small_buffer",
	                test_debug_data_small_buffer);
	g_test_add_func("/gnss_aidl/write/position_mode", test_write_position_mode);
	g_test_add_func("/gnss_aidl/write/location", test_write_location);
	g_test_add_func("/gnss_aidl/write/ref_location", test_write_ref_location);
	g_test_add_func("/gnss_aidl/write/network_attributes",
	                test_write_network_attributes);
	g_test_add_func("/gnss_aidl/network_capabilities", test_network_capabilities);

	return g_test_run();
}
