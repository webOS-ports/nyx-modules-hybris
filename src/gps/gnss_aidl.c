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
 * android.hardware.gnss AIDL IGnss client over libgbinder: the backend for
 * vendors that ship GNSS as AIDL only. The Moto G06's Android 15 vendor image
 * is one: its manifest declares android.hardware.gnss version 4,
 * IGnss/default, and nothing on /dev/hwbinder.
 *
 * Versions: IGnss version 1 (Android 12) was an add-on to a HIDL HAL and had
 * no start(), stop() or location callbacks, so this backend needs version 2 or
 * later. Versions 2, 3 and 4 do not differ in anything used here: every
 * method keeps its transaction code and every parcelable read or written
 * keeps its fields, as the frozen API dumps in AOSP
 * hardware/interfaces/gnss/aidl/aidl_api/android.hardware.gnss/ show.
 *
 * Transaction codes are FIRST_CALL_TRANSACTION (1) plus the method's position
 * in the interface. getInterfaceVersion and getInterfaceHash, which every
 * stable AIDL interface has, are 0x00ffffff and 0x00fffffe.
 *
 * Every reply carries a status header, an int32 exception code that is 0 on
 * success, before any return value. That includes the replies to the HAL's
 * calls into our callback objects: an empty reply reads to the HAL as a failed
 * call.
 *
 * The HAL is @VintfStability, and so must be every binder handed to it, which
 * is why each callback object is marked GBINDER_STABILITY_VINTF.
 *
 * What nyx has no counterpart for is left out: measurements, navigation
 * messages, batching, antenna info, measurement corrections and power
 * indication. IGnssNi has no AIDL version (IGnssVisibilityControl took its
 * place in @2.0), so ni_available() is false here.
 */

#include "gnss_backend.h"

#include <string.h>
#include <time.h>

#include <gbinder.h>

#include <nyx/module/nyx_log.h>

#include "gnss_aidl_parcel.h"
#include "msgid.h"

#define GNSS_AIDL_DEVICE "/dev/binder"

#define GNSS_AIDL_IFACE "android.hardware.gnss.IGnss"
#define GNSS_AIDL_INSTANCE GNSS_AIDL_IFACE "/default"
#define GNSS_AIDL_CALLBACK_IFACE "android.hardware.gnss.IGnssCallback"
#define GNSS_AIDL_AGNSS_IFACE "android.hardware.gnss.IAGnss"
#define GNSS_AIDL_AGNSS_CALLBACK_IFACE "android.hardware.gnss.IAGnssCallback"
#define GNSS_AIDL_RIL_IFACE "android.hardware.gnss.IAGnssRil"
#define GNSS_AIDL_RIL_CALLBACK_IFACE "android.hardware.gnss.IAGnssRilCallback"
#define GNSS_AIDL_PSDS_IFACE "android.hardware.gnss.IGnssPsds"
#define GNSS_AIDL_PSDS_CALLBACK_IFACE "android.hardware.gnss.IGnssPsdsCallback"
#define GNSS_AIDL_GEOFENCE_IFACE "android.hardware.gnss.IGnssGeofence"
#define GNSS_AIDL_GEOFENCE_CALLBACK_IFACE "android.hardware.gnss.IGnssGeofenceCallback"
#define GNSS_AIDL_CONFIG_IFACE "android.hardware.gnss.IGnssConfiguration"
#define GNSS_AIDL_DEBUG_IFACE "android.hardware.gnss.IGnssDebug"
#define GNSS_AIDL_VC_IFACE \
	"android.hardware.gnss.visibility_control.IGnssVisibilityControl"
#define GNSS_AIDL_VC_CALLBACK_IFACE \
	"android.hardware.gnss.visibility_control.IGnssVisibilityControlCallback"

/*
 * The version our callback objects implement, and the hash AOSP froze for it
 * (aidl_api/android.hardware.gnss/4/.hash). A HAL may ask, to decide whether
 * to make calls that only later callback versions have.
 */
#define GNSS_AIDL_CALLBACK_VERSION 4
#define GNSS_AIDL_CALLBACK_HASH "3552d3a7d21e743a59aa62eb395be44dddc0797e"

#define GNSS_AIDL_MIN_HAL_VERSION 2

enum gnss_aidl_meta_tx {
	GNSS_AIDL_TX_GET_INTERFACE_VERSION = 0x00ffffff,
	GNSS_AIDL_TX_GET_INTERFACE_HASH = 0x00fffffe
};

enum gnss_aidl_tx {
	GNSS_AIDL_TX_SET_CALLBACK = 1,
	GNSS_AIDL_TX_CLOSE = 2,
	GNSS_AIDL_TX_GET_EXTENSION_PSDS = 3,
	GNSS_AIDL_TX_GET_EXTENSION_CONFIGURATION = 4,
	GNSS_AIDL_TX_GET_EXTENSION_GEOFENCE = 8,
	GNSS_AIDL_TX_GET_EXTENSION_AGNSS = 10,
	GNSS_AIDL_TX_GET_EXTENSION_AGNSS_RIL = 11,
	GNSS_AIDL_TX_GET_EXTENSION_DEBUG = 12,
	GNSS_AIDL_TX_GET_EXTENSION_VISIBILITY_CONTROL = 13,
	GNSS_AIDL_TX_START = 14,
	GNSS_AIDL_TX_STOP = 15,
	GNSS_AIDL_TX_INJECT_TIME = 16,
	GNSS_AIDL_TX_INJECT_LOCATION = 17,
	GNSS_AIDL_TX_DELETE_AIDING_DATA = 19,
	GNSS_AIDL_TX_SET_POSITION_MODE = 20,
	GNSS_AIDL_TX_START_SV_STATUS = 23,
	GNSS_AIDL_TX_STOP_SV_STATUS = 24,
	GNSS_AIDL_TX_START_NMEA = 25,
	GNSS_AIDL_TX_STOP_NMEA = 26
};

enum gnss_aidl_callback_tx {
	GNSS_AIDL_CB_SET_CAPABILITIES = 1,
	GNSS_AIDL_CB_STATUS = 2,
	GNSS_AIDL_CB_SV_STATUS = 3,
	GNSS_AIDL_CB_LOCATION = 4,
	GNSS_AIDL_CB_NMEA = 5,
	GNSS_AIDL_CB_ACQUIRE_WAKELOCK = 6,
	GNSS_AIDL_CB_RELEASE_WAKELOCK = 7,
	GNSS_AIDL_CB_SET_SYSTEM_INFO = 8,
	GNSS_AIDL_CB_REQUEST_TIME = 9,
	GNSS_AIDL_CB_REQUEST_LOCATION = 10,
	GNSS_AIDL_CB_SET_SIGNAL_TYPE_CAPABILITIES = 11
};

enum gnss_aidl_agnss_tx {
	GNSS_AIDL_AGNSS_TX_SET_CALLBACK = 1,
	GNSS_AIDL_AGNSS_TX_DATA_CONN_CLOSED = 2,
	GNSS_AIDL_AGNSS_TX_DATA_CONN_FAILED = 3,
	GNSS_AIDL_AGNSS_TX_SET_SERVER = 4,
	GNSS_AIDL_AGNSS_TX_DATA_CONN_OPEN = 5
};

enum gnss_aidl_agnss_callback_tx {
	GNSS_AIDL_AGNSS_CB_STATUS = 1
};

enum gnss_aidl_ril_tx {
	GNSS_AIDL_RIL_TX_SET_CALLBACK = 1,
	GNSS_AIDL_RIL_TX_SET_REF_LOCATION = 2,
	GNSS_AIDL_RIL_TX_SET_SET_ID = 3,
	GNSS_AIDL_RIL_TX_UPDATE_NETWORK_STATE = 4
};

enum gnss_aidl_ril_callback_tx {
	GNSS_AIDL_RIL_CB_REQUEST_SET_ID = 1,
	GNSS_AIDL_RIL_CB_REQUEST_REF_LOC = 2
};

/* Note the order: injectPsdsData comes before setCallback in IGnssPsds. */
enum gnss_aidl_psds_tx {
	GNSS_AIDL_PSDS_TX_INJECT_PSDS_DATA = 1,
	GNSS_AIDL_PSDS_TX_SET_CALLBACK = 2
};

enum gnss_aidl_psds_callback_tx {
	GNSS_AIDL_PSDS_CB_DOWNLOAD_REQUEST = 1
};

/* PsdsType.LONG_TERM: predicted orbits, what XTRA was. */
#define GNSS_AIDL_PSDS_TYPE_LONG_TERM 1

enum gnss_aidl_geofence_tx {
	GNSS_AIDL_GEOFENCE_TX_SET_CALLBACK = 1,
	GNSS_AIDL_GEOFENCE_TX_ADD = 2,
	GNSS_AIDL_GEOFENCE_TX_PAUSE = 3,
	GNSS_AIDL_GEOFENCE_TX_RESUME = 4,
	GNSS_AIDL_GEOFENCE_TX_REMOVE = 5
};

enum gnss_aidl_geofence_callback_tx {
	GNSS_AIDL_GEOFENCE_CB_TRANSITION = 1,
	GNSS_AIDL_GEOFENCE_CB_STATUS = 2,
	GNSS_AIDL_GEOFENCE_CB_ADD = 3,
	GNSS_AIDL_GEOFENCE_CB_REMOVE = 4,
	GNSS_AIDL_GEOFENCE_CB_PAUSE = 5,
	GNSS_AIDL_GEOFENCE_CB_RESUME = 6
};

enum gnss_aidl_config_tx {
	GNSS_AIDL_CONFIG_TX_SET_SUPL_VERSION = 1,
	GNSS_AIDL_CONFIG_TX_SET_SUPL_MODE = 2
};

/* The SUPL defaults of AOSP's gps.conf, as the HIDL backend sends them. */
#define GNSS_AIDL_SUPL_VERSION_2_0 0x00020000
#define GNSS_AIDL_SUPL_MODE_MSB 0x01
#define GNSS_AIDL_SUPL_MODE_MSA 0x02

enum gnss_aidl_debug_tx {
	GNSS_AIDL_DEBUG_TX_GET_DEBUG_DATA = 1
};

enum gnss_aidl_vc_tx {
	GNSS_AIDL_VC_TX_SET_CALLBACK = 2
};

enum gnss_aidl_vc_callback_tx {
	GNSS_AIDL_VC_CB_NFW_NOTIFY = 1,
	GNSS_AIDL_VC_CB_IS_IN_EMERGENCY_SESSION = 2
};

/* One extension interface; any part of it may stay NULL. */
typedef struct {
	GBinderRemoteObject *remote;
	GBinderClient *client;
	GBinderLocalObject *callback;
} gnss_aidl_ext;

typedef struct {
	GBinderServiceManager *sm;
	GBinderRemoteObject *remote;
	GBinderClient *client;
	GBinderLocalObject *callback_object;
	gulong death_id;
	gint32 hal_version;

	gnss_aidl_ext agnss;
	gnss_aidl_ext ril;
	gnss_aidl_ext psds;
	gnss_aidl_ext geofence;
	gnss_aidl_ext config;
	gnss_aidl_ext debug;
	gnss_aidl_ext vc;

	/*
	 * nyx reports network state in two calls, IAGnssRil@1.0 style, while
	 * the AIDL HAL takes it whole in updateNetworkState. Each nyx call
	 * updates its part of this and sends all of it.
	 */
	gboolean net_connected;
	int net_type;
	gboolean net_roaming;
	char *net_apn;

	/* Fixed, for the reason given in gnss_hidl.c: callers keep the pointer. */
	char provider_name[128];

	/* Set by the death handler; the next init() rebinds. */
	gboolean hal_died;

	gnss_binder_callbacks callbacks;
	void *user_data;
} gnss_aidl_state;

static gnss_aidl_state g_aidl;

/*
 * Sends a transaction and checks the status header. Returns the reply with
 * *reader just past the header, or NULL after logging why. The caller owns
 * the reply.
 */
static GBinderRemoteReply *gnss_aidl_transact(GBinderClient *client, guint32 code,
                                              GBinderLocalRequest *req,
                                              GBinderReader *reader)
{
	GBinderRemoteReply *reply;
	int status = GBINDER_STATUS_FAILED;
	gint32 exception = -1;

	if (!client) {
		gbinder_local_request_unref(req);
		return NULL;
	}

	reply = gbinder_client_transact_sync_reply(client, code, req, &status);
	gbinder_local_request_unref(req);

	if (!reply || status != GBINDER_STATUS_OK) {
		nyx_error(MSGID_NYX_HYBRIS_GPS_TRANSACT_ERR, 0,
		          "%s transaction %u failed, binder status %d",
		          gbinder_client_interface(client), code, status);
		if (reply)
			gbinder_remote_reply_unref(reply);
		return NULL;
	}

	gbinder_remote_reply_init_reader(reply, reader);

	if (!gbinder_reader_read_int32(reader, &exception) || exception != 0) {
		/* An exception is followed by its message. */
		char *message = exception ? gbinder_reader_read_string16(reader) : NULL;

		nyx_error(MSGID_NYX_HYBRIS_GPS_TRANSACT_ERR, 0,
		          "%s transaction %u: exception %d%s%s",
		          gbinder_client_interface(client), code, exception,
		          message ? ": " : "", message ? message : "");
		g_free(message);
		gbinder_remote_reply_unref(reply);
		return NULL;
	}

	return reply;
}

static bool gnss_aidl_call(GBinderClient *client, guint32 code,
                           GBinderLocalRequest *req)
{
	GBinderReader reader;
	GBinderRemoteReply *reply = gnss_aidl_transact(client, code, req, &reader);

	if (!reply)
		return false;

	gbinder_remote_reply_unref(reply);
	return true;
}

/* For the many calls that take nothing or a single int. */
static bool gnss_aidl_call_int(GBinderClient *client, guint32 code, gint32 value)
{
	GBinderLocalRequest *req;

	if (!client)
		return false;

	req = gbinder_client_new_request(client);
	gbinder_local_request_append_int32(req, value);
	return gnss_aidl_call(client, code, req);
}

static bool gnss_aidl_call_empty(GBinderClient *client, guint32 code)
{
	if (!client)
		return false;

	return gnss_aidl_call(client, code, gbinder_client_new_request(client));
}

static bool gnss_aidl_get_interface_version(gint32 *version)
{
	GBinderReader reader;
	GBinderRemoteReply *reply;
	bool ok;

	reply = gnss_aidl_transact(g_aidl.client, GNSS_AIDL_TX_GET_INTERFACE_VERSION,
	                           gbinder_client_new_request(g_aidl.client), &reader);
	if (!reply)
		return false;

	ok = gbinder_reader_read_int32(&reader, version);
	gbinder_remote_reply_unref(reply);
	return ok;
}

/* The status header every reply to the HAL starts with. */
static GBinderLocalReply *gnss_aidl_reply_ok(GBinderLocalObject *obj)
{
	return gbinder_local_reply_append_int32(gbinder_local_object_new_reply(obj), 0);
}

/*
 * The parts every callback handler shares: refuse a transaction for some
 * other interface, and answer getInterfaceVersion and getInterfaceHash.
 * Returns TRUE when it has dealt with the transaction, setting *reply.
 */
static gboolean gnss_aidl_callback_common(GBinderLocalObject *obj,
                                          GBinderRemoteRequest *req, guint code,
                                          const char *iface, int *status,
                                          GBinderLocalReply **reply)
{
	if (g_strcmp0(gbinder_remote_request_interface(req), iface)) {
		nyx_debug("Ignoring a call on %s on the %s callback",
		          gbinder_remote_request_interface(req), iface);
		*status = GBINDER_STATUS_FAILED;
		*reply = NULL;
		return TRUE;
	}

	*status = GBINDER_STATUS_OK;

	switch (code) {
	case GNSS_AIDL_TX_GET_INTERFACE_VERSION:
		*reply = gbinder_local_reply_append_int32(gnss_aidl_reply_ok(obj),
		                                          GNSS_AIDL_CALLBACK_VERSION);
		return TRUE;
	case GNSS_AIDL_TX_GET_INTERFACE_HASH:
		*reply = gbinder_local_reply_append_string16(gnss_aidl_reply_ok(obj),
		                                             GNSS_AIDL_CALLBACK_HASH);
		return TRUE;
	default:
		return FALSE;
	}
}

static void gnss_aidl_dispatch_nmea(GBinderReader *reader)
{
	gint64 timestamp = 0;
	char *nmea = NULL;

	if (!gbinder_reader_read_int64(reader, &timestamp) ||
	    !gbinder_reader_read_nullable_string16(reader, &nmea) || !nmea)
		return;

	if (g_aidl.callbacks.nmea_cb)
		g_aidl.callbacks.nmea_cb(timestamp, nmea, (int) strlen(nmea),
		                         g_aidl.user_data);
	g_free(nmea);
}

static void gnss_aidl_log_system_info(GBinderReader *reader)
{
	GBinderReader p;
	gboolean non_null = FALSE;
	gint32 year = 0;
	char *name = NULL;

	if (!gbinder_reader_start_parcelable(reader, &p, &non_null))
		return;

	if (non_null && gbinder_reader_read_int32(&p, &year))
		name = gbinder_reader_read_string16(&p);

	gbinder_reader_finish_parcelable(&p);

	if (non_null)
		nyx_info(MSGID_NYX_HYBRIS_GPS_HAL_FOUND, 0,
		         "GNSS hardware: %s, year %d", name ? name : "(unnamed)",
		         year);
	g_free(name);
}

static GBinderLocalReply *gnss_aidl_callback_handler(GBinderLocalObject *obj,
                                                     GBinderRemoteRequest *req,
                                                     guint code, guint flags,
                                                     int *status, void *user_data)
{
	GBinderLocalReply *reply;
	GBinderReader reader;
	const gnss_binder_callbacks *cb = &g_aidl.callbacks;

	(void) flags;
	(void) user_data;

	if (gnss_aidl_callback_common(obj, req, code, GNSS_AIDL_CALLBACK_IFACE,
	                              status, &reply))
		return reply;

	gbinder_remote_request_init_reader(req, &reader);

	switch (code) {
	case GNSS_AIDL_CB_SET_CAPABILITIES: {
		/* The low bits are those of @1.0, which gps.c checks. */
		gint32 capabilities = 0;

		if (gbinder_reader_read_int32(&reader, &capabilities) &&
		    cb->set_capabilities_cb)
			cb->set_capabilities_cb((uint32_t) capabilities, g_aidl.user_data);
		break;
	}
	case GNSS_AIDL_CB_STATUS: {
		/* GnssStatusValue is numbered as in @1.0. */
		gint32 value = 0;

		if (gbinder_reader_read_int32(&reader, &value) && cb->status_cb)
			cb->status_cb((uint16_t) value, g_aidl.user_data);
		break;
	}
	case GNSS_AIDL_CB_SV_STATUS: {
		gnss_binder_sv_status sv;

		if (gnss_aidl_read_sv_list(&reader, &sv) && cb->sv_status_cb)
			cb->sv_status_cb(&sv, g_aidl.user_data);
		break;
	}
	case GNSS_AIDL_CB_LOCATION: {
		gnss_binder_location location;

		if (gnss_aidl_read_location(&reader, &location) && cb->location_cb)
			cb->location_cb(&location, g_aidl.user_data);
		break;
	}
	case GNSS_AIDL_CB_NMEA:
		gnss_aidl_dispatch_nmea(&reader);
		break;
	case GNSS_AIDL_CB_ACQUIRE_WAKELOCK:
		if (cb->acquire_wakelock_cb)
			cb->acquire_wakelock_cb(g_aidl.user_data);
		break;
	case GNSS_AIDL_CB_RELEASE_WAKELOCK:
		if (cb->release_wakelock_cb)
			cb->release_wakelock_cb(g_aidl.user_data);
		break;
	case GNSS_AIDL_CB_SET_SYSTEM_INFO:
		gnss_aidl_log_system_info(&reader);
		break;
	case GNSS_AIDL_CB_REQUEST_TIME:
		if (cb->request_utc_time_cb)
			cb->request_utc_time_cb(g_aidl.user_data);
		break;
	case GNSS_AIDL_CB_REQUEST_LOCATION:
		/* A request for a network location to aid the fix; nyx has no
		 * way to pass it on. */
		nyx_debug("GNSS HAL asked for a network location");
		break;
	case GNSS_AIDL_CB_SET_SIGNAL_TYPE_CAPABILITIES:
		break;
	default:
		nyx_debug("Unhandled IGnssCallback transaction %u", code);
		break;
	}

	return gnss_aidl_reply_ok(obj);
}

static GBinderLocalReply *gnss_aidl_agnss_callback_handler(GBinderLocalObject *obj,
                                                           GBinderRemoteRequest *req,
                                                           guint code, guint flags,
                                                           int *status,
                                                           void *user_data)
{
	GBinderLocalReply *reply;
	GBinderReader reader;
	gint32 type = 0, st = 0;

	(void) flags;
	(void) user_data;

	if (gnss_aidl_callback_common(obj, req, code, GNSS_AIDL_AGNSS_CALLBACK_IFACE,
	                              status, &reply))
		return reply;

	gbinder_remote_request_init_reader(req, &reader);

	/* AGnssType and AGnssStatusValue are numbered as in @1.0; no address. */
	if (code == GNSS_AIDL_AGNSS_CB_STATUS &&
	    gbinder_reader_read_int32(&reader, &type) &&
	    gbinder_reader_read_int32(&reader, &st) &&
	    g_aidl.callbacks.agnss_status_cb)
		g_aidl.callbacks.agnss_status_cb((uint16_t) type, (uint16_t) st, 0,
		                                 g_aidl.user_data);

	return gnss_aidl_reply_ok(obj);
}

static GBinderLocalReply *gnss_aidl_ril_callback_handler(GBinderLocalObject *obj,
                                                         GBinderRemoteRequest *req,
                                                         guint code, guint flags,
                                                         int *status,
                                                         void *user_data)
{
	GBinderLocalReply *reply;
	GBinderReader reader;
	gint32 flag = 0;

	(void) flags;
	(void) user_data;

	if (gnss_aidl_callback_common(obj, req, code, GNSS_AIDL_RIL_CALLBACK_IFACE,
	                              status, &reply))
		return reply;

	gbinder_remote_request_init_reader(req, &reader);

	if (code == GNSS_AIDL_RIL_CB_REQUEST_SET_ID) {
		if (gbinder_reader_read_int32(&reader, &flag) &&
		    g_aidl.callbacks.ril_request_set_id_cb)
			g_aidl.callbacks.ril_request_set_id_cb((uint32_t) flag,
			                                       g_aidl.user_data);
	} else if (code == GNSS_AIDL_RIL_CB_REQUEST_REF_LOC) {
		if (g_aidl.callbacks.ril_request_ref_loc_cb)
			g_aidl.callbacks.ril_request_ref_loc_cb(g_aidl.user_data);
	}

	return gnss_aidl_reply_ok(obj);
}

static GBinderLocalReply *gnss_aidl_psds_callback_handler(GBinderLocalObject *obj,
                                                          GBinderRemoteRequest *req,
                                                          guint code, guint flags,
                                                          int *status,
                                                          void *user_data)
{
	GBinderLocalReply *reply;

	(void) flags;
	(void) user_data;

	if (gnss_aidl_callback_common(obj, req, code, GNSS_AIDL_PSDS_CALLBACK_IFACE,
	                              status, &reply))
		return reply;

	/*
	 * The PsdsType argument is not passed on: nyx has one kind of
	 * assistance download, and only ever injects LONG_TERM data.
	 */
	if (code == GNSS_AIDL_PSDS_CB_DOWNLOAD_REQUEST &&
	    g_aidl.callbacks.xtra_download_request_cb)
		g_aidl.callbacks.xtra_download_request_cb(g_aidl.user_data);

	return gnss_aidl_reply_ok(obj);
}

static void gnss_aidl_dispatch_geofence_result(GBinderReader *reader, guint code)
{
	const gnss_binder_callbacks *cb = &g_aidl.callbacks;
	gint32 geofence_id = 0, st = 0;

	/* GeofenceStatus values are the NYX_GEOFENCER_* ones, as in @1.0. */
	if (!gbinder_reader_read_int32(reader, &geofence_id) ||
	    !gbinder_reader_read_int32(reader, &st))
		return;

	switch (code) {
	case GNSS_AIDL_GEOFENCE_CB_ADD:
		if (cb->geofence_add_cb)
			cb->geofence_add_cb(geofence_id, st, g_aidl.user_data);
		break;
	case GNSS_AIDL_GEOFENCE_CB_REMOVE:
		if (cb->geofence_remove_cb)
			cb->geofence_remove_cb(geofence_id, st, g_aidl.user_data);
		break;
	case GNSS_AIDL_GEOFENCE_CB_PAUSE:
		if (cb->geofence_pause_cb)
			cb->geofence_pause_cb(geofence_id, st, g_aidl.user_data);
		break;
	case GNSS_AIDL_GEOFENCE_CB_RESUME:
		if (cb->geofence_resume_cb)
			cb->geofence_resume_cb(geofence_id, st, g_aidl.user_data);
		break;
	default:
		break;
	}
}

static GBinderLocalReply *gnss_aidl_geofence_callback_handler(GBinderLocalObject *obj,
                                                              GBinderRemoteRequest *req,
                                                              guint code, guint flags,
                                                              int *status,
                                                              void *user_data)
{
	const gnss_binder_callbacks *cb = &g_aidl.callbacks;
	GBinderLocalReply *reply;
	GBinderReader reader;
	gnss_binder_location location;

	(void) flags;
	(void) user_data;

	if (gnss_aidl_callback_common(obj, req, code,
	                              GNSS_AIDL_GEOFENCE_CALLBACK_IFACE, status,
	                              &reply))
		return reply;

	gbinder_remote_request_init_reader(req, &reader);

	switch (code) {
	case GNSS_AIDL_GEOFENCE_CB_TRANSITION: {
		gint32 geofence_id = 0, transition = 0;
		gint64 timestamp = 0;

		if (gbinder_reader_read_int32(&reader, &geofence_id) &&
		    gnss_aidl_read_location(&reader, &location) &&
		    gbinder_reader_read_int32(&reader, &transition) &&
		    gbinder_reader_read_int64(&reader, &timestamp) &&
		    cb->geofence_transition_cb)
			cb->geofence_transition_cb(geofence_id, &location, transition,
			                           timestamp, g_aidl.user_data);
		break;
	}
	case GNSS_AIDL_GEOFENCE_CB_STATUS: {
		gint32 availability = 0;

		if (gbinder_reader_read_int32(&reader, &availability) &&
		    cb->geofence_status_cb)
			cb->geofence_status_cb(availability,
			                       gnss_aidl_read_location(&reader, &location) ?
			                       &location : NULL,
			                       g_aidl.user_data);
		break;
	}
	case GNSS_AIDL_GEOFENCE_CB_ADD:
	case GNSS_AIDL_GEOFENCE_CB_REMOVE:
	case GNSS_AIDL_GEOFENCE_CB_PAUSE:
	case GNSS_AIDL_GEOFENCE_CB_RESUME:
		gnss_aidl_dispatch_geofence_result(&reader, code);
		break;
	default:
		break;
	}

	return gnss_aidl_reply_ok(obj);
}

static GBinderLocalReply *gnss_aidl_vc_callback_handler(GBinderLocalObject *obj,
                                                        GBinderRemoteRequest *req,
                                                        guint code, guint flags,
                                                        int *status,
                                                        void *user_data)
{
	GBinderLocalReply *reply;
	GBinderReader reader;

	(void) flags;
	(void) user_data;

	if (gnss_aidl_callback_common(obj, req, code, GNSS_AIDL_VC_CALLBACK_IFACE,
	                              status, &reply))
		return reply;

	if (code == GNSS_AIDL_VC_CB_IS_IN_EMERGENCY_SESSION) {
		/*
		 * LuneOS has no emergency call state plumbed to this module, so
		 * answer false rather than claim an emergency session that would
		 * bypass the user's consent. Same answer as the HIDL backend.
		 */
		return gbinder_local_reply_append_bool(gnss_aidl_reply_ok(obj), FALSE);
	}

	if (code == GNSS_AIDL_VC_CB_NFW_NOTIFY) {
		gnss_binder_nfw_notification notification;

		gbinder_remote_request_init_reader(req, &reader);
		if (gnss_aidl_read_nfw_notification(&reader, &notification)) {
			if (g_aidl.callbacks.nfw_notify_cb)
				g_aidl.callbacks.nfw_notify_cb(&notification,
				                               g_aidl.user_data);
			gnss_aidl_nfw_notification_clear(&notification);
		}
	}

	return gnss_aidl_reply_ok(obj);
}

static void gnss_aidl_death_handler(GBinderRemoteObject *obj, void *user_data)
{
	(void) obj;
	(void) user_data;

	/* Only recorded here; see gnss_hidl_death_handler. */
	g_aidl.hal_died = TRUE;

	nyx_error(MSGID_NYX_HYBRIS_GPS_HAL_DIED, 0, "GNSS HAL died");
}

static void gnss_aidl_ext_clear(gnss_aidl_ext *ext)
{
	if (ext->client) {
		gbinder_client_unref(ext->client);
		ext->client = NULL;
	}
	if (ext->callback) {
		gbinder_local_object_drop(ext->callback);
		ext->callback = NULL;
	}
	if (ext->remote) {
		gbinder_remote_object_unref(ext->remote);
		ext->remote = NULL;
	}
}

/*
 * Brings up one extension: ask IGnss for it and, if it has a callback,
 * register ours. Anything short of that is torn down again, so that
 * ext->client is set exactly when the extension can be used.
 */
static void gnss_aidl_setup_extension(gnss_aidl_ext *ext, guint32 get_code,
                                      const char *iface, const char *cb_iface,
                                      GBinderLocalTransactFunc handler,
                                      guint32 set_callback_code)
{
	GBinderReader reader;
	GBinderRemoteReply *reply;
	GBinderLocalRequest *req;

	reply = gnss_aidl_transact(g_aidl.client, get_code,
	                           gbinder_client_new_request(g_aidl.client), &reader);
	if (reply) {
		/* A new reference, or NULL for a HAL without the extension. */
		ext->remote = gbinder_reader_read_object(&reader);
		gbinder_remote_reply_unref(reply);
	}

	if (!ext->remote) {
		nyx_info(MSGID_NYX_HYBRIS_GPS_NO_EXTENSION, 0,
		         "GNSS HAL provides no %s", iface);
		return;
	}

	ext->client = gbinder_client_new(ext->remote, iface);
	if (!ext->client) {
		gnss_aidl_ext_clear(ext);
		return;
	}

	if (!cb_iface)
		return;

	ext->callback = gbinder_servicemanager_new_local_object(g_aidl.sm, cb_iface,
	                                                        handler, NULL);
	if (!ext->callback) {
		gnss_aidl_ext_clear(ext);
		return;
	}
	gbinder_local_object_set_stability(ext->callback, GBINDER_STABILITY_VINTF);

	req = gbinder_client_new_request(ext->client);
	gbinder_local_request_append_local_object(req, ext->callback);

	if (!gnss_aidl_call(ext->client, set_callback_code, req)) {
		nyx_warn(MSGID_NYX_HYBRIS_GPS_SET_CALLBACK_ERR, 0,
		         "%s refused our callback; not using it", iface);
		gnss_aidl_ext_clear(ext);
	}
}

static void gnss_aidl_setup_extensions(void)
{
	gnss_aidl_setup_extension(&g_aidl.agnss, GNSS_AIDL_TX_GET_EXTENSION_AGNSS,
	                          GNSS_AIDL_AGNSS_IFACE,
	                          GNSS_AIDL_AGNSS_CALLBACK_IFACE,
	                          gnss_aidl_agnss_callback_handler,
	                          GNSS_AIDL_AGNSS_TX_SET_CALLBACK);

	gnss_aidl_setup_extension(&g_aidl.ril, GNSS_AIDL_TX_GET_EXTENSION_AGNSS_RIL,
	                          GNSS_AIDL_RIL_IFACE, GNSS_AIDL_RIL_CALLBACK_IFACE,
	                          gnss_aidl_ril_callback_handler,
	                          GNSS_AIDL_RIL_TX_SET_CALLBACK);

	gnss_aidl_setup_extension(&g_aidl.psds, GNSS_AIDL_TX_GET_EXTENSION_PSDS,
	                          GNSS_AIDL_PSDS_IFACE, GNSS_AIDL_PSDS_CALLBACK_IFACE,
	                          gnss_aidl_psds_callback_handler,
	                          GNSS_AIDL_PSDS_TX_SET_CALLBACK);

	gnss_aidl_setup_extension(&g_aidl.geofence,
	                          GNSS_AIDL_TX_GET_EXTENSION_GEOFENCE,
	                          GNSS_AIDL_GEOFENCE_IFACE,
	                          GNSS_AIDL_GEOFENCE_CALLBACK_IFACE,
	                          gnss_aidl_geofence_callback_handler,
	                          GNSS_AIDL_GEOFENCE_TX_SET_CALLBACK);

	gnss_aidl_setup_extension(&g_aidl.vc,
	                          GNSS_AIDL_TX_GET_EXTENSION_VISIBILITY_CONTROL,
	                          GNSS_AIDL_VC_IFACE, GNSS_AIDL_VC_CALLBACK_IFACE,
	                          gnss_aidl_vc_callback_handler,
	                          GNSS_AIDL_VC_TX_SET_CALLBACK);

	/* Setters and a getter only, no callback. */
	gnss_aidl_setup_extension(&g_aidl.config,
	                          GNSS_AIDL_TX_GET_EXTENSION_CONFIGURATION,
	                          GNSS_AIDL_CONFIG_IFACE, NULL, NULL, 0);

	gnss_aidl_setup_extension(&g_aidl.debug, GNSS_AIDL_TX_GET_EXTENSION_DEBUG,
	                          GNSS_AIDL_DEBUG_IFACE, NULL, NULL, 0);
}

/*
 * Registered at init and again before every start, for the reason given at
 * gnss_hidl_register_callback: on MediaTek the HAL hands the callback to
 * mnld, which does not keep it across sessions.
 */
static bool gnss_aidl_register_callback(void)
{
	GBinderLocalRequest *req;

	if (!g_aidl.client || !g_aidl.callback_object)
		return false;

	req = gbinder_client_new_request(g_aidl.client);
	gbinder_local_request_append_local_object(req, g_aidl.callback_object);

	return gnss_aidl_call(g_aidl.client, GNSS_AIDL_TX_SET_CALLBACK, req);
}

static void gnss_aidl_cleanup(void)
{
	/* Callbacks first, so one already on its way dispatches nothing. */
	memset(&g_aidl.callbacks, 0, sizeof(g_aidl.callbacks));
	g_aidl.user_data = NULL;

	/* A dead HAL cannot be told to close; the call would only fail. */
	if (g_aidl.client && !g_aidl.hal_died)
		gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_CLOSE);
	g_aidl.hal_died = FALSE;

	gnss_aidl_ext_clear(&g_aidl.agnss);
	gnss_aidl_ext_clear(&g_aidl.ril);
	gnss_aidl_ext_clear(&g_aidl.psds);
	gnss_aidl_ext_clear(&g_aidl.geofence);
	gnss_aidl_ext_clear(&g_aidl.config);
	gnss_aidl_ext_clear(&g_aidl.debug);
	gnss_aidl_ext_clear(&g_aidl.vc);

	if (g_aidl.client) {
		gbinder_client_unref(g_aidl.client);
		g_aidl.client = NULL;
	}
	if (g_aidl.callback_object) {
		gbinder_local_object_drop(g_aidl.callback_object);
		g_aidl.callback_object = NULL;
	}
	if (g_aidl.remote) {
		if (g_aidl.death_id) {
			gbinder_remote_object_remove_handler(g_aidl.remote, g_aidl.death_id);
			g_aidl.death_id = 0;
		}
		gbinder_remote_object_unref(g_aidl.remote);
		g_aidl.remote = NULL;
	}
	if (g_aidl.sm) {
		gbinder_servicemanager_unref(g_aidl.sm);
		g_aidl.sm = NULL;
	}

	g_free(g_aidl.net_apn);
	g_aidl.net_apn = NULL;
	g_aidl.net_connected = FALSE;
	g_aidl.net_type = 0;
	g_aidl.net_roaming = FALSE;

	g_aidl.hal_version = 0;
	g_aidl.provider_name[0] = '\0';
}

static bool gnss_aidl_init(const gnss_binder_callbacks *callbacks, void *user_data)
{
	GBinderRemoteObject *remote;
	int status = 0;

	if (!callbacks)
		return false;

	if (g_aidl.hal_died)
		gnss_aidl_cleanup();

	if (g_aidl.client) {
		g_aidl.callbacks = *callbacks;
		g_aidl.user_data = user_data;

		if (!gnss_aidl_register_callback())
			nyx_warn(MSGID_NYX_HYBRIS_GPS_SET_CALLBACK_ERR, 0,
			         "Could not re-register the GNSS callback with %s",
			         g_aidl.provider_name);
		return true;
	}

	g_aidl.callbacks = *callbacks;
	g_aidl.user_data = user_data;

	g_aidl.sm = gbinder_servicemanager_new(GNSS_AIDL_DEVICE);
	if (!g_aidl.sm) {
		nyx_info(MSGID_NYX_HYBRIS_GPS_NO_SERVICEMANAGER, 0,
		         "Failed to open " GNSS_AIDL_DEVICE);
		gnss_aidl_cleanup();
		return false;
	}

	/* An autoreleased reference. */
	remote = gbinder_servicemanager_get_service_sync(g_aidl.sm,
	                                                 GNSS_AIDL_INSTANCE, &status);
	if (!remote) {
		nyx_info(MSGID_NYX_HYBRIS_GPS_NO_HAL, 0,
		         "No AIDL " GNSS_AIDL_INSTANCE " on " GNSS_AIDL_DEVICE);
		gnss_aidl_cleanup();
		return false;
	}
	g_aidl.remote = gbinder_remote_object_ref(remote);

	g_aidl.client = gbinder_client_new(g_aidl.remote, GNSS_AIDL_IFACE);
	if (!g_aidl.client) {
		nyx_error(MSGID_NYX_HYBRIS_GPS_NO_HAL, 0, "Failed to create GNSS client");
		gnss_aidl_cleanup();
		return false;
	}

	if (!gnss_aidl_get_interface_version(&g_aidl.hal_version) ||
	    g_aidl.hal_version < GNSS_AIDL_MIN_HAL_VERSION) {
		nyx_info(MSGID_NYX_HYBRIS_GPS_NO_HAL, 0,
		         GNSS_AIDL_INSTANCE " is version %d; this needs %d or later",
		         g_aidl.hal_version, GNSS_AIDL_MIN_HAL_VERSION);
		gnss_aidl_cleanup();
		return false;
	}

	g_snprintf(g_aidl.provider_name, sizeof(g_aidl.provider_name),
	           GNSS_AIDL_INSTANCE " (AIDL version %d)", g_aidl.hal_version);

	g_aidl.death_id = gbinder_remote_object_add_death_handler(g_aidl.remote,
	                                                          gnss_aidl_death_handler,
	                                                          NULL);

	g_aidl.callback_object =
		gbinder_servicemanager_new_local_object(g_aidl.sm,
		                                        GNSS_AIDL_CALLBACK_IFACE,
		                                        gnss_aidl_callback_handler,
		                                        NULL);
	if (!g_aidl.callback_object) {
		nyx_error(MSGID_NYX_HYBRIS_GPS_NO_HAL, 0,
		          "Failed to create GNSS callback object");
		gnss_aidl_cleanup();
		return false;
	}
	gbinder_local_object_set_stability(g_aidl.callback_object,
	                                   GBINDER_STABILITY_VINTF);

	if (!gnss_aidl_register_callback()) {
		nyx_error(MSGID_NYX_HYBRIS_GPS_SET_CALLBACK_ERR, 0,
		          "GNSS setCallback was rejected by %s", g_aidl.provider_name);
		gnss_aidl_cleanup();
		return false;
	}

	gnss_aidl_setup_extensions();

	nyx_info(MSGID_NYX_HYBRIS_GPS_HAL_FOUND, 0, "Using GNSS HAL %s",
	         g_aidl.provider_name);
	return true;
}

static bool gnss_aidl_start(void)
{
	if (!g_aidl.client)
		return false;

	if (!gnss_aidl_register_callback())
		nyx_warn(MSGID_NYX_HYBRIS_GPS_SET_CALLBACK_ERR, 0,
		         "Could not re-register the GNSS callback with %s before start",
		         g_aidl.provider_name);

	/*
	 * Since version 2 the HAL reports satellites and NMEA only between
	 * startSvStatus/startNmea and their stop calls. Asked for before start
	 * so the first fix's reports are not dropped. Failing them costs those
	 * reports but not the fix, so start goes ahead regardless.
	 */
	gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_START_SV_STATUS);
	gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_START_NMEA);

	return gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_START);
}

static bool gnss_aidl_stop(void)
{
	bool ok;

	if (!g_aidl.client)
		return false;

	ok = gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_STOP);
	gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_STOP_SV_STATUS);
	gnss_aidl_call_empty(g_aidl.client, GNSS_AIDL_TX_STOP_NMEA);
	return ok;
}

static bool gnss_aidl_set_position_mode(uint32_t mode, uint32_t recurrence,
                                        uint32_t min_interval_ms,
                                        uint32_t preferred_accuracy_m,
                                        uint32_t preferred_time_ms)
{
	GBinderLocalRequest *req;
	GBinderWriter writer;

	if (!g_aidl.client)
		return false;

	/*
	 * GnssPositionMode and GnssPositionRecurrence are numbered as in @1.0.
	 * lowPowerMode is a duty-cycling hint nyx has no way to ask for.
	 */
	req = gbinder_client_new_request(g_aidl.client);
	gbinder_local_request_init_writer(req, &writer);
	gnss_aidl_write_position_mode(&writer, (gint32) mode, (gint32) recurrence,
	                              (gint32) min_interval_ms,
	                              (gint32) preferred_accuracy_m,
	                              (gint32) preferred_time_ms, false);

	return gnss_aidl_call(g_aidl.client, GNSS_AIDL_TX_SET_POSITION_MODE, req);
}

static bool gnss_aidl_inject_time(int64_t time_ms, int64_t time_reference_ms,
                                  int32_t uncertainty_ms)
{
	GBinderLocalRequest *req;

	if (!g_aidl.client)
		return false;

	req = gbinder_client_new_request(g_aidl.client);
	gbinder_local_request_append_int64(req, time_ms);
	gbinder_local_request_append_int64(req, time_reference_ms);
	gbinder_local_request_append_int32(req, uncertainty_ms);

	return gnss_aidl_call(g_aidl.client, GNSS_AIDL_TX_INJECT_TIME, req);
}

/* Android's elapsedRealtimeNanos() is CLOCK_BOOTTIME. -1 if unavailable. */
static int64_t gnss_aidl_elapsed_realtime_ns(void)
{
	struct timespec ts;

	if (clock_gettime(CLOCK_BOOTTIME, &ts) != 0)
		return -1;

	return (int64_t) ts.tv_sec * 1000000000LL + (int64_t) ts.tv_nsec;
}

static bool gnss_aidl_inject_location(double latitude, double longitude,
                                      float accuracy_m)
{
	GBinderLocalRequest *req;
	GBinderWriter writer;

	if (!g_aidl.client)
		return false;

	req = gbinder_client_new_request(g_aidl.client);
	gbinder_local_request_init_writer(req, &writer);
	gnss_aidl_write_location(&writer, latitude, longitude, accuracy_m,
	                         g_get_real_time() / 1000,
	                         gnss_aidl_elapsed_realtime_ns());

	return gnss_aidl_call(g_aidl.client, GNSS_AIDL_TX_INJECT_LOCATION, req);
}

static void gnss_aidl_delete_aiding_data(uint32_t flags)
{
	/* GnssAidingData is a bit set with the values of @1.0. */
	gnss_aidl_call_int(g_aidl.client, GNSS_AIDL_TX_DELETE_AIDING_DATA,
	                   (gint32) flags);
}

static bool gnss_aidl_agnss_available(void)
{
	return g_aidl.agnss.client != NULL;
}

static bool gnss_aidl_agnss_set_server(uint16_t type, const char *hostname, int port)
{
	GBinderLocalRequest *req;

	if (!g_aidl.agnss.client || !hostname)
		return false;

	/*
	 * As in the HIDL backend: a SUPL server means SUPL is wanted, so set a
	 * version and mode the HAL would otherwise default to SUPL 1.0 for.
	 * Failures are logged and otherwise ignored.
	 */
	gnss_aidl_call_int(g_aidl.config.client, GNSS_AIDL_CONFIG_TX_SET_SUPL_VERSION,
	                   GNSS_AIDL_SUPL_VERSION_2_0);
	gnss_aidl_call_int(g_aidl.config.client, GNSS_AIDL_CONFIG_TX_SET_SUPL_MODE,
	                   GNSS_AIDL_SUPL_MODE_MSB | GNSS_AIDL_SUPL_MODE_MSA);

	req = gbinder_client_new_request(g_aidl.agnss.client);
	gbinder_local_request_append_int32(req, type);
	gbinder_local_request_append_string16(req, hostname);
	gbinder_local_request_append_int32(req, port);

	return gnss_aidl_call(g_aidl.agnss.client, GNSS_AIDL_AGNSS_TX_SET_SERVER, req);
}

static bool gnss_aidl_agnss_data_conn_open(const char *apn, int16_t bearer_type)
{
	GBinderLocalRequest *req;

	if (!g_aidl.agnss.client || !apn)
		return false;

	/*
	 * networkHandle 0 is NETWORK_UNSPECIFIED: nyx names an APN, never a
	 * network. ApnIpType is numbered as in @1.0.
	 */
	req = gbinder_client_new_request(g_aidl.agnss.client);
	gbinder_local_request_append_int64(req, 0);
	gbinder_local_request_append_string16(req, apn);
	gbinder_local_request_append_int32(req, bearer_type);

	return gnss_aidl_call(g_aidl.agnss.client, GNSS_AIDL_AGNSS_TX_DATA_CONN_OPEN,
	                      req);
}

static bool gnss_aidl_agnss_data_conn_closed(void)
{
	return gnss_aidl_call_empty(g_aidl.agnss.client,
	                            GNSS_AIDL_AGNSS_TX_DATA_CONN_CLOSED);
}

static bool gnss_aidl_agnss_data_conn_failed(void)
{
	return gnss_aidl_call_empty(g_aidl.agnss.client,
	                            GNSS_AIDL_AGNSS_TX_DATA_CONN_FAILED);
}

static bool gnss_aidl_ril_available(void)
{
	return g_aidl.ril.client != NULL;
}

static bool gnss_aidl_ril_set_ref_location(uint16_t type, uint16_t mcc,
                                           uint16_t mnc, uint16_t lac,
                                           uint32_t cid)
{
	GBinderLocalRequest *req;
	GBinderWriter writer;

	if (!g_aidl.ril.client)
		return false;

	req = gbinder_client_new_request(g_aidl.ril.client);
	gbinder_local_request_init_writer(req, &writer);
	gnss_aidl_write_ref_location(&writer, type, mcc, mnc, lac, cid);

	return gnss_aidl_call(g_aidl.ril.client, GNSS_AIDL_RIL_TX_SET_REF_LOCATION,
	                      req);
}

static bool gnss_aidl_ril_set_set_id(uint16_t type, const char *set_id)
{
	GBinderLocalRequest *req;

	if (!g_aidl.ril.client)
		return false;

	req = gbinder_client_new_request(g_aidl.ril.client);
	gbinder_local_request_append_int32(req, type);
	gbinder_local_request_append_string16(req, set_id ? set_id : "");

	return gnss_aidl_call(g_aidl.ril.client, GNSS_AIDL_RIL_TX_SET_SET_ID, req);
}

static bool gnss_aidl_send_network_state(void)
{
	GBinderLocalRequest *req;
	GBinderWriter writer;

	if (!g_aidl.ril.client)
		return false;

	/*
	 * nyx has no network handles. Each network type gets its own fixed,
	 * nonzero one, so that a HAL keeping track of networks by handle sees a
	 * disconnect for the same network that connected.
	 */
	req = gbinder_client_new_request(g_aidl.ril.client);
	gbinder_local_request_init_writer(req, &writer);
	gnss_aidl_write_network_attributes(&writer, (int64_t) g_aidl.net_type + 1,
	                                   g_aidl.net_connected,
	                                   gnss_aidl_network_capabilities(g_aidl.net_type,
	                                                                  g_aidl.net_roaming),
	                                   g_aidl.net_apn);

	return gnss_aidl_call(g_aidl.ril.client,
	                      GNSS_AIDL_RIL_TX_UPDATE_NETWORK_STATE, req);
}

static bool gnss_aidl_ril_update_network_state(bool connected, int type,
                                               bool roaming)
{
	if (!g_aidl.ril.client)
		return false;

	g_aidl.net_connected = connected;
	g_aidl.net_type = type < 0 ? 0 : type;
	g_aidl.net_roaming = roaming;

	return gnss_aidl_send_network_state();
}

static bool gnss_aidl_ril_update_network_availability(bool available,
                                                      const char *apn)
{
	if (!g_aidl.ril.client)
		return false;

	g_aidl.net_connected = available;
	g_free(g_aidl.net_apn);
	g_aidl.net_apn = g_strdup(apn);

	return gnss_aidl_send_network_state();
}

static bool gnss_aidl_xtra_available(void)
{
	return g_aidl.psds.client != NULL;
}

static bool gnss_aidl_xtra_inject_data(const char *data, int length)
{
	GBinderLocalRequest *req;
	GBinderWriter writer;

	if (!g_aidl.psds.client || !data || length <= 0)
		return false;

	/* byte[]: binary as it is, unlike the hidl_string XTRA took. */
	req = gbinder_client_new_request(g_aidl.psds.client);
	gbinder_local_request_init_writer(req, &writer);
	gbinder_writer_append_int32(&writer, GNSS_AIDL_PSDS_TYPE_LONG_TERM);
	gbinder_writer_append_byte_array(&writer, data, length);

	return gnss_aidl_call(g_aidl.psds.client, GNSS_AIDL_PSDS_TX_INJECT_PSDS_DATA,
	                      req);
}

static bool gnss_aidl_ni_available(void)
{
	return false;
}

static bool gnss_aidl_ni_respond(int32_t notification_id, int32_t user_response)
{
	(void) notification_id;
	(void) user_response;
	return false;
}

static bool gnss_aidl_geofence_available(void)
{
	return g_aidl.geofence.client != NULL;
}

static bool gnss_aidl_geofence_add(int32_t geofence_id, double latitude,
                                   double longitude, double radius_meters,
                                   int32_t last_transition,
                                   int32_t monitor_transitions,
                                   int32_t notification_responsiveness_ms,
                                   int32_t unknown_timer_ms)
{
	GBinderLocalRequest *req;

	if (!g_aidl.geofence.client)
		return false;

	req = gbinder_client_new_request(g_aidl.geofence.client);
	gbinder_local_request_append_int32(req, geofence_id);
	gbinder_local_request_append_double(req, latitude);
	gbinder_local_request_append_double(req, longitude);
	gbinder_local_request_append_double(req, radius_meters);
	gbinder_local_request_append_int32(req, last_transition);
	gbinder_local_request_append_int32(req, monitor_transitions);
	gbinder_local_request_append_int32(req, notification_responsiveness_ms);
	gbinder_local_request_append_int32(req, unknown_timer_ms);

	/* The outcome arrives on gnssGeofenceAddCb. */
	return gnss_aidl_call(g_aidl.geofence.client, GNSS_AIDL_GEOFENCE_TX_ADD, req);
}

static bool gnss_aidl_geofence_remove(int32_t geofence_id)
{
	return gnss_aidl_call_int(g_aidl.geofence.client,
	                          GNSS_AIDL_GEOFENCE_TX_REMOVE, geofence_id);
}

static bool gnss_aidl_geofence_pause(int32_t geofence_id)
{
	return gnss_aidl_call_int(g_aidl.geofence.client,
	                          GNSS_AIDL_GEOFENCE_TX_PAUSE, geofence_id);
}

static bool gnss_aidl_geofence_resume(int32_t geofence_id,
                                      int32_t monitor_transitions)
{
	GBinderLocalRequest *req;

	if (!g_aidl.geofence.client)
		return false;

	req = gbinder_client_new_request(g_aidl.geofence.client);
	gbinder_local_request_append_int32(req, geofence_id);
	gbinder_local_request_append_int32(req, monitor_transitions);

	return gnss_aidl_call(g_aidl.geofence.client, GNSS_AIDL_GEOFENCE_TX_RESUME,
	                      req);
}

static bool gnss_aidl_debug_available(void)
{
	return g_aidl.debug.client != NULL;
}

static bool gnss_aidl_get_debug_data(char *dest, size_t dest_len)
{
	GBinderReader reader;
	GBinderRemoteReply *reply;
	bool ok;

	if (!g_aidl.debug.client || !dest || dest_len == 0)
		return false;

	reply = gnss_aidl_transact(g_aidl.debug.client,
	                           GNSS_AIDL_DEBUG_TX_GET_DEBUG_DATA,
	                           gbinder_client_new_request(g_aidl.debug.client),
	                           &reader);
	if (!reply)
		return false;

	ok = gnss_aidl_format_debug_data(&reader, dest, dest_len);
	gbinder_remote_reply_unref(reply);
	return ok;
}

static bool gnss_aidl_nfw_available(void)
{
	return g_aidl.vc.client != NULL;
}

static const char *gnss_aidl_provider_name(void)
{
	return g_aidl.client ? g_aidl.provider_name : NULL;
}

const gnss_backend gnss_backend_aidl = {
	.name = "AIDL",
	.init = gnss_aidl_init,
	.start = gnss_aidl_start,
	.stop = gnss_aidl_stop,
	.cleanup = gnss_aidl_cleanup,
	.set_position_mode = gnss_aidl_set_position_mode,
	.inject_time = gnss_aidl_inject_time,
	.inject_location = gnss_aidl_inject_location,
	.delete_aiding_data = gnss_aidl_delete_aiding_data,
	.agnss_available = gnss_aidl_agnss_available,
	.agnss_set_server = gnss_aidl_agnss_set_server,
	.agnss_data_conn_open = gnss_aidl_agnss_data_conn_open,
	.agnss_data_conn_closed = gnss_aidl_agnss_data_conn_closed,
	.agnss_data_conn_failed = gnss_aidl_agnss_data_conn_failed,
	.ril_available = gnss_aidl_ril_available,
	.ril_set_ref_location = gnss_aidl_ril_set_ref_location,
	.ril_set_set_id = gnss_aidl_ril_set_set_id,
	.ril_update_network_state = gnss_aidl_ril_update_network_state,
	.ril_update_network_availability = gnss_aidl_ril_update_network_availability,
	.xtra_available = gnss_aidl_xtra_available,
	.xtra_inject_data = gnss_aidl_xtra_inject_data,
	.ni_available = gnss_aidl_ni_available,
	.ni_respond = gnss_aidl_ni_respond,
	.geofence_available = gnss_aidl_geofence_available,
	.geofence_add = gnss_aidl_geofence_add,
	.geofence_remove = gnss_aidl_geofence_remove,
	.geofence_pause = gnss_aidl_geofence_pause,
	.geofence_resume = gnss_aidl_geofence_resume,
	.debug_available = gnss_aidl_debug_available,
	.get_debug_data = gnss_aidl_get_debug_data,
	.nfw_available = gnss_aidl_nfw_available,
	.provider_name = gnss_aidl_provider_name
};
