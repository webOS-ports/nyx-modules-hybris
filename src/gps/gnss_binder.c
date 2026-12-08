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
 * Picks the GNSS HAL transport and forwards gnss_binder.h to it.
 *
 * Vendors ship GNSS either as HIDL (android.hardware.gnss@1.0 to @2.1, on
 * /dev/hwbinder) or as AIDL (android.hardware.gnss, on /dev/binder; version 2,
 * the first with start and stop, came with Android 13). Which one a device
 * has is a property of its vendor image, so it is found out at runtime.
 *
 * HIDL is tried first: every device this module worked on before the AIDL
 * backend existed has a HIDL GNSS HAL, and trying it first keeps them on that
 * code even if their vendor image also has an AIDL HAL. AIDL is the fallback
 * for vendors that ship only AIDL, such as the Moto G06's.
 */

#include "gnss_backend.h"

#include <nyx/module/nyx_log.h>

#include "msgid.h"

static const gnss_backend *const gnss_backends[] = {
	&gnss_backend_hidl,
	&gnss_backend_aidl
};

static const gnss_backend *g_backend;

bool gnss_binder_init(const gnss_binder_callbacks *callbacks, void *user_data)
{
	gsize i;

	if (!callbacks)
		return false;

	/*
	 * A backend already in use handles re-init itself, including binding
	 * again after its HAL died. Only if that fails are the others tried.
	 */
	if (g_backend) {
		if (g_backend->init(callbacks, user_data))
			return true;

		g_backend = NULL;
	}

	for (i = 0; i < G_N_ELEMENTS(gnss_backends); i++) {
		/* The backend logs which HAL it bound. */
		if (gnss_backends[i]->init(callbacks, user_data)) {
			g_backend = gnss_backends[i];
			return true;
		}
	}

	nyx_error(MSGID_NYX_HYBRIS_GPS_NO_HAL, 0,
	          "No GNSS HAL: no android.hardware.gnss@x.y::IGnss/default on "
	          "/dev/hwbinder and no android.hardware.gnss.IGnss/default "
	          "(version 2 or later) on /dev/binder");
	return false;
}

void gnss_binder_cleanup(void)
{
	if (g_backend) {
		g_backend->cleanup();
		g_backend = NULL;
	}
}

bool gnss_binder_start(void)
{
	return g_backend && g_backend->start();
}

bool gnss_binder_stop(void)
{
	return g_backend && g_backend->stop();
}

bool gnss_binder_set_position_mode(uint32_t mode, uint32_t recurrence,
                                   uint32_t min_interval_ms,
                                   uint32_t preferred_accuracy_m,
                                   uint32_t preferred_time_ms)
{
	return g_backend &&
	       g_backend->set_position_mode(mode, recurrence, min_interval_ms,
	                                    preferred_accuracy_m, preferred_time_ms);
}

bool gnss_binder_inject_time(int64_t time_ms, int64_t time_reference_ms,
                             int32_t uncertainty_ms)
{
	return g_backend &&
	       g_backend->inject_time(time_ms, time_reference_ms, uncertainty_ms);
}

bool gnss_binder_inject_location(double latitude, double longitude,
                                 float accuracy_m)
{
	return g_backend &&
	       g_backend->inject_location(latitude, longitude, accuracy_m);
}

void gnss_binder_delete_aiding_data(uint32_t flags)
{
	if (g_backend)
		g_backend->delete_aiding_data(flags);
}

bool gnss_binder_agnss_available(void)
{
	return g_backend && g_backend->agnss_available();
}

bool gnss_binder_agnss_set_server(uint16_t type, const char *hostname, int port)
{
	return g_backend && g_backend->agnss_set_server(type, hostname, port);
}

bool gnss_binder_agnss_data_conn_open(const char *apn, int16_t bearer_type)
{
	return g_backend && g_backend->agnss_data_conn_open(apn, bearer_type);
}

bool gnss_binder_agnss_data_conn_closed(void)
{
	return g_backend && g_backend->agnss_data_conn_closed();
}

bool gnss_binder_agnss_data_conn_failed(void)
{
	return g_backend && g_backend->agnss_data_conn_failed();
}

bool gnss_binder_ril_available(void)
{
	return g_backend && g_backend->ril_available();
}

bool gnss_binder_ril_set_ref_location(uint16_t type, uint16_t mcc, uint16_t mnc,
                                      uint16_t lac, uint32_t cid)
{
	return g_backend &&
	       g_backend->ril_set_ref_location(type, mcc, mnc, lac, cid);
}

bool gnss_binder_ril_set_set_id(uint16_t type, const char *set_id)
{
	return g_backend && g_backend->ril_set_set_id(type, set_id);
}

bool gnss_binder_ril_update_network_state(bool connected, int type, bool roaming)
{
	return g_backend &&
	       g_backend->ril_update_network_state(connected, type, roaming);
}

bool gnss_binder_ril_update_network_availability(bool available, const char *apn)
{
	return g_backend &&
	       g_backend->ril_update_network_availability(available, apn);
}

bool gnss_binder_xtra_available(void)
{
	return g_backend && g_backend->xtra_available();
}

bool gnss_binder_xtra_inject_data(const char *data, int length)
{
	return g_backend && g_backend->xtra_inject_data(data, length);
}

bool gnss_binder_ni_available(void)
{
	return g_backend && g_backend->ni_available();
}

bool gnss_binder_ni_respond(int32_t notification_id, int32_t user_response)
{
	return g_backend && g_backend->ni_respond(notification_id, user_response);
}

bool gnss_binder_geofence_available(void)
{
	return g_backend && g_backend->geofence_available();
}

bool gnss_binder_geofence_add(int32_t geofence_id, double latitude,
                              double longitude, double radius_meters,
                              int32_t last_transition,
                              int32_t monitor_transitions,
                              int32_t notification_responsiveness_ms,
                              int32_t unknown_timer_ms)
{
	return g_backend &&
	       g_backend->geofence_add(geofence_id, latitude, longitude,
	                               radius_meters, last_transition,
	                               monitor_transitions,
	                               notification_responsiveness_ms,
	                               unknown_timer_ms);
}

bool gnss_binder_geofence_remove(int32_t geofence_id)
{
	return g_backend && g_backend->geofence_remove(geofence_id);
}

bool gnss_binder_geofence_pause(int32_t geofence_id)
{
	return g_backend && g_backend->geofence_pause(geofence_id);
}

bool gnss_binder_geofence_resume(int32_t geofence_id, int32_t monitor_transitions)
{
	return g_backend &&
	       g_backend->geofence_resume(geofence_id, monitor_transitions);
}

bool gnss_binder_debug_available(void)
{
	return g_backend && g_backend->debug_available();
}

bool gnss_binder_get_debug_data(char *dest, size_t dest_len)
{
	return g_backend && g_backend->get_debug_data(dest, dest_len);
}

bool gnss_binder_nfw_available(void)
{
	return g_backend && g_backend->nfw_available();
}

const char *gnss_binder_provider_name(void)
{
	return g_backend ? g_backend->provider_name() : NULL;
}
