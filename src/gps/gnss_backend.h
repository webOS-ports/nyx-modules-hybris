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
 * One way of reaching the GNSS HAL. gnss_binder.c picks a backend at init and
 * forwards every gnss_binder_* call to it, so each member here has the meaning
 * of the gnss_binder_* function of the same name.
 *
 * init() reports a HAL it cannot find with nyx_info, not nyx_error: on most
 * devices one of the two backends finds nothing, and gnss_binder.c reports
 * the case where neither does.
 */

#ifndef _GNSS_BACKEND_H_
#define _GNSS_BACKEND_H_

#include "gnss_binder.h"

G_BEGIN_DECLS

typedef struct {
	const char *name;

	bool (*init)(const gnss_binder_callbacks *callbacks, void *user_data);
	bool (*start)(void);
	bool (*stop)(void);
	void (*cleanup)(void);

	bool (*set_position_mode)(uint32_t mode, uint32_t recurrence,
	                          uint32_t min_interval_ms,
	                          uint32_t preferred_accuracy_m,
	                          uint32_t preferred_time_ms);
	bool (*inject_time)(int64_t time_ms, int64_t time_reference_ms,
	                    int32_t uncertainty_ms);
	bool (*inject_location)(double latitude, double longitude, float accuracy_m);
	void (*delete_aiding_data)(uint32_t flags);

	bool (*agnss_available)(void);
	bool (*agnss_set_server)(uint16_t type, const char *hostname, int port);
	bool (*agnss_data_conn_open)(const char *apn, int16_t bearer_type);
	bool (*agnss_data_conn_closed)(void);
	bool (*agnss_data_conn_failed)(void);

	bool (*ril_available)(void);
	bool (*ril_set_ref_location)(uint16_t type, uint16_t mcc, uint16_t mnc,
	                             uint16_t lac, uint32_t cid);
	bool (*ril_set_set_id)(uint16_t type, const char *set_id);
	bool (*ril_update_network_state)(bool connected, int type, bool roaming);
	bool (*ril_update_network_availability)(bool available, const char *apn);

	bool (*xtra_available)(void);
	bool (*xtra_inject_data)(const char *data, int length);

	bool (*ni_available)(void);
	bool (*ni_respond)(int32_t notification_id, int32_t user_response);

	bool (*geofence_available)(void);
	bool (*geofence_add)(int32_t geofence_id, double latitude, double longitude,
	                     double radius_meters, int32_t last_transition,
	                     int32_t monitor_transitions,
	                     int32_t notification_responsiveness_ms,
	                     int32_t unknown_timer_ms);
	bool (*geofence_remove)(int32_t geofence_id);
	bool (*geofence_pause)(int32_t geofence_id);
	bool (*geofence_resume)(int32_t geofence_id, int32_t monitor_transitions);

	bool (*debug_available)(void);
	bool (*get_debug_data)(char *dest, size_t dest_len);

	bool (*nfw_available)(void);

	const char *(*provider_name)(void);
} gnss_backend;

/* android.hardware.gnss@1.0 to @2.1 on /dev/hwbinder: gnss_hidl.c */
extern const gnss_backend gnss_backend_hidl;

/* android.hardware.gnss AIDL, version 2 or later, on /dev/binder: gnss_aidl.c */
extern const gnss_backend gnss_backend_aidl;

G_END_DECLS

#endif /* _GNSS_BACKEND_H_ */
