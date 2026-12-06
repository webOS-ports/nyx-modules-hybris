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
 * Wire format of the android.hardware.gnss AIDL types that gnss_aidl.c sends
 * and receives, kept apart from the binder plumbing so that the unit tests can
 * drive it with hand-built parcels.
 *
 * Every function here only reads from or writes to the reader or writer it is
 * given; none of them transacts.
 */

#ifndef _GNSS_AIDL_PARCEL_H_
#define _GNSS_AIDL_PARCEL_H_

#include <gbinder.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gnss_binder.h"

G_BEGIN_DECLS

/* GnssLocation.HAS_* */
#define GNSS_AIDL_LOCATION_HAS_LAT_LONG 0x0001
#define GNSS_AIDL_LOCATION_HAS_HORIZONTAL_ACCURACY 0x0010

/* ElapsedRealtime.HAS_TIMESTAMP_NS */
#define GNSS_AIDL_ELAPSED_REALTIME_HAS_TIMESTAMP_NS 0x0001

/* IAGnssRil.NETWORK_CAPABILITY_* */
#define GNSS_AIDL_NETWORK_CAPABILITY_NOT_METERED 0x01
#define GNSS_AIDL_NETWORK_CAPABILITY_NOT_ROAMING 0x02

/* NetworkType.WIFI in IAGnssRil@1.0, and ConnectivityManager.TYPE_WIFI. */
#define GNSS_AIDL_NETWORK_TYPE_WIFI 1

/* GnssLocation: reads the parcelable into the host form. */
bool gnss_aidl_read_location(GBinderReader *reader, gnss_binder_location *out);

/*
 * GnssSvInfo[]: reads up to GNSS_BINDER_MAX_SVS entries. A HAL may report
 * more than that; the rest are not read, which is safe because the array is
 * the last argument of gnssSvStatusCb.
 */
bool gnss_aidl_read_sv_list(GBinderReader *reader, gnss_binder_sv_status *out);

/*
 * IGnssVisibilityControlCallback.NfwNotification. The strings in *out are
 * allocated; release them with gnss_aidl_nfw_notification_clear().
 */
bool gnss_aidl_read_nfw_notification(GBinderReader *reader,
                                     gnss_binder_nfw_notification *out);
void gnss_aidl_nfw_notification_clear(gnss_binder_nfw_notification *notification);

/*
 * IGnssDebug.DebugData, rendered as text in the same shape the HIDL backend
 * produces. Returns false if the position or time could not be read.
 */
bool gnss_aidl_format_debug_data(GBinderReader *reader, char *dest,
                                 size_t dest_len);

/* IGnss.PositionModeOptions */
void gnss_aidl_write_position_mode(GBinderWriter *writer, int32_t mode,
                                   int32_t recurrence, int32_t min_interval_ms,
                                   int32_t preferred_accuracy_m,
                                   int32_t preferred_time_ms,
                                   bool low_power_mode);

/*
 * GnssLocation for injectLocation. accuracy_m <= 0 leaves the accuracy flag
 * clear. elapsed_realtime_ns < 0 leaves ElapsedRealtime empty.
 */
void gnss_aidl_write_location(GBinderWriter *writer, double latitude,
                              double longitude, float accuracy_m,
                              int64_t timestamp_ms, int64_t elapsed_realtime_ns);

/* IAGnssRil.AGnssRefLocation, with the cell id filled in from nyx's fields. */
void gnss_aidl_write_ref_location(GBinderWriter *writer, int32_t type,
                                  int32_t mcc, int32_t mnc, int32_t lac,
                                  int64_t cid);

/* IAGnssRil.NetworkAttributes */
void gnss_aidl_write_network_attributes(GBinderWriter *writer,
                                        int64_t network_handle, bool connected,
                                        int32_t capabilities, const char *apn);

/*
 * NetworkAttributes.capabilities from what nyx passes: Wi-Fi counts as not
 * metered, the way Android treats it by default.
 */
int32_t gnss_aidl_network_capabilities(int type, bool roaming);

G_END_DECLS

#endif /* _GNSS_AIDL_PARCEL_H_ */
