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
 * The libgbinder reader and writer calls gnss_aidl_parcel.c makes, over a
 * plain byte buffer. They follow libgbinder 1.1.55 (src/gbinder_reader.c and
 * src/gbinder_writer.c): little-endian values in 4-byte slots, int64 and
 * double in 8, bool written as one byte padded to 4 and read as a nonzero
 * uint32, String16 as a length in UTF-16 units (-1 for null) followed by the
 * units, a NUL unit and padding to 4 (an empty string padded with 0xffff),
 * and a parcelable as a non-null flag (0 for null) and a size that counts
 * itself.
 */

#ifndef _FAKE_GBINDER_H_
#define _FAKE_GBINDER_H_

#include <gbinder.h>

/* A reader over [data, data + size). The buffer must outlive the reader. */
void fake_reader_init(GBinderReader *reader, const void *data, gsize size);
gsize fake_reader_remaining(GBinderReader *reader);

/* A writer that appends to bytes. */
void fake_writer_init(GBinderWriter *writer, GByteArray *bytes);

#endif /* _FAKE_GBINDER_H_ */
