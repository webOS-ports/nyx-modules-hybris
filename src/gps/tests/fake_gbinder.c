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

#include "fake_gbinder.h"

#include <string.h>

/*
 * GBinderReader is opaque storage: d[0] position, d[1] end, and d[2] points
 * at parcelable_tag for a reader that start_parcelable made.
 */
#define READER_POS(r) ((const guint8 *) (r)->d[0])
#define READER_END(r) ((const guint8 *) (r)->d[1])

static const int parcelable_tag;

/* GBinderWriter: d[0] the byte array, d[1] the parcelable size offset. */
#define WRITER_BYTES(w) ((GByteArray *) (w)->d[0])

void fake_reader_init(GBinderReader *reader, const void *data, gsize size)
{
	memset(reader, 0, sizeof(*reader));
	reader->d[0] = data;
	/* Not data + 0 for a NULL data: arithmetic on a null pointer. */
	reader->d[1] = data ? (const guint8 *) data + size : data;
}

gsize fake_reader_remaining(GBinderReader *reader)
{
	return (gsize) (READER_END(reader) - READER_POS(reader));
}

static gboolean fake_read(GBinderReader *reader, void *out, gsize size)
{
	if (fake_reader_remaining(reader) < size)
		return FALSE;

	if (out)
		memcpy(out, READER_POS(reader), size);
	reader->d[0] = READER_POS(reader) + size;
	return TRUE;
}

gboolean gbinder_reader_read_int32(GBinderReader *reader, gint32 *value)
{
	return fake_read(reader, value, 4);
}

gboolean gbinder_reader_read_uint32(GBinderReader *reader, guint32 *value)
{
	return fake_read(reader, value, 4);
}

gboolean gbinder_reader_read_int64(GBinderReader *reader, gint64 *value)
{
	return fake_read(reader, value, 8);
}

gboolean gbinder_reader_read_float(GBinderReader *reader, gfloat *value)
{
	return fake_read(reader, value, 4);
}

gboolean gbinder_reader_read_double(GBinderReader *reader, gdouble *value)
{
	return fake_read(reader, value, 8);
}

gboolean gbinder_reader_read_bool(GBinderReader *reader, gboolean *value)
{
	guint32 padded;

	if (!fake_read(reader, &padded, 4))
		return FALSE;

	if (value)
		*value = padded != 0;
	return TRUE;
}

gboolean gbinder_reader_read_nullable_string16(GBinderReader *reader, char **out)
{
	const guint8 *saved = READER_POS(reader);
	gint32 len;
	gsize bytes;
	gunichar2 *units;

	if (!gbinder_reader_read_int32(reader, &len))
		return FALSE;

	if (len == -1) {
		if (out)
			*out = NULL;
		return TRUE;
	}

	if (len < 0)
		goto fail;

	bytes = ((gsize) len + 1) * 2;
	bytes = (bytes + 3) & ~(gsize) 3;
	if (fake_reader_remaining(reader) < bytes)
		goto fail;

	units = g_new0(gunichar2, (gsize) len + 1);
	memcpy(units, READER_POS(reader), (gsize) len * 2);
	reader->d[0] = READER_POS(reader) + bytes;

	if (out)
		*out = g_utf16_to_utf8(units, len, NULL, NULL, NULL);
	g_free(units);
	return TRUE;

fail:
	reader->d[0] = saved;
	return FALSE;
}

char *gbinder_reader_read_string16(GBinderReader *reader)
{
	char *str = NULL;

	gbinder_reader_read_nullable_string16(reader, &str);
	return str;
}

gboolean gbinder_reader_start_parcelable(GBinderReader *reader,
                                         GBinderReader *parcelable,
                                         gboolean *non_null)
{
	const guint8 *saved = READER_POS(reader);
	guint32 flag, size;

	if (non_null)
		*non_null = FALSE;

	if (!gbinder_reader_read_uint32(reader, &flag))
		goto fail;

	if (flag == 0) {
		fake_reader_init(parcelable, NULL, 0);
		parcelable->d[2] = &parcelable_tag;
		return TRUE;
	}

	if (!gbinder_reader_read_uint32(reader, &size) || size < 4)
		goto fail;

	size -= 4;
	if (fake_reader_remaining(reader) < size)
		goto fail;

	fake_reader_init(parcelable, READER_POS(reader), size);
	parcelable->d[2] = &parcelable_tag;
	reader->d[0] = READER_POS(reader) + size;

	if (non_null)
		*non_null = TRUE;
	return TRUE;

fail:
	reader->d[0] = saved;
	memset(parcelable, 0, sizeof(*parcelable));
	return FALSE;
}

void gbinder_reader_finish_parcelable(GBinderReader *parcelable)
{
	/* libgbinder warns on a reader it did not start; so does this. */
	g_assert(parcelable->d[2] == &parcelable_tag);
	parcelable->d[0] = parcelable->d[1];
}

void fake_writer_init(GBinderWriter *writer, GByteArray *bytes)
{
	memset(writer, 0, sizeof(*writer));
	writer->d[0] = bytes;
}

static void fake_append(GBinderWriter *writer, const void *data, gsize size)
{
	g_byte_array_append(WRITER_BYTES(writer), data, (guint) size);
}

void gbinder_writer_append_int32(GBinderWriter *writer, guint32 value)
{
	fake_append(writer, &value, 4);
}

void gbinder_writer_append_int64(GBinderWriter *writer, guint64 value)
{
	fake_append(writer, &value, 8);
}

void gbinder_writer_append_float(GBinderWriter *writer, gfloat value)
{
	fake_append(writer, &value, 4);
}

void gbinder_writer_append_double(GBinderWriter *writer, gdouble value)
{
	fake_append(writer, &value, 8);
}

void gbinder_writer_append_bool(GBinderWriter *writer, gboolean value)
{
	const guint8 padded[4] = { value != FALSE, 0, 0, 0 };

	fake_append(writer, padded, 4);
}

/*
 * As gbinder_writer_data_append_string16_len: only the valid UTF-8 prefix is
 * sent, and an empty string is padded with 0xffff.
 */
void gbinder_writer_append_string16(GBinderWriter *writer, const char *utf8)
{
	static const guint8 zero[4];
	static const guint8 empty[8] = { 0, 0, 0, 0, 0, 0, 0xff, 0xff };
	const gchar *valid_end = utf8;
	glong len = 0;
	gunichar2 *units = NULL;
	gsize bytes;

	if (!utf8) {
		gbinder_writer_append_int32(writer, (guint32) -1);
		return;
	}

	g_utf8_validate(utf8, -1, &valid_end);
	if (valid_end > utf8)
		units = g_utf8_to_utf16(utf8, valid_end - utf8, NULL, &len, NULL);

	if (!units || len == 0) {
		g_free(units);
		fake_append(writer, empty, sizeof(empty));
		return;
	}

	gbinder_writer_append_int32(writer, (guint32) len);
	fake_append(writer, units, (gsize) len * 2);
	fake_append(writer, zero, 2);
	bytes = ((gsize) len + 1) * 2;
	if (bytes % 4)
		fake_append(writer, zero, 4 - bytes % 4);
	g_free(units);
}

void gbinder_writer_start_parcelable(GBinderWriter *writer,
                                     GBinderWriter *parcelable)
{
	fake_writer_init(parcelable, WRITER_BYTES(writer));
	gbinder_writer_append_int32(writer, 1);
	parcelable->d[1] = GSIZE_TO_POINTER(WRITER_BYTES(writer)->len);
	gbinder_writer_append_int32(writer, 0);
}

void gbinder_writer_finish_parcelable(GBinderWriter *parcelable)
{
	const GByteArray *bytes = WRITER_BYTES(parcelable);
	gsize offset = GPOINTER_TO_SIZE(parcelable->d[1]);
	guint32 size = (guint32) (bytes->len - offset);

	memcpy(bytes->data + offset, &size, 4);
}
