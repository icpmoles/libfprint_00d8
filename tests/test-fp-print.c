/*
 * FpPrint Unit tests
 * Copyright (C) 2026 Davide Polato <davide@polato.dev>
 * Copyright (C) 2026 Chavdar Kolev <cho.kolev@gmail.com>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#include <config.h>

#include <gio/gio.h>
#include <string.h>

#include <libfprint/fprint.h>
#include "fpi-image.h"
#include "fpi-print.h"

/* Builds a serialized print with the same layout as fp_print_serialize(),
 * but with an arbitrary print type, as it could be found in a stored file. */
static guchar *
serialize_test_print_data (gint32 type, GVariant *print_data, gsize *length)
{
  g_autoptr(GVariant) value = NULL;
  g_autoptr(GDate) date = g_date_new_dmy (1, G_DATE_JANUARY, 2026);
  GVariantBuilder builder = G_VARIANT_BUILDER_INIT (G_VARIANT_TYPE ("(issbymsmsia{sv}v)"));
  guchar *data;

  g_variant_builder_add (&builder, "i", type);
  g_variant_builder_add (&builder, "s", "test-driver");
  g_variant_builder_add (&builder, "s", "test-device-id");
  g_variant_builder_add (&builder, "b", TRUE);
  g_variant_builder_add (&builder, "y", FP_FINGER_LEFT_INDEX);
  g_variant_builder_add (&builder, "ms", "test-user");
  g_variant_builder_add (&builder, "ms", NULL);
  g_variant_builder_add (&builder, "i", g_date_get_julian (date));
  g_variant_builder_open (&builder, G_VARIANT_TYPE_VARDICT);
  g_variant_builder_close (&builder);
  g_variant_builder_add (&builder, "v", print_data);

  value = g_variant_ref_sink (g_variant_builder_end (&builder));

#if (G_BYTE_ORDER == G_BIG_ENDIAN)
  GVariant *swapped = g_variant_byteswap (value);
  g_variant_unref (value);
  value = swapped;
#endif

  /* Copy the already serialized (and aligned) data, as data + 3 is unaligned */
  *length = g_variant_get_size (value) + 3;
  data = g_malloc (*length);
  memcpy (data, "FP3", 3);
  memcpy (data + 3, g_variant_get_data (value), g_variant_get_size (value));

  return data;
}

static guchar *
serialize_test_print (gint32 type, gsize *length)
{
  return serialize_test_print_data (type,
                                    g_variant_new_variant (g_variant_new_string ("test-print-data")),
                                    length);
}

static void
test_print_deserialize_raw (void)
{
  g_autoptr(FpPrint) print = NULL;
  g_autoptr(GError) error = NULL;
  g_autofree guchar *data = NULL;
  gsize length;

  data = serialize_test_print (FPI_PRINT_RAW, &length);
  print = fp_print_deserialize (data, length, &error);

  g_assert_no_error (error);
  g_assert_true (FP_IS_PRINT (print));
  g_assert_cmpstr (fp_print_get_driver (print), ==, "test-driver");
  g_assert_cmpstr (fp_print_get_device_id (print), ==, "test-device-id");
  g_assert_true (fp_print_get_device_stored (print));
  g_assert_cmpint (fp_print_get_finger (print), ==, FP_FINGER_LEFT_INDEX);
  g_assert_cmpstr (fp_print_get_username (print), ==, "test-user");
}

static void
test_print_deserialize_unknown_type (void)
{
  g_autoptr(FpPrint) print = NULL;
  g_autoptr(GError) error = NULL;
  g_autofree guchar *data = NULL;
  gsize length;

  data = serialize_test_print (G_MAXINT32, &length);

  g_test_expect_message ("libfprint-print", G_LOG_LEVEL_WARNING,
                         "Invalid print type: *");
  print = fp_print_deserialize (data, length, &error);
  g_test_assert_expected_messages ();

  g_assert_null (print);
  g_assert_error (error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA);
}

#ifdef HAVE_SIGFM
#define SIGFM_DESCRIPTOR_SIZE 128

static void
put_u32_le (GByteArray *out, guint32 value)
{
  value = GUINT32_TO_LE (value);
  g_byte_array_append (out, (const guint8 *) &value, sizeof (value));
}

static void
put_f32_le (GByteArray *out, gfloat value)
{
  guint32 bits;

  memcpy (&bits, &value, sizeof (bits));
  put_u32_le (out, bits);
}

/* A SIGFM image record in the documented little-endian layout */
static GBytes *
sigfm_test_blob (guint32 count)
{
  GByteArray *out = g_byte_array_new ();
  guint32 i, j;

  g_byte_array_append (out, (const guint8 *) "SGF1", 4);
  put_u32_le (out, count);
  for (i = 0; i < count; i++)
    {
      put_f32_le (out, 10.0f + i);
      put_f32_le (out, 20.5f + i);
    }
  for (i = 0; i < count; i++)
    for (j = 0; j < SIGFM_DESCRIPTOR_SIZE; j++)
      g_byte_array_append (out, (const guint8[]){ (i * 7 + j) % 13 }, 1);

  return g_byte_array_free_to_bytes (out);
}

static GVariant *
sigfm_print_data (GBytes *blob)
{
  GVariantBuilder builder = G_VARIANT_BUILDER_INIT (G_VARIANT_TYPE ("(aay)"));

  g_variant_builder_open (&builder, G_VARIANT_TYPE ("aay"));
  if (blob)
    g_variant_builder_add_value (&builder,
                                 g_variant_new_from_bytes (G_VARIANT_TYPE_BYTESTRING,
                                                           blob, TRUE));
  g_variant_builder_close (&builder);

  return g_variant_builder_end (&builder);
}

static void
test_print_sigfm_roundtrip (void)
{
  g_autoptr(FpPrint) print = NULL;
  g_autoptr(FpPrint) copy = NULL;
  g_autoptr(GError) error = NULL;
  g_autoptr(GBytes) blob = sigfm_test_blob (3);
  g_autofree guchar *data = NULL;
  g_autofree guchar *reserialized = NULL;
  gsize length, reserialized_length;

  data = serialize_test_print_data (FPI_PRINT_SIGFM, sigfm_print_data (blob), &length);
  print = fp_print_deserialize (data, length, &error);
  g_assert_no_error (error);
  g_assert_true (FP_IS_PRINT (print));

  g_assert_true (fp_print_serialize (print, &reserialized, &reserialized_length, &error));
  g_assert_no_error (error);

  copy = fp_print_deserialize (reserialized, reserialized_length, &error);
  g_assert_no_error (error);
  g_assert_true (fp_print_equal (print, copy));
}

static void
assert_sigfm_blob_rejected (GBytes *blob)
{
  g_autoptr(FpPrint) print = NULL;
  g_autoptr(GError) error = NULL;
  g_autofree guchar *data = NULL;
  gsize length;

  data = serialize_test_print_data (FPI_PRINT_SIGFM, sigfm_print_data (blob), &length);
  print = fp_print_deserialize (data, length, &error);

  g_assert_null (print);
  g_assert_error (error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA);
}

static void
test_print_sigfm_invalid (void)
{
  g_autoptr(GBytes) valid = sigfm_test_blob (2);
  gsize size = g_bytes_get_size (valid);
  const guint8 *bytes = g_bytes_get_data (valid, NULL);
  g_autofree guint8 *buf = g_memdup2 (bytes, size + 1);
  g_autoptr(GBytes) zero = sigfm_test_blob (0);
  g_autoptr(GBytes) short_blob = g_bytes_new (bytes, size - 1);
  g_autoptr(GBytes) long_blob = g_bytes_new (buf, size + 1);
  g_autoptr(GBytes) bad_magic = NULL;
  g_autoptr(GBytes) huge_count = NULL;
  g_autoptr(GBytes) bad_x = NULL;
  g_autoptr(GBytes) nan_y = NULL;

  /* An image list without images */
  assert_sigfm_blob_rejected (NULL);

  assert_sigfm_blob_rejected (zero);
  assert_sigfm_blob_rejected (short_blob);
  assert_sigfm_blob_rejected (long_blob);

  buf[0] = 'X';
  bad_magic = g_bytes_new (buf, size);
  assert_sigfm_blob_rejected (bad_magic);

  /* A count that the data does not back */
  buf[0] = 'S';
  buf[4] = buf[5] = buf[6] = buf[7] = 0xff;
  huge_count = g_bytes_new (buf, size);
  assert_sigfm_blob_rejected (huge_count);

  /* Keypoints off any image: x = -1.0, then y = NaN (little endian) */
  memcpy (buf, bytes, size);
  memcpy (buf + 8, (const guint8[]){ 0x00, 0x00, 0x80, 0xbf }, 4);
  bad_x = g_bytes_new (buf, size);
  assert_sigfm_blob_rejected (bad_x);

  memcpy (buf, bytes, size);
  memcpy (buf + 12, (const guint8[]){ 0x00, 0x00, 0xc0, 0x7f }, 4);
  nan_y = g_bytes_new (buf, size);
  assert_sigfm_blob_rejected (nan_y);
}

#define SIGFM_TEST_WIDTH 108
#define SIGFM_TEST_HEIGHT 88
#define SIGFM_TEST_MARGIN 8
#define SIGFM_TEST_THRESHOLD 50

/*
 * Smoothed noise has enough texture for SIFT, and a seed always gives the
 * same pattern, so a shifted crop stands in for another touch of the same
 * finger and another seed for a different finger.
 */
static FpImage *
sigfm_test_image (guint32 seed, gint dx, gint dy)
{
  const gint bw = SIGFM_TEST_WIDTH + 2 * SIGFM_TEST_MARGIN;
  const gint bh = SIGFM_TEST_HEIGHT + 2 * SIGFM_TEST_MARGIN;

  g_autoptr(GRand) rand = g_rand_new_with_seed (seed);
  g_autofree guint8 *noise = g_new (guint8, bw * bh);
  FpImage *image = fp_image_new (SIGFM_TEST_WIDTH, SIGFM_TEST_HEIGHT);
  gint x, y, i, j;

  g_assert_cmpint (ABS (dx), <=, SIGFM_TEST_MARGIN - 2);
  g_assert_cmpint (ABS (dy), <=, SIGFM_TEST_MARGIN - 2);

  for (i = 0; i < bw * bh; i++)
    noise[i] = g_rand_int_range (rand, 0, 256);

  for (y = 0; y < SIGFM_TEST_HEIGHT; y++)
    for (x = 0; x < SIGFM_TEST_WIDTH; x++)
      {
        gint cx = x + SIGFM_TEST_MARGIN + dx, cy = y + SIGFM_TEST_MARGIN + dy;
        gint sum = 0;

        for (j = -2; j <= 2; j++)
          for (i = -2; i <= 2; i++)
            sum += noise[(cy + j) * bw + cx + i];

        image->data[y * SIGFM_TEST_WIDTH + x] = CLAMP ((sum / 25 - 128) * 4 + 128, 0, 255);
      }

  return image;
}

typedef struct
{
  gboolean done;
  GError  *error;
} SigfmExtractResult;

static void
sigfm_test_extract_cb (GObject *source, GAsyncResult *res, gpointer user_data)
{
  SigfmExtractResult *result = user_data;

  fpi_image_extract_sigfm_finish (FP_IMAGE (source), res, &result->error);
  result->done = TRUE;
}

static void
sigfm_test_add_image (FpPrint *print, FpImage *image)
{
  SigfmExtractResult result = { 0 };

  g_autoptr(GError) error = NULL;

  fpi_image_extract_sigfm (image, NULL, sigfm_test_extract_cb, &result);
  while (!result.done)
    g_main_context_iteration (NULL, TRUE);
  g_assert_no_error (result.error);

  g_assert_true (fpi_print_add_from_image (print, image, &error));
  g_assert_no_error (error);
}

static FpPrint *
sigfm_test_print (guint32 seed, gint dx, gint dy)
{
  g_autoptr(FpImage) image = sigfm_test_image (seed, dx, dy);
  FpPrint *print = g_object_new (FP_TYPE_PRINT,
                                 "driver", "test-driver",
                                 "device-id", "test-device-id",
                                 NULL);

  fpi_print_set_type (print, FPI_PRINT_SIGFM);
  sigfm_test_add_image (print, image);

  return print;
}

static void
test_print_sigfm_match (void)
{
  g_autoptr(FpPrint) enrolled = sigfm_test_print (1, 0, 0);
  g_autoptr(FpPrint) genuine = sigfm_test_print (1, -3, 2);
  g_autoptr(FpPrint) impostor = sigfm_test_print (2, 0, 0);
  g_autoptr(FpPrint) loaded = NULL;
  g_autoptr(FpImage) second = sigfm_test_image (1, 4, -3);
  g_autoptr(GError) error = NULL;
  g_autofree guchar *data = NULL;
  gsize length;

  sigfm_test_add_image (enrolled, second);

  g_assert_cmpint (fpi_print_sigfm_match (enrolled, genuine, SIGFM_TEST_THRESHOLD, &error),
                   ==, FPI_MATCH_SUCCESS);
  g_assert_no_error (error);
  g_assert_cmpint (fpi_print_sigfm_match (enrolled, impostor, SIGFM_TEST_THRESHOLD, &error),
                   ==, FPI_MATCH_FAIL);
  g_assert_no_error (error);

  /* A stored print matches as the original did */
  g_assert_true (fp_print_serialize (enrolled, &data, &length, &error));
  g_assert_no_error (error);
  loaded = fp_print_deserialize (data, length, &error);
  g_assert_no_error (error);
  g_assert_true (fp_print_equal (enrolled, loaded));
  g_assert_cmpint (fpi_print_sigfm_match (loaded, genuine, SIGFM_TEST_THRESHOLD, &error),
                   ==, FPI_MATCH_SUCCESS);
  g_assert_cmpint (fpi_print_sigfm_match (loaded, impostor, SIGFM_TEST_THRESHOLD, &error),
                   ==, FPI_MATCH_FAIL);
  g_assert_no_error (error);
}
#endif

int
main (int argc, char *argv[])
{
  g_test_init (&argc, &argv, NULL);

  g_test_add_func ("/print/deserialize/raw", test_print_deserialize_raw);
  g_test_add_func ("/print/deserialize/unknown-type", test_print_deserialize_unknown_type);
#ifdef HAVE_SIGFM
  g_test_add_func ("/print/sigfm/roundtrip", test_print_sigfm_roundtrip);
  g_test_add_func ("/print/sigfm/invalid", test_print_sigfm_invalid);
  g_test_add_func ("/print/sigfm/match", test_print_sigfm_match);
#endif

  return g_test_run ();
}
