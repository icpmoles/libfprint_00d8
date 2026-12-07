/*
 * FpPrint Unit tests
 * Copyright (C) 2026 Davide Polato <davide@polato.dev>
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

#include <gio/gio.h>
#include <string.h>

#include <libfprint/fprint.h>
#include "fpi-print.h"

/* Builds a serialized print with the same layout as fp_print_serialize(),
 * but with an arbitrary print type, as it could be found in a stored file. */
static guchar *
serialize_test_print (gint32 type, gsize *length)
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
  g_variant_builder_add (&builder, "v",
                         g_variant_new_variant (g_variant_new_string ("test-print-data")));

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

int
main (int argc, char *argv[])
{
  g_test_init (&argc, &argv, NULL);

  g_test_add_func ("/print/deserialize/raw", test_print_deserialize_raw);
  g_test_add_func ("/print/deserialize/unknown-type", test_print_deserialize_unknown_type);

  return g_test_run ();
}
