/* SPDX-License-Identifier: LGPL-2.1-or-later */

#include "drivers/goodixtls/goodix5xx.h"
#include "drivers/goodixtls/sigfm.h"

GType fpi_device_goodixtls511_get_type (void);

typedef struct
{
  guint16  pid;
  gchar    firmware[32];
  gboolean valid;
  gboolean completed;
} FirmwareTest;

static void
check_firmware (FpiSsm   *ssm,
                FpDevice *dev)
{
  FirmwareTest *test = fpi_ssm_get_data (ssm);

  goodixtls5xx_check_firmware_version (dev, test->firmware, ssm, NULL);
}

static void
check_done (FpiSsm   *ssm,
            FpDevice *dev,
            GError   *error)
{
  FirmwareTest *test = fpi_ssm_get_data (ssm);

  if (test->valid)
    g_assert_no_error (error);
  else
    g_assert_error (error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA);

  g_clear_error (&error);
  test->completed = TRUE;
}

static void
test_firmware (void)
{
  FirmwareTest cases[] = {
    { 0x5110, "GF_ST411SEC_APP_12117", TRUE },
    { 0x5110, "GF_ST411SEC_APP_12118", TRUE },
    { 0x5110, "GF_HC460SEC_APP_12410", FALSE },
    { 0x5130, "GF_HC460SEC_APP_12410", TRUE },
    { 0x5130, "GF_HC460SEC_APP_12411", TRUE },
    { 0x5130, "GF_ST411SEC_APP_12117", FALSE },
    { 0x5130, "MILAN_HC460SEC_IAP_12402", FALSE },
    { 0x5130, "GF_HC460SEC_APP_", FALSE },
    { 0x5130, "GF_HC460SEC_APP_unknown", FALSE },
    { 0x5130, "", FALSE },
  };
  GType type = fpi_device_goodixtls511_get_type ();

  g_autoptr(FpDeviceClass) cls = g_type_class_ref (type);

  for (gsize i = 0; i < G_N_ELEMENTS (cases); i++)
    {
      const FpIdEntry *entry;
      g_autoptr(FpDevice) dev = NULL;
      FpiSsm *ssm;

      g_test_message ("27c6:%04x firmware '%s'", cases[i].pid, cases[i].firmware);
      for (entry = cls->id_table; entry->vid; entry++)
        if (entry->vid == 0x27c6 && entry->pid == cases[i].pid)
          break;
      g_assert_cmphex (entry->vid, ==, 0x27c6);

      /* Use the same mapping as FpContext without opening a USB device. */
      dev = g_object_new (type, "fpi-driver-data", entry->driver_data, NULL);
      ssm = fpi_ssm_new (dev, check_firmware, 1);
      fpi_ssm_set_data (ssm, &cases[i], NULL);
      fpi_ssm_start (ssm, check_done);
      g_assert_true (cases[i].completed);
    }
}

static void
test_frame (void)
{
  const guint8 frame[19] = {[8] = 0x41, 0x23, 0x89, 0x56, 0xab, 0xc7 };
  GoodixTls5xxPix pixels[4] = { 0 };

  for (guint32 size = 0; size < sizeof (frame); size++)
    g_assert_false (goodixtls5xx_decode_frame (pixels, 4, size, frame));
  g_assert_false (goodixtls5xx_decode_frame (pixels, 3, sizeof (frame), frame));
  g_assert_false (goodixtls5xx_decode_frame (pixels, 8, sizeof (frame), frame));
  g_assert_true (goodixtls5xx_decode_frame (pixels, 4, sizeof (frame), frame));
  g_assert_cmphex (pixels[0], ==, 0x123);
  g_assert_cmphex (pixels[1], ==, 0x564);
  g_assert_cmphex (pixels[2], ==, 0x789);
  g_assert_cmphex (pixels[3], ==, 0xabc);
}

static void
test_print_roundtrip (void)
{
  guint8 pixels[64 * 80];

  g_autoptr(GRand) random = g_rand_new_with_seed (5130);
  SigfmImgInfo *original, *restored;
  g_autofree guint8 *blob = NULL;
  int size;

  /* Exercise the matcher without storing biometric data. */
  for (gsize i = 0; i < sizeof (pixels); i++)
    pixels[i] = g_rand_int_range (random, 0, 256);

  original = sigfm_extract (pixels, 64, 80);
  g_assert_nonnull (original);
  blob = sigfm_serialize_binary (original, &size);
  g_assert_nonnull (blob);
  g_assert_null (sigfm_deserialize_binary (blob, size - 1));
  restored = sigfm_deserialize_binary (blob, size);
  g_assert_nonnull (restored);
  g_assert_cmpint (sigfm_keypoints_count (restored), ==, sigfm_keypoints_count (original));
  g_assert_cmpint (sigfm_match_score (original, restored), >, 0);
  sigfm_free_info (original);
  sigfm_free_info (restored);
}

int
main (int argc, char **argv)
{
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/goodixtls511/firmware", test_firmware);
  g_test_add_func ("/goodixtls511/frame", test_frame);
  g_test_add_func ("/goodixtls511/print-roundtrip", test_print_roundtrip);
  return g_test_run ();
}
