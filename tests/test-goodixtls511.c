/* SPDX-License-Identifier: LGPL-2.1-or-later */

#include <errno.h>
#include "drivers/goodixtls/goodix5xx.h"
#include "drivers/goodixtls/goodixtls.h"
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

  g_assert_null (sigfm_extract (pixels, 0, 80));
  g_assert_null (sigfm_extract (pixels, 64, 0));
  g_assert_null (sigfm_extract (pixels, 64, G_MAXINT));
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

/* Use a GnuTLS client as the sensor. No USB or biometric data is needed. */
typedef struct
{
  GoodixTlsServer server;
  GError         *error;
} TlsFixture;

static ssize_t
sensor_push (gnutls_transport_ptr_t ptr, const void *data, size_t len)
{
  TlsFixture *fixture = ptr;

  g_assert_cmpuint (len, <=, G_MAXUINT16);
  if (!fixture->error)
    goodix_tls_client_write (&fixture->server, data, len, &fixture->error);
  return len;
}

static ssize_t
sensor_pull (gnutls_transport_ptr_t ptr, void *data, size_t len)
{
  TlsFixture *fixture = ptr;
  int n = goodix_tls_client_read (&fixture->server, data, MIN (len, G_MAXUINT16));

  if (n > 0)
    return n;

  errno = EAGAIN;
  return -1;
}

static void
test_tls (gconstpointer data)
{
  gboolean wrong_key = GPOINTER_TO_INT (data);
  TlsFixture fixture = { 0 };
  gnutls_session_t client;
  gnutls_psk_client_credentials_t creds;
  guint8 psk[32] = { 0 };
  gnutls_datum_t key = { psk, sizeof (psk) };
  guint8 record[8] = { 0 };

  g_autoptr(GError) error = NULL;
  int result = GNUTLS_E_AGAIN;

  g_assert_true (goodix_tls_server_init (&fixture.server, FALSE, &error));
  g_assert_no_error (error);
  g_assert_cmpint (goodix_tls_server_read (&fixture.server, record, sizeof (record), &error), ==, -1);
  g_assert_error (error, G_TLS_ERROR, G_TLS_ERROR_HANDSHAKE);
  g_clear_error (&error);

  psk[0] = wrong_key;
  g_assert_cmpint (gnutls_psk_allocate_client_credentials (&creds), ==, 0);
  g_assert_cmpint (gnutls_psk_set_client_credentials (creds, "test", &key, GNUTLS_PSK_KEY_RAW), ==, 0);
  g_assert_cmpint (gnutls_init (&client, GNUTLS_CLIENT | GNUTLS_NONBLOCK), ==, 0);
  g_assert_cmpint (gnutls_priority_set_direct (client, "NORMAL:-VERS-ALL:+VERS-TLS1.2:-KX-ALL:+PSK", NULL), ==, 0);
  g_assert_cmpint (gnutls_credentials_set (client, GNUTLS_CRD_PSK, creds), ==, 0);
  gnutls_transport_set_ptr (client, &fixture);
  gnutls_transport_set_push_function (client, sensor_push);
  gnutls_transport_set_pull_function (client, sensor_pull);

  for (guint i = 0; i < 16 && !fixture.error && result == GNUTLS_E_AGAIN; i++)
    result = gnutls_handshake (client);

  if (wrong_key)
    {
      g_assert_error (fixture.error, G_TLS_ERROR, G_TLS_ERROR_HANDSHAKE);
      g_clear_error (&fixture.error);
      g_assert_false (fixture.server.handshake_done);
      g_assert_cmpint (goodix_tls_server_read (&fixture.server, record, sizeof (record), &error), ==, -1);
      g_assert_error (error, G_TLS_ERROR, G_TLS_ERROR_HANDSHAKE);
    }
  else
    {
      g_assert_no_error (fixture.error);
      g_assert_cmpint (result, ==, 0);
      g_assert_true (fixture.server.handshake_done);
      g_assert_cmpint (gnutls_record_send (client, "test", 4), ==, 4);
      g_assert_no_error (fixture.error);
      g_assert_cmpint (goodix_tls_server_read (&fixture.server, record, sizeof (record), &error), ==, 4);
      g_assert_no_error (error);
      g_assert_cmpmem (record, 4, "test", 4);
    }

  gnutls_deinit (client);
  gnutls_psk_free_client_credentials (creds);
  goodix_tls_server_deinit (&fixture.server, NULL);
}

int
main (int argc, char **argv)
{
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/goodixtls511/firmware", test_firmware);
  g_test_add_func ("/goodixtls511/frame", test_frame);
  g_test_add_func ("/goodixtls511/print-roundtrip", test_print_roundtrip);
  g_test_add_data_func ("/goodixtls511/tls/shared-key", GINT_TO_POINTER (FALSE), test_tls);
  g_test_add_data_func ("/goodixtls511/tls/wrong-key", GINT_TO_POINTER (TRUE), test_tls);
  return g_test_run ();
}
