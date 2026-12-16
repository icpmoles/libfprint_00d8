/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "drivers_api.h"
#include "drivers/fpca921/fpca921-link.h"
#include "drivers/fpca921/fpca921-acquire.h"
#include "drivers/fpca921/fpca921-session.h"
#include "test-device-fake.h"

#include <openssl/err.h>
#include <string.h>

typedef enum {
  HOST_OK,
  WRONG_KEY,
  USB_TIMEOUT,
  UNEXPECTED_EVENT,
  CANCEL_IN_READ,
  PRE_CANCEL,
  SESSION_OK,
  SESSION_BAD_INIT,
  SESSION_UNKNOWN_FIRMWARE,
  SESSION_SHORT_SET,
  SESSION_BAD_ECHO,
  SESSION_SHORT_ECHO,
  SESSION_CANCEL_SETTLE,
  SESSION_DEADLINE,
  CAPTURE_OK,
  CAPTURE_BAD_SESSION,
  CAPTURE_NO_TOUCH,
  CAPTURE_PLAIN_IMAGE,
  CAPTURE_EARLY_RELEASE,
  CAPTURE_SPLIT_EARLY_RELEASE,
  CAPTURE_TRAILING_DATA,
  CAPTURE_NO_RELEASE,
  CAPTURE_LIMIT_EXHAUSTED,
  CAPTURE_CONCURRENT,
  CAPTURE_CONCURRENT_PRECANCEL,
  CAPTURE_INTERACTIVE_OK,
  CAPTURE_INTERACTIVE_KEEPALIVE,
  CAPTURE_RELEASE_TRAILING_TLS,
  CAPTURE_TRAILING_AFTER_RELEASE,
  CAPTURE_INTERACTIVE_CANCEL_TOUCH,
  CAPTURE_INTERACTIVE_CANCEL_RELEASE,
  CAPTURE_CANCEL_CLEAR_AFTER,
  CAPTURE_INTERACTIVE_READ_TIMEOUT,
  CAPTURE_INTERACTIVE_RELEASE_TIMEOUT,
  CAPTURE_PRECANCEL_READY,
  NATIVE_CAPTURE_OK,
  NATIVE_NO_RELEASE,
  NATIVE_CANCEL_RELEASE,
  NATIVE_ABORT_ERROR,
  NATIVE_SLEEP_ERROR,
  NATIVE_ENROLL_AND_VERIFY,
  NATIVE_ENROLL_MID_CANCEL
} Mode;

typedef struct _Reply Reply;

static guint
test_io_timeout_ms (void)
{
  return g_getenv ("UNDER_VALGRIND") ? 20000 : A921_ACTIVE_IO_TIMEOUT_MS;
}

typedef struct
{
  SSL                *server;
  struct a921_tls_psk peer;
  struct a921_tls_psk user;
  GByteArray         *wire;
  GMainLoop          *loop;
  FpDevice           *device;
  GCancellable       *cancel;
  Mode                mode;
  guint               controls;
  guint               capture_controls;
  guint               cleanup_controls;
  gboolean            acquiring;
  gboolean            capture_pending;
  gboolean            expect_interactive;
  gboolean            delay_touch;
  gboolean            delay_release;
  gboolean            use_pattern_b;
  gboolean            concurrent_tested;
  gboolean            concurrent_checked;
  guint               enroll_stages_reported;
  guint               stage_count;
  gsize               tls_image_wire_remaining;
  Reply              *pending_bulk;
  FpImage            *image;
  gint64              key_sent_at;
  guint               writes;
  guint               reads;
  guint               completions;
  A921Link           *link;
  GError             *error;
} Fixture;

struct _Reply
{
  Fixture               *fixture;
  FpiUsbTransfer        *transfer;
  FpiUsbTransferCallback callback;
  gpointer               user_data;
  GError                *error;
  GCancellable          *cancellable;
  gulong                 cancel_id;
  gboolean               completed;
};

static unsigned int
server_psk (SSL *ssl, const char *identity, unsigned char *key, unsigned int max)
{
  struct a921_tls_psk *psk = SSL_get_app_data (ssl);

  if (!identity || strcmp (identity, psk->identity) != 0 || max < sizeof psk->key)
    return 0;
  memcpy (key, psk->key, sizeof psk->key);
  return sizeof psk->key;
}

static void
simulate_sensor (Fixture *fixture)
{
  if (!SSL_is_init_finished (fixture->server))
    {
      ERR_clear_error ();
      SSL_do_handshake (fixture->server);
    }

  guint8 output[512];
  int n;
  while ((n = BIO_read (SSL_get_wbio (fixture->server), output, sizeof output)) > 0)
    {
      guint size = n + 12;
      const guint8 header[12] = {5, 0, 0, 0, size & 255, size >> 8};
      g_byte_array_append (fixture->wire, header, sizeof header);
      g_byte_array_append (fixture->wire, output, n);
    }
}

static const guint8 session_id[] = {1, 3, 5, 7};
static const guint8 key_packet[A921_KEY_PACKET_SIZE] = {0x21, 0x42};

static SSL *
make_server_ssl (struct a921_tls_psk *peer)
{
  SSL_CTX *ctx = SSL_CTX_new (TLS_server_method ());

  g_assert_nonnull (ctx);
  g_assert_cmpint (SSL_CTX_set_min_proto_version (ctx, TLS1_2_VERSION), ==, 1);
  g_assert_cmpint (SSL_CTX_set_max_proto_version (ctx, TLS1_2_VERSION), ==, 1);
  g_assert_cmpint (SSL_CTX_set_cipher_list (ctx, "PSK-AES128-GCM-SHA256"), ==, 1);
  SSL_CTX_set_psk_server_callback (ctx, server_psk);
  SSL *server = SSL_new (ctx);
  g_assert_nonnull (server);
  SSL_CTX_free (ctx);
  BIO *in = BIO_new (BIO_s_mem ());
  BIO *out = BIO_new (BIO_s_mem ());
  g_assert_nonnull (in);
  g_assert_nonnull (out);
  SSL_set_bio (server, in, out);
  SSL_set_accept_state (server);
  g_assert_cmpint (SSL_set_app_data (server, peer), ==, 1);
  return server;
}

static gboolean
cancel_session (gpointer user_data)
{
  g_cancellable_cancel (user_data);
  return G_SOURCE_REMOVE;
}

static void
control_reply (Fixture *fixture, FpiUsbTransfer *transfer, GCancellable *cancellable)
{
  static const guint8 requests[] = {1, 8, 0x11, 0x0d, 0x0b, 5};
  static const guint16 values[] = {1, 0x10, 0, 0, 0, 1};
  static const gssize lengths[] = {4, 0, 0, 119, 119, 0};
  guint phase = fixture->controls++ % G_N_ELEMENTS (requests);

  g_assert_cmpuint (transfer->request, ==, requests[phase]);
  g_assert_cmpuint (transfer->value, ==, values[phase]);
  g_assert_cmpuint (transfer->idx, ==, 0);
  g_assert_cmpint (transfer->length, ==, lengths[phase]);
  g_assert_cmpint (transfer->sensitive, ==, phase == 3 || phase == 4);
  if (transfer->sensitive)
    g_assert_true (transfer->free_buffer == a921_key_packet_free);
  g_assert_cmpint (transfer->direction, ==, phase == 4 ?
                   G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST :
                   G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE);
  transfer->actual_length = transfer->length;

  if (phase == 0)
    {
      guint8 init[50] = {2, 0, 0, 0, 50, 0, 0, 0, 0, 0, 0, 0,
                         0xec, 4, 0x31, 3, 64, 0, 176, 0};
      g_assert_cmpmem (transfer->buffer, transfer->length, session_id, sizeof session_id);
      if (fixture->mode == SESSION_BAD_INIT)
        init[16]--;
      memcpy (init + 20, "024.26.0.39", sizeof "024.26.0.39");
      if (fixture->mode == SESSION_UNKNOWN_FIRMWARE)
        init[30] = '8';
      g_byte_array_append (fixture->wire, init, sizeof init);
    }
  if (phase == 3)
    {
      g_assert_cmpmem (transfer->buffer, transfer->length, key_packet, sizeof key_packet);
      fixture->key_sent_at = g_get_monotonic_time ();
      if (fixture->mode == SESSION_SHORT_SET)
        transfer->actual_length--;
      if (fixture->mode == SESSION_CANCEL_SETTLE)
        g_timeout_add_full (G_PRIORITY_DEFAULT, 10, cancel_session,
                            g_object_ref (cancellable), g_object_unref);
    }
  if (phase == 4)
    {
      g_assert_cmpint (g_get_monotonic_time () - fixture->key_sent_at, >=, 95000);
      memcpy (transfer->buffer, key_packet, sizeof key_packet);
      if (fixture->mode == SESSION_BAD_ECHO)
        transfer->buffer[1] ^= 0xff;
      else if (fixture->mode == SESSION_SHORT_ECHO)
        transfer->actual_length--;
    }
}

static void
fill_synthetic_image (guint8 *image, gboolean pattern_b)
{
  if (!pattern_b)
    {
      for (guint y = 0; y < A921_IMAGE_HEIGHT; y++)
        for (guint x = 0; x < A921_IMAGE_WIDTH; x++)
          {
            guint ridge = x / 6;
            guint slot = ridge % 3;
            gboolean gap1 = ridge >= 1 && ridge <= 8 &&
                            y >= 26 + slot * 16 && y < 38 + slot * 16;
            gboolean gap2 = ridge >= 1 && ridge <= 8 &&
                            y >= 96 + ((slot + 1) % 3) * 16 &&
                            y < 108 + ((slot + 1) % 3) * 16;
            image[A921_IMAGE_PREFIX_SIZE + y * A921_IMAGE_WIDTH + x] =
              !gap1 && !gap2 && (x % 6) < 3 ? 32 : 224;
          }
    }
  else
    {
      for (guint y = 0; y < A921_IMAGE_HEIGHT; y++)
        for (guint x = 0; x < A921_IMAGE_WIDTH; x++)
          {
            guint ridge = x / 7;
            guint slot = ridge % 4;
            gboolean gap1 = ridge >= 1 && ridge <= 7 &&
                            y >= 20 + slot * 10 && y < 30 + slot * 10;
            gboolean gap2 = ridge >= 1 && ridge <= 7 &&
                            y >= 68 + ((slot + 2) % 4) * 10 &&
                            y < 78 + ((slot + 2) % 4) * 10;
            gboolean gap3 = ridge >= 1 && ridge <= 7 &&
                            y >= 116 + ((slot + 1) % 4) * 10 &&
                            y < 126 + ((slot + 1) % 4) * 10;
            image[A921_IMAGE_PREFIX_SIZE + y * A921_IMAGE_WIDTH + x] =
              !gap1 && !gap2 && !gap3 && (x % 7) < 3 ? 32 : 224;
          }
    }
}

static void
capture_control_reply (Fixture *fixture, FpiUsbTransfer *transfer, GCancellable *cancellable)
{
  static const guint8 requests[] = {0x11, 2, 9, 0x11};
  static const guint8 touch[12] = {6, 0, 0, 0, 12};
  static const guint8 release[12] = {7, 0, 0, 0, 12};
  guint phase = fixture->capture_controls++ % G_N_ELEMENTS (requests);

  g_assert_cmpuint (transfer->request, ==, requests[phase]);
  g_assert_cmpint (transfer->direction, ==, G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE);
  g_assert_cmpuint (transfer->value, ==, phase == 1 ? 1 : 0);
  g_assert_cmpuint (transfer->idx, ==, 0);
  g_assert_cmpint (transfer->length, ==, phase == 1 ? 4 : 0);
  transfer->actual_length = transfer->length;

  if (phase == 1)
    {
      g_assert_cmpmem (transfer->buffer, transfer->length, session_id, sizeof session_id);
      if (fixture->mode != CAPTURE_NO_TOUCH && !fixture->delay_touch)
        g_byte_array_append (fixture->wire, touch, sizeof touch);
      if (fixture->mode == CAPTURE_SPLIT_EARLY_RELEASE)
        g_byte_array_append (fixture->wire, release, sizeof release);
    }
  else if (phase == 2)
    {
      if (fixture->mode == CAPTURE_EARLY_RELEASE)
        {
          g_byte_array_append (fixture->wire, release, sizeof release);
          return;
        }

      guint8 image[A921_MAX_FRAME_SIZE + A921_HEADER_SIZE] = {8, 0, 0, 0, 0x18, 0x2c};
      gsize image_size = A921_MAX_FRAME_SIZE;
      memcpy (image + A921_HEADER_SIZE, session_id, sizeof session_id);
      if (fixture->mode == CAPTURE_BAD_SESSION)
        image[A921_HEADER_SIZE] ^= 1;
      if (fixture->mode >= NATIVE_CAPTURE_OK)
        fill_synthetic_image (image, fixture->use_pattern_b);
      if (fixture->mode == CAPTURE_OK || fixture->mode == NATIVE_CAPTURE_OK)
        {
          image[A921_IMAGE_PREFIX_SIZE] = 10;
          image[A921_IMAGE_PREFIX_SIZE + A921_IMAGE_WIDTH - 1] = 20;
          image[A921_IMAGE_PREFIX_SIZE + A921_IMAGE_PIXELS - A921_IMAGE_WIDTH] = 30;
          image[A921_MAX_FRAME_SIZE - 1] = 40;
        }
      if (fixture->mode == CAPTURE_TRAILING_DATA)
        {
          memcpy (image + A921_MAX_FRAME_SIZE, image, A921_HEADER_SIZE);
          image_size = sizeof image;
        }
      gsize before = fixture->wire->len;
      if (fixture->mode == CAPTURE_PLAIN_IMAGE)
        {
          g_byte_array_append (fixture->wire, image, image_size);
        }
      else
        {
          for (gsize offset = 0; offset < image_size;)
            {
              gsize amount = MIN (1024, image_size - offset);
              g_assert_cmpint (SSL_write (fixture->server, image + offset, amount), ==, amount);
              simulate_sensor (fixture);
              offset += amount;
            }
        }
      fixture->tls_image_wire_remaining = fixture->wire->len - before;
      if (fixture->mode == CAPTURE_RELEASE_TRAILING_TLS)
        {
          static const guint8 tls_extra[16] = {5, 0, 0, 0, 16, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4};
          g_byte_array_append (fixture->wire, tls_extra, sizeof tls_extra);
        }
      else if (fixture->mode == CAPTURE_TRAILING_AFTER_RELEASE)
        {
          g_byte_array_append (fixture->wire, release, sizeof release);
          g_byte_array_append (fixture->wire, touch, sizeof touch);
        }
      else if (fixture->mode != CAPTURE_NO_RELEASE &&
               fixture->mode != CAPTURE_INTERACTIVE_RELEASE_TIMEOUT &&
               fixture->mode != NATIVE_NO_RELEASE &&
               fixture->mode != NATIVE_CANCEL_RELEASE && !fixture->delay_release)
        {
          g_byte_array_append (fixture->wire, release, sizeof release);
        }
    }
  else if (phase == 3 && fixture->mode == CAPTURE_CANCEL_CLEAR_AFTER)
    {
      g_assert_nonnull (cancellable);
      g_cancellable_cancel (cancellable);
    }
}

static gboolean
complete (gpointer user_data)
{
  Reply *reply = user_data;

  if (reply->cancellable && reply->cancel_id)
    g_cancellable_disconnect (reply->cancellable, reply->cancel_id);
  g_clear_object (&reply->cancellable);

  reply->callback (reply->transfer, reply->transfer->device,
                   reply->user_data, reply->error);
  fpi_usb_transfer_unref (reply->transfer);
  g_free (reply);
  return G_SOURCE_REMOVE;
}

static void
on_bulk_cancelled (GCancellable *cancellable, gpointer user_data)
{
  Reply *reply = user_data;

  if (reply->completed)
    return;
  reply->completed = TRUE;
  if (reply->fixture && reply->fixture->pending_bulk == reply)
    reply->fixture->pending_bulk = NULL;
  reply->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "simulated cancellation");
  g_idle_add (complete, reply);
}

static void
deliver_pending_bulk (Fixture *fixture)
{
  Reply *reply = fixture->pending_bulk;

  if (!reply || reply->completed || !fixture->wire->len)
    return;

  reply->completed = TRUE;
  fixture->pending_bulk = NULL;
  guint chunk = MIN (fixture->wire->len, 7);
  if (fixture->tls_image_wire_remaining > 0)
    {
      gsize used = MIN (chunk, fixture->tls_image_wire_remaining);
      fixture->tls_image_wire_remaining -= used;
    }
  memcpy (reply->transfer->buffer, fixture->wire->data, chunk);
  g_byte_array_remove_range (fixture->wire, 0, chunk);
  reply->transfer->actual_length = chunk;
  g_idle_add (complete, reply);
}

static gboolean
inject_touch_idle (gpointer user_data)
{
  Fixture *fixture = user_data;
  static const guint8 keepalive_empty[12] = {5, 0, 0, 0, 12};
  static const guint8 keepalive_data[16] = {5, 0, 0, 0, 16, 0, 0, 0, 0, 0, 0, 0, 9, 8, 7, 6};
  static const guint8 touch[12] = {6, 0, 0, 0, 12};

  if (fixture->mode == CAPTURE_INTERACTIVE_KEEPALIVE)
    {
      g_byte_array_append (fixture->wire, keepalive_empty, sizeof keepalive_empty);
      g_byte_array_append (fixture->wire, keepalive_data, sizeof keepalive_data);
    }
  g_byte_array_append (fixture->wire, touch, sizeof touch);
  deliver_pending_bulk (fixture);
  return G_SOURCE_REMOVE;
}

static gboolean
inject_release_idle (gpointer user_data)
{
  Fixture *fixture = user_data;
  static const guint8 keepalive_empty[12] = {5, 0, 0, 0, 12};
  static const guint8 release[12] = {7, 0, 0, 0, 12};

  if (fixture->mode == CAPTURE_INTERACTIVE_KEEPALIVE)
    g_byte_array_append (fixture->wire, keepalive_empty, sizeof keepalive_empty);
  g_byte_array_append (fixture->wire, release, sizeof release);
  deliver_pending_bulk (fixture);
  return G_SOURCE_REMOVE;
}

static void
concurrent_image_ready (GObject *source, GAsyncResult *result, gpointer user_data)
{
  Fixture *fixture = user_data;

  g_autoptr(GError) error = NULL;
  g_autoptr(FpImage) img = a921_acquire_image_finish (FP_DEVICE (source), result, &error);

  g_assert_null (img);
  g_assert_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_BUSY);
  g_assert_nonnull (fixture->link);
  g_assert_true (fixture->link->capture_in_flight);
  g_assert_false (fixture->link->ready_for_capture);
  fixture->concurrent_checked = TRUE;
}

static gboolean
run_concurrent_acquire (gpointer user_data)
{
  Fixture *fixture = user_data;
  guint before_reads = fixture->reads;
  guint before_writes = fixture->writes;
  guint before_capture_controls = fixture->capture_controls;
  guint before_controls = fixture->controls;
  guint before_cleanup_controls = fixture->cleanup_controls;

  g_autoptr(GCancellable) concurrent_cancel = NULL;

  g_assert_nonnull (fixture->link);
  g_assert_true (fixture->link->capture_in_flight);
  g_assert_false (fixture->link->ready_for_capture);
  if (fixture->mode == CAPTURE_CONCURRENT_PRECANCEL)
    {
      concurrent_cancel = g_cancellable_new ();
      g_cancellable_cancel (concurrent_cancel);
    }
  a921_acquire_image_async (fixture->device, fixture->link, 0, concurrent_cancel,
                            concurrent_image_ready, fixture);
  g_assert_cmpuint (fixture->reads, ==, before_reads);
  g_assert_cmpuint (fixture->writes, ==, before_writes);
  g_assert_cmpuint (fixture->capture_controls, ==, before_capture_controls);
  g_assert_cmpuint (fixture->controls, ==, before_controls);
  g_assert_cmpuint (fixture->cleanup_controls, ==, before_cleanup_controls);
  return inject_touch_idle (fixture);
}

void __wrap_fpi_usb_transfer_submit (FpiUsbTransfer *,
                                     guint,
                                     GCancellable *,
                                     FpiUsbTransferCallback,
                                     gpointer);

void
__wrap_fpi_usb_transfer_submit (FpiUsbTransfer *transfer, guint timeout,
                                GCancellable *cancellable, FpiUsbTransferCallback callback,
                                gpointer user_data)
{
  Fixture *fixture = g_object_get_data (G_OBJECT (transfer->device), "a921-fixture");
  Reply *reply = g_new0 (Reply, 1);

  reply->fixture = fixture;
  reply->transfer = transfer;
  reply->callback = callback;
  reply->user_data = user_data;

  if (transfer->type == FP_TRANSFER_CONTROL)
    {
      g_assert_cmpuint (timeout, >, 0);
      g_assert_cmpuint (timeout, <=, test_io_timeout_ms ());
    }
  else
    {
      g_assert_cmpint (transfer->type, ==, FP_TRANSFER_BULK);
      guint cap_phase = fixture->capture_controls % 4;
      if (fixture->expect_interactive && fixture->acquiring && cap_phase == 2)
        {
          g_assert_cmpuint (timeout, ==, 0);
        }
      else
        {
          g_assert_cmpuint (timeout, >, 0);
          if (fixture->expect_interactive && fixture->acquiring && cap_phase == 3 &&
              fixture->tls_image_wire_remaining == 0)
            g_assert_cmpuint (timeout, <=, A921_RELEASE_TIMEOUT_MS);
          else
            g_assert_cmpuint (timeout, <=, test_io_timeout_ms ());
        }
    }

  if (transfer->type == FP_TRANSFER_CONTROL && fixture->acquiring &&
      (transfer->request == 3 || transfer->request == 8))
    {
      g_assert_false (fixture->capture_pending);
      g_assert_null (fixture->link);
      g_assert_null (cancellable);
      g_assert_cmpuint (timeout, <=, 750);
      g_assert_cmpint (transfer->direction, ==, G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE);
      g_assert_cmpint (transfer->length, ==, 0);
      guint phase = fixture->cleanup_controls++ % 2;
      g_assert_cmpuint (transfer->request, ==, phase == 0 ? 3 : 8);
      g_assert_cmpuint (transfer->value, ==, phase == 0 ? 1 : 0x11);
      transfer->actual_length = 0;
      if (phase == 0 && fixture->mode == NATIVE_ABORT_ERROR)
        reply->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_FAILED, "simulated abort failure");
      if (phase == 1 && fixture->mode == NATIVE_SLEEP_ERROR)
        reply->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_FAILED, "simulated sleep failure");
    }
  else if (transfer->type == FP_TRANSFER_CONTROL && fixture->acquiring)
    {
      capture_control_reply (fixture, transfer, cancellable);
    }
  else if (transfer->type == FP_TRANSFER_CONTROL && fixture->mode >= SESSION_OK &&
           transfer->request != 6)
    {
      control_reply (fixture, transfer, cancellable);
    }
  else if (transfer->type == FP_TRANSFER_CONTROL)
    {
      if (fixture->mode >= SESSION_OK)
        g_assert_cmpuint (fixture->controls % 6, ==, 0);
      fixture->writes++;
      g_assert_cmpuint (transfer->request, ==, 6);
      g_assert_cmpint (transfer->length, >, 0);
      g_assert_cmpint (transfer->length, <=, 56);
      g_assert_cmpint (BIO_write (SSL_get_rbio (fixture->server), transfer->buffer,
                                  transfer->length), ==, transfer->length);
      transfer->actual_length = transfer->length;
      simulate_sensor (fixture);
    }
  else
    {
      fixture->reads++;
      g_assert_cmpuint (transfer->endpoint, ==, 0x81);
      guint cap_phase = fixture->capture_controls % 4;
      if (fixture->mode == USB_TIMEOUT ||
          (fixture->acquiring && fixture->mode == CAPTURE_INTERACTIVE_READ_TIMEOUT &&
           cap_phase == 3 && fixture->tls_image_wire_remaining > 0) ||
          (fixture->acquiring && !fixture->wire->len &&
           (fixture->mode == CAPTURE_NO_TOUCH || fixture->mode == CAPTURE_NO_RELEASE ||
            fixture->mode == CAPTURE_INTERACTIVE_RELEASE_TIMEOUT ||
            fixture->mode == NATIVE_NO_RELEASE)))
        {
          reply->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_TIMED_OUT, "simulated timeout");
        }
      else if (fixture->mode == CANCEL_IN_READ ||
               (fixture->mode == NATIVE_CANCEL_RELEASE && fixture->capture_pending && !fixture->wire->len))
        {
          g_cancellable_cancel (cancellable);
          reply->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "simulated cancellation");
        }
      else if (fixture->mode == UNEXPECTED_EVENT)
        {
          static const guint8 touch[] = {6, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0};
          memcpy (transfer->buffer, touch, sizeof touch);
          transfer->actual_length = sizeof touch;
        }
      else if (fixture->acquiring && !fixture->wire->len &&
               (fixture->delay_touch || fixture->delay_release ||
                fixture->mode == CAPTURE_INTERACTIVE_CANCEL_TOUCH ||
                fixture->mode == CAPTURE_INTERACTIVE_CANCEL_RELEASE))
        {
          g_assert_null (fixture->pending_bulk);
          fixture->pending_bulk = reply;
          if (cancellable)
            {
              reply->cancellable = g_object_ref (cancellable);
              reply->cancel_id = g_cancellable_connect (cancellable,
                                                        G_CALLBACK (on_bulk_cancelled),
                                                        reply, NULL);
            }
          if (cap_phase == 2)
            {
              if ((fixture->mode == CAPTURE_CONCURRENT ||
                   fixture->mode == CAPTURE_CONCURRENT_PRECANCEL) &&
                  !fixture->concurrent_tested)
                {
                  fixture->concurrent_tested = TRUE;
                  g_idle_add (run_concurrent_acquire, fixture);
                }
              else if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_TOUCH ||
                       (fixture->mode == NATIVE_ENROLL_MID_CANCEL && fixture->stage_count == 3))
                {
                  g_idle_add_full (G_PRIORITY_DEFAULT, cancel_session,
                                   g_object_ref (fixture->cancel), g_object_unref);
                }
              else if (fixture->delay_touch)
                {
                  g_idle_add (inject_touch_idle, fixture);
                }
            }
          else if (cap_phase == 3)
            {
              if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_RELEASE)
                g_idle_add_full (G_PRIORITY_DEFAULT, cancel_session,
                                 g_object_ref (fixture->cancel), g_object_unref);
              else if (fixture->delay_release)
                g_idle_add (inject_release_idle, fixture);
            }
          return;
        }
      else
        {
          guint limit = fixture->acquiring && fixture->mode == CAPTURE_SPLIT_EARLY_RELEASE ? 18 : 7;
          guint chunk = MIN (fixture->wire->len, limit);
          g_assert_cmpuint (chunk, >, 0);
          if (fixture->tls_image_wire_remaining > 0)
            {
              gsize used = MIN (chunk, fixture->tls_image_wire_remaining);
              fixture->tls_image_wire_remaining -= used;
            }
          memcpy (transfer->buffer, fixture->wire->data, chunk);
          g_byte_array_remove_range (fixture->wire, 0, chunk);
          transfer->actual_length = chunk;
        }
    }
  g_idle_add (complete, reply);
}

static void
ready (GObject *source, GAsyncResult *result, gpointer user_data)
{
  Fixture *fixture = user_data;

  fixture->completions++;
  if (fixture->mode >= SESSION_OK)
    fixture->link = a921_session_open_finish (FP_DEVICE (source), result, &fixture->error);
  else
    fixture->link = a921_link_open_finish (FP_DEVICE (source), result, &fixture->error);
  g_main_loop_quit (fixture->loop);
}

static void
image_ready (GObject *source, GAsyncResult *result, gpointer user_data)
{
  Fixture *fixture = user_data;

  fixture->image = a921_acquire_image_finish (FP_DEVICE (source), result, &fixture->error);
  g_main_loop_quit (fixture->loop);
}

static void
assert_capture_image_valid (FpImage *image, gboolean check_corners)
{
  g_assert_nonnull (image);
  g_assert_cmpint (fp_image_get_width (image), ==, 176);
  g_assert_cmpint (fp_image_get_height (image), ==, 64);
  gsize size;
  const guint8 *pixels = fp_image_get_data (image, &size);
  g_assert_cmpuint (size, ==, 11264);
  if (check_corners)
    {
      g_assert_cmpuint (pixels[0], ==, 20);
      g_assert_cmpuint (pixels[175], ==, 40);
      g_assert_cmpuint (pixels[63 * 176], ==, 10);
      g_assert_cmpuint (pixels[11263], ==, 30);
    }
}

static void
assert_reuse_rejected (FpDevice *device, Fixture *fixture, GCancellable *cancel)
{
  guint before_reads = fixture->reads;
  guint before_writes = fixture->writes;
  guint before_controls = fixture->controls;
  guint before_capture_controls = fixture->capture_controls;
  guint before_cleanup_controls = fixture->cleanup_controls;

  g_assert_false (fixture->link->ready_for_capture);
  g_assert_false (fixture->link->capture_in_flight);
  g_clear_error (&fixture->error);
  a921_acquire_image_async (device, fixture->link, 2000, cancel, image_ready, fixture);
  g_main_loop_run (fixture->loop);
  g_assert_null (fixture->image);
  g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT);
  g_assert_cmpuint (fixture->reads, ==, before_reads);
  g_assert_cmpuint (fixture->writes, ==, before_writes);
  g_assert_cmpuint (fixture->controls, ==, before_controls);
  g_assert_cmpuint (fixture->capture_controls, ==, before_capture_controls);
  g_assert_cmpuint (fixture->cleanup_controls, ==, before_cleanup_controls);
}

static void
check_capture (FpDevice *device, Fixture *fixture, GCancellable *cancel)
{
  fixture->acquiring = TRUE;
  if (fixture->mode == CAPTURE_OK)
    {
      for (guint i = 0; i < 6; i++)
        {
          a921_acquire_image_async (device, fixture->link, test_io_timeout_ms (), cancel, image_ready, fixture);
          g_main_loop_run (fixture->loop);
          g_assert_no_error (fixture->error);
          assert_capture_image_valid (fixture->image, TRUE);
          g_assert_cmpuint (fixture->capture_controls, ==, (i + 1) * 4);
          g_assert_cmpuint (fixture->link->capture_count, ==, i + 1);
          g_assert_cmpuint (fixture->link->capture.generation, ==, i + 1);
          g_assert_true (fixture->link->ready_for_capture);
          g_assert_false (fixture->link->capture_in_flight);
          g_clear_object (&fixture->image);
        }
    }
  else if (fixture->mode == CAPTURE_LIMIT_EXHAUSTED)
    {
      for (guint i = 0; i < A921_MAX_LINK_CAPTURES; i++)
        {
          a921_acquire_image_async (device, fixture->link, test_io_timeout_ms (), cancel, image_ready, fixture);
          g_main_loop_run (fixture->loop);
          g_assert_no_error (fixture->error);
          assert_capture_image_valid (fixture->image, FALSE);
          g_assert_cmpuint (fixture->link->capture_count, ==, i + 1);
          g_assert_cmpuint (fixture->link->capture.generation, ==, i + 1);
          g_assert_true (fixture->link->ready_for_capture == (i + 1 < A921_MAX_LINK_CAPTURES));
          g_clear_object (&fixture->image);
        }
      g_assert_cmpuint (fixture->capture_controls, ==, A921_MAX_LINK_CAPTURES * 4);
      assert_reuse_rejected (device, fixture, cancel);
      g_autoptr(GCancellable) pre_cancel = g_cancellable_new ();
      g_cancellable_cancel (pre_cancel);
      assert_reuse_rejected (device, fixture, pre_cancel);
    }
  else if (fixture->mode == CAPTURE_CONCURRENT ||
           fixture->mode == CAPTURE_CONCURRENT_PRECANCEL ||
           fixture->mode == CAPTURE_INTERACTIVE_OK ||
           fixture->mode == CAPTURE_INTERACTIVE_KEEPALIVE)
    {
      fixture->expect_interactive = TRUE;
      fixture->delay_touch = TRUE;
      fixture->delay_release = TRUE;
      a921_acquire_image_async (device, fixture->link, 0, cancel, image_ready, fixture);
      g_main_loop_run (fixture->loop);
      g_assert_no_error (fixture->error);
      assert_capture_image_valid (fixture->image, FALSE);
      g_assert_cmpuint (fixture->capture_controls, ==, 4);
      g_assert_cmpuint (fixture->link->capture_count, ==, 1);
      g_assert_true (fixture->link->ready_for_capture);
      g_assert_false (fixture->link->capture_in_flight);
      if (fixture->mode == CAPTURE_CONCURRENT ||
          fixture->mode == CAPTURE_CONCURRENT_PRECANCEL)
        g_assert_true (fixture->concurrent_checked);
      g_clear_object (&fixture->image);
    }
  else if (fixture->mode == CAPTURE_INTERACTIVE_RELEASE_TIMEOUT)
    {
      fixture->expect_interactive = TRUE;
      a921_acquire_image_async (device, fixture->link, 0, cancel, image_ready, fixture);
      g_main_loop_run (fixture->loop);
      g_assert_no_error (fixture->error);
      assert_capture_image_valid (fixture->image, FALSE);
      g_assert_cmpuint (fixture->capture_controls, ==, 4);
      g_assert_cmpuint (fixture->link->capture_count, ==, 1);
      g_assert_true (fixture->link->ready_for_capture);
      g_assert_false (fixture->link->capture_in_flight);
      g_clear_object (&fixture->image);
    }
  else if (fixture->mode == CAPTURE_PRECANCEL_READY)
    {
      g_autoptr(GCancellable) pre_cancel = g_cancellable_new ();
      guint before_reads = fixture->reads;
      guint before_writes = fixture->writes;

      g_cancellable_cancel (pre_cancel);
      a921_acquire_image_async (device, NULL, 2000, pre_cancel, image_ready, fixture);
      g_main_loop_run (fixture->loop);
      g_assert_null (fixture->image);
      g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT);
      g_assert_cmpuint (fixture->capture_controls, ==, 0);
      g_assert_cmpuint (fixture->reads, ==, before_reads);
      g_assert_cmpuint (fixture->writes, ==, before_writes);
      g_clear_error (&fixture->error);

      a921_acquire_image_async (device, fixture->link, 0, pre_cancel, image_ready, fixture);
      g_main_loop_run (fixture->loop);
      g_assert_null (fixture->image);
      g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
      g_assert_cmpuint (fixture->capture_controls, ==, 0);
      g_assert_cmpuint (fixture->reads, ==, before_reads);
      g_assert_cmpuint (fixture->writes, ==, before_writes);
      assert_reuse_rejected (device, fixture, pre_cancel);
    }
  else
    {
      guint timeout_ms = fixture->mode >= CAPTURE_RELEASE_TRAILING_TLS &&
                         fixture->mode != CAPTURE_TRAILING_AFTER_RELEASE ? 0 : 2000;
      if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_TOUCH)
        {
          fixture->expect_interactive = TRUE;
          fixture->delay_touch = TRUE;
        }
      else if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_RELEASE)
        {
          fixture->expect_interactive = TRUE;
          fixture->delay_release = TRUE;
        }
      else if (fixture->mode == CAPTURE_CANCEL_CLEAR_AFTER ||
               fixture->mode == CAPTURE_INTERACTIVE_READ_TIMEOUT ||
               fixture->mode == CAPTURE_RELEASE_TRAILING_TLS)
        {
          fixture->expect_interactive = TRUE;
        }

      a921_acquire_image_async (device, fixture->link, timeout_ms, cancel, image_ready, fixture);
      g_main_loop_run (fixture->loop);
      g_assert_null (fixture->image);
      if (fixture->mode == CAPTURE_NO_TOUCH)
        {
          g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
          g_assert_cmpuint (fixture->capture_controls, ==, 2);
        }
      else if (fixture->mode == CAPTURE_NO_RELEASE ||
               fixture->mode == CAPTURE_INTERACTIVE_READ_TIMEOUT)
        {
          g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
          g_assert_cmpuint (fixture->capture_controls, ==, 3);
        }
      else if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_TOUCH)
        {
          g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
          g_assert_cmpuint (fixture->capture_controls, ==, 2);
        }
      else if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_RELEASE)
        {
          g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
          g_assert_cmpuint (fixture->capture_controls, ==, 3);
        }
      else if (fixture->mode == CAPTURE_CANCEL_CLEAR_AFTER)
        {
          g_assert_error (fixture->error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
          g_assert_cmpuint (fixture->capture_controls, ==, 4);
        }
      else if (fixture->mode == CAPTURE_EARLY_RELEASE || fixture->mode == CAPTURE_SPLIT_EARLY_RELEASE)
        {
          g_assert_error (fixture->error, FP_DEVICE_RETRY, FP_DEVICE_RETRY_TOO_SHORT);
          g_assert_cmpuint (fixture->capture_controls, ==,
                            fixture->mode == CAPTURE_SPLIT_EARLY_RELEASE ? 2 : 3);
        }
      else
        {
          g_assert_error (fixture->error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO);
          g_assert_cmpuint (fixture->capture_controls, ==, 3);
        }

      g_assert_cmpuint (fixture->link->capture_count, ==, 0);
      if (fixture->mode == CAPTURE_INTERACTIVE_CANCEL_TOUCH ||
          fixture->mode == CAPTURE_INTERACTIVE_CANCEL_RELEASE ||
          fixture->mode == CAPTURE_CANCEL_CLEAR_AFTER)
        {
          g_autoptr(GCancellable) fresh_cancel = g_cancellable_new ();
          assert_reuse_rejected (device, fixture, fresh_cancel);
        }
      assert_reuse_rejected (device, fixture, cancel);
    }
}

#define A921_TYPE_TEST_IMAGE_DEVICE (a921_test_image_device_get_type ())
G_DECLARE_FINAL_TYPE (A921TestImageDevice, a921_test_image_device, A921, TEST_IMAGE_DEVICE, FpImageDevice)

struct _A921TestImageDevice
{
  FpImageDevice parent;
};

G_DEFINE_TYPE (A921TestImageDevice, a921_test_image_device, FP_TYPE_IMAGE_DEVICE)

static void
native_session_opened (GObject *source, GAsyncResult *result, gpointer user_data)
{
  Fixture *fixture = g_object_get_data (source, "a921-fixture");
  GError *error = NULL;

  fixture->link = a921_session_open_finish (FP_DEVICE (source), result, &error);
  fpi_image_device_activate_complete (FP_IMAGE_DEVICE (source), error);
}

static void
native_activate (FpImageDevice *device)
{
  Fixture *fixture = g_object_get_data (G_OBJECT (device), "a921-fixture");

  if (fixture->link)
    {
      fpi_image_device_activate_complete (device, NULL);
      return;
    }

  fixture->acquiring = FALSE;
  SSL_free (fixture->server);
  fixture->server = make_server_ssl (&fixture->peer);
  g_autoptr(GBytes) packet = g_bytes_new_static (key_packet, sizeof key_packet);
  a921_session_open_async (FP_DEVICE (device), session_id, packet, &fixture->user,
                           2000, fpi_device_get_cancellable (FP_DEVICE (device)),
                           native_session_opened, NULL);
}

static void
native_sensor_stopped (GObject *source, GAsyncResult *result, gpointer user_data)
{
  GError *error = NULL;

  a921_session_stop_finish (FP_DEVICE (source), result, &error);
  fpi_image_device_deactivate_complete (FP_IMAGE_DEVICE (source), error);
}

static void
native_deactivate (FpImageDevice *device)
{
  Fixture *fixture = g_object_get_data (G_OBJECT (device), "a921-fixture");

  if (fixture->capture_pending)
    return;

  g_clear_pointer (&fixture->link, a921_link_free);
  a921_session_stop_async (FP_DEVICE (device), native_sensor_stopped, NULL);
}

static void
native_image_ready (GObject *source, GAsyncResult *result, gpointer user_data)
{
  Fixture *fixture = g_object_get_data (source, "a921-fixture");
  FpiImageDeviceState state;

  fixture->capture_pending = FALSE;
  g_object_get (source, "fpi-image-device-state", &state, NULL);
  a921_image_device_report_capture (FP_IMAGE_DEVICE (source), result);
  if (state == FPI_IMAGE_DEVICE_STATE_DEACTIVATING)
    native_deactivate (FP_IMAGE_DEVICE (source));
}

static void
native_state_changed (FpImageDevice *device, FpiImageDeviceState state, gpointer user_data)
{
  Fixture *fixture = g_object_get_data (G_OBJECT (device), "a921-fixture");

  if (state != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    return;

  fixture->acquiring = TRUE;
  fixture->capture_pending = TRUE;
  fixture->stage_count++;
  if (fixture->mode == NATIVE_ENROLL_MID_CANCEL && fixture->stage_count == 3)
    fixture->delay_touch = TRUE;
  guint timeout_ms = fixture->mode >= NATIVE_ENROLL_AND_VERIFY ? 0 : test_io_timeout_ms ();
  a921_acquire_image_async (FP_DEVICE (device), fixture->link, timeout_ms,
                            fpi_device_get_cancellable (FP_DEVICE (device)),
                            native_image_ready, NULL);
}

static void
native_open (FpImageDevice *device)
{
  fpi_image_device_open_complete (device, NULL);
}

static void
native_close (FpImageDevice *device)
{
  fpi_image_device_close_complete (device, NULL);
}

static void
a921_test_image_device_init (A921TestImageDevice *device)
{
  g_signal_connect (device, "fpi-image-device-state-changed",
                    G_CALLBACK (native_state_changed), NULL);
}

static void
a921_test_image_device_class_init (A921TestImageDeviceClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *image_class = FP_IMAGE_DEVICE_CLASS (klass);

  dev_class->id = "a921-test";
  dev_class->full_name = "Synthetic A921 image device";
  dev_class->type = FP_DEVICE_TYPE_VIRTUAL;
  image_class->img_open = native_open;
  image_class->img_close = native_close;
  image_class->activate = native_activate;
  image_class->deactivate = native_deactivate;
}

static void
enroll_progress_cb (FpDevice *device, gint completed_stages, FpPrint *print,
                    gpointer user_data, GError *error)
{
  Fixture *fixture = user_data;

  g_assert_no_error (error);
  g_assert_nonnull (print);
  fixture->enroll_stages_reported++;
  g_assert_cmpint (completed_stages, ==, (gint) fixture->enroll_stages_reported);
}

static void
check_native_capture (FpDevice *device, Fixture *fixture, GCancellable *cancel)
{
  g_autoptr(GError) error = NULL;
  g_assert_true (fp_device_open_sync (device, NULL, &error));
  g_assert_no_error (error);

  if (fixture->mode == NATIVE_ENROLL_AND_VERIFY)
    {
      fixture->expect_interactive = TRUE;
      g_autoptr(FpPrint) template = fp_print_new (device);
      fp_print_set_finger (template, FP_FINGER_RIGHT_INDEX);
      fp_print_set_username (template, "synthetic-user");

      g_autoptr(FpPrint) enrolled = fp_device_enroll_sync (device, g_object_ref (template),
                                                           NULL, enroll_progress_cb,
                                                           fixture, &error);
      g_assert_no_error (error);
      g_assert_nonnull (enrolled);
      g_assert_cmpuint (fixture->enroll_stages_reported, ==, 5);
      g_assert_cmpuint (fixture->capture_controls, ==, 20);
      g_assert_cmpuint (fixture->cleanup_controls, ==, 2);
      g_assert_null (fixture->link);

      gboolean match = FALSE;
      g_autoptr(FpPrint) verify_print = NULL;
      fixture->use_pattern_b = FALSE;
      g_assert_true (fp_device_verify_sync (device, enrolled, NULL, NULL, NULL,
                                            &match, &verify_print, &error));
      g_assert_no_error (error);
      g_assert_true (match);
      g_assert_cmpuint (fixture->capture_controls, ==, 24);
      g_assert_cmpuint (fixture->cleanup_controls, ==, 4);
      g_assert_null (fixture->link);

      match = TRUE;
      g_clear_object (&verify_print);
      fixture->use_pattern_b = TRUE;
      g_assert_true (fp_device_verify_sync (device, enrolled, NULL, NULL, NULL,
                                            &match, &verify_print, &error));
      g_assert_no_error (error);
      g_assert_false (match);
      g_assert_nonnull (verify_print);
      FpImage *b_image = fp_print_get_image (verify_print);
      g_assert_nonnull (b_image);
      GPtrArray *b_minutiae = fp_image_get_minutiae (b_image);
      g_assert_nonnull (b_minutiae);
      g_assert_cmpuint (b_minutiae->len, >=, 10);
      g_assert_cmpuint (fixture->capture_controls, ==, 28);
      g_assert_cmpuint (fixture->cleanup_controls, ==, 6);
      g_assert_null (fixture->link);

      g_assert_true (fp_device_close_sync (device, NULL, &error));
      g_assert_no_error (error);
      return;
    }

  if (fixture->mode == NATIVE_ENROLL_MID_CANCEL)
    {
      fixture->expect_interactive = TRUE;
      g_autoptr(FpPrint) template = fp_print_new (device);
      fp_print_set_finger (template, FP_FINGER_RIGHT_INDEX);
      fp_print_set_username (template, "synthetic-user");

      g_autoptr(FpPrint) enrolled = fp_device_enroll_sync (device, g_object_ref (template),
                                                           cancel, enroll_progress_cb,
                                                           fixture, &error);
      g_assert_null (enrolled);
      g_assert_error (error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
      g_assert_cmpuint (fixture->enroll_stages_reported, ==, 2);
      g_assert_cmpuint (fixture->stage_count, ==, 3);
      g_assert_false (fixture->capture_pending);
      g_assert_null (fixture->link);
      g_assert_cmpuint (fixture->cleanup_controls, ==, 2);
      g_clear_error (&error);

      g_assert_true (fp_device_close_sync (device, NULL, &error));
      g_assert_no_error (error);
      return;
    }

  g_autoptr(FpImage) image = fp_device_capture_sync (device, TRUE, cancel, &error);
  if (fixture->mode == NATIVE_CAPTURE_OK)
    {
      g_assert_no_error (error);
      assert_capture_image_valid (image, TRUE);
      g_assert_cmpuint (fixture->capture_controls, ==, 4);
      GPtrArray *minutiae = fp_image_get_minutiae (image);
      g_assert_nonnull (minutiae);
      g_assert_cmpuint (minutiae->len, >=, 10);
    }
  else
    {
      g_assert_null (image);
      if (fixture->mode == NATIVE_NO_RELEASE)
        {
          g_assert_error (error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
        }
      else if (fixture->mode == NATIVE_CANCEL_RELEASE)
        {
          g_assert_error (error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
        }
      else
        {
          g_assert_error (error, G_IO_ERROR, G_IO_ERROR_FAILED);
          if (fixture->mode == NATIVE_ABORT_ERROR)
            g_assert_cmpstr (error->message, ==, "simulated abort failure");
          else
            g_assert_cmpstr (error->message, ==, "simulated sleep failure");
        }
      g_assert_cmpuint (fixture->capture_controls, ==, fixture->mode <= NATIVE_CANCEL_RELEASE ? 3 : 4);
      g_clear_error (&error);
    }

  g_assert_cmpuint (fixture->cleanup_controls, ==, 2);
  g_assert_true (fp_device_close_sync (device, NULL, &error));
  g_assert_no_error (error);
}

static void
run_case (Mode mode)
{
  struct a921_tls_psk user = {.identity = "synthetic-only", .key = {0x5c}};
  struct a921_tls_psk peer = user;

  if (mode == WRONG_KEY)
    peer.key[0] ^= 0xff;

  SSL *server = make_server_ssl (&peer);
  g_autoptr(FpDevice) device = g_object_new (mode >= NATIVE_CAPTURE_OK ?
                                             A921_TYPE_TEST_IMAGE_DEVICE : FPI_TYPE_DEVICE_FAKE, NULL);
  g_autoptr(GCancellable) cancel = g_cancellable_new ();
  g_autoptr(GMainLoop) loop = g_main_loop_new (NULL, FALSE);
  g_autoptr(GByteArray) wire = g_byte_array_new ();
  Fixture fixture = {
    .server = server,
    .peer = peer,
    .user = user,
    .wire = wire,
    .loop = loop,
    .device = device,
    .cancel = cancel,
    .mode = mode
  };
  g_object_set_data (G_OBJECT (device), "a921-fixture", &fixture);
  if (mode == PRE_CANCEL)
    g_cancellable_cancel (cancel);

  if (mode >= SESSION_OK)
    {
      g_autoptr(GBytes) packet = g_bytes_new_static (key_packet, sizeof key_packet);
      a921_session_open_async (FP_DEVICE (device), session_id, packet, &user,
                               mode == SESSION_DEADLINE ? 80 : test_io_timeout_ms (),
                               cancel, ready, &fixture);
    }
  else
    {
      a921_link_open_async (FP_DEVICE (device), &user, test_io_timeout_ms (), cancel, ready, &fixture);
    }
  memset (user.key, 0, sizeof user.key);
  g_main_loop_run (loop);
  g_assert_cmpuint (fixture.completions, ==, 1);
  if (mode == HOST_OK || mode == SESSION_OK || mode >= CAPTURE_OK)
    {
      g_assert_no_error (fixture.error);
      g_assert_nonnull (fixture.link);
      g_assert_true (SSL_is_init_finished (fixture.link->ssl));
      g_assert_cmpuint (fixture.reads, >, 1);
      g_assert_cmpuint (fixture.writes, >, 1);
      if (mode >= SESSION_OK)
        g_assert_cmpuint (fixture.controls, ==, 6);
      if (mode >= NATIVE_CAPTURE_OK)
        check_native_capture (device, &fixture, cancel);
      else if (mode >= CAPTURE_OK)
        check_capture (device, &fixture, cancel);
      g_clear_pointer (&fixture.link, a921_link_free);
    }
  else if (mode >= SESSION_OK)
    {
      g_assert_null (fixture.link);
      g_assert_cmpuint (fixture.writes, ==, 0);
      if (mode == SESSION_CANCEL_SETTLE)
        {
          g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
          g_assert_cmpuint (fixture.controls, ==, 4);
        }
      else if (mode == SESSION_UNKNOWN_FIRMWARE)
        {
          g_assert_error (fixture.error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_NOT_SUPPORTED);
          g_assert_cmpuint (fixture.controls, ==, 1);
        }
      else if (mode == SESSION_DEADLINE)
        {
          g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
          g_assert_cmpuint (fixture.controls, <=, 4);
        }
      else
        {
          g_assert_error (fixture.error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO);
          g_assert_cmpuint (fixture.controls, ==,
                            mode == SESSION_BAD_INIT ? 1 : mode == SESSION_SHORT_SET ? 4 : 5);
        }
    }
  else
    {
      g_assert_null (fixture.link);
      if (mode == WRONG_KEY)
        g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_FAILED);
      else if (mode == USB_TIMEOUT)
        g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
      else if (mode == UNEXPECTED_EVENT)
        g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_INVALID_DATA);
      else
        g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
      if (mode == PRE_CANCEL)
        g_assert_cmpuint (fixture.reads + fixture.writes, ==, 0);
      else if (mode != WRONG_KEY)
        g_assert_cmpuint (fixture.reads, ==, 1);
    }
  g_clear_error (&fixture.error);
  SSL_free (fixture.server);
}

int
main (void)
{
  for (Mode mode = HOST_OK; mode <= NATIVE_ENROLL_MID_CANCEL; mode++)
    run_case (mode);
  return 0;
}
