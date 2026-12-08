/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "drivers_api.h"
#include "fpca921-io.h"
#include "fpca921-session.h"
#include "fpca921-usb.h"

#include <string.h>

enum {
  INIT_REQUEST = 0x01,
  ABORT_REQUEST = 0x03,
  TLS_INIT_REQUEST = 0x05,
  POWER_REQUEST = 0x08,
  GET_KEY_REQUEST = 0x0b,
  SET_KEY_REQUEST = 0x0d,
  CLEAR_IMAGE_REQUEST = 0x11,
  POWER_S0 = 0x10,
  POWER_SX = 0x11,
  CLEANUP_TRANSFER_MS = 750,
  KEY_SETTLE_MS = 100,
  INIT_SIZE = 50
};

typedef enum {
  SEND_INIT,
  READ_INIT,
  WAKE,
  CLEAR_IMAGE,
  SET_KEY,
  KEY_SETTLE,
  READ_KEY,
  START_TLS,
  HANDSHAKE
} OpenPhase;

typedef struct
{
  OpenPhase           phase;
  gint64              deadline;
  uint8_t             session[A921_SESSION_ID_SIZE];
  GBytes             *key_packet;
  struct a921_tls_psk psk;
  struct a921_stream  init;
  gsize               init_received;
} SessionState;

static void
state_free (SessionState *state)
{
  g_bytes_unref (state->key_packet);
  OPENSSL_cleanse (state->psk.key, sizeof state->psk.key);
  g_free ((char *) state->psk.identity);
  g_free (state);
}

static void session_step (GTask *task);

static gboolean
settled (gpointer user_data)
{
  GTask *task = user_data;
  SessionState *state = g_task_get_task_data (task);

  state->phase = READ_KEY;
  session_step (task);
  return G_SOURCE_REMOVE;
}

static void
control_done (FpiUsbTransfer *transfer, FpDevice *device, gpointer user_data,
              GError *error)
{
  g_autoptr(GTask) task = user_data;
  SessionState *state = g_task_get_task_data (task);

  if (error)
    {
      g_task_return_error (task, error);
      return;
    }

  if (transfer->actual_length != transfer->length ||
      (state->phase == READ_KEY &&
       CRYPTO_memcmp (transfer->buffer, g_bytes_get_data (state->key_packet, NULL),
                      A921_KEY_PACKET_SIZE) != 0))
    {
      g_task_return_new_error (task, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                               "Invalid A921 control reply at phase %d", state->phase);
      return;
    }

  state->phase++;
  session_step (task);
}

static void
send_control (GTask *task, guint timeout, guint8 request, guint16 value,
              gboolean in, const guint8 *data, gsize size)
{
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (g_task_get_source_object (task));

  fpi_usb_transfer_fill_control (transfer,
                                 in ? G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST :
                                 G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                 G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                 G_USB_DEVICE_RECIPIENT_DEVICE,
                                 request, value, 0, size);
  if (request == SET_KEY_REQUEST || request == GET_KEY_REQUEST)
    {
      g_assert_cmpuint (size, ==, A921_KEY_PACKET_SIZE);
      fpi_usb_transfer_set_sensitive (transfer, a921_key_packet_free);
    }
  if (data)
    memcpy (transfer->buffer, data, size);
  fpi_usb_transfer_submit (transfer, timeout, g_task_get_cancellable (task),
                           control_done, g_object_ref (task));
}

static void
init_read (GObject *source, GAsyncResult *result, gpointer user_data)
{
  g_autoptr(GTask) task = user_data;
  GError *error = NULL;
  g_autoptr(GBytes) bytes = a921_read_bulk_finish (FP_DEVICE (source), result, &error);
  SessionState *state = g_task_get_task_data (task);

  if (!bytes)
    {
      g_task_return_error (task, error);
      return;
    }

  gsize size, used, frame_size;
  const uint8_t *data = g_bytes_get_data (bytes, &size);
  const uint8_t *frame;
  if (size > INIT_SIZE - state->init_received)
    goto invalid;
  state->init_received += size;

  enum a921_stream_result frame_result = a921_stream_read (&state->init, data, size,
                                                           &used, &frame, &frame_size);
  if (used != size || frame_result == A921_STREAM_FAILED ||
      (frame_result == A921_STREAM_NEED_MORE && state->init_received == INIT_SIZE))
    goto invalid;
  if (frame_result == A921_STREAM_FRAME)
    {
      struct a921_usb_event event;
      if (a921_usb_decode (frame, frame_size, &event) != A921_USB_INIT ||
          event.init.sensor != 0x04ec || event.init.hardware != 0x0331 ||
          event.init.width != A921_IMAGE_WIDTH || event.init.height != A921_IMAGE_HEIGHT)
        goto invalid;
      const char firmware[] = "024.26.0.39";
      if (memcmp (event.init.firmware, firmware, sizeof firmware) != 0)
        {
          g_task_return_new_error (task, FP_DEVICE_ERROR, FP_DEVICE_ERROR_NOT_SUPPORTED,
                                   "Unsupported A921 firmware");
          return;
        }
      state->phase = WAKE;
    }
  session_step (task);
  return;

invalid:
  g_task_return_new_error (task, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                           "Unexpected A921 INIT reply");
}

static void
linked (GObject *source, GAsyncResult *result, gpointer user_data)
{
  g_autoptr(GTask) task = user_data;
  GError *error = NULL;
  g_autoptr(A921Link) link = a921_link_open_finish (FP_DEVICE (source), result, &error);
  SessionState *state = g_task_get_task_data (task);

  if (!link)
    {
      g_task_return_error (task, error);
    }
  else if (g_get_monotonic_time () >= state->deadline)
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                               "A921 session initialization deadline exceeded");
    }
  else
    {
      memcpy (link->session, state->session, sizeof link->session);
      link->ready_for_capture = TRUE;
      g_task_return_pointer (task, g_steal_pointer (&link), (GDestroyNotify) a921_link_free);
    }
}

static void
session_step (GTask *task)
{
  if (g_task_return_error_if_cancelled (task))
    return;

  SessionState *state = g_task_get_task_data (task);
  gint64 remaining = state->deadline - g_get_monotonic_time ();
  if (remaining <= 0 || (state->phase == KEY_SETTLE && remaining <= KEY_SETTLE_MS * 1000))
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                               "A921 session initialization deadline exceeded");
      return;
    }

  guint timeout = (guint) ((remaining + 999) / 1000);
  FpDevice *device = g_task_get_source_object (task);
  GCancellable *cancel = g_task_get_cancellable (task);

  switch (state->phase)
    {
    case SEND_INIT:
      send_control (task, timeout, INIT_REQUEST, 1, FALSE, state->session, sizeof state->session);
      break;

    case READ_INIT:
      a921_read_bulk_async (device, timeout, cancel, init_read, g_object_ref (task));
      break;

    case WAKE:
      send_control (task, timeout, POWER_REQUEST, POWER_S0, FALSE, NULL, 0);
      break;

    case CLEAR_IMAGE:
      send_control (task, timeout, CLEAR_IMAGE_REQUEST, 0, FALSE, NULL, 0);
      break;

    case SET_KEY:
      send_control (task, timeout, SET_KEY_REQUEST, 0, FALSE,
                    g_bytes_get_data (state->key_packet, NULL), A921_KEY_PACKET_SIZE);
      break;

    case KEY_SETTLE:
      {
        g_autoptr(GSource) timer = g_timeout_source_new (KEY_SETTLE_MS);
        g_source_set_callback (timer, settled, g_object_ref (task), g_object_unref);
        g_source_attach (timer, g_task_get_context (task));
      }
      break;

    case READ_KEY:
      send_control (task, timeout, GET_KEY_REQUEST, 0, TRUE, NULL, A921_KEY_PACKET_SIZE);
      break;

    case START_TLS:
      send_control (task, timeout, TLS_INIT_REQUEST, 1, FALSE, NULL, 0);
      break;

    case HANDSHAKE:
      a921_link_open_async (device, &state->psk, timeout, cancel, linked, g_object_ref (task));
      break;
    }
}

void
a921_session_open_async (FpDevice *device, const uint8_t session[A921_SESSION_ID_SIZE],
                         GBytes *key_packet, const struct a921_tls_psk *psk,
                         guint timeout_ms, GCancellable *cancellable,
                         GAsyncReadyCallback callback, gpointer user_data)
{
  g_autoptr(GTask) task = g_task_new (device, cancellable, callback, user_data);
  g_task_set_source_tag (task, a921_session_open_async);
  if (!session || !key_packet || g_bytes_get_size (key_packet) != A921_KEY_PACKET_SIZE ||
      !psk || !psk->identity || !psk->identity[0] || !timeout_ms)
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT,
                               "Invalid A921 session parameters");
      return;
    }

  SessionState *state = g_new0 (SessionState, 1);
  state->deadline = g_get_monotonic_time () + (gint64) timeout_ms * 1000;
  memcpy (state->session, session, sizeof state->session);
  state->key_packet = g_bytes_ref (key_packet);
  state->psk.identity = g_strdup (psk->identity);
  memcpy (state->psk.key, psk->key, sizeof state->psk.key);
  g_task_set_task_data (task, state, (GDestroyNotify) state_free);
  session_step (task);
}

A921Link *
a921_session_open_finish (FpDevice *device, GAsyncResult *result, GError **error)
{
  g_return_val_if_fail (g_task_is_valid (result, device), NULL);
  g_return_val_if_fail (g_async_result_is_tagged (result, a921_session_open_async), NULL);
  return g_task_propagate_pointer (G_TASK (result), error);
}

static void cleanup_control (GTask  *task,
                             guint8  request,
                             guint16 value);

static void
cleanup_done (FpiUsbTransfer *transfer, FpDevice *device, gpointer user_data, GError *error)
{
  g_autoptr(GTask) task = user_data;
  g_autoptr(GError) transfer_error = error;

  if (!transfer_error && transfer->actual_length != transfer->length)
    transfer_error = fpi_device_error_new (FP_DEVICE_ERROR_PROTO);

  if (transfer->request == ABORT_REQUEST)
    {
      if (transfer_error)
        g_task_set_task_data (task, g_steal_pointer (&transfer_error), (GDestroyNotify) g_error_free);
      cleanup_control (task, POWER_REQUEST, POWER_SX);
      return;
    }

  GError *abort_error = g_task_get_task_data (task);
  if (abort_error)
    g_task_return_error (task, g_error_copy (abort_error));
  else if (transfer_error)
    g_task_return_error (task, g_steal_pointer (&transfer_error));
  else
    g_task_return_boolean (task, TRUE);
}

static void
cleanup_control (GTask *task, guint8 request, guint16 value)
{
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (g_task_get_source_object (task));

  fpi_usb_transfer_fill_control (transfer, G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                 G_USB_DEVICE_REQUEST_TYPE_VENDOR, G_USB_DEVICE_RECIPIENT_DEVICE,
                                 request, value, 0, 0);
  fpi_usb_transfer_submit (transfer, CLEANUP_TRANSFER_MS, NULL, cleanup_done, g_object_ref (task));
}

void
a921_session_stop_async (FpDevice *device, GAsyncReadyCallback callback, gpointer user_data)
{
  g_autoptr(GTask) task = g_task_new (device, NULL, callback, user_data);

  g_task_set_source_tag (task, a921_session_stop_async);
  cleanup_control (task, ABORT_REQUEST, 1);
}

gboolean
a921_session_stop_finish (FpDevice *device, GAsyncResult *result, GError **error)
{
  g_return_val_if_fail (g_task_is_valid (result, device), FALSE);
  g_return_val_if_fail (g_async_result_is_tagged (result, a921_session_stop_async), FALSE);
  return g_task_propagate_boolean (G_TASK (result), error);
}
