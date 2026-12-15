/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define FP_COMPONENT "fpca921"
#include "drivers_api.h"
#include "fpca921-acquire.h"
#include "fpca921-capture.h"
#include "fpca921-io.h"
#include "fpca921-usb.h"

#include <openssl/err.h>
#include <string.h>

enum {
  ARM_REQUEST = 2,
  IMAGE_REQUEST = 9,
  CLEAR_IMAGE_REQUEST = 0x11,
  MAX_CAPTURE_WIRE = 64 * 1024,
  MAX_WAIT_WIRE = 256 * 1024
};

typedef enum {
  CLEAR_BEFORE_ARM,
  ARM,
  WAIT_TOUCH,
  GET_IMAGE,
  READ_IMAGE,
  WAIT_RELEASE,
  CLEAR_AFTER_IMAGE,
  SHORT_TOUCH
} AcquirePhase;

typedef struct
{
  A921Link          *link;
  AcquirePhase       phase;
  gboolean           interactive;
  gint64             deadline;
  gint64             active_deadline;
  gsize              wait_received;
  gsize              image_received;
  uint64_t           generation;
  struct a921_stream plaintext;
  FpImage           *image;
} AcquireState;

static void
state_free (AcquireState *state)
{
  OPENSSL_cleanse (&state->plaintext, sizeof state->plaintext);
  if (state->image)
    OPENSSL_cleanse (state->image->data, A921_IMAGE_PIXELS);
  g_clear_object (&state->image);
  g_free (state);
}

static gboolean
link_is_clean_at_boundary (const A921Link *link, const struct a921_stream *plaintext)
{
  if (!link || !link->ssl || !SSL_is_init_finished (link->ssl))
    return FALSE;
  if (!a921_stream_at_boundary (&link->usb))
    return FALSE;
  if (plaintext && !a921_stream_at_boundary (plaintext))
    return FALSE;
  if (SSL_has_pending (link->ssl) ||
      BIO_ctrl_pending (SSL_get_rbio (link->ssl)) ||
      BIO_ctrl_pending (SSL_get_wbio (link->ssl)))
    return FALSE;
  if (link->capture.state != A921_IDLE)
    return FALSE;

  return TRUE;
}

static void
acquire_fail_return (GTask *task, GError *error)
{
  AcquireState *state = g_task_get_task_data (task);
  A921Link *link = g_steal_pointer (&state->link);

  if (link)
    {
      a921_capture_cancel (&link->capture);
      link->capture_in_flight = FALSE;
      link->ready_for_capture = FALSE;
    }

  g_task_return_error (task, error);
}

static void
acquire_succeed_return (GTask *task)
{
  GError *cancel_error = NULL;

  if (g_cancellable_set_error_if_cancelled (g_task_get_cancellable (task), &cancel_error))
    {
      acquire_fail_return (task, cancel_error);
      return;
    }

  AcquireState *state = g_task_get_task_data (task);
  gint64 deadline = state->interactive ? state->active_deadline : state->deadline;

  if (deadline <= 0 || g_get_monotonic_time () >= deadline)
    {
      acquire_fail_return (task, g_error_new_literal (G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                                                      "A921 capture deadline exceeded"));
      return;
    }

  if (!state->image || !link_is_clean_at_boundary (state->link, &state->plaintext))
    {
      acquire_fail_return (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
      return;
    }

  A921Link *link = g_steal_pointer (&state->link);

  link->capture_in_flight = FALSE;
  link->capture_count++;
  link->ready_for_capture = (link->capture_count < A921_MAX_LINK_CAPTURES);
  g_task_set_check_cancellable (task, FALSE);
  g_task_return_pointer (task, g_steal_pointer (&state->image), g_object_unref);
}

static void acquire_step (GTask *task);

static void
control_done (FpiUsbTransfer *transfer, FpDevice *device, gpointer user_data, GError *error)
{
  g_autoptr(GTask) task = user_data;
  AcquireState *state = g_task_get_task_data (task);

  if (error)
    {
      acquire_fail_return (task, error);
      return;
    }
  if (transfer->actual_length != transfer->length)
    {
      acquire_fail_return (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
      return;
    }

  if (state->phase == CLEAR_AFTER_IMAGE)
    {
      acquire_succeed_return (task);
      return;
    }

  if (state->interactive && state->phase == CLEAR_BEFORE_ARM)
    state->active_deadline = 0;

  state->phase++;
  acquire_step (task);
}

static void
control (GTask *task, guint timeout, guint8 request, guint16 value,
         const guint8 *data, gsize size)
{
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (g_task_get_source_object (task));

  fpi_usb_transfer_fill_control (transfer, G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                 G_USB_DEVICE_REQUEST_TYPE_VENDOR, G_USB_DEVICE_RECIPIENT_DEVICE,
                                 request, value, 0, size);
  if (size)
    memcpy (transfer->buffer, data, size);
  fpi_usb_transfer_submit (transfer, timeout, g_task_get_cancellable (task),
                           control_done, g_object_ref (task));
}

static void
rotate_image (AcquireState *state, const guint8 *pixels)
{
  state->image = fp_image_new (A921_IMAGE_HEIGHT, A921_IMAGE_WIDTH);
  for (guint y = 0; y < A921_IMAGE_HEIGHT; y++)
    for (guint x = 0; x < A921_IMAGE_WIDTH; x++)
      state->image->data[(A921_IMAGE_WIDTH - 1 - x) * A921_IMAGE_HEIGHT + y] =
        pixels[y * A921_IMAGE_WIDTH + x];
}

static gboolean
read_plaintext (AcquireState *state)
{
  SSL *ssl = state->link->ssl;
  guint8 chunk[2048];

  while (TRUE)
    {
      ERR_clear_error ();
      int n = SSL_read (ssl, chunk, sizeof chunk);
      if (n <= 0)
        {
          int error = SSL_get_error (ssl, n);
          OPENSSL_cleanse (chunk, sizeof chunk);
          return error == SSL_ERROR_WANT_READ;
        }

      gsize used, size;
      const guint8 *frame, *pixels;
      enum a921_stream_result result = a921_stream_read (&state->plaintext, chunk,
                                                         n, &used, &frame, &size);
      OPENSSL_cleanse (chunk, sizeof chunk);
      if (result == A921_STREAM_FAILED || used != (gsize) n)
        return FALSE;
      if (result == A921_STREAM_FRAME)
        {
          if (a921_capture_image (&state->link->capture, state->generation, frame, size,
                                  &pixels) != A921_CAPTURE_DELIVER_IMAGE)
            {
              const uint8_t *expected_session = state->link->session;
              if (size >= A921_HEADER_SIZE + A921_SESSION_ID_SIZE)
                fp_dbg ("A921 capture_image failed: size=%zu expected=%02x%02x%02x%02x got=%02x%02x%02x%02x",
                        size,
                        expected_session[0], expected_session[1],
                        expected_session[2], expected_session[3],
                        frame[A921_HEADER_SIZE], frame[A921_HEADER_SIZE + 1],
                        frame[A921_HEADER_SIZE + 2], frame[A921_HEADER_SIZE + 3]);
              else
                fp_dbg ("A921 capture_image failed: size=%zu", size);
              return FALSE;
            }
          rotate_image (state, pixels);
          return TRUE;
        }
    }
}

static gboolean
is_empty_keepalive_frame (const guint8 *frame, gsize frame_size)
{
  uint32_t raw_type = 0;

  return frame_size == A921_HEADER_SIZE &&
         a921_frame_header (frame, frame_size, &raw_type) &&
         raw_type == 5;
}

static gboolean
feed_capture (AcquireState *state, GBytes *bytes)
{
  gsize size, offset = 0;
  const guint8 *data = g_bytes_get_data (bytes, &size);

  while (offset < size)
    {
      const guint8 *frame;
      gsize used, frame_size;
      enum a921_stream_result result = a921_stream_read (&state->link->usb, data + offset,
                                                         size - offset, &used,
                                                         &frame, &frame_size);
      offset += used;
      if (result == A921_STREAM_FAILED)
        return FALSE;
      if (result == A921_STREAM_NEED_MORE)
        continue;

      if (state->phase == CLEAR_AFTER_IMAGE)
        return FALSE;

      struct a921_usb_event event;
      enum a921_usb_kind type = a921_usb_decode (frame, frame_size, &event);
      if (state->phase == GET_IMAGE && type != A921_USB_RELEASE)
        return FALSE;

      if (type == A921_USB_TLS_BYTES && state->phase == READ_IMAGE)
        {
          if (state->image ||
              BIO_write (SSL_get_rbio (state->link->ssl), event.payload, event.payload_size) !=
              (int) event.payload_size || !read_plaintext (state))
            return FALSE;
        }
      else if (state->phase == WAIT_TOUCH &&
               (type == A921_USB_TLS_BYTES ||
                (type == A921_USB_INVALID && is_empty_keepalive_frame (frame, frame_size))))
        {
          continue;
        }
      else if (state->phase == WAIT_RELEASE &&
               type == A921_USB_INVALID && is_empty_keepalive_frame (frame, frame_size))
        {
          continue;
        }
      else if (type == A921_USB_TOUCH || type == A921_USB_RELEASE)
        {
          enum a921_capture_result action = a921_capture_usb (&state->link->capture,
                                                              state->generation,
                                                              frame, frame_size);
          if (action == A921_CAPTURE_FAILED)
            return FALSE;
          if (action == A921_CAPTURE_SHORT_TOUCH)
            {
              if (offset != size)
                return FALSE;
              state->phase = SHORT_TOUCH;
              return TRUE;
            }
          if (action == A921_CAPTURE_FINGER_OFF)
            {
              state->phase = CLEAR_AFTER_IMAGE;
              state->active_deadline = 0;
            }
          if (action == A921_CAPTURE_REQUEST_IMAGE)
            {
              if (state->phase != WAIT_TOUCH)
                return FALSE;
              state->phase = GET_IMAGE;
            }
        }
      else
        {
          return FALSE;
        }
    }

  if (state->image)
    {
      SSL *ssl = state->link->ssl;
      if (SSL_has_pending (ssl) || BIO_ctrl_pending (SSL_get_rbio (ssl)) ||
          BIO_ctrl_pending (SSL_get_wbio (ssl)) ||
          !a921_stream_at_boundary (&state->plaintext))
        return FALSE;
      if (state->phase == CLEAR_AFTER_IMAGE)
        return a921_stream_at_boundary (&state->link->usb);
      if (state->phase != WAIT_RELEASE)
        state->active_deadline = g_get_monotonic_time () + (gint64) A921_RELEASE_TIMEOUT_MS * 1000;
      state->phase = WAIT_RELEASE;
    }
  return TRUE;
}

static void
bulk_done (GObject *source, GAsyncResult *result, gpointer user_data)
{
  g_autoptr(GTask) task = user_data;
  GError *error = NULL;
  g_autoptr(GBytes) bytes = a921_read_bulk_finish (FP_DEVICE (source), result, &error);
  AcquireState *state = g_task_get_task_data (task);

  if (!bytes)
    {
      if (state->interactive && state->phase == WAIT_RELEASE && state->image != NULL &&
          (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT) ||
           g_error_matches (error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT)) &&
          a921_stream_at_boundary (&state->link->usb) &&
          a921_stream_at_boundary (&state->plaintext))
        {
          g_clear_error (&error);
          fp_dbg ("A921 finger-up event not received before release timeout; completing capture");
          a921_capture_cancel (&state->link->capture);
          if (FP_IS_IMAGE_DEVICE (source))
            fpi_image_device_report_finger_status (FP_IMAGE_DEVICE (source), FALSE);
          state->phase = CLEAR_AFTER_IMAGE;
          state->active_deadline = 0;
          acquire_step (task);
          return;
        }
      acquire_fail_return (task, error);
      return;
    }

  gsize size = g_bytes_get_size (bytes);
  if (state->phase == READ_IMAGE)
    {
      if (size > MAX_CAPTURE_WIRE - state->image_received)
        {
          acquire_fail_return (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
          return;
        }
      state->image_received += size;
    }
  else
    {
      if (size > MAX_WAIT_WIRE - state->wait_received)
        {
          acquire_fail_return (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
          return;
        }
      state->wait_received += size;
    }

  AcquirePhase phase_before = state->phase;
  if (!feed_capture (state, bytes))
    {
      acquire_fail_return (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
      return;
    }
  if (FP_IS_IMAGE_DEVICE (source))
    {
      if (phase_before == WAIT_TOUCH && state->phase != WAIT_TOUCH)
        fpi_image_device_report_finger_status (FP_IMAGE_DEVICE (source), TRUE);
      if (state->phase == CLEAR_AFTER_IMAGE || state->phase == SHORT_TOUCH)
        fpi_image_device_report_finger_status (FP_IMAGE_DEVICE (source), FALSE);
    }
  acquire_step (task);
}

static void
acquire_step (GTask *task)
{
  GCancellable *cancellable = g_task_get_cancellable (task);
  GError *cancel_error = NULL;

  if (g_cancellable_set_error_if_cancelled (cancellable, &cancel_error))
    {
      acquire_fail_return (task, cancel_error);
      return;
    }

  AcquireState *state = g_task_get_task_data (task);
  guint timeout = 0;

  if (!state->interactive)
    {
      gint64 remaining = state->deadline - g_get_monotonic_time ();
      if (remaining <= 0)
        {
          acquire_fail_return (task, g_error_new_literal (G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                                                          "A921 capture deadline exceeded"));
          return;
        }
      timeout = (guint) ((remaining + 999) / 1000);
    }
  else if (state->phase == WAIT_TOUCH)
    {
      state->active_deadline = 0;
      timeout = 0;
    }
  else
    {
      gint64 now = g_get_monotonic_time ();
      if (!state->active_deadline)
        state->active_deadline = now + (gint64) A921_ACTIVE_IO_TIMEOUT_MS * 1000;
      gint64 remaining = state->active_deadline - now;
      if (remaining <= 0)
        {
          acquire_fail_return (task, g_error_new_literal (G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                                                          "A921 capture active I/O deadline exceeded"));
          return;
        }
      timeout = (guint) ((remaining + 999) / 1000);
    }

  switch (state->phase)
    {
    case CLEAR_BEFORE_ARM:
    case CLEAR_AFTER_IMAGE:
      control (task, timeout, CLEAR_IMAGE_REQUEST, 0, NULL, 0);
      break;

    case ARM:
      state->generation = a921_capture_arm (&state->link->capture, TRUE, state->link->session);
      if (!state->generation)
        {
          acquire_fail_return (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
          return;
        }
      control (task, timeout, ARM_REQUEST, 1, state->link->session, sizeof state->link->session);
      break;

    case WAIT_TOUCH:
    case READ_IMAGE:
    case WAIT_RELEASE:
      a921_read_bulk_async (g_task_get_source_object (task), timeout,
                            cancellable, bulk_done, g_object_ref (task));
      break;

    case GET_IMAGE:
      if (a921_stream_at_boundary (&state->link->usb))
        control (task, timeout, IMAGE_REQUEST, 0, NULL, 0);
      else
        a921_read_bulk_async (g_task_get_source_object (task), timeout,
                              cancellable, bulk_done, g_object_ref (task));
      break;

    case SHORT_TOUCH:
      /* The outstanding image belongs to the old TLS session. */
      acquire_fail_return (task, fpi_device_retry_new (FP_DEVICE_RETRY_TOO_SHORT));
      break;
    }
}

void
a921_acquire_image_async (FpDevice *device, A921Link *link, guint timeout_ms,
                          GCancellable *cancellable, GAsyncReadyCallback callback,
                          gpointer user_data)
{
  g_autoptr(GTask) task = g_task_new (device, cancellable, callback, user_data);
  g_task_set_source_tag (task, a921_acquire_image_async);

  if (link && link->capture_in_flight)
    {
      g_task_set_check_cancellable (task, FALSE);
      g_task_return_error (task, fpi_device_error_new (FP_DEVICE_ERROR_BUSY));
      return;
    }

  if (!link || !link->ready_for_capture || link->capture_count >= A921_MAX_LINK_CAPTURES)
    {
      if (link)
        link->ready_for_capture = FALSE;
      g_task_set_check_cancellable (task, FALSE);
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT,
                               "Capture requires a ready A921 link");
      return;
    }

  link->ready_for_capture = FALSE;
  if (g_task_return_error_if_cancelled (task))
    return;

  if (!link_is_clean_at_boundary (link, NULL))
    {
      g_task_return_error (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
      return;
    }

  link->capture_in_flight = TRUE;
  AcquireState *state = g_new0 (AcquireState, 1);
  state->link = link;
  state->interactive = (timeout_ms == 0);
  state->deadline = timeout_ms ? g_get_monotonic_time () + (gint64) timeout_ms * 1000 : 0;
  g_task_set_task_data (task, state, (GDestroyNotify) state_free);
  acquire_step (task);
}

FpImage *
a921_acquire_image_finish (FpDevice *device, GAsyncResult *result, GError **error)
{
  g_return_val_if_fail (g_task_is_valid (result, device), NULL);
  g_return_val_if_fail (g_async_result_is_tagged (result, a921_acquire_image_async), NULL);
  return g_task_propagate_pointer (G_TASK (result), error);
}

gboolean
a921_acquire_image_was_short_touch (GAsyncResult *result)
{
  AcquireState *state = g_task_get_task_data (G_TASK (result));

  return state && state->phase == SHORT_TOUCH;
}

void
a921_image_device_report_capture (FpImageDevice *device, GAsyncResult *result)
{
  FpDevice *base = FP_DEVICE (device);

  g_autoptr(GError) error = NULL;
  g_autoptr(FpImage) image = a921_acquire_image_finish (base, result, &error);
  FpiImageDeviceState state;

  g_object_get (device, "fpi-image-device-state", &state, NULL);
  if (state != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON && state != FPI_IMAGE_DEVICE_STATE_CAPTURE)
    return;
  if (fpi_device_action_is_cancelled (base))
    return;

  if (!image && !g_error_matches (error, FP_DEVICE_RETRY, FP_DEVICE_RETRY_TOO_SHORT))
    {
      fpi_image_device_session_error (device, g_steal_pointer (&error));
      return;
    }

  if (state != FPI_IMAGE_DEVICE_STATE_CAPTURE)
    return;

  if (image)
    fpi_image_device_image_captured (device, g_steal_pointer (&image));
  else
    fpi_image_device_retry_scan (device, FP_DEVICE_RETRY_TOO_SHORT);
  g_object_get (device, "fpi-image-device-state", &state, NULL);
  if (state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_OFF)
    fpi_image_device_report_finger_status (device, FALSE);
}
