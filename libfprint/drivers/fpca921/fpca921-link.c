/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-link.h"

#include <openssl/err.h>
#include <string.h>

#include "fpca921-io.h"
#include "fpca921-usb.h"

enum { MAX_HANDSHAKE_WIRE = 64 * 1024 };

typedef struct
{
  A921Link *link;
  gint64    deadline;
  gsize     received;
  gsize     sent;
} OpenState;

void
a921_link_free (A921Link *link)
{
  if (!link)
    return;

  SSL_free (link->ssl);
  OPENSSL_cleanse (link->credentials.key, sizeof link->credentials.key);
  OPENSSL_cleanse (link->session, sizeof link->session);
  OPENSSL_cleanse (&link->capture, sizeof link->capture);
  g_free ((char *) link->credentials.identity);
  a921_stream_reset (&link->usb);
  g_free (link);
}

static void
open_state_free (OpenState *state)
{
  g_clear_pointer (&state->link, a921_link_free);
  g_free (state);
}

static void open_step (GTask *task);

static void
sent (GObject *source, GAsyncResult *result, gpointer user_data)
{
  g_autoptr(GTask) task = user_data;
  GError *error = NULL;

  if (!a921_write_tls_finish (FP_DEVICE (source), result, &error))
    {
      g_task_return_error (task, error);
      return;
    }
  open_step (task);
}

static gboolean
feed_usb (A921Link *link, GBytes *bytes)
{
  gsize size, offset = 0;
  const guint8 *data = g_bytes_get_data (bytes, &size);

  while (offset < size)
    {
      const uint8_t *frame;
      size_t used, frame_size;
      enum a921_stream_result result = a921_stream_read (&link->usb, data + offset,
                                                         size - offset, &used,
                                                         &frame, &frame_size);
      offset += used;
      if (result == A921_STREAM_FAILED)
        return FALSE;
      if (result == A921_STREAM_FRAME)
        {
          struct a921_usb_event event;
          if (a921_usb_decode (frame, frame_size, &event) != A921_USB_TLS_BYTES ||
              BIO_write (SSL_get_rbio (link->ssl), event.payload, event.payload_size) !=
              (int) event.payload_size)
            return FALSE;
        }
    }
  return TRUE;
}

static void
received (GObject *source, GAsyncResult *result, gpointer user_data)
{
  g_autoptr(GTask) task = user_data;
  GError *error = NULL;
  g_autoptr(GBytes) bytes = a921_read_bulk_finish (FP_DEVICE (source), result, &error);
  OpenState *state = g_task_get_task_data (task);

  if (!bytes)
    {
      g_task_return_error (task, error);
      return;
    }

  gsize size = g_bytes_get_size (bytes);
  if (size > MAX_HANDSHAKE_WIRE - state->received || !feed_usb (state->link, bytes))
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                               "Invalid or oversized TLS handshake input");
      return;
    }

  state->received += size;
  open_step (task);
}

static void
open_step (GTask *task)
{
  if (g_task_return_error_if_cancelled (task))
    return;

  OpenState *state = g_task_get_task_data (task);
  SSL *ssl = state->link->ssl;
  BIO *out = SSL_get_wbio (ssl);
  if (!SSL_is_init_finished (ssl))
    {
      ERR_clear_error ();
      int rc = SSL_do_handshake (ssl);
      if (rc != 1 && SSL_get_error (ssl, rc) != SSL_ERROR_WANT_READ)
        {
          g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_FAILED,
                                   "A921 TLS handshake failed");
          return;
        }
    }

  gint64 remaining = state->deadline - g_get_monotonic_time ();
  if (remaining <= 0)
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                               "TLS handshake deadline exceeded");
      return;
    }

  guint timeout_ms = (guint) ((remaining + 999) / 1000);
  gsize pending = BIO_ctrl_pending (out);
  if (pending)
    {
      if (pending > MAX_HANDSHAKE_WIRE - state->sent)
        {
          g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                                   "Oversized TLS handshake output");
          return;
        }
      g_autofree guint8 *data = g_malloc (pending);
      if (BIO_read (out, data, pending) != (int) pending)
        {
          g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_FAILED,
                                   "Cannot drain TLS handshake output");
          return;
        }
      state->sent += pending;
      g_autoptr(GBytes) bytes = g_bytes_new_take (g_steal_pointer (&data), pending);
      a921_write_tls_async (g_task_get_source_object (task), bytes, timeout_ms,
                            g_task_get_cancellable (task), sent, g_object_ref (task));
      return;
    }

  if (SSL_is_init_finished (ssl))
    {
      if (!a921_stream_at_boundary (&state->link->usb) ||
          SSL_has_pending (ssl) ||
          BIO_ctrl_pending (SSL_get_rbio (ssl)))
        {
          g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_DATA,
                                   "Trailing data after TLS handshake");
          return;
        }
      g_task_return_pointer (task, g_steal_pointer (&state->link), (GDestroyNotify) a921_link_free);
    }
  else
    {
      a921_read_bulk_async (g_task_get_source_object (task), timeout_ms,
                            g_task_get_cancellable (task), received, g_object_ref (task));
    }
}

void
a921_link_open_async (FpDevice *device, const struct a921_tls_psk *psk,
                      guint timeout_ms, GCancellable *cancellable,
                      GAsyncReadyCallback callback, gpointer user_data)
{
  g_autoptr(GTask) task = g_task_new (device, cancellable, callback, user_data);
  g_task_set_source_tag (task, a921_link_open_async);
  if (!timeout_ms || !psk || !psk->identity || !psk->identity[0])
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT,
                               "Missing TLS credentials or handshake deadline");
      return;
    }
  if (g_task_return_error_if_cancelled (task))
    return;

  OpenState *state = g_new0 (OpenState, 1);
  state->deadline = g_get_monotonic_time () + (gint64) timeout_ms * 1000;
  state->link = g_new0 (A921Link, 1);
  g_task_set_task_data (task, state, (GDestroyNotify) open_state_free);
  A921Link *link = state->link;
  link->credentials.identity = g_strdup (psk->identity);
  memcpy (link->credentials.key, psk->key, sizeof link->credentials.key);
  link->ssl = a921_tls_client_new (&link->credentials);

  BIO *in = BIO_new (BIO_s_mem ());
  BIO *out = BIO_new (BIO_s_mem ());
  if (!link->ssl || !in || !out)
    {
      BIO_free (in);
      BIO_free (out);
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_FAILED,
                               "Cannot initialize TLS handshake");
      return;
    }

  SSL_set_bio (link->ssl, in, out);
  open_step (task);
}

A921Link *
a921_link_open_finish (FpDevice *device, GAsyncResult *result, GError **error)
{
  g_return_val_if_fail (g_task_is_valid (result, device), NULL);
  g_return_val_if_fail (g_async_result_is_tagged (result, a921_link_open_async), NULL);
  return g_task_propagate_pointer (G_TASK (result), error);
}
