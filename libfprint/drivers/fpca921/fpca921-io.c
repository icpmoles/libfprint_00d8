/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "drivers_api.h"
#include "fpca921-io.h"
#include "fpca921-usb.h"

#include <string.h>

enum {
  BULK_IN = 0x81,
  BULK_SIZE = 2048
};

typedef struct
{
  GBytes *bytes;
  gsize   offset;
  gint64  deadline;
} A921Write;

static void
write_free (A921Write *write)
{
  g_bytes_unref (write->bytes);
  g_free (write);
}

static void write_next (GTask *task);

static void
write_done (FpiUsbTransfer *transfer, FpDevice *device, gpointer user_data,
            GError *error)
{
  g_autoptr(GTask) task = user_data;
  A921Write *write = g_task_get_task_data (task);

  if (error)
    {
      g_task_return_error (task, error);
      return;
    }

  if (transfer->actual_length != transfer->length)
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_PARTIAL_INPUT,
                               "Short TLS USB write (%zd of %zd bytes)",
                               transfer->actual_length, transfer->length);
      return;
    }

  write->offset += transfer->actual_length;
  write_next (task);
}

static void
write_next (GTask *task)
{
  if (g_task_return_error_if_cancelled (task))
    return;

  A921Write *write = g_task_get_task_data (task);
  gint64 remaining = write->deadline - g_get_monotonic_time ();
  if (remaining <= 0)
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_TIMED_OUT,
                               "TLS USB write deadline exceeded");
      return;
    }

  gsize size;
  const guint8 *data = g_bytes_get_data (write->bytes, &size);
  if (write->offset == size)
    {
      g_task_return_boolean (task, TRUE);
      return;
    }

  struct a921_usb_tls_out out;
  if (!a921_usb_next_tls_out (data + write->offset, size - write->offset, &out))
    {
      g_task_return_error (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
      return;
    }

  FpiUsbTransfer *transfer = fpi_usb_transfer_new (g_task_get_source_object (task));
  fpi_usb_transfer_fill_control (transfer, G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                 G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                 G_USB_DEVICE_RECIPIENT_DEVICE, out.request,
                                 out.value, out.index, out.payload_size);
  memcpy (transfer->buffer, out.payload, out.payload_size);
  fpi_usb_transfer_submit (transfer, (guint) ((remaining + 999) / 1000),
                           g_task_get_cancellable (task), write_done, g_object_ref (task));
}

void
a921_write_tls_async (FpDevice *device, GBytes *bytes, guint timeout_ms,
                      GCancellable *cancellable, GAsyncReadyCallback callback,
                      gpointer user_data)
{
  g_autoptr(GTask) task = g_task_new (device, cancellable, callback, user_data);
  g_task_set_source_tag (task, a921_write_tls_async);
  if (!bytes || !timeout_ms)
    {
      g_task_set_check_cancellable (task, FALSE);
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT,
                               "Missing TLS bytes or deadline");
      return;
    }

  A921Write *write = g_new0 (A921Write, 1);
  write->bytes = g_bytes_ref (bytes);
  write->deadline = g_get_monotonic_time () + (gint64) timeout_ms * 1000;
  g_task_set_task_data (task, write, (GDestroyNotify) write_free);
  write_next (task);
}

gboolean
a921_write_tls_finish (FpDevice *device, GAsyncResult *result, GError **error)
{
  g_return_val_if_fail (g_task_is_valid (result, device), FALSE);
  g_return_val_if_fail (g_async_result_is_tagged (result, a921_write_tls_async), FALSE);
  return g_task_propagate_boolean (G_TASK (result), error);
}

static void
read_done (FpiUsbTransfer *transfer, FpDevice *device, gpointer user_data,
           GError *error)
{
  g_autoptr(GTask) task = user_data;
  if (error)
    g_task_return_error (task, error);
  else if (transfer->actual_length <= 0 || transfer->actual_length > transfer->length)
    g_task_return_error (task, fpi_device_error_new (FP_DEVICE_ERROR_PROTO));
  else
    g_task_return_pointer (task, g_bytes_new (transfer->buffer, transfer->actual_length),
                           (GDestroyNotify) g_bytes_unref);
}

void
a921_read_bulk_async (FpDevice *device, guint timeout_ms, GCancellable *cancellable,
                      GAsyncReadyCallback callback, gpointer user_data)
{
  g_autoptr(GTask) task = g_task_new (device, cancellable, callback, user_data);
  g_task_set_source_tag (task, a921_read_bulk_async);
  if (g_task_return_error_if_cancelled (task))
    return;

  FpiUsbTransfer *transfer = fpi_usb_transfer_new (device);
  fpi_usb_transfer_fill_bulk (transfer, BULK_IN, BULK_SIZE);
  fpi_usb_transfer_submit (transfer, timeout_ms, cancellable, read_done, g_object_ref (task));
}

GBytes *
a921_read_bulk_finish (FpDevice *device, GAsyncResult *result, GError **error)
{
  g_return_val_if_fail (g_task_is_valid (result, device), NULL);
  g_return_val_if_fail (g_async_result_is_tagged (result, a921_read_bulk_async), NULL);
  return g_task_propagate_pointer (G_TASK (result), error);
}
