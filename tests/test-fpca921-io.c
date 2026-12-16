/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "drivers_api.h"
#include "drivers/fpca921/fpca921-io.h"
#include "test-device-fake.h"

#include <string.h>

typedef enum {
  WRITE_OK,
  WRITE_SHORT,
  WRITE_ZERO,
  WRITE_CANCEL,
  WRITE_TIMEOUT,
  WRITE_DEADLINE,
  READ_OK,
  READ_EMPTY,
  READ_TIMEOUT,
  READ_CANCEL_WAIT
} Scenario;

typedef struct
{
  Scenario   scenario;
  GMainLoop *loop;
  guint      submissions;
  guint      completions;
  gsize      offset;
  guint      timeout;
  gboolean   ok;
  GError    *error;
  GBytes    *read;
} Fixture;

typedef struct
{
  FpiUsbTransfer        *transfer;
  FpiUsbTransferCallback callback;
  gpointer               user_data;
  GError                *error;
  GCancellable          *cancellable;
  gulong                 cancel_id;
  gboolean               completed;
} Pending;

static guint8 data[113];

static gboolean
complete (gpointer user_data)
{
  Pending *pending = user_data;

  if (pending->cancellable && pending->cancel_id)
    g_cancellable_disconnect (pending->cancellable, pending->cancel_id);
  g_clear_object (&pending->cancellable);

  pending->callback (pending->transfer, pending->transfer->device,
                     pending->user_data, pending->error);
  fpi_usb_transfer_unref (pending->transfer);
  g_free (pending);
  return G_SOURCE_REMOVE;
}

static void
on_cancel (GCancellable *cancellable, gpointer user_data)
{
  Pending *pending = user_data;

  if (pending->completed)
    return;
  pending->completed = TRUE;
  pending->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "test cancelled");
  g_idle_add (complete, pending);
}

static gboolean
cancel_async (gpointer user_data)
{
  g_cancellable_cancel (user_data);
  return G_SOURCE_REMOVE;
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
  FpiDeviceFake *device = FPI_DEVICE_FAKE (transfer->device);
  Fixture *fixture = device->user_data;
  Pending *pending = g_new0 (Pending, 1);

  pending->transfer = transfer;
  pending->callback = callback;
  pending->user_data = user_data;

  if (transfer->type == FP_TRANSFER_CONTROL)
    {
      g_assert_cmpuint (timeout, >, 0);
      g_assert_cmpuint (timeout, <=, 1000);
      if (fixture->submissions)
        g_assert_cmpuint (timeout, <, fixture->timeout);
    }
  else
    {
      g_assert_cmpuint (timeout, <=, 1000);
      if (fixture->scenario == READ_CANCEL_WAIT)
        g_assert_cmpuint (timeout, ==, 0);
    }

  fixture->submissions++;
  fixture->timeout = timeout;

  if (transfer->type == FP_TRANSFER_CONTROL)
    {
      g_assert_cmpint (transfer->direction, ==, G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE);
      g_assert_cmpint (transfer->request_type, ==, G_USB_DEVICE_REQUEST_TYPE_VENDOR);
      g_assert_cmpint (transfer->recipient, ==, G_USB_DEVICE_RECIPIENT_DEVICE);
      g_assert_cmpuint (transfer->request, ==, 6);
      g_assert_cmpuint (transfer->value, ==, 1);
      g_assert_cmpuint (transfer->idx, ==, 0);
      gsize remaining = sizeof data - fixture->offset;
      g_assert_cmpint (transfer->length, ==, remaining > 56 ? 56 : remaining);
      g_assert_cmpmem (transfer->buffer, transfer->length,
                       data + fixture->offset, transfer->length);
      transfer->actual_length = transfer->length;
      if (fixture->scenario == WRITE_SHORT)
        transfer->actual_length--;
      else if (fixture->scenario == WRITE_ZERO)
        transfer->actual_length = 0;
      else if (fixture->scenario == WRITE_CANCEL)
        g_cancellable_cancel (cancellable);
      fixture->offset += transfer->actual_length;
    }
  else
    {
      g_assert_cmpint (transfer->type, ==, FP_TRANSFER_BULK);
      g_assert_cmpuint (transfer->endpoint, ==, 0x81);
      g_assert_cmpint (transfer->length, ==, 2048);
      if (fixture->scenario == READ_CANCEL_WAIT)
        {
          g_assert_nonnull (cancellable);
          pending->cancellable = g_object_ref (cancellable);
          pending->cancel_id = g_cancellable_connect (cancellable, G_CALLBACK (on_cancel),
                                                      pending, NULL);
          return;
        }
      transfer->actual_length = fixture->scenario == READ_EMPTY ? 0 : 3;
      memcpy (transfer->buffer, "abc", 3);
    }

  if (fixture->scenario == WRITE_TIMEOUT || fixture->scenario == READ_TIMEOUT)
    pending->error = g_error_new_literal (G_IO_ERROR, G_IO_ERROR_TIMED_OUT, "test timeout");

  g_timeout_add (fixture->scenario == WRITE_DEADLINE ? 60 : 5, complete, pending);
}

static void
ready (GObject *source, GAsyncResult *result, gpointer user_data)
{
  Fixture *fixture = user_data;

  fixture->completions++;
  if (fixture->scenario >= READ_OK)
    {
      fixture->read = a921_read_bulk_finish (FP_DEVICE (source), result, &fixture->error);
      fixture->ok = fixture->read != NULL;
    }
  else
    {
      fixture->ok = a921_write_tls_finish (FP_DEVICE (source), result, &fixture->error);
    }

  g_main_loop_quit (fixture->loop);
}

static void
run_case (Scenario scenario, gboolean pre_cancel, guint timeout, gboolean null_bytes)
{
  Fixture fixture = {.scenario = scenario};

  g_autoptr(FpiDeviceFake) device = g_object_new (FPI_TYPE_DEVICE_FAKE, NULL);
  g_autoptr(GCancellable) cancel = g_cancellable_new ();
  g_autoptr(GBytes) bytes = null_bytes ? NULL : g_bytes_new_static (data, sizeof data);
  g_autoptr(GMainLoop) loop = g_main_loop_new (NULL, FALSE);

  device->user_data = &fixture;
  fixture.loop = loop;
  if (pre_cancel)
    g_cancellable_cancel (cancel);
  if (scenario == READ_CANCEL_WAIT)
    g_timeout_add_full (G_PRIORITY_DEFAULT, 10, cancel_async,
                        g_object_ref (cancel), g_object_unref);
  if (scenario >= READ_OK)
    a921_read_bulk_async (FP_DEVICE (device), timeout, cancel, ready, &fixture);
  else
    a921_write_tls_async (FP_DEVICE (device), bytes, timeout, cancel, ready, &fixture);

  g_main_loop_run (loop);
  g_assert_cmpuint (fixture.completions, ==, 1);
  if ((!timeout || null_bytes) && scenario < READ_OK)
    {
      g_assert_cmpuint (fixture.submissions, ==, 0);
      g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT);
    }
  else if (pre_cancel || scenario == WRITE_CANCEL || scenario == READ_CANCEL_WAIT)
    {
      g_assert_cmpuint (fixture.submissions, ==, pre_cancel ? 0 : 1);
      if (scenario == READ_CANCEL_WAIT)
        g_assert_cmpuint (fixture.timeout, ==, 0);
      g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_CANCELLED);
    }
  else if (scenario == WRITE_OK)
    {
      g_assert_no_error (fixture.error);
      g_assert_true (fixture.ok);
      g_assert_cmpuint (fixture.submissions, ==, 3);
      g_assert_cmpuint (fixture.offset, ==, sizeof data);
    }
  else if (scenario == READ_OK)
    {
      g_assert_no_error (fixture.error);
      g_assert_true (fixture.ok);
      g_assert_cmpuint (fixture.submissions, ==, 1);
      g_assert_cmpuint (fixture.timeout, ==, timeout);
      g_assert_cmpuint (g_bytes_get_size (fixture.read), ==, 3);
      g_assert_cmpmem (g_bytes_get_data (fixture.read, NULL), 3, "abc", 3);
    }
  else
    {
      g_assert_cmpuint (fixture.submissions, ==, 1);
      if (scenario == WRITE_SHORT || scenario == WRITE_ZERO)
        g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_PARTIAL_INPUT);
      else if (scenario == READ_EMPTY)
        g_assert_error (fixture.error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO);
      else
        g_assert_error (fixture.error, G_IO_ERROR, G_IO_ERROR_TIMED_OUT);
    }
  g_clear_error (&fixture.error);
  g_clear_pointer (&fixture.read, g_bytes_unref);
}

int
main (void)
{
  for (gsize i = 0; i < sizeof data; i++)
    data[i] = i;
  for (Scenario scenario = WRITE_OK; scenario <= READ_TIMEOUT; scenario++)
    run_case (scenario, FALSE, scenario == WRITE_DEADLINE ? 30 : 1000, FALSE);
  run_case (WRITE_OK, TRUE, 1000, FALSE);
  run_case (READ_OK, TRUE, 1000, FALSE);
  run_case (WRITE_OK, FALSE, 0, FALSE);
  run_case (WRITE_OK, TRUE, 0, FALSE);
  run_case (WRITE_OK, FALSE, 1000, TRUE);
  run_case (WRITE_OK, TRUE, 1000, TRUE);
  run_case (READ_OK, FALSE, 0, FALSE);
  run_case (READ_CANCEL_WAIT, FALSE, 0, FALSE);
  return 0;
}
