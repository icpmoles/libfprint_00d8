/* SPDX-License-Identifier: LGPL-2.1-or-later */
#define FP_COMPONENT "fpca921"

#include "drivers_api.h"
#include "fpca921-acquire.h"
#include "fpca921-session.h"

#define FPI_TYPE_DEVICE_FPCA921 (fpi_device_fpca921_get_type ())
G_DECLARE_FINAL_TYPE (FpiDeviceFpca921, fpi_device_fpca921, FPI, DEVICE_FPCA921, FpImageDevice)

typedef enum {
  ACTIVE,
  SUSPENDING,
  SUSPENDED,
  RESUMING,
} PowerTransition;

struct _FpiDeviceFpca921
{
  FpImageDevice   parent;

  A921Link       *link;
  GCancellable   *io_cancel;
  PowerTransition power;
  gboolean        io_pending;
  gboolean        session_started;
  gboolean        needs_reset;
  gboolean        action_error_reported;
};

/* Firmware 024.26.0.39 latches the 4-byte capture ID on the first ARM and
 * echoes it across subsequent sessions (even across USB resets until suspend).
 * Match the reference FPC host capture ID (0x0701100f LE); per-session
 * freshness is enforced by the ephemeral 32-byte TLS-PSK key. */
static const guint8 A921_CAPTURE_ID[A921_SESSION_ID_SIZE] = {0x0f, 0x10, 0x01, 0x07};

G_DEFINE_TYPE (FpiDeviceFpca921, fpi_device_fpca921, FP_TYPE_IMAGE_DEVICE)

static void start_sample (FpiDeviceFpca921 *self);
static void deactivate (FpImageDevice *device);

static FpiImageDeviceState
image_state (FpiDeviceFpca921 *self)
{
  FpiImageDeviceState state;

  g_object_get (self, "fpi-image-device-state", &state, NULL);
  return state;
}

static gboolean
device_removed (FpiDeviceFpca921 *self)
{
  gboolean removed;

  g_object_get (self, "removed", &removed, NULL);
  return removed;
}

static void
report_action_error (FpiDeviceFpca921 *self, GError *error)
{
  self->action_error_reported = TRUE;
  fpi_image_device_session_error (FP_IMAGE_DEVICE (self), error);
}

static void
suspend_finished (FpiDeviceFpca921 *self, GError *error)
{
  gboolean deactivating = image_state (self) == FPI_IMAGE_DEVICE_STATE_DEACTIVATING;

  self->power = error || deactivating ? ACTIVE : SUSPENDED;
  fpi_device_suspend_complete (FP_DEVICE (self), error);
  if (deactivating)
    deactivate (FP_IMAGE_DEVICE (self));
}

static void
resume_finished (FpiDeviceFpca921 *self, GError *error)
{
  self->power = ACTIVE;
  fpi_device_resume_complete (FP_DEVICE (self), error ? g_error_copy (error) : NULL);

  if (image_state (self) == FPI_IMAGE_DEVICE_STATE_DEACTIVATING)
    {
      g_clear_error (&error);
      deactivate (FP_IMAGE_DEVICE (self));
    }
  else if (error)
    {
      report_action_error (self, error);
    }
  else
    {
      start_sample (self);
    }
}

static void
session_stopped (GObject *source, GAsyncResult *result, gpointer user_data)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (source);

  g_autoptr(GAsyncResult) sample = user_data;
  GError *error = NULL;

  a921_session_stop_finish (FP_DEVICE (self), result, &error);
  self->io_pending = FALSE;
  self->session_started = FALSE;
  self->needs_reset = error != NULL;

  if (self->power == SUSPENDING)
    {
      suspend_finished (self, error);
    }
  else if (image_state (self) == FPI_IMAGE_DEVICE_STATE_DEACTIVATING)
    {
      if (error && (self->action_error_reported || device_removed (self)))
        {
          fp_dbg ("A921 session cleanup failed: %s", error->message);
          g_clear_error (&error);
        }
      fpi_image_device_deactivate_complete (FP_IMAGE_DEVICE (self), error);
    }
  else if (error)
    {
      report_action_error (self, error);
    }
  else if (sample)
    {
      a921_image_device_report_capture (FP_IMAGE_DEVICE (self), sample);
    }
  else
    {
      start_sample (self);
    }
}

static void
stop_session (FpiDeviceFpca921 *self, GAsyncResult *sample)
{
  g_assert (!self->io_pending);

  g_clear_pointer (&self->link, a921_link_free);
  self->io_pending = TRUE;
  a921_session_stop_async (FP_DEVICE (self), session_stopped, sample ? g_object_ref (sample) : NULL);
}

static void
suspend_after_io (FpiDeviceFpca921 *self)
{
  if (self->io_pending)
    return;

  if (device_removed (self))
    suspend_finished (self, fpi_device_error_new (FP_DEVICE_ERROR_REMOVED));
  else if (self->session_started)
    stop_session (self, NULL);
  else
    suspend_finished (self, NULL);
}

static void
sample_ready (GObject *source, GAsyncResult *result, gpointer user_data)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (source);
  gboolean deactivating = image_state (self) == FPI_IMAGE_DEVICE_STATE_DEACTIVATING;

  self->io_pending = FALSE;
  g_clear_object (&self->io_cancel);
  if (self->power == SUSPENDING)
    {
      suspend_after_io (self);
      return;
    }

  if (!deactivating && !fpi_device_action_is_cancelled (FP_DEVICE (self)))
    {
      if (g_task_had_error (G_TASK (result)) && !a921_acquire_image_was_short_touch (result))
        {
          self->action_error_reported = TRUE;
        }
      else if (fpi_device_get_current_action (FP_DEVICE (self)) != FPI_DEVICE_ACTION_ENROLL)
        {
          /* A match callback can authenticate before the action finishes. */
          stop_session (self, result);
          return;
        }
    }
  a921_image_device_report_capture (FP_IMAGE_DEVICE (self), result);
  if (deactivating)
    deactivate (FP_IMAGE_DEVICE (self));
}

static void
session_opened (GObject *source, GAsyncResult *result, gpointer user_data)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (source);

  g_autoptr(GError) error = NULL;

  self->io_pending = FALSE;
  g_clear_object (&self->io_cancel);
  self->link = a921_session_open_finish (FP_DEVICE (self), result, &error);

  if (self->power == SUSPENDING)
    suspend_after_io (self);
  else if (self->power == RESUMING)
    resume_finished (self, g_steal_pointer (&error));
  else if (image_state (self) == FPI_IMAGE_DEVICE_STATE_DEACTIVATING)
    deactivate (FP_IMAGE_DEVICE (self));
  else if (error)
    report_action_error (self, g_steal_pointer (&error));
  else
    start_sample (self);
}

static void
start_sample (FpiDeviceFpca921 *self)
{
  FpDevice *device = FP_DEVICE (self);

  g_autoptr(GError) error = NULL;
  g_autoptr(GBytes) packet = NULL;
  struct a921_tls_psk psk = {0};

  if (self->io_pending || self->power == SUSPENDING || self->power == SUSPENDED ||
      image_state (self) != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    return;

  if (fpi_device_action_is_cancelled (device))
    {
      if (self->power == RESUMING)
        resume_finished (self, g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED,
                                                    "A921 action cancelled during resume"));
      return;
    }

  if (self->needs_reset)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO, "Reopen the A921 device after session cleanup failed");
    }
  else if (self->link)
    {
      if (!self->link->ready_for_capture)
        {
          stop_session (self, NULL);
        }
      else
        {
          self->io_pending = TRUE;
          self->io_cancel = g_cancellable_new ();
          a921_acquire_image_async (device, self->link, 0, self->io_cancel, sample_ready, NULL);
        }
      return;
    }
  else if (g_usb_device_get_release (fpi_device_get_usb_device (device)) != 0x0039)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED, "Unsupported A921 USB revision");
    }
  else if (a921_key_generate (&packet, &psk, &error))
    {
      self->io_pending = TRUE;
      self->session_started = TRUE;
      self->io_cancel = g_cancellable_new ();
      a921_session_open_async (device, A921_CAPTURE_ID, packet, &psk, 3000, self->io_cancel,
                               session_opened, NULL);
      a921_tls_psk_clear (&psk);
      return;
    }

  if (self->power == RESUMING)
    resume_finished (self, g_steal_pointer (&error));
  else
    report_action_error (self, g_steal_pointer (&error));
}

static void
state_changed (FpImageDevice *device, FpiImageDeviceState state, gpointer user_data)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (device);

  if (state == FPI_IMAGE_DEVICE_STATE_ACTIVATING)
    self->action_error_reported = FALSE;
  else if (state == FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    start_sample (self);
}

static void
deactivate (FpImageDevice *device)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (device);

  g_cancellable_cancel (self->io_cancel);
  if (self->io_pending)
    return;

  self->power = ACTIVE;
  if (self->session_started && !device_removed (self))
    {
      stop_session (self, NULL);
      return;
    }

  self->session_started = FALSE;
  g_clear_pointer (&self->link, a921_link_free);
  fpi_image_device_deactivate_complete (device, NULL);
}

static void
dev_suspend (FpDevice *device)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (device);

  if (image_state (self) != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    {
      fpi_device_suspend_complete (device, fpi_device_error_new (FP_DEVICE_ERROR_NOT_SUPPORTED));
      return;
    }

  self->power = SUSPENDING;
  g_cancellable_cancel (self->io_cancel);
  suspend_after_io (self);
}

static void
dev_resume (FpDevice *device)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (device);

  if (self->power != SUSPENDED || image_state (self) != FPI_IMAGE_DEVICE_STATE_AWAIT_FINGER_ON)
    {
      fpi_device_resume_complete (device, fpi_device_error_new (FP_DEVICE_ERROR_NOT_SUPPORTED));
      return;
    }

  self->power = RESUMING;
  start_sample (self);
}

static void
dev_open (FpImageDevice *device)
{
  FpiDeviceFpca921 *self = FPI_DEVICE_FPCA921 (device);
  GUsbDevice *usb = fpi_device_get_usb_device (FP_DEVICE (device));
  GError *error = NULL;

  if (g_usb_device_reset (usb, &error) && g_usb_device_claim_interface (usb, 0, 0, &error))
    self->needs_reset = FALSE;
  else
    g_usb_device_close (usb, NULL);
  fpi_image_device_open_complete (device, error);
}

static void
dev_close (FpImageDevice *device)
{
  GUsbDevice *usb = fpi_device_get_usb_device (FP_DEVICE (device));
  GError *error = NULL;

  g_usb_device_release_interface (usb, 0, 0, &error);
  fpi_image_device_close_complete (device, error);
}

static void
fpi_device_fpca921_init (FpiDeviceFpca921 *self)
{
  g_signal_connect (self, "fpi-image-device-state-changed", G_CALLBACK (state_changed), NULL);
}

static const FpIdEntry id_table[] = {
  { .vid = 0x10a5, .pid = 0xa921 },
  { .vid = 0, .pid = 0 },
};

static void
fpi_device_fpca921_class_init (FpiDeviceFpca921Class *klass)
{
  FpDeviceClass *device_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *image_class = FP_IMAGE_DEVICE_CLASS (klass);

  device_class->id = FP_COMPONENT;
  device_class->full_name = "FPC A921 Fingerprint Sensor";
  device_class->type = FP_DEVICE_TYPE_USB;
  device_class->id_table = id_table;
  device_class->scan_type = FP_SCAN_TYPE_PRESS;
  device_class->nr_enroll_stages = 10;
  device_class->suspend = dev_suspend;
  device_class->resume = dev_resume;

  image_class->sigfm_threshold = 7;
  image_class->img_width = A921_IMAGE_HEIGHT;
  image_class->img_height = A921_IMAGE_WIDTH;
  image_class->img_open = dev_open;
  image_class->img_close = dev_close;
  image_class->deactivate = deactivate;
}
