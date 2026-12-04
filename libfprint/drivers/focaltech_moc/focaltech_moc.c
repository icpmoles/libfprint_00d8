/*
 * Copyright (C) 2022 FocalTech Electronics Inc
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

#include "focaltech_moc.h"

#include <ctype.h>

#define FP_COMPONENT "focaltech_moc"

#define FOCALTECH_QUIRK_SINGLE_SLOT 1

#define FOCALTECH_QUIRK_TRANSPORT 2
#define FOCALTECH_MOC_STATIC_USER_ID "focaltech_moc_static_id"

#define FOCALTECH_MOC_STATUS_OK 0x04
#define FOCALTECH_MOC_STATUS_PARA_ERR 0x05
#define FOCALTECH_MOC_STATUS_INVALID 0x09
#define FOCALTECH_MOC_STATUS_INVALID_STATE 0x0b
#define FOCALTECH_MOC_STATUS_TEMPLATE_FULL 0x30
#define FOCALTECH_MOC_STATUS_TEMPLATE_NOT_FOUND 0x32
#define FOCALTECH_MOC_STATUS_TEMPLATE_INCOMPATIBLE 0x35
#define FOCALTECH_MOC_STATUS_PLATFORM_UNSUPPORTED 0x56
#define FOCALTECH_MOC_STATUS_TRANSPORT_SESSION_REQUIRED 0x58

#define FOCALTECH_MOC_SESSION_DRAIN_FRAMES 2

#include "drivers_api.h"
#include "fpi-byte-utils.h"

G_DEFINE_TYPE (FpiDeviceFocaltechMoc, fpi_device_focaltech_moc, FP_TYPE_DEVICE)

static const FpIdEntry id_table[] = {
  { .vid = 0x2808,  .pid = 0x9e48,  },
  { .vid = 0x2808,  .pid = 0xd979,  },
  { .vid = 0x2808,  .pid = 0xa27a,  },
  { .vid = 0x2808,  .pid = 0xa959,  },
  { .vid = 0x2808,  .pid = 0xa99a,  },
  { .vid = 0x2808,  .pid = 0xa57a,  },
  { .vid = 0x2808,  .pid = 0xa78a,  },
  { .vid = 0x2808,  .pid = 0xa97a,  },
  { .vid = 0x2808,  .pid = 0x1579,  },
  { .vid = 0x2808,  .pid = 0x077A,  },
  { .vid = 0x2808,  .pid = 0x079A,  },
  { .vid = 0x2808,  .pid = 0x5158,  },
  { .vid = 0x2808,  .pid = 0x6553,  .driver_data = FOCALTECH_QUIRK_SINGLE_SLOT, },
  { .vid = 0x2808,  .pid = 0xaa7a,  .driver_data = FOCALTECH_QUIRK_TRANSPORT, },
  { .vid = 0,  .pid = 0,  .driver_data = 0 },   /* terminating entry */
};

typedef void (*SynCmdMsgCallback) (FpiDeviceFocaltechMoc *self,
                                   uint8_t               *buffer_in,
                                   gsize                  length_in,
                                   GError                *error);

typedef struct
{
  SynCmdMsgCallback callback;
  gboolean          bypass_transport;
  gboolean          wrapped;
} CommandData;

static const uint8_t focaltech_moc_emulation_private_key[] = {
  0x2c, 0xc8, 0xd0, 0x9f, 0x28, 0x46, 0x26, 0xe1, 0x44, 0xac, 0xc9, 0x70,
  0x05, 0x30, 0xa5, 0x87, 0x14, 0xb2, 0xd1, 0x32, 0xbf, 0x4e, 0x18, 0x4c,
  0x35, 0xb0, 0xe6, 0x04, 0x2a, 0x87, 0xf2, 0xbc,
};
static const uint8_t focaltech_moc_emulation_public_key[] = {
  0x04, 0xc7, 0xaf, 0x65, 0x22, 0xae, 0x8d, 0xb2, 0xc5, 0x13, 0x41, 0x78,
  0x1a, 0x7e, 0xab, 0x68, 0x51, 0x60, 0x3d, 0x32, 0x7f, 0x0d, 0xee, 0x63,
  0x2e, 0x13, 0xa2, 0xc8, 0x4d, 0x59, 0x1f, 0x50, 0x50, 0xc1, 0xcd, 0x84,
  0x1b, 0x94, 0xd7, 0xd0, 0x17, 0x1a, 0xa7, 0x71, 0xf3, 0xdc, 0x5f, 0xc4,
  0xdf, 0x2f, 0xd8, 0x4f, 0xd5, 0xe5, 0x4b, 0x7f, 0xde, 0x08, 0xab, 0xa2,
  0xd4, 0xc8, 0xd2, 0x8f, 0xd2,
};

typedef struct
{
  uint8_t h;
  uint8_t l;
} FpCmdLen;

typedef struct
{
  uint8_t  magic;
  FpCmdLen len;
} FpCmdHeader;

typedef struct
{
  FpCmdHeader header;
  uint8_t     code;
  uint8_t     payload[0];
} FpCmd;

typedef struct
{
#if (G_BYTE_ORDER == G_LITTLE_ENDIAN)
  uint8_t b0;
  uint8_t b1;
#else
  uint8_t b1;
  uint8_t b0;
#endif
} u16_bytes_t;

typedef union
{
  u16_bytes_t s;
  uint16_t    v;
} u_u16_bytes_t;

static inline uint16_t
get_u16_from_u8_lh (uint8_t l, uint8_t h)
{
  u_u16_bytes_t u_u16_bytes;

  u_u16_bytes.v = 0;
  u_u16_bytes.s.b0 = l;
  u_u16_bytes.s.b1 = h;

  return u_u16_bytes.v;
}

static inline uint8_t
get_u8_l_from_u16 (uint16_t v)
{
  u_u16_bytes_t u_u16_bytes;

  u_u16_bytes.v = v;

  return u_u16_bytes.s.b0;
}

static inline uint8_t
get_u8_h_from_u16 (uint16_t v)
{
  u_u16_bytes_t u_u16_bytes;

  u_u16_bytes.v = v;

  return u_u16_bytes.s.b1;
}

static uint8_t
fp_cmd_bcc (uint8_t *data, uint16_t len)
{
  int i;
  uint8_t bcc = 0;

  for (i = 0; i < len; i++)
    bcc ^= data[i];

  return bcc;
}

static uint8_t *
focaltech_moc_compose_cmd (uint8_t cmd, const uint8_t *data, uint16_t len)
{
  g_autofree uint8_t *cmd_buf = NULL;
  FpCmd *fp_cmd = NULL;
  uint8_t *bcc = NULL;
  uint16_t header_len = len + sizeof (*bcc);

  cmd_buf = g_new0 (uint8_t, sizeof (FpCmd) + header_len);

  fp_cmd = (FpCmd *) cmd_buf;

  fp_cmd->header.magic = 0x02;
  fp_cmd->header.len.l = get_u8_l_from_u16 (header_len);
  fp_cmd->header.len.h = get_u8_h_from_u16 (header_len);
  fp_cmd->code = cmd;

  if (data != NULL)
    memcpy (fp_cmd->payload, data, len);

  bcc = fp_cmd->payload + len;
  *bcc = fp_cmd_bcc ((uint8_t *) &fp_cmd->header.len, bcc - (uint8_t *) &fp_cmd->header.len);

  return g_steal_pointer (&cmd_buf);
}

static int
focaltech_moc_check_cmd (uint8_t *response_buf, uint16_t len)
{
  int ret = -1;
  FpCmd *fp_cmd = NULL;
  uint8_t *bcc = NULL;
  uint16_t header_len;
  uint16_t data_len;

  fp_cmd = (FpCmd *) response_buf;

  if (len < sizeof (FpCmd) + sizeof (*bcc))
    return ret;

  if (fp_cmd->header.magic != 0x02)
    return ret;

  header_len = get_u16_from_u8_lh (fp_cmd->header.len.l, fp_cmd->header.len.h);

  if (header_len < sizeof (*bcc))
    return ret;

  if ((sizeof (FpCmd) + header_len) > len)
    return ret;

  data_len = header_len - sizeof (*bcc);

  bcc = fp_cmd->payload + data_len;

  if (fp_cmd_bcc ((uint8_t *) &fp_cmd->header.len,
                  bcc - (uint8_t *) &fp_cmd->header.len) != *bcc)
    return ret;

  ret = 0;
  return ret;
}

static gboolean
focaltech_moc_require_response_len (FpiDeviceFocaltechMoc *self,
                                    gsize                  length_in,
                                    gsize                  minimum_length,
                                    const char            *context)
{
  if (length_in >= minimum_length)
    return TRUE;

  fpi_ssm_mark_failed (self->task_ssm,
                       fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                 "%s: short response (%zu < %zu)",
                                                 context, length_in, minimum_length));
  return FALSE;
}

/* Error replies may omit the payload. */
static gboolean
focaltech_moc_check_reply (FpiDeviceFocaltechMoc *self,
                           const uint8_t         *buffer_in,
                           gsize                  length_in,
                           gsize                  data_len,
                           const char            *context)
{
  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t), context))
    return FALSE;

  if (((const FpCmd *) buffer_in)->code != FOCALTECH_MOC_STATUS_OK)
    return TRUE;

  return focaltech_moc_require_response_len (self, length_in,
                                             sizeof (FpCmd) + data_len + sizeof (uint8_t),
                                             context);
}

static void
fp_cmd_receive_cb (FpiUsbTransfer *transfer,
                   FpDevice       *device,
                   gpointer        userdata,
                   GError         *error)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  CommandData *data = userdata;
  int ssm_state = 0;

  g_autoptr(GByteArray) plain = NULL;
  guint8 *buffer;
  gsize length;

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, g_steal_pointer (&error));
      return;
    }

  if (data == NULL)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new (FP_DEVICE_ERROR_GENERAL));
      return;
    }

  ssm_state = fpi_ssm_get_cur_state (transfer->ssm);

  buffer = transfer->buffer;
  length = transfer->actual_length;

  if (data->bypass_transport)
    {
      if (data->callback)
        data->callback (self, transfer->buffer, transfer->actual_length, NULL);

      fpi_ssm_mark_completed (transfer->ssm);
      return;
    }

  /* skip zero length package */
  if (transfer->actual_length == 0)
    {
      fpi_ssm_jump_to_state (transfer->ssm, ssm_state);
      return;
    }

  if (self->transport != NULL)
    {
      g_autoptr(GError) unwrap_error = NULL;

      plain = focaltech_moc_transport_unwrap (self->transport, transfer->buffer,
                                              transfer->actual_length, &unwrap_error);
      if (plain == NULL)
        {
          fpi_ssm_mark_failed (transfer->ssm, g_steal_pointer (&unwrap_error));
          return;
        }

      buffer = plain->data;
      length = plain->len;
    }

  if (focaltech_moc_check_cmd (buffer, length) != 0)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new (FP_DEVICE_ERROR_GENERAL));
      return;
    }

  length = sizeof (FpCmd) +
           get_u16_from_u8_lh (((FpCmd *) buffer)->header.len.l,
                               ((FpCmd *) buffer)->header.len.h);

  if (self->transport != NULL &&
      ((FpCmd *) buffer)->code == FOCALTECH_MOC_STATUS_TRANSPORT_SESSION_REQUIRED)
    focaltech_moc_transport_reset (self->transport);

  if (data->callback)
    data->callback (self, buffer, length, NULL);

  fpi_ssm_mark_completed (transfer->ssm);
}

typedef enum {
  FOCALTECH_CMD_SEND = 0,
  FOCALTECH_CMD_GET,
  FOCALTECH_CMD_NUM_STATES,
} FocaltechCmdState;

static void
fp_cmd_run_state (FpiSsm   *ssm,
                  FpDevice *device)
{
  FpiUsbTransfer *transfer;
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case FOCALTECH_CMD_SEND:
      if (self->cmd_transfer)
        {
          self->cmd_transfer->ssm = ssm;
          fpi_usb_transfer_submit (g_steal_pointer (&self->cmd_transfer),
                                   FOCALTECH_MOC_CMD_TIMEOUT,
                                   NULL,
                                   fpi_ssm_usb_transfer_cb,
                                   NULL);
        }
      else
        {
          fpi_ssm_next_state (ssm);
        }

      break;

    case FOCALTECH_CMD_GET:
      if (self->cmd_len_in == 0)
        {
          CommandData *data = fpi_ssm_get_data (ssm);

          if (data->callback)
            data->callback (self, NULL, 0, 0);

          fpi_ssm_mark_completed (ssm);
          return;
        }

      transfer = fpi_usb_transfer_new (device);
      transfer->ssm = ssm;
      fpi_usb_transfer_fill_bulk (transfer, self->bulk_in_ep, self->cmd_len_in);
      fpi_usb_transfer_submit (transfer,
                               self->cmd_cancelable ? 0 : self->cmd_timeout,
                               self->cmd_cancelable ? fpi_device_get_cancellable (device) : NULL,
                               fp_cmd_receive_cb,
                               fpi_ssm_get_data (ssm));
      break;

    }

}

static void
fp_cmd_ssm_done (FpiSsm *ssm, FpDevice *device, GError *error)
{
  g_autoptr(GError) local_error = error;
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  CommandData *data = fpi_ssm_get_data (ssm);

  self->cmd_ssm = NULL;

  /* An unread reply can desynchronize the frame counters. */
  if (local_error && data->wrapped && self->transport != NULL)
    {
      focaltech_moc_transport_reset (self->transport);
      self->session_dirty = TRUE;
    }

  if (local_error && data->callback)
    data->callback (self, NULL, 0, g_steal_pointer (&local_error));
}

static void
fp_cmd_ssm_done_data_free (CommandData *data)
{
  g_free (data);
}

static void
focaltech_moc_start_cmd_full (FpDevice *device, guint8 *buffer_out,
                              gsize length_out, gsize length_in,
                              gboolean can_be_cancelled,
                              gboolean bypass_transport,
                              guint timeout,
                              SynCmdMsgCallback callback)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  g_autoptr(FpiUsbTransfer) transfer = NULL;
  CommandData *data = g_new0 (CommandData, 1);

  if (buffer_out != NULL)
    {
      transfer = fpi_usb_transfer_new (device);
      transfer->short_is_error = TRUE;
      fpi_usb_transfer_fill_bulk_full (transfer, self->bulk_out_ep, buffer_out,
                                       length_out, g_free);
    }
  data->callback = callback;
  data->bypass_transport = bypass_transport;
  data->wrapped = !bypass_transport && self->transport != NULL;

  self->cmd_transfer = g_steal_pointer (&transfer);
  self->cmd_len_in = length_in + 1;
  self->cmd_cancelable = can_be_cancelled;
  self->cmd_timeout = timeout;

  self->cmd_ssm = fpi_ssm_new (FP_DEVICE (self),
                               fp_cmd_run_state,
                               FOCALTECH_CMD_NUM_STATES);

  fpi_ssm_set_data (self->cmd_ssm, data, (GDestroyNotify) fp_cmd_ssm_done_data_free);

  fpi_ssm_start (self->cmd_ssm, fp_cmd_ssm_done);
}

static void
focaltech_moc_start_cmd (FpDevice *device, guint8 *buffer_out,
                         gsize length_out, gsize length_in,
                         gboolean can_be_cancelled,
                         gboolean bypass_transport,
                         SynCmdMsgCallback callback)
{
  focaltech_moc_start_cmd_full (device, buffer_out, length_out, length_in,
                                can_be_cancelled, bypass_transport,
                                FOCALTECH_MOC_CMD_TIMEOUT, callback);
}

static void
focaltech_moc_send_frame (FpDevice *device, GByteArray *frame,
                          gsize length_in, guint timeout,
                          SynCmdMsgCallback callback)
{
  gsize framesz = frame->len;

  focaltech_moc_start_cmd_full (device, g_byte_array_free (frame, FALSE), framesz,
                                length_in, FALSE, TRUE, timeout, callback);
}

static void
focaltech_moc_get_cmd (FpDevice *device, guint8 *buffer_out,
                       gsize length_out, gsize length_in,
                       gboolean can_be_cancelled,
                       SynCmdMsgCallback callback)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  g_autofree guint8 *plaintext = buffer_out;

  g_autoptr(GError) error = NULL;
  GByteArray *wrapped = NULL;
  gsize wrappedsz;

  if (self->transport == NULL)
    {
      focaltech_moc_start_cmd (device, g_steal_pointer (&plaintext), length_out,
                               length_in, can_be_cancelled, FALSE, callback);
      return;
    }

  wrapped = focaltech_moc_transport_wrap (self->transport, plaintext, length_out, &error);
  if (wrapped == NULL)
    {
      callback (self, NULL, 0, g_steal_pointer (&error));
      return;
    }

  wrappedsz = wrapped->len;
  focaltech_moc_start_cmd (device, g_byte_array_free (wrapped, FALSE), wrappedsz,
                           FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE,
                           can_be_cancelled, FALSE, callback);
}

static gboolean
focaltech_moc_uses_transport (FpiDeviceFocaltechMoc *self)
{
  return self->transport != NULL;
}

/* Older sensors use 0x05 for full storage. */
static GError *
focaltech_moc_status_error (uint8_t status, const char *what)
{
  switch (status)
    {
    case FOCALTECH_MOC_STATUS_TEMPLATE_FULL:
      return fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_FULL,
                                       "%s: template storage full", what);

    case FOCALTECH_MOC_STATUS_TEMPLATE_NOT_FOUND:
      return fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_NOT_FOUND,
                                       "%s: template not found", what);

    case FOCALTECH_MOC_STATUS_TEMPLATE_INCOMPATIBLE:
      return fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                       "%s: stored templates use an incompatible format", what);

    default:
      return fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                       "%s: device status 0x%02x", what, status);
    }
}

/* Older sensors use INVALID for empty results. */
static gboolean
focaltech_moc_status_is_success (FpiDeviceFocaltechMoc *self, uint8_t status)
{
  if (status == FOCALTECH_MOC_STATUS_OK)
    return TRUE;

  return status == FOCALTECH_MOC_STATUS_INVALID && !focaltech_moc_uses_transport (self);
}

static GError *
focaltech_moc_response_error (FpiDeviceFocaltechMoc *self, uint8_t status, const char *what)
{
  if (focaltech_moc_uses_transport (self))
    return focaltech_moc_status_error (status, what);

  return fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO, "Can't get response!!");
}

struct UserId
{
  uint8_t uid[32];
};

static void
fprint_set_uid (FpPrint *print, uint8_t *uid, size_t size)
{
  GVariant *var_uid;
  GVariant *var_data;

  var_uid = g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE, uid, size, 1);
  var_data = g_variant_new ("(@ay)", var_uid);
  fpi_print_set_type (print, FPI_PRINT_RAW);
  fpi_print_set_device_stored (print, TRUE);
  g_object_set (print, "fpi-data", var_data, NULL);
}

enum enroll_states {
  ENROLL_RSP_RETRY,
  ENROLL_RSP_ENROLL_REPORT,
  ENROLL_RSP_ENROLL_OK,
  ENROLL_RSP_ENROLL_CANCEL_REPORT,
};

static void
enroll_status_report (FpiDeviceFocaltechMoc *self, int enroll_status_id,
                      int data, GError *error)
{
  FpDevice *device = FP_DEVICE (self);

  switch (enroll_status_id)
    {
    case ENROLL_RSP_RETRY:
      {
        fpi_device_enroll_progress (device, self->num_frames, NULL,
                                    fpi_device_retry_new (FP_DEVICE_RETRY_CENTER_FINGER));
        break;
      }

    case ENROLL_RSP_ENROLL_REPORT:
      {
        fpi_device_enroll_progress (device, self->num_frames, NULL, NULL);
        break;
      }

    case ENROLL_RSP_ENROLL_OK:
      {
        FpPrint *print = NULL;
        fp_info ("Enrollment was successful!");
        fpi_device_get_enroll_data (device, &print);
        fpi_device_enroll_complete (device, g_object_ref (print), NULL);
        break;
      }

    case ENROLL_RSP_ENROLL_CANCEL_REPORT:
      {
        fpi_device_enroll_complete (device, NULL,
                                    fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                              "Enrollment failed (%d) (ENROLL_RSP_ENROLL_CANCEL_REPORT)",
                                                              data));
      }
    }
}

static GError *
focaltech_moc_cancelled_error (void)
{
  return g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED,
                              "Operation was cancelled");
}

static void
task_ssm_done (FpiSsm *ssm, FpDevice *device, GError *error)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  self->num_frames = 0;
  self->task_ssm = NULL;

  if (error)
    fpi_device_action_error (device, g_steal_pointer (&error));
}

static const char *
get_g_usb_device_direction_des (GUsbDeviceDirection dir)
{
  switch (dir)
    {
    case G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST:
      return "G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST";

    case G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE:
      return "G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE";

    default:
      return "unknown";
    }
}

static gboolean
usb_claim_interface_probe (FpDevice *device, gboolean claim, GError **error)
{
  g_autoptr(GPtrArray) interfaces = NULL;
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  int i;

  interfaces = g_usb_device_get_interfaces (fpi_device_get_usb_device (device), error);
  if (interfaces == NULL)
    return FALSE;

  for (i = 0; i < interfaces->len; i++)
    {
      GUsbInterface *cur_iface = g_ptr_array_index (interfaces, i);
      g_autoptr(GPtrArray) endpoints = g_usb_interface_get_endpoints (cur_iface);

      fp_dbg ("class:%x, subclass:%x, protocol:%x",
              g_usb_interface_get_class (cur_iface),
              g_usb_interface_get_subclass (cur_iface),
              g_usb_interface_get_protocol (cur_iface));

      if (claim)
        {
          for (int j = 0; j < endpoints->len; j++)
            {
              GUsbEndpoint *endpoint = g_ptr_array_index (endpoints, j);
              GBytes *bytes = g_usb_endpoint_get_extra (endpoint);

              fp_dbg ("bytes size:%ld", g_bytes_get_size (bytes));

              fp_dbg ("kind:%x, max packet size:%d, poll interval:%d, refresh:%x, "
                      "sync address:%x, address:%x, number:%d, direction:%s",
                      g_usb_endpoint_get_kind (endpoint),
                      g_usb_endpoint_get_maximum_packet_size (endpoint),
                      g_usb_endpoint_get_polling_interval (endpoint),
                      g_usb_endpoint_get_refresh (endpoint),
                      g_usb_endpoint_get_synch_address (endpoint),
                      g_usb_endpoint_get_address (endpoint),
                      g_usb_endpoint_get_number (endpoint),
                      get_g_usb_device_direction_des (g_usb_endpoint_get_direction (endpoint)));

              if (g_usb_endpoint_get_direction (endpoint) == G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST)
                self->bulk_in_ep = g_usb_endpoint_get_address (endpoint);
              else
                self->bulk_out_ep = g_usb_endpoint_get_address (endpoint);
            }

          if (!g_usb_device_claim_interface (fpi_device_get_usb_device (device),
                                             g_usb_interface_get_number (cur_iface),
                                             0, error))
            return FALSE;
        }
      else if (!g_usb_device_release_interface (fpi_device_get_usb_device (device),
                                                g_usb_interface_get_number (cur_iface),
                                                0, error))
        {
          return FALSE;
        }
    }

  return TRUE;
}

static void
focaltech_moc_session_clear (FpiDeviceFocaltechMoc *self)
{
  g_clear_pointer (&self->transport, focaltech_moc_transport_free);
  g_clear_pointer (&self->protocol_info, g_bytes_unref);
  self->protocol_info_known = FALSE;
  self->session_incompatible = FALSE;
  self->session_dirty = FALSE;
  self->session_drain = 0;
  self->session_retries = 0;
}

static void
task_ssm_init_done (FpiSsm *ssm, FpDevice *device, GError *error)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  self->task_ssm = NULL;

  if (error == NULL && fpi_device_action_is_cancelled (device))
    error = focaltech_moc_cancelled_error ();

  if (error)
    {
      usb_claim_interface_probe (device, FALSE, NULL);
      focaltech_moc_session_clear (self);
      g_usb_device_close (fpi_device_get_usb_device (device), NULL);
    }

  fpi_device_open_complete (FP_DEVICE (self), g_steal_pointer (&error));
}

struct EnrollTimes
{
  uint8_t enroll_times;
};

static void
focaltech_moc_get_enroll_times (FpiDeviceFocaltechMoc *self,
                                uint8_t               *buffer_in,
                                gsize                  length_in,
                                GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct EnrollTimes *enroll_times = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in,
                                  sizeof (struct EnrollTimes), "get enroll times"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  enroll_times = (struct EnrollTimes *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Get enroll times"));
    }
  else
    {
      fp_dbg ("focaltechmoc enroll_times: %d", enroll_times->enroll_times + 1);
      fpi_device_set_nr_enroll_stages (FP_DEVICE (self), enroll_times->enroll_times + 1);
      fpi_ssm_next_state (self->task_ssm);
    }
}

/* The transport sensors can capture during the key exchange. */
static void
focaltech_moc_release_finger (FpiDeviceFocaltechMoc *self,
                              uint8_t               *buffer_in,
                              gsize                  length_in,
                              GError                *error)
{
  FpCmd *fp_cmd = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, 0, "release finger"))
    return;

  fp_cmd = (FpCmd *) buffer_in;

  if (fp_cmd->code != 0x04)
    fpi_ssm_mark_failed (self->task_ssm,
                         focaltech_moc_response_error (self, fp_cmd->code, "Release finger"));
  else
    fpi_ssm_next_state (self->task_ssm);
}

#define FOCALTECH_MOC_CMD_PLATFORM_SELECT 0x41
#define FOCALTECH_MOC_CMD_SYSTEM_INFO 0x42
#define FOCALTECH_MOC_CMD_PROTOCOL_INFO 0x49

#define FOCALTECH_MOC_SYSTEM_INFO_GET_CAPS 0x09
#define FOCALTECH_MOC_CAPS_SIZE 10
#define FOCALTECH_MOC_CAPS_VERSION 0x03
#define FOCALTECH_MOC_CAPS_POLICY_STRICT 0x02
#define FOCALTECH_MOC_CAP_PLATFORM_SELECT (1u << 0)
#define FOCALTECH_MOC_CAP_SCOPED_USER_INFO (1u << 1)

#define FOCALTECH_MOC_PLATFORM_LINUX 0x02
#define FOCALTECH_MOC_PLATFORM_MODE_NONE 0x00

#define FOCALTECH_MOC_PROTOCOL_INFO_MAGIC "FTPI"
#define FOCALTECH_MOC_PROTOCOL_INFO_HEADER_SIZE 20
#define FOCALTECH_MOC_PROTOCOL_INFO_MAX_SIZE 128
#define FOCALTECH_MOC_PROTOCOL_INFO_ROLE_APP 3
#define FOCALTECH_MOC_PROTOCOL_INFO_MAJOR 1
#define FOCALTECH_MOC_PROTOCOL_INFO_TLV_CRITICAL 0x80

#define FOCALTECH_MOC_SESSION_DRAIN_TIMEOUT 500

/* The sensor takes about a second to compute the shared secret. */
#define FOCALTECH_MOC_KEY_EXCHANGE_TIMEOUT 2000
#define FOCALTECH_MOC_KEY_CONFIRM_TIMEOUT 3000

enum session_states {
  SESSION_DRAIN,
  SESSION_KEY_EXCHANGE,
  SESSION_KEY_CONFIRM,
  SESSION_PROTOCOL_INFO,
  SESSION_GET_CAPS,
  SESSION_SELECT_PLATFORM,
  SESSION_NUM_STATES,
};

static void
focaltech_moc_session_incompatible (FpiDeviceFocaltechMoc *self, GError *error)
{
  self->session_incompatible = TRUE;
  fpi_ssm_mark_failed (self->session_ssm, error);
}

static void focaltech_moc_session_drain (FpiDeviceFocaltechMoc *self);

static void
focaltech_moc_session_drain_cb (FpiDeviceFocaltechMoc *self,
                                uint8_t               *buffer_in,
                                gsize                  length_in,
                                GError                *error)
{
  g_autoptr(GError) local_error = error;

  if (local_error != NULL)
    {
      if (g_error_matches (local_error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
        fpi_ssm_next_state (self->session_ssm);
      else
        fpi_ssm_mark_failed (self->session_ssm, g_steal_pointer (&local_error));
      return;
    }

  fp_dbg ("Dropping %zu leftover bytes before the key exchange", length_in);
  self->session_drain--;
  focaltech_moc_session_drain (self);
}

static void
focaltech_moc_session_drain (FpiDeviceFocaltechMoc *self)
{
  if (self->session_drain == 0)
    {
      fpi_ssm_next_state (self->session_ssm);
      return;
    }

  focaltech_moc_start_cmd_full (FP_DEVICE (self), NULL, 0,
                                FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE,
                                FALSE, TRUE, FOCALTECH_MOC_SESSION_DRAIN_TIMEOUT,
                                focaltech_moc_session_drain_cb);
}

static void
focaltech_moc_key_exchange_cb (FpiDeviceFocaltechMoc *self,
                               uint8_t               *buffer_in,
                               gsize                  length_in,
                               GError                *error)
{
  g_autoptr(GError) local_error = error;

  if (local_error)
    {
      fpi_ssm_mark_failed (self->session_ssm, g_steal_pointer (&local_error));
      return;
    }

  if ((length_in == 0 || buffer_in[0] != FOCALTECH_MOC_TRANSPORT_HEAD_PLAIN) &&
      self->session_drain > 0)
    {
      fp_dbg ("Dropping %zu stale bytes before the key exchange reply", length_in);
      self->session_drain--;
      focaltech_moc_start_cmd_full (FP_DEVICE (self), NULL, 0,
                                    FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE,
                                    FALSE, TRUE, FOCALTECH_MOC_KEY_EXCHANGE_TIMEOUT,
                                    focaltech_moc_key_exchange_cb);
      return;
    }

  self->session_drain = 0;
  self->session_dirty = FALSE;

  if (!focaltech_moc_transport_key_exchange_reply (self->transport, buffer_in,
                                                   length_in, &local_error))
    fpi_ssm_mark_failed (self->session_ssm, g_steal_pointer (&local_error));
  else
    fpi_ssm_next_state (self->session_ssm);
}

static void
focaltech_moc_key_confirm_cb (FpiDeviceFocaltechMoc *self,
                              uint8_t               *buffer_in,
                              gsize                  length_in,
                              GError                *error)
{
  g_autoptr(GError) local_error = error;

  if (local_error == NULL)
    focaltech_moc_transport_key_confirm_reply (self->transport, buffer_in,
                                               length_in, &local_error);

  if (local_error)
    fpi_ssm_mark_failed (self->session_ssm, g_steal_pointer (&local_error));
  else
    fpi_ssm_next_state (self->session_ssm);
}

static gboolean
focaltech_moc_protocol_info_check (const uint8_t *info, gsize info_sz, GError **error)
{
  guint8 seen[FOCALTECH_MOC_PROTOCOL_INFO_TLV_CRITICAL] = { 0 };
  guint16 header_sz;
  guint16 total_sz;
  guint32 required;
  gsize offset;

  if (info_sz < FOCALTECH_MOC_PROTOCOL_INFO_HEADER_SIZE ||
      info_sz > FOCALTECH_MOC_PROTOCOL_INFO_MAX_SIZE ||
      memcmp (info, FOCALTECH_MOC_PROTOCOL_INFO_MAGIC, 4) != 0 ||
      info[4] != 1)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                   "Protocol info: unknown record layout");
      return FALSE;
    }

  header_sz = info[5];
  total_sz = FP_READ_UINT16_LE (info + 6);
  if (header_sz < FOCALTECH_MOC_PROTOCOL_INFO_HEADER_SIZE ||
      header_sz > total_sz || total_sz != info_sz)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                   "Protocol info: header %u total %u for %zu bytes",
                   header_sz, total_sz, info_sz);
      return FALSE;
    }

  if (info[8] != FOCALTECH_MOC_PROTOCOL_INFO_ROLE_APP ||
      info[9] != FOCALTECH_MOC_PROTOCOL_INFO_MAJOR ||
      info[11] != 0)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                   "Protocol info: role %u protocol %u.%u not supported",
                   info[8], info[9], info[10]);
      return FALSE;
    }

  required = FP_READ_UINT32_LE (info + 16);
  if (required != 0)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                   "Protocol info: required features 0x%08x not supported", required);
      return FALSE;
    }

  for (offset = header_sz; offset < total_sz;)
    {
      guint8 type;
      guint8 length;

      if (total_sz - offset < 2)
        {
          g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                       "Protocol info: truncated record at %zu", offset);
          return FALSE;
        }

      type = info[offset];
      length = info[offset + 1];
      if (length > total_sz - offset - 2 ||
          seen[type & ~FOCALTECH_MOC_PROTOCOL_INFO_TLV_CRITICAL]++ != 0)
        {
          g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                       "Protocol info: malformed record 0x%02x at %zu", type, offset);
          return FALSE;
        }

      if (type & FOCALTECH_MOC_PROTOCOL_INFO_TLV_CRITICAL)
        {
          g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                       "Protocol info: critical record 0x%02x not supported", type);
          return FALSE;
        }

      offset += 2 + length;
    }

  return TRUE;
}

static void
focaltech_moc_protocol_info_cb (FpiDeviceFocaltechMoc *self,
                                uint8_t               *buffer_in,
                                gsize                  length_in,
                                GError                *error)
{
  g_autoptr(GBytes) info = NULL;
  GError *local_error = NULL;
  FpCmd *fp_cmd;

  if (error)
    {
      fpi_ssm_mark_failed (self->session_ssm, error);
      return;
    }

  fp_cmd = (FpCmd *) buffer_in;

  /* Firmware that predates discovery returns INVALID. */
  if (fp_cmd->code == FOCALTECH_MOC_STATUS_OK)
    {
      gsize info_sz = length_in - sizeof (FpCmd) - 1;

      if (!focaltech_moc_protocol_info_check (fp_cmd->payload, info_sz, &local_error))
        {
          focaltech_moc_session_incompatible (self, local_error);
          return;
        }
      info = g_bytes_new (fp_cmd->payload, info_sz);
    }
  else if (fp_cmd->code != FOCALTECH_MOC_STATUS_INVALID)
    {
      fpi_ssm_mark_failed (self->session_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Protocol info"));
      return;
    }

  /* Protocol information is stable until close. */
  if (self->protocol_info_known)
    {
      gboolean same = info == NULL ?
                      self->protocol_info == NULL :
                      self->protocol_info != NULL && g_bytes_equal (info, self->protocol_info);

      if (!same)
        {
          focaltech_moc_session_incompatible (self,
                                              fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                                        "Protocol info changed between sessions"));
          return;
        }
    }
  else
    {
      self->protocol_info = g_steal_pointer (&info);
      self->protocol_info_known = TRUE;
    }

  fpi_ssm_next_state (self->session_ssm);
}

static void
focaltech_moc_get_caps_cb (FpiDeviceFocaltechMoc *self,
                           uint8_t               *buffer_in,
                           gsize                  length_in,
                           GError                *error)
{
  FpCmd *fp_cmd;
  const uint8_t *caps;
  guint32 flags;
  const guint32 needed = FOCALTECH_MOC_CAP_PLATFORM_SELECT | FOCALTECH_MOC_CAP_SCOPED_USER_INFO;

  if (error)
    {
      fpi_ssm_mark_failed (self->session_ssm, error);
      return;
    }

  fp_cmd = (FpCmd *) buffer_in;
  caps = fp_cmd->payload;

  if (fp_cmd->code == FOCALTECH_MOC_STATUS_INVALID)
    {
      focaltech_moc_session_incompatible (self,
                                          fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                                    "Sensor firmware does not support platform selection"));
      return;
    }

  if (fp_cmd->code != FOCALTECH_MOC_STATUS_OK)
    {
      fpi_ssm_mark_failed (self->session_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Get capabilities"));
      return;
    }

  if (length_in != sizeof (FpCmd) + FOCALTECH_MOC_CAPS_SIZE + 1)
    {
      focaltech_moc_session_incompatible (self,
                                          fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                                    "Capabilities: unexpected size %zu",
                                                                    length_in));
      return;
    }

  /* Strict policy isolates platform templates. */
  if (caps[0] != FOCALTECH_MOC_CAPS_VERSION || caps[1] != FOCALTECH_MOC_CAPS_POLICY_STRICT)
    {
      focaltech_moc_session_incompatible (self,
                                          fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                                    "Capabilities: version 0x%02x policy 0x%02x",
                                                                    caps[0], caps[1]));
      return;
    }

  flags = FP_READ_UINT32_LE (caps + 2);
  if ((flags & needed) != needed ||
      caps[6] > FOCALTECH_MOC_PLATFORM_LINUX || caps[7] < FOCALTECH_MOC_PLATFORM_LINUX ||
      caps[8] != FOCALTECH_MOC_PLATFORM_MODE_NONE)
    {
      focaltech_moc_session_incompatible (self,
                                          fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                                    "Capabilities: flags 0x%08x platforms %u-%u",
                                                                    flags, caps[6], caps[7]));
      return;
    }

  fpi_ssm_next_state (self->session_ssm);
}

static void
focaltech_moc_select_platform_cb (FpiDeviceFocaltechMoc *self,
                                  uint8_t               *buffer_in,
                                  gsize                  length_in,
                                  GError                *error)
{
  FpCmd *fp_cmd;

  if (error)
    {
      fpi_ssm_mark_failed (self->session_ssm, error);
      return;
    }

  fp_cmd = (FpCmd *) buffer_in;
  switch (fp_cmd->code)
    {
    case FOCALTECH_MOC_STATUS_OK:
      fpi_ssm_next_state (self->session_ssm);
      return;

    case FOCALTECH_MOC_STATUS_PARA_ERR:
    case FOCALTECH_MOC_STATUS_INVALID:
    case FOCALTECH_MOC_STATUS_PLATFORM_UNSUPPORTED:
      focaltech_moc_session_incompatible (self,
                                          focaltech_moc_status_error (fp_cmd->code,
                                                                      "Select Linux platform"));
      return;

    default:
      fpi_ssm_mark_failed (self->session_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Select Linux platform"));
      return;
    }
}

static void
focaltech_moc_session_run_state (FpiSsm *ssm, FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  g_autoptr(GError) error = NULL;
  GByteArray *frame = NULL;
  guint8 *cmd_buf = NULL;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case SESSION_DRAIN:
      self->session_drain = self->session_dirty ? FOCALTECH_MOC_SESSION_DRAIN_FRAMES : 0;
      focaltech_moc_session_drain (self);
      break;

    case SESSION_KEY_EXCHANGE:
      /* An old reply may arrive after the drain timeout. */
      self->session_drain = self->session_dirty ? FOCALTECH_MOC_SESSION_DRAIN_FRAMES : 0;
      frame = focaltech_moc_transport_key_exchange_request (self->transport, &error);
      if (frame == NULL)
        {
          fpi_ssm_mark_failed (ssm, g_steal_pointer (&error));
          break;
        }

      focaltech_moc_send_frame (device, frame, FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE,
                                FOCALTECH_MOC_KEY_EXCHANGE_TIMEOUT,
                                focaltech_moc_key_exchange_cb);
      break;

    case SESSION_KEY_CONFIRM:
      frame = focaltech_moc_transport_key_confirm_request (self->transport, &error);
      if (frame == NULL)
        {
          fpi_ssm_mark_failed (ssm, g_steal_pointer (&error));
          break;
        }

      focaltech_moc_send_frame (device, frame, FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE,
                                FOCALTECH_MOC_KEY_CONFIRM_TIMEOUT,
                                focaltech_moc_key_confirm_cb);
      break;

    case SESSION_PROTOCOL_INFO:
      cmd_buf = focaltech_moc_compose_cmd (FOCALTECH_MOC_CMD_PROTOCOL_INFO, NULL, 0);
      focaltech_moc_get_cmd (device, cmd_buf, sizeof (FpCmd) + sizeof (uint8_t),
                             0, FALSE, focaltech_moc_protocol_info_cb);
      break;

    case SESSION_GET_CAPS:
      {
        const uint8_t index = FOCALTECH_MOC_SYSTEM_INFO_GET_CAPS;

        cmd_buf = focaltech_moc_compose_cmd (FOCALTECH_MOC_CMD_SYSTEM_INFO, &index, sizeof (index));
        focaltech_moc_get_cmd (device, cmd_buf, sizeof (FpCmd) + sizeof (index) + sizeof (uint8_t),
                               0, FALSE, focaltech_moc_get_caps_cb);
        break;
      }

    case SESSION_SELECT_PLATFORM:
      {
        /* marker || selector version || platform || mode || reserved */
        const uint8_t selector[] = {
          0x50, 0x03, FOCALTECH_MOC_PLATFORM_LINUX, FOCALTECH_MOC_PLATFORM_MODE_NONE, 0x00
        };

        cmd_buf = focaltech_moc_compose_cmd (FOCALTECH_MOC_CMD_PLATFORM_SELECT,
                                             selector, sizeof (selector));
        focaltech_moc_get_cmd (device, cmd_buf, sizeof (FpCmd) + sizeof (selector) + sizeof (uint8_t),
                               0, FALSE, focaltech_moc_select_platform_cb);
        break;
      }
    }
}

static void focaltech_moc_session_start (FpiDeviceFocaltechMoc *self);

static void
focaltech_moc_session_done (FpiSsm *ssm, FpDevice *device, GError *error)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  FpiSsm *task = g_steal_pointer (&self->pending_task);

  self->session_ssm = NULL;

  if (error)
    {
      focaltech_moc_transport_reset (self->transport);
      self->session_dirty = TRUE;

      /* A stale key exchange reply may match the plaintext header. */
      if (self->session_retries > 0 && !self->session_incompatible &&
          !fpi_device_action_is_cancelled (device))
        {
          fp_dbg ("Session setup failed, retrying: %s", error->message);
          g_clear_error (&error);
          self->session_retries--;
          self->pending_task = task;
          focaltech_moc_session_start (self);
          return;
        }
    }

  if (task != NULL)
    {
      if (error == NULL && fpi_device_action_is_cancelled (device))
        error = focaltech_moc_cancelled_error ();

      if (error)
        {
          fpi_ssm_free (task);
          self->task_ssm = NULL;
          fpi_device_action_error (device, error);
          return;
        }

      fpi_ssm_start (task, task_ssm_done);
      return;
    }

  if (error)
    fpi_ssm_mark_failed (self->task_ssm, error);
  else
    fpi_ssm_next_state (self->task_ssm);
}

static void
focaltech_moc_session_start (FpiDeviceFocaltechMoc *self)
{
  self->session_ssm = fpi_ssm_new (FP_DEVICE (self), focaltech_moc_session_run_state,
                                   SESSION_NUM_STATES);
  fpi_ssm_start (self->session_ssm, focaltech_moc_session_done);
}

static void
focaltech_moc_task_start (FpiDeviceFocaltechMoc *self)
{
  if (self->transport == NULL || focaltech_moc_transport_is_active (self->transport))
    {
      fpi_ssm_start (self->task_ssm, task_ssm_done);
      return;
    }

  if (self->session_incompatible)
    {
      g_clear_pointer (&self->task_ssm, fpi_ssm_free);
      fpi_device_action_error (FP_DEVICE (self),
                               fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                         "Sensor protocol not supported"));
      return;
    }

  self->pending_task = self->task_ssm;
  self->session_retries = 1;
  focaltech_moc_session_start (self);
}

enum dev_init_states {
  DEV_INIT_SESSION,
  DEV_INIT_GET_ENROLL_TIMES,
  DEV_INIT_RELEASE_FINGER,
  DEV_INIT_STATES,
};

static void
dev_init_handler (FpiSsm *ssm, FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  guint8 *cmd_buf = NULL;
  uint16_t cmd_len = 0;
  uint16_t resp_len = 0;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case DEV_INIT_SESSION:
      if (self->transport == NULL)
        {
          fpi_ssm_next_state (ssm);
        }
      else
        {
          self->session_retries = 0;
          focaltech_moc_session_start (self);
        }
      break;

    case DEV_INIT_GET_ENROLL_TIMES:
      cmd_len = 0;
      resp_len = sizeof (struct EnrollTimes);
      cmd_buf = focaltech_moc_compose_cmd (0xa5, NULL, cmd_len);
      focaltech_moc_get_cmd (device, cmd_buf,
                             sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                             sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                             1,
                             focaltech_moc_get_enroll_times);
      break;

    case DEV_INIT_RELEASE_FINGER:
      if (focaltech_moc_uses_transport (self))
        {
          fpi_ssm_next_state (ssm);
          break;
        }

      {
        uint8_t d1 = 0x78;
        cmd_len = sizeof (d1);
        resp_len = 0;
        cmd_buf = focaltech_moc_compose_cmd (0x82, &d1, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_release_finger);
        break;
      }
    }
}

static void
focaltech_moc_open (FpDevice *device)
{
  g_autoptr(GError) error = NULL;
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  if (!g_usb_device_reset (fpi_device_get_usb_device (device), &error))
    {
      g_usb_device_close (fpi_device_get_usb_device (device), NULL);
      fpi_device_open_complete (FP_DEVICE (self), g_steal_pointer (&error));
      return;
    }

  if (!usb_claim_interface_probe (device, TRUE, &error))
    {
      g_usb_device_close (fpi_device_get_usb_device (device), NULL);
      fpi_device_open_complete (FP_DEVICE (self), g_steal_pointer (&error));
      return;
    }

  focaltech_moc_session_clear (self);

  if (fpi_device_get_driver_data (device) & FOCALTECH_QUIRK_TRANSPORT)
    {
      self->transport = focaltech_moc_transport_new ();

      if (fpi_device_emulation_mode_enabled (device))
        focaltech_moc_transport_set_fixed_key (self->transport,
                                               focaltech_moc_emulation_private_key,
                                               focaltech_moc_emulation_public_key);
    }

  self->task_ssm = fpi_ssm_new (FP_DEVICE (self), dev_init_handler, DEV_INIT_STATES);
  fpi_ssm_start (self->task_ssm, task_ssm_init_done);
}

static void
task_ssm_exit_done (FpiSsm *ssm, FpDevice *device, GError *error)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  if (!error)
    usb_claim_interface_probe (device, FALSE, &error);

  focaltech_moc_session_clear (self);

  fpi_device_close_complete (FP_DEVICE (self), error);
  self->task_ssm = NULL;
}

enum dev_exit_states {
  DEV_EXIT_START,
  DEV_EXIT_STATES,
};

static void
dev_exit_handler (FpiSsm *ssm, FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case DEV_EXIT_START:
      fpi_ssm_next_state (self->task_ssm);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
focaltech_moc_close (FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  fp_info ("Focaltechmoc dev_exit");
  self->task_ssm = fpi_ssm_new (FP_DEVICE (self), dev_exit_handler, DEV_EXIT_STATES);
  fpi_ssm_start (self->task_ssm, task_ssm_exit_done);
}

#define FOCALTECH_MOC_CMD_CANCEL_ENROLL 0xa7

/* An unfinished enrollment survives a new session. Cancel-enroll also succeeds
 * when idle. */
static void
focaltech_moc_cancel_enroll_cb (FpiDeviceFocaltechMoc *self,
                                uint8_t               *buffer_in,
                                gsize                  length_in,
                                GError                *error)
{
  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, 0, "cancel enroll"))
    return;

  if (((FpCmd *) buffer_in)->code != FOCALTECH_MOC_STATUS_OK)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (((FpCmd *) buffer_in)->code,
                                                       "Cancel enroll"));
      return;
    }

  fpi_ssm_next_state (self->task_ssm);
}

static void
focaltech_moc_cancel_enroll (FpiDeviceFocaltechMoc *self)
{
  guint8 *cmd_buf;

  if (!focaltech_moc_uses_transport (self))
    {
      fpi_ssm_next_state (self->task_ssm);
      return;
    }

  cmd_buf = focaltech_moc_compose_cmd (FOCALTECH_MOC_CMD_CANCEL_ENROLL, NULL, 0);
  focaltech_moc_get_cmd (FP_DEVICE (self), cmd_buf, sizeof (FpCmd) + sizeof (uint8_t),
                         sizeof (FpCmd) + sizeof (uint8_t), FALSE,
                         focaltech_moc_cancel_enroll_cb);
}

enum identify_states {
  MOC_IDENTIFY_CANCEL_ENROLL,
  MOC_IDENTIFY_RELEASE_FINGER,
  MOC_IDENTIFY_WAIT_FINGER,
  MOC_IDENTIFY_WAIT_FINGER_DELAY,
  MOC_IDENTIFY_CHECK_PRESENT,
  MOC_IDENTIFY_DISCARD_IMAGE,
  MOC_IDENTIFY_CAPTURE,
  MOC_IDENTIFY_MATCH,
  MOC_IDENTIFY_NUM_STATES,
};

static void
focaltech_moc_identify_wait_finger_cb (FpiDeviceFocaltechMoc *self,
                                       uint8_t               *buffer_in,
                                       gsize                  length_in,
                                       GError                *error)
{
  FpCmd *fp_cmd = NULL;
  uint8_t *finger_status = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, sizeof (uint8_t), "finger status"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  finger_status = (uint8_t *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Finger status"));
    }
  else
    {

      if (*finger_status == 0x01)
        {
          /* A captured image can outlast the touch. */
          if (focaltech_moc_uses_transport (self) && !self->identify_waited)
            fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_CHECK_PRESENT);
          else
            fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_CAPTURE);
        }
      else
        {
          self->identify_waited = TRUE;
          fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_WAIT_FINGER_DELAY);
        }
    }
}

static void
focaltech_moc_identify_check_present_cb (FpiDeviceFocaltechMoc *self,
                                         uint8_t               *buffer_in,
                                         gsize                  length_in,
                                         GError                *error)
{
  FpCmd *fp_cmd = NULL;
  uint8_t *present = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, sizeof (uint8_t), "finger presence"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  present = (uint8_t *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Finger presence"));
      return;
    }

  if (fpi_device_action_is_cancelled (FP_DEVICE (self)))
    {
      fpi_ssm_mark_failed (self->task_ssm, focaltech_moc_cancelled_error ());
      return;
    }

  switch (*present)
    {
    case 0x01:
      fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_CAPTURE);
      break;

    case 0x00:
      fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_DISCARD_IMAGE);
      break;

    default:
      fpi_ssm_mark_failed (self->task_ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Unexpected finger presence 0x%02x",
                                                     *present));
      break;
    }
}

static void
focaltech_moc_identify_discard_image_cb (FpiDeviceFocaltechMoc *self,
                                         uint8_t               *buffer_in,
                                         gsize                  length_in,
                                         GError                *error)
{
  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, 0, "discard image"))
    return;

  if (((FpCmd *) buffer_in)->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (((FpCmd *) buffer_in)->code,
                                                       "Discard image"));
      return;
    }

  self->identify_waited = TRUE;
  fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_WAIT_FINGER);
}

static void
focaltech_moc_identify_wait_finger_delay (FpDevice *device,
                                          void     *user_data)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  fpi_ssm_jump_to_state (self->task_ssm, MOC_IDENTIFY_WAIT_FINGER);
}

enum FprintError {
  ERROR_NONE,
  ERROR_QUALITY,
  ERROR_SHORT,
  ERROR_LEFT,
  ERROR_RIGHT,
  ERROR_NONFINGER,
  ERROR_NOMOVE,
  ERROR_OTHER,
};

struct CaptureResult
{
  uint8_t error;
  uint8_t remain;
};

static void
focaltech_moc_identify_capture_cb (FpiDeviceFocaltechMoc *self,
                                   uint8_t               *buffer_in,
                                   gsize                  length_in,
                                   GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct CaptureResult *capture_result = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in,
                                  sizeof (struct CaptureResult), "capture"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  capture_result = (struct CaptureResult *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Capture"));
    }
  else
    {
      if (capture_result->error == ERROR_NONE)
        {
          fpi_ssm_next_state (self->task_ssm);
        }
      else
        {
          fpi_device_identify_report (FP_DEVICE (self), NULL, NULL,
                                      fpi_device_retry_new (FP_DEVICE_RETRY_GENERAL));
          fpi_device_identify_complete (FP_DEVICE (self), NULL);
          fpi_ssm_mark_completed (self->task_ssm);
        }
    }
}

static void
identify_status_report (FpiDeviceFocaltechMoc *self, FpPrint *print, GError *error)
{
  FpDevice *device = FP_DEVICE (self);

  if (print == NULL)
    {
      fpi_device_identify_report (device, NULL, NULL, NULL);
      fpi_device_identify_complete (device, NULL);
    }
  else
    {
      GPtrArray *prints;
      gboolean found = FALSE;
      guint index;

      fpi_device_get_identify_data (device, &prints);
      found = g_ptr_array_find_with_equal_func (prints,
                                                print,
                                                (GEqualFunc) fp_print_equal,
                                                &index);

      if (found)
        fpi_device_identify_report (device, g_ptr_array_index (prints, index), print, NULL);
      else
        fpi_device_identify_report (device, NULL, print, NULL);

      fpi_device_identify_complete (device, NULL);
    }
}

static void
focaltech_moc_identify_match_cb (FpiDeviceFocaltechMoc *self,
                                 uint8_t               *buffer_in,
                                 gsize                  length_in,
                                 GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct UserId *user_id = NULL;
  FpPrint *print = NULL;

  static const uint8_t no_match[sizeof (user_id->uid)] = { 0 };

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in,
                                  sizeof (struct UserId), "identify"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  user_id = (struct UserId *) (fp_cmd + 1);

  if (focaltech_moc_uses_transport (self) && fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Identify"));
      return;
    }

  /* A miss returns an all-zero ID. */
  if (fp_cmd->code == 0x04 &&
      !(focaltech_moc_uses_transport (self) &&
        memcmp (user_id->uid, no_match, sizeof (no_match)) == 0))
    {
      print = fp_print_new (FP_DEVICE (self));
      fprint_set_uid (print, user_id->uid, sizeof (user_id->uid));
    }

  identify_status_report (self, print, error);

  fpi_ssm_next_state (self->task_ssm);
}

static void
focaltech_identify_run_state (FpiSsm *ssm, FpDevice *device)
{
  guint8 *cmd_buf = NULL;
  uint16_t cmd_len = 0;
  uint16_t resp_len = 0;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case MOC_IDENTIFY_CANCEL_ENROLL:
      focaltech_moc_cancel_enroll (FPI_DEVICE_FOCALTECH_MOC (device));
      break;

    case MOC_IDENTIFY_RELEASE_FINGER:
      if (focaltech_moc_uses_transport (FPI_DEVICE_FOCALTECH_MOC (device)))
        {
          fpi_ssm_next_state (ssm);
          break;
        }

      {
        uint8_t d1 = 0x78;
        cmd_len = sizeof (d1);
        resp_len = 0;
        cmd_buf = focaltech_moc_compose_cmd (0x82, &d1, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_release_finger);
        break;
      }

    case MOC_IDENTIFY_WAIT_FINGER:
      {
        uint8_t data = 0x02;
        cmd_len = sizeof (uint8_t);
        resp_len = sizeof (uint8_t);
        cmd_buf = focaltech_moc_compose_cmd (0x80, &data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_identify_wait_finger_cb);
        break;
      }

    case MOC_IDENTIFY_WAIT_FINGER_DELAY:
      fpi_device_add_timeout (device, 50,
                              focaltech_moc_identify_wait_finger_delay,
                              NULL, NULL);
      break;

    case MOC_IDENTIFY_CHECK_PRESENT:
      {
        uint8_t d1 = 0x79;
        cmd_len = sizeof (d1);
        resp_len = sizeof (uint8_t);
        cmd_buf = focaltech_moc_compose_cmd (0x82, &d1, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               FALSE,
                               focaltech_moc_identify_check_present_cb);
        break;
      }

    case MOC_IDENTIFY_DISCARD_IMAGE:
      {
        uint8_t d1 = 0x78;
        cmd_len = sizeof (d1);
        resp_len = 0;
        cmd_buf = focaltech_moc_compose_cmd (0x82, &d1, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               FALSE,
                               focaltech_moc_identify_discard_image_cb);
        break;
      }

    case MOC_IDENTIFY_CAPTURE:
      cmd_len = 0;
      resp_len = sizeof (struct CaptureResult);
      cmd_buf = focaltech_moc_compose_cmd (0xa6, NULL, cmd_len);
      focaltech_moc_get_cmd (device, cmd_buf,
                             sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                             sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                             1,
                             focaltech_moc_identify_capture_cb);
      break;

    case MOC_IDENTIFY_MATCH:
      cmd_len = 0;
      resp_len = sizeof (struct UserId);
      cmd_buf = focaltech_moc_compose_cmd (0xaa, NULL, cmd_len);
      focaltech_moc_get_cmd (device, cmd_buf,
                             sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                             sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                             1,
                             focaltech_moc_identify_match_cb);
      break;
    }
}

static void
focaltech_moc_identify (FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  self->identify_waited = FALSE;
  self->task_ssm = fpi_ssm_new (device,
                                focaltech_identify_run_state,
                                MOC_IDENTIFY_NUM_STATES);
  focaltech_moc_task_start (self);
}

enum moc_enroll_states {
  MOC_ENROLL_CANCEL_ENROLL,
  MOC_ENROLL_GET_ENROLLED_INFO,
  MOC_ENROLL_GET_ENROLLED_LIST,
  MOC_ENROLL_RELEASE_FINGER,
  MOC_ENROLL_START_ENROLL,
  MOC_ENROLL_WAIT_FINGER,
  MOC_ENROLL_WAIT_FINGER_DELAY,
  MOC_ENROLL_ENROLL_CAPTURE,
  MOC_ENROLL_SET_ENROLLED_INFO,
  MOC_ENROLL_COMMIT_RESULT,
  MOC_ENROLL_NUM_STATES,
};

struct EnrolledInfoItem
{
  uint8_t uid[FOCALTECH_MOC_UID_PREFIX_LENGTH];
  uint8_t user_id[FOCALTECH_MOC_USER_ID_LENGTH];
};

struct UserDes
{
  uint8_t finger;
  char    username[FOCALTECH_MOC_USER_ID_LENGTH];
};

struct EnrolledInfo
{
  uint8_t                 actived[FOCALTECH_MOC_MAX_FINGERS];
  struct EnrolledInfoItem items[FOCALTECH_MOC_MAX_FINGERS];
  struct UserId           user_id[FOCALTECH_MOC_MAX_FINGERS];
  struct UserDes          user_des[FOCALTECH_MOC_MAX_FINGERS];
};

typedef struct
{
  GPtrArray           *list_result;
  struct EnrolledInfo *enrolled_info;
  gboolean             not_found;
} FpActionData;

struct EnrolledInfoSetData
{
  uint8_t                 data;
  struct EnrolledInfoItem items[FOCALTECH_MOC_MAX_FINGERS];
};

static void
fp_action_ssm_done_data_free (FpActionData *data)
{
  g_clear_pointer (&data->list_result, g_ptr_array_unref);
  g_clear_pointer (&data->enrolled_info, g_free);
  g_free (data);
}

static void
focaltech_moc_get_enrolled_info_cb (FpiDeviceFocaltechMoc *self,
                                    uint8_t               *buffer_in,
                                    gsize                  length_in,
                                    GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct EnrolledInfoItem *items = NULL;
  FpActionData *data = fpi_ssm_get_data (self->task_ssm);

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t),
                                           "get enrolled info"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  items = (struct EnrolledInfoItem *) (fp_cmd + 1);

  if (!focaltech_moc_status_is_success (self, fp_cmd->code))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Get enrolled info"));
    }
  else
    {
      if (fp_cmd->code == 0x04)
        {
          if (!focaltech_moc_require_response_len (self, length_in,
                                                   sizeof (FpCmd) +
                                                   FOCALTECH_MOC_MAX_FINGERS * sizeof (struct EnrolledInfoItem) +
                                                   sizeof (uint8_t),
                                                   "get enrolled info"))
            return;
          memcpy (&data->enrolled_info->items[0], items,
                  FOCALTECH_MOC_MAX_FINGERS * sizeof (struct EnrolledInfoItem));

        }
      else if (fp_cmd->code == 0x09)
        {
          memset (data->enrolled_info->actived, 0, FOCALTECH_MOC_MAX_FINGERS);
          memset (&data->enrolled_info->items[0], 0,
                  FOCALTECH_MOC_MAX_FINGERS * sizeof (struct EnrolledInfoItem));
        }

      fpi_ssm_next_state (self->task_ssm);
    }
}

struct UidList
{
  uint8_t       actived[FOCALTECH_MOC_MAX_FINGERS];
  struct UserId uid[FOCALTECH_MOC_MAX_FINGERS];
};

static int
focaltech_moc_get_enrolled_info_item (FpiDeviceFocaltechMoc *self,
                                      uint8_t *uid,
                                      struct EnrolledInfoItem **pitem, int *index)
{
  FpActionData *data = fpi_ssm_get_data (self->task_ssm);
  int ret = -1;
  int i;

  for (i = 0; i < FOCALTECH_MOC_MAX_FINGERS; i++)
    {
      struct EnrolledInfoItem *item = &data->enrolled_info->items[i];

      if (memcmp (item->uid, uid, FOCALTECH_MOC_UID_PREFIX_LENGTH) == 0)
        {
          data->enrolled_info->actived[i] = 1;
          *pitem = item;
          *index = i;
          ret = 0;
          break;
        }
    }

  return ret;
}

static void
focaltech_moc_get_enrolled_list_cb (FpiDeviceFocaltechMoc *self,
                                    uint8_t               *buffer_in,
                                    gsize                  length_in,
                                    GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct UidList *uid_list = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t),
                                           "get enrolled list"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  uid_list = (struct UidList *) (fp_cmd + 1);

  if (!focaltech_moc_status_is_success (self, fp_cmd->code))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Get enrolled list"));
    }
  else
    {
      FpActionData *data = fpi_ssm_get_data (self->task_ssm);

      if (fp_cmd->code == 0x04)
        {
          if (!focaltech_moc_require_response_len (self, length_in,
                                                   sizeof (FpCmd) +
                                                   sizeof (struct UidList) +
                                                   sizeof (uint8_t),
                                                   "get enrolled list"))
            return;
          for (size_t i = 0; i < FOCALTECH_MOC_MAX_FINGERS; i++)
            {
              if (uid_list->actived[i] != 0)
                {
                  struct UserId *user_id = &uid_list->uid[i];
                  FpPrint *print = fp_print_new (FP_DEVICE (self));
                  struct EnrolledInfoItem *item = NULL;
                  int index;

                  fp_info ("focaltechmoc add slot: %zu", i);

                  fprint_set_uid (print, user_id->uid, sizeof (user_id->uid));

                  if (focaltech_moc_get_enrolled_info_item (self, user_id->uid, &item, &index) == 0)
                    {
                      g_autofree gchar *userid_safe = NULL;
                      const gchar *username;

                      userid_safe = g_strndup ((const char *) &item->user_id, FOCALTECH_MOC_USER_ID_LENGTH);
                      fp_dbg ("%s", userid_safe);
                      fpi_print_fill_from_user_id (print, userid_safe);
                      memcpy (data->enrolled_info->user_id[index].uid, user_id->uid, 32);
                      data->enrolled_info->user_des[index].finger = fp_print_get_finger (print);
                      username = fp_print_get_username (print);

                      if (username != NULL)
                        g_strlcpy (data->enrolled_info->user_des[index].username,
                                   username,
                                   sizeof (data->enrolled_info->user_des[index].username));
                    }

                  g_ptr_array_add (data->list_result, g_object_ref_sink (print));
                }
            }

          for (size_t i = 0; i < FOCALTECH_MOC_MAX_FINGERS; i++)
            {
              struct EnrolledInfoItem *item = &data->enrolled_info->items[i];

              if (data->enrolled_info->actived[i] == 0)
                memset (item, 0, sizeof (struct EnrolledInfoItem));
            }
        }

      fpi_ssm_next_state (self->task_ssm);
    }
}

static void
focaltech_moc_enroll_wait_finger_cb (FpiDeviceFocaltechMoc *self,
                                     uint8_t               *buffer_in,
                                     gsize                  length_in,
                                     GError                *error)
{
  FpCmd *fp_cmd = NULL;
  uint8_t *finger_status = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, sizeof (uint8_t), "finger status"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  finger_status = (uint8_t *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04 && focaltech_moc_uses_transport (self))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Finger status"));
    }
  else if (fp_cmd->code != 0x04)
    {
      fpi_ssm_jump_to_state (self->task_ssm, MOC_ENROLL_WAIT_FINGER_DELAY);
    }
  else
    {

      if (*finger_status == 0x01)
        fpi_ssm_jump_to_state (self->task_ssm, MOC_ENROLL_ENROLL_CAPTURE);
      else
        fpi_ssm_jump_to_state (self->task_ssm, MOC_ENROLL_WAIT_FINGER_DELAY);
    }
}

static void
focaltech_moc_enroll_wait_finger_delay (FpDevice *device,
                                        void     *user_data
                                       )
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  fpi_ssm_jump_to_state (self->task_ssm, MOC_ENROLL_WAIT_FINGER);
}

static void
focaltech_moc_start_enroll_cb (FpiDeviceFocaltechMoc *self,
                               uint8_t               *buffer_in,
                               gsize                  length_in,
                               GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct UserId *user_id = NULL;
  FpPrint *print = NULL;
  struct EnrolledInfoItem *item = NULL;
  int index;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in,
                                  sizeof (struct UserId), "start enroll"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  user_id = (struct UserId *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04 && focaltech_moc_uses_transport (self))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Start enroll"));
      return;
    }

  if (fp_cmd->code != 0x04)
    {
      if (fp_cmd->code == 0x05)
        {
          fpi_ssm_mark_failed (self->task_ssm,
                               fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_FULL,
                                                         "device data full!!"));
        }
      else
        {
          fpi_ssm_mark_failed (self->task_ssm,
                               fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                         "Can't get response!!"));
        }
      return;
    }

  if (focaltech_moc_get_enrolled_info_item (self, user_id->uid, &item, &index) == 0)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "uid error!!"));
    }
  else
    {
      FpActionData *data = fpi_ssm_get_data (self->task_ssm);
      g_autofree gchar *userid_safe = NULL;
      gsize userid_len;
      uint8_t found = 0;
      int i;
      struct EnrolledInfoItem *free_item = NULL;

      for (i = 0; i < FOCALTECH_MOC_MAX_FINGERS; i++)
        {
          item = &data->enrolled_info->items[i];

          if (data->enrolled_info->actived[i] == 0)
            {
              found = 1;
              free_item = item;
              break;
            }
        }

      if (found == 0)
        {
          fpi_ssm_mark_failed (self->task_ssm,
                               fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                         "no uid slot!!"));
        }
      else
        {
          guint64 quirk = fpi_device_get_driver_data (FP_DEVICE (self));

          fpi_device_get_enroll_data (FP_DEVICE (self), &print);
          fprint_set_uid (print, user_id->uid, sizeof (user_id->uid));

          if (quirk == FOCALTECH_QUIRK_SINGLE_SLOT)
            {
              fp_info ("Applying SINGLE_SLOT quirk: Forcing static User ID");
              userid_safe = g_strdup (FOCALTECH_MOC_STATIC_USER_ID);
            }
          else
            {
              userid_safe = fpi_print_generate_user_id (print);
            }

          userid_len = strlen (userid_safe);
          userid_len = MIN (FOCALTECH_MOC_USER_ID_LENGTH, userid_len);
          fp_info ("focaltechmoc user id: %s", userid_safe);
          memcpy (free_item->uid, user_id->uid, FOCALTECH_MOC_UID_PREFIX_LENGTH);
          memcpy (free_item->user_id, userid_safe, userid_len);
          fpi_ssm_next_state (self->task_ssm);
        }
    }
}

static void
focaltech_moc_enroll_capture_cb (FpiDeviceFocaltechMoc *self,
                                 uint8_t               *buffer_in,
                                 gsize                  length_in,
                                 GError                *error)
{
  FpCmd *fp_cmd = NULL;
  struct CaptureResult *capture_result = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in,
                                  sizeof (struct CaptureResult), "capture"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  capture_result = (struct CaptureResult *) (fp_cmd + 1);

  if (fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Capture"));
    }
  else
    {
      if (capture_result->error == ERROR_NONE)
        {
          self->num_frames += 1;
          enroll_status_report (self, ENROLL_RSP_ENROLL_REPORT, self->num_frames, NULL);
          fp_info ("focaltechmoc remain: %d", capture_result->remain);
        }
      else
        {
          enroll_status_report (self, ENROLL_RSP_RETRY, self->num_frames, NULL);
        }

      if (self->num_frames == fp_device_get_nr_enroll_stages (FP_DEVICE (self)))
        fpi_ssm_next_state (self->task_ssm);
      else
        fpi_ssm_jump_to_state (self->task_ssm, MOC_ENROLL_WAIT_FINGER);
    }
}

static void
focaltech_moc_set_enrolled_info_cb (FpiDeviceFocaltechMoc *self,
                                    uint8_t               *buffer_in,
                                    gsize                  length_in,
                                    GError                *error)
{
  FpCmd *fp_cmd = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t),
                                           "set enrolled info"))
    return;

  fp_cmd = (FpCmd *) buffer_in;

  if (!focaltech_moc_status_is_success (self, fp_cmd->code))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Set enrolled info"));
      return;
    }

  fpi_ssm_next_state (self->task_ssm);
}

static void
focaltech_moc_commit_cb (FpiDeviceFocaltechMoc *self,
                         uint8_t               *buffer_in,
                         gsize                  length_in,
                         GError                *error)
{
  FpCmd *fp_cmd = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t),
                                           "commit"))
    return;

  fp_cmd = (FpCmd *) buffer_in;

  if (!focaltech_moc_status_is_success (self, fp_cmd->code))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Commit enroll"));
    }
  else
    {
      fp_info ("focaltech_moc_commit_cb success");
      enroll_status_report (self, ENROLL_RSP_ENROLL_OK, self->num_frames, NULL);
      fpi_ssm_next_state (self->task_ssm);
    }
}

static void
focaltech_enroll_run_state (FpiSsm *ssm, FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  guint8 *cmd_buf = NULL;
  uint16_t cmd_len = 0;
  uint16_t resp_len = 0;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case MOC_ENROLL_CANCEL_ENROLL:
      focaltech_moc_cancel_enroll (self);
      break;

    case MOC_ENROLL_GET_ENROLLED_INFO:
      {
        uint8_t data = 0x00;
        cmd_len = sizeof (uint8_t);
        resp_len = sizeof (struct EnrolledInfoItem) * FOCALTECH_MOC_MAX_FINGERS;
        cmd_buf = focaltech_moc_compose_cmd (0xaf, &data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_get_enrolled_info_cb);
        break;
      }

    case MOC_ENROLL_GET_ENROLLED_LIST:
      {
        cmd_len = 0;
        resp_len = sizeof (struct UidList);
        cmd_buf = focaltech_moc_compose_cmd (0xab, NULL, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_get_enrolled_list_cb);
        break;
      }

    case MOC_ENROLL_RELEASE_FINGER:
      {
        uint8_t d1 = 0x78;
        cmd_len = sizeof (d1);
        resp_len = 0;
        cmd_buf = focaltech_moc_compose_cmd (0x82, &d1, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_release_finger);
        break;
      }

    case MOC_ENROLL_START_ENROLL:
      cmd_len = 0;
      resp_len = sizeof (struct UserId);
      cmd_buf = focaltech_moc_compose_cmd (0xa9, NULL, cmd_len);
      focaltech_moc_get_cmd (device, cmd_buf,
                             sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                             sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                             1,
                             focaltech_moc_start_enroll_cb);
      break;


    case MOC_ENROLL_WAIT_FINGER:
      {
        uint8_t data = 0x02;
        cmd_len = sizeof (uint8_t);
        resp_len = sizeof (uint8_t);
        cmd_buf = focaltech_moc_compose_cmd (0x80, &data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_enroll_wait_finger_cb);
        break;
      }

    case MOC_ENROLL_WAIT_FINGER_DELAY:
      fpi_device_add_timeout (device, 50,
                              focaltech_moc_enroll_wait_finger_delay,
                              NULL, NULL);
      break;

    case MOC_ENROLL_ENROLL_CAPTURE:
      cmd_len = 0;
      resp_len = sizeof (struct CaptureResult);
      cmd_buf = focaltech_moc_compose_cmd (0xa6, NULL, cmd_len);
      focaltech_moc_get_cmd (device, cmd_buf,
                             sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                             sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                             1,
                             focaltech_moc_enroll_capture_cb);
      break;

    case MOC_ENROLL_SET_ENROLLED_INFO:
      {
        g_autofree struct EnrolledInfoSetData *set_data = NULL;
        FpActionData *data = fpi_ssm_get_data (self->task_ssm);

        cmd_len = sizeof (struct EnrolledInfoSetData);
        resp_len = 0;
        set_data = (struct EnrolledInfoSetData *) g_malloc0 (cmd_len);
        set_data->data = 0x01;
        memcpy (&set_data->items[0], &data->enrolled_info->items[0],
                FOCALTECH_MOC_MAX_FINGERS * sizeof (struct EnrolledInfoItem));
        cmd_buf = focaltech_moc_compose_cmd (0xaf, (const uint8_t *) set_data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_set_enrolled_info_cb);
        break;
      }

    case MOC_ENROLL_COMMIT_RESULT:
      {
        FpPrint *print = NULL;
        g_autoptr(GVariant) data = NULL;
        g_autoptr(GVariant) user_id_var = NULL;
        const guint8 *user_id;
        gsize user_id_len = 0;

        fpi_device_get_enroll_data (FP_DEVICE (self), &print);
        g_object_get (print, "fpi-data", &data, NULL);

        if (!g_variant_check_format_string (data, "(@ay)", FALSE))
          {
            fpi_ssm_mark_failed (ssm, fpi_device_error_new (FP_DEVICE_ERROR_DATA_INVALID));
            return;
          }

        g_variant_get (data,
                       "(@ay)",
                       &user_id_var);
        user_id = g_variant_get_fixed_array (user_id_var, &user_id_len, 1);

        cmd_len = user_id_len;
        resp_len = 0;
        cmd_buf = focaltech_moc_compose_cmd (0xa3, user_id, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_commit_cb);
        break;
      }
    }
}

static void
focaltech_moc_enroll (FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  FpActionData *data = g_new0 (FpActionData, 1);

  data->enrolled_info = g_new0 (struct EnrolledInfo, 1);
  data->list_result = g_ptr_array_new_with_free_func (g_object_unref);

  self->task_ssm = fpi_ssm_new (FP_DEVICE (self),
                                focaltech_enroll_run_state,
                                MOC_ENROLL_NUM_STATES);
  fpi_ssm_set_data (self->task_ssm, data, (GDestroyNotify) fp_action_ssm_done_data_free);
  focaltech_moc_task_start (self);
}

static void
focaltech_moc_delete_cb (FpiDeviceFocaltechMoc *self,
                         uint8_t               *buffer_in,
                         gsize                  length_in,
                         GError                *error)
{
  FpCmd *fp_cmd = NULL;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t),
                                           "delete"))
    return;

  fp_cmd = (FpCmd *) buffer_in;

  if (!focaltech_moc_status_is_success (self, fp_cmd->code))
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_response_error (self, fp_cmd->code, "Delete"));
    }
  else
    {
      FpActionData *data = fpi_ssm_get_data (self->task_ssm);
      int ssm_state;

      if (self->delete_slot != -1)
        {
          fp_dbg ("delete slot %d", self->delete_slot);
          data->enrolled_info->actived[self->delete_slot] = 0;
          memset (&data->enrolled_info->items[self->delete_slot], 0, sizeof (struct EnrolledInfoItem));
          memset (&data->enrolled_info->user_id[self->delete_slot], 0, sizeof (struct UserId));
          memset (&data->enrolled_info->user_des[self->delete_slot], 0, sizeof (struct UserDes));
        }

      ssm_state = fpi_ssm_get_cur_state (self->task_ssm);
      fpi_ssm_jump_to_state (self->task_ssm, ssm_state);
    }
}

enum delete_states {
  MOC_DELETE_GET_ENROLLED_INFO,
  MOC_DELETE_GET_ENROLLED_LIST,
  MOC_DELETE_SET_ENROLLED_INFO,
  MOC_DELETE_BY_UID,
  MOC_DELETE_BY_USER_INFO,
  MOC_DELETE_COMMIT_INFO,
  MOC_DELETE_NUM_STATES,
};

static void
focaltech_moc_delete_exact_cb (FpiDeviceFocaltechMoc *self,
                               uint8_t               *buffer_in,
                               gsize                  length_in,
                               GError                *error)
{
  g_autoptr(GVariant) print_data = NULL;
  g_autoptr(GVariant) user_id_var = NULL;
  FpActionData *data = fpi_ssm_get_data (self->task_ssm);
  FpCmd *fp_cmd;
  FpPrint *print = NULL;
  const guint8 *user_id;
  gsize user_id_len = 0;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, 0, "delete"))
    return;

  fp_cmd = (FpCmd *) buffer_in;

  if (fp_cmd->code == FOCALTECH_MOC_STATUS_TEMPLATE_NOT_FOUND)
    {
      data->not_found = TRUE;
      fpi_ssm_jump_to_state (self->task_ssm, MOC_DELETE_COMMIT_INFO);
      return;
    }

  if (fp_cmd->code != FOCALTECH_MOC_STATUS_OK)
    {
      fpi_ssm_mark_failed (self->task_ssm, focaltech_moc_status_error (fp_cmd->code, "Delete"));
      return;
    }

  fpi_device_get_delete_data (FP_DEVICE (self), &print);
  g_object_get (print, "fpi-data", &print_data, NULL);
  g_variant_get (print_data, "(@ay)", &user_id_var);
  user_id = g_variant_get_fixed_array (user_id_var, &user_id_len, 1);

  for (int i = 0; i < FOCALTECH_MOC_MAX_FINGERS; i++)
    {
      struct EnrolledInfoItem *item = &data->enrolled_info->items[i];

      if (memcmp (item->uid, user_id, FOCALTECH_MOC_UID_PREFIX_LENGTH) == 0)
        memset (item, 0, sizeof (*item));
    }

  fpi_ssm_jump_to_state (self->task_ssm, MOC_DELETE_COMMIT_INFO);
}

static void
focaltech_moc_delete_commit_info_cb (FpiDeviceFocaltechMoc *self,
                                     uint8_t               *buffer_in,
                                     gsize                  length_in,
                                     GError                *error)
{
  FpActionData *data = fpi_ssm_get_data (self->task_ssm);
  FpCmd *fp_cmd;

  if (error)
    {
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (!focaltech_moc_check_reply (self, buffer_in, length_in, 0, "delete user info"))
    return;

  fp_cmd = (FpCmd *) buffer_in;
  if (fp_cmd->code != FOCALTECH_MOC_STATUS_OK)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Delete user info"));
      return;
    }

  fpi_device_delete_complete (FP_DEVICE (self),
                              data->not_found ?
                              fpi_device_error_new (FP_DEVICE_ERROR_DATA_NOT_FOUND) : NULL);
  fpi_ssm_next_state (self->task_ssm);
}

static void
focaltech_moc_delete_exact (FpiDeviceFocaltechMoc *self)
{
  g_autoptr(GVariant) data = NULL;
  g_autoptr(GVariant) user_id_var = NULL;
  FpPrint *print = NULL;
  const guint8 *user_id;
  gsize user_id_len = 0;
  guint8 *cmd_buf;

  fpi_device_get_delete_data (FP_DEVICE (self), &print);
  g_object_get (print, "fpi-data", &data, NULL);

  if (data == NULL || !g_variant_check_format_string (data, "(@ay)", FALSE))
    {
      fpi_ssm_mark_failed (self->task_ssm, fpi_device_error_new (FP_DEVICE_ERROR_DATA_INVALID));
      return;
    }

  g_variant_get (data, "(@ay)", &user_id_var);
  user_id = g_variant_get_fixed_array (user_id_var, &user_id_len, 1);
  if (user_id_len != sizeof (struct UserId))
    {
      fpi_ssm_mark_failed (self->task_ssm, fpi_device_error_new (FP_DEVICE_ERROR_DATA_INVALID));
      return;
    }

  cmd_buf = focaltech_moc_compose_cmd (0xa8, user_id, user_id_len);
  focaltech_moc_get_cmd (FP_DEVICE (self), cmd_buf,
                         sizeof (FpCmd) + user_id_len + sizeof (uint8_t),
                         sizeof (FpCmd) + sizeof (uint8_t), FALSE,
                         focaltech_moc_delete_exact_cb);
}

static void
focaltech_delete_run_state (FpiSsm *ssm, FpDevice *device)
{
  guint8 *cmd_buf = NULL;
  uint16_t cmd_len = 0;
  uint16_t resp_len = 0;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case MOC_DELETE_GET_ENROLLED_INFO:
      {
        uint8_t data = 0x00;
        cmd_len = sizeof (uint8_t);
        resp_len = sizeof (struct EnrolledInfoItem) * FOCALTECH_MOC_MAX_FINGERS;
        cmd_buf = focaltech_moc_compose_cmd (0xaf, &data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_get_enrolled_info_cb);
        break;
      }

    case MOC_DELETE_GET_ENROLLED_LIST:
      {
        cmd_len = 0;
        resp_len = sizeof (struct UidList) + sizeof (struct UserId) * FOCALTECH_MOC_MAX_FINGERS;
        cmd_buf = focaltech_moc_compose_cmd (0xab, NULL, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_get_enrolled_list_cb);
        break;
      }

    case MOC_DELETE_SET_ENROLLED_INFO:
    case MOC_DELETE_COMMIT_INFO:
      {
        FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
        g_autofree struct EnrolledInfoSetData *set_data = NULL;
        FpActionData *data = fpi_ssm_get_data (self->task_ssm);
        gboolean commit = fpi_ssm_get_cur_state (ssm) == MOC_DELETE_COMMIT_INFO;

        if (focaltech_moc_uses_transport (self) && !commit)
          {
            fpi_ssm_next_state (ssm);
            break;
          }

        cmd_len = sizeof (struct EnrolledInfoSetData);
        resp_len = 0;
        set_data = (struct EnrolledInfoSetData *) g_malloc0 (cmd_len);
        set_data->data = 0x01;
        memcpy (&set_data->items[0], &data->enrolled_info->items[0], FOCALTECH_MOC_MAX_FINGERS * sizeof (struct EnrolledInfoItem));
        cmd_buf = focaltech_moc_compose_cmd (0xaf, (const uint8_t *) set_data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               commit ? focaltech_moc_delete_commit_info_cb :
                               focaltech_moc_set_enrolled_info_cb);
        break;
      }

    case MOC_DELETE_BY_UID:
      /* Linux installations share one platform realm. */
      if (focaltech_moc_uses_transport (FPI_DEVICE_FOCALTECH_MOC (device)))
        {
          focaltech_moc_delete_exact (FPI_DEVICE_FOCALTECH_MOC (device));
          break;
        }

      {
        FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
        FpPrint *print = NULL;
        g_autoptr(GVariant) data = NULL;
        g_autoptr(GVariant) user_id_var = NULL;
        const guint8 *user_id;
        gsize user_id_len = 0;
        struct EnrolledInfoItem *item = NULL;
        int index;

        self->delete_slot = -1;
        fpi_device_get_delete_data (device, &print);
        g_object_get (print, "fpi-data", &data, NULL);

        if (!g_variant_check_format_string (data, "(@ay)", FALSE))
          {
            fpi_device_delete_complete (device,
                                        fpi_device_error_new (FP_DEVICE_ERROR_DATA_INVALID));
            return;
          }

        g_variant_get (data, "(@ay)", &user_id_var);
        user_id = g_variant_get_fixed_array (user_id_var, &user_id_len, 1);

        if (focaltech_moc_get_enrolled_info_item (self, (uint8_t *) user_id, &item, &index) == 0)
          self->delete_slot = index;

        if (self->delete_slot != -1)
          {
            cmd_len = sizeof (struct UserId);
            resp_len = 0;
            cmd_buf = focaltech_moc_compose_cmd (0xa8, user_id, cmd_len);
            focaltech_moc_get_cmd (device, cmd_buf,
                                   sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                                   sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                                   1,
                                   focaltech_moc_delete_cb);
          }
        else
          {
            fpi_ssm_next_state (self->task_ssm);
          }

        break;
      }

    case MOC_DELETE_BY_USER_INFO:
      {
        FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
        FpActionData *data = fpi_ssm_get_data (self->task_ssm);
        FpPrint *print = NULL;
        const guint8 *user_id;
        const gchar *username;
        uint8_t finger;
        int i;

        self->delete_slot = -1;
        fpi_device_get_delete_data (device, &print);
        username = fp_print_get_username (print);
        finger = fp_print_get_finger (print);

        for (i = 0; i < FOCALTECH_MOC_MAX_FINGERS; i++)
          {
            struct UserDes *user_des = &data->enrolled_info->user_des[i];

            if (username == NULL)
              continue;

            if (strncmp (user_des->username, username, FOCALTECH_MOC_USER_ID_LENGTH) != 0)
              continue;

            if (finger != user_des->finger)
              continue;

            self->delete_slot = i;
          }

        if (self->delete_slot != -1)
          {
            user_id = (const guint8 *) &data->enrolled_info->user_id[self->delete_slot].uid[0];
            cmd_len = sizeof (struct UserId);
            resp_len = 0;
            cmd_buf = focaltech_moc_compose_cmd (0xa8, user_id, cmd_len);
            focaltech_moc_get_cmd (device, cmd_buf,
                                   sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                                   sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                                   1,
                                   focaltech_moc_delete_cb);
          }
        else
          {
            fpi_device_delete_complete (FP_DEVICE (self), NULL);
            fpi_ssm_mark_completed (self->task_ssm);
          }

        break;
      }
    }
}

static void
focaltech_moc_delete_print (FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  FpActionData *data = NULL;

  data = g_new0 (FpActionData, 1);
  data->enrolled_info = g_new0 (struct EnrolledInfo, 1);
  data->list_result = g_ptr_array_new_with_free_func (g_object_unref);

  self->task_ssm = fpi_ssm_new (device,
                                focaltech_delete_run_state,
                                MOC_DELETE_NUM_STATES);
  fpi_ssm_set_data (self->task_ssm, data, (GDestroyNotify) fp_action_ssm_done_data_free);
  focaltech_moc_task_start (self);
}

enum moc_clear_storage_states {
  MOC_CLEAR_STORAGE_SEND,
  MOC_CLEAR_STORAGE_NEW_SESSION,
  MOC_CLEAR_STORAGE_CLEAR_IMAGE,
  MOC_CLEAR_STORAGE_RETRY,
  MOC_CLEAR_STORAGE_NUM_STATES,
};

static void
focaltech_moc_clear_storage_cb (FpiDeviceFocaltechMoc *self,
                                uint8_t               *buffer_in,
                                gsize                  length_in,
                                GError                *error)
{
  FpCmd *fp_cmd = NULL;

  if (error)
    {
      fp_warn ("Mass erase command completed with warning: %s", error->message);
      fpi_ssm_mark_failed (self->task_ssm, error);
      return;
    }

  if (length_in == 0)
    {
      fpi_device_clear_storage_complete (FP_DEVICE (self), NULL);
      fpi_ssm_mark_completed (self->task_ssm);
      return;
    }

  if (!focaltech_moc_require_response_len (self, length_in,
                                           sizeof (FpCmd) + sizeof (uint8_t),
                                           "clear storage"))
    return;

  fp_cmd = (FpCmd *) buffer_in;

  /* A new session disarms identify. An image clear releases a pending capture. */
  if (focaltech_moc_uses_transport (self) &&
      fp_cmd->code == FOCALTECH_MOC_STATUS_INVALID_STATE &&
      fpi_ssm_get_cur_state (self->task_ssm) == MOC_CLEAR_STORAGE_SEND)
    {
      fp_dbg ("Clear storage refused while the sensor is busy, renewing the session");
      fpi_ssm_next_state (self->task_ssm);
      return;
    }

  if (focaltech_moc_uses_transport (self) && fp_cmd->code != 0x04)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           focaltech_moc_status_error (fp_cmd->code, "Clear storage"));
      return;
    }

  if (fp_cmd->code != 0x04 && fp_cmd->code != 0x09)
    {
      fpi_ssm_mark_failed (self->task_ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Clear storage failed: unexpected response code 0x%02x",
                                                     fp_cmd->code));
      return;
    }

  fpi_device_clear_storage_complete (FP_DEVICE (self), NULL);
  fpi_ssm_mark_completed (self->task_ssm);
}

static void
focaltech_clear_storage_run_state (FpiSsm *ssm, FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  guint64 quirk = fpi_device_get_driver_data (device);
  guint8 *cmd_buf = NULL;
  uint16_t cmd_len = 0;
  uint16_t resp_len = 0;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case MOC_CLEAR_STORAGE_NEW_SESSION:
      if (fpi_device_action_is_cancelled (device))
        {
          fpi_ssm_mark_failed (ssm, focaltech_moc_cancelled_error ());
          break;
        }

      focaltech_moc_transport_reset (self->transport);
      self->session_retries = 0;
      focaltech_moc_session_start (self);
      break;

    case MOC_CLEAR_STORAGE_CLEAR_IMAGE:
      {
        uint8_t d1 = 0x78;

        if (fpi_device_action_is_cancelled (device))
          {
            fpi_ssm_mark_failed (ssm, focaltech_moc_cancelled_error ());
            break;
          }

        cmd_len = sizeof (d1);
        cmd_buf = focaltech_moc_compose_cmd (0x82, &d1, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + sizeof (uint8_t),
                               FALSE,
                               focaltech_moc_release_finger);
        break;
      }

    case MOC_CLEAR_STORAGE_SEND:
    case MOC_CLEAR_STORAGE_RETRY:
      if (fpi_ssm_get_cur_state (ssm) == MOC_CLEAR_STORAGE_RETRY &&
          fpi_device_action_is_cancelled (device))
        {
          fpi_ssm_mark_failed (ssm, focaltech_moc_cancelled_error ());
          break;
        }

      resp_len = quirk == FOCALTECH_QUIRK_SINGLE_SLOT ? 0 : sizeof (uint8_t);
      cmd_buf = focaltech_moc_compose_cmd (0xac, NULL, cmd_len);

      focaltech_moc_get_cmd (device, cmd_buf,
                             sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                             sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                             FALSE,
                             focaltech_moc_clear_storage_cb);
      break;
    }
}

static void
focaltech_moc_clear_storage (FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);

  self->task_ssm = fpi_ssm_new (device,
                                focaltech_clear_storage_run_state,
                                MOC_CLEAR_STORAGE_NUM_STATES);
  focaltech_moc_task_start (self);
}

enum moc_list_states {
  MOC_LIST_GET_ENROLLED_INFO,
  MOC_LIST_GET_ENROLLED_LIST,
  MOC_LIST_REPORT,
  MOC_LIST_NUM_STATES,
};

static void
focaltech_list_run_state (FpiSsm *ssm, FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  guint8 *cmd_buf = NULL;
  uint16_t cmd_len = 0;
  uint16_t resp_len = 0;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case MOC_LIST_GET_ENROLLED_INFO:
      {
        uint8_t data = 0x00;
        cmd_len = sizeof (uint8_t);
        resp_len = sizeof (struct EnrolledInfoItem) * FOCALTECH_MOC_MAX_FINGERS;
        cmd_buf = focaltech_moc_compose_cmd (0xaf, &data, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_get_enrolled_info_cb);
        break;
      }

    case MOC_LIST_GET_ENROLLED_LIST:
      {
        cmd_len = 0;
        resp_len = sizeof (struct UidList) + sizeof (struct UserId) * FOCALTECH_MOC_MAX_FINGERS;
        cmd_buf = focaltech_moc_compose_cmd (0xab, NULL, cmd_len);
        focaltech_moc_get_cmd (device, cmd_buf,
                               sizeof (FpCmd) + cmd_len + sizeof (uint8_t),
                               sizeof (FpCmd) + resp_len + sizeof (uint8_t),
                               1,
                               focaltech_moc_get_enrolled_list_cb);
        break;
      }

    case MOC_LIST_REPORT:
      {
        FpActionData *data = fpi_ssm_get_data (self->task_ssm);
        fpi_device_list_complete (FP_DEVICE (self), g_steal_pointer (&data->list_result), NULL);
        fpi_ssm_next_state (self->task_ssm);
        break;
      }
    }
}

static void
focaltech_moc_list (FpDevice *device)
{
  FpiDeviceFocaltechMoc *self = FPI_DEVICE_FOCALTECH_MOC (device);
  FpActionData *data = g_new0 (FpActionData, 1);

  data->enrolled_info = g_new0 (struct EnrolledInfo, 1);
  data->list_result = g_ptr_array_new_with_free_func (g_object_unref);
  self->task_ssm = fpi_ssm_new (device,
                                focaltech_list_run_state,
                                MOC_LIST_NUM_STATES);
  fpi_ssm_set_data (self->task_ssm, data, (GDestroyNotify) fp_action_ssm_done_data_free);
  focaltech_moc_task_start (self);
}

static void
fpi_device_focaltech_moc_init (FpiDeviceFocaltechMoc *self)
{
  G_DEBUG_HERE ();
}

static void
fpi_device_focaltech_moc_finalize (GObject *object)
{
  focaltech_moc_session_clear (FPI_DEVICE_FOCALTECH_MOC (object));

  G_OBJECT_CLASS (fpi_device_focaltech_moc_parent_class)->finalize (object);
}

static void
focaltech_moc_probe (FpDevice *device)
{
  guint64 quirk = fpi_device_get_driver_data (device);

  if (quirk == FOCALTECH_QUIRK_SINGLE_SLOT)
    fpi_device_update_features (device, FP_DEVICE_FEATURE_STORAGE_DELETE, 0);

  fpi_device_probe_complete (device, NULL, NULL, NULL);
}

static void
fpi_device_focaltech_moc_class_init (FpiDeviceFocaltechMocClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  GObjectClass *object_class = G_OBJECT_CLASS (klass);

  object_class->finalize = fpi_device_focaltech_moc_finalize;

  dev_class->id = FP_COMPONENT;
  dev_class->full_name = FOCALTECH_MOC_DRIVER_FULLNAME;

  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->id_table = id_table;
  dev_class->nr_enroll_stages = FOCALTECH_MOC_MAX_FINGERS;
  dev_class->temp_hot_seconds = -1;

  dev_class->probe = focaltech_moc_probe;
  dev_class->open = focaltech_moc_open;
  dev_class->close = focaltech_moc_close;
  dev_class->enroll = focaltech_moc_enroll;
  dev_class->identify = focaltech_moc_identify;
  dev_class->delete = focaltech_moc_delete_print;
  dev_class->clear_storage = focaltech_moc_clear_storage;
  dev_class->list = focaltech_moc_list;

  fpi_device_class_auto_initialize_features (dev_class);
}
