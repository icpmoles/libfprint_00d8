/*
 * Goodix GF3208 ("Milan F", USB 27c6:5301) driver for libfprint
 * Copyright (C) 2026 Chavdar Kolev <cho.kolev@gmail.com>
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

/*
 * The sensor sits behind an HTK32 MCU that enumerates as a CDC-ACM device
 * (bulk OUT 0x03, bulk IN 0x81). Every message is
 *
 *   cmd (1) | length (2, LE, payload + 1) | payload | checksum (1)
 *
 * with checksum = 0xaa - sum (all preceding bytes), or 0x88 when the
 * checksum is not used. Messages are cut into 64 byte USB packets; every
 * packet after the first starts with (cmd | 1) instead of a header.
 * Each command is acknowledged with an 0xb0 message carrying the command
 * byte, followed by the reply (if any) as a message with the same command.
 *
 * Images (command 0x20) are 108x88 pixels, 12 bits per pixel, packed as
 * 4 pixels per 6 bytes, preceded by a 5 byte header and followed by a
 * 4 byte CRC. The packed data and CRC are XORed with a 16 bit keystream
 * from a 32 bit LFSR seeded with 0x12345678.
 *
 * Image replies end in 0x88 instead of a checksum. The trailing CRC uses
 * an algorithm that is not known, so it is not checked.
 *
 * The sensor delivers a raw capacitance image without any calibration, so
 * the latest frame of the empty sensor is kept as background and subtracted
 * from every frame. The ridge contrast of the difference tells whether a
 * finger is on the sensor.
 */

#define FP_COMPONENT "goodixmilan"

#include <math.h>

#include "drivers_api.h"
#include "goodixmilan_config.h"

#define GM_EP_OUT (0x03 | FPI_USB_ENDPOINT_OUT)
#define GM_EP_IN (0x01 | FPI_USB_ENDPOINT_IN)
#define GM_PKT_SIZE 64
#define GM_TIMEOUT 2000
#define GM_DRAIN_TIMEOUT 100
/* A whole stale image is about 450 packets, counting the zero length ones */
#define GM_MAX_DRAIN 512
#define GM_MAX_SKIP 8
/* Every full packet is followed by one zero length packet */
#define GM_MAX_EMPTY 4
#define GM_NO_CHECKSUM 0x88

#define GM_CMD_NOP 0x00
#define GM_CMD_IMAGE 0x20
#define GM_CMD_REG_READ 0x82
#define GM_CMD_CONFIG 0x90
#define GM_CMD_RESET 0xa2
#define GM_CMD_OTP 0xa6
#define GM_CMD_FW_VERSION 0xa8
#define GM_CMD_ACK 0xb0

#define GM_CHIP_ID 0x2202

#define GM_IMG_WIDTH 108
#define GM_IMG_HEIGHT 88
#define GM_IMG_PIXELS (GM_IMG_WIDTH * GM_IMG_HEIGHT)
#define GM_IMG_BYTES (GM_IMG_PIXELS * sizeof (guint16))
#define GM_IMG_PACKED (GM_IMG_PIXELS * 3 / 2)
#define GM_IMG_HEADER 5
#define GM_IMG_CRC 4
/* Header, packed pixels and CRC, plus the 0x88 that ends an image reply */
#define GM_IMG_REPLY_LEN (GM_IMG_HEADER + GM_IMG_PACKED + GM_IMG_CRC + 1)
#define GM_SCRAMBLE_KEY 0x12345678

/*
 * Finger detection on the ridge contrast of (frame - background): the mean
 * absolute difference of horizontally neighbouring pixels, in raw 12 bit
 * units. The empty sensor reads 0-7, also against an old background, and a
 * finger 22-77.
 */
#define GM_FINGER_ON_CONTRAST 14
#define GM_FINGER_OFF_CONTRAST 9
/* A light touch (contrast below ~25) shows too few ridges to match on, so
 * the image is taken only once the finger is pressed down this firmly. */
#define GM_CAPTURE_CONTRAST 25
/*
 * A finger pulls the frame mean down by 180-490, while the empty sensor
 * drifts by less than 30. A frame this much brighter than the background
 * means that the background was taken with a finger on the sensor.
 */
#define GM_STALE_BACKGROUND_RISE 100
/* Consecutive firm frames before one is used, so the contact settles */
#define GM_SETTLE_FRAMES 3
#define GM_POLL_DELAY 20
/*
 * A frame that differs from the one before by less than this (same measure
 * as above) means that nothing moves on the sensor; the empty sensor and a
 * finger held still both read about 4. When the finger seems to stay on,
 * nothing moves for about 4 s (a frame takes ~55 ms) and the frame is not
 * darker than the background as a finger would make it, what is seen is
 * the empty sensor against a background taken with a light touch, and the
 * frame becomes the background.
 */
#define GM_STILL_CONTRAST 9
#define GM_STILL_FRAMES 75

#define GM_ENROLL_STAGES 10
/*
 * Offline, on 30 recorded touches of two fingers with 10 images enrolled
 * per finger, impostors scored at most 2 and 9 of 10 genuine touches 169
 * or more. The highest impostor score seen in live tests was 17.
 */
#define GM_SIGFM_THRESHOLD 50

struct _FpiDeviceGoodixMilan
{
  FpImageDevice parent;

  /* Command in flight */
  guint8   cmd;
  guint8  *payload;
  gsize    payload_len;
  gboolean use_checksum;
  gboolean want_ack;
  gboolean want_reply;
  guint8  *reply;
  gsize    reply_len;              /* payload + checksum, as announced */
  gsize    reply_have;
  gboolean reply_valid;
  guint    skipped;
  guint    empty;
  guint    drained;

  /* Capture loop */
  FpiImageDeviceState state;
  gboolean            loop_running;
  gboolean            deactivating;
  gboolean            have_background;
  gdouble             background_mean;
  gboolean            finger_on;
  guint               finger_frames;
  gboolean            have_previous;
  guint               still_frames;
  /* GM_IMG_PIXELS each; too big for the instance struct together */
  guint16            *background;
  guint16            *previous;
  guint16            *frame;
};

G_DECLARE_FINAL_TYPE (FpiDeviceGoodixMilan, fpi_device_goodixmilan, FPI,
                      DEVICE_GOODIXMILAN, FpImageDevice);
G_DEFINE_TYPE (FpiDeviceGoodixMilan, fpi_device_goodixmilan, FP_TYPE_IMAGE_DEVICE);

/*
 * Image decoding
 */

static guint16
gm_keystream (guint32 *state)
{
  guint32 s = *state;
  guint32 r9 = (s >> 1) ^ s;
  guint32 out;

  /* Bit permutation of the state into a 16 bit word */
  out = (s >> 15 & 0x2000) | (s & 0x1000000);
  out >>= 1;
  out |= s & 0x20000;
  out >>= 2;
  out |= s & 0x1000;
  out >>= 3;
  out |= ((s >> 7) ^ s) & 0x80000;
  out >>= 1;
  out |= ((s >> 15) ^ s) & 0x4000;
  out >>= 2;
  out |= s & 0x2000;
  out >>= 1;
  out |= ((s >> 14) ^ s) & 0x200;
  out >>= 1;
  out |= r9 & 0x40;
  out |= s & 0x20;
  out >>= 1;
  out |= ((s >> 16) ^ (s << 3)) & 0x4000;
  out |= ((s >> 9) ^ (s << 8)) & 0x800;
  out |= ((s >> 20) ^ (s << 1)) & 0x4;
  out |= ((s << 6) ^ (s >> 7)) & 0x100;
  out |= (s & 0x100) << 7;
  out |= s & 0x1;

  /* LFSR step: feedback from bits 31, 30, 10 and 0 */
  *state = (((r9 >> 30) ^ (s >> 10) ^ s) & 1) << 31 | s >> 1;

  return (out >> 8 & 0xff) | (out & 0xff) << 8;
}

static void
gm_descramble (guint8 *data, gsize len)
{
  guint32 state = GM_SCRAMBLE_KEY;

  for (gsize i = 0; i + 1 < len; i += 2)
    {
      guint16 k = gm_keystream (&state);

      data[i] ^= k & 0xff;
      data[i + 1] ^= k >> 8;
    }
}

static void
gm_unpack (const guint8 *raw, guint16 *px)
{
  for (gsize i = 0, p = 0; p < GM_IMG_PIXELS; i += 6, p += 4)
    {
      px[p] = (raw[i] & 0x0f) << 8 | raw[i + 1];
      px[p + 1] = raw[i + 3] << 4 | raw[i] >> 4;
      px[p + 2] = (raw[i + 5] & 0x0f) << 8 | raw[i + 2];
      px[p + 3] = raw[i + 4] << 4 | raw[i + 5] >> 4;
    }
}

static gboolean
gm_decode_frame (FpiDeviceGoodixMilan *self, GError **error)
{
  guint8 *data;

  if (self->reply_len != GM_IMG_REPLY_LEN)
    {
      g_set_error (error, FP_DEVICE_ERROR, FP_DEVICE_ERROR_PROTO,
                   "Image too short: %" G_GSIZE_FORMAT " bytes", self->reply_len);
      return FALSE;
    }

  data = self->reply + GM_IMG_HEADER;
  gm_descramble (data, GM_IMG_PACKED + GM_IMG_CRC);
  gm_unpack (data, self->frame);

  return TRUE;
}

static gdouble
gm_frame_mean (FpiDeviceGoodixMilan *self)
{
  guint64 sum = 0;

  for (gsize i = 0; i < GM_IMG_PIXELS; i++)
    sum += self->frame[i];

  return (gdouble) sum / GM_IMG_PIXELS;
}

/* Ridge contrast of the current frame minus @ref */
static gdouble
gm_frame_contrast (FpiDeviceGoodixMilan *self, const guint16 *ref)
{
  guint64 sum = 0;

  for (gsize y = 0; y < GM_IMG_HEIGHT; y++)
    {
      for (gsize x = 0; x + 1 < GM_IMG_WIDTH; x++)
        {
          gsize i = y * GM_IMG_WIDTH + x;
          gint d0 = (gint) self->frame[i] - (gint) ref[i];
          gint d1 = (gint) self->frame[i + 1] - (gint) ref[i + 1];

          sum += ABS (d1 - d0);
        }
    }

  return (gdouble) sum / (GM_IMG_HEIGHT * (GM_IMG_WIDTH - 1));
}

static void
gm_set_background (FpiDeviceGoodixMilan *self, gdouble mean)
{
  memcpy (self->background, self->frame, GM_IMG_BYTES);
  self->background_mean = mean;
  self->have_background = TRUE;
}

static FpImage *
gm_build_image (FpiDeviceGoodixMilan *self)
{
  g_autoptr(FpImage) img = NULL;
  g_autofree gint *diff = g_new (gint, GM_IMG_PIXELS);
  gdouble mean = 0, var = 0, lo, hi;

  for (gsize i = 0; i < GM_IMG_PIXELS; i++)
    {
      diff[i] = (gint) self->frame[i] - (gint) self->background[i];
      mean += diff[i];
    }
  mean /= GM_IMG_PIXELS;

  for (gsize i = 0; i < GM_IMG_PIXELS; i++)
    var += (diff[i] - mean) * (diff[i] - mean);
  var /= GM_IMG_PIXELS;

  /* Stretch +-2.5 sigma to the full range; ridges read lower than valleys */
  lo = mean - 2.5 * sqrt (var);
  hi = mean + 2.5 * sqrt (var);
  if (hi - lo < 1)
    hi = lo + 1;

  img = fp_image_new (GM_IMG_WIDTH, GM_IMG_HEIGHT);
  for (gsize i = 0; i < GM_IMG_PIXELS; i++)
    img->data[i] = CLAMP ((diff[i] - lo) * 255 / (hi - lo), 0, 255);

  return g_steal_pointer (&img);
}

/*
 * Command exchange (sub state machine)
 */

enum cmd_states {
  CMD_SEND,
  CMD_RECV_ACK,
  CMD_RECV_REPLY,
  CMD_RECV_REST,
  CMD_NUM_STATES,
};

/*
 * Full packets are followed by a zero length packet, which is skipped by
 * reading again in @state. Returns FALSE if the transfer was handled here.
 */
static gboolean
gm_check_empty (FpiDeviceGoodixMilan *self, FpiUsbTransfer *transfer, gint state)
{
  if (transfer->actual_length > 0)
    {
      self->empty = 0;
      return TRUE;
    }

  if (++self->empty > GM_MAX_EMPTY)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Only empty packets in reply to 0x%02x",
                                                     self->cmd));
    }
  else
    {
      fpi_ssm_jump_to_state (transfer->ssm, state);
    }

  return FALSE;
}

static void
cmd_send_cb (FpiUsbTransfer *transfer, FpDevice *dev,
             gpointer user_data, GError *error)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (!self->want_ack)
    fpi_ssm_mark_completed (transfer->ssm);
  else
    fpi_ssm_next_state (transfer->ssm);
}

static void
cmd_ack_cb (FpiUsbTransfer *transfer, FpDevice *dev,
            gpointer user_data, GError *error)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  guint8 *buf = transfer->buffer;

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (!gm_check_empty (self, transfer, CMD_RECV_ACK))
    return;

  if (transfer->actual_length < 4 || buf[0] != GM_CMD_ACK || buf[3] != self->cmd)
    {
      /* Stray packets (an ACK for a NOP, leftovers) - read the next one */
      if (self->skipped++ < GM_MAX_SKIP)
        {
          fp_dbg ("Skipping packet 0x%02x while waiting for ACK of 0x%02x", buf[0], self->cmd);
          fpi_ssm_jump_to_state (transfer->ssm, CMD_RECV_ACK);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "No ACK for 0x%02x", self->cmd));
      return;
    }

  if (!self->want_reply)
    fpi_ssm_mark_completed (transfer->ssm);
  else
    fpi_ssm_next_state (transfer->ssm);
}

static void
cmd_reply_done (FpiDeviceGoodixMilan *self, FpiSsm *ssm)
{
  guint8 sum = self->cmd + (self->reply_len & 0xff) + (self->reply_len >> 8);
  guint8 check = self->reply[self->reply_len - 1];

  for (gsize i = 0; i + 1 < self->reply_len; i++)
    sum += self->reply[i];

  /* Only image replies, which end in 0x88, go without a checksum */
  if (self->cmd == GM_CMD_IMAGE)
    self->reply_valid = check == GM_NO_CHECKSUM && self->reply_len == GM_IMG_REPLY_LEN;
  else
    self->reply_valid = check == (guint8) (0xaa - sum);

  if (self->reply_valid)
    {
      fpi_ssm_mark_completed (ssm);
      return;
    }

  /* A broken image is dropped by the capture loop, anything else is fatal */
  fp_dbg ("Bad checksum or length in reply to 0x%02x", self->cmd);
  if (self->cmd == GM_CMD_IMAGE)
    fpi_ssm_mark_completed (ssm);
  else
    fpi_ssm_mark_failed (ssm, fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                        "Bad checksum in reply to 0x%02x",
                                                        self->cmd));
}

static void
cmd_reply_cb (FpiUsbTransfer *transfer, FpDevice *dev,
              gpointer user_data, GError *error)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  guint8 *buf = transfer->buffer;
  gsize n;

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (!gm_check_empty (self, transfer, CMD_RECV_REPLY))
    return;

  if (transfer->actual_length < 4 || buf[0] != self->cmd)
    {
      if (self->skipped++ < GM_MAX_SKIP)
        {
          fp_dbg ("Skipping packet 0x%02x while waiting for reply 0x%02x", buf[0], self->cmd);
          fpi_ssm_jump_to_state (transfer->ssm, CMD_RECV_REPLY);
          return;
        }
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Expected reply 0x%02x, got 0x%02x",
                                                     self->cmd, buf[0]));
      return;
    }

  self->reply_len = buf[1] | buf[2] << 8;
  if (self->reply_len == 0)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Empty reply to 0x%02x", self->cmd));
      return;
    }

  g_clear_pointer (&self->reply, g_free);
  self->reply = g_malloc0 (self->reply_len);
  n = MIN (self->reply_len, transfer->actual_length - 3);
  memcpy (self->reply, buf + 3, n);
  self->reply_have = n;

  if (self->reply_have < self->reply_len)
    fpi_ssm_next_state (transfer->ssm);
  else
    cmd_reply_done (self, transfer->ssm);
}

static void
cmd_rest_cb (FpiUsbTransfer *transfer, FpDevice *dev,
             gpointer user_data, GError *error)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (!gm_check_empty (self, transfer, CMD_RECV_REST))
    return;

  for (gsize off = 0; off < transfer->actual_length; off += GM_PKT_SIZE)
    {
      guint8 *pkt = transfer->buffer + off;
      gsize len = MIN (GM_PKT_SIZE, transfer->actual_length - off);
      gsize n;

      if (pkt[0] != (self->cmd | 1))
        {
          fpi_ssm_mark_failed (transfer->ssm,
                               fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                         "Bad continuation 0x%02x for 0x%02x",
                                                         pkt[0], self->cmd));
          return;
        }

      n = MIN (len - 1, self->reply_len - self->reply_have);
      memcpy (self->reply + self->reply_have, pkt + 1, n);
      self->reply_have += n;
      if (self->reply_have == self->reply_len)
        break;
    }

  if (self->reply_have < self->reply_len)
    fpi_ssm_jump_to_state (transfer->ssm, CMD_RECV_REST);
  else
    cmd_reply_done (self, transfer->ssm);
}

static void
cmd_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (dev);

  transfer->ssm = ssm;

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case CMD_SEND:
      {
        gsize msg_len = self->payload_len + 4;
        gsize n_pkts = 1 + (msg_len > GM_PKT_SIZE ? (msg_len - GM_PKT_SIZE + 62) / 63 : 0);
        g_autofree guint8 *msg = g_malloc (msg_len);
        guint8 *out = g_malloc (msg_len + n_pkts);
        gsize len_field = self->payload_len + 1;
        gsize in = 0, o = 0;
        guint8 sum = 0;

        msg[0] = self->cmd;
        msg[1] = len_field & 0xff;
        msg[2] = len_field >> 8;
        if (self->payload_len)
          memcpy (msg + 3, self->payload, self->payload_len);
        for (gsize i = 0; i < msg_len - 1; i++)
          sum += msg[i];
        msg[msg_len - 1] = self->use_checksum ? (guint8) (0xaa - sum) : 0x88;

        /* First packet carries the header, the others a continuation byte */
        while (in < msg_len)
          {
            gsize chunk;

            if (in == 0)
              {
                chunk = MIN (GM_PKT_SIZE, msg_len);
              }
            else
              {
                out[o++] = self->cmd | 1;
                chunk = MIN (GM_PKT_SIZE - 1, msg_len - in);
              }
            memcpy (out + o, msg + in, chunk);
            o += chunk;
            in += chunk;
          }

        fpi_usb_transfer_fill_bulk_full (transfer, GM_EP_OUT, out, o, g_free);
        transfer->short_is_error = TRUE;
        fpi_usb_transfer_submit (transfer, GM_TIMEOUT, NULL, cmd_send_cb, NULL);
      }
      break;

    case CMD_RECV_ACK:
      fpi_usb_transfer_fill_bulk (transfer, GM_EP_IN, GM_PKT_SIZE);
      fpi_usb_transfer_submit (transfer, GM_TIMEOUT, NULL, cmd_ack_cb, NULL);
      break;

    case CMD_RECV_REPLY:
      fpi_usb_transfer_fill_bulk (transfer, GM_EP_IN, GM_PKT_SIZE);
      fpi_usb_transfer_submit (transfer, GM_TIMEOUT, NULL, cmd_reply_cb, NULL);
      break;

    case CMD_RECV_REST:
      {
        gsize left = self->reply_len - self->reply_have;
        gsize n_pkts = (left + 62) / 63;

        fpi_usb_transfer_fill_bulk (transfer, GM_EP_IN, n_pkts * GM_PKT_SIZE);
        fpi_usb_transfer_submit (transfer, GM_TIMEOUT, NULL, cmd_rest_cb, NULL);
      }
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
gm_cmd (FpiSsm       *parent,
        FpDevice     *dev,
        guint8        cmd,
        const guint8 *payload,
        gsize         payload_len,
        gboolean      use_checksum,
        gboolean      want_reply)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  FpiSsm *ssm;

  self->cmd = cmd;
  g_clear_pointer (&self->payload, g_free);
  self->payload = g_memdup2 (payload, payload_len);
  self->payload_len = payload_len;
  self->use_checksum = use_checksum;
  self->want_ack = use_checksum;  /* The NOP is the only command without */
  self->want_reply = want_reply;
  self->reply_valid = FALSE;
  self->skipped = 0;
  self->empty = 0;

  ssm = fpi_ssm_new (dev, cmd_run_state, CMD_NUM_STATES);
  /* Runs for every frame; the parent state machines log enough */
  fpi_ssm_silence_debug (ssm);
  fpi_ssm_start_subsm (parent, ssm);
}

/*
 * Initialisation (on open)
 */

enum init_states {
  INIT_DRAIN,
  INIT_NOP,
  INIT_RESET,
  INIT_FW_VERSION,
  INIT_CHECK_FW_VERSION,
  INIT_CHIP_ID,
  INIT_CHECK_CHIP_ID,
  INIT_OTP,
  INIT_CONFIG,
  INIT_CHECK_CONFIG,
  INIT_NUM_STATES,
};

/*
 * Reads and drops what an interrupted exchange left in the IN endpoint, until
 * a read times out. Used as a state of the init and capture state machines.
 */
static void
drain_cb (FpiUsbTransfer *transfer, FpDevice *dev,
          gpointer user_data, GError *error)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  if (g_error_matches (error, G_USB_DEVICE_ERROR, G_USB_DEVICE_ERROR_TIMED_OUT))
    {
      g_error_free (error);
      fpi_ssm_next_state (transfer->ssm);
      return;
    }

  if (error)
    {
      fpi_ssm_mark_failed (transfer->ssm, error);
      return;
    }

  if (++self->drained > GM_MAX_DRAIN)
    {
      fpi_ssm_mark_failed (transfer->ssm,
                           fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                     "Sensor does not stop sending"));
      return;
    }

  if (transfer->actual_length > 0)
    fp_dbg ("Drained stale packet 0x%02x", transfer->buffer[0]);
  fpi_ssm_jump_to_state (transfer->ssm, fpi_ssm_get_cur_state (transfer->ssm));
}

static void
gm_drain (FpiSsm *ssm, FpDevice *dev)
{
  FpiUsbTransfer *transfer = fpi_usb_transfer_new (dev);

  transfer->ssm = ssm;
  fpi_usb_transfer_fill_bulk (transfer, GM_EP_IN, GM_PKT_SIZE);
  fpi_usb_transfer_submit (transfer, GM_DRAIN_TIMEOUT, NULL, drain_cb, NULL);
}

static void
init_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case INIT_DRAIN:
      gm_drain (ssm, dev);
      break;

    case INIT_NOP:
      {
        const guint8 payload[] = { 0x00, 0x00 };

        gm_cmd (ssm, dev, GM_CMD_NOP, payload, sizeof (payload), FALSE, FALSE);
      }
      break;

    case INIT_RESET:
      {
        /* Reset the sensor, 20 ms settle time */
        const guint8 payload[] = { 0x05, 0x14 };

        gm_cmd (ssm, dev, GM_CMD_RESET, payload, sizeof (payload), TRUE, TRUE);
      }
      break;

    case INIT_FW_VERSION:
      {
        const guint8 payload[] = { 0x00, 0x00 };

        gm_cmd (ssm, dev, GM_CMD_FW_VERSION, payload, sizeof (payload), TRUE, TRUE);
      }
      break;

    case INIT_CHECK_FW_VERSION:
      {
        g_autofree gchar *version = g_strndup ((gchar *) self->reply, self->reply_len - 1);

        fp_dbg ("Firmware: %s", version);
        fpi_ssm_next_state (ssm);
      }
      break;

    case INIT_CHIP_ID:
      {
        /* Read 4 bytes from sensor register 0x0000 */
        const guint8 payload[] = { 0x00, 0x00, 0x00, 0x04, 0x00 };

        gm_cmd (ssm, dev, GM_CMD_REG_READ, payload, sizeof (payload), TRUE, TRUE);
      }
      break;

    case INIT_CHECK_CHIP_ID:
      {
        guint16 chip_id;

        if (self->reply_len < 5)
          {
            fpi_ssm_mark_failed (ssm, fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                                "Short chip ID reply"));
            return;
          }

        /* Bytes 3 and 0 read 0x22 and 0x02 on the GF3208; the other
         * bytes of the register read are not used. */
        chip_id = self->reply[3] << 8 | self->reply[0];
        fp_dbg ("Chip ID: 0x%04x", chip_id);
        if (chip_id != GM_CHIP_ID)
          {
            fpi_ssm_mark_failed (ssm, fpi_device_error_new_msg (FP_DEVICE_ERROR_NOT_SUPPORTED,
                                                                "Unsupported chip ID 0x%04x",
                                                                chip_id));
            return;
          }
        fpi_ssm_next_state (ssm);
      }
      break;

    case INIT_OTP:
      {
        const guint8 payload[] = { 0x00, 0x00 };

        gm_cmd (ssm, dev, GM_CMD_OTP, payload, sizeof (payload), TRUE, TRUE);
      }
      break;

    case INIT_CONFIG:
      {
        guint8 config[GOODIXMILAN_CONFIG_LEN];
        guint16 sum = 0xa5a5;

        memcpy (config, goodixmilan_config_2202, sizeof (goodixmilan_config_2202));
        for (gsize i = 0; i < GOODIXMILAN_CONFIG_LEN - 2; i += 2)
          sum += config[i] | config[i + 1] << 8;
        sum = -sum;
        config[GOODIXMILAN_CONFIG_LEN - 2] = sum & 0xff;
        config[GOODIXMILAN_CONFIG_LEN - 1] = sum >> 8;

        gm_cmd (ssm, dev, GM_CMD_CONFIG, config, sizeof (config), TRUE, TRUE);
      }
      break;

    case INIT_CHECK_CONFIG:
      if (self->reply_len < 2 || self->reply[0] != 0x01)
        {
          fpi_ssm_mark_failed (ssm, fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                              "Sensor rejected the configuration"));
          return;
        }
      fpi_ssm_mark_completed (ssm);
      break;

    default:
      g_assert_not_reached ();
    }
}

/*
 * The interfaces are released without re-binding cdc_acm, so that nothing
 * (ModemManager in particular) probes the sensor as a modem between
 * sessions. Claiming them detaches cdc_acm if it is bound.
 */
static void
gm_release_interfaces (FpDevice *dev, guint8 n_ifaces, GError **error)
{
  GUsbDevice *usb = fpi_device_get_usb_device (dev);

  for (guint8 iface = 0; iface < n_ifaces; iface++)
    {
      g_autoptr(GError) local_error = NULL;

      if (!g_usb_device_release_interface (usb, iface, 0, &local_error) &&
          error && !*error)
        *error = g_steal_pointer (&local_error);
    }
}

static void
init_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  if (error)
    gm_release_interfaces (dev, 2, NULL);

  fpi_image_device_open_complete (FP_IMAGE_DEVICE (dev), error);
}

/*
 * Capture loop (while active)
 */

enum capture_states {
  CAP_DRAIN,
  CAP_IMAGE,
  CAP_PROCESS,
  CAP_NUM_STATES,
};

static void
capture_process (FpiDeviceGoodixMilan *self, FpiSsm *ssm)
{
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (self);
  GError *error = NULL;
  gdouble mean, contrast;

  if (!self->reply_valid)
    {
      fp_dbg ("Dropping a corrupted frame");
      fpi_ssm_jump_to_state_delayed (ssm, CAP_IMAGE, GM_POLL_DELAY);
      return;
    }

  if (!gm_decode_frame (self, &error))
    {
      fpi_ssm_mark_failed (ssm, error);
      return;
    }

  mean = gm_frame_mean (self);

  if (!self->have_background)
    {
      gm_set_background (self, mean);
    }
  else if (mean > self->background_mean + GM_STALE_BACKGROUND_RISE)
    {
      fp_dbg ("Background was taken with a finger on the sensor, replacing it");
      gm_set_background (self, mean);
    }

  contrast = gm_frame_contrast (self, self->background);

  if (self->have_previous &&
      gm_frame_contrast (self, self->previous) < GM_STILL_CONTRAST)
    self->still_frames++;
  else
    self->still_frames = 0;
  memcpy (self->previous, self->frame, GM_IMG_BYTES);
  self->have_previous = TRUE;

  /* A still finger that does not darken the frame is the ghost of a light
   * touch in the background, which would otherwise keep the finger on */
  if (self->finger_on && self->still_frames >= GM_STILL_FRAMES &&
      mean > self->background_mean - GM_STALE_BACKGROUND_RISE)
    {
      fp_dbg ("Nothing moved for %u frames with the finger on, taking a new background",
              self->still_frames);
      gm_set_background (self, mean);
      contrast = 0;
      self->still_frames = 0;
    }

  if (!self->finger_on && contrast > GM_FINGER_ON_CONTRAST)
    {
      fp_dbg ("Finger on (contrast %.1f)", contrast);
      self->finger_on = TRUE;
      self->finger_frames = 0;
      fpi_image_device_report_finger_status (img_dev, TRUE);
    }
  else if (self->finger_on && contrast < GM_FINGER_OFF_CONTRAST)
    {
      fp_dbg ("Finger off (contrast %.1f)", contrast);
      self->finger_on = FALSE;
      fpi_image_device_report_finger_status (img_dev, FALSE);
    }

  /* Follow the drift of the empty sensor */
  if (!self->finger_on && contrast < GM_FINGER_OFF_CONTRAST)
    gm_set_background (self, mean);

  if (self->finger_on && self->state == FPI_IMAGE_DEVICE_STATE_CAPTURE &&
      contrast >= GM_CAPTURE_CONTRAST)
    {
      if (++self->finger_frames >= GM_SETTLE_FRAMES)
        {
          fp_dbg ("Submitting image (contrast %.1f)", contrast);
          fpi_image_device_image_captured (img_dev, gm_build_image (self));
        }
    }
  else
    {
      self->finger_frames = 0;
    }

  fpi_ssm_jump_to_state_delayed (ssm, CAP_IMAGE, GM_POLL_DELAY);
}

static void
capture_run_state (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  switch (fpi_ssm_get_cur_state (ssm))
    {
    case CAP_DRAIN:
      gm_drain (ssm, dev);
      break;

    case CAP_IMAGE:
      if (self->deactivating)
        {
          fpi_ssm_mark_completed (ssm);
          return;
        }
      {
        const guint8 payload[] = { 0x01, 0x00 };

        gm_cmd (ssm, dev, GM_CMD_IMAGE, payload, sizeof (payload), TRUE, TRUE);
      }
      break;

    case CAP_PROCESS:
      if (self->deactivating)
        {
          fpi_ssm_mark_completed (ssm);
          return;
        }
      capture_process (self, ssm);
      break;

    default:
      g_assert_not_reached ();
    }
}

static void
capture_complete (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  FpImageDevice *img_dev = FP_IMAGE_DEVICE (dev);

  self->loop_running = FALSE;

  if (self->deactivating)
    {
      if (error)
        fp_dbg ("Ignoring error during deactivation: %s", error->message);
      g_clear_error (&error);
      self->deactivating = FALSE;
      fpi_image_device_deactivate_complete (img_dev, NULL);
    }
  else if (error)
    {
      fpi_image_device_session_error (img_dev, error);
    }
}

/*
 * FpImageDevice interface
 */

static void
dev_open (FpImageDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  GUsbDevice *usb = fpi_device_get_usb_device (FP_DEVICE (dev));
  GError *error = NULL;

  /* Both CDC interfaces are bound to cdc_acm when the sensor appears, so
   * cdc_acm is detached if a plain claim fails. Detaching is tried second
   * because it is not available everywhere (umockdev, for one). */
  for (guint8 iface = 0; iface < 2; iface++)
    {
      if (!g_usb_device_claim_interface (usb, iface, 0, NULL) &&
          !g_usb_device_claim_interface (usb, iface,
                                         G_USB_DEVICE_CLAIM_INTERFACE_BIND_KERNEL_DRIVER,
                                         &error))
        {
          gm_release_interfaces (FP_DEVICE (dev), iface, NULL);
          fpi_image_device_open_complete (dev, error);
          return;
        }
    }

  self->drained = 0;

  fpi_ssm_start (fpi_ssm_new (FP_DEVICE (dev), init_run_state, INIT_NUM_STATES),
                 init_complete);
}

static void
dev_close (FpImageDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);
  GError *error = NULL;

  g_clear_pointer (&self->payload, g_free);
  g_clear_pointer (&self->reply, g_free);
  self->have_background = FALSE;
  self->have_previous = FALSE;

  gm_release_interfaces (FP_DEVICE (dev), 2, &error);

  fpi_image_device_close_complete (dev, error);
}

static void
dev_activate (FpImageDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  self->deactivating = FALSE;
  self->finger_on = FALSE;
  self->still_frames = 0;
  self->loop_running = TRUE;
  self->drained = 0;

  fpi_ssm_start (fpi_ssm_new (FP_DEVICE (dev), capture_run_state, CAP_NUM_STATES),
                 capture_complete);

  fpi_image_device_activate_complete (dev, NULL);
}

static void
dev_change_state (FpImageDevice *dev, FpiImageDeviceState state)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  self->state = state;
  if (state == FPI_IMAGE_DEVICE_STATE_CAPTURE)
    self->finger_frames = 0;
}

static void
dev_deactivate (FpImageDevice *dev)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (dev);

  if (self->loop_running)
    self->deactivating = TRUE;
  else
    fpi_image_device_deactivate_complete (dev, NULL);
}

static const FpIdEntry id_table[] = {
  { .vid = 0x27c6, .pid = 0x5301, },
  { .vid = 0, .pid = 0, },
};

static void
fpi_device_goodixmilan_init (FpiDeviceGoodixMilan *self)
{
  self->background = g_new0 (guint16, GM_IMG_PIXELS);
  self->previous = g_new0 (guint16, GM_IMG_PIXELS);
  self->frame = g_new0 (guint16, GM_IMG_PIXELS);
}

static void
fpi_device_goodixmilan_finalize (GObject *object)
{
  FpiDeviceGoodixMilan *self = FPI_DEVICE_GOODIXMILAN (object);

  g_clear_pointer (&self->payload, g_free);
  g_clear_pointer (&self->reply, g_free);
  g_clear_pointer (&self->background, g_free);
  g_clear_pointer (&self->previous, g_free);
  g_clear_pointer (&self->frame, g_free);

  G_OBJECT_CLASS (fpi_device_goodixmilan_parent_class)->finalize (object);
}

static void
fpi_device_goodixmilan_class_init (FpiDeviceGoodixMilanClass *klass)
{
  GObjectClass *object_class = G_OBJECT_CLASS (klass);
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  FpImageDeviceClass *img_class = FP_IMAGE_DEVICE_CLASS (klass);

  object_class->finalize = fpi_device_goodixmilan_finalize;

  dev_class->id = FP_COMPONENT;
  dev_class->full_name = "Goodix GF3208 (Milan F) Fingerprint Sensor";
  dev_class->type = FP_DEVICE_TYPE_USB;
  dev_class->id_table = id_table;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = GM_ENROLL_STAGES;

  img_class->img_open = dev_open;
  img_class->img_close = dev_close;
  img_class->activate = dev_activate;
  img_class->change_state = dev_change_state;
  img_class->deactivate = dev_deactivate;

  img_class->img_width = GM_IMG_WIDTH;
  img_class->img_height = GM_IMG_HEIGHT;
  img_class->sigfm_threshold = GM_SIGFM_THRESHOLD;
}
