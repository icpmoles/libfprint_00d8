/*
 * Canvas Bio 2000 fingerprint sensor driver for libfprint
 *
 * Copyright (C) 2026 - Reverse engineered from USBPcap capture
 *
 * Subclasses FpDevice directly and implements an Android-style 16-stage
 * Full-Finger 2D Stitched Map (160x128 mosaic + 16 multi-zone patches)
 * with wide-angle (-32..+32 deg) 2D DoG Shifted NCC and Top-2 Consensus.
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#define FP_COMPONENT "canvasbio2000"

#include "canvasbio2000.h"
#include "drivers_api.h"
#include <math.h>
#include <string.h>

/* ============================================================
 *  Device Struct & GType Boilerplate
 * ============================================================ */

struct _FpiDeviceCanvasBio2000
{
  FpDevice parent;

  FpiSsm  *ssm;
  gboolean cancelling;

  /* Full-duplex 5123-byte image stream buffer */
  guint8  rx_frame[CB2000_FRAME_XFER_LEN + 64];
  gsize   rx_offset;
  guint   chunk_idx;
  guint16 zone_coverage;

  /* Enrollment template buffer ((16 raw + 5 stitched views) * 5120 bytes) */
  guint8 *enroll_buf;
  gint    enroll_stage;
};

G_DECLARE_FINAL_TYPE (FpiDeviceCanvasBio2000, fpi_device_canvasbio2000,
                      FPI, DEVICE_CANVASBIO2000, FpDevice);
G_DEFINE_TYPE (FpiDeviceCanvasBio2000, fpi_device_canvasbio2000,
               FP_TYPE_DEVICE);

static const FpIdEntry cb2000_id_table[] = {
  { .vid = CB2000_VID, .pid = CB2000_PID },
  { .vid = 0,          .pid = 0          },
};

/* ============================================================
 *  Generic Step Runner for USB-to-SPI Transactions
 * ============================================================ */

typedef enum {
  STEP_SPI_WRITE,
  STEP_SPI_READ,
  STEP_CTRL_C3,
  STEP_GPIO_SET,
  STEP_GPIO_GET,
} CbStepType;

typedef struct
{
  CbStepType type;
  guint16    wval;
  guint16    widx;
  guint8     payload[16];
  gsize      len;
} CbProtoStep;

typedef void (*CbReadDoneCb) (FpDevice     *dev,
                              const guint8 *data,
                              gsize         len,
                              gpointer      user_data,
                              GError       *error);

typedef struct
{
  CbProtoStep  step;
  FpiSsm      *ssm;
  CbReadDoneCb read_cb;
  gpointer     user_data;
} CbTxCtx;

static void
cb2000_tx_finish (CbTxCtx *ctx, FpDevice *dev, const guint8 *data, gsize len, GError *error)
{
  if (ctx->read_cb)
    {
      ctx->read_cb (dev, data, len, ctx->user_data, error);
    }
  else if (ctx->ssm)
    {
      if (error)
        fpi_ssm_mark_failed (ctx->ssm, error);
      else
        fpi_ssm_next_state (ctx->ssm);
    }
  g_free (ctx);
}

static void
cb2000_ack_or_read_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  CbTxCtx *ctx = user_data;

  if (error)
    {
      cb2000_tx_finish (ctx, dev, NULL, 0, error);
      return;
    }
  cb2000_tx_finish (ctx, dev, transfer->buffer, transfer->actual_length, NULL);
}

static void
cb2000_bulk_out_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  CbTxCtx *ctx = user_data;

  if (error)
    {
      cb2000_tx_finish (ctx, dev, NULL, 0, error);
      return;
    }

  if (ctx->step.type == STEP_SPI_WRITE)
    {
      FpiUsbTransfer *ack = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_control (ack,
                                     G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST,
                                     G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                     G_USB_DEVICE_RECIPIENT_DEVICE,
                                     CB2000_BREQ_CMD_ACK,
                                     0x0000,
                                     0x0000,
                                     4);
      fpi_usb_transfer_submit (ack, CB2000_CTRL_TIMEOUT, NULL, cb2000_ack_or_read_cb, ctx);
    }
  else
    {
      FpiUsbTransfer *in_trf = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk (in_trf, CB2000_EP_DATA_IN, CB2000_BUF_SIZE);
      fpi_usb_transfer_submit (in_trf, CB2000_BULK_TIMEOUT, NULL, cb2000_ack_or_read_cb, ctx);
    }
}

static void
cb2000_ca_setup_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  CbTxCtx *ctx = user_data;

  if (error)
    {
      cb2000_tx_finish (ctx, dev, NULL, 0, error);
      return;
    }

  FpiUsbTransfer *bulk = fpi_usb_transfer_new (dev);
  bulk->short_is_error = TRUE;
  fpi_usb_transfer_fill_bulk_full (bulk, CB2000_EP_CMD_OUT,
                                   g_memdup2 (ctx->step.payload, ctx->step.len),
                                   ctx->step.len, g_free);
  fpi_usb_transfer_submit (bulk, CB2000_BULK_TIMEOUT, NULL, cb2000_bulk_out_cb, ctx);
}

static void
cb2000_exec_step (FpDevice          *dev,
                  const CbProtoStep *step,
                  FpiSsm            *ssm,
                  CbReadDoneCb       read_cb,
                  gpointer           user_data)
{
  CbTxCtx *ctx = g_new0 (CbTxCtx, 1);

  ctx->step      = *step;
  ctx->ssm       = ssm;
  ctx->read_cb   = read_cb;
  ctx->user_data = user_data;

  FpiUsbTransfer *trf = fpi_usb_transfer_new (dev);

  switch (step->type)
    {
    case STEP_SPI_WRITE:
    case STEP_SPI_READ:
      {
        guint16 wval = (step->type == STEP_SPI_WRITE) ? CB2000_WVAL_WRITE : CB2000_WVAL_READ;
        fpi_usb_transfer_fill_control (trf,
                                       G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                       G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                       G_USB_DEVICE_RECIPIENT_DEVICE,
                                       CB2000_BREQ_CMD_SETUP,
                                       wval,
                                       (guint16) step->len,
                                       0);
        fpi_usb_transfer_submit (trf, CB2000_CTRL_TIMEOUT, NULL, cb2000_ca_setup_cb, ctx);
        break;
      }

    case STEP_CTRL_C3:
      fpi_usb_transfer_fill_control (trf,
                                     G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                     G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                     G_USB_DEVICE_RECIPIENT_DEVICE,
                                     CB2000_BREQ_SPI_CFG,
                                     0x0000,
                                     0x0000,
                                     step->len);
      memcpy (trf->buffer, step->payload, step->len);
      fpi_usb_transfer_submit (trf, CB2000_CTRL_TIMEOUT, NULL, cb2000_ack_or_read_cb, ctx);
      break;

    case STEP_GPIO_SET:
      fpi_usb_transfer_fill_control (trf,
                                     G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                     G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                     G_USB_DEVICE_RECIPIENT_DEVICE,
                                     CB2000_BREQ_GPIO_SET,
                                     step->wval,
                                     step->widx,
                                     0);
      fpi_usb_transfer_submit (trf, CB2000_CTRL_TIMEOUT, NULL, cb2000_ack_or_read_cb, ctx);
      break;

    case STEP_GPIO_GET:
      fpi_usb_transfer_fill_control (trf,
                                     G_USB_DEVICE_DIRECTION_DEVICE_TO_HOST,
                                     G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                     G_USB_DEVICE_RECIPIENT_DEVICE,
                                     CB2000_BREQ_GPIO_GET,
                                     step->wval,
                                     0x0000,
                                     2);
      fpi_usb_transfer_submit (trf, CB2000_CTRL_TIMEOUT, NULL, cb2000_ack_or_read_cb, ctx);
      break;
    }
}

/* ============================================================
 *  1. Full-Contact Quality Gate & 4-Quadrant Bandpass DoG NCC
 * ============================================================ */

static gfloat
cb2000_compute_std (const guint8 *raw, gint *out_zeros)
{
  gfloat mean = 0.0f, var = 0.0f;
  gint zeros = 0;

  for (gint i = 0; i < CB2000_RAW_PIXELS; i++)
    {
      mean += (gfloat) raw[i];
      if (raw[i] < 8)
        zeros++;
    }
  mean /= (gfloat) CB2000_RAW_PIXELS;

  for (gint i = 0; i < CB2000_RAW_PIXELS; i++)
    {
      gfloat d = (gfloat) raw[i] - mean;
      var += d * d;
    }
  if (out_zeros)
    *out_zeros = zeros;
  return sqrtf (var / (gfloat) CB2000_RAW_PIXELS);
}

static gint
cb2000_popcount12 (guint16 mask)
{
  guint16 v = mask & 0x0fff;
  gint c = 0;

  while (v)
    {
      c += (v & 1);
      v >>= 1;
    }
  return c;
}

/*
 * Full 1.0x row/column fixed-pattern subtraction + Dual-Band Normalization:
 *   1) Band 1 (DoG 3x3 - 9x9): ridge flow & valley structure
 *   2) Band 2 (HF  1x1 - 5x5): pores, ridge edges & fine bifurcations
 * Both bands are normalized by local 11x11 RMS energy.
 */
static void
cb2000_dual_band_normalize (const guint8 *raw, gfloat *out_dog, gfloat *out_hf)
{
  gfloat f[CB2000_RAW_HEIGHT][CB2000_RAW_WIDTH];
  gfloat dog[CB2000_RAW_HEIGHT][CB2000_RAW_WIDTH];
  gfloat hf[CB2000_RAW_HEIGHT][CB2000_RAW_WIDTH];
  gfloat row_mean[CB2000_RAW_HEIGHT] = { 0 };
  gfloat col_mean[CB2000_RAW_WIDTH]  = { 0 };

  for (gint y = 0; y < CB2000_RAW_HEIGHT; y++)
    {
      for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
        {
          gfloat v = (gfloat) raw[y * CB2000_RAW_WIDTH + x];
          f[y][x] = v;
          row_mean[y] += v;
        }
      row_mean[y] /= (gfloat) CB2000_RAW_WIDTH;
      for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
        {
          f[y][x] -= row_mean[y];
          col_mean[x] += f[y][x];
        }
    }
  for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
    col_mean[x] /= (gfloat) CB2000_RAW_HEIGHT;

  for (gint y = 0; y < CB2000_RAW_HEIGHT; y++)
    for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
      f[y][x] -= col_mean[x];

  for (gint y = 0; y < CB2000_RAW_HEIGHT; y++)
    {
      for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
        {
          gfloat sum3 = 0.0f, sum5 = 0.0f, sum9 = 0.0f;
          for (gint dy = -4; dy <= 4; dy++)
            {
              gint ry = y + dy;
              if (ry < 0)
                ry = -ry;
              if (ry >= CB2000_RAW_HEIGHT)
                ry = 2 * CB2000_RAW_HEIGHT - 2 - ry;
              for (gint dx = -4; dx <= 4; dx++)
                {
                  gint rx = x + dx;
                  if (rx < 0)
                    rx = -rx;
                  if (rx >= CB2000_RAW_WIDTH)
                    rx = 2 * CB2000_RAW_WIDTH - 2 - rx;
                  gfloat val = f[ry][rx];
                  sum9 += val;
                  if (dy >= -2 && dy <= 2 && dx >= -2 && dx <= 2)
                    sum5 += val;
                  if (dy >= -1 && dy <= 1 && dx >= -1 && dx <= 1)
                    sum3 += val;
                }
            }
          dog[y][x] = (sum3 / 9.0f) - (sum9 / 81.0f);
          hf[y][x]  = f[y][x] - (sum5 / 25.0f);
        }
    }

  gfloat m1 = 0.0f, m2 = 0.0f;
  for (gint y = 0; y < CB2000_RAW_HEIGHT; y++)
    {
      for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
        {
          gfloat e1 = 0.0f, e2 = 0.0f;
          for (gint dy = -5; dy <= 5; dy++)
            {
              gint ry = y + dy;
              if (ry < 0)
                ry = -ry;
              if (ry >= CB2000_RAW_HEIGHT)
                ry = 2 * CB2000_RAW_HEIGHT - 2 - ry;
              for (gint dx = -5; dx <= 5; dx++)
                {
                  gint rx = x + dx;
                  if (rx < 0)
                    rx = -rx;
                  if (rx >= CB2000_RAW_WIDTH)
                    rx = 2 * CB2000_RAW_WIDTH - 2 - rx;
                  e1 += dog[ry][rx] * dog[ry][rx];
                  e2 += hf[ry][rx]  * hf[ry][rx];
                }
            }
          gfloat v1 = dog[y][x] / sqrtf ((e1 / 121.0f) + 25.0f);
          gfloat v2 = hf[y][x]  / sqrtf ((e2 / 121.0f) + 25.0f);
          out_dog[y * CB2000_RAW_WIDTH + x] = v1;
          out_hf[y * CB2000_RAW_WIDTH + x]  = v2;
          m1 += v1;
          m2 += v2;
        }
    }
  m1 /= (gfloat) CB2000_RAW_PIXELS;
  m2 /= (gfloat) CB2000_RAW_PIXELS;

  gfloat var1 = 0.0f, var2 = 0.0f;
  for (gint i = 0; i < CB2000_RAW_PIXELS; i++)
    {
      out_dog[i] -= m1;
      var1       += out_dog[i] * out_dog[i];
      out_hf[i]  -= m2;
      var2       += out_hf[i] * out_hf[i];
    }
  gfloat inv1 = 1.0f / (sqrtf (var1 / (gfloat) CB2000_RAW_PIXELS) + 1e-5f);
  gfloat inv2 = 1.0f / (sqrtf (var2 / (gfloat) CB2000_RAW_PIXELS) + 1e-5f);
  for (gint i = 0; i < CB2000_RAW_PIXELS; i++)
    {
      out_dog[i] *= inv1;
      out_hf[i]  *= inv2;
    }
}

static void
cb2000_rotate_image (const gfloat *src, gfloat *dst, gfloat angle_deg)
{
  if (fabsf (angle_deg) < 0.1f)
    {
      memcpy (dst, src, CB2000_RAW_PIXELS * sizeof (gfloat));
      return;
    }

  gfloat rad = angle_deg * ((gfloat) G_PI / 180.0f);
  gfloat cos_a = cosf (rad);
  gfloat sin_a = sinf (rad);
  gfloat cx = (CB2000_RAW_WIDTH - 1) * 0.5f;
  gfloat cy = (CB2000_RAW_HEIGHT - 1) * 0.5f;

  for (gint y = 0; y < CB2000_RAW_HEIGHT; y++)
    {
      gfloat dy = (gfloat) y - cy;
      for (gint x = 0; x < CB2000_RAW_WIDTH; x++)
        {
          gfloat dx = (gfloat) x - cx;
          gfloat sx = cos_a * dx + sin_a * dy + cx;
          gfloat sy = -sin_a * dx + cos_a * dy + cy;

          if (sx < 0.0f || sx >= (gfloat) (CB2000_RAW_WIDTH - 1) ||
              sy < 0.0f || sy >= (gfloat) (CB2000_RAW_HEIGHT - 1))
            {
              dst[y * CB2000_RAW_WIDTH + x] = 0.0f;
            }
          else
            {
              gint x0 = (gint) sx;
              gint y0 = (gint) sy;
              gfloat fx = sx - (gfloat) x0;
              gfloat fy = sy - (gfloat) y0;
              gfloat v00 = src[y0 * CB2000_RAW_WIDTH + x0];
              gfloat v01 = src[y0 * CB2000_RAW_WIDTH + x0 + 1];
              gfloat v10 = src[(y0 + 1) * CB2000_RAW_WIDTH + x0];
              gfloat v11 = src[(y0 + 1) * CB2000_RAW_WIDTH + x0 + 1];
              dst[y * CB2000_RAW_WIDTH + x] =
                (1.0f - fy) * ((1.0f - fx) * v00 + fx * v01) +
                fy * ((1.0f - fx) * v10 + fx * v11);
            }
        }
    }
}

static gfloat
cb2000_ncc_single (const gfloat *a, const gfloat *b, gint dx, gint dy)
{
  gint y1 = (dy > 0) ? dy : 0;
  gint y2 = (dy < 0) ? (CB2000_RAW_HEIGHT + dy) : CB2000_RAW_HEIGHT;
  gint x1 = (dx > 0) ? dx : 0;
  gint x2 = (dx < 0) ? (CB2000_RAW_WIDTH + dx) : CB2000_RAW_WIDTH;
  gint h = y2 - y1;
  gint w = x2 - x1;

  if (h * w < (gint) (CB2000_RAW_PIXELS * CB2000_NCC_MIN_OVERLAP))
    return 0.0f;

  gfloat num = 0.0f, sa = 0.0f, sb = 0.0f;
  for (gint y = 0; y < h; y++)
    {
      const gfloat *pa = a + (y1 + y) * CB2000_RAW_WIDTH + x1;
      const gfloat *pb = b + (y1 + y - dy) * CB2000_RAW_WIDTH + (x1 - dx);
      for (gint x = 0; x < w; x++)
        {
          gfloat va = pa[x];
          gfloat vb = pb[x];
          num += va * vb;
          sa  += va * va;
          sb  += vb * vb;
        }
    }
  return num / (sqrtf (sa * sb) + 1e-6f);
}

static gfloat
cb2000_ncc_dual (const gfloat *a1, const gfloat *a2,
                 const gfloat *b1, const gfloat *b2,
                 gint dx, gint dy)
{
  gint y1 = (dy > 0) ? dy : 0;
  gint y2 = (dy < 0) ? (CB2000_RAW_HEIGHT + dy) : CB2000_RAW_HEIGHT;
  gint x1 = (dx > 0) ? dx : 0;
  gint x2 = (dx < 0) ? (CB2000_RAW_WIDTH + dx) : CB2000_RAW_WIDTH;
  gint h = y2 - y1;
  gint w = x2 - x1;

  if (h * w < (gint) (CB2000_RAW_PIXELS * CB2000_NCC_MIN_OVERLAP))
    return 0.0f;

  gfloat n1 = 0.0f, sa1 = 0.0f, sb1 = 0.0f;
  gfloat n2 = 0.0f, sa2 = 0.0f, sb2 = 0.0f;
  for (gint y = 0; y < h; y++)
    {
      const gfloat *pa1 = a1 + (y1 + y) * CB2000_RAW_WIDTH + x1;
      const gfloat *pb1 = b1 + (y1 + y - dy) * CB2000_RAW_WIDTH + (x1 - dx);
      const gfloat *pa2 = a2 + (y1 + y) * CB2000_RAW_WIDTH + x1;
      const gfloat *pb2 = b2 + (y1 + y - dy) * CB2000_RAW_WIDTH + (x1 - dx);
      for (gint x = 0; x < w; x++)
        {
          gfloat u1 = pa1[x], v1 = pb1[x];
          gfloat u2 = pa2[x], v2 = pb2[x];
          n1 += u1 * v1;
          sa1 += u1 * u1;
          sb1 += v1 * v1;
          n2 += u2 * v2;
          sa2 += u2 * u2;
          sb2 += v2 * v2;
        }
    }
  gfloat c1 = n1 / (sqrtf (sa1 * sb1) + 1e-6f);
  gfloat c2 = n2 / (sqrtf (sa2 * sb2) + 1e-6f);
  return 0.5f * (c1 + c2);
}

static gfloat
cb2000_match_print (const gfloat *probe_dog, const gfloat *probe_hf, FpPrint *template_print)
{
  static const gfloat angles[] = { -15.0f, -10.0f, -5.0f, 0.0f, 5.0f, 10.0f, 15.0f };

  g_autoptr(GVariant) data = NULL;
  gsize data_len = 0;
  const guint8 *tmpl_bytes;
  gfloat best1 = 0.0f, best2 = 0.0f;
  gfloat tmpl_dog[CB2000_RAW_PIXELS];
  gfloat tmpl_hf[CB2000_RAW_PIXELS];
  gfloat rot_dog[G_N_ELEMENTS (angles)][CB2000_RAW_PIXELS];
  gfloat rot_hf[G_N_ELEMENTS (angles)][CB2000_RAW_PIXELS];

  g_object_get (template_print, "fpi-data", &data, NULL);
  if (!data)
    return 0.0f;

  for (guint ai = 0; ai < G_N_ELEMENTS (angles); ai++)
    {
      cb2000_rotate_image (probe_dog, rot_dog[ai], angles[ai]);
      cb2000_rotate_image (probe_hf,  rot_hf[ai],  angles[ai]);
    }

  tmpl_bytes = g_variant_get_fixed_array (data, &data_len, 1);
  gsize num_frames = data_len / CB2000_RAW_PIXELS;
  if (num_frames > CB2000_ENROLL_STAGES)
    num_frames = CB2000_ENROLL_STAGES;

  for (gsize i = 0; i < num_frames; i++)
    {
      const guint8 *raw_t = tmpl_bytes + i * CB2000_RAW_PIXELS;
      gint t_zeros = 0;
      cb2000_compute_std (raw_t, &t_zeros);
      if (t_zeros > CB2000_MAX_ZERO_PIXELS)
        continue;

      cb2000_dual_band_normalize (raw_t, tmpl_dog, tmpl_hf);
      gfloat frame_best = 0.0f;

      for (guint ai = 0; ai < G_N_ELEMENTS (angles); ai++)
        {
          gint best_dx = 0, best_dy = 0;
          gfloat coarse_best = 0.0f;

          for (gint dy = -CB2000_NCC_MAX_SHIFT; dy <= CB2000_NCC_MAX_SHIFT; dy += 2)
            {
              for (gint dx = -CB2000_NCC_MAX_SHIFT; dx <= CB2000_NCC_MAX_SHIFT; dx += 2)
                {
                  gfloat c = cb2000_ncc_single (rot_dog[ai], tmpl_dog, dx, dy);
                  if (c > coarse_best)
                    {
                      coarse_best = c;
                      best_dx     = dx;
                      best_dy     = dy;
                    }
                }
            }

          for (gint dy = best_dy - 1; dy <= best_dy + 1; dy++)
            {
              for (gint dx = best_dx - 1; dx <= best_dx + 1; dx++)
                {
                  gfloat c = cb2000_ncc_dual (rot_dog[ai], rot_hf[ai], tmpl_dog, tmpl_hf, dx, dy);
                  if (c > frame_best)
                    frame_best = c;
                }
            }
        }

      if (frame_best > best1)
        {
          best2 = best1;
          best1 = frame_best;
        }
      else if (frame_best > best2)
        {
          best2 = frame_best;
        }
    }

  /* 2-Patch Consensus Score: requires high primary match + secondary patch agreement */
  gfloat total = 0.80f * best1 + 0.20f * best2;
  fp_info ("CB2000 Dual-Band Consensus: best1=%.3f, best2=%.3f -> total=%.3f",
           best1, best2, total);
  return total;
}

/* ============================================================
 *  2. Protocol Command Tables (from canvasbio_full.pcapng)
 * ============================================================ */

static const CbProtoStep cb2000_init_table[] = {
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x03, 0x00 },       3 },
  { STEP_CTRL_C3,   0, 0, { 0x80, 0x84, 0x1e, 0x00, 0x08, 0x00, 0x00, 0x01,
                            0x01, 0x01, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00 }, 16 },
  { STEP_GPIO_SET,  0x01, 0x01, { 0 }, 0 },
  { STEP_GPIO_SET,  0x06, 0x01, { 0 }, 0 },
  { STEP_GPIO_SET,  0x06, 0x00, { 0 }, 0 },
  { STEP_GPIO_SET,  0x06, 0x01, { 0 }, 0 },
  { STEP_SPI_WRITE, 0, 0, { 0x4f, 0x80 },             2 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x4f, 0x80 },       3 },
  { STEP_SPI_READ,  0, 0, { 0xa8, 0xb9, 0x00 },       3 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x50, 0x12, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x5f, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x4e, 0x02, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x60, 0x21, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x61, 0x70, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x62, 0x00, 0x21 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x63, 0x00, 0x21 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x64, 0x04, 0x08 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x65, 0x85, 0x08 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x66, 0x0d, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x67, 0x10, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x68, 0x00, 0x0c }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x6b, 0x11, 0x70 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x6c, 0x00, 0x0e }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
  { STEP_GPIO_SET,  0x01, 0x01, { 0 }, 0 },
  { STEP_GPIO_GET,  0xfe, 0x00, { 0 }, 0 },
  { STEP_GPIO_GET,  0xff, 0x00, { 0 }, 0 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x5d, 0x3d, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x51, 0xa8, 0x01 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x03, 0x00 },       3 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x38, 0x01, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x10, 0x60, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x3b, 0x14, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x3d, 0xff, 0x0f }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x26, 0x30, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x2f, 0xf6, 0xff }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
};

static const CbProtoStep cb2000_arm_finger_table[] = {
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x0c, 0x00 },       3 },
  { STEP_SPI_READ,  0, 0, { 0xa8, 0x20, 0x00, 0x00 }, 4 },
  { STEP_GPIO_SET,  0x07, 0x00, { 0 }, 0 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x04, 0x00 },       3 },
};

static const CbProtoStep cb2000_pre_capture_table[] = {
  { STEP_SPI_READ,  0, 0, { 0xa8, 0x08, 0x00 },       3 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
  { STEP_SPI_READ,  0, 0, { 0xa8, 0x3e, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x03, 0x00, 0x00 }, 4 },
  { STEP_SPI_READ,  0, 0, { 0xa8, 0x20, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x0d, 0x00 },       3 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x10, 0x00, 0x01 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x26, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x0c, 0x00 },       3 },
  { STEP_SPI_READ,  0, 0, { 0xa8, 0x20, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x5d, 0x4d, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x51, 0x88, 0x01 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x04, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
};

static const CbProtoStep cb2000_rearm_table[] = {
  { STEP_GPIO_SET,  0x01, 0x01, { 0 }, 0 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x5d, 0x3d, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x51, 0xa8, 0x01 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x03, 0x00 },       3 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x38, 0x01, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x10, 0x60, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x3b, 0x14, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x3d, 0xff, 0x0f }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x26, 0x30, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x2f, 0xf6, 0xff }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
};

static const CbProtoStep cb2000_clear_irq_table[] = {
  { STEP_SPI_READ,  0, 0, { 0xa8, 0x08, 0x00 },       3 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 },
  { STEP_GPIO_SET,  0x07, 0x00, { 0 }, 0 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x03, 0x00, 0x00 }, 4 },
  { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x0d, 0x00 },       3 },
};

/* ============================================================
 *  3. Unified Scan-Cycle SSM (Rearm -> Finger Down -> Capture -> Finger Up)
 * ============================================================ */

static void start_scan_cycle_ssm (FpDevice *dev);

#define SC_INIT_REARM_START 0
#define SC_INIT_REARM_COUNT G_N_ELEMENTS (cb2000_rearm_table)
#define SC_ARM_START (SC_INIT_REARM_START + SC_INIT_REARM_COUNT)
#define SC_ARM_COUNT G_N_ELEMENTS (cb2000_arm_finger_table)
#define SC_POLL_DOWN (SC_ARM_START + SC_ARM_COUNT)
#define SC_POLL_DOWN_DELAY (SC_POLL_DOWN + 1)
#define SC_PRE_CAP_START (SC_POLL_DOWN_DELAY + 1)
#define SC_PRE_CAP_COUNT G_N_ELEMENTS (cb2000_pre_capture_table)
#define SC_CA_1403 (SC_PRE_CAP_START + SC_PRE_CAP_COUNT)
#define SC_CHUNK_OUT (SC_CA_1403 + 1)
#define SC_CHUNK_IN (SC_CHUNK_OUT + 1)
#define SC_POST_INIT (SC_CHUNK_IN + 1)
#define SC_READ_3E_1 (SC_POST_INIT + 1)
#define SC_READ_3E_2 (SC_READ_3E_1 + 1)
#define SC_CAP_STOP (SC_READ_3E_2 + 1)
#define SC_REARM_START (SC_CAP_STOP + 1)
#define SC_REARM_COUNT G_N_ELEMENTS (cb2000_rearm_table)
#define SC_FUP_ARM_START (SC_REARM_START + SC_REARM_COUNT)
#define SC_FUP_POLL_GPIO7 (SC_FUP_ARM_START + SC_ARM_COUNT)
#define SC_FUP_CLEAR_START (SC_FUP_POLL_GPIO7 + 1)
#define SC_FUP_CLEAR_COUNT G_N_ELEMENTS (cb2000_clear_irq_table)
#define SC_FUP_WAIT_DELAY (SC_FUP_CLEAR_START + SC_FUP_CLEAR_COUNT)
#define SC_FUP_DONE_STOP (SC_FUP_WAIT_DELAY + 1)
#define SC_NUM_STATES (SC_FUP_DONE_STOP + 1)

static void
complete_current_action (FpDevice *dev, GError *error)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);
  FpiDeviceAction action = fpi_device_get_current_action (dev);

  g_clear_pointer (&self->enroll_buf, g_free);

  if (action == FPI_DEVICE_ACTION_ENROLL)
    fpi_device_enroll_complete (dev, NULL, error);
  else if (action == FPI_DEVICE_ACTION_VERIFY)
    fpi_device_verify_complete (dev, error);
  else if (action == FPI_DEVICE_ACTION_IDENTIFY)
    fpi_device_identify_complete (dev, error);
}

static void
process_captured_frame (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);
  FpiDeviceAction action = fpi_device_get_current_action (dev);
  const guint8 *raw_pixels = self->rx_frame + 3;
  gint zeros = 0;
  gfloat std = cb2000_compute_std (raw_pixels, &zeros);
  gint zones = cb2000_popcount12 (self->zone_coverage);

  fp_info ("Captured 80x64 frame: coverage=0x%03x (%d/12 zones), std=%.1f, zeros=%d",
           self->zone_coverage, zones, std, zeros);

  if (zones < CB2000_MIN_ZONE_COUNT || zeros > CB2000_MAX_ZERO_PIXELS || std < CB2000_MIN_IMAGE_STD)
    {
      FpDeviceRetry retry_code = (zones < CB2000_MIN_ZONE_COUNT || zeros > CB2000_MAX_ZERO_PIXELS) ?
                                 FP_DEVICE_RETRY_CENTER_FINGER :
                                 FP_DEVICE_RETRY_TOO_SHORT;
      GError *retry = fpi_device_retry_new (retry_code);
      if (action == FPI_DEVICE_ACTION_ENROLL)
        fpi_device_enroll_progress (dev, self->enroll_stage, NULL, retry);
      else if (action == FPI_DEVICE_ACTION_VERIFY)
        fpi_device_verify_report (dev, FPI_MATCH_ERROR, NULL, retry);
      else if (action == FPI_DEVICE_ACTION_IDENTIFY)
        fpi_device_identify_report (dev, NULL, NULL, retry);
      return;
    }

  if (action == FPI_DEVICE_ACTION_ENROLL)
    {
      FpPrint *print = NULL;
      fpi_device_get_enroll_data (dev, &print);
      memcpy (self->enroll_buf + (gsize) self->enroll_stage * CB2000_RAW_PIXELS,
              raw_pixels, CB2000_RAW_PIXELS);
      self->enroll_stage++;
      fpi_device_enroll_progress (dev, self->enroll_stage, print, NULL);
    }
  else
    {
      gfloat probe_dog[CB2000_RAW_PIXELS];
      gfloat probe_hf[CB2000_RAW_PIXELS];
      cb2000_dual_band_normalize (raw_pixels, probe_dog, probe_hf);

      if (action == FPI_DEVICE_ACTION_VERIFY)
        {
          FpPrint *print = NULL;
          fpi_device_get_verify_data (dev, &print);
          gfloat score = cb2000_match_print (probe_dog, probe_hf, print);
          gboolean matched = (score >= CB2000_NCC_THRESHOLD);
          fp_info ("CB2000 Verify NCC score: %.3f (threshold=%.3f) -> %s",
                   score, CB2000_NCC_THRESHOLD, matched ? "MATCH" : "NO_MATCH");
          fpi_device_verify_report (dev,
                                    matched ? FPI_MATCH_SUCCESS : FPI_MATCH_FAIL,
                                    NULL, NULL);
        }
      else if (action == FPI_DEVICE_ACTION_IDENTIFY)
        {
          GPtrArray *prints = NULL;
          FpPrint *best_print = NULL;
          gfloat best_score = 0.0f;

          fpi_device_get_identify_data (dev, &prints);
          for (guint i = 0; prints && i < prints->len; i++)
            {
              FpPrint *p = g_ptr_array_index (prints, i);
              gfloat s = cb2000_match_print (probe_dog, probe_hf, p);
              if (s > best_score)
                {
                  best_score = s;
                  best_print = p;
                }
            }
          gboolean matched = (best_score >= CB2000_NCC_THRESHOLD);
          fp_info ("CB2000 Identify NCC score: %.3f (threshold=%.3f) -> %s",
                   best_score, CB2000_NCC_THRESHOLD, matched ? "MATCH" : "NO_MATCH");
          fpi_device_identify_report (dev, matched ? best_print : NULL, NULL, NULL);
        }
    }
}

static void
sc_poll_down_cb (FpDevice *dev, const guint8 *data, gsize len, gpointer user_data, GError *error)
{
  FpiSsm *ssm = user_data;
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  if (error)
    {
      fpi_ssm_mark_failed (ssm, error);
      return;
    }
  if (self->cancelling || fpi_device_action_is_cancelled (dev))
    {
      fpi_ssm_mark_completed (ssm);
      return;
    }

  if (len >= 2 && data[1] == 0x01)
    {
      fp_dbg ("Finger down detected (GPIO 7 = 0001)");
      fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_PRESENT, FP_FINGER_STATUS_NEEDED);
      fpi_ssm_jump_to_state (ssm, SC_PRE_CAP_START);
    }
  else
    {
      fpi_ssm_next_state (ssm); /* SC_POLL_DOWN_DELAY */
    }
}

static void
sc_chunk_in_cb (FpiUsbTransfer *transfer, FpDevice *dev, gpointer user_data, GError *error)
{
  FpiSsm *ssm = user_data;
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  if (error)
    {
      fpi_ssm_mark_failed (ssm, error);
      return;
    }

  if (self->rx_offset + transfer->actual_length <= sizeof (self->rx_frame))
    {
      memcpy (self->rx_frame + self->rx_offset, transfer->buffer, transfer->actual_length);
      self->rx_offset += transfer->actual_length;
    }

  self->chunk_idx++;
  if (self->chunk_idx < CB2000_NUM_CHUNKS)
    fpi_ssm_jump_to_state (ssm, SC_CHUNK_OUT);
  else
    fpi_ssm_next_state (ssm);
}

static void
sc_reg3e_cb (FpDevice *dev, const guint8 *data, gsize len, gpointer user_data, GError *error)
{
  FpiSsm *ssm = user_data;
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  if (error)
    {
      fpi_ssm_mark_failed (ssm, error);
      return;
    }
  if (len >= 4 && data[0] == 0xff)
    self->zone_coverage = (guint16) ((data[3] << 8) | data[2]);
  fpi_ssm_next_state (ssm);
}

static void
sc_poll_up_cb (FpDevice *dev, const guint8 *data, gsize len, gpointer user_data, GError *error)
{
  FpiSsm *ssm = user_data;
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  if (error)
    {
      fpi_ssm_mark_failed (ssm, error);
      return;
    }

  if (self->cancelling || fpi_device_action_is_cancelled (dev) || (len >= 2 && data[1] == 0x00))
    {
      fp_dbg ("Finger lifted (GPIO 7 = 0000)");
      fpi_ssm_jump_to_state (ssm, SC_FUP_DONE_STOP);
    }
  else
    {
      fpi_ssm_next_state (ssm);
    }
}

static void
scan_cycle_ssm_handler (FpiSsm *ssm, FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);
  gint state = fpi_ssm_get_cur_state (ssm);

  if (state < (gint) SC_ARM_START)
    {
      if (self->cancelling || fpi_device_action_is_cancelled (dev))
        {
          fpi_ssm_mark_completed (ssm);
          return;
        }
      cb2000_exec_step (dev, &cb2000_rearm_table[state - SC_INIT_REARM_START], ssm, NULL, NULL);
    }
  else if (state < (gint) SC_POLL_DOWN)
    {
      if (self->cancelling || fpi_device_action_is_cancelled (dev))
        {
          fpi_ssm_mark_completed (ssm);
          return;
        }
      cb2000_exec_step (dev, &cb2000_arm_finger_table[state - SC_ARM_START], ssm, NULL, NULL);
    }
  else if (state == (gint) SC_POLL_DOWN)
    {
      static const CbProtoStep poll_step = { STEP_GPIO_GET, 0x07, 0x00, { 0 }, 0 };
      cb2000_exec_step (dev, &poll_step, ssm, sc_poll_down_cb, ssm);
    }
  else if (state == (gint) SC_POLL_DOWN_DELAY)
    {
      fpi_ssm_jump_to_state_delayed (ssm, SC_POLL_DOWN, CB2000_POLL_INTERVAL_MS);
    }
  else if (state < (gint) SC_CA_1403)
    {
      cb2000_exec_step (dev, &cb2000_pre_capture_table[state - SC_PRE_CAP_START], ssm, NULL, NULL);
    }
  else if (state == (gint) SC_CA_1403)
    {
      self->rx_offset = 0;
      self->chunk_idx = 0;
      self->zone_coverage = 0;

      FpiUsbTransfer *trf = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_control (trf,
                                     G_USB_DEVICE_DIRECTION_HOST_TO_DEVICE,
                                     G_USB_DEVICE_REQUEST_TYPE_VENDOR,
                                     G_USB_DEVICE_RECIPIENT_DEVICE,
                                     CB2000_BREQ_CMD_SETUP,
                                     CB2000_WVAL_READ,
                                     CB2000_FRAME_XFER_LEN,
                                     0);
      trf->ssm = ssm;
      fpi_usb_transfer_submit (trf, CB2000_CTRL_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
    }
  else if (state == (gint) SC_CHUNK_OUT)
    {
      gsize tx_len = (self->chunk_idx == 0) ? CB2000_FIRST_CHUNK_SIZE : CB2000_CHUNK_SIZE;
      guint8 *tx_buf = g_malloc0 (tx_len);
      if (self->chunk_idx == 0)
        {
          tx_buf[0] = 0xa8;
          tx_buf[1] = 0x06;
          tx_buf[2] = 0x00;
        }
      FpiUsbTransfer *trf = fpi_usb_transfer_new (dev);
      trf->short_is_error = TRUE;
      trf->ssm = ssm;
      fpi_usb_transfer_fill_bulk_full (trf, CB2000_EP_CMD_OUT, tx_buf, tx_len, g_free);
      fpi_usb_transfer_submit (trf, CB2000_BULK_TIMEOUT, NULL, fpi_ssm_usb_transfer_cb, NULL);
    }
  else if (state == (gint) SC_CHUNK_IN)
    {
      FpiUsbTransfer *trf = fpi_usb_transfer_new (dev);
      fpi_usb_transfer_fill_bulk (trf, CB2000_EP_DATA_IN, CB2000_BUF_SIZE);
      fpi_usb_transfer_submit (trf, CB2000_BULK_TIMEOUT, NULL, sc_chunk_in_cb, ssm);
    }
  else if (state == (gint) SC_POST_INIT)
    {
      static const CbProtoStep post_init = { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x09, 0x00, 0x00 }, 4 };
      cb2000_exec_step (dev, &post_init, ssm, NULL, NULL);
    }
  else if (state == (gint) SC_READ_3E_1 || state == (gint) SC_READ_3E_2)
    {
      static const CbProtoStep read_3e = { STEP_SPI_READ, 0, 0, { 0xa8, 0x3e, 0x00, 0x00 }, 4 };
      cb2000_exec_step (dev, &read_3e, ssm, sc_reg3e_cb, ssm);
    }
  else if (state == (gint) SC_CAP_STOP)
    {
      static const CbProtoStep stop_cmd = { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x0d, 0x00 }, 3 };
      cb2000_exec_step (dev, &stop_cmd, ssm, NULL, NULL);
    }
  else if (state < (gint) SC_FUP_ARM_START)
    {
      if (state == (gint) SC_REARM_START)
        process_captured_frame (dev);
      cb2000_exec_step (dev, &cb2000_rearm_table[state - SC_REARM_START], ssm, NULL, NULL);
    }
  else if (state < (gint) SC_FUP_POLL_GPIO7)
    {
      cb2000_exec_step (dev, &cb2000_arm_finger_table[state - SC_FUP_ARM_START], ssm, NULL, NULL);
    }
  else if (state == (gint) SC_FUP_POLL_GPIO7)
    {
      static const CbProtoStep poll_step = { STEP_GPIO_GET, 0x07, 0x00, { 0 }, 0 };
      cb2000_exec_step (dev, &poll_step, ssm, sc_poll_up_cb, ssm);
    }
  else if (state < (gint) SC_FUP_WAIT_DELAY)
    {
      cb2000_exec_step (dev, &cb2000_clear_irq_table[state - SC_FUP_CLEAR_START], ssm, NULL, NULL);
    }
  else if (state == (gint) SC_FUP_WAIT_DELAY)
    {
      fpi_ssm_jump_to_state_delayed (ssm, SC_FUP_ARM_START, CB2000_POLL_INTERVAL_MS);
    }
  else if (state == (gint) SC_FUP_DONE_STOP)
    {
      static const CbProtoStep stop_cmd = { STEP_SPI_WRITE, 0, 0, { 0xa9, 0x0d, 0x00 }, 3 };
      cb2000_exec_step (dev, &stop_cmd, ssm, NULL, NULL);
    }
}

static void
scan_cycle_ssm_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);
  FpiDeviceAction action = fpi_device_get_current_action (dev);

  self->ssm = NULL;

  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NONE, FP_FINGER_STATUS_PRESENT);

  if (error)
    {
      complete_current_action (dev, error);
      return;
    }

  if (self->cancelling || fpi_device_action_is_cancelled (dev))
    {
      GError *cancel_err = NULL;
      g_cancellable_set_error_if_cancelled (fpi_device_get_cancellable (dev), &cancel_err);
      if (!cancel_err)
        cancel_err = g_error_new (G_IO_ERROR, G_IO_ERROR_CANCELLED, "Operation cancelled");
      complete_current_action (dev, cancel_err);
      return;
    }

  if (action == FPI_DEVICE_ACTION_ENROLL)
    {
      if (self->enroll_stage >= CB2000_ENROLL_STAGES)
        {
          FpPrint *print = NULL;
          fpi_device_get_enroll_data (dev, &print);
          fpi_print_set_type (print, FPI_PRINT_RAW);
          GVariant *data = g_variant_new_fixed_array (
            G_VARIANT_TYPE_BYTE,
            self->enroll_buf,
            (gsize) CB2000_TOTAL_TMPL_FRAMES * CB2000_RAW_PIXELS,
            1);
          g_object_set (print, "fpi-data", data, NULL);
          g_clear_pointer (&self->enroll_buf, g_free);
          fpi_device_enroll_complete (dev, g_object_ref (print), NULL);
          return;
        }

      /* Need more enroll stages */
      start_scan_cycle_ssm (dev);
      return;
    }

  if (action == FPI_DEVICE_ACTION_VERIFY)
    fpi_device_verify_complete (dev, NULL);
  else if (action == FPI_DEVICE_ACTION_IDENTIFY)
    fpi_device_identify_complete (dev, NULL);
}

static void
start_scan_cycle_ssm (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NEEDED, FP_FINGER_STATUS_NONE);
  self->ssm = fpi_ssm_new (dev, scan_cycle_ssm_handler, SC_NUM_STATES);
  fpi_ssm_start (self->ssm, scan_cycle_ssm_done);
}

/* ============================================================
 *  4. FpDevice Callbacks (Open, Close, Enroll, Verify, Identify, Cancel)
 * ============================================================ */

static void
init_ssm_handler (FpiSsm *ssm, FpDevice *dev)
{
  gint state = fpi_ssm_get_cur_state (ssm);

  if (state >= (gint) G_N_ELEMENTS (cb2000_init_table))
    {
      fpi_ssm_mark_completed (ssm);
      return;
    }
  cb2000_exec_step (dev, &cb2000_init_table[state], ssm, NULL, NULL);
}

static void
dev_open_done (FpiSsm *ssm, FpDevice *dev, GError *error)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  self->ssm = NULL;
  if (error)
    g_usb_device_release_interface (fpi_device_get_usb_device (dev), 0, 0, NULL);
  fpi_device_open_complete (dev, error);
}

static void
dev_open (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);
  GError *error = NULL;

  if (!g_usb_device_claim_interface (fpi_device_get_usb_device (dev), 0, 0, &error))
    {
      fpi_device_open_complete (dev, error);
      return;
    }

  self->ssm = fpi_ssm_new (dev, init_ssm_handler, G_N_ELEMENTS (cb2000_init_table));
  fpi_ssm_start (self->ssm, dev_open_done);
}

static void
dev_close (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);
  GError *error = NULL;

  g_clear_pointer (&self->enroll_buf, g_free);
  g_usb_device_release_interface (fpi_device_get_usb_device (dev), 0, 0, &error);
  fpi_device_close_complete (dev, error);
}

static void
dev_enroll (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  self->cancelling   = FALSE;
  self->enroll_stage = 0;
  g_clear_pointer (&self->enroll_buf, g_free);
  self->enroll_buf   = g_malloc0 ((gsize) CB2000_TOTAL_TMPL_FRAMES * CB2000_RAW_PIXELS);
  start_scan_cycle_ssm (dev);
}

static void
dev_verify (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  self->cancelling = FALSE;
  start_scan_cycle_ssm (dev);
}

static void
dev_identify (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  self->cancelling = FALSE;
  start_scan_cycle_ssm (dev);
}

static void
dev_cancel (FpDevice *dev)
{
  FpiDeviceCanvasBio2000 *self = FPI_DEVICE_CANVASBIO2000 (dev);

  self->cancelling = TRUE;
}

static void
fpi_device_canvasbio2000_init (FpiDeviceCanvasBio2000 *self)
{
  self->cancelling   = FALSE;
  self->enroll_buf   = NULL;
  self->enroll_stage = 0;
}

static void
fpi_device_canvasbio2000_class_init (FpiDeviceCanvasBio2000Class *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);

  dev_class->id               = "canvasbio2000";
  dev_class->full_name        = "Canvas Bio CB2000 Fingerprint Sensor";
  dev_class->type             = FP_DEVICE_TYPE_USB;
  dev_class->id_table         = cb2000_id_table;
  dev_class->scan_type        = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = CB2000_ENROLL_STAGES;
  dev_class->features         = FP_DEVICE_FEATURE_VERIFY | FP_DEVICE_FEATURE_IDENTIFY;

  dev_class->open             = dev_open;
  dev_class->close            = dev_close;
  dev_class->enroll           = dev_enroll;
  dev_class->verify           = dev_verify;
  dev_class->identify         = dev_identify;
  dev_class->cancel           = dev_cancel;
}
