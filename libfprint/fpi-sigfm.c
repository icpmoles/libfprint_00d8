/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * SIGFM (local-feature + rigid 2D geometric consensus) matcher for small sensors
 * Copyright (C) 2026 Denis Yakovlev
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

#include "fpi-sigfm.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SIGFM_BORDER_MARGIN 11
#define SIGFM_FG_THRESHOLD 245
#define SIGFM_FG_ERODE_R 4
#define SIGFM_NORM_R 7
#define SIGFM_CORNER_THRESH 100.0f
#define SIGFM_BRIEF_BITS 256
#define SIGFM_BRIEF_MAX_DIST 62
#define SIGFM_INLIER_DIST_SQ 9.0f
#define SIGFM_MAX_ROT_RAD 0.62f
#define SIGFM_SERIAL_MAGIC "SFM2"
#define SIGFM_SERIAL_HDR_LEN 8
#define SIGFM_SERIAL_KP_LEN 40

typedef struct
{
  gfloat x1, y1, x2, y2;
} BriefPair;

typedef struct
{
  gfloat response;
  gint16 x;
  gint16 y;
} KeypointCandidate;

typedef struct
{
  guint16 p_idx;
  guint16 q_idx;
} TentativeMatch;

static BriefPair brief_pairs[SIGFM_BRIEF_BITS];
static gsize brief_pairs_init = 0;

static guint64
xorshift64 (guint64 *state)
{
  guint64 x = *state;

  x ^= x << 13;
  x ^= x >> 7;
  x ^= x << 17;
  *state = x;
  return x;
}

static gfloat
rand_uniform (guint64 *state)
{
  return (gfloat) ((xorshift64 (state) >> 11) * (1.0 / 9007199254740992.0));
}

static gfloat
rand_gauss (guint64 *state, gfloat sigma)
{
  gfloat u1 = rand_uniform (state);
  gfloat u2 = rand_uniform (state);

  if (u1 < 1e-7f)
    u1 = 1e-7f;
  return sigma * sqrtf (-2.0f * logf (u1)) * cosf (2.0f * (gfloat) G_PI * u2);
}

static void
ensure_brief_pairs (void)
{
  if (g_once_init_enter (&brief_pairs_init))
    {
      guint64 rng = G_GUINT64_CONSTANT (0x516F12349E3779B9);
      gint count = 0;

      while (count < SIGFM_BRIEF_BITS)
        {
          gfloat x1 = rand_gauss (&rng, 4.0f);
          gfloat y1 = rand_gauss (&rng, 4.0f);
          gfloat x2 = rand_gauss (&rng, 4.0f);
          gfloat y2 = rand_gauss (&rng, 4.0f);

          if (x1 * x1 + y1 * y1 <= 100.0f &&
              x2 * x2 + y2 * y2 <= 100.0f &&
              (x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) >= 4.0f)
            {
              brief_pairs[count].x1 = x1;
              brief_pairs[count].y1 = y1;
              brief_pairs[count].x2 = x2;
              brief_pairs[count].y2 = y2;
              count++;
            }
        }
      g_once_init_leave (&brief_pairs_init, 1);
    }
}

static void
blur3x3 (const gfloat *src, gfloat *dst, gint w, gint h)
{
  for (gint y = 0; y < h; y++)
    {
      gint ym = y > 0 ? y - 1 : 0;
      gint yp = y < h - 1 ? y + 1 : h - 1;

      for (gint x = 0; x < w; x++)
        {
          gint xm = x > 0 ? x - 1 : 0;
          gint xp = x < w - 1 ? x + 1 : w - 1;

          dst[y * w + x] =
            (src[ym * w + xm] + 2.0f * src[ym * w + x] + src[ym * w + xp] +
             2.0f * src[y * w + xm] + 4.0f * src[y * w + x] + 2.0f * src[y * w + xp] +
             src[yp * w + xm] + 2.0f * src[yp * w + x] + src[yp * w + xp]) *
            (1.0f / 16.0f);
        }
    }
}

static void
local_normalize (const gfloat *src, gfloat *dst, gint w, gint h)
{
  gint w1 = w + 1;
  gsize ii_len = (gsize) (w + 1) * (gsize) (h + 1);
  g_autofree gdouble *ii = g_new0 (gdouble, ii_len);
  g_autofree gdouble *ii2 = g_new0 (gdouble, ii_len);

  for (gint y = 0; y < h; y++)
    {
      gdouble rs = 0.0;
      gdouble rs2 = 0.0;

      for (gint x = 0; x < w; x++)
        {
          gdouble v = (gdouble) src[y * w + x];
          rs += v;
          rs2 += v * v;
          ii[(y + 1) * w1 + (x + 1)] = ii[y * w1 + (x + 1)] + rs;
          ii2[(y + 1) * w1 + (x + 1)] = ii2[y * w1 + (x + 1)] + rs2;
        }
    }

  for (gint y = 0; y < h; y++)
    {
      gint y0 = MAX (0, y - SIGFM_NORM_R);
      gint y1 = MIN (h, y + SIGFM_NORM_R + 1);

      for (gint x = 0; x < w; x++)
        {
          gint x0 = MAX (0, x - SIGFM_NORM_R);
          gint x1 = MIN (w, x + SIGFM_NORM_R + 1);
          gdouble area = (gdouble) ((y1 - y0) * (x1 - x0));
          gdouble s = ii[y1 * w1 + x1] - ii[y0 * w1 + x1] -
                      ii[y1 * w1 + x0] + ii[y0 * w1 + x0];
          gdouble s2 = ii2[y1 * w1 + x1] - ii2[y0 * w1 + x1] -
                       ii2[y1 * w1 + x0] + ii2[y0 * w1 + x0];
          gdouble mu = s / area;
          gdouble var = s2 / area - mu * mu;
          gdouble sd = var > 0.0 ? sqrt (var) : 0.0;

          if (sd < 6.0)
            {
              dst[y * w + x] = 128.0f;
            }
          else
            {
              gdouble z = ((gdouble) src[y * w + x] - mu) / sd;
              if (z < -2.5)
                z = -2.5;
              else if (z > 2.5)
                z = 2.5;
              dst[y * w + x] = (gfloat) ((z + 2.5) * (255.0 / 5.0));
            }
        }
    }
}

static int
cmp_candidate_desc (const void *a, const void *b)
{
  const KeypointCandidate *ca = a;
  const KeypointCandidate *cb = b;

  if (cb->response > ca->response)
    return 1;
  if (cb->response < ca->response)
    return -1;
  return 0;
}

gboolean
fpi_sigfm_check_placement (const guint8 *pixels,
                           gint          width,
                           gint          height,
                           gfloat       *out_coverage,
                           gfloat       *out_center_x)
{
  if (!pixels || width <= 0 || height <= 0)
    {
      if (out_coverage)
        *out_coverage = 0.0f;
      if (out_center_x)
        *out_center_x = 0.0f;
      return FALSE;
    }

  gsize fg_count = 0;
  gdouble sum_x = 0.0;

  for (gint y = 0; y < height; y++)
    {
      for (gint x = 0; x < width; x++)
        {
          if (pixels[y * width + x] < SIGFM_FG_THRESHOLD)
            {
              fg_count++;
              sum_x += (gdouble) x;
            }
        }
    }

  gfloat coverage = (gfloat) fg_count / (gfloat) ((gsize) width * (gsize) height);
  gfloat center_x = fg_count > 0 ? (gfloat) (sum_x / ((gdouble) fg_count * (gdouble) width)) : 0.0f;

  if (out_coverage)
    *out_coverage = coverage;
  if (out_center_x)
    *out_center_x = center_x;

  return coverage >= 0.45f && center_x >= 0.25f && center_x <= 0.75f;
}

FpiSigfmFrame *
fpi_sigfm_extract (const guint8 *pixels,
                   gint          width,
                   gint          height)
{
  if (!pixels || width < 32 || height < 32)
    return NULL;

  ensure_brief_pairs ();

  gsize npix = (gsize) width * (gsize) height;
  g_autofree guint8 *valid = g_new0 (guint8, npix);
  g_autofree gfloat *raw_f = g_new (gfloat, npix);
  g_autofree gfloat *sm = g_new (gfloat, npix);
  g_autofree gfloat *norm_raw = g_new (gfloat, npix);
  g_autofree gfloat *norm = g_new (gfloat, npix);
  g_autofree gfloat *gx = g_new0 (gfloat, npix);
  g_autofree gfloat *gy = g_new0 (gfloat, npix);
  g_autofree gfloat *resp = g_new0 (gfloat, npix);

  for (gsize i = 0; i < npix; i++)
    raw_f[i] = (gfloat) pixels[i];

  for (gint y = SIGFM_BORDER_MARGIN; y < height - SIGFM_BORDER_MARGIN; y++)
    {
      for (gint x = SIGFM_BORDER_MARGIN; x < width - SIGFM_BORDER_MARGIN; x++)
        {
          gboolean ok = TRUE;
          for (gint dy = -SIGFM_FG_ERODE_R; dy <= SIGFM_FG_ERODE_R && ok; dy++)
            for (gint dx = -SIGFM_FG_ERODE_R; dx <= SIGFM_FG_ERODE_R; dx++)
              if (pixels[(y + dy) * width + (x + dx)] >= SIGFM_FG_THRESHOLD)
                {
                  ok = FALSE;
                  break;
                }
          valid[y * width + x] = ok ? 1 : 0;
        }
    }

  blur3x3 (raw_f, sm, width, height);
  local_normalize (sm, norm_raw, width, height);
  blur3x3 (norm_raw, norm, width, height);

  for (gint y = 1; y < height - 1; y++)
    {
      for (gint x = 1; x < width - 1; x++)
        {
          gx[y * width + x] = 0.5f * (norm[y * width + x + 1] - norm[y * width + x - 1]);
          gy[y * width + x] = 0.5f * (norm[(y + 1) * width + x] - norm[(y - 1) * width + x]);
        }
    }

  for (gint y = SIGFM_BORDER_MARGIN; y < height - SIGFM_BORDER_MARGIN; y++)
    {
      for (gint x = SIGFM_BORDER_MARGIN; x < width - SIGFM_BORDER_MARGIN; x++)
        {
          if (!valid[y * width + x])
            continue;

          gfloat sxx = 0.0f, syy = 0.0f, sxy = 0.0f;
          for (gint dy = -2; dy <= 2; dy++)
            {
              for (gint dx = -2; dx <= 2; dx++)
                {
                  gfloat ix = gx[(y + dy) * width + (x + dx)];
                  gfloat iy = gy[(y + dy) * width + (x + dx)];
                  sxx += ix * ix;
                  syy += iy * iy;
                  sxy += ix * iy;
                }
            }
          gfloat tr = sxx + syy;
          gfloat det = sxx * syy - sxy * sxy;
          gfloat disc = 0.25f * tr * tr - det;
          resp[y * width + x] = 0.5f * tr - (disc > 0.0f ? sqrtf (disc) : 0.0f);
        }
    }

  GArray *cands = g_array_new (FALSE, FALSE, sizeof (KeypointCandidate));
  for (gint y = SIGFM_BORDER_MARGIN; y < height - SIGFM_BORDER_MARGIN; y++)
    {
      for (gint x = SIGFM_BORDER_MARGIN; x < width - SIGFM_BORDER_MARGIN; x++)
        {
          gfloat r = resp[y * width + x];
          if (r < SIGFM_CORNER_THRESH)
            continue;

          gboolean is_max = TRUE;
          for (gint dy = -2; dy <= 2 && is_max; dy++)
            for (gint dx = -2; dx <= 2; dx++)
              if (resp[(y + dy) * width + (x + dx)] > r)
                {
                  is_max = FALSE;
                  break;
                }

          if (is_max)
            {
              KeypointCandidate c = { .response = r, .x = (gint16) x, .y = (gint16) y };
              g_array_append_val (cands, c);
            }
        }
    }

  if (cands->len < FPI_SIGFM_MIN_KEYPOINTS)
    {
      g_array_free (cands, TRUE);
      return NULL;
    }

  qsort (cands->data, cands->len, sizeof (KeypointCandidate), cmp_candidate_desc);

  guint16 n_keep = (guint16) MIN (cands->len, (guint) FPI_SIGFM_MAX_KEYPOINTS);
  FpiSigfmFrame *frame = g_new0 (FpiSigfmFrame, 1);
  frame->count = n_keep;

  for (guint16 i = 0; i < n_keep; i++)
    {
      KeypointCandidate *cand = &g_array_index (cands, KeypointCandidate, i);
      FpiSigfmKeypoint *kp = &frame->kps[i];
      gint x = cand->x;
      gint y = cand->y;

      kp->x = cand->x;
      kp->y = cand->y;
      kp->angle = 0.0f;

      for (gint b = 0; b < SIGFM_BRIEF_BITS; b++)
        {
          gint rx1 = (gint) lroundf ((gfloat) x + brief_pairs[b].x1);
          gint ry1 = (gint) lroundf ((gfloat) y + brief_pairs[b].y1);
          gint rx2 = (gint) lroundf ((gfloat) x + brief_pairs[b].x2);
          gint ry2 = (gint) lroundf ((gfloat) y + brief_pairs[b].y2);

          rx1 = CLAMP (rx1, 0, width - 1);
          ry1 = CLAMP (ry1, 0, height - 1);
          rx2 = CLAMP (rx2, 0, width - 1);
          ry2 = CLAMP (ry2, 0, height - 1);

          if (norm[ry1 * width + rx1] < norm[ry2 * width + rx2])
            kp->desc[b >> 6] |= G_GUINT64_CONSTANT (1) << (b & 63);
        }
    }

  g_array_free (cands, TRUE);
  return frame;
}

FpiSigfmFrame *
fpi_sigfm_frame_copy (const FpiSigfmFrame *frame)
{
  if (!frame)
    return NULL;

  return g_memdup2 (frame, sizeof (FpiSigfmFrame));
}

void
fpi_sigfm_frame_free (FpiSigfmFrame *frame)
{
  g_free (frame);
}

gboolean
fpi_sigfm_frame_equal (const FpiSigfmFrame *a,
                       const FpiSigfmFrame *b)
{
  if (a == b)
    return TRUE;
  if (!a || !b || a->count != b->count || a->count > FPI_SIGFM_MAX_KEYPOINTS)
    return FALSE;

  for (guint16 i = 0; i < a->count; i++)
    {
      if (a->kps[i].x != b->kps[i].x ||
          a->kps[i].y != b->kps[i].y ||
          memcmp (&a->kps[i].angle, &b->kps[i].angle, sizeof (gfloat)) != 0 ||
          memcmp (a->kps[i].desc, b->kps[i].desc, sizeof (a->kps[i].desc)) != 0)
        return FALSE;
    }
  return TRUE;
}

static inline gint
hamming256 (const guint64 a[4], const guint64 b[4])
{
  return __builtin_popcountll (a[0] ^ b[0]) +
         __builtin_popcountll (a[1] ^ b[1]) +
         __builtin_popcountll (a[2] ^ b[2]) +
         __builtin_popcountll (a[3] ^ b[3]);
}

gint
fpi_sigfm_match (const FpiSigfmFrame *probe,
                 const FpiSigfmFrame *enrolled)
{
  if (!probe || !enrolled ||
      probe->count < FPI_SIGFM_MIN_KEYPOINTS ||
      enrolled->count < FPI_SIGFM_MIN_KEYPOINTS ||
      probe->count > FPI_SIGFM_MAX_KEYPOINTS ||
      enrolled->count > FPI_SIGFM_MAX_KEYPOINTS)
    return 0;

  TentativeMatch matches[FPI_SIGFM_MAX_KEYPOINTS];
  guint16 n_matches = 0;
  gint p_best_d[FPI_SIGFM_MAX_KEYPOINTS];
  guint16 p_best_j[FPI_SIGFM_MAX_KEYPOINTS];
  gint q_best_d[FPI_SIGFM_MAX_KEYPOINTS];
  guint16 q_best_i[FPI_SIGFM_MAX_KEYPOINTS];

  for (guint16 i = 0; i < probe->count; i++)
    {
      p_best_d[i] = 999;
      p_best_j[i] = 0;
    }
  for (guint16 j = 0; j < enrolled->count; j++)
    {
      q_best_d[j] = 999;
      q_best_i[j] = 0;
    }

  for (guint16 i = 0; i < probe->count; i++)
    {
      for (guint16 j = 0; j < enrolled->count; j++)
        {
          gint d = hamming256 (probe->kps[i].desc, enrolled->kps[j].desc);
          if (d < p_best_d[i])
            {
              p_best_d[i] = d;
              p_best_j[i] = j;
            }
          if (d < q_best_d[j])
            {
              q_best_d[j] = d;
              q_best_i[j] = i;
            }
        }
    }

  for (guint16 i = 0; i < probe->count; i++)
    {
      guint16 j = p_best_j[i];
      if (p_best_d[i] <= SIGFM_BRIEF_MAX_DIST && q_best_i[j] == i)
        {
          matches[n_matches].p_idx = i;
          matches[n_matches].q_idx = j;
          n_matches++;
        }
    }

  if (n_matches < 2)
    return 0;

  gint best_inliers = 0;

  for (guint16 i = 0; i < n_matches; i++)
    {
      const FpiSigfmKeypoint *pa = &probe->kps[matches[i].p_idx];
      const FpiSigfmKeypoint *qa = &enrolled->kps[matches[i].q_idx];

      for (guint16 j = i + 1; j < n_matches; j++)
        {
          if (matches[i].p_idx == matches[j].p_idx ||
              matches[i].q_idx == matches[j].q_idx)
            continue;

          const FpiSigfmKeypoint *pb = &probe->kps[matches[j].p_idx];
          const FpiSigfmKeypoint *qb = &enrolled->kps[matches[j].q_idx];

          gfloat dx1 = (gfloat) (pb->x - pa->x);
          gfloat dy1 = (gfloat) (pb->y - pa->y);
          gfloat dx2 = (gfloat) (qb->x - qa->x);
          gfloat dy2 = (gfloat) (qb->y - qa->y);

          gfloat l1 = hypotf (dx1, dy1);
          gfloat l2 = hypotf (dx2, dy2);
          if (l1 < 8.0f || l2 < 8.0f)
            continue;

          gfloat lmax = l1 > l2 ? l1 : l2;
          gfloat tol = 0.10f * lmax;
          if (tol < 2.0f)
            tol = 2.0f;
          if (fabsf (l1 - l2) > tol)
            continue;

          gfloat dth = atan2f (dx1 * dy2 - dy1 * dx2, dx1 * dx2 + dy1 * dy2);
          if (fabsf (dth) > SIGFM_MAX_ROT_RAD)
            continue;

          gfloat c = cosf (dth);
          gfloat s = sinf (dth);
          gfloat tx = (gfloat) qa->x - (c * (gfloat) pa->x - s * (gfloat) pa->y);
          gfloat ty = (gfloat) qa->y - (s * (gfloat) pa->x + c * (gfloat) pa->y);

          gboolean used_p[FPI_SIGFM_MAX_KEYPOINTS] = { FALSE };
          gboolean used_q[FPI_SIGFM_MAX_KEYPOINTS] = { FALSE };
          gint inliers = 0;

          for (guint16 k = 0; k < n_matches; k++)
            {
              guint16 pi = matches[k].p_idx;
              guint16 qi = matches[k].q_idx;
              if (used_p[pi] || used_q[qi])
                continue;

              const FpiSigfmKeypoint *pk = &probe->kps[pi];
              const FpiSigfmKeypoint *qk = &enrolled->kps[qi];

              gfloat px = c * (gfloat) pk->x - s * (gfloat) pk->y + tx;
              gfloat py = s * (gfloat) pk->x + c * (gfloat) pk->y + ty;
              gfloat ex = px - (gfloat) qk->x;
              gfloat ey = py - (gfloat) qk->y;

              if (ex * ex + ey * ey <= SIGFM_INLIER_DIST_SQ)
                {
                  used_p[pi] = TRUE;
                  used_q[qi] = TRUE;
                  inliers++;
                }
            }

          if (inliers > best_inliers)
            best_inliers = inliers;
        }
    }

  return best_inliers;
}

GBytes *
fpi_sigfm_frame_serialize (const FpiSigfmFrame *frame)
{
  g_return_val_if_fail (frame != NULL, NULL);
  g_return_val_if_fail (frame->count <= FPI_SIGFM_MAX_KEYPOINTS, NULL);

  gsize total = SIGFM_SERIAL_HDR_LEN + (gsize) frame->count * SIGFM_SERIAL_KP_LEN;
  guint8 *buf = g_malloc (total);

  memcpy (buf, SIGFM_SERIAL_MAGIC, 4);
  guint16 cnt_le = GUINT16_TO_LE (frame->count);
  guint16 zero = 0;
  memcpy (buf + 4, &cnt_le, 2);
  memcpy (buf + 6, &zero, 2);

  for (guint16 i = 0; i < frame->count; i++)
    {
      guint8 *p = buf + SIGFM_SERIAL_HDR_LEN + (gsize) i * SIGFM_SERIAL_KP_LEN;
      guint16 x_le = GUINT16_TO_LE ((guint16) frame->kps[i].x);
      guint16 y_le = GUINT16_TO_LE ((guint16) frame->kps[i].y);
      guint32 ang_bits = 0;
      memcpy (&ang_bits, &frame->kps[i].angle, 4);
      guint32 ang_le = GUINT32_TO_LE (ang_bits);

      memcpy (p + 0, &x_le, 2);
      memcpy (p + 2, &y_le, 2);
      memcpy (p + 4, &ang_le, 4);
      for (gint d = 0; d < 4; d++)
        {
          guint64 d_le = GUINT64_TO_LE (frame->kps[i].desc[d]);
          memcpy (p + 8 + d * 8, &d_le, 8);
        }
    }

  return g_bytes_new_take (buf, total);
}

FpiSigfmFrame *
fpi_sigfm_frame_deserialize (const guint8 *data,
                             gsize         len)
{
  if (!data || len < SIGFM_SERIAL_HDR_LEN)
    return NULL;
  if (memcmp (data, SIGFM_SERIAL_MAGIC, 4) != 0)
    return NULL;

  guint16 cnt_le = 0;
  memcpy (&cnt_le, data + 4, 2);
  guint16 count = GUINT16_FROM_LE (cnt_le);
  if (count > FPI_SIGFM_MAX_KEYPOINTS)
    return NULL;

  gsize expected = SIGFM_SERIAL_HDR_LEN + (gsize) count * SIGFM_SERIAL_KP_LEN;
  if (len != expected)
    return NULL;

  FpiSigfmFrame *frame = g_new0 (FpiSigfmFrame, 1);
  frame->count = count;

  for (guint16 i = 0; i < count; i++)
    {
      const guint8 *p = data + SIGFM_SERIAL_HDR_LEN + (gsize) i * SIGFM_SERIAL_KP_LEN;
      guint16 x_le = 0, y_le = 0;
      guint32 ang_le = 0;

      memcpy (&x_le, p + 0, 2);
      memcpy (&y_le, p + 2, 2);
      memcpy (&ang_le, p + 4, 4);

      frame->kps[i].x = (gint16) GUINT16_FROM_LE (x_le);
      frame->kps[i].y = (gint16) GUINT16_FROM_LE (y_le);
      guint32 ang_bits = GUINT32_FROM_LE (ang_le);
      memcpy (&frame->kps[i].angle, &ang_bits, 4);

      for (gint d = 0; d < 4; d++)
        {
          guint64 d_le = 0;
          memcpy (&d_le, p + 8 + d * 8, 8);
          frame->kps[i].desc[d] = GUINT64_FROM_LE (d_le);
        }
    }

  return frame;
}
