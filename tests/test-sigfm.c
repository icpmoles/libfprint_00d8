/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Unit tests for pure-C SIGFM matcher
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

#include "drivers_api.h"
#include "fpi-sigfm.h"

#include <math.h>

static guint32
lcg32 (guint32 *state)
{
  *state = *state * 1664525u + 1013904223u;
  return *state;
}

static void
generate_pattern (guint8 *buf, gint w, gint h, gboolean pattern_b, gint shift_x, gint shift_y, guint32 seed)
{
  guint32 rng = seed;

  for (gint y = 0; y < h; y++)
    {
      for (gint x = 0; x < w; x++)
        {
          if (x < 40)
            {
              buf[y * w + x] = 255;
              continue;
            }

          gfloat sx = (gfloat) (x - shift_x);
          gfloat sy = (gfloat) (y - shift_y);
          gfloat v;

          if (!pattern_b)
            {
              gfloat phase = 0.65f * sy + 2.2f * sinf (0.09f * sx) + 1.4f * cosf (0.14f * sx + 0.08f * sy);
              gfloat ridge = sinf (phase);
              gfloat blobs = sinf (0.28f * sx) * cosf (0.27f * sy);
              v = 135.0f + 55.0f * ridge + 30.0f * blobs;
            }
          else
            {
              gfloat phase = 0.58f * sx - 0.35f * sy + 2.4f * cosf (0.11f * sy);
              gfloat ridge = cosf (phase);
              gfloat blobs = cosf (0.25f * sx + 0.13f * sy) * sinf (0.29f * sy);
              v = 135.0f + 55.0f * ridge + 30.0f * blobs;
            }

          if (seed != 0)
            {
              gint n = (gint) (lcg32 (&rng) % 17) - 8;
              v += (gfloat) n;
            }

          buf[y * w + x] = (guint8) CLAMP ((gint) lroundf (v), 30, 235);
        }
    }
}

static void
test_sigfm_extract_match_and_serialize (void)
{
  const gint w = 176;
  const gint h = 64;
  g_autofree guint8 *img_a = g_malloc (w * h);
  g_autofree guint8 *img_a_shifted = g_malloc (w * h);
  g_autofree guint8 *img_b = g_malloc (w * h);

  generate_pattern (img_a, w, h, FALSE, 0, 0, 0);
  generate_pattern (img_a_shifted, w, h, FALSE, 5, 3, 12345);
  generate_pattern (img_b, w, h, TRUE, 0, 0, 0);

  g_autoptr(FpiSigfmFrame) frame_a = fpi_sigfm_extract (img_a, w, h);
  g_autoptr(FpiSigfmFrame) frame_a_shifted = fpi_sigfm_extract (img_a_shifted, w, h);
  g_autoptr(FpiSigfmFrame) frame_b = fpi_sigfm_extract (img_b, w, h);

  g_assert_nonnull (frame_a);
  g_assert_nonnull (frame_a_shifted);
  g_assert_nonnull (frame_b);
  g_assert_cmpuint (frame_a->count, >=, FPI_SIGFM_MIN_KEYPOINTS);
  g_assert_cmpuint (frame_a_shifted->count, >=, FPI_SIGFM_MIN_KEYPOINTS);
  g_assert_cmpuint (frame_b->count, >=, FPI_SIGFM_MIN_KEYPOINTS);

  g_autoptr(GBytes) serialized = fpi_sigfm_frame_serialize (frame_a);
  g_assert_nonnull (serialized);
  gsize slen = 0;
  const guint8 *sdata = g_bytes_get_data (serialized, &slen);
  g_autoptr(FpiSigfmFrame) roundtrip = fpi_sigfm_frame_deserialize (sdata, slen);
  g_assert_nonnull (roundtrip);
  g_assert_true (fpi_sigfm_frame_equal (frame_a, roundtrip));

  gint same_score = fpi_sigfm_match (frame_a_shifted, roundtrip);
  gint diff_score = fpi_sigfm_match (frame_b, roundtrip);
  g_test_message ("SIGFM same_score=%d, diff_score=%d", same_score, diff_score);
  g_assert_cmpint (same_score, >=, 7);
  g_assert_cmpint (diff_score, <, 7);
  g_assert_cmpint (fpi_sigfm_match (frame_a, roundtrip), >=, 22);

  gfloat cov = 0.0f, cx = 0.0f;
  g_assert_true (fpi_sigfm_check_placement (img_a, w, h, &cov, &cx));
  g_assert_cmpfloat (cov, >=, 0.45f);

  g_autofree guint8 *img_edge = g_memdup2 (img_a, w * h);
  for (gint y = 0; y < h; y++)
    for (gint x = 0; x < 130; x++)
      img_edge[y * w + x] = 255;
  g_assert_false (fpi_sigfm_check_placement (img_edge, w, h, &cov, &cx));
}

int
main (int argc, char *argv[])
{
  g_test_init (&argc, &argv, NULL);
  g_test_add_func ("/sigfm/extract-match-serialize", test_sigfm_extract_match_and_serialize);
  return g_test_run ();
}
