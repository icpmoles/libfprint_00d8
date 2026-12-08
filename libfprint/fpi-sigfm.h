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

#pragma once

#include <glib.h>

G_BEGIN_DECLS

#define FPI_SIGFM_MAX_KEYPOINTS 120
#define FPI_SIGFM_MIN_KEYPOINTS 10

typedef struct
{
  gint16  x;
  gint16  y;
  gfloat  angle;
  guint64 desc[4];
} FpiSigfmKeypoint;

typedef struct
{
  guint16          count;
  FpiSigfmKeypoint kps[FPI_SIGFM_MAX_KEYPOINTS];
} FpiSigfmFrame;

gboolean       fpi_sigfm_check_placement (const guint8 *pixels,
                                          gint          width,
                                          gint          height,
                                          gfloat       *out_coverage,
                                          gfloat       *out_center_x);

FpiSigfmFrame *fpi_sigfm_extract (const guint8 *pixels,
                                  gint          width,
                                  gint          height);

FpiSigfmFrame *fpi_sigfm_frame_copy (const FpiSigfmFrame *frame);
void           fpi_sigfm_frame_free (FpiSigfmFrame *frame);
gboolean       fpi_sigfm_frame_equal (const FpiSigfmFrame *a,
                                      const FpiSigfmFrame *b);

gint           fpi_sigfm_match (const FpiSigfmFrame *probe,
                                const FpiSigfmFrame *enrolled);

GBytes        *fpi_sigfm_frame_serialize (const FpiSigfmFrame *frame);
FpiSigfmFrame *fpi_sigfm_frame_deserialize (const guint8 *data,
                                            gsize         len);

G_DEFINE_AUTOPTR_CLEANUP_FUNC (FpiSigfmFrame, fpi_sigfm_frame_free)

G_END_DECLS
