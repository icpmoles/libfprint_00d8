/*
 * FPrint Image - Private APIs
 * Copyright (C) 2007 Daniel Drake <dsd@gentoo.org>
 * Copyright (C) 2019 Benjamin Berg <bberg@redhat.com>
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

#define FP_COMPONENT "image"

#include "fpi-image.h"
#include "fpi-log.h"

#include <nbis.h>
#include <config.h>

#ifdef HAVE_PIXMAN
#include <pixman.h>
#endif

#ifdef HAVE_SIGFM
#include "sigfm/sigfm.h"

/* Fewer keypoints than this means the image is too poor to match on. */
#define SIGFM_MIN_KEYPOINTS 25
#endif

/**
 * SECTION: fpi-image
 * @title: Internal FpImage
 * @short_description: Internal image handling routines
 *
 * Internal image handling routines. See #FpImage for public routines.
 */

/**
 * fpi_std_sq_dev:
 * @buf: buffer (usually bitmap, one byte per pixel)
 * @size: size of @buffer
 *
 * Calculates the squared standard deviation of the individual
 * pixels in the buffer, as per the following formula:
 * |[<!-- -->
 *    mean = sum (buf[0..size]) / size
 *    sq_dev = sum ((buf[0.size] - mean) ^ 2)
 * ]|
 * This function is usually used to determine whether image
 * is empty.
 *
 * Returns: the squared standard deviation for @buffer
 */
gint
fpi_std_sq_dev (const guint8 *buf,
                gint          size)
{
  guint64 res = 0, mean = 0;
  gint i;

  for (i = 0; i < size; i++)
    mean += buf[i];

  mean /= size;

  for (i = 0; i < size; i++)
    {
      int dev = (int) buf[i] - mean;
      res += dev * dev;
    }

  return res / size;
}

/**
 * fpi_mean_sq_diff_norm:
 * @buf1: buffer (usually bitmap, one byte per pixel)
 * @buf2: buffer (usually bitmap, one byte per pixel)
 * @size: buffer size of smallest buffer
 *
 * This function calculates the normalized mean square difference of
 * two buffers, usually two lines, as per the following formula:
 * |[<!-- -->
 *    sq_diff = sum ((buf1[0..size] - buf2[0..size]) ^ 2) / size
 * ]|
 *
 * This functions is usually used to get numerical difference
 * between two images.
 *
 * Returns: the normalized mean squared difference between @buf1 and @buf2
 */
gint
fpi_mean_sq_diff_norm (const guint8 *buf1,
                       const guint8 *buf2,
                       gint          size)
{
  int res = 0, i;

  for (i = 0; i < size; i++)
    {
      int dev = (int) buf1[i] - (int) buf2[i];
      res += dev * dev;
    }

  return res / size;
}

FpImage *
fpi_image_resize (FpImage *orig_img,
                  guint    w_factor,
                  guint    h_factor)
{
#ifdef HAVE_PIXMAN
  int new_width = orig_img->width * w_factor;
  int new_height = orig_img->height * h_factor;
  pixman_image_t *orig, *resized;
  pixman_transform_t transform;
  FpImage *newimg;

  orig = pixman_image_create_bits (PIXMAN_a8, orig_img->width, orig_img->height, (uint32_t *) orig_img->data, orig_img->width);
  resized = pixman_image_create_bits (PIXMAN_a8, new_width, new_height, NULL, new_width);

  pixman_transform_init_identity (&transform);
  pixman_transform_scale (NULL, &transform, pixman_int_to_fixed (w_factor), pixman_int_to_fixed (h_factor));
  pixman_image_set_transform (orig, &transform);
  pixman_image_set_filter (orig, PIXMAN_FILTER_BILINEAR, NULL, 0);
  pixman_image_composite32 (PIXMAN_OP_SRC,
                            orig, /* src */
                            NULL, /* mask */
                            resized, /* dst */
                            0, 0, /* src x y */
                            0, 0, /* mask x y */
                            0, 0, /* dst x y */
                            new_width, new_height /* width height */
                           );

  newimg = fp_image_new (new_width, new_height);
  newimg->flags = orig_img->flags;

  memcpy (newimg->data, pixman_image_get_data (resized), new_width * new_height);

  pixman_image_unref (orig);
  pixman_image_unref (resized);

  return newimg;
#else
  fp_err ("Libfprint compiled without pixman support, impossible to resize");

  return g_object_ref (orig_img);
#endif
}

static void
vflip (guint8 *data, gint width, gint height)
{
  int data_len = width * height;
  unsigned char rowbuf[width];
  int i;

  for (i = 0; i < height / 2; i++)
    {
      int offset = i * width;
      int swap_offset = data_len - (width * (i + 1));

      /* copy top row into buffer */
      memcpy (rowbuf, data + offset, width);

      /* copy lower row over upper row */
      memcpy (data + offset, data + swap_offset, width);

      /* copy buffer over lower row */
      memcpy (data + swap_offset, rowbuf, width);
    }
}

static void
hflip (guint8 *data, gint width, gint height)
{
  unsigned char rowbuf[width];
  int i, j;

  for (i = 0; i < height; i++)
    {
      int offset = i * width;

      memcpy (rowbuf, data + offset, width);
      for (j = 0; j < width; j++)
        data[offset + j] = rowbuf[width - j - 1];
    }
}

static void
invert_colors (guint8 *data, gint width, gint height)
{
  int data_len = width * height;
  int i;

  for (i = 0; i < data_len; i++)
    data[i] = 0xff - data[i];
}

/**
 * fpi_image_normalize_data:
 * @data: Greyscale pixels of an image, changed in place
 * @width: Width of the image
 * @height: Height of the image
 * @flags: #FpiImageFlags of the image
 *
 * Undoes the flips and the colour inversion that @flags describe, so that
 * the image is in the orientation and polarity the matchers expect. Other
 * flags are ignored.
 */
void
fpi_image_normalize_data (guint8       *data,
                          gint          width,
                          gint          height,
                          FpiImageFlags flags)
{
  if (flags & FPI_IMAGE_H_FLIPPED)
    hflip (data, width, height);

  if (flags & FPI_IMAGE_V_FLIPPED)
    vflip (data, width, height);

  if (flags & FPI_IMAGE_COLORS_INVERTED)
    invert_colors (data, width, height);
}

#ifdef HAVE_SIGFM
static void
fpi_image_extract_sigfm_thread_func (GTask        *task,
                                     gpointer      source_object,
                                     gpointer      task_data,
                                     GCancellable *cancellable)
{
  g_autoptr(GTask) thread_task = g_steal_pointer (&task);
  g_autoptr(GTimer) timer = NULL;
  FpImage *self = source_object;
  g_autofree guint8 *normalized = NULL;
  const guint8 *pixels = self->data;
  SigfmImgInfo *info;

  /* Normalize a copy, so that prints from drivers which report the same
   * sensor with different flags stay comparable. */
  if (self->flags & (FPI_IMAGE_H_FLIPPED | FPI_IMAGE_V_FLIPPED |
                     FPI_IMAGE_COLORS_INVERTED))
    {
      normalized = g_memdup2 (self->data, self->width * self->height);
      fpi_image_normalize_data (normalized, self->width, self->height, self->flags);
      pixels = normalized;
    }

  timer = g_timer_new ();
  info = sigfm_extract (pixels, self->width, self->height);
  g_timer_stop (timer);
  fp_dbg ("SIGFM extraction completed in %f secs", g_timer_elapsed (timer, NULL));

  if (g_task_had_error (thread_task))
    {
      g_clear_pointer (&info, sigfm_free_info);
      return;
    }

  if (!info)
    {
      g_task_return_new_error (thread_task, G_IO_ERROR, G_IO_ERROR_FAILED,
                               "SIGFM extraction failed");
      return;
    }

  fp_dbg ("SIGFM found %d keypoints", sigfm_keypoints_count (info));
  if (sigfm_keypoints_count (info) < SIGFM_MIN_KEYPOINTS)
    {
      sigfm_free_info (info);
      g_task_return_new_error (thread_task, G_IO_ERROR, G_IO_ERROR_FAILED,
                               "Not enough SIGFM keypoints found");
      return;
    }

  g_task_return_pointer (thread_task, info, (GDestroyNotify) sigfm_free_info);
}
#endif

/**
 * fpi_image_extract_sigfm:
 * @self: A #FpImage
 * @cancellable: a #GCancellable, or %NULL
 * @callback: the function to call on completion
 * @user_data: the data to pass to @callback
 *
 * Extracts the SIGFM keypoints of an image, the counterpart of
 * fp_image_detect_minutiae() for drivers that match with SIGFM.
 */
void
fpi_image_extract_sigfm (FpImage            *self,
                         GCancellable       *cancellable,
                         GAsyncReadyCallback callback,
                         gpointer            user_data)
{
  g_autoptr(GTask) task = NULL;

  g_return_if_fail (FP_IS_IMAGE (self));
  g_return_if_fail (callback != NULL);

  task = g_task_new (self, cancellable, callback, user_data);
  g_task_set_source_tag (task, fpi_image_extract_sigfm);
  g_task_set_check_cancellable (task, TRUE);

#ifdef HAVE_SIGFM
  if (!g_atomic_int_compare_and_exchange (&self->detection_in_progress,
                                          FALSE, TRUE))
    {
      g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_ADDRESS_IN_USE,
                               "Feature extraction is already in progress");
      return;
    }

  g_task_run_in_thread (g_steal_pointer (&task),
                        fpi_image_extract_sigfm_thread_func);
#else
  g_task_return_new_error (task, G_IO_ERROR, G_IO_ERROR_NOT_SUPPORTED,
                           "libfprint was built without SIGFM support");
#endif
}

/**
 * fpi_image_extract_sigfm_finish:
 * @self: A #FpImage
 * @result: A #GAsyncResult
 * @error: Return location for errors, or %NULL to ignore
 *
 * Finish SIGFM keypoint extraction in an image.
 *
 * Returns: %TRUE on success
 */
gboolean
fpi_image_extract_sigfm_finish (FpImage      *self,
                                GAsyncResult *result,
                                GError      **error)
{
  g_return_val_if_fail (FP_IS_IMAGE (self), FALSE);
  g_return_val_if_fail (g_task_is_valid (result, self), FALSE);
  g_return_val_if_fail (g_task_get_source_tag (G_TASK (result)) ==
                        fpi_image_extract_sigfm, FALSE);

#ifdef HAVE_SIGFM
  g_autoptr(GError) local_error = NULL;
  SigfmImgInfo *info;

  info = g_task_propagate_pointer (G_TASK (result), &local_error);

  /* The flag was taken unless another extraction was already holding it. */
  if (!g_error_matches (local_error, G_IO_ERROR, G_IO_ERROR_ADDRESS_IN_USE))
    g_atomic_int_set (&self->detection_in_progress, FALSE);

  if (!info)
    {
      g_propagate_error (error, g_steal_pointer (&local_error));
      return FALSE;
    }

  g_clear_pointer (&self->sigfm_info, sigfm_free_info);
  self->sigfm_info = info;

  return TRUE;
#else
  return g_task_propagate_boolean (G_TASK (result), error);
#endif
}
