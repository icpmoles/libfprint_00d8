/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fp-image-device.h"
#include "fpca921-link.h"

enum { A921_ACTIVE_IO_TIMEOUT_MS = 2000, A921_RELEASE_TIMEOUT_MS = 350 };

/* The caller must hold an initialized session and keep link alive until
 * completion. A clean capture may sequentially reuse the same link up to
 * A921_MAX_LINK_CAPTURES times; concurrent captures are rejected with
 * FP_DEVICE_ERROR_BUSY, and any error, timeout, cancellation, or boundary
 * violation permanently invalidates the link for further captures.
 * Passing timeout_ms == 0 enables interactive mode: WAIT_TOUCH performs an
 * indefinite cancellable bulk wait, while WAIT_RELEASE waits briefly
 * (A921_RELEASE_TIMEOUT_MS) for a finger-up event and completes the capture
 * cleanly on timeout (any later delayed finger-up is ignored during the next
 * WAIT_TOUCH). Active commands and image reads enforce bounded finite
 * timeouts. */
void a921_acquire_image_async (FpDevice           *device,
                               A921Link           *link,
                               guint               timeout_ms,
                               GCancellable       *cancellable,
                               GAsyncReadyCallback callback,
                               gpointer            user_data);
FpImage *a921_acquire_image_finish (FpDevice     *device,
                                    GAsyncResult *result,
                                    GError      **error);

gboolean a921_acquire_image_was_short_touch (GAsyncResult *result);

/* Pass the acquisition result to the action that started it. Drain pending
 * acquisitions before completing deactivation. */
void a921_image_device_report_capture (FpImageDevice *device,
                                       GAsyncResult  *result);
