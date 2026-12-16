/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fp-device.h"

/* Call on the device's main context. Only one operation per device at a time.
 * Write success means every byte was transferred inside the batch deadline.
 * On failure the session must be discarded; a partial write may have occurred. */
void a921_write_tls_async (FpDevice           *device,
                           GBytes             *bytes,
                           guint               timeout_ms,
                           GCancellable       *cancellable,
                           GAsyncReadyCallback callback,
                           gpointer            user_data);
gboolean a921_write_tls_finish (FpDevice     *device,
                                GAsyncResult *result,
                                GError      **error);

/* Reads one bounded bulk fragment. The caller assembles complete USB frames.
 * A timeout_ms of 0 performs an indefinite cancellable bulk read. */
void a921_read_bulk_async (FpDevice           *device,
                           guint               timeout_ms,
                           GCancellable       *cancellable,
                           GAsyncReadyCallback callback,
                           gpointer            user_data);
GBytes *a921_read_bulk_finish (FpDevice     *device,
                               GAsyncResult *result,
                               GError      **error);
