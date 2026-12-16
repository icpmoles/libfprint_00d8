/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fpca921-key.h"
#include "fpca921-link.h"

/* Call with the exclusive interface of a verified 10a5:a921 device.
 * The credentials and key packet must already have been produced together
 * by the provisioning layer. Failure leaves no usable link. Session parameters
 * are copied or referenced for the task. */
void a921_session_open_async (FpDevice                  *device,
                              const uint8_t              session[A921_SESSION_ID_SIZE],
                              GBytes                    *key_packet,
                              const struct a921_tls_psk *psk,
                              guint                      timeout_ms,
                              GCancellable              *cancellable,
                              GAsyncReadyCallback        callback,
                              gpointer                   user_data);
A921Link *a921_session_open_finish (FpDevice     *device,
                                    GAsyncResult *result,
                                    GError      **error);

/* After pending session I/O has completed, discard the link, then stop the
 * sensor before releasing its interface. Stop is bounded and uncancellable. */
void a921_session_stop_async (FpDevice           *device,
                              GAsyncReadyCallback callback,
                              gpointer            user_data);
gboolean a921_session_stop_finish (FpDevice     *device,
                                   GAsyncResult *result,
                                   GError      **error);
