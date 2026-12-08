/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fp-device.h"
#include "fpca921-capture.h"
#include "fpca921-stream.h"
#include "fpca921-tls.h"

enum { A921_MAX_LINK_CAPTURES = 32 };

typedef struct
{
  SSL                *ssl;
  struct a921_tls_psk credentials;
  struct a921_stream  usb;
  struct a921_capture capture;
  uint8_t             session[A921_SESSION_ID_SIZE];
  guint               capture_count;
  gboolean            ready_for_capture;
  gboolean            capture_in_flight;
} A921Link;

void a921_link_free (A921Link *link);
G_DEFINE_AUTOPTR_CLEANUP_FUNC (A921Link, a921_link_free)

/* The transport must already be initialized for TLS. The caller keeps USB
* exclusive for the duration. Errors invalidate the pending connection. */
void a921_link_open_async (FpDevice                  *device,
                           const struct a921_tls_psk *psk,
                           guint                      timeout_ms,
                           GCancellable              *cancellable,
                           GAsyncReadyCallback        callback,
                           gpointer                   user_data);
A921Link *a921_link_open_finish (FpDevice     *device,
                                 GAsyncResult *result,
                                 GError      **error);
