/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <glib.h>
#include <stddef.h>
#include <stdint.h>

#include "fpca921-tls.h"

enum {
  A921_KEY_PACKET_SIZE = 119,
  A921_KEY_PSK_SIZE = 32
};

#define A921_KEY_PSK_IDENTITY "Disum PSK"

/*
 * Generate a fresh TLS PSK and the matching SET_TLS_KEY packet. The identity
 * is static. Call a921_tls_psk_clear() after use.
 */
gboolean a921_key_generate (GBytes             **out_packet,
                            struct a921_tls_psk *out_psk,
                            GError             **error);

/* Clears and frees an owned A921_KEY_PACKET_SIZE byte buffer. */
void a921_key_packet_free (gpointer packet);

/*
 * Cleanse secret key bytes in psk via OPENSSL_cleanse() and clear identity.
 * Safe on NULL; does not free psk->identity.
 */
void a921_tls_psk_clear (struct a921_tls_psk *psk);
