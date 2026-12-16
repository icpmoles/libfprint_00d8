/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <stdint.h>

#include <openssl/ssl.h>

struct a921_tls_psk
{
  const char *identity;
  uint8_t     key[32];
};

/* The caller owns the credentials until SSL_free() and clears the key after
 * use. It attaches a nonblocking BIO and handles I/O, deadlines and errors. */
SSL *a921_tls_client_new (struct a921_tls_psk *psk);
