/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-tls.h"

#include <string.h>

static unsigned int
client_psk (SSL           *ssl,
            const char    *hint,
            char          *identity,
            unsigned int   max_identity,
            unsigned char *key,
            unsigned int   max_key)
{
  const struct a921_tls_psk *psk = SSL_get_app_data (ssl);

  (void) hint;

  size_t length = strlen (psk->identity);
  if (length >= max_identity || sizeof psk->key > max_key)
    return 0;

  memcpy (identity, psk->identity, length + 1);
  memcpy (key, psk->key, sizeof psk->key);
  return sizeof psk->key;
}

SSL *
a921_tls_client_new (struct a921_tls_psk *psk)
{
  if (!psk || !psk->identity || !psk->identity[0])
    return NULL;

  SSL_CTX *context = SSL_CTX_new (TLS_client_method ());
  if (!context)
    return NULL;

  SSL *ssl = NULL;
  if (SSL_CTX_set_min_proto_version (context, TLS1_2_VERSION) == 1 &&
      SSL_CTX_set_max_proto_version (context, TLS1_2_VERSION) == 1 &&
      SSL_CTX_set_cipher_list (context, "PSK-AES128-GCM-SHA256") == 1)
    {
      SSL_CTX_set_options (context, SSL_OP_NO_RENEGOTIATION | SSL_OP_NO_TICKET);
      SSL_CTX_set_psk_client_callback (context, client_psk);
      ssl = SSL_new (context);
    }
  SSL_CTX_free (context);

  if (!ssl)
    return NULL;
  if (SSL_set_app_data (ssl, psk) != 1)
    {
      SSL_free (ssl);
      return NULL;
    }

  SSL_set_connect_state (ssl);
  return ssl;
}
