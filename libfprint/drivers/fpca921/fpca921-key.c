/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-key.h"

#include <gio/gio.h>
#include <openssl/core_names.h>
#include <openssl/crypto.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/params.h>
#include <openssl/rand.h>
#include <string.h>

enum {
  A921_KEY_MAGIC = 0x0dec0dedu,
  A921_KEY_HEADER_SIZE = 28,
  A921_KEY_CT_OFF = 28,
  A921_KEY_CT_LEN = 32,
  A921_KEY_PAD_OFF = 60,
  A921_KEY_PAD_LEN = 16,
  A921_KEY_AAD_OFF = 76,
  A921_KEY_AAD_LEN = 11,
  A921_KEY_TAG_OFF = 87,
  A921_KEY_TAG_LEN = 32,
  A921_KEY_IV_LEN = 16,
  A921_KEY_SHA256_LEN = 32
};

G_STATIC_ASSERT (sizeof (((struct a921_tls_psk *) 0)->key) == A921_KEY_PSK_SIZE);
G_STATIC_ASSERT (A921_KEY_HEADER_SIZE + A921_KEY_CT_LEN + A921_KEY_PAD_LEN +
                 A921_KEY_AAD_LEN + A921_KEY_TAG_LEN == A921_KEY_PACKET_SIZE);

static const uint8_t A921_SEALING_LABEL[] = "FPC_SEALING_KEY";
static const uint8_t A921_APP_KEYS_INFO_1[] = {
  0x00, 0x00, 0x00, 0x01,
  'a', 'p', 'p', 'l', 'i', 'c', 'a', 't', 'i', 'o', 'n', ' ',
  'k', 'e', 'y', 's', 0x00,
  0x00, 0x00, 0x02, 0x00
};
static const uint8_t A921_APP_KEYS_INFO_2[] = {
  0x00, 0x00, 0x00, 0x02,
  'a', 'p', 'p', 'l', 'i', 'c', 'a', 't', 'i', 'o', 'n', ' ',
  'k', 'e', 'y', 's', 0x00,
  0x00, 0x00, 0x02, 0x00
};
static const uint8_t A921_IV_INFO[] = {
  'i', 'v', 0x00,
  0x20, 0x20, 0xf0, 0x0d
};
static const uint8_t A921_KEY_AAD[A921_KEY_AAD_LEN] = "FPC_KEY_AAD";
static const uint8_t A921_HMAC_LABEL[] = "FPC_HMAC_KEY";

struct a921_mac_chunk
{
  const uint8_t *data;
  size_t         len;
};

static void
write_le32 (uint8_t *p, uint32_t v)
{
  p[0] = (uint8_t) (v & 0xffu);
  p[1] = (uint8_t) ((v >> 8) & 0xffu);
  p[2] = (uint8_t) ((v >> 16) & 0xffu);
  p[3] = (uint8_t) ((v >> 24) & 0xffu);
}

static void
set_openssl_error (GError **error, const char *context)
{
  unsigned long code = ERR_get_error ();
  char buf[256];

  if (code != 0)
    {
      ERR_error_string_n (code, buf, sizeof buf);
      ERR_clear_error ();
      g_set_error (error, G_IO_ERROR, G_IO_ERROR_FAILED,
                   "%s: %s", context, buf);
    }
  else
    {
      g_set_error_literal (error, G_IO_ERROR, G_IO_ERROR_FAILED, context);
    }
}

static gboolean
hmac_sha256_chunks (EVP_MAC_CTX                 *mac_ctx,
                    const uint8_t               *key,
                    size_t                       key_len,
                    const struct a921_mac_chunk *chunks,
                    size_t                       n_chunks,
                    uint8_t                      out[A921_KEY_SHA256_LEN],
                    GError                     **error)
{
  char digest_name[] = "SHA256";
  OSSL_PARAM params[2];
  size_t out_len = 0;
  size_t i;

  params[0] = OSSL_PARAM_construct_utf8_string (OSSL_MAC_PARAM_DIGEST,
                                                digest_name, 0);
  params[1] = OSSL_PARAM_construct_end ();

  if (EVP_MAC_init (mac_ctx, key, key_len, params) != 1)
    {
      set_openssl_error (error, "Failed to initialize HMAC-SHA256");
      return FALSE;
    }

  for (i = 0; i < n_chunks; i++)
    if (EVP_MAC_update (mac_ctx, chunks[i].data, chunks[i].len) != 1)
      {
        set_openssl_error (error, "Failed to update HMAC-SHA256");
        return FALSE;
      }

  if (EVP_MAC_final (mac_ctx, out, &out_len, A921_KEY_SHA256_LEN) != 1 ||
      out_len != A921_KEY_SHA256_LEN)
    {
      set_openssl_error (error, "Failed to finalize HMAC-SHA256");
      return FALSE;
    }

  return TRUE;
}

static gboolean
derive_keys (uint8_t       hmac_key[A921_KEY_SHA256_LEN],
             uint8_t       crypt_key[A921_KEY_SHA256_LEN],
             uint8_t       iv[A921_KEY_IV_LEN],
             EVP_MAC     **out_mac,
             EVP_MAC_CTX **out_mac_ctx,
             GError      **error)
{
  uint8_t local_key[A921_KEY_SHA256_LEN];
  uint8_t iv_full[A921_KEY_SHA256_LEN];
  unsigned int md_len = 0;
  EVP_MAC *mac = NULL;
  EVP_MAC_CTX *mac_ctx = NULL;
  gboolean ok = FALSE;

  *out_mac = NULL;
  *out_mac_ctx = NULL;

  if (EVP_Digest (A921_SEALING_LABEL, sizeof A921_SEALING_LABEL,
                  local_key, &md_len, EVP_sha256 (), NULL) != 1 ||
      md_len != sizeof local_key)
    {
      set_openssl_error (error, "Failed to derive local sealing key");
      goto out;
    }

  mac = EVP_MAC_fetch (NULL, "HMAC", NULL);
  if (!mac)
    {
      set_openssl_error (error, "Failed to fetch OpenSSL HMAC");
      goto out;
    }

  mac_ctx = EVP_MAC_CTX_new (mac);
  if (!mac_ctx)
    {
      set_openssl_error (error, "Failed to allocate OpenSSL HMAC context");
      goto out;
    }

  {
    const struct a921_mac_chunk c1 = { A921_APP_KEYS_INFO_1, sizeof A921_APP_KEYS_INFO_1 };
    const struct a921_mac_chunk c2 = { A921_APP_KEYS_INFO_2, sizeof A921_APP_KEYS_INFO_2 };
    const struct a921_mac_chunk c3 = { A921_IV_INFO, sizeof A921_IV_INFO };

    if (!hmac_sha256_chunks (mac_ctx, local_key, sizeof local_key,
                             &c1, 1, hmac_key, error) ||
        !hmac_sha256_chunks (mac_ctx, local_key, sizeof local_key,
                             &c2, 1, crypt_key, error) ||
        !hmac_sha256_chunks (mac_ctx, hmac_key, A921_KEY_SHA256_LEN,
                             &c3, 1, iv_full, error))
      goto out;
  }

  memcpy (iv, iv_full, A921_KEY_IV_LEN);
  *out_mac = g_steal_pointer (&mac);
  *out_mac_ctx = g_steal_pointer (&mac_ctx);
  ok = TRUE;

out:
  OPENSSL_cleanse (local_key, sizeof local_key);
  OPENSSL_cleanse (iv_full, sizeof iv_full);
  if (mac_ctx)
    EVP_MAC_CTX_free (mac_ctx);
  if (mac)
    EVP_MAC_free (mac);
  return ok;
}

static gboolean
encrypt_psk (const uint8_t key[A921_KEY_SHA256_LEN],
             const uint8_t iv[A921_KEY_IV_LEN],
             const uint8_t in[A921_KEY_CT_LEN],
             uint8_t       out[A921_KEY_CT_LEN],
             GError      **error)
{
  EVP_CIPHER_CTX *ctx = EVP_CIPHER_CTX_new ();
  int out_len = 0;
  int final_len = 0;
  gboolean ok;

  if (!ctx)
    {
      set_openssl_error (error, "Failed to allocate AES-256-CBC context");
      return FALSE;
    }

  ok = EVP_EncryptInit_ex2 (ctx, EVP_aes_256_cbc (), key, iv, NULL) == 1 &&
       EVP_CIPHER_CTX_set_padding (ctx, 0) == 1 &&
       EVP_EncryptUpdate (ctx, out, &out_len, in, A921_KEY_CT_LEN) == 1 &&
       out_len == A921_KEY_CT_LEN &&
       EVP_EncryptFinal_ex (ctx, out + out_len, &final_len) == 1 &&
       final_len == 0;
  if (!ok)
    set_openssl_error (error, "Failed to encrypt A921 PSK");

  EVP_CIPHER_CTX_free (ctx);
  return ok;
}

void
a921_key_packet_free (gpointer packet)
{
  OPENSSL_cleanse (packet, A921_KEY_PACKET_SIZE);
  g_free (packet);
}

gboolean
a921_key_generate (GBytes             **out_packet,
                   struct a921_tls_psk *out_psk,
                   GError             **error)
{
  uint8_t psk[A921_KEY_PSK_SIZE];
  uint8_t pad[A921_KEY_PAD_LEN];
  uint8_t hmac_key[A921_KEY_SHA256_LEN];
  uint8_t crypt_key[A921_KEY_SHA256_LEN];
  uint8_t iv[A921_KEY_IV_LEN];
  EVP_MAC *mac = NULL;
  EVP_MAC_CTX *mac_ctx = NULL;
  uint8_t *buf = NULL;
  gboolean ok = FALSE;

  if (out_packet)
    *out_packet = NULL;
  if (out_psk)
    a921_tls_psk_clear (out_psk);

  if (!out_packet || !out_psk)
    {
      g_set_error_literal (error, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT,
                           "Invalid output pointer for A921 key generation");
      return FALSE;
    }

  ERR_clear_error ();

  if (RAND_bytes (psk, sizeof psk) != 1 ||
      RAND_bytes (pad, sizeof pad) != 1)
    {
      set_openssl_error (error, "Failed to generate random PSK material");
      goto out;
    }

  if (!derive_keys (hmac_key, crypt_key, iv, &mac, &mac_ctx, error))
    goto out;

  buf = g_malloc0 (A921_KEY_PACKET_SIZE);
  write_le32 (buf + 0, A921_KEY_MAGIC);
  write_le32 (buf + 4, A921_KEY_CT_OFF);
  write_le32 (buf + 8, A921_KEY_CT_LEN);
  write_le32 (buf + 12, A921_KEY_AAD_OFF);
  write_le32 (buf + 16, A921_KEY_AAD_LEN);
  write_le32 (buf + 20, A921_KEY_TAG_OFF);
  write_le32 (buf + 24, A921_KEY_TAG_LEN);

  if (!encrypt_psk (crypt_key, iv, psk, buf + A921_KEY_CT_OFF, error))
    goto out;

  memcpy (buf + A921_KEY_PAD_OFF, pad, A921_KEY_PAD_LEN);
  memcpy (buf + A921_KEY_AAD_OFF, A921_KEY_AAD, A921_KEY_AAD_LEN);

  {
    const struct a921_mac_chunk chunks[] = {
      { A921_HMAC_LABEL, sizeof A921_HMAC_LABEL },
      { buf + A921_KEY_CT_OFF, A921_KEY_CT_LEN },
      { buf + A921_KEY_AAD_OFF, A921_KEY_AAD_LEN }
    };

    if (!hmac_sha256_chunks (mac_ctx, hmac_key, sizeof hmac_key,
                             chunks, G_N_ELEMENTS (chunks),
                             buf + A921_KEY_TAG_OFF, error))
      goto out;
  }

  out_psk->identity = A921_KEY_PSK_IDENTITY;
  memcpy (out_psk->key, psk, sizeof out_psk->key);
  *out_packet = g_bytes_new_with_free_func (buf, A921_KEY_PACKET_SIZE, a921_key_packet_free, buf);
  buf = NULL;
  ok = TRUE;

out:
  if (!ok)
    a921_tls_psk_clear (out_psk);
  g_clear_pointer (&buf, a921_key_packet_free);
  OPENSSL_cleanse (psk, sizeof psk);
  OPENSSL_cleanse (pad, sizeof pad);
  OPENSSL_cleanse (hmac_key, sizeof hmac_key);
  OPENSSL_cleanse (crypt_key, sizeof crypt_key);
  OPENSSL_cleanse (iv, sizeof iv);
  if (mac_ctx)
    EVP_MAC_CTX_free (mac_ctx);
  if (mac)
    EVP_MAC_free (mac);
  return ok;
}

void
a921_tls_psk_clear (struct a921_tls_psk *psk)
{
  if (!psk)
    return;

  OPENSSL_cleanse (psk->key, sizeof psk->key);
  psk->identity = NULL;
}
