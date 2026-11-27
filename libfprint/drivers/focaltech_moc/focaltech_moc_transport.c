/*
 * Copyright (C) 2026 FocalTech Electronics Inc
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

#include "focaltech_moc_transport.h"

#include <openssl/core_names.h>
#include <openssl/crypto.h>
#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/param_build.h>

#include <string.h>

#define FP_COMPONENT "focaltech_moc"

#include "drivers_api.h"

#define FOCALTECH_MOC_TRANSPORT_EXTRACT_INFO "SDCPv4-Transport-v1"

#define FOCALTECH_MOC_TRANSPORT_KC_LABEL_HOST "kc_driver"
#define FOCALTECH_MOC_TRANSPORT_KC_LABEL_DEVICE "kc_mcu"

#define FOCALTECH_MOC_TRANSPORT_DIGEST_SIZE 32
#define FOCALTECH_MOC_TRANSPORT_CONTEXT_SIZE (FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE * 2)

G_DEFINE_AUTOPTR_CLEANUP_FUNC (EVP_PKEY, EVP_PKEY_free)
G_DEFINE_AUTOPTR_CLEANUP_FUNC (EVP_PKEY_CTX, EVP_PKEY_CTX_free)
G_DEFINE_AUTOPTR_CLEANUP_FUNC (EVP_CIPHER_CTX, EVP_CIPHER_CTX_free)
G_DEFINE_AUTOPTR_CLEANUP_FUNC (OSSL_PARAM_BLD, OSSL_PARAM_BLD_free)
G_DEFINE_AUTOPTR_CLEANUP_FUNC (OSSL_PARAM, OSSL_PARAM_free)
G_DEFINE_AUTOPTR_CLEANUP_FUNC (BIGNUM, BN_clear_free)

static GError *
focaltech_moc_transport_openssl_error (const gchar * what)
{
  unsigned long code = ERR_get_error ();
  char reason[256] = { 0 };

  if (code == 0)
    return fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL, "%s", what);

  ERR_error_string_n (code, reason, sizeof (reason));
  ERR_clear_error ();

  return fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL, "%s: %s", what, reason);
}

static void
focaltech_moc_transport_clear (void *data, gsize data_sz)
{
  OPENSSL_cleanse (data, data_sz);
}

/* d2m is host-to-device, m2d is device-to-host. */
typedef struct
{
  uint8_t aes_d2m[FOCALTECH_MOC_TRANSPORT_KEY_SIZE];
  uint8_t mac_d2m[FOCALTECH_MOC_TRANSPORT_KEY_SIZE];
  uint8_t iv_d2m[FOCALTECH_MOC_TRANSPORT_KEY_SIZE];
  uint8_t aes_m2d[FOCALTECH_MOC_TRANSPORT_KEY_SIZE];
  uint8_t mac_m2d[FOCALTECH_MOC_TRANSPORT_KEY_SIZE];
  uint8_t iv_m2d[FOCALTECH_MOC_TRANSPORT_KEY_SIZE];
} FocaltechMocTransportKeys;

static void
focaltech_moc_transport_keys_clear (FocaltechMocTransportKeys *keys)
{
  focaltech_moc_transport_clear (keys, sizeof (*keys));
}

static gboolean
focaltech_moc_transport_hmac (const uint8_t *key,
                              gsize          key_sz,
                              const uint8_t *buf,
                              gsize          bufsz,
                              uint8_t       *digest,
                              gsize          digest_sz,
                              GError       **error)
{
  uint8_t full[FOCALTECH_MOC_TRANSPORT_DIGEST_SIZE] = { 0 };
  size_t full_sz = 0;

  if (digest_sz > sizeof (full))
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                   "HMAC output too large: %zu", digest_sz));
      return FALSE;
    }

  if (EVP_Q_mac (NULL, "HMAC", NULL, "SHA256", NULL, key, key_sz, buf, bufsz,
                 full, sizeof (full), &full_sz) == NULL ||
      full_sz != sizeof (full))
    {
      focaltech_moc_transport_clear (full, sizeof (full));
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("HMAC failed"));
      return FALSE;
    }

  memcpy (digest, full, digest_sz);
  focaltech_moc_transport_clear (full, sizeof (full));

  return TRUE;
}

/* NIST SP 800-108 counter mode with an 8-bit counter. */
static gboolean
focaltech_moc_transport_kdf_expand (const uint8_t *prk,
                                    gsize          prk_sz,
                                    const gchar   *label,
                                    const uint8_t *context,
                                    gsize          context_sz,
                                    uint8_t       *key,
                                    gsize          key_sz,
                                    GError       **error)
{
  g_autoptr(GByteArray) input = g_byte_array_new ();
  const uint8_t counter = 0x01;
  const uint8_t separator = 0x00;
  uint8_t length_bits[4];

  if (key_sz != FOCALTECH_MOC_TRANSPORT_KEY_SIZE)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                   "KDF output size %zu", key_sz));
      return FALSE;
    }

  length_bits[0] = (uint8_t) ((key_sz * 8) >> 24);
  length_bits[1] = (uint8_t) ((key_sz * 8) >> 16);
  length_bits[2] = (uint8_t) ((key_sz * 8) >> 8);
  length_bits[3] = (uint8_t) (key_sz * 8);

  g_byte_array_append (input, &counter, sizeof (counter));
  g_byte_array_append (input, (const uint8_t *) label, strlen (label));
  g_byte_array_append (input, &separator, sizeof (separator));
  g_byte_array_append (input, context, context_sz);
  g_byte_array_append (input, length_bits, sizeof (length_bits));

  return focaltech_moc_transport_hmac (prk, prk_sz, input->data, input->len,
                                       key, key_sz, error);
}

static gboolean
focaltech_moc_transport_aes_ecb_block (const uint8_t *key,
                                       const uint8_t *input,
                                       uint8_t       *output,
                                       GError       **error)
{
  g_autoptr(EVP_CIPHER_CTX) ctx = EVP_CIPHER_CTX_new ();
  int written = 0;

  if (ctx == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no cipher context"));
      return FALSE;
    }

  if (EVP_EncryptInit_ex (ctx, EVP_aes_256_ecb (), NULL, key, NULL) != 1 ||
      EVP_CIPHER_CTX_set_padding (ctx, 0) != 1 ||
      EVP_EncryptUpdate (ctx, output, &written, input,
                         FOCALTECH_MOC_TRANSPORT_IV_SIZE) != 1 ||
      written != FOCALTECH_MOC_TRANSPORT_IV_SIZE)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("AES-ECB failed"));
      return FALSE;
    }

  return TRUE;
}

static gboolean
focaltech_moc_transport_derive_iv (const uint8_t *key_iv,
                                   uint32_t       sequence,
                                   uint8_t       *iv,
                                   GError       **error)
{
  uint8_t input[FOCALTECH_MOC_TRANSPORT_IV_SIZE] = { 0 };

  input[0] = (uint8_t) (sequence >> 24);
  input[1] = (uint8_t) (sequence >> 16);
  input[2] = (uint8_t) (sequence >> 8);
  input[3] = (uint8_t) sequence;

  return focaltech_moc_transport_aes_ecb_block (key_iv, input, iv, error);
}

static gboolean
focaltech_moc_transport_aes_ctr (const uint8_t *key,
                                 const uint8_t *iv,
                                 const uint8_t *input,
                                 gsize          input_sz,
                                 uint8_t       *output,
                                 GError       **error)
{
  g_autoptr(EVP_CIPHER_CTX) ctx = EVP_CIPHER_CTX_new ();
  int written = 0;

  if (ctx == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no cipher context"));
      return FALSE;
    }

  if (input_sz > G_MAXINT)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                   "AES-CTR input too large: %zu", input_sz));
      return FALSE;
    }

  if (EVP_EncryptInit_ex (ctx, EVP_aes_256_ctr (), NULL, key, iv) != 1 ||
      EVP_EncryptUpdate (ctx, output, &written, input, (int) input_sz) != 1 ||
      (gsize) written != input_sz)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("AES-CTR failed"));
      return FALSE;
    }

  return TRUE;
}

static gboolean
focaltech_moc_transport_generate_key (uint8_t *public_key,
                                      uint8_t *private_key,
                                      GError **error)
{
  g_autoptr(EVP_PKEY) pkey = NULL;
  g_autoptr(BIGNUM) priv = NULL;
  g_autoptr(BIGNUM) x = NULL;
  g_autoptr(BIGNUM) y = NULL;
  const int coord_sz = (FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE - 1) / 2;

  pkey = EVP_PKEY_Q_keygen (NULL, NULL, "EC", "prime256v1");
  if (pkey == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("EC keygen failed"));
      return FALSE;
    }

  /* OpenSSL 3.0 may export OSSL_PKEY_PARAM_PUB_KEY compressed. */
  if (EVP_PKEY_get_bn_param (pkey, OSSL_PKEY_PARAM_EC_PUB_X, &x) != 1 ||
      EVP_PKEY_get_bn_param (pkey, OSSL_PKEY_PARAM_EC_PUB_Y, &y) != 1 ||
      BN_bn2binpad (x, public_key + 1, coord_sz) != coord_sz ||
      BN_bn2binpad (y, public_key + 1 + coord_sz, coord_sz) != coord_sz)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no public key"));
      return FALSE;
    }

  if (EVP_PKEY_get_bn_param (pkey, OSSL_PKEY_PARAM_PRIV_KEY, &priv) != 1)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no private key"));
      return FALSE;
    }

  public_key[0] = 0x04;

  if (BN_bn2binpad (priv, private_key, FOCALTECH_MOC_TRANSPORT_PRIVATE_KEY_SIZE) !=
      FOCALTECH_MOC_TRANSPORT_PRIVATE_KEY_SIZE)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("private key too large"));
      return FALSE;
    }

  return TRUE;
}

static EVP_PKEY *
focaltech_moc_transport_peer_key_new (const uint8_t *peer_public_key,
                                      GError       **error)
{
  g_autoptr(EVP_PKEY_CTX) ctx = NULL;
  g_autoptr(OSSL_PARAM_BLD) bld = NULL;
  g_autoptr(OSSL_PARAM) params = NULL;
  EVP_PKEY *peer = NULL;

  ctx = EVP_PKEY_CTX_new_from_name (NULL, "EC", NULL);
  bld = OSSL_PARAM_BLD_new ();
  if (ctx == NULL || bld == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no peer key context"));
      return NULL;
    }

  if (OSSL_PARAM_BLD_push_utf8_string (bld, OSSL_PKEY_PARAM_GROUP_NAME, "prime256v1", 0) != 1 ||
      OSSL_PARAM_BLD_push_octet_string (bld, OSSL_PKEY_PARAM_PUB_KEY, peer_public_key,
                                        FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE) != 1)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("peer key params failed"));
      return NULL;
    }

  params = OSSL_PARAM_BLD_to_param (bld);
  if (params == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("peer key params failed"));
      return NULL;
    }

  if (EVP_PKEY_fromdata_init (ctx) != 1 ||
      EVP_PKEY_fromdata (ctx, &peer, EVP_PKEY_PUBLIC_KEY, params) != 1)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("peer key rejected"));
      return NULL;
    }

  return peer;
}

static EVP_PKEY *
focaltech_moc_transport_own_key_new (const uint8_t *private_key,
                                     GError       **error)
{
  g_autoptr(EVP_PKEY_CTX) ctx = NULL;
  g_autoptr(OSSL_PARAM_BLD) bld = NULL;
  g_autoptr(OSSL_PARAM) params = NULL;
  g_autoptr(BIGNUM) priv = NULL;
  EVP_PKEY *own = NULL;

  ctx = EVP_PKEY_CTX_new_from_name (NULL, "EC", NULL);
  bld = OSSL_PARAM_BLD_new ();

  priv = BN_secure_new ();
  if (priv != NULL &&
      BN_bin2bn (private_key, FOCALTECH_MOC_TRANSPORT_PRIVATE_KEY_SIZE, priv) == NULL)
    g_clear_pointer (&priv, BN_clear_free);

  if (ctx == NULL || bld == NULL || priv == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no own key context"));
      return NULL;
    }

  if (OSSL_PARAM_BLD_push_utf8_string (bld, OSSL_PKEY_PARAM_GROUP_NAME, "prime256v1", 0) != 1 ||
      OSSL_PARAM_BLD_push_BN (bld, OSSL_PKEY_PARAM_PRIV_KEY, priv) != 1)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("own key params failed"));
      return NULL;
    }

  params = OSSL_PARAM_BLD_to_param (bld);
  if (params == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("own key params failed"));
      return NULL;
    }

  if (EVP_PKEY_fromdata_init (ctx) != 1 ||
      EVP_PKEY_fromdata (ctx, &own, EVP_PKEY_KEYPAIR, params) != 1)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("own key rejected"));
      return NULL;
    }

  return own;
}

static gboolean
focaltech_moc_transport_key_agreement (const uint8_t *private_key,
                                       const uint8_t *peer_public_key,
                                       uint8_t       *shared_secret,
                                       GError       **error)
{
  g_autoptr(EVP_PKEY) own = NULL;
  g_autoptr(EVP_PKEY) peer = NULL;
  g_autoptr(EVP_PKEY_CTX) ctx = NULL;
  gsize secret_sz = FOCALTECH_MOC_TRANSPORT_SHARED_SECRET_SIZE;

  own = focaltech_moc_transport_own_key_new (private_key, error);
  if (own == NULL)
    return FALSE;

  peer = focaltech_moc_transport_peer_key_new (peer_public_key, error);
  if (peer == NULL)
    return FALSE;

  ctx = EVP_PKEY_CTX_new_from_pkey (NULL, own, NULL);
  if (ctx == NULL)
    {
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("no derive context"));
      return FALSE;
    }

  if (EVP_PKEY_derive_init (ctx) != 1 ||
      EVP_PKEY_derive_set_peer (ctx, peer) != 1 ||
      EVP_PKEY_derive (ctx, shared_secret, &secret_sz) != 1 ||
      secret_sz != FOCALTECH_MOC_TRANSPORT_SHARED_SECRET_SIZE)
    {
      focaltech_moc_transport_clear (shared_secret,
                                     FOCALTECH_MOC_TRANSPORT_SHARED_SECRET_SIZE);
      g_propagate_error (error, focaltech_moc_transport_openssl_error ("ECDH failed"));
      return FALSE;
    }

  return TRUE;
}

static gboolean
focaltech_moc_transport_derive_keys (const uint8_t             *shared_secret,
                                     const uint8_t             *public_key_host,
                                     const uint8_t             *public_key_device,
                                     FocaltechMocTransportKeys *keys,
                                     GError                   **error)
{
  static const struct
  {
    const gchar *label;
    gsize        offset;
  } derivations[] = {
    { "AES_KEY_D2M", G_STRUCT_OFFSET (FocaltechMocTransportKeys, aes_d2m) },
    { "MAC_KEY_D2M", G_STRUCT_OFFSET (FocaltechMocTransportKeys, mac_d2m) },
    { "IV__KEY_D2M", G_STRUCT_OFFSET (FocaltechMocTransportKeys, iv_d2m) },
    { "AES_KEY_M2D", G_STRUCT_OFFSET (FocaltechMocTransportKeys, aes_m2d) },
    { "MAC_KEY_M2D", G_STRUCT_OFFSET (FocaltechMocTransportKeys, mac_m2d) },
    { "IV__KEY_M2D", G_STRUCT_OFFSET (FocaltechMocTransportKeys, iv_m2d) },
  };
  uint8_t transcript[FOCALTECH_MOC_TRANSPORT_DIGEST_SIZE] = { 0 };
  uint8_t context[FOCALTECH_MOC_TRANSPORT_CONTEXT_SIZE];

  memcpy (context, public_key_host, FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE);
  memcpy (context + FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE, public_key_device,
          FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE);

  if (!focaltech_moc_transport_hmac (shared_secret,
                                     FOCALTECH_MOC_TRANSPORT_SHARED_SECRET_SIZE,
                                     (const uint8_t *) FOCALTECH_MOC_TRANSPORT_EXTRACT_INFO,
                                     strlen (FOCALTECH_MOC_TRANSPORT_EXTRACT_INFO),
                                     transcript, sizeof (transcript), error))
    return FALSE;

  for (gsize i = 0; i < G_N_ELEMENTS (derivations); i++)
    {
      if (!focaltech_moc_transport_kdf_expand (transcript, sizeof (transcript),
                                               derivations[i].label,
                                               context, sizeof (context),
                                               (uint8_t *) keys + derivations[i].offset,
                                               FOCALTECH_MOC_TRANSPORT_KEY_SIZE, error))
        {
          focaltech_moc_transport_clear (transcript, sizeof (transcript));
          focaltech_moc_transport_keys_clear (keys);
          return FALSE;
        }
    }

  focaltech_moc_transport_clear (transcript, sizeof (transcript));

  return TRUE;
}

static gboolean
focaltech_moc_transport_key_confirm_tag (const FocaltechMocTransportKeys *keys,
                                         gboolean                         host_role,
                                         const uint8_t                   *public_key_host,
                                         const uint8_t                   *public_key_device,
                                         uint8_t                         *tag,
                                         GError                         **error)
{
  g_autoptr(GByteArray) input = g_byte_array_new ();
  const gchar *label = host_role ?
                       FOCALTECH_MOC_TRANSPORT_KC_LABEL_HOST :
                       FOCALTECH_MOC_TRANSPORT_KC_LABEL_DEVICE;
  const uint8_t *key = host_role ? keys->mac_d2m : keys->mac_m2d;

  g_byte_array_append (input, (const uint8_t *) label, strlen (label));
  g_byte_array_append (input, public_key_host, FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE);
  g_byte_array_append (input, public_key_device, FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE);

  return focaltech_moc_transport_hmac (key, FOCALTECH_MOC_TRANSPORT_KEY_SIZE,
                                       input->data, input->len,
                                       tag, FOCALTECH_MOC_TRANSPORT_KC_SIZE, error);
}

static uint8_t
focaltech_moc_transport_bcc (const uint8_t *data, gsize datasz)
{
  uint8_t bcc = 0;

  for (gsize i = 0; i < datasz; i++)
    bcc ^= data[i];

  return bcc;
}

static GByteArray *
focaltech_moc_transport_cipher_frame_new (const FocaltechMocTransportKeys *keys,
                                          uint32_t                         sequence,
                                          const uint8_t                   *plaintext,
                                          gsize                            plaintext_sz,
                                          GError                         **error)
{
  g_autoptr(GByteArray) frame = g_byte_array_new ();
  g_autofree uint8_t *encrypted = NULL;
  uint8_t iv[FOCALTECH_MOC_TRANSPORT_IV_SIZE] = { 0 };
  uint8_t mac[FOCALTECH_MOC_TRANSPORT_MAC_SIZE] = { 0 };
  uint8_t header[FOCALTECH_MOC_TRANSPORT_CIPHER_HEADER_SIZE];
  uint16_t length;
  uint8_t bcc;

  if (plaintext_sz == 0 || plaintext_sz > FOCALTECH_MOC_TRANSPORT_MAX_PLAINTEXT_SIZE)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "cipher plaintext size %zu", plaintext_sz));
      return NULL;
    }

  if (!focaltech_moc_transport_derive_iv (keys->iv_d2m, sequence, iv, error))
    return NULL;

  encrypted = g_malloc0 (plaintext_sz);
  if (!focaltech_moc_transport_aes_ctr (keys->aes_d2m, iv, plaintext, plaintext_sz,
                                        encrypted, error))
    {
      focaltech_moc_transport_clear (iv, sizeof (iv));
      return NULL;
    }
  focaltech_moc_transport_clear (iv, sizeof (iv));

  /* Len counts Sequence through BCC. */
  length = (uint16_t) (sizeof (sequence) + plaintext_sz +
                       FOCALTECH_MOC_TRANSPORT_MAC_SIZE + 1);

  header[0] = FOCALTECH_MOC_TRANSPORT_HEAD_CIPHER;
  header[1] = (uint8_t) (length >> 8);
  header[2] = (uint8_t) length;
  header[3] = (uint8_t) (sequence >> 24);
  header[4] = (uint8_t) (sequence >> 16);
  header[5] = (uint8_t) (sequence >> 8);
  header[6] = (uint8_t) sequence;

  g_byte_array_append (frame, header, sizeof (header));
  g_byte_array_append (frame, encrypted, plaintext_sz);

  if (!focaltech_moc_transport_hmac (keys->mac_d2m, FOCALTECH_MOC_TRANSPORT_KEY_SIZE,
                                     frame->data, frame->len,
                                     mac, sizeof (mac), error))
    return NULL;

  g_byte_array_append (frame, mac, sizeof (mac));
  focaltech_moc_transport_clear (mac, sizeof (mac));

  bcc = focaltech_moc_transport_bcc (frame->data + 1, frame->len - 1);
  g_byte_array_append (frame, &bcc, sizeof (bcc));

  return g_steal_pointer (&frame);
}

static GByteArray *
focaltech_moc_transport_cipher_frame_parse (const FocaltechMocTransportKeys *keys,
                                            uint32_t                         expected_sequence,
                                            const uint8_t                   *frame,
                                            gsize                            framesz,
                                            GError                         **error)
{
  g_autoptr(GByteArray) plaintext = NULL;
  uint8_t iv[FOCALTECH_MOC_TRANSPORT_IV_SIZE] = { 0 };
  uint8_t mac[FOCALTECH_MOC_TRANSPORT_MAC_SIZE] = { 0 };
  gsize encrypted_sz;
  gsize mac_offset;
  uint16_t length;
  uint32_t sequence;

  if (framesz < FOCALTECH_MOC_TRANSPORT_CIPHER_HEADER_SIZE + 1 +
      FOCALTECH_MOC_TRANSPORT_MAC_SIZE + 1 ||
      framesz > FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE ||
      frame[0] != FOCALTECH_MOC_TRANSPORT_HEAD_CIPHER)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "not a cipher frame: size=%zu head=0x%02x",
                                                   framesz, framesz > 0 ? frame[0] : 0));
      return NULL;
    }

  length = (uint16_t) ((frame[1] << 8) | frame[2]);
  if (length < sizeof (sequence) + 1 + FOCALTECH_MOC_TRANSPORT_MAC_SIZE + 1 ||
      framesz != (gsize) length + 3)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "cipher frame size %zu for len %u",
                                                   framesz, length));
      return NULL;
    }

  if (focaltech_moc_transport_bcc (frame + 1, framesz - 2) != frame[framesz - 1])
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "cipher frame BCC mismatch"));
      return NULL;
    }

  encrypted_sz = length - sizeof (sequence) - FOCALTECH_MOC_TRANSPORT_MAC_SIZE - 1;
  mac_offset = FOCALTECH_MOC_TRANSPORT_CIPHER_HEADER_SIZE + encrypted_sz;

  if (!focaltech_moc_transport_hmac (keys->mac_m2d, FOCALTECH_MOC_TRANSPORT_KEY_SIZE,
                                     frame, mac_offset, mac, sizeof (mac), error))
    return NULL;

  if (CRYPTO_memcmp (mac, frame + mac_offset, sizeof (mac)) != 0)
    {
      focaltech_moc_transport_clear (mac, sizeof (mac));
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                                   "cipher frame MAC mismatch"));
      return NULL;
    }
  focaltech_moc_transport_clear (mac, sizeof (mac));

  sequence = ((uint32_t) frame[3] << 24) | ((uint32_t) frame[4] << 16) |
             ((uint32_t) frame[5] << 8) | (uint32_t) frame[6];

  if (sequence != expected_sequence)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                                   "cipher frame sequence %u wanted %u",
                                                   sequence, expected_sequence));
      return NULL;
    }

  if (sequence >= FOCALTECH_MOC_TRANSPORT_REKEY_THRESHOLD)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                                   "cipher frame sequence %u needs rekey",
                                                   sequence));
      return NULL;
    }

  if (!focaltech_moc_transport_derive_iv (keys->iv_m2d, sequence, iv, error))
    return NULL;

  plaintext = g_byte_array_sized_new (encrypted_sz);
  g_byte_array_set_size (plaintext, encrypted_sz);

  if (!focaltech_moc_transport_aes_ctr (keys->aes_m2d, iv,
                                        frame + FOCALTECH_MOC_TRANSPORT_CIPHER_HEADER_SIZE,
                                        encrypted_sz, plaintext->data, error))
    {
      focaltech_moc_transport_clear (iv, sizeof (iv));
      return NULL;
    }
  focaltech_moc_transport_clear (iv, sizeof (iv));

  return g_steal_pointer (&plaintext);
}

#define FOCALTECH_MOC_TRANSPORT_CMD_KEY_EXCHANGE 0xB0
#define FOCALTECH_MOC_TRANSPORT_CMD_KEY_CONFIRM 0xB1
#define FOCALTECH_MOC_TRANSPORT_STATUS_OK 0x04

typedef enum {
  FOCALTECH_MOC_TRANSPORT_STATE_IDLE,
  FOCALTECH_MOC_TRANSPORT_STATE_KEY_CONFIRM_PENDING,
  FOCALTECH_MOC_TRANSPORT_STATE_ACTIVE,
} FocaltechMocTransportState;

typedef struct
{
  FocaltechMocTransportState state;
  FocaltechMocTransportKeys  keys;
  uint8_t                    private_key[FOCALTECH_MOC_TRANSPORT_PRIVATE_KEY_SIZE];
  uint8_t                    public_key_host[FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE];
  uint8_t                    public_key_device[FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE];
  uint32_t                   tx_sequence;
  uint32_t                   rx_sequence;
  uint8_t                    tx_message_id;
  uint8_t                    rx_message_id;
} FocaltechMocTransportSession;

struct _FocaltechMocTransport
{
  FocaltechMocTransportSession session;
  gboolean                     fixed_key;
  uint8_t                      fixed_private_key[FOCALTECH_MOC_TRANSPORT_PRIVATE_KEY_SIZE];
  uint8_t                      fixed_public_key[FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE];
};

FocaltechMocTransport *
focaltech_moc_transport_new (void)
{
  return g_new0 (FocaltechMocTransport, 1);
}

void
focaltech_moc_transport_free (FocaltechMocTransport *self)
{
  if (self == NULL)
    return;

  focaltech_moc_transport_clear (self, sizeof (*self));
  g_free (self);
}

void
focaltech_moc_transport_set_fixed_key (FocaltechMocTransport *self,
                                       const uint8_t         *private_key,
                                       const uint8_t         *public_key)
{
  memcpy (self->fixed_private_key, private_key, sizeof (self->fixed_private_key));
  memcpy (self->fixed_public_key, public_key, sizeof (self->fixed_public_key));
  self->fixed_key = TRUE;
}

gboolean
focaltech_moc_transport_is_active (FocaltechMocTransport *self)
{
  return self->session.state == FOCALTECH_MOC_TRANSPORT_STATE_ACTIVE;
}

void
focaltech_moc_transport_reset (FocaltechMocTransport *self)
{
  focaltech_moc_transport_clear (&self->session, sizeof (self->session));
}

static uint8_t *
focaltech_moc_transport_plain_frame (uint8_t        code,
                                     const uint8_t *payload,
                                     gsize          payload_sz,
                                     gsize         *framesz)
{
  gsize len = payload_sz + 1;
  uint8_t *frame = g_malloc0 (len + 4);

  frame[0] = FOCALTECH_MOC_TRANSPORT_HEAD_PLAIN;
  frame[1] = (uint8_t) (len >> 8);
  frame[2] = (uint8_t) len;
  frame[3] = code;
  memcpy (frame + 4, payload, payload_sz);
  frame[len + 3] = focaltech_moc_transport_bcc (frame + 1, len + 2);

  *framesz = len + 4;

  return frame;
}

GByteArray *
focaltech_moc_transport_key_exchange_request (FocaltechMocTransport *self,
                                              GError               **error)
{
  g_autofree uint8_t *frame = NULL;
  gsize framesz = 0;

  if (self->session.state != FOCALTECH_MOC_TRANSPORT_STATE_IDLE)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key exchange in state %d", self->session.state));
      return NULL;
    }

  if (self->fixed_key)
    {
      memcpy (self->session.private_key, self->fixed_private_key,
              sizeof (self->session.private_key));
      memcpy (self->session.public_key_host, self->fixed_public_key,
              sizeof (self->session.public_key_host));
    }
  else if (!focaltech_moc_transport_generate_key (self->session.public_key_host,
                                                  self->session.private_key, error))
    {
      return NULL;
    }

  frame = focaltech_moc_transport_plain_frame (FOCALTECH_MOC_TRANSPORT_CMD_KEY_EXCHANGE,
                                               self->session.public_key_host,
                                               sizeof (self->session.public_key_host),
                                               &framesz);

  return g_byte_array_append (g_byte_array_new (), frame, framesz);
}

gboolean
focaltech_moc_transport_key_exchange_reply (FocaltechMocTransport *self,
                                            const uint8_t         *buf,
                                            gsize                  bufsz,
                                            GError               **error)
{
  uint8_t shared_secret[FOCALTECH_MOC_TRANSPORT_SHARED_SECRET_SIZE] = { 0 };
  gsize payload_len;
  gboolean derived;

  if (self->session.state != FOCALTECH_MOC_TRANSPORT_STATE_IDLE)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key exchange reply in state %d",
                                                   self->session.state));
      return FALSE;
    }

  /* Head || Len(2) || Status || Data || BCC, Len = sizeof(Data) + 1. */
  if (bufsz < 5 || buf[0] != FOCALTECH_MOC_TRANSPORT_HEAD_PLAIN)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key exchange reply size %zu head 0x%02x",
                                                   bufsz, bufsz > 0 ? buf[0] : 0));
      return FALSE;
    }

  payload_len = ((gsize) buf[1] << 8) | buf[2];
  if (payload_len == 0 || payload_len + 4 != bufsz ||
      focaltech_moc_transport_bcc (buf + 1, payload_len + 2) != buf[bufsz - 1])
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key exchange reply framing: len %zu size %zu",
                                                   payload_len, bufsz));
      return FALSE;
    }

  if (buf[3] != FOCALTECH_MOC_TRANSPORT_STATUS_OK)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key exchange refused: status 0x%02x", buf[3]));
      return FALSE;
    }

  /* 0x04 denotes an uncompressed EC point. */
  if (payload_len != FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE + 1 || buf[4] != 0x04)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key exchange reply key: len %zu form 0x%02x",
                                                   payload_len, buf[4]));
      return FALSE;
    }

  memcpy (self->session.public_key_device, buf + 4, sizeof (self->session.public_key_device));

  if (!focaltech_moc_transport_key_agreement (self->session.private_key, self->session.public_key_device,
                                              shared_secret, error))
    return FALSE;

  derived = focaltech_moc_transport_derive_keys (shared_secret,
                                                 self->session.public_key_host,
                                                 self->session.public_key_device,
                                                 &self->session.keys, error);
  focaltech_moc_transport_clear (shared_secret, sizeof (shared_secret));
  focaltech_moc_transport_clear (self->session.private_key, sizeof (self->session.private_key));
  if (!derived)
    return FALSE;

  self->session.tx_sequence = 0;
  self->session.rx_sequence = 0;
  self->session.tx_message_id = 0;
  self->session.rx_message_id = 0;
  self->session.state = FOCALTECH_MOC_TRANSPORT_STATE_KEY_CONFIRM_PENDING;

  return TRUE;
}

static GByteArray *
focaltech_moc_transport_send_frame (FocaltechMocTransport *self,
                                    const uint8_t         *payload,
                                    gsize                  payload_sz,
                                    GError               **error)
{
  GByteArray *frame;

  if (self->session.tx_sequence >= FOCALTECH_MOC_TRANSPORT_REKEY_THRESHOLD)
    {
      focaltech_moc_transport_reset (self);
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "transmit sequence needs rekey"));
      return NULL;
    }

  frame = focaltech_moc_transport_cipher_frame_new (&self->session.keys,
                                                    self->session.tx_sequence,
                                                    payload, payload_sz, error);
  if (frame == NULL)
    return NULL;

  self->session.tx_sequence++;

  return frame;
}

static GByteArray *
focaltech_moc_transport_receive_frame (FocaltechMocTransport *self,
                                       const uint8_t         *buf,
                                       gsize                  bufsz,
                                       GError               **error)
{
  GByteArray *plaintext;

  plaintext = focaltech_moc_transport_cipher_frame_parse (&self->session.keys, self->session.rx_sequence,
                                                          buf, bufsz, error);
  if (plaintext == NULL)
    return NULL;

  self->session.rx_sequence++;

  return plaintext;
}

GByteArray *
focaltech_moc_transport_key_confirm_request (FocaltechMocTransport *self,
                                             GError               **error)
{
  uint8_t payload[1 + FOCALTECH_MOC_TRANSPORT_KC_SIZE];

  if (self->session.state != FOCALTECH_MOC_TRANSPORT_STATE_KEY_CONFIRM_PENDING)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key confirm in state %d", self->session.state));
      return NULL;
    }

  payload[0] = FOCALTECH_MOC_TRANSPORT_CMD_KEY_CONFIRM;
  if (!focaltech_moc_transport_key_confirm_tag (&self->session.keys, TRUE,
                                                self->session.public_key_host,
                                                self->session.public_key_device,
                                                payload + 1, error))
    return NULL;

  return focaltech_moc_transport_send_frame (self, payload, sizeof (payload), error);
}

gboolean
focaltech_moc_transport_key_confirm_reply (FocaltechMocTransport *self,
                                           const uint8_t         *buf,
                                           gsize                  bufsz,
                                           GError               **error)
{
  uint8_t expected[FOCALTECH_MOC_TRANSPORT_KC_SIZE] = { 0 };

  g_autoptr(GByteArray) payload = NULL;

  if (self->session.state != FOCALTECH_MOC_TRANSPORT_STATE_KEY_CONFIRM_PENDING)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key confirm reply in state %d", self->session.state));
      return FALSE;
    }

  payload = focaltech_moc_transport_receive_frame (self, buf, bufsz, error);
  if (payload == NULL)
    return FALSE;

  if (payload->len != 1 + FOCALTECH_MOC_TRANSPORT_KC_SIZE ||
      payload->data[0] != FOCALTECH_MOC_TRANSPORT_STATUS_OK)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "key confirm reply size %u status 0x%02x",
                                                   payload->len,
                                                   payload->len > 0 ? payload->data[0] : 0));
      return FALSE;
    }

  if (!focaltech_moc_transport_key_confirm_tag (&self->session.keys, FALSE,
                                                self->session.public_key_host,
                                                self->session.public_key_device,
                                                expected, error))
    return FALSE;

  if (CRYPTO_memcmp (payload->data + 1, expected, sizeof (expected)) != 0)
    {
      focaltech_moc_transport_reset (self);
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                                   "key confirm mismatch"));
      return FALSE;
    }

  self->session.state = FOCALTECH_MOC_TRANSPORT_STATE_ACTIVE;

  return TRUE;
}

GByteArray *
focaltech_moc_transport_wrap (FocaltechMocTransport *self,
                              const uint8_t         *frame,
                              gsize                  framesz,
                              GError               **error)
{
  g_autofree uint8_t *payload = NULL;
  GByteArray *wrapped;
  gsize inner_sz;
  gsize payload_sz;

  if (!focaltech_moc_transport_is_active (self))
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "transport not active"));
      return NULL;
    }

  if (framesz < 5 || frame[0] != FOCALTECH_MOC_TRANSPORT_HEAD_PLAIN)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "not a plain frame: size=%zu head=0x%02x",
                                                   framesz, framesz > 0 ? frame[0] : 0));
      return NULL;
    }

  inner_sz = (gsize) (((uint16_t) frame[1] << 8) | frame[2]);
  if (inner_sz == 0 || inner_sz + 4 > framesz)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "plain frame len %zu for size %zu",
                                                   inner_sz, framesz));
      return NULL;
    }

  payload_sz = inner_sz + FOCALTECH_MOC_TRANSPORT_FRAGMENT_HEADER_SIZE;
  if (payload_sz > FOCALTECH_MOC_TRANSPORT_MAX_PLAINTEXT_SIZE)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "command too large to wrap: %zu", inner_sz));
      return NULL;
    }

  payload = g_malloc0 (payload_sz);
  payload[0] = 0x00;
  payload[1] = self->session.tx_message_id;
  payload[2] = 0x00;
  payload[3] = 0x01;
  memcpy (payload + FOCALTECH_MOC_TRANSPORT_FRAGMENT_HEADER_SIZE, frame + 3, inner_sz);

  wrapped = focaltech_moc_transport_send_frame (self, payload, payload_sz, error);
  if (wrapped != NULL)
    self->session.tx_message_id++;

  return wrapped;
}

static GByteArray *
focaltech_moc_transport_plain_frame_array (GByteArray *inner)
{
  g_autofree uint8_t *frame = NULL;
  gsize framesz = 0;

  frame = focaltech_moc_transport_plain_frame (inner->data[0], inner->data + 1,
                                               inner->len - 1, &framesz);

  return g_byte_array_append (g_byte_array_new (), frame, framesz);
}

GByteArray *
focaltech_moc_transport_unwrap (FocaltechMocTransport *self,
                                const uint8_t         *buf,
                                gsize                  bufsz,
                                GError               **error)
{
  g_autoptr(GByteArray) payload = NULL;

  if (!focaltech_moc_transport_is_active (self))
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "transport not active"));
      return NULL;
    }

  payload = focaltech_moc_transport_receive_frame (self, buf, bufsz, error);
  if (payload == NULL)
    return NULL;

  if (payload->len <= FOCALTECH_MOC_TRANSPORT_FRAGMENT_HEADER_SIZE)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "reply carries no command: %u bytes",
                                                   payload->len));
      return NULL;
    }

  /* All supported replies fit in one frame. */
  if (payload->data[0] != 0x00 || payload->data[2] != 0x00 || payload->data[3] != 0x01)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "fragmented reply: more=%u index=%u count=%u",
                                                   payload->data[0], payload->data[2],
                                                   payload->data[3]));
      return NULL;
    }

  /* One reply ID per command. */
  if (payload->data[1] != self->session.rx_message_id)
    {
      g_propagate_error (error,
                         fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                   "reply message id %u wanted %u",
                                                   payload->data[1],
                                                   self->session.rx_message_id));
      return NULL;
    }
  self->session.rx_message_id++;

  g_byte_array_remove_range (payload, 0, FOCALTECH_MOC_TRANSPORT_FRAGMENT_HEADER_SIZE);

  return focaltech_moc_transport_plain_frame_array (payload);
}
