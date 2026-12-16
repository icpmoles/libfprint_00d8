/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "drivers/fpca921/fpca921-key.h"

#include <gio/gio.h>
#include <openssl/core_names.h>
#include <openssl/evp.h>
#include <openssl/params.h>
#include <string.h>

static void
hex_to_bytes (const char *hex, uint8_t *out, size_t len)
{
  size_t i;

  g_assert_cmpuint (strlen (hex), ==, len * 2);
  for (i = 0; i < len; i++)
    {
      int hi = g_ascii_xdigit_value (hex[i * 2]);
      int lo = g_ascii_xdigit_value (hex[i * 2 + 1]);

      g_assert_cmpint (hi, >=, 0);
      g_assert_cmpint (lo, >=, 0);
      out[i] = (uint8_t) ((hi << 4) | lo);
    }
}

static uint32_t
read_le32 (const uint8_t *p)
{
  return (uint32_t) p[0] |
         ((uint32_t) p[1] << 8) |
         ((uint32_t) p[2] << 16) |
         ((uint32_t) p[3] << 24);
}

static void
compute_hmac_sha256 (const uint8_t *key,
                     size_t         key_len,
                     const uint8_t *msg,
                     size_t         msg_len,
                     uint8_t        out[32])
{
  EVP_MAC *mac = EVP_MAC_fetch (NULL, "HMAC", NULL);
  EVP_MAC_CTX *ctx;
  char digest[] = "SHA256";
  OSSL_PARAM params[2];
  size_t out_len = 0;

  g_assert_nonnull (mac);
  ctx = EVP_MAC_CTX_new (mac);
  g_assert_nonnull (ctx);

  params[0] = OSSL_PARAM_construct_utf8_string (OSSL_MAC_PARAM_DIGEST, digest, 0);
  params[1] = OSSL_PARAM_construct_end ();

  g_assert_cmpint (EVP_MAC_init (ctx, key, key_len, params), ==, 1);
  g_assert_cmpint (EVP_MAC_update (ctx, msg, msg_len), ==, 1);
  g_assert_cmpint (EVP_MAC_final (ctx, out, &out_len, 32), ==, 1);
  g_assert_cmpuint (out_len, ==, 32);

  EVP_MAC_CTX_free (ctx);
  EVP_MAC_free (mac);
}

static void
encrypt_aes256_cbc_nopad (const uint8_t key[32],
                          const uint8_t iv[16],
                          const uint8_t in[32],
                          uint8_t       out[32])
{
  EVP_CIPHER_CTX *ctx = EVP_CIPHER_CTX_new ();
  int out_len = 0;
  int final_len = 0;

  g_assert_nonnull (ctx);
  g_assert_cmpint (EVP_EncryptInit_ex2 (ctx, EVP_aes_256_cbc (), key, iv, NULL), ==, 1);
  g_assert_cmpint (EVP_CIPHER_CTX_set_padding (ctx, 0), ==, 1);
  g_assert_cmpint (EVP_EncryptUpdate (ctx, out, &out_len, in, 32), ==, 1);
  g_assert_cmpint (out_len, ==, 32);
  g_assert_cmpint (EVP_EncryptFinal_ex (ctx, out + out_len, &final_len), ==, 1);
  g_assert_cmpint (final_len, ==, 0);
  EVP_CIPHER_CTX_free (ctx);
}

static void
assert_all_zero (const uint8_t *buf, size_t len)
{
  size_t i;

  for (i = 0; i < len; i++)
    g_assert_cmpuint (buf[i], ==, 0);
}

static gboolean
has_nonzero (const uint8_t *buf, size_t len)
{
  size_t i;

  for (i = 0; i < len; i++)
    if (buf[i] != 0)
      return TRUE;
  return FALSE;
}

static void
test_generated_packet_matches_reference (void)
{
  static const char *const expected_local_hex =
    "895e04cb72d101ac98fd2589f656a64dc929d4219f97fd58aa645a1f71ad5c6d";
  static const char *const expected_hmac_hex =
    "55c1ea29224bebfd770491b10b681d4fd5141f320feccf79e0f4aecc7ba113f8";
  static const char *const expected_crypt_hex =
    "c79e765c8b53b301408ce9a0f99084b393c9fc84e8339032c5a6c9732b6663fe";
  static const char *const expected_iv_hex =
    "7cf6431fd8ea04e0f3a1f4df043fbffb";

  static const uint8_t info_1[25] = {
    0x00, 0x00, 0x00, 0x01,
    'a', 'p', 'p', 'l', 'i', 'c', 'a', 't', 'i', 'o', 'n', ' ',
    'k', 'e', 'y', 's', 0x00,
    0x00, 0x00, 0x02, 0x00
  };
  static const uint8_t info_2[25] = {
    0x00, 0x00, 0x00, 0x02,
    'a', 'p', 'p', 'l', 'i', 'c', 'a', 't', 'i', 'o', 'n', ' ',
    'k', 'e', 'y', 's', 0x00,
    0x00, 0x00, 0x02, 0x00
  };
  static const uint8_t iv_info[7] = { 'i', 'v', 0x00, 0x20, 0x20, 0xf0, 0x0d };

  uint8_t local_key[32], expected_local[32];
  uint8_t hmac_key[32], expected_hmac[32];
  uint8_t crypt_key[32], expected_crypt[32];
  uint8_t iv_full[32], expected_iv[16];
  unsigned int md_len = 0;

  g_assert_cmpint (EVP_Digest ("FPC_SEALING_KEY", 16, local_key, &md_len,
                               EVP_sha256 (), NULL), ==, 1);
  g_assert_cmpuint (md_len, ==, 32);
  hex_to_bytes (expected_local_hex, expected_local, 32);
  g_assert_cmpmem (local_key, 32, expected_local, 32);

  compute_hmac_sha256 (local_key, 32, info_1, sizeof info_1, hmac_key);
  hex_to_bytes (expected_hmac_hex, expected_hmac, 32);
  g_assert_cmpmem (hmac_key, 32, expected_hmac, 32);

  compute_hmac_sha256 (local_key, 32, info_2, sizeof info_2, crypt_key);
  hex_to_bytes (expected_crypt_hex, expected_crypt, 32);
  g_assert_cmpmem (crypt_key, 32, expected_crypt, 32);

  compute_hmac_sha256 (hmac_key, 32, iv_info, sizeof iv_info, iv_full);
  hex_to_bytes (expected_iv_hex, expected_iv, 16);
  g_assert_cmpmem (iv_full, 16, expected_iv, 16);

  g_autoptr(GError) error = NULL;

  /* Generate a fresh packet and verify ciphertext + HMAC against KDF constants. */
  g_autoptr(GBytes) packet = NULL;
  struct a921_tls_psk psk = { 0 };
  gsize packet_len = 0;
  const uint8_t *raw;
  uint8_t expected_ct[32];
  uint8_t expected_tag[32];
  uint8_t mac_input[13 + 32 + 11];

  g_assert_true (a921_key_generate (&packet, &psk, &error));
  g_assert_no_error (error);
  raw = g_bytes_get_data (packet, &packet_len);
  g_assert_cmpuint (packet_len, ==, A921_KEY_PACKET_SIZE);

  encrypt_aes256_cbc_nopad (expected_crypt, expected_iv, psk.key, expected_ct);
  g_assert_cmpmem (raw + 28, 32, expected_ct, 32);

  memcpy (mac_input, "FPC_HMAC_KEY", 13);
  memcpy (mac_input + 13, expected_ct, 32);
  memcpy (mac_input + 45, "FPC_KEY_AAD", 11);
  compute_hmac_sha256 (expected_hmac, 32, mac_input, sizeof mac_input, expected_tag);
  g_assert_cmpmem (raw + 87, 32, expected_tag, 32);

  a921_tls_psk_clear (&psk);
}

static void
test_generate_layout_and_randomness (void)
{
  g_autoptr(GError) error = NULL;
  g_autoptr(GBytes) p1 = NULL;
  g_autoptr(GBytes) p2 = NULL;
  struct a921_tls_psk k1 = { .identity = "stale", .key = { 0xaa } };
  struct a921_tls_psk k2 = { 0 };
  const uint8_t *d1, *d2;
  gsize l1 = 0, l2 = 0;

  /* Argument validation and clearing of caller-supplied k1 on bad call. */
  g_assert_false (a921_key_generate (NULL, &k1, &error));
  g_assert_error (error, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT);
  g_assert_null (k1.identity);
  assert_all_zero (k1.key, sizeof k1.key);
  g_clear_error (&error);

  g_assert_false (a921_key_generate (&p1, NULL, &error));
  g_assert_error (error, G_IO_ERROR, G_IO_ERROR_INVALID_ARGUMENT);
  g_assert_null (p1);
  g_clear_error (&error);

  g_assert_true (a921_key_generate (&p1, &k1, &error));
  g_assert_no_error (error);
  g_assert_true (a921_key_generate (&p2, &k2, &error));
  g_assert_no_error (error);

  d1 = g_bytes_get_data (p1, &l1);
  d2 = g_bytes_get_data (p2, &l2);
  g_assert_cmpuint (l1, ==, A921_KEY_PACKET_SIZE);
  g_assert_cmpuint (l2, ==, A921_KEY_PACKET_SIZE);

  g_assert_cmpuint (read_le32 (d1 + 0), ==, 0x0dec0dedu);
  g_assert_cmpuint (read_le32 (d1 + 4), ==, 28);
  g_assert_cmpuint (read_le32 (d1 + 8), ==, 32);
  g_assert_cmpuint (read_le32 (d1 + 12), ==, 76);
  g_assert_cmpuint (read_le32 (d1 + 16), ==, 11);
  g_assert_cmpuint (read_le32 (d1 + 20), ==, 87);
  g_assert_cmpuint (read_le32 (d1 + 24), ==, 32);
  g_assert_cmpmem (d1 + 76, 11, "FPC_KEY_AAD", 11);

  g_assert_cmpstr (k1.identity, ==, A921_KEY_PSK_IDENTITY);
  g_assert_cmpstr (k2.identity, ==, A921_KEY_PSK_IDENTITY);
  g_assert_true (has_nonzero (k1.key, sizeof k1.key));
  g_assert_true (has_nonzero (d1 + 60, 16));

  g_assert_cmpint (memcmp (k1.key, k2.key, A921_KEY_PSK_SIZE), !=, 0);
  g_assert_cmpint (memcmp (d1 + 28, d2 + 28, 32), !=, 0);
  g_assert_cmpint (memcmp (d1 + 60, d2 + 60, 16), !=, 0);
  g_assert_cmpint (memcmp (d1 + 87, d2 + 87, 32), !=, 0);

  a921_tls_psk_clear (&k1);
  a921_tls_psk_clear (&k2);
}

static void
test_psk_clear (void)
{
  struct a921_tls_psk psk;

  psk.identity = A921_KEY_PSK_IDENTITY;
  memset (psk.key, 0x5a, sizeof psk.key);

  a921_tls_psk_clear (&psk);
  g_assert_null (psk.identity);
  assert_all_zero (psk.key, sizeof psk.key);

  a921_tls_psk_clear (NULL);
}

int
main (int argc, char *argv[])
{
  g_test_init (&argc, &argv, NULL);

  g_test_add_func ("/fpca921/key/generated-packet-matches-reference", test_generated_packet_matches_reference);
  g_test_add_func ("/fpca921/key/generate-layout-and-randomness", test_generate_layout_and_randomness);
  g_test_add_func ("/fpca921/key/psk-clear", test_psk_clear);

  return g_test_run ();
}
