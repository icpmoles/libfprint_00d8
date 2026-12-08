/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-tls.h"
#include "fpca921-stream.h"
#include "fpca921-usb.h"

#include <assert.h>
#include <string.h>

static unsigned int
server_psk (SSL *ssl, const char *identity, unsigned char *key, unsigned int max)
{
  const struct a921_tls_psk *psk = SSL_get_app_data (ssl);

  if (!identity || strcmp (identity, psk->identity) != 0 || max < sizeof psk->key)
    return 0;

  memcpy (key, psk->key, sizeof psk->key);
  return sizeof psk->key;
}

/* The test transports encrypted bytes across a synthetic USB boundary. */
static void
client_to_sensor (SSL *client, SSL *server)
{
  uint8_t chunk[512];
  int n;

  while ((n = BIO_read (SSL_get_wbio (client), chunk, sizeof chunk)) > 0)
    {
      size_t offset = 0;
      while (offset < (size_t) n)
        {
          struct a921_usb_tls_out out;
          assert (a921_usb_next_tls_out (chunk + offset, (size_t) n - offset, &out));
          assert (out.request == 6 && out.value == 1 && out.index == 0);
          assert (out.payload_size > 0 && out.payload_size <= 56);
          assert (BIO_write (SSL_get_rbio (server), out.payload, (int) out.payload_size)
                  == (int) out.payload_size);
          offset += out.payload_size;
        }
    }
}

static void
sensor_to_client (SSL *server, SSL *client)
{
  uint8_t frame[12 + 1024] = {5};
  int n;

  while ((n = BIO_read (SSL_get_wbio (server), frame + 12, sizeof frame - 12)) > 0)
    {
      size_t size = (size_t) n + 12;
      frame[4] = (uint8_t) size;
      frame[5] = (uint8_t) (size >> 8);
      struct a921_stream wire = {0};
      size_t used, frame_size;
      const uint8_t *complete;
      struct a921_usb_event event;

      assert (a921_stream_read (&wire, frame, 3, &used, &complete, &frame_size)
              == A921_STREAM_NEED_MORE);
      assert (used == 3);
      assert (a921_stream_read (&wire, frame + 3, size - 3, &used, &complete, &frame_size)
              == A921_STREAM_FRAME);
      assert (used == size - 3);
      assert (a921_usb_decode (complete, frame_size, &event) == A921_USB_TLS_BYTES);
      assert (BIO_write (SSL_get_rbio (client), event.payload, (int) event.payload_size)
              == (int) event.payload_size);
    }
}


static bool
handshake (SSL *client, SSL *server)
{
  for (size_t i = 0; i < 32; i++)
    {
      if (SSL_is_init_finished (client) && SSL_is_init_finished (server))
        return true;

      SSL *peers[] = {client, server};
      for (size_t j = 0; j < 2; j++)
        {
          SSL *peer = peers[j];
          if (SSL_is_init_finished (peer))
            continue;
          int rc = SSL_do_handshake (peer);
          if (rc != 1)
            {
              int error = SSL_get_error (peer, rc);
              if (error != SSL_ERROR_WANT_READ && error != SSL_ERROR_WANT_WRITE)
                return false;
            }
          if (peer == client)
            client_to_sensor (client, server);
          else
            sensor_to_client (server, client);
        }
    }
  assert (0 && "handshake made no progress");
  return false;
}

static void
run_case (bool same_key)
{
  struct a921_tls_psk client_psk = {.identity = "synthetic-only", .key = {0xa1}};
  struct a921_tls_psk server_key = client_psk;

  if (!same_key)
    server_key.key[0] ^= 0xff;

  SSL_CTX *ctx = SSL_CTX_new (TLS_server_method ());
  assert (ctx && SSL_CTX_set_min_proto_version (ctx, TLS1_2_VERSION));
  assert (SSL_CTX_set_max_proto_version (ctx, TLS1_2_VERSION));
  assert (SSL_CTX_set_cipher_list (ctx, "PSK-AES128-GCM-SHA256"));
  SSL_CTX_set_psk_server_callback (ctx, server_psk);
  SSL *server = SSL_new (ctx);
  assert (server);
  SSL_set_accept_state (server);
  assert (SSL_set_app_data (server, &server_key));

  SSL *client = a921_tls_client_new (&client_psk);
  assert (client);
  BIO *client_in = BIO_new (BIO_s_mem ()), *client_out = BIO_new (BIO_s_mem ());
  BIO *server_in = BIO_new (BIO_s_mem ()), *server_out = BIO_new (BIO_s_mem ());
  assert (client_in && client_out && server_in && server_out);
  SSL_set_bio (client, client_in, client_out);
  SSL_set_bio (server, server_in, server_out);
  assert (handshake (client, server) == same_key);

  if (same_key)
    {
      static const uint8_t image[11288] = {8, 0, 0, 0, 0x18, 0x2c};
      assert (SSL_version (client) == TLS1_2_VERSION);
      assert (strcmp (SSL_get_cipher_name (client), "PSK-AES128-GCM-SHA256") == 0);
      struct a921_stream stream = {0};
      const uint8_t *frame, *pixels;
      size_t used, size;
      for (size_t offset = 0; offset < sizeof image;)
        {
          size_t amount = sizeof image - offset;
          if (amount > 1024)
            amount = 1024;

          assert (SSL_write (server, image + offset, (int) amount) == (int) amount);
          sensor_to_client (server, client);
          uint8_t chunk[1024];
          int n = SSL_read (client, chunk, sizeof chunk);
          assert (n == (int) amount);
          offset += amount;
          enum a921_stream_result result = a921_stream_read (&stream, chunk,
                                                             (size_t) n, &used, &frame, &size);
          assert (used == amount);
          if (offset == sizeof image)
            {
              assert (result == A921_STREAM_FRAME);
              assert (a921_parse_frame (frame, size, true, &pixels) == A921_IMAGE);
              assert (memcmp (image, frame, sizeof image) == 0);
            }
          else
            {
              assert (result == A921_STREAM_NEED_MORE);
            }
        }
    }

  SSL_free (client);
  SSL_free (server);
  SSL_CTX_free (ctx);
}

int
main (void)
{
  struct a921_tls_psk invalid = {0};

  assert (!a921_tls_client_new (NULL));
  assert (!a921_tls_client_new (&invalid));
  invalid.identity = "";
  assert (!a921_tls_client_new (&invalid));
  run_case (true);
  run_case (false);
  return 0;
}
