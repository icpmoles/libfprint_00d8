/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-usb.h"

#include <string.h>

enum {
  INIT_EVENT = 2,
  INIT_EVENT_SIZE = 50,
  TLS_EVENT = 5,
  TLS_DATA_REQUEST = 6,
  TLS_DATA_VALUE = 1,
  TLS_CHUNK_SIZE = 56
};

static uint16_t
read_le16 (const uint8_t *p)
{
  return (uint16_t) (p[0] | p[1] << 8);
}

enum a921_usb_kind
a921_usb_decode (const uint8_t *frame, size_t size, struct a921_usb_event *event)
{
  uint32_t type;

  const uint8_t *unused;

  if (!event)
    return A921_USB_INVALID;
  *event = (struct a921_usb_event){0};
  if (!a921_frame_header (frame, size, &type))
    return A921_USB_INVALID;

  if (type == INIT_EVENT && size == INIT_EVENT_SIZE)
    {
      event->init.sensor = read_le16 (frame + 12);
      event->init.hardware = read_le16 (frame + 14);
      event->init.width = read_le16 (frame + 16);
      event->init.height = read_le16 (frame + 18);
      memcpy (event->init.firmware, frame + 20, sizeof event->init.firmware);
      return A921_USB_INIT;
    }

  if (type == TLS_EVENT && size > A921_HEADER_SIZE)
    {
      event->payload = frame + A921_HEADER_SIZE;
      event->payload_size = size - A921_HEADER_SIZE;
      return A921_USB_TLS_BYTES;
    }

  switch (a921_parse_frame (frame, size, false, &unused))
    {
    case A921_TOUCH:   return A921_USB_TOUCH;

    case A921_RELEASE: return A921_USB_RELEASE;

    case A921_INVALID:
    case A921_IMAGE:   return A921_USB_INVALID;
    }
  return A921_USB_INVALID;
}

bool
a921_usb_next_tls_out (const uint8_t *data, size_t size, struct a921_usb_tls_out *out)
{
  if (!out)
    return false;
  *out = (struct a921_usb_tls_out){0};
  if (!data || !size)
    return false;

  out->request = TLS_DATA_REQUEST;
  out->value = TLS_DATA_VALUE;
  out->payload = data;
  out->payload_size = size < TLS_CHUNK_SIZE ? size : TLS_CHUNK_SIZE;
  return true;
}
