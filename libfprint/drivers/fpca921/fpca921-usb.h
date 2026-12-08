/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fpca921-frame.h"

enum a921_usb_kind {
  A921_USB_INVALID,
  A921_USB_INIT,
  A921_USB_TLS_BYTES,
  A921_USB_TOUCH,
  A921_USB_RELEASE
};

struct a921_usb_event
{
  struct
  {
    uint16_t sensor;
    uint16_t hardware;
    uint16_t width;
    uint16_t height;
    uint8_t  firmware[16];
  } init;
  const uint8_t *payload;
  size_t         payload_size;
};

struct a921_usb_tls_out
{
  uint8_t        request;
  uint16_t       value;
  uint16_t       index;
  const uint8_t *payload;
  size_t         payload_size;
};

/* The payload borrows the supplied frame, which must be a complete USB event. */
enum a921_usb_kind a921_usb_decode (const uint8_t         *frame,
                                    size_t                 size,
                                    struct a921_usb_event *event);
/* Forms one vendor/device OUT transfer. Advance the caller's buffer only
 * after the USB layer confirms the exact number of bytes transferred. */
bool a921_usb_next_tls_out (const uint8_t           *data,
                            size_t                   size,
                            struct a921_usb_tls_out *out);
