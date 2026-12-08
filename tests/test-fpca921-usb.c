/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-usb.h"
#include <assert.h>
#include <string.h>

int
main (void)
{
  uint8_t init[50] = {2, 0, 0, 0, 50, 0, 0, 0, 0, 0, 0, 0,
                      0xec, 4, 0x31, 3, 64, 0, 176, 0};
  static const uint8_t tls[] = {5, 0, 0, 0, 14, 0, 0, 0, 0, 0, 0, 0, 0xa5, 0xfa};
  static const uint8_t touch[] = {6, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0};
  struct a921_usb_event event;

  assert (a921_usb_decode (init, sizeof init, &event) == A921_USB_INIT);
  assert (event.init.sensor == 0x04ec && event.init.hardware == 0x0331);
  assert (event.init.width == 64 && event.init.height == 176);
  assert (a921_usb_decode (init, sizeof init - 1, &event) == A921_USB_INVALID);
  init[4]--;
  assert (a921_usb_decode (init, sizeof init - 1, &event) == A921_USB_INVALID);
  init[4]++;
  init[8] = 1;
  assert (a921_usb_decode (init, sizeof init, &event) == A921_USB_INVALID);
  assert (a921_usb_decode (tls, sizeof tls, &event) == A921_USB_TLS_BYTES);
  assert (event.payload == tls + 12 && event.payload_size == 2);
  assert (a921_usb_decode (touch, sizeof touch, &event) == A921_USB_TOUCH);
  assert (!event.payload && !event.payload_size);
  static const uint8_t empty_tls[] = {5, 0, 0, 0, 12};
  static const uint8_t clear_image[11288] = {8, 0, 0, 0, 0x18, 0x2c};
  uint8_t empty[12] = {0};
  memcpy (empty, empty_tls, sizeof empty_tls);
  assert (a921_usb_decode (empty, sizeof empty, &event) == A921_USB_INVALID);
  assert (a921_usb_decode (clear_image, sizeof clear_image, &event) == A921_USB_INVALID);
  assert (a921_usb_decode (NULL, 0, &event) == A921_USB_INVALID);
  assert (a921_usb_decode (tls, sizeof tls, NULL) == A921_USB_INVALID);

  uint8_t outbound[113] = {0};
  struct a921_usb_tls_out out;
  assert (!a921_usb_next_tls_out (NULL, 1, &out));
  assert (!a921_usb_next_tls_out (outbound, 0, &out));
  assert (out.payload_size == 0);
  assert (a921_usb_next_tls_out (outbound, sizeof outbound, &out));
  assert (out.request == 6 && out.value == 1 && out.index == 0);
  assert (out.payload == outbound && out.payload_size == 56);
  assert (a921_usb_next_tls_out (outbound + 56, sizeof outbound - 56, &out));
  assert (out.payload_size == 56);
  assert (a921_usb_next_tls_out (outbound + 112, 1, &out));
  assert (out.payload_size == 1);
  return 0;
}
