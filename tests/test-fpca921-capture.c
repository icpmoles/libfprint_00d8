/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-capture.h"

#include <assert.h>

int
main (void)
{
  struct a921_capture capture = {0}, other = {0};
  uint64_t first, second;
  static const uint8_t touch[] = {6, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t release[] = {7, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t image[11288] = {8, 0, 0, 0, 0x18, 0x2c, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4};
  const uint8_t *pixels = NULL;
  static const uint8_t session[] = {1, 2, 3, 4};
  static const uint8_t other_session[] = {5, 6, 7, 8};

  assert (a921_capture_arm (&capture, false, session) == 0);
  first = a921_capture_arm (&capture, true, session);
  assert (first != 0 && a921_capture_arm (&capture, true, session) == 0);
  assert (a921_capture_usb (&capture, first, release, sizeof release) == A921_CAPTURE_IGNORE);
  assert (a921_capture_image (&capture, first, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);
  assert (pixels == NULL);
  assert (a921_capture_usb (&capture, first, touch, sizeof touch) == A921_CAPTURE_REQUEST_IMAGE);
  assert (a921_capture_usb (&capture, first, touch, sizeof touch) == A921_CAPTURE_IGNORE);
  a921_capture_cancel (&capture);
  assert (a921_capture_image (&capture, first, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);

  second = a921_capture_arm (&capture, true, session);
  assert (second > first);
  assert (a921_capture_usb (&capture, first, touch, sizeof touch) == A921_CAPTURE_IGNORE);
  assert (a921_capture_usb (&capture, second, touch, sizeof touch) == A921_CAPTURE_REQUEST_IMAGE);
  assert (a921_capture_image (&capture, first, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);
  assert (a921_capture_arm (&other, true, other_session) != 0);
  assert (a921_capture_image (&other, other.generation, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);
  assert (a921_capture_image (&capture, second, image, sizeof image, &pixels) == A921_CAPTURE_DELIVER_IMAGE);
  assert (pixels == image + 24);
  assert (a921_capture_image (&capture, second, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);
  assert (pixels == NULL && a921_capture_arm (&capture, true, session) == 0);
  assert (a921_capture_usb (&capture, second, release, sizeof release) == A921_CAPTURE_FINGER_OFF);
  assert (a921_capture_usb (&capture, second, touch, sizeof touch) == A921_CAPTURE_IGNORE);

  second = a921_capture_arm (&capture, true, session);
  assert (a921_capture_usb (&capture, second, touch, sizeof touch) == A921_CAPTURE_REQUEST_IMAGE);
  assert (a921_capture_usb (&capture, second, release, sizeof release) == A921_CAPTURE_SHORT_TOUCH);
  assert (a921_capture_image (&capture, second, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);

  second = a921_capture_arm (&capture, true, session);
  assert (a921_capture_usb (&capture, second, touch, sizeof touch) == A921_CAPTURE_REQUEST_IMAGE);
  assert (a921_capture_image (&capture, second, image, sizeof image - 1, &pixels) == A921_CAPTURE_FAILED);
  assert (pixels == NULL);
  assert (a921_capture_image (&capture, second, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);

  second = a921_capture_arm (&capture, true, session);
  assert (a921_capture_usb (&capture, second, touch, sizeof touch - 1) == A921_CAPTURE_FAILED);
  assert (a921_capture_usb (&capture, second, touch, sizeof touch) == A921_CAPTURE_IGNORE);
  assert (a921_capture_arm (&capture, true, NULL) == 0);
  assert (a921_capture_usb (&other, other.generation, touch, sizeof touch) == A921_CAPTURE_REQUEST_IMAGE);
  assert (a921_capture_image (&other, other.generation, image, sizeof image, &pixels) == A921_CAPTURE_FAILED);
  assert (pixels == NULL);
  assert (a921_capture_image (&other, other.generation, image, sizeof image, &pixels) == A921_CAPTURE_IGNORE);

  capture.generation = UINT64_MAX;
  assert (a921_capture_arm (&capture, true, session) == 0);
  return 0;
}
