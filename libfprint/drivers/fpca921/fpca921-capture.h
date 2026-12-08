/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fpca921-frame.h"

/* Zero-initialize once per device. Keep the generation across cancellation. */
struct a921_capture
{
  uint64_t generation;
  uint8_t  session[A921_SESSION_ID_SIZE];
  enum {
    A921_IDLE,
    A921_WAIT_TOUCH,
    A921_WAIT_IMAGE,
    A921_WAIT_RELEASE
  } state;
};

enum a921_capture_result {
  A921_CAPTURE_IGNORE,
  A921_CAPTURE_REQUEST_IMAGE,
  A921_CAPTURE_DELIVER_IMAGE,
  A921_CAPTURE_FINGER_OFF,
  A921_CAPTURE_SHORT_TOUCH,
  A921_CAPTURE_FAILED
};

/* Transport must independently establish a clean capture boundary. Generations
 * identify host callbacks and cannot establish the age of sensor data. */
uint64_t a921_capture_arm (struct a921_capture *capture,
                           bool                 transport_ready,
                           const uint8_t        session[A921_SESSION_ID_SIZE]);
void a921_capture_cancel (struct a921_capture *capture);
enum a921_capture_result a921_capture_usb (struct a921_capture *capture,
                                           uint64_t             generation,
                                           const uint8_t       *frame,
                                           size_t               size);
/* Accept only complete authenticated TLS plaintext from the active request.
 * Pixels borrow the caller's frame and are valid only on DELIVER_IMAGE. */
enum a921_capture_result a921_capture_image (struct a921_capture *capture,
                                             uint64_t             generation,
                                             const uint8_t       *frame,
                                             size_t               size,
                                             const uint8_t      **pixels);
