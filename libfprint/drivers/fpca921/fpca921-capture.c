/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-capture.h"

#include <string.h>

uint64_t
a921_capture_arm (struct a921_capture *capture, bool transport_ready,
                  const uint8_t session[A921_SESSION_ID_SIZE])
{
  if (!transport_ready || !session || capture->state != A921_IDLE ||
      capture->generation == UINT64_MAX)
    return 0;

  memcpy (capture->session, session, sizeof capture->session);
  capture->state = A921_WAIT_TOUCH;
  return ++capture->generation;
}

void
a921_capture_cancel (struct a921_capture *capture)
{
  memset (capture->session, 0, sizeof capture->session);
  capture->state = A921_IDLE;
}

enum a921_capture_result
a921_capture_usb (struct a921_capture *capture,
                  uint64_t             generation,
                  const uint8_t       *frame,
                  size_t               size)
{
  const uint8_t *unused;

  if (generation != capture->generation || capture->state == A921_IDLE)
    return A921_CAPTURE_IGNORE;

  switch (a921_parse_frame (frame, size, false, &unused))
    {
    case A921_TOUCH:
      if (capture->state != A921_WAIT_TOUCH)
        return A921_CAPTURE_IGNORE;

      capture->state = A921_WAIT_IMAGE;
      return A921_CAPTURE_REQUEST_IMAGE;

    case A921_RELEASE:
      if (capture->state == A921_WAIT_TOUCH)
        return A921_CAPTURE_IGNORE;

      if (capture->state == A921_WAIT_IMAGE)
        {
          a921_capture_cancel (capture);
          return A921_CAPTURE_SHORT_TOUCH;
        }

      a921_capture_cancel (capture);
      return A921_CAPTURE_FINGER_OFF;

    case A921_INVALID:
    case A921_IMAGE:
      break;
    }

  a921_capture_cancel (capture);
  return A921_CAPTURE_FAILED;
}

enum a921_capture_result
a921_capture_image (struct a921_capture *capture,
                    uint64_t             generation,
                    const uint8_t       *frame,
                    size_t               size,
                    const uint8_t      **pixels)
{
  if (pixels)
    *pixels = NULL;

  if (generation != capture->generation || capture->state != A921_WAIT_IMAGE)
    return A921_CAPTURE_IGNORE;

  if (a921_parse_frame (frame, size, true, pixels) != A921_IMAGE ||
      memcmp (capture->session, frame + A921_HEADER_SIZE, sizeof capture->session) != 0)
    {
      if (pixels)
        *pixels = NULL;
      a921_capture_cancel (capture);
      return A921_CAPTURE_FAILED;
    }

  capture->state = A921_WAIT_RELEASE;
  return A921_CAPTURE_DELIVER_IMAGE;
}
