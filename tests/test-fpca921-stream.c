/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-stream.h"

#include <assert.h>
#include <string.h>

int
main (void)
{
  static const uint8_t touch[] = {6, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t release[] = {7, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t oversized[] = {8, 0, 0, 0, 0x19, 0x2c, 0, 0, 0, 0, 0, 0};
  static const uint8_t short_header[] = {8, 0, 0, 0, 11, 0, 0, 0, 0, 0, 0, 0};
  static const uint8_t image[11288] = {8, 0, 0, 0, 0x18, 0x2c};
  struct a921_stream stream = {0}, other = {0};
  const uint8_t *frame;
  size_t consumed, size;
  uint8_t joined[sizeof touch + sizeof release];

  for (size_t cut = 0; cut < sizeof image; cut++)
    {
      assert (a921_stream_read (&stream, image, cut, &consumed, &frame, &size)
              == A921_STREAM_NEED_MORE);
      assert (consumed == cut && frame == NULL && size == 0);
      assert (a921_stream_read (&stream, image + cut, sizeof image - cut,
                                &consumed, &frame, &size) == A921_STREAM_FRAME);
      assert (consumed == sizeof image - cut && size == sizeof image);
      assert (memcmp (frame, image, size) == 0);
    }

  memcpy (joined, touch, sizeof touch);
  memcpy (joined + sizeof touch, release, sizeof release);
  assert (a921_stream_read (&stream, joined, sizeof joined, &consumed, &frame, &size)
          == A921_STREAM_FRAME);
  assert (consumed == sizeof touch && size == sizeof touch);
  assert (memcmp (frame, touch, size) == 0);
  assert (a921_stream_read (&stream, joined + consumed, sizeof release,
                            &consumed, &frame, &size) == A921_STREAM_FRAME);
  assert (size == sizeof release && memcmp (frame, release, size) == 0);

  assert (a921_stream_read (&stream, oversized, sizeof oversized,
                            &consumed, &frame, &size) == A921_STREAM_FAILED);
  assert (frame == NULL && size == 0 && consumed == sizeof oversized);
  assert (a921_stream_read (&stream, touch, sizeof touch, &consumed, &frame, &size)
          == A921_STREAM_FAILED && consumed == 0);
  a921_stream_reset (&stream);
  assert (a921_stream_read (&stream, short_header, sizeof short_header,
                            &consumed, &frame, &size) == A921_STREAM_FAILED);
  a921_stream_reset (&stream);

  assert (a921_stream_at_boundary (&stream));
  assert (a921_stream_read (&stream, image, 100, &consumed, &frame, &size)
          == A921_STREAM_NEED_MORE);
  assert (!a921_stream_at_boundary (&stream));
  assert (a921_stream_read (&other, release, sizeof release, &consumed, &frame, &size)
          == A921_STREAM_FRAME);
  a921_stream_reset (&stream);
  assert (a921_stream_read (&stream, touch, sizeof touch, &consumed, &frame, &size)
          == A921_STREAM_FRAME && size == sizeof touch);
  assert (memcmp (frame, touch, size) == 0);
  assert (a921_stream_at_boundary (&stream));
  return 0;
}
