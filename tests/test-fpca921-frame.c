/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-frame.h"

#include <assert.h>
#include <string.h>

int
main (void)
{
  /* Synthetic messages. The image is a constant pattern, not biometric data. */
  static const uint8_t touch[] = { 6, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0 };
  static const uint8_t release[] = { 7, 0, 0, 0, 12, 0, 0, 0, 0, 0, 0, 0 };
  uint8_t frame[11289] = { 8, 0, 0, 0, 0x18, 0x2c, 0, 0, 0, 0, 0, 0 };
  uint8_t bad[sizeof touch];
  const uint8_t *pixels = (void *) frame;

  assert (a921_parse_frame (touch, sizeof touch, false, NULL) == A921_INVALID);
  assert (a921_parse_frame (touch, sizeof touch, false, &pixels) == A921_TOUCH);
  assert (pixels == NULL);
  assert (a921_parse_frame (release, sizeof release, false, &pixels) == A921_RELEASE);
  assert (a921_parse_frame (touch, sizeof touch, true, &pixels) == A921_INVALID);

  for (size_t n = 0; n < sizeof touch; n++)
    assert (a921_parse_frame (touch, n, false, &pixels) == A921_INVALID);
  assert (a921_parse_frame (NULL, 12, false, &pixels) == A921_INVALID);
  memcpy (bad, touch, sizeof bad);
  memset (bad + 4, 0xff, 4);
  assert (a921_parse_frame (bad, sizeof bad, false, &pixels) == A921_INVALID);
  memcpy (bad, touch, sizeof bad);
  bad[8] = 1;
  assert (a921_parse_frame (bad, sizeof bad, false, &pixels) == A921_INVALID);
  bad[8] = 0;
  bad[0] = 99;
  assert (a921_parse_frame (bad, sizeof bad, false, &pixels) == A921_INVALID);

  memset (frame + 24, 0xaf, 64 * 176);
  assert (a921_parse_frame (frame, 11288, false, &pixels) == A921_INVALID);
  assert (a921_parse_frame (frame, 11287, true, &pixels) == A921_INVALID);
  assert (a921_parse_frame (frame, 11289, true, &pixels) == A921_INVALID);
  assert (a921_parse_frame (frame, 11288, true, &pixels) == A921_IMAGE);
  assert (pixels == frame + 24 && pixels[64 * 176 - 1] == 0xaf);
  frame[4] = 12;
  frame[5] = 0;
  assert (a921_parse_frame (frame, 12, true, &pixels) == A921_INVALID);
  assert (pixels == NULL);
  return 0;
}
