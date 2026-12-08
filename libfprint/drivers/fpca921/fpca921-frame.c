/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-frame.h"

enum {
  EVENT_TOUCH = 6,
  EVENT_RELEASE = 7,
  EVENT_IMAGE = 8
};

static uint32_t
read_le32 (const uint8_t *p)
{
  return (uint32_t) p[0] |
         (uint32_t) p[1] << 8 |
         (uint32_t) p[2] << 16 |
         (uint32_t) p[3] << 24;
}

uint32_t
a921_frame_declared_size (const uint8_t *header)
{
  return read_le32 (header + 4);
}

bool
a921_frame_header (const uint8_t *frame, size_t size, uint32_t *type)
{
  if (!type || !frame || size < A921_HEADER_SIZE || size > A921_MAX_FRAME_SIZE ||
      a921_frame_declared_size (frame) != size || read_le32 (frame + 8) != 0)
    return false;

  *type = read_le32 (frame);
  return true;
}

enum a921_frame_kind
a921_parse_frame (const uint8_t  *frame,
                  size_t          size,
                  bool            tls_plaintext,
                  const uint8_t **pixels)
{
  if (!pixels)
    return A921_INVALID;
  *pixels = NULL;
  uint32_t type;
  if (!a921_frame_header (frame, size, &type))
    return A921_INVALID;
  if (tls_plaintext && type == EVENT_IMAGE &&
      size == A921_MAX_FRAME_SIZE)
    {
      *pixels = frame + A921_IMAGE_PREFIX_SIZE;
      return A921_IMAGE;
    }
  if (!tls_plaintext && size == A921_HEADER_SIZE)
    {
      if (type == EVENT_TOUCH)
        return A921_TOUCH;
      if (type == EVENT_RELEASE)
        return A921_RELEASE;
    }
  return A921_INVALID;
}
