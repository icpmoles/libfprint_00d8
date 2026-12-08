/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  A921_HEADER_SIZE = 12,
  A921_SESSION_ID_SIZE = 4,
  A921_IMAGE_PREFIX_SIZE = 24,
  A921_IMAGE_WIDTH = 64,
  A921_IMAGE_HEIGHT = 176,
  A921_IMAGE_PIXELS = A921_IMAGE_WIDTH * A921_IMAGE_HEIGHT,
  A921_MAX_FRAME_SIZE = A921_IMAGE_PREFIX_SIZE + A921_IMAGE_PIXELS
};

/* Call only after collecting a full header. */
uint32_t a921_frame_declared_size (const uint8_t *header);
bool a921_frame_header (const uint8_t *frame,
                        size_t         size,
                        uint32_t      *type);

enum a921_frame_kind {
  A921_INVALID,
  A921_TOUCH,
  A921_RELEASE,
  A921_IMAGE
};

/* Receives one complete frame. The TLS layer must authenticate plaintext before
 * calling with tls_plaintext=true. On success, image pixels borrow frame storage.
 * The caller enforces capture freshness separately. */
enum a921_frame_kind a921_parse_frame (const uint8_t  *frame,
                                       size_t          size,
                                       bool            tls_plaintext,
                                       const uint8_t **pixels);
