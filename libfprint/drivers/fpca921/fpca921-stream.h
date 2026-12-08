/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include "fpca921-frame.h"

/* One zero-initialized instance per input stream. Keep plain USB events and
 * authenticated TLS plaintext separate. */
struct a921_stream
{
  uint8_t data[A921_MAX_FRAME_SIZE];
  size_t  used;
  size_t  wanted;
  bool    failed;
};

enum a921_stream_result {
  A921_STREAM_NEED_MORE,
  A921_STREAM_FRAME,
  A921_STREAM_FAILED
};

void a921_stream_reset (struct a921_stream *stream);
bool a921_stream_at_boundary (const struct a921_stream *stream);

/* Reads at most one frame. Pass any unconsumed suffix again after consuming
* the result. The returned frame borrows storage until the next read or reset.
* Length faults latch until reset. The caller still validates each frame. */
enum a921_stream_result a921_stream_read (struct a921_stream *stream,
                                          const uint8_t      *data,
                                          size_t              size,
                                          size_t             *consumed,
                                          const uint8_t     **frame,
                                          size_t             *frame_size);
