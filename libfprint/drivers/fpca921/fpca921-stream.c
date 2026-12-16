/* SPDX-License-Identifier: LGPL-2.1-or-later */
#include "fpca921-stream.h"

#include <string.h>

void
a921_stream_reset (struct a921_stream *stream)
{
  memset (stream, 0, sizeof *stream);
}

bool
a921_stream_at_boundary (const struct a921_stream *stream)
{
  return !stream->failed && stream->used == 0;
}

enum a921_stream_result
a921_stream_read (struct a921_stream *stream,
                  const uint8_t      *data,
                  size_t              size,
                  size_t             *consumed,
                  const uint8_t     **frame,
                  size_t             *frame_size)
{
  *consumed = 0;
  *frame = NULL;
  *frame_size = 0;
  if (stream->failed || (!data && size))
    {
      stream->failed = true;
      return A921_STREAM_FAILED;
    }

  while (*consumed < size)
    {
      size_t target = stream->wanted ? stream->wanted : A921_HEADER_SIZE;
      size_t available = size - *consumed;
      size_t needed = target - stream->used;
      size_t count = available < needed ? available : needed;

      memcpy (stream->data + stream->used, data + *consumed, count);
      stream->used += count;
      *consumed += count;

      if (!stream->wanted && stream->used == A921_HEADER_SIZE)
        {
          stream->wanted = a921_frame_declared_size (stream->data);
          if (stream->wanted < A921_HEADER_SIZE ||
              stream->wanted > sizeof stream->data)
            {
              stream->failed = true;
              return A921_STREAM_FAILED;
            }
        }

      if (stream->wanted && stream->used == stream->wanted)
        {
          *frame = stream->data;
          *frame_size = stream->used;
          stream->used = stream->wanted = 0;
          return A921_STREAM_FRAME;
        }
    }

  return A921_STREAM_NEED_MORE;
}
