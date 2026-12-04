/*
 * Copyright (C) 2026 FocalTech Electronics Inc
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

#pragma once

#include <glib.h>
#include <stdint.h>

#define FOCALTECH_MOC_TRANSPORT_PUBLIC_KEY_SIZE 65
#define FOCALTECH_MOC_TRANSPORT_PRIVATE_KEY_SIZE 32
#define FOCALTECH_MOC_TRANSPORT_SHARED_SECRET_SIZE 32
#define FOCALTECH_MOC_TRANSPORT_KEY_SIZE 32
#define FOCALTECH_MOC_TRANSPORT_MAC_SIZE 16
#define FOCALTECH_MOC_TRANSPORT_KC_SIZE 16
#define FOCALTECH_MOC_TRANSPORT_IV_SIZE 16

/* The sensor drops the session at this sequence. */
#define FOCALTECH_MOC_TRANSPORT_REKEY_THRESHOLD 0xFFFF0000

/* Per-frame data limit. */
#define FOCALTECH_MOC_TRANSPORT_MAX_DATA_SIZE 1013

/* more || message id || chunk index || chunk count */
#define FOCALTECH_MOC_TRANSPORT_FRAGMENT_HEADER_SIZE 4

/* The 1 is the command or status byte. */
#define FOCALTECH_MOC_TRANSPORT_MAX_PLAINTEXT_SIZE \
  (FOCALTECH_MOC_TRANSPORT_FRAGMENT_HEADER_SIZE + 1 + FOCALTECH_MOC_TRANSPORT_MAX_DATA_SIZE)

/* Head || Len(2) || Sequence(4) */
#define FOCALTECH_MOC_TRANSPORT_CIPHER_HEADER_SIZE 7

#define FOCALTECH_MOC_TRANSPORT_MAX_FRAME_SIZE \
  (FOCALTECH_MOC_TRANSPORT_CIPHER_HEADER_SIZE + FOCALTECH_MOC_TRANSPORT_MAX_PLAINTEXT_SIZE + \
   FOCALTECH_MOC_TRANSPORT_MAC_SIZE + 1)

#define FOCALTECH_MOC_TRANSPORT_HEAD_PLAIN 0x02
#define FOCALTECH_MOC_TRANSPORT_HEAD_CIPHER 0x03

typedef struct _FocaltechMocTransport FocaltechMocTransport;

FocaltechMocTransport * focaltech_moc_transport_new (void);
void focaltech_moc_transport_free (FocaltechMocTransport *self);

/* For emulation only. */
void focaltech_moc_transport_set_fixed_key (FocaltechMocTransport *self,
                                            const uint8_t         *private_key,
                                            const uint8_t         *public_key);

gboolean focaltech_moc_transport_is_active (FocaltechMocTransport *self);

void focaltech_moc_transport_reset (FocaltechMocTransport *self);

GByteArray * focaltech_moc_transport_key_exchange_request (FocaltechMocTransport *self,
                                                           GError               **error);
gboolean focaltech_moc_transport_key_exchange_reply (FocaltechMocTransport *self,
                                                     const uint8_t         *buf,
                                                     gsize                  bufsz,
                                                     GError               **error);

GByteArray * focaltech_moc_transport_key_confirm_request (FocaltechMocTransport *self,
                                                          GError               **error);
gboolean focaltech_moc_transport_key_confirm_reply (FocaltechMocTransport *self,
                                                    const uint8_t         *buf,
                                                    gsize                  bufsz,
                                                    GError               **error);

GByteArray * focaltech_moc_transport_wrap (FocaltechMocTransport *self,
                                           const uint8_t         *frame,
                                           gsize                  framesz,
                                           GError               **error);
GByteArray * focaltech_moc_transport_unwrap (FocaltechMocTransport *self,
                                             const uint8_t         *buf,
                                             gsize                  bufsz,
                                             GError               **error);
