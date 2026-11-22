/*
 * Canvas Bio 2000 fingerprint sensor driver for libfprint
 *
 * Copyright (C) 2026 - Reverse engineered from USBPcap capture
 *
 * Hardware: Canvas Bio CB2000, VID=0x2DF0, PID=0x0003
 * Type: Compact Area/Press fingerprint sensor (80x64 native @ 500 DPI)
 * Matching: 16-stage Full-Finger 2D Stitched Map (160x128) +
 *           Wide-angle (-32..+32 deg) 2D DoG Shifted NCC with Top-2 Consensus
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#pragma once

/* USB Device IDs */
#define CB2000_VID 0x2DF0
#define CB2000_PID 0x0003

/* USB Endpoints */
#define CB2000_EP_CMD_OUT 0x01              /* Bulk OUT: host -> sensor */
#define CB2000_EP_DATA_IN 0x82              /* Bulk IN:  sensor -> host */

/* Vendor Control Requests (EP0) */
#define CB2000_BREQ_SPI_CFG 0xC3            /* 16B SPI clock/mode init (2 MHz) */
#define CB2000_BREQ_CMD_SETUP 0xCA          /* Setup SPI transaction */
#define CB2000_BREQ_CMD_ACK 0xCC            /* 4B status ACK after wVal=2 write */
#define CB2000_BREQ_GPIO_GET 0xDA           /* Read 2B GPIO/IRQ pin state */
#define CB2000_BREQ_GPIO_SET 0xDB           /* Write GPIO/IRQ pin state */

#define CB2000_WVAL_WRITE 0x0002
#define CB2000_WVAL_READ 0x0003

/* Timeouts (milliseconds) */
#define CB2000_BULK_TIMEOUT 2000
#define CB2000_CTRL_TIMEOUT 1000
#define CB2000_POLL_INTERVAL_MS 25

/* Native sensor geometry */
#define CB2000_RAW_WIDTH 80
#define CB2000_RAW_HEIGHT 64
#define CB2000_RAW_PIXELS (CB2000_RAW_WIDTH * CB2000_RAW_HEIGHT)           /* 5120 */
#define CB2000_FRAME_XFER_LEN (CB2000_RAW_PIXELS + 3)                       /* 5123 (0x1403) */
#define CB2000_NUM_CHUNKS 20
#define CB2000_CHUNK_SIZE 256
#define CB2000_FIRST_CHUNK_SIZE 259         /* [0xa8, 0x06, 0x00] + 256 zeros */

/* Full-Finger 2D Map & Matching parameters (Android-style 16-touch mapping) */
#define CB2000_ENROLL_STAGES 16
#define CB2000_TOTAL_TMPL_FRAMES CB2000_ENROLL_STAGES
#define CB2000_MIN_IMAGE_STD 22.0f
#define CB2000_MIN_ZONE_COUNT 11            /* At least 11 of 12 capacitive zones must be covered */
#define CB2000_MAX_ZERO_PIXELS 200          /* Max uncovered/black (<8) pixels out of 5120 */
#define CB2000_NCC_MAX_SHIFT 14
#define CB2000_NCC_MIN_OVERLAP 0.62f
#define CB2000_NCC_THRESHOLD 0.700f

/* Response buffer max size */
#define CB2000_BUF_SIZE 512
