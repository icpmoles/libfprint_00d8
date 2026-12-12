/*
 * Driver for ELAN press-type (touch) fingerprint sensors
 *
 * Copyright (C) 2026 Filip Spanne (original driver, 04f3:0c6e)
 * Copyright (C) 2026 Mohammad Nauman (04f3:0c3d, full-frame capture,
 *                                    multi-frame touches, rotation matcher)
 *
 * These sensors stream raw frames like the swipe sensors handled by the
 * elan driver, but the finger rests on the sensor instead of being swiped
 * across it. The imaged area is far too small for reliable minutiae
 * matching, so enrollment stores the images themselves and matching is
 * done by normalized cross-correlation, like the Windows driver does.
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
 */

#pragma once

#include "fpi-device.h"
#include "fpi-usb-transfer.h"
#include "elanpress-match.h"

#define ELANPRESS_VEND_ID 0x04f3

#define ELANPRESS_EP_CMD_OUT (0x1 | FPI_USB_ENDPOINT_OUT)
#define ELANPRESS_EP_CMD_IN (0x3 | FPI_USB_ENDPOINT_IN)
#define ELANPRESS_EP_IMG_IN (0x2 | FPI_USB_ENDPOINT_IN)

#define ELANPRESS_CMD_LEN 2
#define ELANPRESS_CMD_TIMEOUT 5000
#define ELANPRESS_FRAME_TIMEOUT 2000

/* the pre-scan read blocks in the device until a finger arrives; after this
 * long the wait is restarted (stop, LED, fresh background) */
#define ELANPRESS_WAIT_FINGER_TIMEOUT 10000
/* once frames are flowing, a pre-scan that does not answer within this
 * time means the finger lifted */
#define ELANPRESS_FINGER_GONE_TIMEOUT 300

/* interval between finger presence polls when the device answers at once */
#define ELANPRESS_POLL_INTERVAL_MS 30

/* pre_scan response when a finger is on the sensor */
#define ELANPRESS_FINGER_PRESENT 0x55

/* frames captured per touch */
#define ELANPRESS_MIN_FRAMES 3

/* distinct images of a touch used as probes (verify); how many an enroll
 * touch keeps is per device, see elanpress_devices[] */
#define ELANPRESS_MAX_PROBES 3

/* touches stored during enrollment, unless the device sets its own */
#define ELANPRESS_ENROLL_STAGES 20

/* a background frame is rejected (finger probably still on the pad) when
 * its mean is this far from the device's own calibration mean; this is the
 * elan driver's ELAN_CALIBRATION_MAX_DELTA */
#define ELANPRESS_BG_MAX_DELTA 500
#define ELANPRESS_BG_ATTEMPTS 8
/* used while there is no clean background to fall back on. Subtracting a
 * dirty one ruins the touch, so wait up to ~10 s for the finger to lift. */
#define ELANPRESS_BG_ATTEMPTS_FIRST 60
/* first firmware that answers the calibration-mean command */
#define ELANPRESS_MIN_CALIBRATION_FW 0x0138

/* An uncalibrated sensor (seen on 0c4b fw 0x2411) returns all-zero
 * background frames, sometimes with a calibration mean of 16320, and later
 * noisy frames that pass the background check but fail every quality gate.
 * A finger raises the background mean, so a calibrated sensor never
 * returns one this low. */
#define ELANPRESS_CALIBRATED_MIN_BG_MEAN 500
#define ELANPRESS_CALIBRATED_MAX_CALIB_MEAN 10000
/* the elan driver allows 10; on 0c4b calibration finishes within 2 */
#define ELANPRESS_CALIB_POLLS 20
#define ELANPRESS_CALIB_POLL_MS 50
#define ELANPRESS_CALIB_RUNNING 0x01
#define ELANPRESS_CALIB_DONE 0x03

G_DECLARE_FINAL_TYPE (FpiDeviceElanPress, fpi_device_elanpress, FPI,
                      DEVICE_ELANPRESS, FpDevice);


enum {
  ELANPRESS_0C3D,
  ELANPRESS_0C4B,
  ELANPRESS_0C4D,
  ELANPRESS_0C63,
  ELANPRESS_0C6E,
};

static const ElanpressDeviceConfig elanpress_devices[] = {
  /* 64x88. 140-image pool, one subject: 0/91 impostor images accepted, ~60%
   * of genuine touches. Re-processing that pool's raw frames, one image per
   * enroll touch instead of three accepted a fifth fewer genuine touches,
   * and a 0.95 duplicate cutoff changed nothing. */
  [ELANPRESS_0C3D] = { 0.76, 20, 3, 0.85 },
  /* 80x80, one subject. With 40 enroll touches 15/16 genuine touches were
   * accepted (0.894 to 0.970) and 0/12 impostor touches (at most 0.758);
   * with 20, 2/4 genuine. */
  [ELANPRESS_0C4B] = { 0.85, 40, 3, 0.85 },
  /* 150x52 like 0c6e (Lenovo IdeaPad 5 14ITL05, fw 0x0187). Full-search
   * scores (FP_ELANPRESS_THRESHOLD=1.5) against one subject's 20-touch
   * enrolment: 10 normal touches of the enrolled finger 0.844 to 0.974,
   * the subject's other fingers at most 0.850 (left index, one in ten
   * above 0.84), and 55 index and thumb touches of 11 other people at
   * most 0.754. The lowest cutoff that rejects every non-enrolled finger
   * is 0.86. */
  [ELANPRESS_0C4D] = { 0.86, 20, 1, 0.95 },
  /* 80x80, two subjects on one pad: 0.76 admitted an unenrolled finger
   * there, 0.85 did not (see the merge request discussion). */
  [ELANPRESS_0C63] = { 0.85, 20, 3, 0.85 },
  /* 150x52, two people. With these values, 15 held-out touches of the
   * enrolled finger scored at least 0.908 and 47 touches of four other
   * fingers and a second person at most 0.766. Most frames of one press
   * are more than 0.85 alike, so only the higher cutoff leaves several
   * probes per touch, and more enroll images per touch raised the best
   * impostor score more than the genuine ones. */
  [ELANPRESS_0C6E] = { 0.80, 20, 1, 0.95 },
};

static const FpIdEntry elanpress_id_table[] = {
  {.vid = ELANPRESS_VEND_ID, .pid = 0x0c3d, .driver_data = ELANPRESS_0C3D, },
  {.vid = ELANPRESS_VEND_ID, .pid = 0x0c4b, .driver_data = ELANPRESS_0C4B, },
  {.vid = ELANPRESS_VEND_ID, .pid = 0x0c4d, .driver_data = ELANPRESS_0C4D, },
  {.vid = ELANPRESS_VEND_ID, .pid = 0x0c63, .driver_data = ELANPRESS_0C63, },
  {.vid = ELANPRESS_VEND_ID, .pid = 0x0c6e, .driver_data = ELANPRESS_0C6E, },
  {.vid = 0, .pid = 0, },
};
