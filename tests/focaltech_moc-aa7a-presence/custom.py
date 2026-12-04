#!/usr/bin/env python3

import os

import gi

gi.require_version('FPrint', '2.0')
from gi.repository import FPrint

context = FPrint.Context()
device, = context.get_devices()
assert device.get_driver() == 'focaltech_moc'


def identify(prompt):
    device.open_sync()
    if 'UMOCKDEV_DIR' not in os.environ:
        input(prompt)
    match, scanned = device.identify_sync([], None, None, None)
    assert match is None and scanned is None
    device.close_sync()


identify('Hold an unenrolled finger on the sensor and press Enter: ')
identify('Lift, touch again, and press Enter as you lift. Touch again a second later: ')

del device, context
