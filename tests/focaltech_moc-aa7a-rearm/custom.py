#!/usr/bin/env python3

# The sensor re-arms identification even after a miss.

import traceback
import sys
import gi

gi.require_version('FPrint', '2.0')
from gi.repository import FPrint, GLib

# Exit with error on any exception, included those happening in async callbacks
sys.excepthook = lambda *args: (traceback.print_exception(*args), sys.exit(1))

c = FPrint.Context()
c.enumerate()
devices = c.get_devices()

d = devices[0]
del devices

assert d.get_driver() == "focaltech_moc"
assert d.has_feature(FPrint.DeviceFeature.STORAGE_CLEAR)

d.open_sync()

print("clearing")
d.clear_storage_sync()
assert len(d.list_prints_sync()) == 0
print("clear done")

print("identifying")
match, identify_print = d.identify_sync([], None, None, None)
assert match is None
assert identify_print is None
print("identify done")

print("clearing after identify")
d.clear_storage_sync()
assert len(d.list_prints_sync()) == 0
print("clear after identify done")

d.close_sync()

del d
del c
