#!/usr/bin/env python3

import gi

gi.require_version('FPrint', '2.0')
from gi.repository import FPrint, Gio, GLib

context = FPrint.Context()
device, = context.get_devices()
assert device.get_driver() == 'focaltech_moc'

results = []
cancellable = Gio.Cancellable()
device.open(cancellable, lambda device, result: results.append(result))
cancellable.cancel()
while not results:
    GLib.MainContext.default().iteration(True)

try:
    device.open_finish(results.pop())
except GLib.Error as error:
    assert error.matches(Gio.io_error_quark(), Gio.IOErrorEnum.CANCELLED), error
else:
    raise AssertionError('Opening the device should have been cancelled')

assert not device.is_open()
device.open_sync()
assert device.is_open()
device.close_sync()

del device, context
