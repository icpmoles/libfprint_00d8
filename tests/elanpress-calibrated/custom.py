#!/usr/bin/env python3
# 0c4b (fw 0x2411) with its calibration intact: the driver must take the
# clean background as it is and not run the device-side calibration.
# Recorded without a finger on the pad, so the enroll is cancelled once the
# driver waits for one.

import traceback
import sys
import gi

gi.require_version('FPrint', '2.0')
from gi.repository import FPrint, GLib, Gio

sys.excepthook = lambda *args: (traceback.print_exception(*args), sys.exit(1))

logged = []
GLib.log_set_handler('libfprint-elanpress', GLib.LogLevelFlags.LEVEL_DEBUG,
                     lambda dom, level, msg, *args: logged.append(msg))

ctx = GLib.main_context_default()

c = FPrint.Context()
c.enumerate()
devices = c.get_devices()
d = devices[0]
del devices

assert d.get_driver() == "elanpress"
d.open_sync()
assert d.get_nr_enroll_stages() == 40
assert 'FW ver 0x2411' in logged, logged

cancellable = Gio.Cancellable()
enroll_result = []


def enroll_done(dev, res):
    try:
        enroll_result.append(dev.enroll_finish(res))
    except GLib.GError as e:
        enroll_result.append(e)


d.enroll(FPrint.Print.new(d), cancellable, None, None, enroll_done)
while not d.get_finger_status() & FPrint.FingerStatusFlags.NEEDED:
    ctx.iteration(True)
# cancel once the pre-scan read is blocked waiting for a finger, so the
# recording and its replay cancel at the same point
waited = []
GLib.timeout_add(1000, lambda: waited.append(True))
while not waited:
    ctx.iteration(True)
cancellable.cancel()
while not enroll_result:
    ctx.iteration(True)

error = enroll_result[0]
assert isinstance(error, GLib.GError) and \
    error.matches(Gio.io_error_quark(), Gio.IOErrorEnum.CANCELLED), error

assert any(m.startswith('background mean ') for m in logged), logged
assert not any(m.startswith('sensor not calibrated') for m in logged), logged
assert 'calibrating' not in logged, logged

d.close_sync()
