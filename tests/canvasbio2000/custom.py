#!/usr/bin/env python3

import traceback
import sys
import gi

gi.require_version('FPrint', '2.0')
from gi.repository import FPrint, GLib

sys.excepthook = lambda *args: (traceback.print_exception(*args), sys.exit(1))

c = FPrint.Context()
c.enumerate()
devices = c.get_devices()

d = devices[0]
del devices

d.open_sync()

assert d.get_driver() == "canvasbio2000"
assert not d.has_feature(FPrint.DeviceFeature.CAPTURE)
assert d.has_feature(FPrint.DeviceFeature.VERIFY)
assert d.has_feature(FPrint.DeviceFeature.IDENTIFY)

def enroll_progress(device, completed_stages, print_obj, user_data, error):
    if error:
        print(f"  [retry stage {completed_stages}] {error.message}")
    else:
        print(f"  [enroll {completed_stages}/16 OK]")

print("enrolling (appoggia sempre lo STESSO punto ben centrato per 16 volte)")
template = FPrint.Print.new(d)
template.set_finger(FPrint.Finger.RIGHT_INDEX)
assert d.get_finger_status() == FPrint.FingerStatusFlags.NONE
p1 = d.enroll_sync(template, None, enroll_progress, None)
assert d.get_finger_status() == FPrint.FingerStatusFlags.NONE
print("enroll done")
del template

print("verifying (appoggia lo STESSO punto)")
verify_res = False
for attempt in range(1, 6):
    try:
        verify_res, verify_print = d.verify_sync(p1)
    except GLib.Error as err:
        print(f"  [verify retry {attempt}] {err.message}")
        continue
    assert d.get_finger_status() == FPrint.FingerStatusFlags.NONE
    print(f"  [verify attempt {attempt}] result={verify_res}")
    if verify_res:
        break
assert verify_res is True

print("identifying (appoggia ancora lo STESSO punto)")
deserialized = FPrint.Print.deserialize(p1.serialize())
assert deserialized.equal(p1)
id_match = None
for attempt in range(1, 6):
    try:
        id_match, id_print = d.identify_sync([deserialized])
    except GLib.Error as err:
        print(f"  [identify retry {attempt}] {err.message}")
        continue
    assert d.get_finger_status() == FPrint.FingerStatusFlags.NONE
    print(f"  [identify attempt {attempt}] match={id_match is not None}")
    if id_match is not None:
        break
assert id_match is not None and id_match.equal(deserialized)

d.close_sync()
print("ALL TESTS PASSED!")
