#!/bin/sh -e

if [ ! -x "$UDEV_HWDB" ]; then
    echo "E: UDEV_HWDB (${UDEV_HWDB}) unset or not executable."
    exit 1
fi

if [ "$UDEV_HWDB_CHECK_CONTENTS" = 1 ] || [ "$UDEV_HWDB_CHECK_A921" = 1 ]; then
    generated_rules=$(mktemp "${TMPDIR:-/tmp}/libfprint.hwdb.XXXXXX")
    trap 'rm -f -- "$generated_rules"' EXIT
else
    generated_rules=/dev/null
fi

if ! "$UDEV_HWDB" > "$generated_rules"; then
    echo "E: UDEV_HWDB (${UDEV_HWDB}) failed to run without error."
    exit 1
fi

if [ "$UDEV_HWDB_CHECK_A921" = 1 ]; then
    if ! awk '
        /^# / { section = $0 }
        $0 == "usb:v10A5pA921*" {
            count++
            if (section != "# Supported by libfprint driver fpca921")
                invalid = 1
        }
        END { exit (count != 1 || invalid) }
    ' "$generated_rules"; then
        echo "E: Expected one supported fpca921 HWDB entry."
        exit 1
    fi
    exit 0
fi

if [ "$UDEV_HWDB_CHECK_CONTENTS" != 1 ]; then
    exit 77
fi

if ! diff -u "$MESON_SOURCE_ROOT/data/autosuspend.hwdb" "$generated_rules"; then
    echo "E: Autosuspend file needs to be re-generated!"
    echo "   meson compile -C $MESON_BUILD_ROOT sync-udev-hwdb"
    exit 1
fi
