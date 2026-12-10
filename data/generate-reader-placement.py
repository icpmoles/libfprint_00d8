# SPDX-License-Identifier: LGPL-2.1-or-later

import sys
from pathlib import Path
from typing import NamedTuple


class Reader(NamedTuple):
    vendor: str
    product: str
    port: str
    dmi: str
    position: str


readers = [
    Reader(vendor="06cb", product="00f9", port="5",
           dmi="*:svnLENOVO:pn21MC*:pvrThinkPadT14Gen5:*", position="power-button under-the-lid"),
]


def lookup_key(vendor, product, port, modalias):
    return f"fingerprint:usb:v{vendor}p{product}:port:{port}:{modalias}"


def main(rules_path, hwdb_path):
    header = "# SPDX-License-Identifier: LGPL-2.1-or-later\n"
    with Path(rules_path).open("w") as rules:
        rules.write(header)
        for vendor, product in sorted({(r.vendor, r.product) for r in readers}):
            key = lookup_key(vendor, product, "$attr{devpath}", "$attr{[dmi/id]modalias}")
            rules.write(
                'ACTION!="remove", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", '
                f'ATTR{{idVendor}}=="{vendor}", ATTR{{idProduct}}=="{product}", '
                'ATTR{removable}=="fixed", '
                f'IMPORT{{builtin}}="hwdb \'{key}\'"\n'
            )

    with Path(hwdb_path).open("w") as hwdb:
        hwdb.write(header)
        hwdb.write("# ID_FINGERPRINT_READER_POSITION takes space-separated FpDevicePosition flag nicknames.\n")
        hwdb.write("# A missing entry means the reader's placement is unknown.\n")
        for reader in readers:
            key = lookup_key(reader.vendor, reader.product, reader.port, f"dmi:{reader.dmi}")
            hwdb.write(
                f"\n{key}\n"
                f" ID_FINGERPRINT_READER_POSITION={reader.position}\n"
            )


if __name__ == "__main__":
    main(*sys.argv[1:])
