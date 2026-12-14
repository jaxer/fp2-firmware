#!/usr/bin/env python3
"""Fetch and verify only TI GTRACK 0.112 sources from Industrial Toolbox 4.7.0."""

import argparse
import hashlib
import io
import urllib.request
import zipfile
from pathlib import Path

PACKAGE = "mmwave_industrial_toolbox_4_7_0"
ARCHIVE_URL = (
    f"https://downloads.ti.com/ccs/esd/tirex/zips/{PACKAGE}/{PACKAGE}__linux.zip"
)
ARCHIVE_SIZE = 1018686298
LIBRARY_PATH = Path("ti/alg/gtrack")
ARCHIVE_PATH = f"{PACKAGE}/labs/common/src/dpu/trackerproc_overhead/packages/{LIBRARY_PATH.as_posix()}"
DEFAULT_OUTPUT = Path(__file__).resolve().parents[2] / ".tools/radar-gtrack"
DIGESTS = {
    "gtrack.h": "7bbb2982211384f00af9e40a77aa2ad872af25317ff491868fc809365d36f1d1",
    "include/gtrack_2d.h": "7b346f598830b3b50d07a09b0a504909ceffd2ba293b5781cb193337fbf6c0d3",
    "include/gtrack_3d.h": "e4b386333027fd36631170bdfc3ef839b1fcd6371e410c19ccbd1a49cc9cef3c",
    "include/gtrack_int.h": "a0cbc207d582d006c9f382dba28533ccf9c76c35c2f69c0aa107d87d0804c2f0",
    "include/gtrack_listlib.h": "b189faa2d8d84fcfa13cd242694faadf373599c912cbfa1da0a1991bb1fd8a0f",
    "src/gtrack_create.c": "35641853bd0765f720b51fcd2ae11e537261a1e32a3801ea569e63ed4a7ce6ff",
    "src/gtrack_delete.c": "027eb50012013adee2fb8861d9dcccefbfe6d4d833f55e51e0cf0a144e02d3c2",
    "src/gtrack_listlib.c": "ebc762d66ee2ada44608e49c945b65021a163e59908466d16d5716232203cf9f",
    "src/gtrack_math.c": "f3505d9f082b29ddb2fa564d74d88788f1863f1cf4c427193f8291ef643df732",
    "src/gtrack_module.c": "99454cca9a1684bde35a02d982522fe27fff85e6ea18bf4e53289d4b4c1fdb6f",
    "src/gtrack_step.c": "39521e73dc805c5548a13ea0a408ef1e33d61c20da9b901a045734ce1263f4bb",
    "src/gtrack_unit_create.c": "36fedf1d14c6291988e80012a22da0e808639b9a75fff6cd6b8669f407064fc3",
    "src/gtrack_unit_delete.c": "c857e6ea436c98206475595111e4cf2a1a50304b622c72266a9629289f63cdac",
    "src/gtrack_unit_event.c": "2aabe531713adf4d5f4409ef633e77a34e98614899720e76e205c1217bd3418f",
    "src/gtrack_unit_get.c": "1591d5ea011611dc06d76735097fa9a6724f23acedd074ad2b5e77efd8eeeb5e",
    "src/gtrack_unit_predict.c": "1758ff421ed192dcd89bf8a60f0789f39d0ba187ca748e623f0b5a33264e00f3",
    "src/gtrack_unit_report.c": "c3d6b78cdbabdc60bff0368c2c465e1490c5c0c78e8e4b32becc291b27d77e04",
    "src/gtrack_unit_score.c": "7580de8b0d3f2627f81dbe9701af5773554a3cfc0be3309b6fe5345fc1ca16b6",
    "src/gtrack_unit_start.c": "a2787f5abb1454bc67b372e89d98fc9537ce369c5a2da4cf64c40099514b5127",
    "src/gtrack_unit_stop.c": "abb934c2929d9fb204baa8d7594ab07a5bfd8439408a165c913f502ed73ba911",
    "src/gtrack_unit_update.c": "7df0eb6d393c18d1d63baeb7a6438a8baf22a6975ee17306b00a458cacf73db6",
    "src/gtrack_utilities.c": "38d8f692757479d9af4370b576bb3b076b8b335aacadecfd91d4fd7a2a36bab0",
    "src/gtrack_utilities_2d.c": "2687a49098c93b0ae8a3f3364ae5a671b5e22ec7f0cffdc3578da4096838e8ae",
    "src/gtrack_utilities_3d.c": "a196de1b69089f7d9734659e4dd414d6db8fc2fe083e3a44af70b3b74c645efb",
}


class ToolboxArchive(io.RawIOBase):
    """Seek in the official ZIP through HTTP byte ranges."""

    def __init__(self):
        self.position = 0

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=io.SEEK_SET):
        base = {io.SEEK_SET: 0, io.SEEK_CUR: self.position, io.SEEK_END: ARCHIVE_SIZE}[
            whence
        ]
        if base + offset < 0:
            raise ValueError("negative Toolbox ZIP offset")
        self.position = base + offset
        return self.position

    def readinto(self, buffer):
        start = self.position
        end = min(start + len(buffer), ARCHIVE_SIZE)
        if end <= start:
            return 0
        request = urllib.request.Request(
            ARCHIVE_URL, headers={"Range": f"bytes={start}-{end - 1}"}
        )
        with urllib.request.urlopen(request, timeout=30) as reply:
            if (
                reply.status != 206
                or reply.headers["Content-Range"]
                != f"bytes {start}-{end - 1}/{ARCHIVE_SIZE}"
            ):
                raise OSError("TI returned an unexpected Toolbox ZIP range")
            data = reply.read(end - start)
        if len(data) != end - start:
            raise OSError("TI returned a truncated Toolbox ZIP range")
        buffer[: len(data)] = data
        self.position = end
        return len(data)


def verify(name, data):
    if hashlib.sha256(data).hexdigest() != DIGESTS[name]:
        raise ValueError(f"GTRACK source digest mismatch for {name}")


def fetch(archive, output):
    sources = {}
    with zipfile.ZipFile(archive) as package:
        for name in DIGESTS:
            data = package.read(f"{ARCHIVE_PATH}/{name}")
            verify(name, data)
            sources[name] = data
    for name, data in sources.items():
        destination = output / LIBRARY_PATH / name
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_bytes(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--archive", type=Path, help="Use an existing TI Industrial Toolbox 4.7.0 ZIP"
    )
    mode.add_argument(
        "--check",
        action="store_true",
        help="Verify the extracted sources without network access",
    )
    args = parser.parse_args()
    if args.check:
        for name in DIGESTS:
            verify(name, (args.output / LIBRARY_PATH / name).read_bytes())
    elif args.archive is not None:
        fetch(args.archive, args.output)
    else:
        with io.BufferedReader(ToolboxArchive(), buffer_size=65536) as archive:
            fetch(archive, args.output)
    print(
        f"Verified {len(DIGESTS)} TI GTRACK source files under {args.output / LIBRARY_PATH}"
    )


if __name__ == "__main__":
    main()
