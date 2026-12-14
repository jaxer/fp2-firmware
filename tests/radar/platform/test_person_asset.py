"""Person-classifier asset loader: an unavailable asset never yields a model.

The classifier coefficients are read from the factory area of the radar flash
at boot. Without them the loader must fail and leave the output cleared.
"""

import ctypes as C
import subprocess

from tests.support import CC, C_FLAGS, FW

MODEL_BYTES = 43500
READ = C.CFUNCTYPE(C.c_bool, C.c_void_p, C.c_uint32, C.c_void_p, C.c_size_t)
GUARD = b"\xa5" * 4


def test_missing_asset_is_unavailable_and_clears_the_output(tmp_path):
    library = tmp_path / "asset.so"
    command = [
        CC,
        *C_FLAGS,
        "-shared",
        "-fPIC",
        str(FW["mss_person_asset.c"]),
        *FW.include_flags(),
    ]
    subprocess.run([*command, "-o", str(library)], check=True)
    load = C.CDLL(str(library)).fp2_mss_person_asset_load
    load.argtypes = [C.c_void_p, READ, C.c_void_p]
    load.restype = C.c_bool

    output = (C.c_uint32 * ((MODEL_BYTES + 8) // 4))()
    model = C.byref(output, 4)
    erased_flash = bytes([255]) * 0x800000
    out_of_bounds = []

    @READ
    def read_erased(_context, address, target, size):
        if address % 4 or size > 128 or address < 0x40000 or address + size > 0x77D08:
            out_of_bounds.append((address, size))
            return False
        C.memmove(target, erased_flash[address : address + size], size)
        return True

    for callback in (read_erased, READ(0)):
        C.memset(C.addressof(output), 0xA5, C.sizeof(output))
        assert not load(model, callback, None)
        assert bytes(output)[:4] == GUARD and bytes(output)[-4:] == GUARD
        assert bytes(output)[4 : 4 + MODEL_BYTES] == bytes(MODEL_BYTES)
    assert not out_of_bounds
    assert not load(None, READ(0), None)
