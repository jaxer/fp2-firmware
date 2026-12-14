"""CFAR: the pipelined detector must return exactly the hits of the scalar one.

`dss_cfar.c` carries two implementations selected by FP2_CFAR_PIPELINED. The
scalar one is compiled under `reference_` names and both run on the same maps.
"""

from pathlib import Path

from tests.support import FW, run_c

HERE = Path(__file__).parent


def test_pipelined_hits_equal_scalar_reference(tmp_path):
    source = FW["dss_cfar.c"].read_text()
    assert source.count("#define FP2_CFAR_PIPELINED 1") == 1
    reference = source.replace(
        "#define FP2_CFAR_PIPELINED 1", "#define FP2_CFAR_PIPELINED 0"
    )
    for name in ("fp2_dss_cfar", "fp2_dss_sleep_cfar"):
        reference = reference.replace(name, "reference_" + name)
    (tmp_path / "reference.c").write_text(reference)
    output = run_c(
        tmp_path, "cfar", HERE / "cfar.c", FW["dss_cfar.c"], tmp_path / "reference.c"
    )
    assert "zero count/order/byte mismatches" in output
