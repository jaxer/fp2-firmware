"""ESP32 component: every C++ harness in this directory, built for the host with sanitizers.

No ESPHome installation, credentials or device are involved. The harnesses link
the component sources directly; `esphome-host/` stubs the few ESPHome headers
the full adapter needs.
"""

import json
from pathlib import Path
import re
import shutil
import subprocess

import pytest

from tests.support import COMPONENT, CXX, CXX_FLAGS, ROOT

HERE = Path(__file__).parent
ONBOARDING = COMPONENT.parent / "fp2_onboarding"
INCLUDES = [
    "-I" + str(COMPONENT),
    "-I" + str(ONBOARDING),
    "-I" + str(ROOT / "contracts/radar_host"),
    "-I" + str(ROOT / "contracts/release"),
]
ADAPTER_SOURCES = """fp2 fp2_uart fp2_entities fp2_configuration fp2_reset fp2_release fp2_sleep sleep_vitals protocol normal_commands occupancy target_zones zone_forecast targets report_names orientation_sensor light_sensor learning configuration_reader configuration_result native_snapshot radar_trial fp2_readback radar_readback""".split()


def frame(payload):
    """One radar UART frame carrying `payload`, as the radar sends it."""
    header = bytearray([0x55, 0, 1, 0, 5, len(payload) >> 8, len(payload) & 255, 0])
    header[7] = (-sum(header[:7])) & 255
    body = bytes(header) + payload
    crc = 0xFFFF
    for byte in body:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return body + crc.to_bytes(2, "little")


def run_harness(directory, harness, sources=(), flags=(), stdin=b""):
    program = directory / harness
    subprocess.run(
        [
            CXX,
            *CXX_FLAGS,
            *flags,
            *INCLUDES,
            str(HERE / (harness + "_harness.cpp")),
            *[str(COMPONENT / (source + ".cpp")) for source in sources],
            "-o",
            str(program),
        ],
        check=True,
    )
    result = subprocess.run([str(program)], input=stdin, capture_output=True)
    assert result.returncode == 0, result.stderr.decode()
    return result.stdout.decode()


SETTINGS_SOURCES = ["../fp2_onboarding/settings_store", "../fp2_onboarding/settings_migration"]

HARNESSES = {
    "zone_forecast": dict(sources=["zone_forecast"]),
    "settings_store": dict(sources=SETTINGS_SOURCES, expect="checks passed"),
    "orientation": dict(sources=["orientation"]),
    "normal_commands": dict(sources=["normal_commands", "protocol"]),
    "radar_trial": dict(sources=["radar_trial"]),
    "occupancy": dict(
        sources=["occupancy", "protocol"], stdin=frame(bytes([1, 4, 0, 1]))
    ),
    "report_names": dict(sources=["report_names", "targets"]),
    "target_zones": dict(
        sources=["target_zones", "targets", "protocol"],
        stdin=frame(bytes.fromhex("011706000100")),
    ),
    "configuration_reader": dict(
        sources=["configuration_reader"], expect="checks passed"
    ),
    "native_snapshot": dict(sources=["native_snapshot"], expect="checks passed"),
    "radar_readback": dict(sources=["radar_readback"], expect="checks passed"),
    "learning": dict(sources=["learning"], expect="checks passed"),
    "radar_xmodem": dict(sources=["radar_xmodem"], expect="checks passed"),
    "button_gestures": dict(
        sources=["button_gestures"], expect="button gesture checks passed"
    ),
    "button_adapter": dict(
        sources=["button_adapter", "button_gestures"],
        expect="button adapter checks passed",
    ),
    "light_filter": dict(
        sources=["light_filter"],
        flags=["-O2", "-ffp-contract=fast"],
        expect="boundaries passed",
    ),
    "fp2_sleep": dict(sources=["sleep_vitals", "normal_commands"]),
    "fp2_uart_policy": dict(),
    "fp2_configuration_result": dict(sources=["configuration_result"]),
}


@pytest.mark.parametrize("harness", HARNESSES)
def test_harness(harness, tmp_path):
    options = dict(HARNESSES[harness])
    expect = options.pop("expect", "")
    assert expect in run_harness(tmp_path, harness, **options)


def test_monitor_protocol_needs_no_component_headers(tmp_path):
    program = tmp_path / "monitor"
    subprocess.run(
        [
            CXX,
            *CXX_FLAGS,
            "-pedantic",
            "-I" + str(ROOT / "contracts/radar_host"),
            str(HERE / "monitor_contract.cpp"),
            "-o",
            str(program),
        ],
        check=True,
    )
    subprocess.run([str(program)], check=True)


@pytest.mark.parametrize("recovery", [False, True])
def test_full_adapter_acknowledges_a_configuration_write(recovery, tmp_path):
    flags = [
        "-DFP2_HOST_TEST",
        "-DUSE_FP2_TARGET_EVENTS",
        "-I" + str(HERE / "esphome-host"),
    ]
    if recovery:
        flags += ["-DUSE_FP2_RADAR_RECOVERY", "-DUSE_FP2_SLEEP_VITALS"]
    output = run_harness(tmp_path, "fp2_component", ADAPTER_SOURCES, flags)
    assert output.startswith("acknowledged (not verified/saved)\n55")


def test_sleep_scene_number_matches_the_radar_firmware():
    scene = (ROOT / "radar/perception/reporting/host_link.h").read_text()
    assert "FP2_RADAR_SCENE_SLEEP = 9" in scene


def test_attribute_ids_come_from_the_shared_contract():
    header = (COMPONENT / "normal_wire.h").read_text()
    assert '#include "normal_attributes.h"' in header
    assert not re.search(r"FP2_ATTR_\w+\s*=", header)
    projection = json.loads((ROOT / "contracts/esp32_headers.json").read_text())
    assert projection["headers"].count("contracts/radar_host/normal_attributes.h") == 1


NVS_GENERATOR = "esp-idf-nvs-partition-gen==0.4.0"


def generate_nvs(directory):
    """A real ESP-IDF NVS image (multi-page blob format, version 2), or skip."""
    big = bytes((i * 7) & 255 for i in range(5000))
    ssid = len(b"test-ssid").to_bytes(4, "little") + b"test-ssid".ljust(32, b"\0")
    password = b"test-password".ljust(64, b"\0") + b"\0"
    # hex2bin values: the generator's `file` encoding is not used because it
    # stored the file name for some keys (observed with sta.ssid, 0.4.0).
    (directory / "nvs.csv").write_text(
        "key,type,encoding,value\n"
        "misc,namespace,,\n"
        "counter,data,u32,7\n"
        "nvs.net80211,namespace,,\n"
        "opmode,data,u8,1\n"
        "sta.ssid,data,hex2bin," + ssid.hex() + "\n"
        "sta.pswd,data,hex2bin," + password.hex() + "\n"
        "sta.authmode,data,u8,3\n"
        "other,namespace,,\n"
        "sta.ssid,data,string,decoy-ssid\n"
        "text,data,string,hello\n"
        "big,data,hex2bin," + big.hex() + "\n"
    )
    uv = shutil.which("uv")
    if uv is None:
        pytest.skip("uv is not installed: cannot fetch " + NVS_GENERATOR)
    command = [
        uv, "run", "--with", NVS_GENERATOR, "python", "-m", "esp_idf_nvs_partition_gen",
        "generate", "nvs.csv", "nvs.bin", "0x8000",
    ]
    try:
        subprocess.run(command, cwd=directory, check=True, capture_output=True, timeout=300)
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired, OSError) as error:
        pytest.skip("cannot run " + NVS_GENERATOR + ": " + str(error))
    return (directory / "nvs.bin").read_bytes(), ssid, password, big


def test_factory_nvs_reader_reads_an_espidf_generated_partition(tmp_path):
    image, ssid, password, big = generate_nvs(tmp_path)
    out = run_harness(
        tmp_path, "nvs_reader", sources=SETTINGS_SOURCES, stdin=image
    )
    lines = {line.split(" ")[0]: line.split(" ") for line in out.splitlines()}
    assert lines["nvs.net80211/sta.ssid"][1:4] == ["1", "36", ssid.hex()]
    assert lines["nvs.net80211/sta.pswd"][1:4] == ["1", "65", password.hex()]
    assert lines["nvs.net80211/sta.missing"][1] == "0"
    assert lines["no.such.ns/sta.ssid"][1] == "0"
    # The same key in another namespace is a different value.
    assert bytes.fromhex(lines["other/sta.ssid"][3]).rstrip(b"\0") == b"decoy-ssid"
    assert bytes.fromhex(lines["other/text"][3]).rstrip(b"\0") == b"hello"
    assert lines["other/big"][1:4] == ["1", "5000", big.hex()]
    assert lines["migrate"][1:] == ["1", "1", "test-ssid", "test-password"]
