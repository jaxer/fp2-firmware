"""FP2 diagnostics and opt-in allowlisted occupancy queries/ACKs."""

import json
import logging
import struct
import zlib
from pathlib import Path
from esphome.components import esp32
import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.core import CORE
from esphome.components import binary_sensor, sensor, text_sensor, uart, i2c, update
from esphome.const import (
    CONF_ID,
    CONF_RAW_DATA_ID,
    DEVICE_CLASS_OCCUPANCY,
    CONF_TX_PIN,
    CONF_UART_ID,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_TOTAL_INCREASING,
    STATE_CLASS_MEASUREMENT,
    DEVICE_CLASS_ILLUMINANCE,
    UNIT_LUX,
)

_LOGGER = logging.getLogger(__name__)
DEPENDENCIES = ["uart"]
AUTO_LOAD = ["sensor", "text_sensor", "binary_sensor", "update"]

fp2_ns = cg.esphome_ns.namespace("fp2")
FP2Component = fp2_ns.class_("FP2Component", cg.Component, uart.UARTDevice)
RadarFirmwareUpdate = fp2_ns.class_("RadarFirmwareUpdate", update.UpdateEntity)
COUNTERS = ("received_valid_frames", "rejected_frames", "bytes_received")


def parse_radar_firmware(data):
    """Validate a radar firmware container (format 1); return (version, bank_size)."""
    if len(data) < 32 or data[:4] != b"FP2F":
        raise cv.Invalid("radar_firmware is not a radar firmware container (magic)")
    _, form, count, version, bank, _, _, crc, reserved = struct.unpack_from(
        "<4sHHIIIIII", data
    )
    if form != 1:
        raise cv.Invalid(f"radar_firmware has unsupported format {form}")
    if (
        not 0 < count <= 4096
        or not 512 <= bank <= 0x400000
        or bank % 512
        or reserved
        or 32 + 12 * count > len(data)
    ):
        raise cv.Invalid("radar_firmware header is malformed")
    if zlib.crc32(data[32:]) != crc:
        raise cv.Invalid("radar_firmware payload CRC mismatch")
    end = 16
    for index in range(count):
        offset, source, length = struct.unpack_from("<III", data, 32 + 12 * index)
        if (
            length == 0
            or offset < end
            or offset + length > bank
            or source < 32 + 12 * count
            or source + length > len(data)
        ):
            raise cv.Invalid("radar_firmware segment table is malformed")
        end = offset + length
    return version, bank


def radar_firmware_path(value):
    value = cv.string_strict(value)
    if not value:
        return value  # an empty substitution means: build without radar firmware
    path = Path(value)
    if not path.is_absolute():
        path = Path(CORE.config_dir) / path
    if not path.is_file():
        raise cv.Invalid(f"radar_firmware file not found: {path}")
    parse_radar_firmware(path.read_bytes())
    return str(path)


def radar_firmware_defaults(config):
    """Without radar_firmware the feature is absent; with it the entities have fixed names."""
    if not config.get("radar_firmware"):
        config.pop("radar_firmware", None)
        for key in ("radar_firmware_update", "radar_firmware_state"):
            if key in config:
                raise cv.Invalid(f"{key} requires radar_firmware")
        return config
    if not config.get("radar_recovery"):
        raise cv.Invalid("radar_firmware requires radar_recovery")
    if "loader_install_status" in config:
        raise cv.Invalid("radar_firmware cannot be combined with loader_install_status")
    config.setdefault(
        "radar_firmware_update",
        RADAR_UPDATE_SCHEMA({"name": "Radar firmware"}),
    )
    config.setdefault(
        "radar_firmware_state",
        text_sensor.text_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC)(
            {"name": "Radar firmware state"}
        ),
    )
    return config


RADAR_UPDATE_SCHEMA = update.update_schema(
    RadarFirmwareUpdate, device_class="firmware", entity_category="config"
)


def unique_zones(config):
    if ("illuminance" in config) != ("light_i2c_id" in config):
        raise cv.Invalid("illuminance and light_i2c_id must be configured together")
    ids = [zone["zone_id"] for zone in config.get("zones", [])]
    native_ids = [zone["zone_id"] for zone in config.get("native_zones", [])]
    if len(native_ids) != len(set(native_ids)):
        raise cv.Invalid("Each fp2 native zone_id must be unique")
    if any("posture" in zone for zone in config.get("native_zones", [])) and not (
        config.get("enable_posture_reports", False)
    ):
        raise cv.Invalid("A native zone posture requires enable_posture_reports")
    if len(ids) != len(set(ids)):
        raise cv.Invalid("Each fp2 zone_id must be unique")
    if config.get("enable_native_snapshot", False) and not config.get(
        "allow_tx", False
    ):
        raise cv.Invalid("enable_native_snapshot requires allow_tx")
    if config.get("allow_configuration", False) and not config.get("allow_tx", False):
        raise cv.Invalid("allow_configuration requires allow_tx")
    if config.get("enable_target_events", False) and not config.get(
        "enable_target_reports", False
    ):
        raise cv.Invalid("enable_target_events requires enable_target_reports")
    if config.get("enable_posture_reports", False) and not config.get(
        "enable_target_reports", False
    ):
        raise cv.Invalid("enable_posture_reports requires enable_target_reports")
    if config.get("enable_target_reports", False) and not config.get("allow_tx", False):
        raise cv.Invalid("enable_target_reports requires allow_tx")
    if config.get("enable_orientation", False) and "orientation_i2c_id" not in config:
        raise cv.Invalid("enable_orientation requires orientation_i2c_id")
    if not config.get("enable_orientation", False) and "orientation_i2c_id" in config:
        raise cv.Invalid("orientation_i2c_id requires enable_orientation")
    if config.get("orientation_native_i2c", False) and not config.get(
        "enable_orientation", False
    ):
        raise cv.Invalid("orientation_native_i2c requires enable_orientation")
    return config


def grid_hex(value):
    value = cv.string_strict(value)
    if len(value) != 80 or any(char not in "0123456789abcdefABCDEF" for char in value):
        raise cv.Invalid(
            "grid must contain exactly 80 hexadecimal characters (40 bytes)"
        )
    return value.lower()


SLEEP_NUMERIC = (
    "heart_rate",
    "respiration_rate",
    "heart_confidence",
    "respiration_confidence",
    "raw_stage",
    "coarse_state",
)
SLEEP_STATUS = ("heart_status", "respiration_status")
SLEEP_SCHEMA = cv.Schema(
    {
        cv.Optional("presence"): binary_sensor.binary_sensor_schema(),
        cv.Optional("in_bed"): binary_sensor.binary_sensor_schema(),
        **{
            cv.Optional(key): sensor.sensor_schema(
                accuracy_decimals=0,
                state_class=STATE_CLASS_MEASUREMENT,
                **(
                    {"unit_of_measurement": "bpm"}
                    if key == "heart_rate"
                    else {"unit_of_measurement": "breaths/min"}
                    if key == "respiration_rate"
                    else {"entity_category": ENTITY_CATEGORY_DIAGNOSTIC}
                ),
            )
            for key in SLEEP_NUMERIC
        },
        **{
            cv.Optional(key): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            )
            for key in SLEEP_STATUS
        },
    }
)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(FP2Component),
            cv.Optional("allow_tx", default=False): cv.boolean,
            cv.Optional("radar_recovery", default=False): cv.boolean,
            cv.Optional("sleep_vitals"): SLEEP_SCHEMA,
            cv.Optional("radar_firmware"): radar_firmware_path,
            cv.Optional("radar_firmware_update"): RADAR_UPDATE_SCHEMA,
            cv.Optional("radar_firmware_state"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.GenerateID(CONF_RAW_DATA_ID): cv.declare_id(cg.uint8),
            cv.Optional("radar_upload_result"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional("loader_install_status"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional("enable_native_snapshot", default=False): cv.boolean,
            cv.Optional("allow_configuration", default=False): cv.boolean,
            cv.Optional("enable_target_reports", default=False): cv.boolean,
            cv.Optional("enable_target_events", default=False): cv.boolean,
            cv.Optional("enable_posture_reports", default=False): cv.boolean,
            cv.Optional("enable_orientation", default=False): cv.boolean,
            cv.Optional("orientation_native_i2c", default=False): cv.boolean,
            cv.Optional("orientation_i2c_id"): cv.use_id(i2c.I2CBus),
            cv.Optional("light_i2c_id"): cv.use_id(i2c.I2CBus),
            cv.Optional("prelight_zones"): text_sensor.text_sensor_schema(),
            cv.Optional("approaching_zones"): text_sensor.text_sensor_schema(),
            cv.Optional("leaving_zones"): text_sensor.text_sensor_schema(),
            cv.Optional("target_count"): sensor.sensor_schema(accuracy_decimals=0),
            cv.Optional("measured_tilt"): sensor.sensor_schema(
                accuracy_decimals=0,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                unit_of_measurement="°",
            ).extend({cv.Optional("disabled_by_default", default=True): cv.boolean}),
            cv.Optional("mounting_direction"): sensor.sensor_schema(
                accuracy_decimals=0, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ).extend({cv.Optional("disabled_by_default", default=True): cv.boolean}),
            cv.Optional("orientation_read_failures"): sensor.sensor_schema(
                accuracy_decimals=0, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ).extend({cv.Optional("disabled_by_default", default=True): cv.boolean}),
            cv.Optional("illuminance"): sensor.sensor_schema(
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_ILLUMINANCE,
                state_class=STATE_CLASS_MEASUREMENT,
                unit_of_measurement=UNIT_LUX,
            ),
            cv.Optional(
                "stale_timeout", default="90s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional(
                "diagnostic_interval", default="1s"
            ): cv.positive_time_period_milliseconds,
            cv.Optional("query_interval", default="10s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=50)),
            ),
            cv.Optional("presence"): binary_sensor.binary_sensor_schema(
                device_class=DEVICE_CLASS_OCCUPANCY,
            ),
            cv.Optional("radar_configuration"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ),
            cv.Optional("learning_status"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ),
            cv.Optional("auto_edge_candidate"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC
            ),
            cv.Optional("configuration_status"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional("native_zones", default=[]): cv.ensure_list(
                binary_sensor.binary_sensor_schema(
                    device_class=DEVICE_CLASS_OCCUPANCY
                ).extend(
                    {
                        cv.Required("zone_id"): cv.int_range(min=1, max=30),
                        cv.Optional("posture"): text_sensor.text_sensor_schema(),
                    }
                )
            ),
            cv.Optional("zones", default=[]): cv.ensure_list(
                binary_sensor.binary_sensor_schema(
                    device_class=DEVICE_CLASS_OCCUPANCY
                ).extend(
                    {
                        cv.Required("zone_id"): cv.int_range(min=1, max=30),
                        cv.Optional("grid"): grid_hex,
                    }
                )
            ),
            **{
                cv.Optional(key): sensor.sensor_schema(
                    accuracy_decimals=0,
                    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
                    state_class=STATE_CLASS_TOTAL_INCREASING,
                )
                for key in COUNTERS
            },
            cv.Optional("last_report"): text_sensor.text_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
            cv.Optional("radar_traffic"): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA),
    unique_zones,
    radar_firmware_defaults,
)


def reject_tx(hub_config):
    if CONF_TX_PIN in hub_config:
        raise cv.Invalid("fp2 is RX-only: remove tx_pin from its UART bus")
    return hub_config


def final_validate(config):
    # UART's validator returns a copy with uart_id replaced by the resolved hub.
    # Keep that result out of the component config: code generation needs its ID.
    full_config = fv.full_config.get()
    if config["radar_recovery"] and (not CORE.is_esp32 or not config["allow_tx"]):
        raise cv.Invalid("radar_recovery requires ESP32 and allow_tx")
    if "radar_upload_result" in config and not config["radar_recovery"]:
        raise cv.Invalid("radar_upload_result requires radar_recovery")
    if "loader_install_status" in config and not config["radar_recovery"]:
        raise cv.Invalid("loader_install_status requires radar_recovery")
    if config["enable_target_events"]:
        api_config = full_config.get("api")
        if not api_config or not api_config.get("homeassistant_services", False):
            raise cv.Invalid(
                "enable_target_events requires api.homeassistant_services: true"
            )
    if config["orientation_native_i2c"]:
        if not CORE.is_esp32:
            raise cv.Invalid("orientation_native_i2c requires ESP32")
        bus_path = full_config.get_path_for_id(config["orientation_i2c_id"])[:-1]
        bus_config = full_config.get_config_for_path(bus_path)
        if not bus_config[CONF_ID].type.inherits_from(i2c.InternalI2CBus):
            raise cv.Invalid("orientation_native_i2c requires an internal I2C bus")
    hub_path = full_config.get_path_for_id(config[CONF_UART_ID])[:-1]
    hub_config = full_config.get_config_for_path(hub_path)
    with cv.prepend_path([cv.ROOT_CONFIG_PATH] + hub_path):
        if not config["allow_tx"]:
            reject_tx(hub_config)
        elif CONF_TX_PIN not in hub_config:
            raise cv.Invalid("fp2 allow_tx requires a UART tx_pin")
    uart.final_validate_device_schema(
        "fp2", require_rx=True, data_bits=8, parity="NONE", stop_bits=1
    )(dict(config))
    return config


FINAL_VALIDATE_SCHEMA = final_validate


def stage_wire_contracts():
    root = Path(__file__).resolve().parents[3]
    projection = json.loads((root / "contracts/esp32_headers.json").read_text())
    if projection["version"] != 1:
        raise cv.Invalid("unsupported FP2 contract projection")
    names = set()
    for relative in projection["headers"]:
        path = Path(relative)
        if (
            path.is_absolute()
            or ".." in path.parts
            or path.parts[0] != "contracts"
            or path.suffix != ".h"
            or path.name in names
        ):
            raise cv.Invalid("invalid FP2 wire contract path")
        names.add(path.name)
        esp32.add_extra_build_file(
            "src/esphome/components/fp2/" + path.name, root / path
        )


async def to_code(config):
    stage_wire_contracts()
    var = cg.new_Pvariable(config[CONF_ID])
    cg.add(
        var.set_diagnostic_interval(config["diagnostic_interval"].total_milliseconds)
    )
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)
    for key in (
        "target_count",
        "measured_tilt",
        "mounting_direction",
        "orientation_read_failures",
    ):
        if key in config:
            entity = await sensor.new_sensor(config[key])
            cg.add(getattr(var, f"set_{key}")(entity))
    if "illuminance" in config:
        cg.add_define("USE_FP2_LIGHT")
        bus = await cg.get_variable(config["light_i2c_id"])
        cg.add(var.set_light_i2c_bus(bus))
        entity = await sensor.new_sensor(config["illuminance"])
        cg.add(var.set_illuminance(entity))
    if "sleep_vitals" in config:
        cg.add_define("USE_FP2_SLEEP_VITALS")
        cg.add(var.set_sleep_enabled(True))
        for key in ("presence", "in_bed"):
            if key in config["sleep_vitals"]:
                entity = await binary_sensor.new_binary_sensor(
                    config["sleep_vitals"][key]
                )
                cg.add(getattr(var, "set_sleep_" + key)(entity))
        for index, key in enumerate(SLEEP_NUMERIC):
            if key in config["sleep_vitals"]:
                entity = await sensor.new_sensor(config["sleep_vitals"][key])
                cg.add(var.set_sleep_sensor(index, entity))
        for key, setter in (
            ("heart_status", "set_sleep_hr_status"),
            ("respiration_status", "set_sleep_br_status"),
        ):
            if key in config["sleep_vitals"]:
                entity = await text_sensor.new_text_sensor(config["sleep_vitals"][key])
                cg.add(getattr(var, setter)(entity))
    cg.add(var.set_allow_tx(config["allow_tx"]))
    if config["radar_recovery"]:
        cg.add_define("USE_FP2_RADAR_RECOVERY")
        if "radar_upload_result" in config:
            result = await text_sensor.new_text_sensor(config["radar_upload_result"])
            cg.add(var.set_radar_upload_result(result))
        if "radar_firmware" in config:
            cg.add_define("USE_FP2_RADAR_FIRMWARE")
            data = Path(config["radar_firmware"]).read_bytes()
            version, bank = parse_radar_firmware(data)
            _LOGGER.info(
                "Embedding radar firmware %s: version %d, %d bytes, bank %d bytes",
                config["radar_firmware"],
                version,
                len(data),
                bank,
            )
            blob = cg.progmem_array(
                config[CONF_RAW_DATA_ID],
                cg.RawExpression("{" + ",".join(str(byte) for byte in data) + "}"),
            )
            cg.add(var.set_radar_firmware(blob, len(data)))
            entity = await update.new_update(config["radar_firmware_update"])
            cg.add(entity.set_parent(var))
            cg.add(var.set_radar_firmware_update(entity))
            state = await text_sensor.new_text_sensor(config["radar_firmware_state"])
            cg.add(var.set_radar_firmware_state(state))
        if "loader_install_status" in config:
            cg.add_define("USE_FP2_LOADER_INSTALL")
            result = await text_sensor.new_text_sensor(config["loader_install_status"])
            cg.add(var.set_loader_install_status(result))
    cg.add(var.set_enable_native_snapshot(config["enable_native_snapshot"]))
    cg.add(var.set_allow_configuration(config["allow_configuration"]))
    cg.add(var.set_enable_orientation(config["enable_orientation"]))
    if config["enable_orientation"]:
        cg.add_define("USE_FP2_ORIENTATION")
        bus = await cg.get_variable(config["orientation_i2c_id"])
        cg.add(var.set_orientation_i2c_bus(bus))
        if config["orientation_native_i2c"]:
            bus_config = next(
                entry
                for entry in CORE.config["i2c"]
                if str(entry[CONF_ID]) == str(config["orientation_i2c_id"])
            )
            cg.add(var.set_orientation_native_i2c(bus, bus_config["frequency"]))
    cg.add(var.set_enable_target_reports(config["enable_target_reports"]))
    cg.add(var.set_enable_target_events(config["enable_target_events"]))
    cg.add(var.set_enable_posture_reports(config["enable_posture_reports"]))
    if config["enable_target_events"]:
        cg.add_define("USE_FP2_TARGET_EVENTS")
    cg.add(var.set_stale_timeout(config["stale_timeout"].total_milliseconds))
    cg.add(var.set_query_interval(config["query_interval"].total_milliseconds))
    if "presence" in config:
        entity = await binary_sensor.new_binary_sensor(config["presence"])
        cg.add(var.set_presence(entity))
    for key in (
        "learning_status",
        "auto_edge_candidate",
        "radar_configuration",
        "configuration_status",
        "prelight_zones",
        "approaching_zones",
        "leaving_zones",
    ):
        if key in config:
            entity = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(var, f"set_{key}")(entity))
    for zone in config["native_zones"]:
        entity = await binary_sensor.new_binary_sensor(zone)
        cg.add(var.add_native_zone(zone["zone_id"], entity))
        if "posture" in zone:
            entity = await text_sensor.new_text_sensor(zone["posture"])
            cg.add(var.add_native_zone_posture(zone["zone_id"], entity))
    for zone in config["zones"]:
        entity = await binary_sensor.new_binary_sensor(zone)
        cg.add(var.add_zone(zone["zone_id"], entity))
        if "grid" in zone:
            cg.add(
                var.set_zone_grid(zone["zone_id"], list(bytes.fromhex(zone["grid"])))
            )
    for key in COUNTERS:
        if key in config:
            entity = await sensor.new_sensor(config[key])
            cg.add(getattr(var, f"set_{key}")(entity))
    if "last_report" in config:
        entity = await text_sensor.new_text_sensor(config["last_report"])
        cg.add(var.set_last_report(entity))
    if "radar_traffic" in config:
        entity = await binary_sensor.new_binary_sensor(config["radar_traffic"])
        cg.add(var.set_radar_traffic(entity))
