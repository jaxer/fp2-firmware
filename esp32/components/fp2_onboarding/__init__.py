"""FP2 onboarding: settings a generic image cannot carry, kept outside the factory NVS."""

import base64
from pathlib import Path

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.components.esphome.ota import ESPHomeOTAComponent
from esphome.const import CONF_ID
from esphome.core import CORE
from esphome import yaml_util

CODEOWNERS = []
AUTO_LOAD = ["text_sensor"]

fp2_onboarding_ns = cg.esphome_ns.namespace("fp2_onboarding")
Onboarding = fp2_onboarding_ns.class_("Onboarding", cg.Component)

SEED_KEYS = ("wifi_ssid", "wifi_password", "api_encryption_key", "ota_password")


def seed_path(value):
    value = cv.string(value)
    if not value:
        return value
    path = Path(value)
    if not path.is_absolute() or not path.is_file():
        raise cv.Invalid(f"seed_file must be an existing absolute path: {value}")
    return str(path)


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(Onboarding),
        cv.Optional("ota_id"): cv.use_id(ESPHomeOTAComponent),
        cv.Optional("status"): text_sensor.text_sensor_schema(
            entity_category="diagnostic", icon="mdi:wifi-cog"
        ),
        # A local configuration (secrets.yaml) whose values an image replacing
        # an older, credential-baked build takes over. Released images: empty.
        cv.Optional("seed_file", default=""): seed_path,
        cv.Optional("seed_name", default=""): cv.string,
        cv.Optional("seed_friendly_name", default=""): cv.string,
    }
).extend(cv.COMPONENT_SCHEMA)


def load_seed(path):
    data = yaml_util.load_yaml(Path(path))
    if not isinstance(data, dict):
        raise cv.Invalid("seed_file is not a mapping")
    seed = {key: str(data[key]) for key in SEED_KEYS if key in data}
    if "api_encryption_key" in seed:
        key = base64.b64decode(seed["api_encryption_key"], validate=True)
        if len(key) != 32:
            raise cv.Invalid("seed api_encryption_key must be 32 bytes")
        seed["api_encryption_key"] = key
    if len(seed.get("wifi_ssid", "")) > 32 or len(seed.get("wifi_password", "")) > 64:
        raise cv.Invalid("seed Wi-Fi credentials too long")
    return seed


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    if "ota_id" in config:
        ota = await cg.get_variable(config["ota_id"])
        cg.add(var.set_ota(ota))
    if "status" in config:
        status = await text_sensor.new_text_sensor(config["status"])
        cg.add(var.set_status(status))
    if config["seed_file"]:
        seed = load_seed(config["seed_file"])
        fields = {
            "wifi_ssid": seed.get("wifi_ssid", ""),
            "wifi_password": seed.get("wifi_password", ""),
            "ota_password": seed.get("ota_password", ""),
            "name": config["seed_name"],
            "friendly_name": config["seed_friendly_name"],
        }
        for field, value in fields.items():
            if value:
                cg.add(cg.RawExpression(f"{var}->seed().{field} = {cg.safe_exp(value)}"))
        if "api_encryption_key" in seed:
            for index, byte in enumerate(seed["api_encryption_key"]):
                cg.add(cg.RawExpression(f"{var}->seed().api_psk[{index}] = {byte}"))
            cg.add(cg.RawExpression(f"{var}->seed().has_api_psk = true"))
        CORE.data.setdefault("fp2_onboarding", {})["seeded"] = True
