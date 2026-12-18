"""Number platform for Marstek BLE."""

from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import number
from esphome.const import DEVICE_CLASS_POWER, ENTITY_CATEGORY_CONFIG, UNIT_WATT

from . import (
    CONF_CONNECTION_MODE,
    CONF_MARSTEK_BLE_ID,
    CONNECTION_MODE_PERSISTENT,
    MarstekBLE,
    marstek_ble_ns,
)

DEPENDENCIES = ["marstek_ble"]
MULTI_CONF = True

MarstekNumber = marstek_ble_ns.class_(
    "MarstekNumber",
    number.Number,
    cg.Parented.template(MarstekBLE),
)

CONF_MAX_POWER_LIMIT = "max_power_limit"
CONF_AC_POWER_LIMIT = "ac_power_limit"
CONF_TOTAL_POWER_LIMIT = "total_power_limit"

NUMBERS = {
    CONF_MAX_POWER_LIMIT: (0x15, "set_max_power_limit_number"),
    CONF_AC_POWER_LIMIT: (0x16, "set_ac_power_limit_number"),
    CONF_TOTAL_POWER_LIMIT: (0x17, "set_total_power_limit_number"),
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
        **{
            cv.Optional(key): number.number_schema(
                MarstekNumber,
                unit_of_measurement=UNIT_WATT,
                device_class=DEVICE_CLASS_POWER,
                entity_category=ENTITY_CATEGORY_CONFIG,
            )
            for key in NUMBERS
        },
    }
)


def _final_validate(config: dict) -> dict:
    full_config = fv.full_config.get()
    hub_path = full_config.get_path_for_id(config[CONF_MARSTEK_BLE_ID])[:-1]
    hub_conf = full_config.get_config_for_path(hub_path)
    if hub_conf.get(CONF_CONNECTION_MODE) != CONNECTION_MODE_PERSISTENT:
        msg = "marstek_ble number entities require 'connection_mode: persistent'"
        raise cv.Invalid(msg)
    return config


FINAL_VALIDATE_SCHEMA = cv.Schema(_final_validate)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE numbers."""
    hub = await cg.get_variable(config[CONF_MARSTEK_BLE_ID])

    for key, (cmd, setter) in NUMBERS.items():
        if number_config := config.get(key):
            var = await number.new_number(
                number_config,
                cmd,
                min_value=100,
                max_value=2500,
                step=50,
            )
            await cg.register_parented(var, hub)
            cg.add(getattr(hub, setter)(var))
