"""Switch platform for Marstek BLE."""

from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import switch
from esphome.const import ENTITY_CATEGORY_CONFIG

from . import (
    CONF_CONNECTION_MODE,
    CONF_MARSTEK_BLE_ID,
    CONNECTION_MODE_PERSISTENT,
    MarstekBLE,
    marstek_ble_ns,
)

DEPENDENCIES = ["marstek_ble"]
MULTI_CONF = True

MarstekSwitch = marstek_ble_ns.class_(
    "MarstekSwitch",
    switch.Switch,
    cg.Parented.template(MarstekBLE),
)

CONF_OUTPUT_1 = "output_1"
CONF_EPS_MODE = "eps_mode"
CONF_BUZZER = "buzzer"

SWITCHES = {
    CONF_OUTPUT_1: (0x0E, "set_output_1_switch"),
    CONF_EPS_MODE: (0x05, "set_eps_mode_switch"),
    CONF_BUZZER: (0x09, "set_buzzer_switch"),
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
        **{
            cv.Optional(key): switch.switch_schema(
                MarstekSwitch,
                entity_category=ENTITY_CATEGORY_CONFIG,
            )
            for key in SWITCHES
        },
    },
)


def _final_validate(config: dict) -> dict:
    full_config = fv.full_config.get()
    hub_path = full_config.get_path_for_id(config[CONF_MARSTEK_BLE_ID])[:-1]
    hub_conf = full_config.get_config_for_path(hub_path)
    if hub_conf.get(CONF_CONNECTION_MODE) != CONNECTION_MODE_PERSISTENT:
        msg = "marstek_ble button entities require 'connection_mode: persistent'"
        raise cv.Invalid(msg)
    return config


FINAL_VALIDATE_SCHEMA = cv.Schema(_final_validate)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE switches."""
    hub = await cg.get_variable(config[CONF_MARSTEK_BLE_ID])

    for key, (cmd, setter) in SWITCHES.items():
        if switch_config := config.get(key):
            var = await switch.new_switch(switch_config, cmd)
            await cg.register_parented(var, hub)
            cg.add(getattr(hub, setter)(var))
