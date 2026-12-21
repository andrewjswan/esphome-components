"""Marstek BLE component for ESPHome."""

from __future__ import annotations

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import ble_client
from esphome.const import CONF_ID, CONF_UPDATE_INTERVAL

CODEOWNERS = ["@andrewjswan"]

logging.info("Load Marstek BLE component https://github.com/andrewjswan/esphome-components")
logging.info("If you like the Marstek BLE component, you can support it with a star ⭐ on GitHub.")

DEPENDENCIES = ["ble_client"]

MULTI_CONF = True

CONF_MARSTEK_BLE_ID = "marstek_ble_id"
CONF_CONNECTION_MODE = "connection_mode"
CONF_COMMAND_TIMEOUT = "command_timeout"

CONNECTION_MODE_ON_DEMAND = "on_demand"
CONNECTION_MODE_PERSISTENT = "persistent"

DOMAIN = "marstek_ble"

marstek_ble_ns = cg.esphome_ns.namespace("marstek_ble")
MarstekBLE = marstek_ble_ns.class_("MarstekBLE", cg.PollingComponent, ble_client.BLEClientNode)

ConnectionMode = marstek_ble_ns.enum("ConnectionMode", is_class=True)
CONNECTION_MODES = {
    CONNECTION_MODE_ON_DEMAND: ConnectionMode.ON_DEMAND,
    CONNECTION_MODE_PERSISTENT: ConnectionMode.PERSISTENT,
}

MARSTEK_BLE_DEVICE_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
    },
)


def validate_connection_mode_intervals(config: dict) -> dict:
    """Validate update_interval constraints based on connection_mode."""
    mode = config[CONF_CONNECTION_MODE]
    update_interval = config.get(CONF_UPDATE_INTERVAL)

    if mode == CONNECTION_MODE_ON_DEMAND:
        if update_interval is None:
            config[CONF_UPDATE_INTERVAL] = cv.TimePeriod(minutes=5)
        elif update_interval < cv.TimePeriod(seconds=60):
            msg = "update_interval must be at least 60s when connection_mode is 'on_demand'"
            raise cv.Invalid(msg)
    elif mode == CONNECTION_MODE_PERSISTENT:
        if update_interval is None:
            config[CONF_UPDATE_INTERVAL] = cv.TimePeriod(seconds=5)
        elif update_interval < cv.TimePeriod(seconds=1):
            msg = "update_interval must be at least 1s when connection_mode is 'persistent'"
            raise cv.Invalid(msg)

    return config


def final_validate_device_schema(
    name: str,
    *,
    marstek_ble_id: str = CONF_MARSTEK_BLE_ID,
    require_persistent: bool = False,
) -> cv.Schema:
    """Validate hub configuration constraints for Marstek BLE child platforms."""

    def validate_connection_mode(value: str) -> str:
        if value != CONNECTION_MODE_PERSISTENT:
            msg = f"Component {name} requires 'connection_mode: persistent' for the hub referenced by {marstek_ble_id}"
            raise cv.Invalid(msg)
        return value

    def validate_hub(hub_config: dict) -> dict:
        hub_schema = {}
        if require_persistent:
            hub_schema[cv.Required(CONF_CONNECTION_MODE)] = validate_connection_mode
        return cv.Schema(hub_schema, extra=cv.ALLOW_EXTRA)(hub_config)

    return cv.Schema(
        {cv.Required(marstek_ble_id): fv.id_declaration_match_schema(validate_hub)},
        extra=cv.ALLOW_EXTRA,
    )


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MarstekBLE),
            cv.Optional(CONF_CONNECTION_MODE, default=CONNECTION_MODE_ON_DEMAND): cv.enum(
                CONNECTION_MODES,
                lower=True,
            ),
            cv.Optional(CONF_COMMAND_TIMEOUT, default="2s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_UPDATE_INTERVAL): cv.update_interval,
        },
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA),
    validate_connection_mode_intervals,
)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE hub."""
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)

    mode = config[CONF_CONNECTION_MODE]
    if mode == CONNECTION_MODE_ON_DEMAND:
        cg.add_define("USE_MARSTEK_BLE_ON_DEMAND")
    elif mode == CONNECTION_MODE_PERSISTENT:
        cg.add_define("USE_MARSTEK_BLE_PERSISTENT")

    cg.add(var.set_connection_mode(CONNECTION_MODES[mode]))
    cg.add(var.set_command_timeout(config[CONF_COMMAND_TIMEOUT]))
