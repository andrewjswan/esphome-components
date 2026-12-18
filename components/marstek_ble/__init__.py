from __future__ import annotations

import esphome.codegen as cg
from esphome.components import ble_client
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_UPDATE_INTERVAL,
)

CODEOWNERS = ["@andrewjswan"]

DEPENDENCIES = ["ble_client"]
AUTO_LOAD = ["sensor", "binary_sensor", "text_sensor", "switch", "number", "button"]
MULTI_CONF = True

CONF_MARSTEK_BLE_ID = "marstek_ble_id"
CONF_CONNECTION_MODE = "connection_mode"
CONF_COMMAND_TIMEOUT = "command_timeout"

MODE_ON_DEMAND = "on_demand"
MODE_PERSISTENT = "persistent"

marstek_ble_ns = cg.esphome_ns.namespace("marstek_ble")
MarstekBLE = marstek_ble_ns.class_(
    "MarstekBLE", ble_client.BLEClientNode, cg.PollingComponent
)
ConnectionMode = marstek_ble_ns.enum("ConnectionMode")

CONNECTION_MODES = {
    MODE_ON_DEMAND: ConnectionMode.CONNECTION_MODE_ON_DEMAND,
    MODE_PERSISTENT: ConnectionMode.CONNECTION_MODE_PERSISTENT,
}


def validate_marstek_config(config: dict) -> dict:
    mode = config[CONF_CONNECTION_MODE]
    interval = config.get(CONF_UPDATE_INTERVAL)

    if mode == MODE_ON_DEMAND:
        if interval is None:
            config[CONF_UPDATE_INTERVAL] = cv.TimePeriod(seconds=300)
        elif interval < cv.TimePeriod(seconds=60):
            raise cv.Invalid(
                "Minimum 'update_interval' for 'on_demand' mode is 60s"
            )
    elif mode == MODE_PERSISTENT:
        if interval is None:
            config[CONF_UPDATE_INTERVAL] = cv.TimePeriod(seconds=5)
        elif interval < cv.TimePeriod(seconds=1):
            raise cv.Invalid(
                "Minimum 'update_interval' for 'persistent' mode is 1s"
            )

    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(MarstekBLE),
            cv.Optional(
                CONF_CONNECTION_MODE, default=MODE_ON_DEMAND
            ): cv.enum(CONNECTION_MODES, lower=True),
            cv.Optional(CONF_UPDATE_INTERVAL): cv.update_interval,
            cv.Optional(
                CONF_COMMAND_TIMEOUT, default="2000ms"
            ): cv.positive_time_period_milliseconds,
        }
    )
    .extend(ble_client.BLE_CLIENT_SCHEMA)
    .extend(cv.COMPONENT_SCHEMA),
    validate_marstek_config,
)


def validate_persistent_control(config: dict) -> dict:
    hub_id = config[CONF_MARSTEK_BLE_ID]
    for item in cv.CORE.config.get("marstek_ble", []):
        if item[CONF_ID] == hub_id:
            if item[CONF_CONNECTION_MODE] != MODE_PERSISTENT:
                raise cv.Invalid(
                    "Control entities (switch, number, button) require 'connection_mode: persistent'"
                )
            break
    return config


MARSTEK_CHILD_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
    }
)


async def to_code(config: dict) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await ble_client.register_ble_node(var, config)

    cg.add(var.set_connection_mode(config[CONF_CONNECTION_MODE]))
    cg.add(var.set_command_timeout(config[CONF_COMMAND_TIMEOUT]))
