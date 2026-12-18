"""Button platform for Marstek BLE."""

from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import button
from esphome.const import DEVICE_CLASS_RESTART, ENTITY_CATEGORY_CONFIG

from . import (
    CONF_CONNECTION_MODE,
    CONF_MARSTEK_BLE_ID,
    CONNECTION_MODE_PERSISTENT,
    MarstekBLE,
    marstek_ble_ns,
)

DEPENDENCIES = ["marstek_ble"]
MULTI_CONF = True

MarstekButton = marstek_ble_ns.class_(
    "MarstekButton",
    button.Button,
    cg.Parented.template(MarstekBLE),
)

CONF_REBOOT = "reboot"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
        cv.Optional(CONF_REBOOT): button.button_schema(
            MarstekButton,
            device_class=DEVICE_CLASS_RESTART,
            entity_category=ENTITY_CATEGORY_CONFIG,
        ),
    },
)


FINAL_VALIDATE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_MARSTEK_BLE_ID): fv.id(
            cv.Schema(
                {
                    cv.Required(CONF_CONNECTION_MODE): cv.one_of(
                        CONNECTION_MODE_PERSISTENT,
                        lower=True,
                    ),
                },
                extra=cv.ALLOW_EXTRA,
            ),
        ),
    },
    extra=cv.ALLOW_EXTRA,
)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE buttons."""
    hub = await cg.get_variable(config[CONF_MARSTEK_BLE_ID])

    if button_config := config.get(CONF_REBOOT):
        var = await button.new_button(button_config, 0x25)
        await cg.register_parented(var, hub)
        cg.add(hub.set_reboot_button(var))
