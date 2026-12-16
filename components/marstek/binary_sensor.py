"""Binary sensor platform for Marstek component."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import DEVICE_CLASS_POWER

from . import CONF_MARSTEK_ID, Marstek

CONF_GRID_CONNECTED = "grid_connected"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_ID): cv.use_id(Marstek),
        cv.Optional(CONF_GRID_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_POWER,
        ),
    },
)


async def to_code(config: dict) -> None:
    """Register binary sensors for Marstek."""
    parent = await cg.get_variable(config[CONF_MARSTEK_ID])

    if grid_cfg := config.get(CONF_GRID_CONNECTED):
        sens = await binary_sensor.new_binary_sensor(grid_cfg)
        cg.add(parent.set_grid_connected_binary_sensor(sens))
