"""Sensor platform for Marstek component."""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_BATTERY_LEVEL,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_ENERGY_STORAGE,
    DEVICE_CLASS_POWER,
    STATE_CLASS_MEASUREMENT,
    UNIT_PERCENT,
    UNIT_WATT,
    UNIT_WATT_HOURS,
)

from . import CONF_MARSTEK_ID, Marstek

CONF_ONGRID_POWER = "ongrid_power"
CONF_OFFGRID_POWER = "offgrid_power"
CONF_BATTERY_POWER = "battery_power"
CONF_BATTERY_CAPACITY = "battery_capacity"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_ID): cv.use_id(Marstek),
        cv.Optional(CONF_BATTERY_LEVEL): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_BATTERY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_ONGRID_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_OFFGRID_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BATTERY_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BATTERY_CAPACITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT_HOURS,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_ENERGY_STORAGE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
    },
)


async def to_code(config: dict) -> None:
    """Register sensors for Marstek."""
    parent = await cg.get_variable(config[CONF_MARSTEK_ID])

    if bat_lvl_cfg := config.get(CONF_BATTERY_LEVEL):
        sens = await sensor.new_sensor(bat_lvl_cfg)
        cg.add(parent.set_battery_level_sensor(sens))

    if ongrid_cfg := config.get(CONF_ONGRID_POWER):
        sens = await sensor.new_sensor(ongrid_cfg)
        cg.add(parent.set_ongrid_power_sensor(sens))

    if offgrid_cfg := config.get(CONF_OFFGRID_POWER):
        sens = await sensor.new_sensor(offgrid_cfg)
        cg.add(parent.set_offgrid_power_sensor(sens))

    if bat_pwr_cfg := config.get(CONF_BATTERY_POWER):
        sens = await sensor.new_sensor(bat_pwr_cfg)
        cg.add(parent.set_battery_power_sensor(sens))

    if bat_cap_cfg := config.get(CONF_BATTERY_CAPACITY):
        sens = await sensor.new_sensor(bat_cap_cfg)
        cg.add(parent.set_battery_capacity_sensor(sens))
