"""Sensor platform for Marstek BLE."""

from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    CONF_BATTERY_VOLTAGE,
    DEVICE_CLASS_BATTERY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DURATION,
    DEVICE_CLASS_ENERGY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_TEMPERATURE,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_CELSIUS,
    UNIT_HOUR,
    UNIT_KILOWATT_HOURS,
    UNIT_PERCENT,
    UNIT_VOLT,
    UNIT_WATT,
    UNIT_WATT_HOURS,
)

from . import CONF_MARSTEK_BLE_ID, MarstekBLE

DEPENDENCIES = ["marstek_ble"]
MULTI_CONF = True

CONF_BATTERY_SOC = "battery_soc"
CONF_BATTERY_SOH = "battery_soh"
CONF_DESIGN_CAPACITY = "design_capacity"
CONF_BATTERY_CURRENT = "battery_current"
CONF_BATTERY_POWER = "battery_power"
CONF_BATTERY_TEMPERATURE = "battery_temperature"
CONF_MOSFET_TEMPERATURE = "mosfet_temperature"
CONF_VOLTAGE_LIMIT = "voltage_limit"
CONF_CHARGE_CURRENT_LIMIT = "charge_current_limit"
CONF_DISCHARGE_CURRENT_LIMIT = "discharge_current_limit"
CONF_RUNTIME_HOURS = "runtime_hours"
CONF_ERROR_CODE = "error_code"
CONF_WARNING_CODE = "warning_code"
CONF_OUTPUT_1_POWER = "output_1_power"
CONF_GRID_POWER = "grid_power"
CONF_SOLAR_POWER = "solar_power"
CONF_TEMPERATURE_LOW = "temperature_low"
CONF_TEMPERATURE_HIGH = "temperature_high"
CONF_POWER_RATING = "power_rating"
CONF_DAILY_ENERGY_CHARGED = "daily_energy_charged"
CONF_DAILY_ENERGY_DISCHARGED = "daily_energy_discharged"
CONF_MONTHLY_ENERGY_CHARGED = "monthly_energy_charged"
CONF_MONTHLY_ENERGY_DISCHARGED = "monthly_energy_discharged"
CONF_TOTAL_ENERGY_CHARGED = "total_energy_charged"
CONF_TOTAL_ENERGY_DISCHARGED = "total_energy_discharged"
CONF_ADAPTIVE_POWER_OUT = "adaptive_power_out"

TEMP_SENSORS = [f"temp_sensor_{i}" for i in range(1, 5)]
CELL_VOLTAGE_SENSORS = [f"cell_{i}_voltage" for i in range(1, 17)]

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
        cv.Optional(CONF_BATTERY_SOC): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_BATTERY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BATTERY_SOH): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            accuracy_decimals=0,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),

        cv.Optional(CONF_DESIGN_CAPACITY): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT_HOURS,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_ENERGY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_BATTERY_VOLTAGE): sensor.sensor_schema(
            unit_of_measurement=UNIT_VOLT,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_VOLTAGE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),

        cv.Optional(CONF_BATTERY_CURRENT): sensor.sensor_schema(
            unit_of_measurement=UNIT_AMPERE,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_CURRENT,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BATTERY_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BATTERY_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_MOSFET_TEMPERATURE): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_VOLTAGE_LIMIT): sensor.sensor_schema(
            unit_of_measurement=UNIT_VOLT,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_VOLTAGE,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_CHARGE_CURRENT_LIMIT): sensor.sensor_schema(
            unit_of_measurement=UNIT_AMPERE,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_CURRENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_DISCHARGE_CURRENT_LIMIT): sensor.sensor_schema(
            unit_of_measurement=UNIT_AMPERE,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_CURRENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_RUNTIME_HOURS): sensor.sensor_schema(
            unit_of_measurement=UNIT_HOUR,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_DURATION,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_ERROR_CODE): sensor.sensor_schema(
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_WARNING_CODE): sensor.sensor_schema(
            accuracy_decimals=0,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_OUTPUT_1_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_GRID_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_SOLAR_POWER): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMPERATURE_LOW): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_TEMPERATURE_HIGH): sensor.sensor_schema(
            unit_of_measurement=UNIT_CELSIUS,
            accuracy_decimals=1,
            device_class=DEVICE_CLASS_TEMPERATURE,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_POWER_RATING): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_DAILY_ENERGY_CHARGED): sensor.sensor_schema(
            unit_of_measurement=UNIT_KILOWATT_HOURS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_DAILY_ENERGY_DISCHARGED): sensor.sensor_schema(
            unit_of_measurement=UNIT_KILOWATT_HOURS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_MONTHLY_ENERGY_CHARGED): sensor.sensor_schema(
            unit_of_measurement=UNIT_KILOWATT_HOURS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_MONTHLY_ENERGY_DISCHARGED): sensor.sensor_schema(
            unit_of_measurement=UNIT_KILOWATT_HOURS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_TOTAL_ENERGY_CHARGED): sensor.sensor_schema(
            unit_of_measurement=UNIT_KILOWATT_HOURS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_TOTAL_ENERGY_DISCHARGED): sensor.sensor_schema(
            unit_of_measurement=UNIT_KILOWATT_HOURS,
            accuracy_decimals=2,
            device_class=DEVICE_CLASS_ENERGY,
            state_class=STATE_CLASS_TOTAL_INCREASING,
        ),
        cv.Optional(CONF_ADAPTIVE_POWER_OUT): sensor.sensor_schema(
            unit_of_measurement=UNIT_WATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_POWER,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        **{
            cv.Optional(key): sensor.sensor_schema(
                unit_of_measurement=UNIT_CELSIUS,
                accuracy_decimals=0,
                device_class=DEVICE_CLASS_TEMPERATURE,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            )
            for key in TEMP_SENSORS
        },
        **{
            cv.Optional(key): sensor.sensor_schema(
                unit_of_measurement=UNIT_VOLT,
                accuracy_decimals=3,
                device_class=DEVICE_CLASS_VOLTAGE,
                state_class=STATE_CLASS_MEASUREMENT,
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            )
            for key in CELL_VOLTAGE_SENSORS
        },
    },
)
SENSORS = {
    CONF_BATTERY_SOC: "set_battery_soc_sensor",
    CONF_BATTERY_SOH: "set_battery_soh_sensor",
    CONF_DESIGN_CAPACITY: "set_design_capacity_sensor",
    CONF_BATTERY_VOLTAGE: "set_battery_voltage_sensor",
    CONF_BATTERY_CURRENT: "set_battery_current_sensor",
    CONF_BATTERY_POWER: "set_battery_power_sensor",
    CONF_BATTERY_TEMPERATURE: "set_battery_temperature_sensor",
    CONF_MOSFET_TEMPERATURE: "set_mosfet_temperature_sensor",
    CONF_VOLTAGE_LIMIT: "set_voltage_limit_sensor",
    CONF_CHARGE_CURRENT_LIMIT: "set_charge_current_limit_sensor",
    CONF_DISCHARGE_CURRENT_LIMIT: "set_discharge_current_limit_sensor",
    CONF_RUNTIME_HOURS: "set_runtime_hours_sensor",
    CONF_ERROR_CODE: "set_error_code_sensor",
    CONF_WARNING_CODE: "set_warning_code_sensor",
    CONF_OUTPUT_1_POWER: "set_output_1_power_sensor",
    CONF_GRID_POWER: "set_grid_power_sensor",
    CONF_SOLAR_POWER: "set_solar_power_sensor",
    CONF_TEMPERATURE_LOW: "set_temperature_low_sensor",
    CONF_TEMPERATURE_HIGH: "set_temperature_high_sensor",
    CONF_POWER_RATING: "set_power_rating_sensor",
    CONF_DAILY_ENERGY_CHARGED: "set_daily_energy_charged_sensor",
    CONF_DAILY_ENERGY_DISCHARGED: "set_daily_energy_discharged_sensor",
    CONF_MONTHLY_ENERGY_CHARGED: "set_monthly_energy_charged_sensor",
    CONF_MONTHLY_ENERGY_DISCHARGED: "set_monthly_energy_discharged_sensor",
    CONF_TOTAL_ENERGY_CHARGED: "set_total_energy_charged_sensor",
    CONF_TOTAL_ENERGY_DISCHARGED: "set_total_energy_discharged_sensor",
    CONF_ADAPTIVE_POWER_OUT: "set_adaptive_power_out_sensor",
}


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE sensors."""
    hub = await cg.get_variable(config[CONF_MARSTEK_BLE_ID])

    for key, setter in SENSORS.items():
        if sensor_config := config.get(key):
            sens = await sensor.new_sensor(sensor_config)
            cg.add(getattr(hub, setter)(sens))

    for idx, key in enumerate(TEMP_SENSORS):
        if sensor_config := config.get(key):
            sens = await sensor.new_sensor(sensor_config)
            cg.add(hub.set_temp_sensor(idx, sens))

    for idx, key in enumerate(CELL_VOLTAGE_SENSORS):
        if sensor_config := config.get(key):
            sens = await sensor.new_sensor(sensor_config)
            cg.add(hub.set_cell_voltage_sensor(idx, sens))
