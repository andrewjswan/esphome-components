"""Binary sensor platform for Marstek BLE."""

from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import (
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_POWER,
    ENTITY_CATEGORY_DIAGNOSTIC,
)

from . import CONF_MARSTEK_BLE_ID, MarstekBLE

DEPENDENCIES = ["marstek_ble"]
MULTI_CONF = True

CONF_WIFI_CONNECTED = "wifi_connected"
CONF_MQTT_CONNECTED = "mqtt_connected"
CONF_OUTPUT_1_ACTIVE = "output_1_active"
CONF_EXTERNAL_1_CONNECTED = "external_1_connected"
CONF_SMART_METER_CONNECTED = "smart_meter_connected"
CONF_ADAPTIVE_MODE = "adaptive_mode"

BINARY_SENSORS = {
    CONF_WIFI_CONNECTED: "set_wifi_connected_binary_sensor",
    CONF_MQTT_CONNECTED: "set_mqtt_connected_binary_sensor",
    CONF_OUTPUT_1_ACTIVE: "set_output_1_active_binary_sensor",
    CONF_EXTERNAL_1_CONNECTED: "set_external_1_connected_binary_sensor",
    CONF_SMART_METER_CONNECTED: "set_smart_meter_connected_binary_sensor",
    CONF_ADAPTIVE_MODE: "set_adaptive_mode_binary_sensor",
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
        cv.Optional(CONF_WIFI_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_MQTT_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_OUTPUT_1_ACTIVE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_POWER,
        ),
        cv.Optional(CONF_EXTERNAL_1_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_SMART_METER_CONNECTED): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_ADAPTIVE_MODE): binary_sensor.binary_sensor_schema(
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    },
)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE binary sensors."""
    hub = await cg.get_variable(config[CONF_MARSTEK_BLE_ID])

    for key, setter in BINARY_SENSORS.items():
        if sensor_config := config.get(key):
            sens = await binary_sensor.new_binary_sensor(sensor_config)
            cg.add(getattr(hub, setter)(sens))
