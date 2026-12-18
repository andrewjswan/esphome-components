"""Text sensor platform for Marstek BLE."""

from __future__ import annotations

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_MARSTEK_BLE_ID, MarstekBLE

DEPENDENCIES = ["marstek_ble"]
MULTI_CONF = True

CONF_BATTERY_STATE = "battery_state"
CONF_WORK_MODE = "work_mode"
CONF_DEVICE_TYPE = "device_type"
CONF_DEVICE_ID = "device_id"
CONF_SERIAL_NUMBER = "serial_number"
CONF_MAC_ADDRESS = "mac_address"
CONF_FIRMWARE_VERSION = "firmware_version"
CONF_HARDWARE_VERSION = "hardware_version"
CONF_WIFI_SSID = "wifi_ssid"
CONF_METER_IP = "meter_ip"
CONF_NETWORK_INFO = "network_info"
CONF_LOCAL_API_STATUS = "local_api_status"

TEXT_SENSORS = {
    CONF_BATTERY_STATE: "set_battery_state_text_sensor",
    CONF_WORK_MODE: "set_work_mode_text_sensor",
    CONF_DEVICE_TYPE: "set_device_type_text_sensor",
    CONF_DEVICE_ID: "set_device_id_text_sensor",
    CONF_SERIAL_NUMBER: "set_serial_number_text_sensor",
    CONF_MAC_ADDRESS: "set_mac_address_text_sensor",
    CONF_FIRMWARE_VERSION: "set_firmware_version_text_sensor",
    CONF_HARDWARE_VERSION: "set_hardware_version_text_sensor",
    CONF_WIFI_SSID: "set_wifi_ssid_text_sensor",
    CONF_METER_IP: "set_meter_ip_text_sensor",
    CONF_NETWORK_INFO: "set_network_info_text_sensor",
    CONF_LOCAL_API_STATUS: "set_local_api_status_text_sensor",
}

DIAGNOSTIC_KEYS = {
    CONF_DEVICE_TYPE,
    CONF_DEVICE_ID,
    CONF_SERIAL_NUMBER,
    CONF_MAC_ADDRESS,
    CONF_FIRMWARE_VERSION,
    CONF_HARDWARE_VERSION,
    CONF_WIFI_SSID,
    CONF_METER_IP,
    CONF_NETWORK_INFO,
    CONF_LOCAL_API_STATUS,
}

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MARSTEK_BLE_ID): cv.use_id(MarstekBLE),
        **{
            cv.Optional(key): text_sensor.text_sensor_schema(
                entity_category=(
                    ENTITY_CATEGORY_DIAGNOSTIC
                    if key in DIAGNOSTIC_KEYS
                    else cv.UNDEFINED
                ),
            )
            for key in TEXT_SENSORS
        },
    },
)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek BLE text sensors."""
    hub = await cg.get_variable(config[CONF_MARSTEK_BLE_ID])

    for key, setter in TEXT_SENSORS.items():
        if sensor_config := config.get(key):
            sens = await text_sensor.new_text_sensor(sensor_config)
            cg.add(getattr(hub, setter)(sens))
