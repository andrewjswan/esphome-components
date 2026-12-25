"""SPI Clockless Led Strip component for ESPHome."""

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import esp32, light
from esphome.const import (
    CONF_CHIPSET,
    CONF_MAX_REFRESH_RATE,
    CONF_NUM_LEDS,
    CONF_OUTPUT_ID,
    CONF_PIN,
    CONF_RGB_ORDER,
)
from esphome.types import ConfigType

CODEOWNERS = ["@andrewjswan"]

logging.info("Load SPI Clockless Led Strip component https://github.com/andrewjswan/esphome-components")
logging.info("If you like the SPI Clockless Led Strip component, you can support it with a star ⭐ on GitHub.")

DEPENDENCIES = ["esp32"]

CONF_IS_RGBW = "is_rgbw"
CONF_SPI_HOST = "spi_host"

spi_clockless_led_strip_ns = cg.esphome_ns.namespace("spi_clockless_led_strip")
SPIClocklessLedStripLightOutput = spi_clockless_led_strip_ns.class_(
    "SPIClocklessLedStripLightOutput",
    light.AddressableLight,
)

LEDModel = spi_clockless_led_strip_ns.enum("LEDModel")
LED_MODELS = {
    "WS2812": LEDModel.LED_MODEL_WS2812,
    "SK6812": LEDModel.LED_MODEL_SK6812,
    "WS2811": LEDModel.LED_MODEL_WS2811,
}

RGBOrder = spi_clockless_led_strip_ns.enum("RGBOrder")
RGB_ORDERS = {
    "RGB": RGBOrder.ORDER_RGB,
    "RBG": RGBOrder.ORDER_RBG,
    "GRB": RGBOrder.ORDER_GRB,
    "GBR": RGBOrder.ORDER_GBR,
    "BRG": RGBOrder.ORDER_BRG,
    "BGR": RGBOrder.ORDER_BGR,
}

SPIHost = spi_clockless_led_strip_ns.enum("SPIHost")
SPI_HOSTS = {
    "SPI2": SPIHost.SPI_HOST_2,
    "HSPI": SPIHost.SPI_HOST_2,
    "SPI3": SPIHost.SPI_HOST_3,
    "VSPI": SPIHost.SPI_HOST_3,
}

CONFIG_SCHEMA = cv.All(
    light.ADDRESSABLE_LIGHT_SCHEMA.extend(
        {
            cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(SPIClocklessLedStripLightOutput),
            cv.Required(CONF_PIN): pins.internal_gpio_output_pin_number,
            cv.Required(CONF_NUM_LEDS): cv.positive_not_null_int,
            cv.Optional(CONF_RGB_ORDER, default="GRB"): cv.enum(RGB_ORDERS, upper=True),
            cv.Optional(CONF_CHIPSET, default="WS2812"): cv.enum(LED_MODELS, upper=True),
            cv.Optional(CONF_IS_RGBW, default=False): cv.boolean,
            cv.Optional(CONF_SPI_HOST, default="SPI3"): cv.enum(SPI_HOSTS, upper=True),
            cv.Optional(CONF_MAX_REFRESH_RATE): cv.positive_time_period_microseconds,
        },
    ).extend(cv.COMPONENT_SCHEMA),
    cv.only_with_esp_idf,
)


async def to_code(config: ConfigType) -> None:
    """Generate code for the SPI Clockless LED Strip component."""
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])

    await cg.register_component(var, config)
    await light.register_light(var, config)

    cg.add(var.set_pin(config[CONF_PIN]))
    cg.add(var.set_num_leds(config[CONF_NUM_LEDS]))
    cg.add(var.set_rgb_order(config[CONF_RGB_ORDER]))
    cg.add(var.set_led_model(config[CONF_CHIPSET]))
    cg.add(var.set_is_rgbw(config[CONF_IS_RGBW]))
    cg.add(var.set_spi_host(config[CONF_SPI_HOST]))

    if CONF_MAX_REFRESH_RATE in config:
        cg.add(var.set_max_refresh_rate(config[CONF_MAX_REFRESH_RATE]))

    esp32.add_idf_component(name="espressif/led_strip", ref="^3.0.0")
