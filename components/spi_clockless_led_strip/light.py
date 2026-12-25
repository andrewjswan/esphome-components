"""SPI Clockless Led Strip component for ESPHome."""

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import esp32, light
from esphome.components.light.channel_colors import ChannelColors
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
    light.BufferedAddressableLight,
)

StripChipset = spi_clockless_led_strip_ns.enum("StripChipset")
LED_MODELS = {
    "WS2812": StripChipset.CHIPSET_WS2812,
    "SK6812": StripChipset.CHIPSET_SK6812,
    "WS2811": StripChipset.CHIPSET_WS2811,
}

RGB_ORDERS = {
    "RGB": ChannelColors(0, 1, 2, 3),
    "RBG": ChannelColors(0, 2, 1, 3),
    "GRB": ChannelColors(1, 0, 2, 3),
    "GBR": ChannelColors(2, 0, 1, 3),
    "BRG": ChannelColors(1, 2, 0, 3),
    "BGR": ChannelColors(2, 1, 0, 3),
}

SPIHost = spi_clockless_led_strip_ns.enum("SPIHost")
SPI_HOSTS = {
    "SPI2": SPIHost.SPI_HOST_2,
    "HSPI": SPIHost.SPI_HOST_2,
    "SPI3": SPIHost.SPI_HOST_3,
    "VSPI": SPIHost.SPI_HOST_3,
}

CONFIG_SCHEMA = light.ADDRESSABLE_LIGHT_SCHEMA.extend(
    {
        cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(SPIClocklessLedStripLightOutput),
        cv.Required(CONF_PIN): pins.internal_gpio_output_pin_number,
        cv.Required(CONF_NUM_LEDS): cv.positive_not_null_int,
        cv.Optional(CONF_RGB_ORDER, default="GRB"): cv.enum(RGB_ORDERS, upper=True),
        cv.Optional(CONF_CHIPSET, default="WS2812"): cv.enum(LED_MODELS, upper=True),
        cv.Optional(CONF_IS_RGBW, default=False): cv.boolean,
        cv.Optional(CONF_SPI_HOST, default="SPI3"): cv.enum(SPI_HOSTS, upper=True),
        cv.Optional(CONF_MAX_REFRESH_RATE): cv.positive_time_period_microseconds,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    """Generate code for the SPI Clockless LED Strip component."""
    num_leds = config[CONF_NUM_LEDS]
    is_rgbw = config[CONF_IS_RGBW]
    channels = 4 if is_rgbw else 3

    var = cg.new_Pvariable(
        config[CONF_OUTPUT_ID],
        num_leds,
        config[CONF_RGB_ORDER],
    )
    await cg.register_component(var, config)
    await light.register_light(var, config)

    led_data = light.static_led_buffer(config[CONF_OUTPUT_ID], num_leds, channels)
    cg.add(var.set_buffer(led_data))

    cg.add(var.set_pin(config[CONF_PIN]))
    cg.add(var.set_led_model(config[CONF_CHIPSET]))
    cg.add(var.set_is_rgbw(is_rgbw))
    cg.add(var.set_spi_host(config[CONF_SPI_HOST]))

    if CONF_MAX_REFRESH_RATE in config:
        cg.add(var.set_max_refresh_rate(config[CONF_MAX_REFRESH_RATE]))

    esp32.add_idf_component(name="espressif/led_strip", ref="^3.0.0")
