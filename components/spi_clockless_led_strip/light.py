"""SPI Clockless Led Strip component for ESPHome."""

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import esp32, light
from esphome.components.const import CONF_CHANNEL_COLORS, CONF_IS_WRGB
from esphome.const import (
    CONF_CHIPSET,
    CONF_IS_RGBW,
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

CONF_SPI_HOST = "spi_host"

ns = cg.esphome_ns.namespace("spi_clockless_led_strip")
OutputClass = ns.class_("SPIClocklessLedStripLightOutput", light.AddressableLight)

Chipset = ns.enum("StripChipset")
CHIPSETS = {
    "WS2812": Chipset.CHIPSET_WS2812,
    "SK6812": Chipset.CHIPSET_SK6812,
    "WS2811": Chipset.CHIPSET_WS2811,
}

Host = ns.enum("SPIHost")
HOSTS = {
    "SPI2": Host.SPI_HOST_2,
    "HSPI": Host.SPI_HOST_2,
    "SPI3": Host.SPI_HOST_3,
    "VSPI": Host.SPI_HOST_3,
}

CONFIG_SCHEMA = light.ADDRESSABLE_LIGHT_SCHEMA.extend(
    {
        cv.GenerateID(CONF_OUTPUT_ID): cv.declare_id(OutputClass),
        cv.Required(CONF_PIN): pins.internal_gpio_output_pin_number,
        cv.Required(CONF_NUM_LEDS): cv.positive_not_null_int,
        cv.Optional(CONF_RGB_ORDER, default="GRB"): cv.one_of(*light.RGB_ORDERS, upper=True),
        cv.Optional(CONF_CHIPSET, default="WS2812"): cv.enum(CHIPSETS, upper=True),
        cv.Optional(CONF_IS_RGBW, default=False): cv.boolean,
        cv.Optional(CONF_SPI_HOST, default="SPI3"): cv.enum(HOSTS, upper=True),
        cv.Optional(CONF_MAX_REFRESH_RATE): cv.positive_time_period_microseconds,
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config: ConfigType) -> None:
    """Generate code for the SPI Clockless LED Strip component."""
    var = cg.new_Pvariable(config[CONF_OUTPUT_ID])
    await light.register_light(var, config)
    await cg.register_component(var, config)

    num_leds = config[CONF_NUM_LEDS]
    is_rgbw = config[CONF_IS_RGBW]
    bytes_per_led = 4 if is_rgbw else 3

    cg.add(var.set_num_leds(num_leds))
    cg.add(var.set_pin(config[CONF_PIN]))
    cg.add(var.set_led_model(config[CONF_CHIPSET]))
    cg.add(var.set_spi_host(config[CONF_SPI_HOST]))

    order = config[CONF_RGB_ORDER]
    r_idx = order.index("R")
    g_idx = order.index("G")
    b_idx = order.index("B")
    w_idx = 3 if is_rgbw else 255
    cg.add(
        var.set_channel_colors(
            cg.RawExpression(
                f"esphome::light::ChannelColors({r_idx}, {g_idx}, {b_idx}, {w_idx})"
            )
        )
    )

    led_data = light.static_led_buffer(config[CONF_OUTPUT_ID], num_leds, bytes_per_led)
    cg.add(var.set_buffer(led_data))
    cg.add_optional(var.set_max_refresh_rate, config.get(CONF_MAX_REFRESH_RATE))

    esp32.add_idf_component(name="espressif/led_strip", ref="^3.0.0")
