"""Marstek local UDP monitor component for ESPHome."""

import logging

import esphome.codegen as cg
from esphome.components import socket
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_IP_ADDRESS, CONF_PORT

CODEOWNERS = ["@andrewjswan"]

logging.info("Load Marstek component https://github.com/andrewjswan/esphome-components")
logging.info("If you like the Marstek component, you can support it with a star ⭐ on GitHub.")

AUTO_LOAD = ["json", "socket"]
DEPENDENCIES = ["network"]

marstek_ns = cg.esphome_ns.namespace("marstek")
Marstek = marstek_ns.class_("Marstek", cg.PollingComponent)

CONF_MARSTEK_ID = "marstek_id"


def _consume_sockets(config: dict) -> dict:
    """Register 1 UDP socket for Marstek polling."""
    name = f"marstek_{config[CONF_ID]}"
    socket.consume_sockets(1, name, socket.SocketType.UDP)(config)
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Marstek),
            cv.Required(CONF_IP_ADDRESS): cv.ipv4address,
            cv.Optional(CONF_PORT, default=30000): cv.port,
        },
    ).extend(cv.polling_component_schema("60s")),
    _consume_sockets,
)


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek component."""
    var = cg.new_Pvariable(config[CONF_ID])

    await cg.register_component(var, config)
    cg.add(var.set_ip_address(str(config[CONF_IP_ADDRESS])))
    cg.add(var.set_port(config[CONF_PORT]))
