"""Marstek local UDP monitor component for ESPHome."""

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import socket
from esphome.const import CONF_ID, CONF_IP_ADDRESS, CONF_PORT

CODEOWNERS = ["@andrewjswan"]

logging.info("Load Marstek component https://github.com/andrewjswan/esphome-components")
logging.info("If you like the Marstek component, you can support it with a star ⭐ on GitHub.")

AUTO_LOAD = ["json", "socket"]
DEPENDENCIES = ["network"]
MULTI_CONF = True

CONF_MARSTEK_ID = "marstek_id"
CONF_QUERY_ID = "query_id"

marstek_ns = cg.esphome_ns.namespace("marstek")
Marstek = marstek_ns.class_("Marstek", cg.PollingComponent)


def _consume_sockets(config: dict) -> dict:
    """Register 1 UDP socket per Marstek instance."""
    name = f"marstek_{config[CONF_ID]}"
    socket.consume_sockets(1, name, socket.SocketType.UDP)(config)
    return config


def _final_validate(config: dict) -> dict:
    """Ensure each Marstek instance uses a unique listening port."""
    fconf = fv.full_config.get()
    devices = fconf.get("marstek", [])
    seen_ports = set()
    for device in devices:
        port = device[CONF_PORT]
        if port in seen_ports:
            msg = f"Duplicate Marstek UDP port {port}; each instance requires a unique port"
            raise cv.Invalid(msg)
        seen_ports.add(port)
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Marstek),
            cv.Required(CONF_IP_ADDRESS): cv.ipv4address,
            cv.Optional(CONF_PORT, default=30000): cv.port,
            cv.Optional(CONF_QUERY_ID, default=555): cv.positive_int,
        },
    ).extend(cv.polling_component_schema("60s")),
    _consume_sockets,
)

FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: dict) -> None:
    """Generate C++ code for Marstek component."""
    var = cg.new_Pvariable(config[CONF_ID])

    await cg.register_component(var, config)
    cg.add(var.set_ip_address(str(config[CONF_IP_ADDRESS])))
    cg.add(var.set_port(config[CONF_PORT]))
    cg.add(var.set_query_id(config[CONF_QUERY_ID]))
