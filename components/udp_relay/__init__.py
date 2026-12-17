"""UDP Relay component for ESPHome."""

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import socket
from esphome.const import CONF_ID, CONF_PORT

CODEOWNERS = ["@andrewjswan"]

logging.info("Load UDP Relay component https://github.com/andrewjswan/esphome-components")
logging.info("If you like the UDP Relay component, you can support it with a star ⭐ on GitHub.")

AUTO_LOAD = ["socket"]
DEPENDENCIES = ["network"]
MULTI_CONF = True

CONF_DEVICE_IP = "device_ip"

udp_relay_ns = cg.esphome_ns.namespace("udp_relay")
UDPRelay = udp_relay_ns.class_("UDPRelay", cg.Component)


def _consume_sockets(config: dict) -> dict:
    """Register 1 UDP socket per relay instance."""
    name = f"udp_relay_{config[CONF_ID]}"
    socket.consume_sockets(1, name, socket.SocketType.UDP)(config)
    return config


def _final_validate(config: dict) -> dict:
    """Ensure each UDP relay instance uses a unique listening port."""
    fconf = fv.full_config.get()
    relays = fconf.get("udp_relay", [])
    seen_ports = set()
    for relay in relays:
        port = relay[CONF_PORT]
        if port in seen_ports:
            msg = f"Duplicate UDP relay port {port}; each relay instance requires a unique port"
            raise cv.Invalid(msg)
        seen_ports.add(port)
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(UDPRelay),
            cv.Optional(CONF_PORT, default=30000): cv.port,
            cv.Required(CONF_DEVICE_IP): cv.ipv4address,
        },
    ).extend(cv.COMPONENT_SCHEMA),
    _consume_sockets,
)

FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config: dict) -> None:
    """Generate C++ code for UDP Relay component."""
    var = cg.new_Pvariable(config[CONF_ID])

    await cg.register_component(var, config)
    cg.add(var.set_port(config[CONF_PORT]))
    cg.add(var.set_device_ip(str(config[CONF_DEVICE_IP])))
