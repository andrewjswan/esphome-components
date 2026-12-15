"""Shadow component for ESPHome."""

import logging

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation
from esphome.components import ota
from esphome.const import (
    CONF_ID,
    CONF_INTERVAL,
    CONF_LAMBDA,
    CONF_PRIORITY,
    CONF_STARTUP_DELAY,
    CONF_THEN,
)
from esphome.core import CORE
from esphome.types import ConfigType

_LOGGER = logging.getLogger(__name__)

CODEOWNERS = ["@andrewjswan"]
MULTI_CONF = True

CONF_RETURN_TYPE = "return_type"
CONF_STACK_SIZE = "stack_size"

logging.info("Load Shadow component https://github.com/andrewjswan/esphome-components")
logging.info("If you like the Shadow component, you can support it with a star ⭐ on GitHub.")

shadow_ns = cg.esphome_ns.namespace("shadow")
SHADOW_ = shadow_ns.class_("Shadow", cg.Component)

TYPE_TRANSLATIONS = {
    "void": cg.void,
    "string": cg.std_string,
    "std::string": cg.std_string,
    "bool": cg.bool_,
    "boolean": cg.bool_,
    "int": cg.int_,
    "float": cg.float_,
}


def validate_return_type(value: str) -> str:
    """Validate the return_type option."""
    return cv.string_strict(value)


def validate_shadow_config(config: ConfigType) -> ConfigType:
    """Validate platform and return_type requirements."""
    if not CORE.is_esp32:
        msg = "The shadow component is only supported on ESP32."
        raise cv.Invalid(msg)
    ret_type = config.get(CONF_RETURN_TYPE, "void")
    if ret_type != "void" and CONF_THEN not in config:
        msg = f"'{CONF_RETURN_TYPE}' cannot be set when '{CONF_THEN}' is omitted."
        raise cv.Invalid(
            msg,
            path=[CONF_RETURN_TYPE],
        )
    return config


def assign_declare_id(config: ConfigType) -> ConfigType:
    """Declare component ID with template argument if return_type is set."""
    config = config.copy()
    ret_type_str = config.get(CONF_RETURN_TYPE, "void")
    cpp_type = TYPE_TRANSLATIONS.get(
        ret_type_str,
        cg.esphome_ns.namespace(ret_type_str),
    )
    template_args = cg.TemplateArguments(cpp_type) if ret_type_str != "void" else None
    cls = SHADOW_.template(template_args) if template_args is not None else SHADOW_
    config[CONF_ID] = cv.declare_id(cls)(config[CONF_ID])
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.Required(CONF_ID): cv.string_strict,
            cv.Optional(
                CONF_STARTUP_DELAY,
                default="0s",
            ): cv.positive_time_period_seconds,
            cv.Optional(CONF_INTERVAL, default="60s"): cv.positive_time_period_seconds,
            cv.Optional(CONF_PRIORITY, default=1): cv.int_range(1, 10),
            cv.Optional(CONF_STACK_SIZE, default=8192): cv.int_range(min=2048, max=65536),
            cv.Optional(CONF_RETURN_TYPE, default="void"): validate_return_type,
            cv.Required(CONF_LAMBDA): cv.lambda_,
            cv.Optional(CONF_THEN): automation.validate_automation(single=True),
        },
    ).extend(cv.COMPONENT_SCHEMA),
    validate_shadow_config,
    assign_declare_id,
)


async def to_code(config: ConfigType) -> None:
    """Code generation entry point."""
    ret_type_str = config.get(CONF_RETURN_TYPE, "void")
    cpp_type = TYPE_TRANSLATIONS.get(
        ret_type_str,
        cg.esphome_ns.namespace(ret_type_str),
    )

    if ret_type_str == "void":
        var = cg.new_Pvariable(config[CONF_ID])
        lambda_ret = cg.void
        trigger_args = []
    else:
        var = cg.new_Pvariable(config[CONF_ID], cg.TemplateArguments(cpp_type))
        lambda_ret = cg.std_ns.class_("optional").template(cpp_type)
        trigger_args = [(cpp_type, "x")]

    cg.add_define("USE_SHADOW")
    ota.request_ota_state_listeners()

    cg.add(var.set_startup_delay(config[CONF_STARTUP_DELAY]))
    cg.add(var.set_shadow_interval(config[CONF_INTERVAL]))
    cg.add(var.set_shadow_priority(config[CONF_PRIORITY]))
    cg.add(var.set_stack_size(config[CONF_STACK_SIZE]))

    stop_param = [(cg.RawExpression("const std::atomic<bool> &"), "stop_requested")]
    work_lambda = await cg.process_lambda(
        config[CONF_LAMBDA],
        stop_param,
        return_type=lambda_ret,
    )
    cg.add(var.set_work_lambda(work_lambda))

    if CONF_THEN in config:
        await automation.build_automation(
            var.get_then_trigger(),
            trigger_args,
            config[CONF_THEN],
        )

    await cg.register_component(var, config)
