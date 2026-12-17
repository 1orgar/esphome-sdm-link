import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import switch
from esphome.const import ENTITY_CATEGORY_CONFIG

from . import CONF_SDM_LINK_ID, SDM_LINK_CLIENT_SCHEMA, SDMLinkComponent, sdm_link_ns

DEPENDENCIES = ["sdm_link"]

CONF_ENABLED = "enabled"

SDMLinkEnableSwitch = sdm_link_ns.class_(
    "SDMLinkEnableSwitch",
    switch.Switch,
    cg.Component,
    cg.Parented.template(SDMLinkComponent),
)

CONFIG_SCHEMA = SDM_LINK_CLIENT_SCHEMA.extend(
    {
        cv.Optional(CONF_ENABLED): switch.switch_schema(
            SDMLinkEnableSwitch,
            icon="mdi:lock-open-check-outline",
            entity_category=ENTITY_CATEGORY_CONFIG,
            default_restore_mode="RESTORE_DEFAULT_ON",
        ).extend(cv.COMPONENT_SCHEMA),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_SDM_LINK_ID])

    if conf := config.get(CONF_ENABLED):
        sw = await switch.new_switch(conf)
        await cg.register_component(sw, conf)
        await cg.register_parented(sw, parent)
