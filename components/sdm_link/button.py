import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import button
from esphome.const import ENTITY_CATEGORY_CONFIG, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_SDM_LINK_ID, SDM_LINK_CLIENT_SCHEMA, SDMLinkComponent, sdm_link_ns

DEPENDENCIES = ["sdm_link"]

CONF_DISCONNECT = "disconnect"
CONF_RESET_STATS = "reset_stats"

SDMLinkDisconnectButton = sdm_link_ns.class_(
    "SDMLinkDisconnectButton",
    button.Button,
    cg.Parented.template(SDMLinkComponent),
)
SDMLinkResetStatsButton = sdm_link_ns.class_(
    "SDMLinkResetStatsButton",
    button.Button,
    cg.Parented.template(SDMLinkComponent),
)

CONFIG_SCHEMA = SDM_LINK_CLIENT_SCHEMA.extend(
    {
        cv.Optional(CONF_DISCONNECT): button.button_schema(
            SDMLinkDisconnectButton,
            icon="mdi:lan-disconnect",
            entity_category=ENTITY_CATEGORY_CONFIG,
        ),
        cv.Optional(CONF_RESET_STATS): button.button_schema(
            SDMLinkResetStatsButton,
            icon="mdi:counter",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_SDM_LINK_ID])

    if conf := config.get(CONF_DISCONNECT):
        btn = await button.new_button(conf)
        await cg.register_parented(btn, parent)

    if conf := config.get(CONF_RESET_STATS):
        btn = await button.new_button(conf)
        await cg.register_parented(btn, parent)
