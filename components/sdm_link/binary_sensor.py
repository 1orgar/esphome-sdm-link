import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import binary_sensor
from esphome.const import DEVICE_CLASS_RUNNING, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_SDM_LINK_ID, SDM_LINK_CLIENT_SCHEMA

DEPENDENCIES = ["sdm_link"]

CONF_ACTIVE = "active"
CONF_CLOCK_HOLD = "clock_hold"
CONF_IS_DSD = "is_dsd"
CONF_STREAM_VERIFIED = "stream_verified"

CONFIG_SCHEMA = SDM_LINK_CLIENT_SCHEMA.extend(
    {
        cv.Optional(CONF_ACTIVE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_RUNNING,
            icon="mdi:play-network",
        ),
        cv.Optional(CONF_CLOCK_HOLD): binary_sensor.binary_sensor_schema(
            icon="mdi:clock-lock",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_IS_DSD): binary_sensor.binary_sensor_schema(
            icon="mdi:waveform",
        ),
        cv.Optional(CONF_STREAM_VERIFIED): binary_sensor.binary_sensor_schema(
            icon="mdi:check-decagram",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_SDM_LINK_ID])

    if conf := config.get(CONF_ACTIVE):
        sens = await binary_sensor.new_binary_sensor(conf)
        cg.add(parent.set_active_binary_sensor(sens))

    if conf := config.get(CONF_CLOCK_HOLD):
        sens = await binary_sensor.new_binary_sensor(conf)
        cg.add(parent.set_clock_hold_binary_sensor(sens))

    if conf := config.get(CONF_IS_DSD):
        sens = await binary_sensor.new_binary_sensor(conf)
        cg.add(parent.set_is_dsd_binary_sensor(sens))

    if conf := config.get(CONF_STREAM_VERIFIED):
        sens = await binary_sensor.new_binary_sensor(conf)
        cg.add(parent.set_stream_verified_binary_sensor(sens))
