import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text_sensor
from esphome.const import CONF_FORMAT, CONF_STATUS, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_SDM_LINK_ID, SDM_LINK_CLIENT_SCHEMA

DEPENDENCIES = ["sdm_link"]

CONF_STREAM_NAME = "stream_name"
CONF_TRANSPORT = "transport"
CONF_CLIENT = "client"
CONF_STREAM_CRC32 = "stream_crc32"

CONFIG_SCHEMA = SDM_LINK_CLIENT_SCHEMA.extend(
    {
        cv.Optional(CONF_STATUS): text_sensor.text_sensor_schema(
            icon="mdi:access-point-network",
        ),
        cv.Optional(CONF_STREAM_NAME): text_sensor.text_sensor_schema(
            icon="mdi:music-note",
        ),
        cv.Optional(CONF_FORMAT): text_sensor.text_sensor_schema(
            icon="mdi:audio-input-stereo-minijack",
        ),
        cv.Optional(CONF_TRANSPORT): text_sensor.text_sensor_schema(
            icon="mdi:transit-connection-variant",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_CLIENT): text_sensor.text_sensor_schema(
            icon="mdi:ip-network-outline",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_STREAM_CRC32): text_sensor.text_sensor_schema(
            icon="mdi:shield-check-outline",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_SDM_LINK_ID])

    if conf := config.get(CONF_STATUS):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(parent.set_status_text_sensor(sens))

    if conf := config.get(CONF_STREAM_NAME):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(parent.set_stream_name_text_sensor(sens))

    if conf := config.get(CONF_FORMAT):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(parent.set_format_text_sensor(sens))

    if conf := config.get(CONF_TRANSPORT):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(parent.set_transport_text_sensor(sens))

    if conf := config.get(CONF_CLIENT):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(parent.set_client_text_sensor(sens))

    if conf := config.get(CONF_STREAM_CRC32):
        sens = await text_sensor.new_text_sensor(conf)
        cg.add(parent.set_stream_crc32_text_sensor(sens))
