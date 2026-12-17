import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor
from esphome.const import (
    DEVICE_CLASS_FREQUENCY,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_HERTZ,
    UNIT_PERCENT,
)

from . import CONF_SDM_LINK_ID, SDM_LINK_CLIENT_SCHEMA

DEPENDENCIES = ["sdm_link"]

CONF_SAMPLE_RATE = "sample_rate"
CONF_BUFFER_FILL = "buffer_fill"
CONF_PACKETS = "packets"
CONF_RETRANSMITS = "retransmits"
CONF_SUBSTITUTED = "substituted"
CONF_CRC_ERRORS = "crc_errors"
CONF_XRUNS = "xruns"
CONF_SEGMENTS = "segments"

CONFIG_SCHEMA = SDM_LINK_CLIENT_SCHEMA.extend(
    {
        cv.Optional(CONF_SAMPLE_RATE): sensor.sensor_schema(
            unit_of_measurement=UNIT_HERTZ,
            icon="mdi:sine-wave",
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_FREQUENCY,
            state_class=STATE_CLASS_MEASUREMENT,
        ),
        cv.Optional(CONF_BUFFER_FILL): sensor.sensor_schema(
            unit_of_measurement=UNIT_PERCENT,
            icon="mdi:gauge",
            accuracy_decimals=1,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_PACKETS): sensor.sensor_schema(
            icon="mdi:lan-connect",
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_RETRANSMITS): sensor.sensor_schema(
            icon="mdi:restore",
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_SUBSTITUTED): sensor.sensor_schema(
            icon="mdi:volume-mute",
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_CRC_ERRORS): sensor.sensor_schema(
            icon="mdi:alert-octagon-outline",
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_XRUNS): sensor.sensor_schema(
            icon="mdi:alert-circle-outline",
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        cv.Optional(CONF_SEGMENTS): sensor.sensor_schema(
            icon="mdi:skip-next-circle-outline",
            accuracy_decimals=0,
            state_class=STATE_CLASS_TOTAL_INCREASING,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_SDM_LINK_ID])

    if conf := config.get(CONF_SAMPLE_RATE):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_sample_rate_sensor(sens))

    if conf := config.get(CONF_BUFFER_FILL):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_buffer_fill_sensor(sens))

    if conf := config.get(CONF_PACKETS):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_packets_sensor(sens))

    if conf := config.get(CONF_RETRANSMITS):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_retransmits_sensor(sens))

    if conf := config.get(CONF_SUBSTITUTED):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_substituted_sensor(sens))

    if conf := config.get(CONF_CRC_ERRORS):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_crc_errors_sensor(sens))

    if conf := config.get(CONF_XRUNS):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_xruns_sensor(sens))

    if conf := config.get(CONF_SEGMENTS):
        sens = await sensor.new_sensor(conf)
        cg.add(parent.set_segments_sensor(sens))
