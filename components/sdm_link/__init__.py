import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import automation, pins
from esphome.components import esp32
from esphome.const import CONF_ID, CONF_MODE, CONF_NAME, CONF_PORT

CODEOWNERS = ["@1orgar"]
DEPENDENCIES = ["esp32", "network"]
MULTI_CONF = False

DOMAIN = "sdm_link"
CONF_SDM_LINK_ID = "sdm_link_id"

CONF_UDP_PORT = "udp_port"
CONF_SPEAKER = "speaker"

# Direct ESP-IDF I2S options
CONF_I2S_PORT = "i2s_port"
CONF_BCLK_PIN = "bclk_pin"
CONF_LRCLK_PIN = "lrclk_pin"
CONF_WS_PIN = "ws_pin"
CONF_DOUT_PIN = "dout_pin"
CONF_MCLK_PIN = "mclk_pin"
CONF_MUTE_PIN = "mute_pin"
CONF_DSD_PIN = "dsd_pin"
CONF_COMM_FORMAT = "comm_format"
CONF_SLOT_BIT_WIDTH = "slot_bit_width"
CONF_MCLK_MULTIPLE = "mclk_multiple"
CONF_USE_APLL = "use_apll"
CONF_FRAMING_PRIMER = "framing_primer"
CONF_DMA_DESC_NUM = "dma_desc_num"
CONF_DMA_FRAME_NUM = "dma_frame_num"

# Protocol & buffering options
CONF_MAX_PCM_RATE = "max_pcm_rate"
CONF_DSD_MODE = "dsd_mode"
CONF_MAX_DSD_MULTIPLIER = "max_dsd_multiplier"
CONF_BUFFER_SIZE = "buffer_size"
CONF_TARGET_BUFFER_MS = "target_buffer_ms"
CONF_REORDER_SLOTS = "reorder_slots"
CONF_PREBUFFER_PACKETS = "prebuffer_packets"
CONF_USE_PSRAM = "use_psram"
CONF_CLOCK_HOLD_MS = "clock_hold_ms"
CONF_ENABLE_MDNS = "enable_mdns"
CONF_ENABLE_SSDP = "enable_ssdp"

# Automation triggers
CONF_ON_STREAM_START = "on_stream_start"
CONF_ON_STREAM_STOP = "on_stream_stop"
CONF_ON_XRUN = "on_xrun"

sdm_link_ns = cg.esphome_ns.namespace("sdm_link")
SDMLinkComponent = sdm_link_ns.class_("SDMLinkComponent", cg.Component)

StreamStartTrigger = sdm_link_ns.class_("StreamStartTrigger", automation.Trigger.template())
StreamStopTrigger = sdm_link_ns.class_("StreamStopTrigger", automation.Trigger.template())
XrunTrigger = sdm_link_ns.class_("XrunTrigger", automation.Trigger.template())

AudioBackendMode = sdm_link_ns.enum("AudioBackendMode", is_class=True)
BACKEND_MODES = {
    "i2s_direct": AudioBackendMode.I2S_DIRECT,
    "speaker": AudioBackendMode.ESPHOME_SPEAKER,
}

DSDMode = sdm_link_ns.enum("DSDMode", is_class=True)
DSD_MODES = {
    "reject": DSDMode.REJECT,
    "off": DSDMode.REJECT,
    "dop": DSDMode.DOP,
    "native": DSDMode.NATIVE,
}

I2SCommFormat = sdm_link_ns.enum("I2SCommFormat", is_class=True)
I2S_COMM_FORMATS = {
    "stand_i2s": I2SCommFormat.STAND_I2S,
    "philips": I2SCommFormat.STAND_I2S,
    "stand_msb": I2SCommFormat.STAND_MSB,
    "msb": I2SCommFormat.STAND_MSB,
    "left_justified": I2SCommFormat.STAND_MSB,
    "stand_pcm_short": I2SCommFormat.STAND_PCM_SHORT,
    "pcm_short": I2SCommFormat.STAND_PCM_SHORT,
}

# Forward reference so `speaker` remains a strictly optional dependency
speaker_ns = cg.esphome_ns.namespace("speaker")
Speaker = speaker_ns.class_("Speaker")


def _validate_sdm_link_config(config):
    config = dict(config)

    # Support `ws_pin` as an alias for `lrclk_pin`
    if CONF_WS_PIN in config:
        if CONF_LRCLK_PIN in config:
            raise cv.Invalid("Specify either 'lrclk_pin' or 'ws_pin', not both.")
        config[CONF_LRCLK_PIN] = config.pop(CONF_WS_PIN)

    mode = config[CONF_MODE]
    if mode == "i2s_direct":
        missing = [
            key
            for key in (CONF_BCLK_PIN, CONF_LRCLK_PIN, CONF_DOUT_PIN)
            if key not in config
        ]
        if missing:
            raise cv.Invalid(
                f"Direct I2S mode ('mode: i2s_direct') requires {', '.join(missing)}."
            )
    elif mode == "speaker":
        if CONF_SPEAKER not in config:
            raise cv.Invalid("Speaker mode ('mode: speaker') requires 'speaker: <speaker_id>'.")

    if config[CONF_PREBUFFER_PACKETS] > config[CONF_REORDER_SLOTS] // 2:
        raise cv.Invalid("'prebuffer_packets' must not exceed half of 'reorder_slots'.")

    return config


SDM_LINK_CLIENT_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_SDM_LINK_ID): cv.use_id(SDMLinkComponent),
    }
)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(SDMLinkComponent),
            cv.Optional(CONF_NAME, default=""): cv.string,
            cv.Optional(CONF_PORT, default=49153): cv.port,
            cv.Optional(CONF_UDP_PORT, default=0): cv.int_range(min=0, max=65535),
            cv.Optional(CONF_MODE, default="i2s_direct"): cv.enum(BACKEND_MODES, lower=True),
            cv.Optional(CONF_SPEAKER): cv.use_id(Speaker),
            # Direct ESP-IDF I2S pins & bus settings
            cv.Optional(CONF_I2S_PORT, default=0): cv.int_range(min=0, max=1),
            cv.Optional(CONF_BCLK_PIN): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_LRCLK_PIN): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_WS_PIN): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_DOUT_PIN): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_MCLK_PIN): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_MUTE_PIN): pins.internal_gpio_output_pin_schema,
            cv.Optional(CONF_DSD_PIN): pins.internal_gpio_output_pin_schema,
            cv.Optional(CONF_COMM_FORMAT, default="stand_i2s"): cv.enum(
                I2S_COMM_FORMATS, lower=True
            ),
            cv.Optional(CONF_SLOT_BIT_WIDTH, default=32): cv.one_of(16, 32, int=True),
            cv.Optional(CONF_MCLK_MULTIPLE, default=256): cv.one_of(128, 256, 384, 512, int=True),
            cv.Optional(CONF_USE_APLL, default=True): cv.boolean,
            cv.Optional(CONF_FRAMING_PRIMER, default=True): cv.boolean,
            cv.Optional(CONF_DMA_DESC_NUM, default=8): cv.int_range(min=4, max=32),
            cv.Optional(CONF_DMA_FRAME_NUM, default=256): cv.int_range(min=64, max=1024),
            # Protocol, DSD & Jitter Buffer settings
            cv.Optional(CONF_MAX_PCM_RATE, default=384000): cv.int_range(min=8000, max=768000),
            cv.Optional(CONF_DSD_MODE, default="reject"): cv.enum(DSD_MODES, lower=True),
            cv.Optional(CONF_MAX_DSD_MULTIPLIER, default=0): cv.one_of(
                0, 64, 128, 256, 512, int=True
            ),
            cv.Optional(CONF_BUFFER_SIZE, default=65536): cv.int_range(min=16384, max=2097152),
            cv.Optional(CONF_TARGET_BUFFER_MS, default=100): cv.int_range(min=20, max=500),
            cv.Optional(CONF_REORDER_SLOTS, default=32): cv.one_of(
                16, 32, 64, 128, 256, 512, 1024, 2048, int=True
            ),
            cv.Optional(CONF_PREBUFFER_PACKETS, default=8): cv.int_range(min=1, max=64),
            cv.Optional(CONF_USE_PSRAM, default=True): cv.boolean,
            cv.Optional(CONF_CLOCK_HOLD_MS, default=5000): cv.int_range(min=0, max=60000),
            cv.Optional(CONF_ENABLE_MDNS, default=True): cv.boolean,
            cv.Optional(CONF_ENABLE_SSDP, default=True): cv.boolean,
            # Automations
            cv.Optional(CONF_ON_STREAM_START): automation.validate_automation(
                {
                    cv.GenerateID(automation.CONF_TRIGGER_ID): cv.declare_id(
                        StreamStartTrigger
                    ),
                }
            ),
            cv.Optional(CONF_ON_STREAM_STOP): automation.validate_automation(
                {
                    cv.GenerateID(automation.CONF_TRIGGER_ID): cv.declare_id(
                        StreamStopTrigger
                    ),
                }
            ),
            cv.Optional(CONF_ON_XRUN): automation.validate_automation(
                {
                    cv.GenerateID(automation.CONF_TRIGGER_ID): cv.declare_id(XrunTrigger),
                }
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_sdm_link_config,
    cv.only_on_esp32,
)


async def to_code(config):
    if hasattr(esp32, "include_builtin_idf_component"):
        esp32.include_builtin_idf_component("esp_driver_i2s")
    esp32.add_idf_sdkconfig_option("CONFIG_I2S_ISR_IRAM_SAFE", True)

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_friendly_name(config[CONF_NAME]))
    cg.add(var.set_tcp_port(config[CONF_PORT]))
    udp_port = config[CONF_UDP_PORT] if config[CONF_UDP_PORT] > 0 else config[CONF_PORT]
    cg.add(var.set_udp_port(udp_port))
    cg.add(var.set_backend_mode(config[CONF_MODE]))

    cg.add(var.set_max_pcm_rate(config[CONF_MAX_PCM_RATE]))
    cg.add(var.set_dsd_mode(config[CONF_DSD_MODE]))
    cg.add(var.set_max_dsd_multiplier(config[CONF_MAX_DSD_MULTIPLIER]))
    cg.add(var.set_buffer_size(config[CONF_BUFFER_SIZE]))
    cg.add(var.set_target_buffer_ms(config[CONF_TARGET_BUFFER_MS]))
    cg.add(var.set_reorder_slots(config[CONF_REORDER_SLOTS]))
    cg.add(var.set_prebuffer_packets(config[CONF_PREBUFFER_PACKETS]))
    cg.add(var.set_use_psram(config[CONF_USE_PSRAM]))
    cg.add(var.set_clock_hold_ms(config[CONF_CLOCK_HOLD_MS]))
    cg.add(var.set_enable_mdns(config[CONF_ENABLE_MDNS]))
    cg.add(var.set_enable_ssdp(config[CONF_ENABLE_SSDP]))

    cg.add(var.set_i2s_port(config[CONF_I2S_PORT]))
    if CONF_BCLK_PIN in config:
        cg.add(var.set_bclk_pin(config[CONF_BCLK_PIN]))
    if CONF_LRCLK_PIN in config:
        cg.add(var.set_lrclk_pin(config[CONF_LRCLK_PIN]))
    if CONF_DOUT_PIN in config:
        cg.add(var.set_dout_pin(config[CONF_DOUT_PIN]))
    if CONF_MCLK_PIN in config:
        cg.add(var.set_mclk_pin(config[CONF_MCLK_PIN]))
    if CONF_MUTE_PIN in config:
        mute_pin = await cg.gpio_pin_expression(config[CONF_MUTE_PIN])
        cg.add(var.set_mute_pin(mute_pin))
    if CONF_DSD_PIN in config:
        dsd_pin = await cg.gpio_pin_expression(config[CONF_DSD_PIN])
        cg.add(var.set_dsd_pin(dsd_pin))

    cg.add(var.set_comm_format(config[CONF_COMM_FORMAT]))
    cg.add(var.set_slot_bit_width(config[CONF_SLOT_BIT_WIDTH]))
    cg.add(var.set_mclk_multiple(config[CONF_MCLK_MULTIPLE]))
    cg.add(var.set_use_apll(config[CONF_USE_APLL]))
    cg.add(var.set_framing_primer(config[CONF_FRAMING_PRIMER]))
    cg.add(var.set_dma_desc_num(config[CONF_DMA_DESC_NUM]))
    cg.add(var.set_dma_frame_num(config[CONF_DMA_FRAME_NUM]))

    if CONF_SPEAKER in config:
        cg.add_define("USE_SDM_LINK_SPEAKER")
        spk = await cg.get_variable(config[CONF_SPEAKER])
        cg.add(var.set_speaker(spk))

    for conf in config.get(CONF_ON_STREAM_START, []):
        trigger = cg.new_Pvariable(conf[automation.CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [], conf)

    for conf in config.get(CONF_ON_STREAM_STOP, []):
        trigger = cg.new_Pvariable(conf[automation.CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [], conf)

    for conf in config.get(CONF_ON_XRUN, []):
        trigger = cg.new_Pvariable(conf[automation.CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [], conf)
