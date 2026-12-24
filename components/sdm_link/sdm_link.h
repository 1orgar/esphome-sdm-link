#pragma once

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"

#include "sdm_link_audio.h"
#include "sdm_link_protocol.h"

#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif

#include <atomic>
#include <memory>
#include <string>

namespace esphome {
namespace sdm_link {

enum class AudioBackendMode : uint8_t {
  I2S_DIRECT = 0,
  ESPHOME_SPEAKER = 1,
};

class SDMLinkComponent : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  // Core network & protocol configuration setters (called by Python codegen)
  void set_friendly_name(const std::string &name) { this->friendly_name_ = name; }
  void set_tcp_port(uint16_t port) { this->tcp_port_ = port; }
  void set_udp_port(uint16_t port) { this->udp_port_ = port; }
  void set_backend_mode(AudioBackendMode mode) { this->backend_mode_ = mode; }
  void set_max_pcm_rate(uint32_t rate) { this->max_pcm_rate_ = rate; }
  void set_dsd_mode(DSDMode mode) { this->dsd_mode_ = mode; }
  void set_max_dsd_multiplier(uint16_t mult) { this->max_dsd_multiplier_ = mult; }
  void set_buffer_size(size_t bytes) { this->buffer_size_ = bytes; }
  void set_target_buffer_ms(uint32_t ms) { this->target_buffer_ms_ = ms; }
  void set_reorder_slots(size_t slots) { this->reorder_slots_ = slots; }
  void set_prebuffer_packets(size_t pkts) { this->prebuffer_packets_ = pkts; }
  void set_use_psram(bool use_psram) { this->use_psram_ = use_psram; }
  void set_clock_hold_ms(uint32_t ms) { this->clock_hold_ms_ = ms; }
  void set_enable_mdns(bool enable) { this->enable_mdns_ = enable; }
  void set_enable_ssdp(bool enable) { this->enable_ssdp_ = enable; }

  // Direct ESP-IDF I2S setters
  void set_i2s_port(int port) { this->i2s_port_ = port; }
  void set_bclk_pin(int pin) { this->bclk_pin_ = pin; }
  void set_lrclk_pin(int pin) { this->lrclk_pin_ = pin; }
  void set_dout_pin(int pin) { this->dout_pin_ = pin; }
  void set_mclk_pin(int pin) { this->mclk_pin_ = pin; }
  void set_mute_pin(InternalGPIOPin *pin) { this->mute_pin_ = pin; }
  void set_dsd_pin(InternalGPIOPin *pin) { this->dsd_pin_ = pin; }
  void set_comm_format(I2SCommFormat fmt) { this->comm_format_ = fmt; }
  void set_slot_bit_width(uint8_t bits) { this->slot_bit_width_ = bits; }
  void set_mclk_multiple(uint16_t mult) { this->mclk_multiple_ = mult; }
  void set_use_apll(bool use_apll) { this->use_apll_ = use_apll; }
  void set_framing_primer(bool enable) { this->framing_primer_ = enable; }
  void set_dma_desc_num(uint32_t n) { this->dma_desc_num_ = n; }
  void set_dma_frame_num(uint32_t n) { this->dma_frame_num_ = n; }

#ifdef USE_SDM_LINK_SPEAKER
  void set_speaker(speaker::Speaker *spk) { this->speaker_ = spk; }
#endif

  // Home Assistant Entity Setters
#ifdef USE_BINARY_SENSOR
  void set_active_binary_sensor(binary_sensor::BinarySensor *s) { this->active_bs_ = s; }
  void set_clock_hold_binary_sensor(binary_sensor::BinarySensor *s) { this->clock_hold_bs_ = s; }
  void set_is_dsd_binary_sensor(binary_sensor::BinarySensor *s) { this->is_dsd_bs_ = s; }
  void set_stream_verified_binary_sensor(binary_sensor::BinarySensor *s) { this->stream_verified_bs_ = s; }
#endif

#ifdef USE_SENSOR
  void set_sample_rate_sensor(sensor::Sensor *s) { this->sample_rate_sensor_ = s; }
  void set_buffer_fill_sensor(sensor::Sensor *s) { this->buffer_fill_sensor_ = s; }
  void set_packets_sensor(sensor::Sensor *s) { this->packets_sensor_ = s; }
  void set_retransmits_sensor(sensor::Sensor *s) { this->retransmits_sensor_ = s; }
  void set_substituted_sensor(sensor::Sensor *s) { this->substituted_sensor_ = s; }
  void set_crc_errors_sensor(sensor::Sensor *s) { this->crc_errors_sensor_ = s; }
  void set_xruns_sensor(sensor::Sensor *s) { this->xruns_sensor_ = s; }
  void set_segments_sensor(sensor::Sensor *s) { this->segments_sensor_ = s; }
#endif

#ifdef USE_TEXT_SENSOR
  void set_status_text_sensor(text_sensor::TextSensor *s) { this->status_ts_ = s; }
  void set_stream_name_text_sensor(text_sensor::TextSensor *s) { this->stream_name_ts_ = s; }
  void set_format_text_sensor(text_sensor::TextSensor *s) { this->format_ts_ = s; }
  void set_transport_text_sensor(text_sensor::TextSensor *s) { this->transport_ts_ = s; }
  void set_client_text_sensor(text_sensor::TextSensor *s) { this->client_ts_ = s; }
  void set_stream_crc32_text_sensor(text_sensor::TextSensor *s) { this->stream_crc32_ts_ = s; }
#endif

  // Runtime Control API (for HA switch/button & YAML lambdas)
  void set_enabled(bool enabled);
  bool is_enabled() const { return this->server_.is_enabled(); }
  void disconnect_active_session() { this->server_.request_disconnect(); }
  void reset_statistics() { this->server_.reset_statistics(); }

  // Automation Callbacks
  void add_on_stream_start_callback(std::function<void()> &&cb) { this->on_stream_start_cb_.add(std::move(cb)); }
  void add_on_stream_stop_callback(std::function<void()> &&cb) { this->on_stream_stop_cb_.add(std::move(cb)); }
  void add_on_xrun_callback(std::function<void()> &&cb) { this->on_xrun_cb_.add(std::move(cb)); }

 protected:
#ifdef USE_ESP32
  static void protocol_task_entry(void *arg);
  void protocol_task_loop();
#endif

  void publish_telemetry(const TelemetrySnapshot &snap, bool force_all);
  std::string format_status_string(const TelemetrySnapshot &snap) const;

  std::string friendly_name_{"ESPHome SDM-Link"};
  uint16_t tcp_port_{kDefaultPort};
  uint16_t udp_port_{kDefaultPort};
  AudioBackendMode backend_mode_{AudioBackendMode::I2S_DIRECT};
  uint32_t max_pcm_rate_{384000};
  DSDMode dsd_mode_{DSDMode::REJECT};
  uint16_t max_dsd_multiplier_{0};
  size_t buffer_size_{65536};
  uint32_t target_buffer_ms_{100};
  size_t reorder_slots_{32};
  size_t prebuffer_packets_{8};
  bool use_psram_{true};
  uint32_t clock_hold_ms_{kDefaultClockHoldMs};
  bool enable_mdns_{true};
  bool enable_ssdp_{true};

  int i2s_port_{0};
  int bclk_pin_{-1};
  int lrclk_pin_{-1};
  int dout_pin_{-1};
  int mclk_pin_{-1};
  InternalGPIOPin *mute_pin_{nullptr};
  InternalGPIOPin *dsd_pin_{nullptr};
  I2SCommFormat comm_format_{I2SCommFormat::STAND_I2S};
  uint8_t slot_bit_width_{32};
  uint16_t mclk_multiple_{256};
  bool use_apll_{true};
  bool framing_primer_{true};
  uint32_t dma_desc_num_{8};
  uint32_t dma_frame_num_{256};

#ifdef USE_SDM_LINK_SPEAKER
  speaker::Speaker *speaker_{nullptr};
#endif

#ifdef USE_ESP32
  std::unique_ptr<DirectI2SAudioSink> direct_i2s_sink_;
#ifdef USE_SDM_LINK_SPEAKER
  std::unique_ptr<ESPHomeSpeakerAudioSink> speaker_sink_;
#endif
  TaskHandle_t protocol_task_{nullptr};
#endif

  AudioSink *active_sink_{nullptr};
  SDMLinkServer server_;
  uint16_t effective_dsd_mult_{0};
  bool mdns_registered_{false};
  std::atomic<bool> network_ready_{false};
  std::atomic<bool> sockets_started_{false};

  // Main-loop state cache to avoid redundant Home Assistant API traffic
  bool first_publish_{true};
  uint64_t last_periodic_publish_ms_{0};
  uint64_t last_ip_poll_ms_{0};
  TelemetrySnapshot prev_snap_{};
  std::string prev_status_str_;

  CallbackManager<void()> on_stream_start_cb_;
  CallbackManager<void()> on_stream_stop_cb_;
  CallbackManager<void()> on_xrun_cb_;

#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *active_bs_{nullptr};
  binary_sensor::BinarySensor *clock_hold_bs_{nullptr};
  binary_sensor::BinarySensor *is_dsd_bs_{nullptr};
  binary_sensor::BinarySensor *stream_verified_bs_{nullptr};
#endif

#ifdef USE_SENSOR
  sensor::Sensor *sample_rate_sensor_{nullptr};
  sensor::Sensor *buffer_fill_sensor_{nullptr};
  sensor::Sensor *packets_sensor_{nullptr};
  sensor::Sensor *retransmits_sensor_{nullptr};
  sensor::Sensor *substituted_sensor_{nullptr};
  sensor::Sensor *crc_errors_sensor_{nullptr};
  sensor::Sensor *xruns_sensor_{nullptr};
  sensor::Sensor *segments_sensor_{nullptr};
#endif

#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *status_ts_{nullptr};
  text_sensor::TextSensor *stream_name_ts_{nullptr};
  text_sensor::TextSensor *format_ts_{nullptr};
  text_sensor::TextSensor *transport_ts_{nullptr};
  text_sensor::TextSensor *client_ts_{nullptr};
  text_sensor::TextSensor *stream_crc32_ts_{nullptr};
#endif
};

// ============================================================================
// Automation Triggers (`on_stream_start`, `on_stream_stop`, `on_xrun`)
// ============================================================================
class StreamStartTrigger : public Trigger<> {
 public:
  explicit StreamStartTrigger(SDMLinkComponent *parent) {
    parent->add_on_stream_start_callback([this]() { this->trigger(); });
  }
};

class StreamStopTrigger : public Trigger<> {
 public:
  explicit StreamStopTrigger(SDMLinkComponent *parent) {
    parent->add_on_stream_stop_callback([this]() { this->trigger(); });
  }
};

class XrunTrigger : public Trigger<> {
 public:
  explicit XrunTrigger(SDMLinkComponent *parent) {
    parent->add_on_xrun_callback([this]() { this->trigger(); });
  }
};

// ============================================================================
// Sub-Entities (`switch` & `button`)
// ============================================================================
#ifdef USE_SWITCH
class SDMLinkEnableSwitch : public switch_::Switch, public Component, public Parented<SDMLinkComponent> {
 public:
  void setup() override {
    bool initial = this->get_initial_state_with_restore_mode().value_or(true);
    this->write_state(initial);
  }

 protected:
  void write_state(bool state) override {
    if (this->parent_ != nullptr) {
      this->parent_->set_enabled(state);
    }
    this->publish_state(state);
  }
};
#endif

#ifdef USE_BUTTON
class SDMLinkDisconnectButton : public button::Button, public Parented<SDMLinkComponent> {
 protected:
  void press_action() override {
    if (this->parent_ != nullptr) {
      this->parent_->disconnect_active_session();
    }
  }
};

class SDMLinkResetStatsButton : public button::Button, public Parented<SDMLinkComponent> {
 protected:
  void press_action() override {
    if (this->parent_ != nullptr) {
      this->parent_->reset_statistics();
    }
  }
};
#endif

}  // namespace sdm_link
}  // namespace esphome
