#include "sdm_link.h"

#include "esphome/components/network/util.h"
#include "esphome/core/application.h"
#include "esphome/core/log.h"

#ifdef USE_ESP32
#include <esp_mac.h>
#ifdef USE_MDNS
#include <mdns.h>
#endif
#endif

#include <cmath>
#include <cstdio>
#include <cstring>

namespace esphome {
namespace sdm_link {

static const char *const TAG = "sdm_link";

namespace {

template<typename IP>
auto ip_addr_to_str_impl(const IP &ip, int) -> decltype(ip.str_to(static_cast<char *>(nullptr)), std::string()) {
  char buf[64] = {};
  ip.str_to(buf);
  return std::string(buf);
}

template<typename IP>
auto ip_addr_to_str_impl(const IP &ip, long) -> decltype(ip.str()) {
  return ip.str();
}

std::string query_active_ipv4() {
  if (!network::is_connected())
    return "";
  for (const auto &ip : network::get_ip_addresses()) {
    if (!ip.is_set())
      continue;
    std::string s = ip_addr_to_str_impl(ip, 0);
    // Prefer IPv4 address (contains '.') for SSDP LOCATION & multicast group membership
    if (!s.empty() && s.find('.') != std::string::npos && s != "0.0.0.0") {
      return s;
    }
  }
  return "";
}

std::string make_device_uuid() {
#ifdef USE_ESP32
  uint8_t mac[6] = {};
  if (esp_read_mac(mac, ESP_MAC_WIFI_STA) == ESP_OK) {
    char buf[48] = {};
    std::snprintf(buf, sizeof(buf), "53444d4c-0001-4000-8000-%02x%02x%02x%02x%02x%02x", mac[0], mac[1], mac[2],
                  mac[3], mac[4], mac[5]);
    return std::string(buf);
  }
#endif
  return "53444d4c-0001-4000-8000-esphome00001";
}

}  // namespace

void SDMLinkComponent::setup() {
#ifndef USE_ESP32
  ESP_LOGE(TAG, "sdm_link requires an ESP32-family microcontroller (ESP-IDF >= 5.0)");
  this->mark_failed();
  return;
#else
  if (this->friendly_name_.empty()) {
    if (!App.get_friendly_name().empty()) {
      this->friendly_name_ = App.get_friendly_name().c_str();
    } else {
      this->friendly_name_ = App.get_name().c_str();
    }
  }

  if (this->mute_pin_ != nullptr) {
    this->mute_pin_->setup();
    this->mute_pin_->digital_write(true);  // Muted initially
  }
  if (this->dsd_pin_ != nullptr) {
    this->dsd_pin_->setup();
    this->dsd_pin_->digital_write(false);  // PCM mode initially
  }

  uint16_t effective_dsd_mult = this->max_dsd_multiplier_;
  if (this->dsd_mode_ == DSDMode::REJECT || this->backend_mode_ == AudioBackendMode::ESPHOME_SPEAKER) {
    effective_dsd_mult = 0;
  } else if (effective_dsd_mult == 0) {
    effective_dsd_mult = (this->dsd_mode_ == DSDMode::DOP) ? 128 : 256;
  }
  this->effective_dsd_mult_ = effective_dsd_mult;

  // Initialize selected AudioSink backend
  if (this->backend_mode_ == AudioBackendMode::ESPHOME_SPEAKER) {
#ifdef USE_SDM_LINK_SPEAKER
    if (this->speaker_ == nullptr) {
      ESP_LOGE(TAG, "mode: speaker selected, but no speaker ID configured!");
      this->mark_failed();
      return;
    }
    this->speaker_sink_ = std::make_unique<ESPHomeSpeakerAudioSink>();
    if (!this->speaker_sink_->init(this->speaker_, this->buffer_size_, this->target_buffer_ms_, this->use_psram_,
                                   this->max_pcm_rate_)) {
      ESP_LOGE(TAG, "Failed to initialize ESPHome speaker audio sink");
      this->mark_failed();
      return;
    }
    this->active_sink_ = this->speaker_sink_.get();
    this->dsd_mode_ = DSDMode::REJECT;
#else
    ESP_LOGE(TAG, "Speaker backend not compiled in");
    this->mark_failed();
    return;
#endif
  } else {
    DirectI2SConfig i2s_cfg{};
    i2s_cfg.i2s_port = this->i2s_port_;
    i2s_cfg.bclk_pin = this->bclk_pin_;
    i2s_cfg.lrclk_pin = this->lrclk_pin_;
    i2s_cfg.dout_pin = this->dout_pin_;
    i2s_cfg.mclk_pin = this->mclk_pin_;
    i2s_cfg.comm_format = this->comm_format_;
    i2s_cfg.slot_bit_width = this->slot_bit_width_;
    i2s_cfg.mclk_multiple = this->mclk_multiple_;
    i2s_cfg.use_apll = this->use_apll_;
    i2s_cfg.framing_primer = this->framing_primer_;
    i2s_cfg.dma_desc_num = this->dma_desc_num_;
    i2s_cfg.dma_frame_num = this->dma_frame_num_;
    i2s_cfg.ring_buffer_bytes = this->buffer_size_;
    i2s_cfg.target_buffer_ms = this->target_buffer_ms_;
    i2s_cfg.prefer_psram = this->use_psram_;
    i2s_cfg.max_pcm_rate = this->max_pcm_rate_;
    i2s_cfg.max_dsd_multiplier = effective_dsd_mult;
    i2s_cfg.dsd_mode = this->dsd_mode_;
    i2s_cfg.tail_clock_hold_ms = this->clock_hold_ms_;

    if (this->mute_pin_ != nullptr) {
      InternalGPIOPin *mp = this->mute_pin_;
      i2s_cfg.on_mute_changed = [mp](bool muted) { mp->digital_write(muted); };
    }
    if (this->dsd_pin_ != nullptr) {
      InternalGPIOPin *dp = this->dsd_pin_;
      i2s_cfg.on_dsd_changed = [dp](bool native_dsd) { dp->digital_write(native_dsd); };
    }

    this->direct_i2s_sink_ = std::make_unique<DirectI2SAudioSink>();
    if (!this->direct_i2s_sink_->init(i2s_cfg)) {
      ESP_LOGE(TAG, "Failed to initialize Direct ESP-IDF I2S DMA sink");
      this->mark_failed();
      return;
    }
    this->active_sink_ = this->direct_i2s_sink_.get();
  }

  // Initialize SDM-Link v1 Server
  ServerConfig srv_cfg{};
  srv_cfg.tcp_port = this->tcp_port_;
  srv_cfg.udp_port = (this->udp_port_ == 0) ? this->tcp_port_ : this->udp_port_;
  srv_cfg.max_pcm_rate = this->max_pcm_rate_;
  srv_cfg.max_dsd_multiplier = effective_dsd_mult;
  srv_cfg.max_channels = 2;
  srv_cfg.default_clock_hold_ms = this->clock_hold_ms_;
  srv_cfg.dsd_mode = this->dsd_mode_;
  srv_cfg.reorder_slots = this->reorder_slots_;
  srv_cfg.prebuffer_packets = this->prebuffer_packets_;
  srv_cfg.prefer_psram = this->use_psram_;
  srv_cfg.enable_ssdp = this->enable_ssdp_;
  srv_cfg.friendly_name = this->friendly_name_;
  srv_cfg.device_uuid = make_device_uuid();

  if (!this->server_.init(srv_cfg, this->active_sink_)) {
    ESP_LOGE(TAG, "Failed to allocate SDM-Link v1 reorder ring");
    this->mark_failed();
    return;
  }

  // Launch dedicated FreeRTOS network/protocol task
  const BaseType_t net_core = (portNUM_PROCESSORS > 1) ? 1 : tskNO_AFFINITY;
  const UBaseType_t prio = (configMAX_PRIORITIES > 6) ? (configMAX_PRIORITIES - 4) : (configMAX_PRIORITIES - 2);
  if (xTaskCreatePinnedToCore(&SDMLinkComponent::protocol_task_entry, "sdm_link_net", 8192, this, prio,
                              &this->protocol_task_, net_core) != pdPASS) {
    ESP_LOGE(TAG, "Failed to start sdm_link_net FreeRTOS task");
    this->mark_failed();
    return;
  }
#endif
}

#ifdef USE_ESP32
void SDMLinkComponent::protocol_task_entry(void *arg) {
  static_cast<SDMLinkComponent *>(arg)->protocol_task_loop();
  vTaskDelete(nullptr);
}

void SDMLinkComponent::protocol_task_loop() {
  for (;;) {
    if (!this->network_ready_.load(std::memory_order_acquire)) {
      if (this->sockets_started_.exchange(false, std::memory_order_relaxed)) {
        this->server_.stop_sockets();
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }

    if (!this->sockets_started_.load(std::memory_order_relaxed)) {
      if (this->server_.start_sockets()) {
        this->sockets_started_.store(true, std::memory_order_release);
        ESP_LOGI(TAG, "SDM-Link v1 listening on TCP :%u & Isochronous UDP :%u",
                 static_cast<unsigned>(this->server_.bound_tcp_port()),
                 static_cast<unsigned>(this->server_.bound_udp_port()));
      } else {
        vTaskDelay(pdMS_TO_TICKS(500));
        continue;
      }
    }

    this->server_.run_step(4);
  }
}
#endif

void SDMLinkComponent::set_enabled(bool enabled) { this->server_.set_enabled(enabled); }

void SDMLinkComponent::loop() {
  if (this->is_failed())
    return;

  const uint64_t now_ms = monotonic_millis();

  // Poll network connection & active IPv4 address once every 1000 ms
  if (this->last_ip_poll_ms_ == 0 || (now_ms - this->last_ip_poll_ms_) >= 1000ULL) {
    this->last_ip_poll_ms_ = now_ms;
    const bool connected = network::is_connected();
    this->network_ready_.store(connected, std::memory_order_release);
    if (connected) {
      const std::string ip = query_active_ipv4();
      if (!ip.empty()) {
        this->server_.set_local_ip(ip);
      }
    }
  }

  const TelemetrySnapshot snap = this->server_.get_telemetry();

#if defined(USE_ESP32) && defined(USE_MDNS)
  if (this->enable_mdns_ && this->network_ready_.load(std::memory_order_relaxed) &&
      this->sockets_started_.load(std::memory_order_acquire)) {
    if (snap.enabled && !this->mdns_registered_) {
      const uint16_t actual_tcp = this->server_.bound_tcp_port();
      const uint16_t actual_udp = this->server_.bound_udp_port();
      const std::string dsd_str = std::to_string(this->effective_dsd_mult_);
      const std::string pcm_str = std::to_string(this->max_pcm_rate_);
      mdns_txt_item_t txt_items[6] = {
          {"proto", "sdmlink-v1"},
          {"udp", "iso"},
          {"mtu", "1360"},
          {"features", "reconfig,clock-hold,stream-crc"},
          {"dsd", dsd_str.c_str()},
          {"pcm", pcm_str.c_str()},
      };
      // Official IANA Service Name Registry assignment [IANA #1499563]: sdmlink (tcp & udp)
      if (mdns_service_add(nullptr, "_sdmlink", "_tcp", actual_tcp, txt_items, 6) == ESP_OK) {
        (void) mdns_service_add(nullptr, "_sdmlink", "_udp", actual_udp, txt_items, 6);
        this->mdns_registered_ = true;
        ESP_LOGI(TAG, "Registered IANA mDNS services _sdmlink._tcp:%u & _sdmlink._udp:%u",
                 static_cast<unsigned>(actual_tcp), static_cast<unsigned>(actual_udp));
      }
    } else if (!snap.enabled && this->mdns_registered_) {
      (void) mdns_service_remove("_sdmlink", "_tcp");
      (void) mdns_service_remove("_sdmlink", "_udp");
      this->mdns_registered_ = false;
      ESP_LOGI(TAG, "Unpublished IANA mDNS services _sdmlink._tcp & _sdmlink._udp (input locked)");
    }
  }
#endif

  // Fire ESPHome automation triggers on main thread
  if (!this->first_publish_) {
    if (!this->prev_snap_.active && snap.active) {
      ESP_LOGI(TAG, "Stream started: '%s' [%s · %s @ %u Hz] from %s", snap.stream_name.c_str(), snap.transport.c_str(),
               snap.format_name.c_str(), static_cast<unsigned>(snap.sample_rate), snap.client.c_str());
      this->on_stream_start_cb_.call();
    } else if (this->prev_snap_.active && !snap.active) {
      ESP_LOGI(TAG, "Stream stopped");
      this->on_stream_stop_cb_.call();
    }
    if (snap.xruns > this->prev_snap_.xruns) {
      ESP_LOGW(TAG, "Audio buffer underrun (XRUN #%llu)", static_cast<unsigned long long>(snap.xruns));
      this->on_xrun_cb_.call();
    }
  }

  const bool state_changed =
      this->first_publish_ || (snap.enabled != this->prev_snap_.enabled) || (snap.active != this->prev_snap_.active) ||
      (snap.clock_hold != this->prev_snap_.clock_hold) || (snap.is_dsd != this->prev_snap_.is_dsd) ||
      (snap.stream_verified != this->prev_snap_.stream_verified) ||
      (snap.sample_rate != this->prev_snap_.sample_rate) || (snap.stream_name != this->prev_snap_.stream_name) ||
      (snap.format_name != this->prev_snap_.format_name) || (snap.transport != this->prev_snap_.transport) ||
      (snap.client != this->prev_snap_.client) || (snap.stream_crc32 != this->prev_snap_.stream_crc32);

  const bool periodic_due = (now_ms - this->last_periodic_publish_ms_) >= 1000ULL;

  if (state_changed || periodic_due) {
    this->publish_telemetry(snap, this->first_publish_);
    this->prev_snap_ = snap;
    this->first_publish_ = false;
    if (periodic_due) {
      this->last_periodic_publish_ms_ = now_ms;
    }
  }
}

std::string SDMLinkComponent::format_status_string(const TelemetrySnapshot &snap) const {
  if (!snap.enabled) {
    return "locked";
  }
  if (!this->sockets_started_.load(std::memory_order_relaxed)) {
    return "waiting for network";
  }
  char buf[96] = {};
  if (snap.active) {
    const char *mode = snap.transport.empty() ? "tcp" : snap.transport.c_str();
    if (snap.clock_hold) {
      std::snprintf(buf, sizeof(buf), "%s · hold :%u", mode, static_cast<unsigned>(snap.listen_port));
    } else {
      std::snprintf(buf, sizeof(buf), "%s :%u", mode, static_cast<unsigned>(snap.listen_port));
    }
    return std::string(buf);
  }
  std::snprintf(buf, sizeof(buf), "ready :%u (tcp+udp)", static_cast<unsigned>(snap.listen_port));
  return std::string(buf);
}

void SDMLinkComponent::publish_telemetry(const TelemetrySnapshot &snap, bool force_all) {
#ifdef USE_BINARY_SENSOR
  if (this->active_bs_ != nullptr && (force_all || snap.active != this->prev_snap_.active))
    this->active_bs_->publish_state(snap.active);
  if (this->clock_hold_bs_ != nullptr && (force_all || snap.clock_hold != this->prev_snap_.clock_hold))
    this->clock_hold_bs_->publish_state(snap.clock_hold);
  if (this->is_dsd_bs_ != nullptr && (force_all || snap.is_dsd != this->prev_snap_.is_dsd))
    this->is_dsd_bs_->publish_state(snap.is_dsd);
  if (this->stream_verified_bs_ != nullptr && (force_all || snap.stream_verified != this->prev_snap_.stream_verified))
    this->stream_verified_bs_->publish_state(snap.stream_verified);
#endif

#ifdef USE_TEXT_SENSOR
  const std::string status_str = this->format_status_string(snap);
  if (this->status_ts_ != nullptr && (force_all || status_str != this->prev_status_str_)) {
    this->status_ts_->publish_state(status_str);
    this->prev_status_str_ = status_str;
  }
  if (this->stream_name_ts_ != nullptr && (force_all || snap.stream_name != this->prev_snap_.stream_name))
    this->stream_name_ts_->publish_state(snap.stream_name);
  if (this->format_ts_ != nullptr && (force_all || snap.format_name != this->prev_snap_.format_name))
    this->format_ts_->publish_state(snap.format_name.empty() ? "idle" : snap.format_name);
  if (this->transport_ts_ != nullptr && (force_all || snap.transport != this->prev_snap_.transport))
    this->transport_ts_->publish_state(snap.transport.empty() ? "idle" : snap.transport);
  if (this->client_ts_ != nullptr && (force_all || snap.client != this->prev_snap_.client))
    this->client_ts_->publish_state(snap.client);
  if (this->stream_crc32_ts_ != nullptr && (force_all || snap.stream_crc32 != this->prev_snap_.stream_crc32))
    this->stream_crc32_ts_->publish_state(snap.stream_crc32);
#endif

#ifdef USE_SENSOR
  if (this->sample_rate_sensor_ != nullptr && (force_all || snap.sample_rate != this->prev_snap_.sample_rate))
    this->sample_rate_sensor_->publish_state(static_cast<float>(snap.sample_rate));

  const float fill_pct = static_cast<float>(snap.buffer_fill_permille) * 0.1f;
  const float prev_fill_pct = static_cast<float>(this->prev_snap_.buffer_fill_permille) * 0.1f;
  if (this->buffer_fill_sensor_ != nullptr && (force_all || std::fabs(fill_pct - prev_fill_pct) >= 0.5f))
    this->buffer_fill_sensor_->publish_state(fill_pct);

  if (this->packets_sensor_ != nullptr && (force_all || snap.packets != this->prev_snap_.packets))
    this->packets_sensor_->publish_state(static_cast<float>(snap.packets));
  if (this->retransmits_sensor_ != nullptr && (force_all || snap.retransmits != this->prev_snap_.retransmits))
    this->retransmits_sensor_->publish_state(static_cast<float>(snap.retransmits));
  if (this->substituted_sensor_ != nullptr && (force_all || snap.substituted != this->prev_snap_.substituted))
    this->substituted_sensor_->publish_state(static_cast<float>(snap.substituted));
  if (this->crc_errors_sensor_ != nullptr && (force_all || snap.crc_errors != this->prev_snap_.crc_errors))
    this->crc_errors_sensor_->publish_state(static_cast<float>(snap.crc_errors));
  if (this->xruns_sensor_ != nullptr && (force_all || snap.xruns != this->prev_snap_.xruns))
    this->xruns_sensor_->publish_state(static_cast<float>(snap.xruns));
  if (this->segments_sensor_ != nullptr && (force_all || snap.segments != this->prev_snap_.segments))
    this->segments_sensor_->publish_state(static_cast<float>(snap.segments));
#endif
}

void SDMLinkComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "SDM-Link v1 Audio Transport Receiver:");
  ESP_LOGCONFIG(TAG, "  Friendly Name: %s", this->friendly_name_.c_str());
  ESP_LOGCONFIG(TAG, "  Control/TCP Port: %u, Isochronous UDP Port: %u", static_cast<unsigned>(this->tcp_port_),
                static_cast<unsigned>(this->udp_port_ == 0 ? this->tcp_port_ : this->udp_port_));
  ESP_LOGCONFIG(TAG, "  Backend Mode: %s",
                this->backend_mode_ == AudioBackendMode::I2S_DIRECT ? "Direct ESP-IDF I2S DMA" : "ESPHome Speaker");
  if (this->backend_mode_ == AudioBackendMode::I2S_DIRECT) {
    ESP_LOGCONFIG(TAG, "  I2S Port: %d | BCLK: GPIO%d | LRCLK: GPIO%d | DOUT: GPIO%d | MCLK: %s", this->i2s_port_,
                  this->bclk_pin_, this->lrclk_pin_, this->dout_pin_,
                  this->mclk_pin_ >= 0 ? ("GPIO" + std::to_string(this->mclk_pin_)).c_str() : "unused");
    ESP_LOGCONFIG(TAG, "  I2S Slot Width: %u-bit | MCLK Multiple: %ux | Use APLL: %s | Framing Primer: %s",
                  static_cast<unsigned>(this->slot_bit_width_), static_cast<unsigned>(this->mclk_multiple_),
                  YESNO(this->use_apll_), YESNO(this->framing_primer_));
    const char *dsd_str =
        this->dsd_mode_ == DSDMode::DOP ? "DoP (2x PCM)" : (this->dsd_mode_ == DSDMode::NATIVE ? "Native 1-bit" : "Off");
    ESP_LOGCONFIG(TAG, "  Max PCM Rate: %u Hz | DSD Mode: %s", static_cast<unsigned>(this->max_pcm_rate_), dsd_str);
  }
#ifdef USE_ESP32
  const bool ring_psram =
      (this->direct_i2s_sink_ != nullptr)
          ? this->direct_i2s_sink_->ring_using_psram()
          : false;
  ESP_LOGCONFIG(TAG, "  Audio Ring: %u B (%s) | UDP Reorder Slots: %u (%s)",
                static_cast<unsigned>(this->buffer_size_), ring_psram ? "PSRAM" : "SRAM",
                static_cast<unsigned>(this->reorder_slots_), this->server_.reorder_using_psram() ? "PSRAM" : "SRAM");
#endif
  ESP_LOGCONFIG(TAG, "  Discovery: mDNS=%s, UPnP SSDP=%s | Clock-Hold: %u ms", YESNO(this->enable_mdns_),
                YESNO(this->enable_ssdp_), static_cast<unsigned>(this->clock_hold_ms_));
  LOG_PIN("  Mute Pin: ", this->mute_pin_);
  LOG_PIN("  DSD Mode Pin: ", this->dsd_pin_);
}

}  // namespace sdm_link
}  // namespace esphome
