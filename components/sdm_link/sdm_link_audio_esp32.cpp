#include "sdm_link_audio.h"

#ifdef USE_ESP32

#include <algorithm>
#include <driver/gpio.h>
#include <esp_idf_version.h>
#include <soc/soc_caps.h>

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(5, 0, 0)
#error "esphome-sdm-link requires ESP-IDF >= 5.0 (use ESPHome 2024.11+ or framework: type: esp-idf)"
#endif

namespace esphome {
namespace sdm_link {

namespace {

i2s_mclk_multiple_t resolve_mclk_multiple(uint16_t mult, uint32_t hw_rate) {
  if (hw_rate > 192000 && mult >= 256) {
    return I2S_MCLK_MULTIPLE_128;
  }
  switch (mult) {
    case 128:
      return I2S_MCLK_MULTIPLE_128;
    case 384:
      return I2S_MCLK_MULTIPLE_384;
    case 512:
      return I2S_MCLK_MULTIPLE_512;
    case 256:
    default:
      return I2S_MCLK_MULTIPLE_256;
  }
}

i2s_std_slot_config_t make_slot_config(I2SCommFormat fmt, uint8_t hw_slot_bits) {
  const i2s_data_bit_width_t bw = (hw_slot_bits == 16) ? I2S_DATA_BIT_WIDTH_16BIT : I2S_DATA_BIT_WIDTH_32BIT;
  switch (fmt) {
    case I2SCommFormat::STAND_MSB:
      return I2S_STD_MSB_SLOT_DEFAULT_CONFIG(bw, I2S_SLOT_MODE_STEREO);
    case I2SCommFormat::STAND_PCM_SHORT:
      return I2S_STD_PCM_SLOT_DEFAULT_CONFIG(bw, I2S_SLOT_MODE_STEREO);
    case I2SCommFormat::STAND_I2S:
    default:
      return I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(bw, I2S_SLOT_MODE_STEREO);
  }
}

size_t compute_target_bytes(uint32_t sample_rate, size_t wire_frame_bytes, uint32_t target_ms, size_t ring_cap) {
  if (ring_cap == 0)
    return 16384;
  const uint64_t byte_rate = static_cast<uint64_t>(sample_rate) * static_cast<uint64_t>(wire_frame_bytes);
  size_t target = static_cast<size_t>((byte_rate * static_cast<uint64_t>(target_ms)) / 1000ULL);
  const size_t min_target = std::min<size_t>(16384, ring_cap);
  if (target < min_target)
    target = min_target;
  if (target > ring_cap)
    target = ring_cap;
  return target;
}

}  // namespace

// ============================================================================
// DirectI2SAudioSink Implementation
// ============================================================================

DirectI2SAudioSink::~DirectI2SAudioSink() { this->shutdown(); }

bool DirectI2SAudioSink::init(const DirectI2SConfig &cfg) {
  this->shutdown();
  this->cfg_ = cfg;

  if (cfg.bclk_pin < 0 || cfg.lrclk_pin < 0 || cfg.dout_pin < 0)
    return false;

  if (!this->ring_.init(cfg.ring_buffer_bytes, cfg.prefer_psram))
    return false;

  if (this->cfg_.on_mute_changed)
    this->cfg_.on_mute_changed(true);
  if (this->cfg_.on_dsd_changed)
    this->cfg_.on_dsd_changed(false);

  this->task_running_.store(true, std::memory_order_release);
  const BaseType_t audio_core = (portNUM_PROCESSORS > 1) ? 1 : tskNO_AFFINITY;
  const UBaseType_t prio = (configMAX_PRIORITIES > 5) ? (configMAX_PRIORITIES - 3) : (configMAX_PRIORITIES - 1);

  BaseType_t ok = xTaskCreatePinnedToCore(&DirectI2SAudioSink::writer_task_entry, "sdm_i2s_tx", 6144, this, prio,
                                          &this->writer_task_, audio_core);
  if (ok != pdPASS) {
    this->task_running_.store(false, std::memory_order_release);
    this->writer_task_ = nullptr;
    return false;
  }
  return true;
}

void DirectI2SAudioSink::shutdown() {
  this->task_running_.store(false, std::memory_order_release);
  if (this->writer_task_ != nullptr) {
    for (int i = 0; i < 40 && eTaskGetState(this->writer_task_) != eDeleted; ++i) {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    this->writer_task_ = nullptr;
  }

  std::lock_guard<std::mutex> lock(this->hw_mu_);
  this->close_i2s_locked();
}

bool DirectI2SAudioSink::supports(const StreamConfig &cfg) const {
  const size_t bps = wire_bytes_per_sample(cfg.wire_format);
  if (bps == 0 || cfg.channels < 1 || cfg.channels > 2 || cfg.sample_rate < 8000)
    return false;

  const bool fmt_native_dsd = (cfg.wire_format == WIRE_FMT_DSD_U32_BE || cfg.wire_format == WIRE_FMT_DSD_U32_LE);
  if (fmt_native_dsd) {
    if (this->cfg_.dsd_mode == DSDMode::REJECT)
      return false;
    if (this->cfg_.max_dsd_multiplier > 0) {
      const uint32_t max_dsd_fr = (static_cast<uint32_t>(this->cfg_.max_dsd_multiplier) / 64u) * 96000u;
      if (cfg.sample_rate > max_dsd_fr)
        return false;
    }
    if (this->cfg_.dsd_mode == DSDMode::DOP && (cfg.sample_rate * 2u) > this->cfg_.max_pcm_rate) {
      return false;
    }
    return true;
  }

  return cfg.sample_rate <= this->cfg_.max_pcm_rate;
}

bool DirectI2SAudioSink::open_or_reconfig_i2s_locked(uint32_t hw_rate, uint8_t hw_slot_bits) {
  if (this->chan_initialized_ && this->chan_enabled_ && this->current_hw_rate_ == hw_rate &&
      this->current_hw_bits_ == hw_slot_bits) {
    return true;
  }

  i2s_std_clk_config_t clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(hw_rate);
  clk_cfg.mclk_multiple = resolve_mclk_multiple(this->cfg_.mclk_multiple, hw_rate);
#if defined(SOC_I2S_SUPPORTS_APLL) && SOC_I2S_SUPPORTS_APLL
  if (this->cfg_.use_apll && hw_rate <= 192000) {
    clk_cfg.clk_src = I2S_CLK_SRC_APLL;
  }
#endif

  i2s_std_slot_config_t slot_cfg = make_slot_config(this->cfg_.comm_format, hw_slot_bits);

  if (!this->chan_initialized_) {
    using I2SPortId = decltype(i2s_chan_config_t{}.id);
    i2s_chan_config_t chan_cfg =
        I2S_CHANNEL_DEFAULT_CONFIG(static_cast<I2SPortId>(this->cfg_.i2s_port), I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = this->cfg_.dma_desc_num;
    chan_cfg.dma_frame_num = this->cfg_.dma_frame_num;
    chan_cfg.auto_clear = true;

    if (i2s_new_channel(&chan_cfg, &this->tx_chan_, nullptr) != ESP_OK || this->tx_chan_ == nullptr) {
      this->tx_chan_ = nullptr;
      return false;
    }

    i2s_std_config_t std_cfg{};
    std_cfg.clk_cfg = clk_cfg;
    std_cfg.slot_cfg = slot_cfg;
    std_cfg.gpio_cfg.mclk =
        (this->cfg_.mclk_pin >= 0) ? static_cast<gpio_num_t>(this->cfg_.mclk_pin) : I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.bclk = static_cast<gpio_num_t>(this->cfg_.bclk_pin);
    std_cfg.gpio_cfg.ws = static_cast<gpio_num_t>(this->cfg_.lrclk_pin);
    std_cfg.gpio_cfg.dout = static_cast<gpio_num_t>(this->cfg_.dout_pin);
    std_cfg.gpio_cfg.din = I2S_GPIO_UNUSED;
    std_cfg.gpio_cfg.invert_flags = {false, false, false};

    esp_err_t err = i2s_channel_init_std_mode(this->tx_chan_, &std_cfg);
#if defined(SOC_I2S_SUPPORTS_APLL) && SOC_I2S_SUPPORTS_APLL
    if (err != ESP_OK && std_cfg.clk_cfg.clk_src == I2S_CLK_SRC_APLL) {
      std_cfg.clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;
      err = i2s_channel_init_std_mode(this->tx_chan_, &std_cfg);
    }
#endif
    if (err != ESP_OK) {
      i2s_del_channel(this->tx_chan_);
      this->tx_chan_ = nullptr;
      return false;
    }
    this->chan_initialized_ = true;
    this->chan_enabled_ = false;
  } else {
    if (this->chan_enabled_) {
      (void) i2s_channel_disable(this->tx_chan_);
      this->chan_enabled_ = false;
    }
    if (this->current_hw_bits_ != hw_slot_bits) {
      if (i2s_channel_reconfig_std_slot(this->tx_chan_, &slot_cfg) != ESP_OK)
        return false;
    }
    if (this->current_hw_rate_ != hw_rate || this->current_hw_bits_ != hw_slot_bits) {
      esp_err_t err = i2s_channel_reconfig_std_clock(this->tx_chan_, &clk_cfg);
#if defined(SOC_I2S_SUPPORTS_APLL) && SOC_I2S_SUPPORTS_APLL
      if (err != ESP_OK && clk_cfg.clk_src == I2S_CLK_SRC_APLL) {
        clk_cfg.clk_src = I2S_CLK_SRC_DEFAULT;
        err = i2s_channel_reconfig_std_clock(this->tx_chan_, &clk_cfg);
      }
#endif
      if (err != ESP_OK)
        return false;
    }
  }

  if (!this->chan_enabled_) {
    if (i2s_channel_enable(this->tx_chan_) != ESP_OK)
      return false;
    this->chan_enabled_ = true;
  }

  this->current_hw_rate_ = hw_rate;
  this->current_hw_bits_ = hw_slot_bits;
  return true;
}

void DirectI2SAudioSink::write_priming_silence_locked(uint32_t hw_rate, uint8_t hw_bits, bool native_dsd, bool dop,
                                                      uint32_t dur_ms) {
  if (this->tx_chan_ == nullptr || !this->chan_enabled_ || dur_ms == 0)
    return;

  size_t total_frames = (static_cast<size_t>(hw_rate) * static_cast<size_t>(dur_ms)) / 1000u;
  if (total_frames < 64)
    total_frames = 64;
  // Strictly even frame count so 0x05/0xFA DoP marker parity never inverts!
  if ((total_frames & 1u) != 0)
    total_frames++;

  const size_t max_chunk = kBatchFrames & ~size_t(1);
  while (total_frames >= 2) {
    const size_t n = std::min(total_frames, max_chunk);
    const size_t sil_bytes =
        fill_i2s_zero_dc_silence(this->i2s_out_buf_, n, hw_bits, native_dsd, dop, this->dop_phase_);
    size_t bw = 0;
    if (i2s_channel_write(this->tx_chan_, this->i2s_out_buf_, sil_bytes, &bw, pdMS_TO_TICKS(35)) != ESP_OK && bw == 0)
      break;
    total_frames -= n;
  }
}

void DirectI2SAudioSink::close_i2s_locked() {
  if (this->tx_chan_ != nullptr) {
    if (this->chan_enabled_) {
      (void) i2s_channel_disable(this->tx_chan_);
      this->chan_enabled_ = false;
    }
    (void) i2s_del_channel(this->tx_chan_);
    this->tx_chan_ = nullptr;
  }
  this->chan_initialized_ = false;
  this->current_hw_rate_ = 0;
  this->current_hw_bits_ = 0;
}

bool DirectI2SAudioSink::configure_stream(const StreamConfig &cfg, bool &out_gapless) {
  if (!this->supports(cfg))
    return false;

  const bool fmt_native_dsd = (cfg.wire_format == WIRE_FMT_DSD_U32_BE || cfg.wire_format == WIRE_FMT_DSD_U32_LE);
  const bool pack_dop = fmt_native_dsd && (this->cfg_.dsd_mode == DSDMode::DOP);
  const bool hw_native_dsd = fmt_native_dsd && (this->cfg_.dsd_mode == DSDMode::NATIVE);
  const bool hw_dop = cfg.is_dop || pack_dop;

  const uint32_t hw_rate = pack_dop ? (cfg.sample_rate * 2u) : cfg.sample_rate;
  const uint8_t hw_bits =
      (this->cfg_.slot_bit_width == 16 && cfg.wire_format == WIRE_FMT_S16_LE && !hw_dop && !hw_native_dsd) ? 16 : 32;

  std::lock_guard<std::mutex> lock(this->hw_mu_);

  const bool clock_was_live = this->chan_initialized_ && this->chan_enabled_;
  const uint32_t prev_rate = clock_was_live ? this->current_hw_rate_ : 0;
  const bool prev_dsd_or_dop = clock_was_live && (this->hw_is_native_dsd_ || this->hw_is_dop_);
  const bool new_dsd_or_dop = hw_native_dsd || hw_dop;
  const bool mode_changed = (this->hw_is_native_dsd_ != hw_native_dsd) || (this->hw_is_dop_ != hw_dop);
  const bool clock_matches =
      clock_was_live && (this->current_hw_rate_ == hw_rate) && (this->current_hw_bits_ == hw_bits) && !mode_changed;

  if (clock_matches) {
    out_gapless = true;
    if (this->ring_.is_aborted()) {
      this->active_gen_ = this->ring_.claim_generation();
    }
  } else {
    out_gapless = false;
    if (this->cfg_.on_mute_changed) {
      this->cfg_.on_mute_changed(true);
    }
    this->active_gen_ = this->ring_.claim_generation();

    // Cold-start & cross-grid / >=352.8 kHz / DSD base-rate I2S framing primer (sdm-ctl v0.8.8 parity):
    // clocks 20 ms of base-rate (44.1 / 48.0 kHz) 32-bit zero-DC PCM silence so external AKM/ESS DAC
    // MCLK/BCLK dividers & DoP state machines reset cleanly before locking target clock!
    if (this->cfg_.framing_primer && needs_base_rate_i2s_primer(prev_dsd_or_dop, prev_rate, new_dsd_or_dop, hw_rate)) {
      if (this->cfg_.on_dsd_changed) {
        this->cfg_.on_dsd_changed(false);
      }
      const uint32_t base_rate = is_48k_clock_family(hw_rate) ? 48000u : 44100u;
      if (this->open_or_reconfig_i2s_locked(base_rate, 32)) {
        this->dop_phase_ = false;
        this->write_priming_silence_locked(base_rate, 32, false, false, 20);
      }
    }

    if (!this->open_or_reconfig_i2s_locked(hw_rate, hw_bits)) {
      return false;
    }

    if (this->cfg_.on_dsd_changed) {
      this->cfg_.on_dsd_changed(hw_native_dsd);
    }

    // Prime 15 ms of even-frame-aligned clickless zero-DC target silence before unmuting DAC
    this->dop_phase_ = false;
    this->write_priming_silence_locked(hw_rate, hw_bits, hw_native_dsd, hw_dop, 15);
  }

  {
    std::lock_guard<std::mutex> crc_lock(this->crc_mu_);
    this->dma_crc32_ = 0;
    this->dma_committed_bytes_ = 0;
  }

  this->stream_cfg_ = cfg;
  this->pack_to_dop_ = pack_dop;
  this->hw_is_native_dsd_ = hw_native_dsd;
  this->hw_is_dop_ = hw_dop;
  size_t fb = wire_bytes_per_sample(cfg.wire_format) * static_cast<size_t>(cfg.channels);
  if (fb == 0)
    fb = 8;
  this->wire_frame_bytes_.store(fb, std::memory_order_relaxed);
  this->effective_target_bytes_ =
      compute_target_bytes(cfg.sample_rate, fb, this->cfg_.target_buffer_ms, this->ring_.capacity());
  this->silence_pacer_.reset();
  this->stream_active_ = true;
  this->tail_hold_until_us_ = 0;
  this->explicit_clock_hold_.store(false, std::memory_order_release);
  this->had_audio_in_segment_.store(false, std::memory_order_release);
  this->xrun_latched_.store(false, std::memory_order_release);

  if (this->cfg_.on_mute_changed) {
    this->cfg_.on_mute_changed(false);
  }
  return true;
}

void DirectI2SAudioSink::reset_segment_crc() {
  std::lock_guard<std::mutex> lock(this->crc_mu_);
  this->dma_crc32_ = 0;
  this->dma_committed_bytes_ = 0;
}

size_t DirectI2SAudioSink::writable_bytes() const {
  const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
  if (fb == 0)
    return this->ring_.writable_bytes();
  return (this->ring_.writable_bytes() / fb) * fb;
}

size_t DirectI2SAudioSink::write_frames(const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0)
    return 0;
  const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
  if (fb > 0) {
    const size_t avail = (this->ring_.writable_bytes() / fb) * fb;
    if (avail == 0)
      return 0;
    len = (std::min(len, avail) / fb) * fb;
  }
  return this->ring_.write(data, len);
}

void DirectI2SAudioSink::set_clock_hold(bool active) {
  this->explicit_clock_hold_.store(active, std::memory_order_release);
}

void DirectI2SAudioSink::discard_queued() {
  std::lock_guard<std::mutex> lock(this->hw_mu_);
  // Atomically abort current ring generation and quiesce background writer task so no false
  // XRUN or stale-rate silence write can fire between discard_queued() and configure_stream()! (Fix 4)
  this->ring_.abort_generation(this->active_gen_);
  this->stream_active_ = false;
  this->tail_hold_until_us_ = 0;
  this->explicit_clock_hold_.store(false, std::memory_order_release);
  this->had_audio_in_segment_.store(false, std::memory_order_release);
  this->silence_pacer_.reset();
}

void DirectI2SAudioSink::drain_queued(uint32_t timeout_ms) {
  const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
  const size_t min_bytes = fb > 0 ? fb : 1;
  const uint64_t deadline = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
  while (this->ring_.readable_bytes() >= min_bytes && monotonic_micros() < deadline) {
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void DirectI2SAudioSink::stop_stream(bool abort_immediately) {
  if (!abort_immediately) {
    this->drain_queued(150);
  }

  std::lock_guard<std::mutex> lock(this->hw_mu_);
  if (abort_immediately) {
    this->ring_.abort_generation(this->active_gen_);
  }
  this->stream_active_ = false;
  this->explicit_clock_hold_.store(false, std::memory_order_release);
  this->had_audio_in_segment_.store(false, std::memory_order_release);
  this->silence_pacer_.reset();

  const uint32_t hold_ms =
      this->stream_cfg_.clock_hold_ms > 0 ? this->stream_cfg_.clock_hold_ms : this->cfg_.tail_clock_hold_ms;
  if (!abort_immediately && hold_ms > 0 && this->chan_enabled_) {
    this->tail_hold_until_us_ = monotonic_micros() + static_cast<uint64_t>(hold_ms) * 1000ULL;
  } else {
    this->tail_hold_until_us_ = 0;
    if (this->cfg_.on_mute_changed) {
      this->cfg_.on_mute_changed(true);
    }
    if (this->tx_chan_ != nullptr && this->chan_enabled_) {
      (void) i2s_channel_disable(this->tx_chan_);
      this->chan_enabled_ = false;
    }
    this->current_hw_rate_ = 0;
    this->hw_is_native_dsd_ = false;
    this->hw_is_dop_ = false;
  }
}

uint16_t DirectI2SAudioSink::buffer_fill_permille(bool &out_xrun_since_last) {
  out_xrun_since_last = this->xrun_latched_.exchange(false, std::memory_order_relaxed);
  return compute_buffer_fill_permille(this->ring_.readable_bytes(), this->effective_target_bytes_,
                                      this->ring_.capacity());
}

bool DirectI2SAudioSink::verify_and_reset_stream_crc(uint32_t expected_crc, uint64_t expected_bytes,
                                                     uint64_t substituted, uint32_t timeout_ms,
                                                     uint32_t &out_dma_crc) {
  const uint64_t deadline = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
  while (monotonic_micros() < deadline) {
    uint64_t committed = 0;
    {
      std::lock_guard<std::mutex> lock(this->crc_mu_);
      committed = this->dma_committed_bytes_;
    }
    if (committed >= expected_bytes && this->ring_.readable_bytes() == 0)
      break;
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  std::lock_guard<std::mutex> lock(this->crc_mu_);
  out_dma_crc = this->dma_crc32_;
  const bool matched = (this->dma_crc32_ == expected_crc) && (substituted == 0) &&
                       (expected_bytes == 0 || this->dma_committed_bytes_ == expected_bytes);
  this->dma_crc32_ = 0;
  this->dma_committed_bytes_ = 0;
  return matched;
}

void DirectI2SAudioSink::writer_task_entry(void *arg) {
  static_cast<DirectI2SAudioSink *>(arg)->writer_task_loop();
  vTaskDelete(nullptr);
}

void DirectI2SAudioSink::writer_task_loop() {
  while (this->task_running_.load(std::memory_order_acquire)) {
    bool did_work = false;

    {
      std::unique_lock<std::mutex> lock(this->hw_mu_);
      if (this->chan_enabled_ && this->tx_chan_ != nullptr) {
        const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
        const size_t frame_stride = fb > 0 ? fb : 8;
        const size_t max_read = std::min<size_t>(sizeof(this->wire_batch_buf_), kBatchFrames * frame_stride);
        const size_t avail = (this->ring_.readable_bytes() / frame_stride) * frame_stride;

        if (avail > 0) {
          const size_t to_read = std::min(avail, max_read);
          const size_t got = this->ring_.read_gen(this->active_gen_, this->wire_batch_buf_, to_read);
          const size_t frames = got / frame_stride;

          if (frames > 0) {
            this->silence_pacer_.reset();
            this->had_audio_in_segment_.store(true, std::memory_order_relaxed);
            {
              std::lock_guard<std::mutex> crc_lock(this->crc_mu_);
              this->dma_crc32_ = crc32_ieee_update(this->dma_crc32_, this->wire_batch_buf_, frames * frame_stride);
              this->dma_committed_bytes_ += static_cast<uint64_t>(frames * frame_stride);
            }

            const size_t out_bytes = unpack_wire_frames_to_i2s(
                this->wire_batch_buf_, frames, this->stream_cfg_.wire_format, this->stream_cfg_.channels,
                this->current_hw_bits_, this->pack_to_dop_, this->dop_phase_, this->i2s_out_buf_);

            size_t total_written = 0;
            while (total_written < out_bytes && this->task_running_.load(std::memory_order_relaxed)) {
              size_t bw = 0;
              const esp_err_t err = i2s_channel_write(this->tx_chan_, this->i2s_out_buf_ + total_written,
                                                      out_bytes - total_written, &bw, pdMS_TO_TICKS(25));
              total_written += bw;
              if (err != ESP_OK && bw == 0)
                break;
            }
            did_work = true;
          }
        } else {
          const uint64_t now_us = monotonic_micros();
          const bool in_explicit_hold = this->explicit_clock_hold_.load(std::memory_order_acquire);
          const bool in_tail_hold =
              (!this->stream_active_ && this->tail_hold_until_us_ > 0 && now_us < this->tail_hold_until_us_);

          if (this->stream_active_ && !in_explicit_hold &&
              this->had_audio_in_segment_.exchange(false, std::memory_order_acq_rel)) {
            this->xrun_latched_.store(true, std::memory_order_release);
            this->total_xruns_.fetch_add(1, std::memory_order_relaxed);
          }

          if (in_explicit_hold || in_tail_hold || this->stream_active_) {
            // Enforce ~175 ms Clock-Hold silence ceiling (sdm-ctl v0.8.8 Fix 5) so oversized DMA pools
            // never pre-fill hundreds of milliseconds of dead silence ahead of real-time!
            if (this->silence_pacer_.can_inject(now_us)) {
              size_t sil_frames = (this->current_hw_rate_ / 100u);  // ~10 ms slice
              if (sil_frames < 32)
                sil_frames = 32;
              if (sil_frames > kBatchFrames)
                sil_frames = kBatchFrames;
              sil_frames = (sil_frames + 1u) & ~size_t(1);  // Even frame count preserves 0x05/0xFA DoP parity
              if (sil_frames > kBatchFrames)
                sil_frames = kBatchFrames & ~size_t(1);

              const size_t sil_bytes =
                  fill_i2s_zero_dc_silence(this->i2s_out_buf_, sil_frames, this->current_hw_bits_,
                                           this->hw_is_native_dsd_, this->hw_is_dop_, this->dop_phase_);
              size_t bw = 0;
              (void) i2s_channel_write(this->tx_chan_, this->i2s_out_buf_, sil_bytes, &bw, pdMS_TO_TICKS(20));
              const size_t hw_frame_bytes = (this->current_hw_bits_ == 16) ? 4u : 8u;
              const size_t written_frames = bw / hw_frame_bytes;
              if (this->hw_is_dop_ && (((sil_frames - written_frames) & 1u) != 0)) {
                this->dop_phase_ = !this->dop_phase_;  // Reconcile DoP parity on partial DMA write
              }
              this->silence_pacer_.record_injected_frames(now_us, written_frames, this->current_hw_rate_);
              did_work = written_frames > 0;
            }
          } else if (!this->stream_active_ && this->tail_hold_until_us_ > 0 && now_us >= this->tail_hold_until_us_) {
            this->tail_hold_until_us_ = 0;
            this->silence_pacer_.reset();
            if (this->cfg_.on_mute_changed) {
              this->cfg_.on_mute_changed(true);
            }
            (void) i2s_channel_disable(this->tx_chan_);
            this->chan_enabled_ = false;
            this->current_hw_rate_ = 0;
            this->hw_is_native_dsd_ = false;
            this->hw_is_dop_ = false;
          }
        }
      }
    }

    if (!did_work) {
      vTaskDelay(pdMS_TO_TICKS(3));
    }
  }
}

#ifdef USE_SDM_LINK_SPEAKER

// ============================================================================
// ESPHomeSpeakerAudioSink Implementation (`mode: speaker`)
// ============================================================================

ESPHomeSpeakerAudioSink::~ESPHomeSpeakerAudioSink() { this->shutdown(); }

bool ESPHomeSpeakerAudioSink::init(speaker::Speaker *spk, size_t ring_bytes, uint32_t target_buffer_ms,
                                   bool prefer_psram, uint32_t max_pcm_rate) {
  this->shutdown();
  if (spk == nullptr)
    return false;
  this->speaker_ = spk;
  this->target_buffer_ms_ = target_buffer_ms;
  this->max_pcm_rate_ = max_pcm_rate;

  if (!this->ring_.init(ring_bytes, prefer_psram))
    return false;

  this->task_running_.store(true, std::memory_order_release);
  const BaseType_t audio_core = (portNUM_PROCESSORS > 1) ? 1 : tskNO_AFFINITY;
  const UBaseType_t prio = (configMAX_PRIORITIES > 5) ? (configMAX_PRIORITIES - 4) : (configMAX_PRIORITIES - 1);
  if (xTaskCreatePinnedToCore(&ESPHomeSpeakerAudioSink::feeder_task_entry, "sdm_spk_tx", 5120, this, prio,
                              &this->feeder_task_, audio_core) != pdPASS) {
    this->task_running_.store(false, std::memory_order_release);
    this->feeder_task_ = nullptr;
    return false;
  }
  return true;
}

void ESPHomeSpeakerAudioSink::shutdown() {
  this->task_running_.store(false, std::memory_order_release);
  if (this->feeder_task_ != nullptr) {
    for (int i = 0; i < 40 && eTaskGetState(this->feeder_task_) != eDeleted; ++i) {
      vTaskDelay(pdMS_TO_TICKS(5));
    }
    this->feeder_task_ = nullptr;
  }
}

bool ESPHomeSpeakerAudioSink::supports(const StreamConfig &cfg) const {
  if (cfg.wire_format != WIRE_FMT_S16_LE && cfg.wire_format != WIRE_FMT_S24_3LE && cfg.wire_format != WIRE_FMT_S32_LE)
    return false;
  if (cfg.is_dsd || cfg.channels < 1 || cfg.channels > 2)
    return false;
  return cfg.sample_rate >= 8000 && cfg.sample_rate <= this->max_pcm_rate_;
}

bool ESPHomeSpeakerAudioSink::configure_stream(const StreamConfig &cfg, bool &out_gapless) {
  if (!this->supports(cfg))
    return false;

  std::lock_guard<std::mutex> lock(this->mu_);
  if (this->active_ && this->stream_cfg_.matches_hardware(cfg)) {
    out_gapless = true;
    if (this->ring_.is_aborted()) {
      this->active_gen_ = this->ring_.claim_generation();
    }
    return true;
  }

  out_gapless = false;
  this->active_gen_ = this->ring_.claim_generation();
  this->pending_len_ = 0;
  this->pending_off_ = 0;
  this->pending_is_silence_ = false;
  this->dop_phase_ = false;
  this->silence_pacer_.reset();
  this->explicit_clock_hold_.store(false, std::memory_order_release);
  {
    std::lock_guard<std::mutex> crc_lock(this->crc_mu_);
    this->dma_crc32_ = 0;
    this->dma_committed_bytes_ = 0;
  }
  this->stream_cfg_ = cfg;
  const size_t fb = wire_bytes_per_sample(cfg.wire_format) * static_cast<size_t>(cfg.channels);
  this->wire_frame_bytes_.store(fb > 0 ? fb : 4, std::memory_order_relaxed);
  this->effective_target_bytes_ =
      compute_target_bytes(cfg.sample_rate, fb > 0 ? fb : 4, this->target_buffer_ms_, this->ring_.capacity());

  const uint8_t bits = static_cast<uint8_t>(wire_bytes_per_sample(cfg.wire_format) * 8u);
  detail::speaker_set_info_compat(this->speaker_, bits, static_cast<uint8_t>(cfg.channels), cfg.sample_rate, 0);
  this->speaker_->start();
  this->active_ = true;
  return true;
}

void ESPHomeSpeakerAudioSink::reset_segment_crc() {
  std::lock_guard<std::mutex> lock(this->crc_mu_);
  this->dma_crc32_ = 0;
  this->dma_committed_bytes_ = 0;
}

size_t ESPHomeSpeakerAudioSink::writable_bytes() const {
  const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
  if (fb == 0)
    return this->ring_.writable_bytes();
  return (this->ring_.writable_bytes() / fb) * fb;
}

size_t ESPHomeSpeakerAudioSink::write_frames(const uint8_t *data, size_t len) {
  const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
  const size_t stride = fb > 0 ? fb : 4;
  const size_t avail = (this->ring_.writable_bytes() / stride) * stride;
  if (avail == 0)
    return 0;
  len = (std::min(len, avail) / stride) * stride;
  return this->ring_.write(data, len);
}

void ESPHomeSpeakerAudioSink::set_clock_hold(bool active) {
  this->explicit_clock_hold_.store(active, std::memory_order_release);
}

void ESPHomeSpeakerAudioSink::discard_queued() {
  std::lock_guard<std::mutex> lock(this->mu_);
  this->ring_.abort_generation(this->active_gen_);
  this->active_ = false;
  this->explicit_clock_hold_.store(false, std::memory_order_release);
  this->pending_len_ = 0;
  this->pending_off_ = 0;
  this->pending_is_silence_ = false;
  this->silence_pacer_.reset();
}

void ESPHomeSpeakerAudioSink::drain_queued(uint32_t timeout_ms) {
  const uint64_t deadline = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
  while ((this->ring_.readable_bytes() > 0 || (this->pending_len_ > 0 && !this->pending_is_silence_)) &&
         monotonic_micros() < deadline) {
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

void ESPHomeSpeakerAudioSink::stop_stream(bool abort_immediately) {
  if (!abort_immediately)
    this->drain_queued(150);
  std::lock_guard<std::mutex> lock(this->mu_);
  if (abort_immediately) {
    this->ring_.abort_generation(this->active_gen_);
    this->pending_len_ = 0;
    this->pending_off_ = 0;
    this->pending_is_silence_ = false;
  }
  this->active_ = false;
  this->explicit_clock_hold_.store(false, std::memory_order_release);
  this->silence_pacer_.reset();
  if (this->speaker_ != nullptr) {
    this->speaker_->finish();
  }
}

uint16_t ESPHomeSpeakerAudioSink::buffer_fill_permille(bool &out_xrun_since_last) {
  out_xrun_since_last = this->xrun_latched_.exchange(false, std::memory_order_relaxed);
  return compute_buffer_fill_permille(this->ring_.readable_bytes(), this->effective_target_bytes_,
                                      this->ring_.capacity());
}

bool ESPHomeSpeakerAudioSink::verify_and_reset_stream_crc(uint32_t expected_crc, uint64_t expected_bytes,
                                                          uint64_t substituted, uint32_t timeout_ms,
                                                          uint32_t &out_dma_crc) {
  const uint64_t deadline = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
  while (monotonic_micros() < deadline) {
    uint64_t committed = 0;
    {
      std::lock_guard<std::mutex> lock(this->crc_mu_);
      committed = this->dma_committed_bytes_;
    }
    if (committed >= expected_bytes && this->ring_.readable_bytes() == 0 && this->pending_len_ == 0)
      break;
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  std::lock_guard<std::mutex> lock(this->crc_mu_);
  out_dma_crc = this->dma_crc32_;
  const bool matched = (this->dma_crc32_ == expected_crc) && (substituted == 0) &&
                       (expected_bytes == 0 || this->dma_committed_bytes_ == expected_bytes);
  this->dma_crc32_ = 0;
  this->dma_committed_bytes_ = 0;
  return matched;
}

void ESPHomeSpeakerAudioSink::feeder_task_entry(void *arg) {
  static_cast<ESPHomeSpeakerAudioSink *>(arg)->feeder_task_loop();
  vTaskDelete(nullptr);
}

void ESPHomeSpeakerAudioSink::feeder_task_loop() {
  while (this->task_running_.load(std::memory_order_acquire)) {
    bool did_work = false;
    {
      std::lock_guard<std::mutex> lock(this->mu_);
      if (this->active_ && this->speaker_ != nullptr) {
        const size_t fb = this->wire_frame_bytes_.load(std::memory_order_relaxed);
        const size_t stride = fb > 0 ? fb : 4;
        const size_t max_chunk = (sizeof(this->feed_buf_) / stride) * stride;

        // If real audio arrives while a synthetic Clock-Hold silence slice is partially queued,
        // drop any frame-aligned unwritten silence tail so real audio resumes with minimal latency.
        if (this->pending_is_silence_ && this->ring_.readable_bytes() >= stride &&
            (this->pending_off_ % stride) == 0) {
          this->pending_len_ = 0;
          this->pending_off_ = 0;
          this->pending_is_silence_ = false;
        }

        if (this->pending_len_ == 0) {
          const size_t got = this->ring_.read_gen(this->active_gen_, this->feed_buf_, max_chunk);
          if (got > 0) {
            this->pending_len_ = got;
            this->pending_off_ = 0;
            this->pending_is_silence_ = false;
            this->silence_pacer_.reset();
            std::lock_guard<std::mutex> crc_lock(this->crc_mu_);
            this->dma_crc32_ = crc32_ieee_update(this->dma_crc32_, this->feed_buf_, got);
            this->dma_committed_bytes_ += got;
          } else if (this->explicit_clock_hold_.load(std::memory_order_acquire)) {
            // Bounded "SDMH" Clock-Hold silence for ESPHome speaker pipeline (<= 175 ms ceiling, Fix 5)
            const uint64_t now_us = monotonic_micros();
            if (this->silence_pacer_.can_inject(now_us)) {
              const size_t max_frames = (max_chunk / stride) & ~size_t(1);
              size_t sil_frames = (this->stream_cfg_.sample_rate / 100u);  // ~10 ms slice
              if (sil_frames < 16)
                sil_frames = 16;
              sil_frames = (sil_frames + 1u) & ~size_t(1);
              if (max_frames >= 2 && sil_frames > max_frames)
                sil_frames = max_frames;
              if (sil_frames >= 2) {
                this->pending_len_ = fill_wire_zero_dc_silence(
                    this->feed_buf_, sil_frames, this->stream_cfg_.wire_format, this->stream_cfg_.channels,
                    this->stream_cfg_.is_dsd, this->stream_cfg_.is_dop, this->dop_phase_);
                this->pending_off_ = 0;
                this->pending_is_silence_ = true;
              }
            }
          }
        }
        if (this->pending_len_ > 0) {
          const size_t rem = this->pending_len_ - this->pending_off_;
          const size_t consumed =
              detail::speaker_play_compat(this->speaker_, this->feed_buf_ + this->pending_off_, rem, 0);
          if (this->pending_is_silence_ && consumed > 0) {
            this->silence_pacer_.record_injected_frames(monotonic_micros(), consumed / stride,
                                                        this->stream_cfg_.sample_rate);
          }
          this->pending_off_ += consumed;
          if (this->pending_off_ >= this->pending_len_) {
            this->pending_len_ = 0;
            this->pending_off_ = 0;
            this->pending_is_silence_ = false;
          }
          did_work = consumed > 0;
        }
      }
    }
    if (!did_work) {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
}

#endif  // USE_SDM_LINK_SPEAKER
}  // namespace sdm_link
}  // namespace esphome

#endif  // USE_ESP32
