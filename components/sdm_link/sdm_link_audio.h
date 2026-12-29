#pragma once

#if __has_include("esphome/core/defines.h")
#include "esphome/core/defines.h"
#endif

#include "sdm_link_protocol.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <type_traits>
#include <utility>

#ifdef USE_ESP32
#include <driver/i2s_std.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#if defined(USE_ESP32) && defined(USE_SDM_LINK_SPEAKER)
#if __has_include("esphome/components/audio/audio.h")
#include "esphome/components/audio/audio.h"
#define USE_SDM_LINK_AUDIO_STREAM_INFO 1
#endif
#include "esphome/components/speaker/speaker.h"
#endif

namespace esphome {
namespace sdm_link {

enum class I2SCommFormat : uint8_t {
  STAND_I2S = 0,        // Standard Philips I2S (1-bit WS delay)
  STAND_MSB = 1,        // MSB / Left-Justified
  STAND_PCM_SHORT = 2,  // PCM ShortSync
};

// ============================================================================
// Portable Clock-Grid, Framing Primer & Buffer Fill Helpers (sdm-ctl v0.8.8)
// ============================================================================

inline bool is_48k_clock_family(uint32_t rate) {
  return rate > 0 && (rate % 48000u == 0) && (rate % 44100u != 0);
}

// Determines whether external AKM/ESS I2S MCLK/BCLK dividers & DoP state machines
// should be primed with 20 ms of base-rate (44.1 / 48.0 kHz) S32_LE zero-DC silence
// before opening target rate (synced with sdm-ctl v0.8.7 needsBaseRatePCMPrimer):
//   1. Cold start (prev_rate == 0) into >= 352.8 kHz PCM or into DSD / DoP.
//   2. Transitioning from DSD / DoP into >= 176.4 kHz PCM.
//   3. Any rate change entering >= 352.8 kHz high-speed NOS PCM.
//   4. Crossing 44.1k <-> 48k crystal clock families when either side uses DSD/DoP or >= 176.4 kHz.
inline bool needs_base_rate_i2s_primer(bool prev_dsd_or_dop, uint32_t prev_rate, bool new_dsd_or_dop,
                                       uint32_t hw_rate) {
  if (hw_rate == 0)
    return false;
  if (prev_rate == 0) {
    return new_dsd_or_dop || (!new_dsd_or_dop && hw_rate >= 352800u);
  }
  if (prev_dsd_or_dop && !new_dsd_or_dop && hw_rate >= 176400u) {
    return true;
  }
  if (!new_dsd_or_dop && hw_rate >= 352800u && prev_rate != hw_rate) {
    return true;
  }
  if (is_48k_clock_family(prev_rate) != is_48k_clock_family(hw_rate)) {
    if (new_dsd_or_dop || prev_dsd_or_dop || hw_rate >= 176400u || prev_rate >= 176400u) {
      return true;
    }
  }
  return false;
}

// Maps ring occupancy onto 0..1000‰:
// - Linear 0..850‰ across 0..0.85 * target_bytes (so 60% of target_buffer_ms == exact 600‰ PI-PLL setpoint).
// - Smooth burst headroom 850..1000‰ across 0.85 * target_bytes .. ring_capacity when large PSRAM rings absorb bursts.
inline uint16_t compute_buffer_fill_permille(size_t readable_bytes, size_t target_bytes, size_t ring_capacity) {
  if (target_bytes == 0 || readable_bytes == 0)
    return 0;
  const uint64_t linear_p = (static_cast<uint64_t>(readable_bytes) * 1000ULL) / static_cast<uint64_t>(target_bytes);
  if (ring_capacity <= target_bytes || linear_p <= 850ULL) {
    return static_cast<uint16_t>(std::min<uint64_t>(1000ULL, linear_p));
  }
  const size_t knee_bytes = (target_bytes * 85u) / 100u;
  if (readable_bytes >= ring_capacity || ring_capacity <= knee_bytes)
    return 1000;
  const uint64_t extra =
      (static_cast<uint64_t>(readable_bytes - knee_bytes) * 150ULL) / static_cast<uint64_t>(ring_capacity - knee_bytes);
  return static_cast<uint16_t>(std::min<uint64_t>(1000ULL, 850ULL + extra));
}

// ============================================================================
// Portable Bit-Exact Wire -> Stereo I2S Unpackers & Zero-DC Silence Generators
// ============================================================================

inline size_t unpack_wire_frames_to_i2s(const uint8_t *src, size_t num_frames, uint16_t wire_fmt, uint16_t channels,
                                        uint8_t slot_bits, bool pack_native_dsd_to_dop, bool &dop_phase, uint8_t *dst) {
  if (num_frames == 0 || src == nullptr || dst == nullptr)
    return 0;

  if (pack_native_dsd_to_dop && (wire_fmt == WIRE_FMT_DSD_U32_BE || wire_fmt == WIRE_FMT_DSD_U32_LE)) {
    uint8_t *out = dst;
    const size_t ch_stride = (channels >= 2) ? 4 : 0;
    const size_t frame_stride = 4 * static_cast<size_t>(channels);

    for (size_t f = 0; f < num_frames; ++f) {
      const uint8_t *in_l = src + f * frame_stride;
      const uint8_t *in_r = in_l + ch_stride;

      uint8_t l0, l1, l2, l3, r0, r1, r2, r3;
      if (wire_fmt == WIRE_FMT_DSD_U32_BE) {
        l0 = in_l[0];
        l1 = in_l[1];
        l2 = in_l[2];
        l3 = in_l[3];
        r0 = in_r[0];
        r1 = in_r[1];
        r2 = in_r[2];
        r3 = in_r[3];
      } else {
        l0 = in_l[3];
        l1 = in_l[2];
        l2 = in_l[1];
        l3 = in_l[0];
        r0 = in_r[3];
        r1 = in_r[2];
        r2 = in_r[1];
        r3 = in_r[0];
      }

      const uint8_t m0 = dop_phase ? 0xFAu : 0x05u;
      dop_phase = !dop_phase;
      out[0] = 0x00;
      out[1] = l1;
      out[2] = l0;
      out[3] = m0;
      out[4] = 0x00;
      out[5] = r1;
      out[6] = r0;
      out[7] = m0;

      const uint8_t m1 = dop_phase ? 0xFAu : 0x05u;
      dop_phase = !dop_phase;
      out[8] = 0x00;
      out[9] = l3;
      out[10] = l2;
      out[11] = m1;
      out[12] = 0x00;
      out[13] = r3;
      out[14] = r2;
      out[15] = m1;
      out += 16;
    }
    return num_frames * 16;
  }

  if (slot_bits == 16 && wire_fmt == WIRE_FMT_S16_LE) {
    if (channels == 2) {
      const size_t bytes = num_frames * 4;
      std::memcpy(dst, src, bytes);
      return bytes;
    }
    uint8_t *out = dst;
    for (size_t f = 0; f < num_frames; ++f) {
      const uint8_t b0 = src[f * 2];
      const uint8_t b1 = src[f * 2 + 1];
      out[0] = b0;
      out[1] = b1;
      out[2] = b0;
      out[3] = b1;
      out += 4;
    }
    return num_frames * 4;
  }

  switch (wire_fmt) {
    case WIRE_FMT_S32_LE:
    case WIRE_FMT_DSD_U32_LE: {
      if (channels == 2) {
        const size_t bytes = num_frames * 8;
        std::memcpy(dst, src, bytes);
        return bytes;
      }
      uint8_t *out = dst;
      const size_t stride = 4 * static_cast<size_t>(channels);
      for (size_t f = 0; f < num_frames; ++f) {
        const uint8_t *s = src + f * stride;
        std::memcpy(out, s, 4);
        std::memcpy(out + 4, (channels >= 2) ? (s + 4) : s, 4);
        out += 8;
      }
      return num_frames * 8;
    }

    case WIRE_FMT_DSD_U32_BE: {
      uint8_t *out = dst;
      const size_t stride = 4 * static_cast<size_t>(channels);
      for (size_t f = 0; f < num_frames; ++f) {
        const uint8_t *l = src + f * stride;
        const uint8_t *r = (channels >= 2) ? (l + 4) : l;
        out[0] = l[3];
        out[1] = l[2];
        out[2] = l[1];
        out[3] = l[0];
        out[4] = r[3];
        out[5] = r[2];
        out[6] = r[1];
        out[7] = r[0];
        out += 8;
      }
      return num_frames * 8;
    }

    case WIRE_FMT_S24_3LE: {
      uint8_t *out = dst;
      const size_t stride = 3 * static_cast<size_t>(channels);
      for (size_t f = 0; f < num_frames; ++f) {
        const uint8_t *l = src + f * stride;
        const uint8_t *r = (channels >= 2) ? (l + 3) : l;
        out[0] = 0x00;
        out[1] = l[0];
        out[2] = l[1];
        out[3] = l[2];
        out[4] = 0x00;
        out[5] = r[0];
        out[6] = r[1];
        out[7] = r[2];
        out += 8;
      }
      return num_frames * 8;
    }

    case WIRE_FMT_S16_LE: {
      uint8_t *out = dst;
      const size_t stride = 2 * static_cast<size_t>(channels);
      for (size_t f = 0; f < num_frames; ++f) {
        const uint8_t *l = src + f * stride;
        const uint8_t *r = (channels >= 2) ? (l + 2) : l;
        out[0] = 0x00;
        out[1] = 0x00;
        out[2] = l[0];
        out[3] = l[1];
        out[4] = 0x00;
        out[5] = 0x00;
        out[6] = r[0];
        out[7] = r[1];
        out += 8;
      }
      return num_frames * 8;
    }

    default:
      return 0;
  }
}

// Generates `num_hw_frames` of clickless zero-DC hardware I2S silence.
// When `is_dop == true`, `num_hw_frames` should be even so 0x05/0xFA DoP marker parity is preserved!
inline size_t fill_i2s_zero_dc_silence(uint8_t *dst, size_t num_hw_frames, uint8_t slot_bits, bool is_native_dsd,
                                       bool is_dop, bool &dop_phase) {
  const size_t frame_bytes = (slot_bits == 16) ? 4 : 8;
  const size_t total_bytes = num_hw_frames * frame_bytes;
  if (is_dop && slot_bits == 32) {
    uint8_t *out = dst;
    for (size_t f = 0; f < num_hw_frames; ++f) {
      const uint8_t marker = dop_phase ? 0xFAu : 0x05u;
      dop_phase = !dop_phase;
      out[0] = 0x00;
      out[1] = 0x69;
      out[2] = 0x69;
      out[3] = marker;
      out[4] = 0x00;
      out[5] = 0x69;
      out[6] = 0x69;
      out[7] = marker;
      out += 8;
    }
    return total_bytes;
  }
  std::memset(dst, is_native_dsd ? 0x69 : 0x00, total_bytes);
  return total_bytes;
}

// Generates `num_frames` of wire-format clickless zero-DC silence (PCM 0x00, Native DSD 0x69,
// or FlagDoP S32_LE alternating 0x05696900 / 0xFA696900).
inline size_t fill_wire_zero_dc_silence(uint8_t *dst, size_t num_frames, uint16_t wire_fmt, uint16_t channels,
                                        bool is_dsd, bool is_dop, bool &dop_phase) {
  const size_t bps = wire_bytes_per_sample(wire_fmt);
  const size_t frame_bytes = (bps > 0 ? bps : 4) * static_cast<size_t>(channels > 0 ? channels : 2);
  const size_t total_bytes = num_frames * frame_bytes;
  if (is_dop && wire_fmt == WIRE_FMT_S32_LE && channels > 0) {
    uint8_t *out = dst;
    for (size_t f = 0; f < num_frames; ++f) {
      const uint8_t marker = dop_phase ? 0xFAu : 0x05u;
      dop_phase = !dop_phase;
      for (uint16_t ch = 0; ch < channels; ++ch) {
        out[0] = 0x00;
        out[1] = 0x69;
        out[2] = 0x69;
        out[3] = marker;
        out += 4;
      }
    }
    return total_bytes;
  }
  const bool native_dsd = is_dsd || wire_fmt == WIRE_FMT_DSD_U32_BE || wire_fmt == WIRE_FMT_DSD_U32_LE;
  std::memset(dst, native_dsd ? 0x69 : 0x00, total_bytes);
  return total_bytes;
}

// ============================================================================
// Clock-Hold Zero-DC Silence Ceiling & Pacer (sdm-ctl v0.8.8 Fix 5 Parity)
// Caps buffered synthetic Clock-Hold ("SDMH") silence at <= 175 ms (7 x 25 ms)
// so downstream DMA / Speaker / pipe buffers never bloat with dead silence.
// ============================================================================
static constexpr uint32_t kMaxClockHoldSilenceMs = 175;
static constexpr uint64_t kMaxClockHoldSilenceLeadUs = 175000ULL;

inline size_t clock_hold_silence_chunk_bytes(uint32_t sample_rate, size_t frame_bytes) {
  if (frame_bytes == 0)
    frame_bytes = 8;
  size_t frames = static_cast<size_t>(sample_rate / 40u);  // 25 ms slice
  if (frames < 64)
    frames = 64;
  if ((frames & 1u) != 0)
    frames++;  // Even frame count preserves 0x05/0xFA DoP parity
  return frames * frame_bytes;
}

inline size_t max_clock_hold_buffered_bytes(uint32_t sample_rate, size_t frame_bytes) {
  return clock_hold_silence_chunk_bytes(sample_rate, frame_bytes) * 7u;  // ~175 ms ceiling (7 x 25 ms)
}

struct ClockHoldPacer {
  uint64_t cursor_us{0};

  void reset() { this->cursor_us = 0; }

  uint64_t lead_us(uint64_t now_us) const {
    return (this->cursor_us > now_us) ? (this->cursor_us - now_us) : 0ULL;
  }

  bool can_inject(uint64_t now_us, size_t downstream_buffered_bytes = 0, size_t max_hold_bytes = 0) const {
    if (max_hold_bytes > 0 && downstream_buffered_bytes >= max_hold_bytes) {
      return false;
    }
    return this->lead_us(now_us) < kMaxClockHoldSilenceLeadUs;
  }

  // Advance pacer cursor by `frames` at `sample_rate` (with 2% fast-crystal tolerance so
  // non-APLL integer dividers like ESP32-C6 @ 44.1 kHz never underrun during long holds).
  void record_injected_frames(uint64_t now_us, size_t frames, uint32_t sample_rate) {
    if (frames == 0 || sample_rate == 0)
      return;
    if (this->cursor_us < now_us) {
      this->cursor_us = now_us;
    }
    uint64_t dur_us = (static_cast<uint64_t>(frames) * 980000ULL) / static_cast<uint64_t>(sample_rate);
    if (dur_us == 0)
      dur_us = 1;
    this->cursor_us += dur_us;
  }
};

// Validates whether a stream can be safely forwarded through ESPHome's non-bit-perfect `speaker:`
// pipeline (`mixer` / `resampler` / software volume). Both Native DSD (`is_dsd`) and DSD-over-PCM
// (`is_dop` 0x05/0xFA markers inside S32_LE) MUST be rejected so software gain/resampling never
// turns DoP frames into loud white noise.
inline bool speaker_pipeline_supports_stream(const StreamConfig &cfg, uint32_t max_pcm_rate) {
  if (cfg.wire_format != WIRE_FMT_S16_LE && cfg.wire_format != WIRE_FMT_S24_3LE && cfg.wire_format != WIRE_FMT_S32_LE)
    return false;
  if (cfg.is_dsd || cfg.is_dop || cfg.channels < 1 || cfg.channels > 2)
    return false;
  return cfg.sample_rate >= 8000 && cfg.sample_rate <= max_pcm_rate;
}

#ifdef USE_ESP32

// ============================================================================
// Backend 1: Direct ESP-IDF 5.x / 6.x I2S Standard DMA Sink (`driver/i2s_std.h`)
// ============================================================================
struct DirectI2SConfig {
  int i2s_port{0};
  int bclk_pin{-1};
  int lrclk_pin{-1};
  int dout_pin{-1};
  int mclk_pin{-1};  // -1 if unused
  I2SCommFormat comm_format{I2SCommFormat::STAND_I2S};
  uint8_t slot_bit_width{32};     // 32 (default) or 16
  uint16_t mclk_multiple{256};    // 128, 256, 384, 512
  bool use_apll{true};
  bool framing_primer{true};      // Base-rate 44.1/48k S32_LE primer for >=352.8k / DSD / cross-grid switches
  uint32_t dma_desc_num{8};
  uint32_t dma_frame_num{256};
  size_t ring_buffer_bytes{65536};
  uint32_t target_buffer_ms{100};
  bool prefer_psram{true};
  uint32_t max_pcm_rate{384000};
  uint16_t max_dsd_multiplier{0};
  DSDMode dsd_mode{DSDMode::REJECT};
  uint32_t tail_clock_hold_ms{kDefaultClockHoldMs};

  std::function<void(bool muted)> on_mute_changed{};
  std::function<void(bool native_dsd)> on_dsd_changed{};
};

class DirectI2SAudioSink final : public AudioSink {
 public:
  DirectI2SAudioSink() = default;
  ~DirectI2SAudioSink() override;

  bool init(const DirectI2SConfig &cfg);
  void shutdown();

  bool ring_using_psram() const { return this->ring_.using_psram(); }
  size_t ring_capacity() const { return this->ring_.capacity(); }

  // AudioSink implementation
  bool supports(const StreamConfig &cfg) const override;
  bool configure_stream(const StreamConfig &cfg, bool &out_gapless) override;
  void reset_segment_crc() override;
  size_t writable_bytes() const override;
  size_t write_frames(const uint8_t *data, size_t len) override;
  void set_clock_hold(bool active) override;
  void discard_queued() override;
  void drain_queued(uint32_t timeout_ms) override;
  void stop_stream(bool abort_immediately) override;
  uint16_t buffer_fill_permille(bool &out_xrun_since_last) override;
  bool verify_and_reset_stream_crc(uint32_t expected_crc, uint64_t expected_bytes, uint64_t substituted,
                                   uint32_t timeout_ms, uint32_t &out_dma_crc) override;
  uint64_t total_xruns() const override { return this->total_xruns_.load(std::memory_order_relaxed); }
  void reset_xruns() override {
    this->total_xruns_.store(0, std::memory_order_relaxed);
    this->xrun_latched_.store(false, std::memory_order_relaxed);
  }

 private:
  static void writer_task_entry(void *arg);
  void writer_task_loop();
  bool open_or_reconfig_i2s_locked(uint32_t hw_rate, uint8_t hw_slot_bits);
  void write_priming_silence_locked(uint32_t hw_rate, uint8_t hw_bits, bool native_dsd, bool dop, uint32_t dur_ms);
  void close_i2s_locked();

  DirectI2SConfig cfg_{};
  SPSCAudioRing ring_;

  i2s_chan_handle_t tx_chan_{nullptr};
  bool chan_initialized_{false};
  bool chan_enabled_{false};
  uint32_t current_hw_rate_{0};
  uint8_t current_hw_bits_{0};

  TaskHandle_t writer_task_{nullptr};
  std::atomic<bool> task_running_{false};

  mutable std::mutex hw_mu_;
  StreamConfig stream_cfg_{};
  uint64_t active_gen_{1};
  bool stream_active_{false};
  bool pack_to_dop_{false};
  bool hw_is_native_dsd_{false};
  bool hw_is_dop_{false};
  bool dop_phase_{false};
  std::atomic<size_t> wire_frame_bytes_{8};
  size_t effective_target_bytes_{32768};
  uint64_t tail_hold_until_us_{0};
  ClockHoldPacer silence_pacer_{};

  std::atomic<bool> explicit_clock_hold_{false};
  std::atomic<bool> had_audio_in_segment_{false};
  std::atomic<bool> xrun_latched_{false};
  std::atomic<uint64_t> total_xruns_{0};

  mutable std::mutex crc_mu_;
  uint32_t dma_crc32_{0};
  uint64_t dma_committed_bytes_{0};

  static constexpr size_t kBatchFrames = 256;
  uint8_t wire_batch_buf_[kBatchFrames * 8]{};
  uint8_t i2s_out_buf_[kBatchFrames * 16]{};  // Up to 2x expansion for Native DSD -> DoP
};

#ifdef USE_SDM_LINK_SPEAKER

// ============================================================================
// Backend 2: ESPHome `speaker::Speaker` Pipeline Adapter (`mode: speaker`)
// ============================================================================
namespace detail {

template<typename S>
auto speaker_play_compat(S *spk, const uint8_t *data, size_t len, int) -> decltype(spk->play(data, len)) {
  return spk->play(data, len);
}

template<typename S>
auto speaker_play_compat(S *spk, const uint8_t *data, size_t len, long) -> decltype(spk->play(data, len, 0)) {
  return spk->play(data, len, 0);
}

#ifdef USE_SDM_LINK_AUDIO_STREAM_INFO
template<typename S>
auto speaker_set_info_compat(S *spk, uint8_t bits, uint8_t ch, uint32_t rate, int)
    -> decltype(spk->set_audio_stream_info(audio::AudioStreamInfo(bits, ch, rate)), void()) {
  spk->set_audio_stream_info(audio::AudioStreamInfo(bits, ch, rate));
}
#endif

template<typename S>
void speaker_set_info_compat(S * /*spk*/, uint8_t /*bits*/, uint8_t /*ch*/, uint32_t /*rate*/, long) {}

}  // namespace detail

class ESPHomeSpeakerAudioSink final : public AudioSink {
 public:
  ESPHomeSpeakerAudioSink() = default;
  ~ESPHomeSpeakerAudioSink() override;

  bool init(speaker::Speaker *spk, size_t ring_bytes, uint32_t target_buffer_ms, bool prefer_psram,
            uint32_t max_pcm_rate);
  void shutdown();

  bool ring_using_psram() const { return this->ring_.using_psram(); }
  size_t ring_capacity() const { return this->ring_.capacity(); }

  bool supports(const StreamConfig &cfg) const override;
  bool configure_stream(const StreamConfig &cfg, bool &out_gapless) override;
  void reset_segment_crc() override;
  size_t writable_bytes() const override;
  size_t write_frames(const uint8_t *data, size_t len) override;
  void set_clock_hold(bool active) override;
  void discard_queued() override;
  void drain_queued(uint32_t timeout_ms) override;
  void stop_stream(bool abort_immediately) override;
  uint16_t buffer_fill_permille(bool &out_xrun_since_last) override;
  bool verify_and_reset_stream_crc(uint32_t expected_crc, uint64_t expected_bytes, uint64_t substituted,
                                   uint32_t timeout_ms, uint32_t &out_dma_crc) override;
  uint64_t total_xruns() const override { return this->total_xruns_.load(std::memory_order_relaxed); }
  void reset_xruns() override {
    this->total_xruns_.store(0, std::memory_order_relaxed);
    this->xrun_latched_.store(false, std::memory_order_relaxed);
  }

 private:
  static void feeder_task_entry(void *arg);
  void feeder_task_loop();

  speaker::Speaker *speaker_{nullptr};
  SPSCAudioRing ring_;
  TaskHandle_t feeder_task_{nullptr};
  std::atomic<bool> task_running_{false};

  mutable std::mutex mu_;
  StreamConfig stream_cfg_{};
  uint64_t active_gen_{1};
  bool active_{false};
  bool dop_phase_{false};
  uint32_t max_pcm_rate_{192000};
  uint32_t target_buffer_ms_{100};
  std::atomic<size_t> wire_frame_bytes_{8};
  size_t effective_target_bytes_{32768};
  ClockHoldPacer silence_pacer_{};

  std::atomic<bool> explicit_clock_hold_{false};
  std::atomic<bool> xrun_latched_{false};
  std::atomic<uint64_t> total_xruns_{0};

  mutable std::mutex crc_mu_;
  uint32_t dma_crc32_{0};
  uint64_t dma_committed_bytes_{0};

  uint8_t feed_buf_[1536]{};
  size_t pending_len_{0};
  size_t pending_off_{0};
  bool pending_is_silence_{false};
};

#endif  // USE_SDM_LINK_SPEAKER
#endif  // USE_ESP32

}  // namespace sdm_link
}  // namespace esphome
