#include "../components/sdm_link/sdm_link_audio.h"
#include "../components/sdm_link/sdm_link_protocol.h"

#include <atomic>
#include <cassert>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

using namespace esphome::sdm_link;

namespace {

std::atomic<bool> g_stop{false};

void handle_sig(int) { g_stop.store(true); }

// Simulated hardware crystal-clocked I2S DMA sink for POSIX host verification
class SimulatedCrystalI2SSink final : public AudioSink {
 public:
  SimulatedCrystalI2SSink(size_t ring_bytes, DSDMode dsd_mode, uint32_t max_pcm_rate, uint16_t max_dsd_mult)
      : dsd_mode_(dsd_mode), max_pcm_rate_(max_pcm_rate), max_dsd_mult_(max_dsd_mult) {
    const bool ok = this->ring_.init(ring_bytes, false);
    assert(ok);
    this->running_.store(true);
    this->consumer_thread_ = std::thread([this]() { this->consumer_loop(); });
  }

  ~SimulatedCrystalI2SSink() override {
    this->running_.store(false);
    if (this->consumer_thread_.joinable()) {
      this->consumer_thread_.join();
    }
  }

  bool supports(const StreamConfig &cfg) const override {
    const size_t bps = wire_bytes_per_sample(cfg.wire_format);
    if (bps == 0 || cfg.channels < 1 || cfg.channels > 2 || cfg.sample_rate < 8000)
      return false;
    const bool native_dsd = (cfg.wire_format == WIRE_FMT_DSD_U32_BE || cfg.wire_format == WIRE_FMT_DSD_U32_LE);
    if (native_dsd) {
      if (this->dsd_mode_ == DSDMode::REJECT)
        return false;
      const uint32_t max_fr = (static_cast<uint32_t>(this->max_dsd_mult_) / 64u) * 96000u;
      return this->max_dsd_mult_ == 0 || cfg.sample_rate <= max_fr;
    }
    return cfg.sample_rate <= this->max_pcm_rate_;
  }

  bool configure_stream(const StreamConfig &cfg, bool &out_gapless) override {
    if (!this->supports(cfg))
      return false;
    std::lock_guard<std::mutex> lock(this->mu_);
    if (this->open_ && this->cfg_.sample_rate == cfg.sample_rate && this->cfg_.is_dsd == cfg.is_dsd &&
        this->cfg_.is_dop == cfg.is_dop) {
      out_gapless = true;
    } else {
      out_gapless = false;
      this->ring_.reset();
    }
    this->cfg_ = cfg;
    this->wire_frame_bytes_ = wire_bytes_per_sample(cfg.wire_format) * cfg.channels;
    const uint64_t byte_rate = static_cast<uint64_t>(cfg.sample_rate) * this->wire_frame_bytes_;
    this->target_bytes_ = std::max<size_t>(16384, std::min<size_t>(this->ring_.capacity(), byte_rate / 10));
    this->open_ = true;
    return true;
  }

  void reset_segment_crc() override {
    std::lock_guard<std::mutex> lock(this->crc_mu_);
    this->dma_crc32_ = 0;
    this->dma_bytes_ = 0;
  }

  size_t write_frames(const uint8_t *data, size_t len) override {
    const size_t fb = this->wire_frame_bytes_;
    const size_t avail = (this->ring_.writable_bytes() / fb) * fb;
    if (avail == 0)
      return 0;
    len = (std::min(len, avail) / fb) * fb;
    return this->ring_.write(data, len);
  }

  void set_clock_hold(bool active) override { this->clock_hold_.store(active); }

  void drain_queued(uint32_t timeout_ms) override {
    const uint64_t deadline = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
    while (this->ring_.readable_bytes() > 0 && monotonic_micros() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  void stop_stream(bool abort_immediately) override {
    if (!abort_immediately)
      this->drain_queued(100);
    std::lock_guard<std::mutex> lock(this->mu_);
    if (abort_immediately)
      this->ring_.reset();
    this->open_ = false;
    this->clock_hold_.store(false);
  }

  uint16_t buffer_fill_permille(bool &out_xrun_since_last) override {
    out_xrun_since_last = false;
    if (this->target_bytes_ == 0)
      return 0;
    const uint64_t p = (static_cast<uint64_t>(this->ring_.readable_bytes()) * 1000ULL) / this->target_bytes_;
    return static_cast<uint16_t>(std::min<uint64_t>(1000ULL, p));
  }

  bool verify_and_reset_stream_crc(uint32_t expected_crc, uint64_t expected_bytes, uint64_t substituted,
                                   uint32_t timeout_ms, uint32_t &out_dma_crc) override {
    const uint64_t deadline = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;
    while (monotonic_micros() < deadline) {
      uint64_t got = 0;
      {
        std::lock_guard<std::mutex> lock(this->crc_mu_);
        got = this->dma_bytes_;
      }
      if (got >= expected_bytes && this->ring_.readable_bytes() == 0)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::lock_guard<std::mutex> lock(this->crc_mu_);
    out_dma_crc = this->dma_crc32_;
    const bool matched =
        (this->dma_crc32_ == expected_crc) && (substituted == 0) && (expected_bytes == 0 || this->dma_bytes_ == expected_bytes);
    this->dma_crc32_ = 0;
    this->dma_bytes_ = 0;
    return matched;
  }

  uint64_t total_xruns() const override { return 0; }
  void reset_xruns() override {}

 private:
  void consumer_loop() {
    uint8_t wire_buf[1536];
    uint8_t i2s_buf[3072];
    bool dop_phase = false;

    while (this->running_.load()) {
      size_t got = 0;
      StreamConfig cur_cfg{};
      size_t fb = 8;
      {
        std::lock_guard<std::mutex> lock(this->mu_);
        if (this->open_) {
          cur_cfg = this->cfg_;
          fb = this->wire_frame_bytes_ > 0 ? this->wire_frame_bytes_ : 8;
          const size_t max_chunk = (sizeof(wire_buf) / fb) * fb;
          got = this->ring_.read(wire_buf, max_chunk);
        }
      }

      if (got > 0) {
        {
          std::lock_guard<std::mutex> crc_lock(this->crc_mu_);
          this->dma_crc32_ = crc32_ieee_update(this->dma_crc32_, wire_buf, got);
          this->dma_bytes_ += got;
        }
        const bool pack_dop = (this->dsd_mode_ == DSDMode::DOP) &&
                              (cur_cfg.wire_format == WIRE_FMT_DSD_U32_BE || cur_cfg.wire_format == WIRE_FMT_DSD_U32_LE);
        (void) unpack_wire_frames_to_i2s(wire_buf, got / fb, cur_cfg.wire_format, cur_cfg.channels, 32, pack_dop,
                                         dop_phase, i2s_buf);

        // Pace consumption near nominal DAC frame rate
        const uint64_t frames = got / fb;
        const uint64_t sleep_us = (frames * 1000000ULL) / std::max<uint32_t>(8000, cur_cfg.sample_rate);
        if (sleep_us > 200) {
          std::this_thread::sleep_for(std::chrono::microseconds(sleep_us / 2));
        }
      } else {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  }

  DSDMode dsd_mode_;
  uint32_t max_pcm_rate_;
  uint16_t max_dsd_mult_;
  SPSCAudioRing ring_;
  std::atomic<bool> running_{false};
  std::atomic<bool> clock_hold_{false};
  std::thread consumer_thread_;

  mutable std::mutex mu_;
  StreamConfig cfg_{};
  bool open_{false};
  size_t wire_frame_bytes_{8};
  size_t target_bytes_{32768};

  mutable std::mutex crc_mu_;
  uint32_t dma_crc32_{0};
  uint64_t dma_bytes_{0};
};

void run_unit_tests() {
  // 1. IEEE CRC32 standard test vector ("123456789" -> 0xCBF43926)
  const char *vec = "123456789";
  assert(crc32_ieee(reinterpret_cast<const uint8_t *>(vec), 9) == 0xCBF43926u);
  uint32_t split_crc = crc32_ieee_update(0, reinterpret_cast<const uint8_t *>(vec), 4);
  split_crc = crc32_ieee_update(split_crc, reinterpret_cast<const uint8_t *>(vec + 4), 5);
  assert(split_crc == 0xCBF43926u);

  // 2. S24_3LE -> 32-bit MSB-aligned stereo I2S unpacker
  const uint8_t s24_in[6] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC};
  uint8_t i2s_out[32] = {};
  bool dop_phase = false;
  size_t n = unpack_wire_frames_to_i2s(s24_in, 1, WIRE_FMT_S24_3LE, 2, 32, false, dop_phase, i2s_out);
  assert(n == 8);
  const uint8_t expected_s24_out[8] = {0x00, 0x12, 0x34, 0x56, 0x00, 0x78, 0x9A, 0xBC};
  assert(std::memcmp(i2s_out, expected_s24_out, 8) == 0);

  // 3. Native DSD_U32_BE -> DoP (0x05 / 0xFA) lossless packer
  const uint8_t dsd_be[8] = {0xA1, 0xA2, 0xA3, 0xA4, 0xB1, 0xB2, 0xB3, 0xB4};
  dop_phase = false;
  n = unpack_wire_frames_to_i2s(dsd_be, 1, WIRE_FMT_DSD_U32_BE, 2, 32, true, dop_phase, i2s_out);
  assert(n == 16);
  // Frame A: marker 0x05, L=(0xA1<<16 | 0xA2<<8), R=(0xB1<<16 | 0xB2<<8)
  const uint8_t expected_dop[16] = {
      0x00, 0xA2, 0xA1, 0x05, 0x00, 0xB2, 0xB1, 0x05,
      0x00, 0xA4, 0xA3, 0xFA, 0x00, 0xB4, 0xB3, 0xFA,
  };
  assert(std::memcmp(i2s_out, expected_dop, 16) == 0);

  // 4. Native DSD_U32_BE -> Direct I2S 32-bit MSB-first serializer byte order
  n = unpack_wire_frames_to_i2s(dsd_be, 1, WIRE_FMT_DSD_U32_BE, 2, 32, false, dop_phase, i2s_out);
  assert(n == 8);
  const uint8_t expected_native_dsd[8] = {0xA4, 0xA3, 0xA2, 0xA1, 0xB4, 0xB3, 0xB2, 0xB1};
  assert(std::memcmp(i2s_out, expected_native_dsd, 8) == 0);

  // 5. Zero-DC silence generators (0x69 Native DSD & 0x05696900/0xFA696900 DoP)
  dop_phase = false;
  n = fill_i2s_zero_dc_silence(i2s_out, 2, 32, false, true, dop_phase);
  assert(n == 16);
  const uint8_t expected_dop_sil[16] = {
      0x00, 0x69, 0x69, 0x05, 0x00, 0x69, 0x69, 0x05,
      0x00, 0x69, 0x69, 0xFA, 0x00, 0x69, 0x69, 0xFA,
  };
  assert(std::memcmp(i2s_out, expected_dop_sil, 16) == 0);

  std::printf("[PASS] All C++ audio unpacker, DoP, Native DSD & IEEE CRC32 unit tests passed!\n");
}

}  // namespace

int main(int argc, char **argv) {
  run_unit_tests();

  if (argc >= 2 && std::strcmp(argv[1], "--unit-only") == 0) {
    return 0;
  }

  uint16_t port = 49153;
  if (argc >= 2) {
    port = static_cast<uint16_t>(std::atoi(argv[1]));
  }

  std::signal(SIGINT, handle_sig);
  std::signal(SIGTERM, handle_sig);

  SimulatedCrystalI2SSink sink(131072, DSDMode::DOP, 384000, 256);

  ServerConfig cfg{};
  cfg.tcp_port = port;
  cfg.udp_port = port;
  cfg.max_pcm_rate = 384000;
  cfg.max_dsd_multiplier = 256;
  cfg.max_channels = 2;
  cfg.default_clock_hold_ms = 5000;
  cfg.dsd_mode = DSDMode::DOP;
  cfg.reorder_slots = 64;
  cfg.prebuffer_packets = 8;
  cfg.prefer_psram = false;
  cfg.enable_ssdp = false;
  cfg.friendly_name = "ESPHome SDM-Link Host Test";
  cfg.device_uuid = "53444d4c-0001-4000-8000-hosttest0001";

  SDMLinkServer server;
  if (!server.init(cfg, &sink) || !server.start_sockets()) {
    std::fprintf(stderr, "Failed to bind SDM-Link test server on port %u\n", static_cast<unsigned>(port));
    return 1;
  }
  server.set_local_ip("127.0.0.1");

  std::printf("READY 127.0.0.1:%u (udp=%u)\n", static_cast<unsigned>(server.bound_tcp_port()),
              static_cast<unsigned>(server.bound_udp_port()));
  std::fflush(stdout);

  while (!g_stop.load()) {
    server.run_step(4);
  }

  server.stop_sockets();
  return 0;
}
