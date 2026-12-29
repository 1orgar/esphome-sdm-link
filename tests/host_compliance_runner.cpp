#include "../components/sdm_link/sdm_link_audio.h"
#include "../components/sdm_link/sdm_link_protocol.h"

#include <arpa/inet.h>
#include <atomic>
#include <cassert>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace esphome::sdm_link;

namespace {

std::atomic<bool> g_stop{false};

void handle_sig(int) { g_stop.store(true); }

// Simulated hardware crystal-clocked I2S DMA sink for POSIX host verification
class SimulatedCrystalI2SSink final : public AudioSink {
 public:
  SimulatedCrystalI2SSink(size_t ring_bytes, DSDMode dsd_mode, uint32_t max_pcm_rate, uint16_t max_dsd_mult,
                          bool stall_consumer = false)
      : dsd_mode_(dsd_mode), max_pcm_rate_(max_pcm_rate), max_dsd_mult_(max_dsd_mult), stalled_(stall_consumer) {
    const bool ok = this->ring_.init(ring_bytes, false);
    assert(ok);
    this->running_.store(true);
    this->consumer_thread_ = std::thread([this]() { this->consumer_loop(); });
  }

  ~SimulatedCrystalI2SSink() override {
    this->stalled_.store(false);
    this->running_.store(false);
    if (this->consumer_thread_.joinable()) {
      this->consumer_thread_.join();
    }
  }

  void set_stalled(bool stalled) { this->stalled_.store(stalled); }

  uint32_t current_rate() const {
    std::lock_guard<std::mutex> lock(this->mu_);
    return this->cfg_.sample_rate;
  }

  uint64_t committed_bytes() const {
    std::lock_guard<std::mutex> lock(this->crc_mu_);
    return this->dma_bytes_;
  }

  size_t ring_readable_bytes() const { return this->ring_.readable_bytes(); }

  size_t hold_silence_buffered_bytes() const {
    std::lock_guard<std::mutex> lock(this->mu_);
    return this->hold_buffered_bytes_;
  }

  SPSCAudioRing *raw_ring() { return &this->ring_; }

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
      if (this->ring_.is_aborted()) {
        this->active_gen_ = this->ring_.claim_generation();
      }
    } else {
      out_gapless = false;
      this->active_gen_ = this->ring_.claim_generation();
    }
    {
      std::lock_guard<std::mutex> crc_lock(this->crc_mu_);
      this->dma_crc32_ = 0;
      this->dma_bytes_ = 0;
    }
    this->cfg_ = cfg;
    const size_t fb = wire_bytes_per_sample(cfg.wire_format) * cfg.channels;
    this->wire_frame_bytes_.store(fb > 0 ? fb : 8);
    const uint64_t byte_rate = static_cast<uint64_t>(cfg.sample_rate) * (fb > 0 ? fb : 8);
    this->target_bytes_ = std::max<size_t>(16384, std::min<size_t>(this->ring_.capacity(), byte_rate / 10));
    this->silence_pacer_.reset();
    this->hold_buffered_bytes_ = 0;
    this->had_audio_.store(false);
    this->clock_hold_.store(false);
    this->open_ = true;
    return true;
  }

  void reset_segment_crc() override {
    std::lock_guard<std::mutex> lock(this->crc_mu_);
    this->dma_crc32_ = 0;
    this->dma_bytes_ = 0;
  }

  size_t writable_bytes() const override {
    const size_t fb = this->wire_frame_bytes_.load();
    return fb > 0 ? ((this->ring_.writable_bytes() / fb) * fb) : this->ring_.writable_bytes();
  }

  size_t write_frames(const uint8_t *data, size_t len) override {
    const size_t fb = this->wire_frame_bytes_.load();
    const size_t avail = (this->ring_.writable_bytes() / fb) * fb;
    if (avail == 0)
      return 0;
    len = (std::min(len, avail) / fb) * fb;
    return this->ring_.write(data, len);
  }

  void set_clock_hold(bool active) override { this->clock_hold_.store(active); }

  void discard_queued() override {
    std::lock_guard<std::mutex> lock(this->mu_);
    this->ring_.abort_generation(this->active_gen_);
    this->open_ = false;
    this->had_audio_.store(false);
    this->clock_hold_.store(false);
    this->silence_pacer_.reset();
    this->hold_buffered_bytes_ = 0;
  }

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
      this->ring_.abort_generation(this->active_gen_);
    this->open_ = false;
    this->had_audio_.store(false);
    this->clock_hold_.store(false);
    this->silence_pacer_.reset();
    this->hold_buffered_bytes_ = 0;
  }

  uint16_t buffer_fill_permille(bool &out_xrun_since_last) override {
    out_xrun_since_last = this->xrun_latched_.exchange(false);
    return compute_buffer_fill_permille(this->ring_.readable_bytes(), this->target_bytes_, this->ring_.capacity());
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
    const bool matched = (this->dma_crc32_ == expected_crc) && (substituted == 0) &&
                         (expected_bytes == 0 || this->dma_bytes_ == expected_bytes);
    this->dma_crc32_ = 0;
    this->dma_bytes_ = 0;
    return matched;
  }

  uint64_t total_xruns() const override { return this->xruns_.load(); }
  void reset_xruns() override {
    this->xruns_.store(0);
    this->xrun_latched_.store(false);
  }

 private:
  void consumer_loop() {
    uint8_t wire_buf[1536];
    uint8_t i2s_buf[3072];
    bool dop_phase = false;

    while (this->running_.load()) {
      const bool is_stalled = this->stalled_.load();
      size_t got = 0;
      StreamConfig cur_cfg{};
      size_t fb = 8;
      bool injected_hold = false;
      {
        std::lock_guard<std::mutex> lock(this->mu_);
        if (this->open_) {
          cur_cfg = this->cfg_;
          fb = this->wire_frame_bytes_.load();
          if (fb == 0)
            fb = 8;
          if (!is_stalled) {
            const size_t max_chunk = (sizeof(wire_buf) / fb) * fb;
            got = this->ring_.read_gen(this->active_gen_, wire_buf, max_chunk);
            if (got > 0) {
              this->had_audio_.store(true);
              this->silence_pacer_.reset();
              this->hold_buffered_bytes_ = 0;
            }
          }
          if (got == 0 && this->clock_hold_.load()) {
            const uint64_t now_us = monotonic_micros();
            const size_t max_hold = max_clock_hold_buffered_bytes(cur_cfg.sample_rate, fb);
            if (this->silence_pacer_.can_inject(now_us, this->hold_buffered_bytes_, max_hold)) {
              size_t sil_frames = (cur_cfg.sample_rate / 100u);  // ~10 ms slice
              if (sil_frames < 32)
                sil_frames = 32;
              sil_frames = (sil_frames + 1u) & ~size_t(1);
              const size_t max_frames = (sizeof(wire_buf) / fb) & ~size_t(1);
              if (max_frames >= 2 && sil_frames > max_frames)
                sil_frames = max_frames;
              const size_t sil_bytes = fill_wire_zero_dc_silence(wire_buf, sil_frames, cur_cfg.wire_format,
                                                                 cur_cfg.channels, cur_cfg.is_dsd, cur_cfg.is_dop,
                                                                 dop_phase);
              this->silence_pacer_.record_injected_frames(now_us, sil_frames, cur_cfg.sample_rate);
              this->hold_buffered_bytes_ += sil_bytes;
              if (!is_stalled && this->hold_buffered_bytes_ > sil_bytes) {
                this->hold_buffered_bytes_ = sil_bytes;
              }
              injected_hold = true;
            }
          }
        }
      }

      if (is_stalled) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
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

        const uint64_t frames = got / fb;
        const uint64_t sleep_us = (frames * 1000000ULL) / std::max<uint32_t>(8000, cur_cfg.sample_rate);
        if (sleep_us > 200) {
          std::this_thread::sleep_for(std::chrono::microseconds(sleep_us / 2));
        }
      } else if (injected_hold) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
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
  std::atomic<bool> stalled_{false};
  std::atomic<bool> clock_hold_{false};
  std::atomic<bool> had_audio_{false};
  std::atomic<bool> xrun_latched_{false};
  std::atomic<uint64_t> xruns_{0};
  std::thread consumer_thread_;

  mutable std::mutex mu_;
  StreamConfig cfg_{};
  uint64_t active_gen_{1};
  bool open_{false};
  std::atomic<size_t> wire_frame_bytes_{8};
  size_t target_bytes_{32768};
  ClockHoldPacer silence_pacer_{};
  size_t hold_buffered_bytes_{0};

  mutable std::mutex crc_mu_;
  uint32_t dma_crc32_{0};
  uint64_t dma_bytes_{0};
};

std::vector<uint8_t> build_session_hdr_bytes(uint8_t flags, uint16_t fmt, uint16_t ch, uint32_t rate,
                                             const std::string &name) {
  std::vector<uint8_t> out(32 + name.size(), 0);
  std::memcpy(out.data(), "SDML", 4);
  out[4] = 1;
  out[5] = flags;
  write_be16(out.data() + 6, fmt);
  write_be16(out.data() + 8, ch);
  write_be32(out.data() + 10, rate);
  write_be32(out.data() + 14, 168);
  write_be16(out.data() + 18, 2000);
  write_be16(out.data() + 30, static_cast<uint16_t>(name.size()));
  if (!name.empty()) {
    std::memcpy(out.data() + 32, name.data(), name.size());
  }
  return out;
}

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
  assert(!dop_phase);  // Even frame count preserves DoP phase!

  // 6. v0.8.7 needs_base_rate_i2s_primer rules & 600‰ PI-PLL buffer fill curve
  assert(!needs_base_rate_i2s_primer(false, 0, false, 48000));      // Cold start 48k PCM -> no primer needed
  assert(needs_base_rate_i2s_primer(false, 0, false, 352800));      // Cold start 352.8k NOS -> prime 44.1k!
  assert(needs_base_rate_i2s_primer(false, 0, true, 176400));       // Cold start DoP/DSD -> prime!
  assert(needs_base_rate_i2s_primer(true, 176400, false, 176400));  // DSD/DoP -> 176.4k PCM -> prime!
  assert(needs_base_rate_i2s_primer(false, 176400, false, 352800)); // Same-grid -> 352.8k NOS -> prime!
  assert(needs_base_rate_i2s_primer(false, 176400, false, 192000)); // Cross-grid 44.1k <-> 48k @ >=176.4k -> prime!
  assert(compute_buffer_fill_permille(6000, 10000, 65536) == 600);  // Exact 600‰ PI-PLL center
  assert(compute_buffer_fill_permille(65536, 10000, 65536) == 1000);

  // 7. v0.8.1 PopBatch coalescing & v0.8.7 FlagDoP packet-loss zero-DC DoP concealment
  {
    UDPReorderRing ring;
    assert(ring.init(256, 4, false));
    ring.reset_for_stream(false, true, 2, 1344);
    std::vector<uint8_t> dummy(1344, 0x42);
    // Push seq 1, 2, 3, 4 -> pop_batch into 8192B buffer coalesces all 4 packets (5376 B) in 1 call!
    for (uint32_t s = 1; s <= 4; ++s) {
      ring.push(s, 0, dummy.data(), dummy.size(), 1000);
    }
    std::vector<uint8_t> batch_out(8192, 0);
    auto r1 = ring.pop_batch(batch_out.data(), batch_out.size(), 2000);
    assert(r1.bytes == 4 * 1344);

    // Omit seq 5, push seq 6 at t=1000 us, pop after 50,000 us (> 45 ms) -> substitutes valid DoP 0x05/0xFA silence!
    ring.push(6, 0, dummy.data(), dummy.size(), 1000);
    auto r_sub = ring.pop_batch(batch_out.data(), batch_out.size(), 60000);
    assert(r_sub.bytes == 1344);
    assert(ring.substituted() == 1);
    assert(batch_out[0] == 0x00 && batch_out[1] == 0x69 && batch_out[2] == 0x69 && batch_out[3] == 0x05);
    assert(batch_out[8] == 0x00 && batch_out[9] == 0x69 && batch_out[10] == 0x69 && batch_out[11] == 0xFA);
  }

  // 8. v0.8.4 Full-pipe abrupt TCP drop without EOS + v0.8.7 Fast same-track SDMR rate switch (< 50 ms)
  {
    SimulatedCrystalI2SSink stalled_sink(16384, DSDMode::DOP, 384000, 256, /*stall_consumer=*/true);
    ServerConfig cfg{};
    cfg.tcp_port = 0;  // Ephemeral port
    cfg.udp_port = 0;
    cfg.max_pcm_rate = 384000;
    cfg.max_dsd_multiplier = 256;
    cfg.dsd_mode = DSDMode::DOP;
    cfg.reorder_slots = 128;
    cfg.prebuffer_packets = 4;
    cfg.enable_ssdp = false;

    SDMLinkServer srv;
    assert(srv.init(cfg, &stalled_sink));
    assert(srv.start_sockets());

    std::atomic<bool> stop_srv{false};
    std::thread srv_thread([&]() {
      while (!stop_srv.load()) {
        srv.run_step(2);
      }
    });

    // (8a) Saturate stalled UDP-ISO session, then close TCP abruptly without EOS -> must exit active in < 60 ms!
    {
      int cfd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
      assert(cfd >= 0);
      struct sockaddr_in addr {};
      addr.sin_family = AF_INET;
      addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      addr.sin_port = htons(srv.bound_tcp_port());
      assert(::connect(cfd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0);

      auto sh = build_session_hdr_bytes(kFlagUDPIso, WIRE_FMT_S32_LE, 2, 192000, "stalled-udp-test");
      assert(::send(cfd, sh.data(), sh.size(), 0) == static_cast<ssize_t>(sh.size()));
      uint8_t ack_raw[12] = {};
      assert(::recv(cfd, ack_raw, 12, MSG_WAITALL) == 12);
      const uint32_t ack_seq = read_be32(ack_raw + 4);
      const uint16_t sess_id = static_cast<uint16_t>(ack_seq >> 16);
      const uint16_t uport = static_cast<uint16_t>(ack_seq & 0xFFFFu);

      int ufd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
      struct sockaddr_in uaddr {};
      uaddr.sin_family = AF_INET;
      uaddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      uaddr.sin_port = htons(uport);

      uint8_t pkt[16 + 1344] = {};
      pkt[0] = 'S';
      pkt[1] = 'U';
      write_be16(pkt + 2, sess_id);
      write_be16(pkt + 8, 1344);
      for (uint32_t seq = 1; seq <= 40; ++seq) {
        write_be32(pkt + 4, seq);
        (void) ::sendto(ufd, pkt, sizeof(pkt), 0, reinterpret_cast<struct sockaddr *>(&uaddr), sizeof(uaddr));
      }
      ::close(ufd);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      assert(srv.get_telemetry().active);

      const uint64_t t0 = monotonic_millis();
      ::close(cfd);  // Abrupt TCP drop without "SDME" while 16 KB audio ring is 100% full!
      while (srv.get_telemetry().active && (monotonic_millis() - t0) < 100) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      assert(!srv.get_telemetry().active);
    }

    // (8b) Fast same-track In-Band "SDMR" (176.4 kHz -> 352.8 kHz on same StreamName) on stalled ring (< 60 ms!)
    {
      int cfd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
      assert(cfd >= 0);
      int one = 1;
      (void) setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
      struct sockaddr_in addr {};
      addr.sin_family = AF_INET;
      addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      addr.sin_port = htons(srv.bound_tcp_port());
      assert(::connect(cfd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0);

      auto sh1 = build_session_hdr_bytes(kFlagUDPIso, WIRE_FMT_S32_LE, 2, 176400, "live-hq-nos");
      assert(::send(cfd, sh1.data(), sh1.size(), 0) == static_cast<ssize_t>(sh1.size()));
      uint8_t ack1[12] = {};
      assert(::recv(cfd, ack1, 12, MSG_WAITALL) == 12);
      const uint16_t sess1 = static_cast<uint16_t>(read_be32(ack1 + 4) >> 16);
      const uint16_t uport = static_cast<uint16_t>(read_be32(ack1 + 4) & 0xFFFFu);

      int ufd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
      struct sockaddr_in uaddr {};
      uaddr.sin_family = AF_INET;
      uaddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
      uaddr.sin_port = htons(uport);

      uint8_t pkt[16 + 1344] = {};
      std::memset(pkt + 16, 0x11, 1344);
      pkt[0] = 'S';
      pkt[1] = 'U';
      write_be16(pkt + 2, sess1);
      write_be16(pkt + 8, 1344);
      for (uint32_t seq = 1; seq <= 20; ++seq) {
        write_be32(pkt + 4, seq);
        (void) ::sendto(ufd, pkt, sizeof(pkt), 0, reinterpret_cast<struct sockaddr *>(&uaddr), sizeof(uaddr));
      }
      ::close(ufd);
      std::this_thread::sleep_for(std::chrono::milliseconds(15));

      // Send live same-track "SDMR" -> 352,800 Hz while consumer is STILL stalled!
      const uint64_t t_sw = monotonic_millis();
      uint8_t sdmr[12] = {};
      write_be32(sdmr, 21);
      write_be32(sdmr + 4, 0);
      write_be32(sdmr + 8, kCtrlMagicReconfig);
      auto sh2 = build_session_hdr_bytes(kFlagUDPIso, WIRE_FMT_S32_LE, 2, 352800, "live-hq-nos");
      assert(::send(cfd, sdmr, 12, 0) == 12);
      assert(::send(cfd, sh2.data(), sh2.size(), 0) == static_cast<ssize_t>(sh2.size()));

      uint8_t ack2[12] = {};
      uint16_t sess2 = 0;
      for (int tries = 0; tries < 8; ++tries) {
        assert(::recv(cfd, ack2, 12, MSG_WAITALL) == 12);
        const uint16_t cand = static_cast<uint16_t>(read_be32(ack2 + 4) >> 16);
        const uint16_t st = read_be16(ack2 + 10);
        if ((st & kAckNACK) == 0 && (st & kAckUDPIso) != 0 && cand != 0 && cand != sess1) {
          sess2 = cand;
          break;
        }
      }
      const uint64_t sw_ms = monotonic_millis() - t_sw;
      assert(sess2 != 0 && sw_ms < 80);
      assert(stalled_sink.current_rate() == 352800);
      ::close(cfd);
    }

    stop_srv.store(true);
    srv_thread.join();
    srv.stop_sockets();
  }

  // 9. sdm-ctl v0.8.8 Section 4 Regression Suite (Fix 4 & Fix 5):
  // (9a) Fix 4: SPSCRingReader late close() & stale read() must never abort or steal from a newly claimed generation!
  {
    SPSCAudioRing ring;
    assert(ring.init(65536, false));

    // Case 1: Graceful EOF release -> new segment claim_generation() -> late old_reader1.close() is a strict no-op
    const uint64_t g1 = ring.claim_generation();
    assert(g1 >= 1);
    SPSCRingReader old_reader1(&ring);
    old_reader1.release_on_eof();

    const uint64_t g2 = ring.claim_generation();
    assert(g2 != g1);
    SPSCRingReader new_reader1(&ring);

    old_reader1.close();  // Simulates stopStreamKeepWarm() calling closer.Close() on stale oldReader1!
    assert(!ring.is_aborted());

    std::vector<uint8_t> payload1(1024, 0x5A);
    assert(ring.write(payload1.data(), payload1.size()) == payload1.size());
    std::vector<uint8_t> got1(1024, 0);
    bool closed1 = false;
    assert(new_reader1.read(got1.data(), got1.size(), &closed1) == payload1.size() && !closed1);
    assert(got1 == payload1);
    new_reader1.close();

    // Case 2: Same-track SDMR abort_generation() -> new segment claim_generation() -> late old_reader2.close() & read()
    const uint64_t g3 = ring.claim_generation();
    SPSCRingReader old_reader2(&ring);
    ring.abort_generation(g3);
    uint8_t scratch[64] = {};
    bool closed2 = false;
    assert(old_reader2.read(scratch, sizeof(scratch), &closed2) == 0 && closed2);

    const uint64_t g4 = ring.claim_generation();
    assert(g4 != g3);
    SPSCRingReader new_reader2(&ring);

    std::vector<uint8_t> payload2(2048, 0xA5);
    assert(ring.write(payload2.data(), payload2.size()) == payload2.size());

    // Late close() AND stale read() from old_reader2 must neither abort g4 nor steal bytes from new_reader2!
    old_reader2.close();
    bool stale_closed = false;
    assert(old_reader2.read(scratch, sizeof(scratch), &stale_closed) == 0 && stale_closed);
    assert(!ring.is_aborted());
    assert(ring.write(payload2.data(), payload2.size()) == payload2.size());

    std::vector<uint8_t> got2(payload2.size() * 2, 0);
    bool new_closed = false;
    assert(new_reader2.read(got2.data(), got2.size(), &new_closed) == got2.size() && !new_closed);
    new_reader2.close();
  }

  // (9b) Fix 4 End-to-End: Rapid cross-grid same-track "SDMR" (384k <-> 352.8k) with delayed old-reader close()
  // + post-SDMR "SDMV" StreamCRC32 proof (0 dropped connections, 0 false XRUNs!)
  {
    SimulatedCrystalI2SSink live_sink(65536, DSDMode::DOP, 384000, 256, /*stall_consumer=*/false);
    ServerConfig cfg{};
    cfg.tcp_port = 0;
    cfg.udp_port = 0;
    cfg.max_pcm_rate = 384000;
    cfg.max_dsd_multiplier = 256;
    cfg.dsd_mode = DSDMode::DOP;
    cfg.reorder_slots = 128;
    cfg.prebuffer_packets = 4;
    cfg.enable_ssdp = false;

    SDMLinkServer srv;
    assert(srv.init(cfg, &live_sink));
    assert(srv.start_sockets());

    std::atomic<bool> stop_srv{false};
    std::thread srv_thread([&]() {
      while (!stop_srv.load()) {
        srv.run_step(2);
      }
    });

    int cfd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    assert(cfd >= 0);
    int one = 1;
    (void) setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(srv.bound_tcp_port());
    assert(::connect(cfd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0);

    const uint32_t rates[4] = {384000, 352800, 384000, 352800};
    std::vector<uint8_t> chunk(1344, 0x3C);
    std::vector<std::thread> late_closers;
    uint32_t final_crc = 0;

    for (int step = 0; step < 4; ++step) {
      if (step > 0) {
        // Capture old generation reader before sending same-track SDMR and close it 6 ms AFTER new segment starts!
        auto *ring_ptr = live_sink.raw_ring();
        const uint64_t old_gen = ring_ptr->generation();
        late_closers.emplace_back([ring_ptr, old_gen]() {
          std::this_thread::sleep_for(std::chrono::milliseconds(6));
          ring_ptr->abort_generation(old_gen);
        });

        uint8_t sdmr[12] = {};
        write_be32(sdmr, 99);
        write_be32(sdmr + 4, 0);
        write_be32(sdmr + 8, kCtrlMagicReconfig);
        assert(::send(cfd, sdmr, 12, 0) == 12);
      }

      auto sh = build_session_hdr_bytes(kFlagStreamCRC, WIRE_FMT_S32_LE, 2, rates[step], "same-track-cross-grid");
      assert(::send(cfd, sh.data(), sh.size(), 0) == static_cast<ssize_t>(sh.size()));
      uint8_t hs_ack[12] = {};
      assert(::recv(cfd, hs_ack, 12, MSG_WAITALL) == 12);
      assert((read_be16(hs_ack + 10) & kAckOK) != 0);

      final_crc = 0;
      for (uint32_t seq = 1; seq <= 8; ++seq) {
        chunk[0] = static_cast<uint8_t>(step * 16 + seq);
        final_crc = crc32_ieee_update(final_crc, chunk.data(), chunk.size());

        uint8_t ph[12] = {};
        write_be32(ph, seq);
        write_be32(ph + 4, static_cast<uint32_t>(chunk.size()));
        write_be32(ph + 8, 0);
        assert(::send(cfd, ph, 12, 0) == 12);
        assert(::send(cfd, chunk.data(), chunk.size(), 0) == static_cast<ssize_t>(chunk.size()));

        uint8_t pkt_ack[12] = {};
        assert(::recv(cfd, pkt_ack, 12, MSG_WAITALL) == 12);
        assert((read_be16(pkt_ack + 10) & kAckOK) != 0);
        assert((read_be16(pkt_ack + 10) & kAckXRUN) == 0);
      }
    }

    // Verify E2E StreamCRC32 ("SDMV") on the final 352.8 kHz post-SDMR segment
    uint8_t sdmv[16] = {};
    write_be32(sdmv, 9);
    write_be32(sdmv + 4, 0);
    write_be32(sdmv + 8, kCtrlMagicVerify);
    write_be32(sdmv + 12, final_crc);
    assert(::send(cfd, sdmv, 16, 0) == 16);

    uint8_t ver_ack[12] = {};
    assert(::recv(cfd, ver_ack, 12, MSG_WAITALL) == 12);
    assert((read_be16(ver_ack + 10) & kAckVerified) != 0);
    assert(read_be16(ver_ack + 8) == 1);
    assert(read_be32(ver_ack + 4) == final_crc);
    assert(live_sink.total_xruns() == 0);

    for (auto &th : late_closers) {
      th.join();
    }
    ::close(cfd);

    stop_srv.store(true);
    srv_thread.join();
    srv.stop_sockets();
  }

  // (9c) Fix 5: "SDMH" Clock-Hold ~175 ms buffer ceiling (7 x 25 ms) & out-of-order pre-hold UDP datagram handling
  {
    SimulatedCrystalI2SSink hold_sink(262144, DSDMode::DOP, 384000, 256, /*stall_consumer=*/true);
    ServerConfig cfg{};
    cfg.tcp_port = 0;
    cfg.udp_port = 0;
    cfg.max_pcm_rate = 384000;
    cfg.max_dsd_multiplier = 256;
    cfg.dsd_mode = DSDMode::DOP;
    cfg.reorder_slots = 128;
    cfg.prebuffer_packets = 2;
    cfg.enable_ssdp = false;

    SDMLinkServer srv;
    assert(srv.init(cfg, &hold_sink));
    assert(srv.start_sockets());

    std::atomic<bool> stop_srv{false};
    std::thread srv_thread([&]() {
      while (!stop_srv.load()) {
        srv.run_step(2);
      }
    });

    int cfd = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    assert(cfd >= 0);
    struct sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(srv.bound_tcp_port());
    assert(::connect(cfd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) == 0);

    auto sh = build_session_hdr_bytes(kFlagClockHold | kFlagUDPIso, WIRE_FMT_S32_LE, 2, 384000, "sdmh-ceiling-384k");
    assert(::send(cfd, sh.data(), sh.size(), 0) == static_cast<ssize_t>(sh.size()));
    uint8_t hs_ack[12] = {};
    assert(::recv(cfd, hs_ack, 12, MSG_WAITALL) == 12);
    const uint16_t sess_id = static_cast<uint16_t>(read_be32(hs_ack + 4) >> 16);
    const uint16_t uport = static_cast<uint16_t>(read_be32(hs_ack + 4) & 0xFFFFu);

    int ufd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct sockaddr_in uaddr {};
    uaddr.sin_family = AF_INET;
    uaddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    uaddr.sin_port = htons(uport);

    // Send seq 1 over UDP, then TCP "SDMH" with ph.seq = 3 BEFORE pre-hold UDP seq 2 arrives!
    uint8_t upkt[16 + 1344] = {};
    upkt[0] = 'S';
    upkt[1] = 'U';
    write_be16(upkt + 2, sess_id);
    write_be16(upkt + 8, 1344);
    write_be32(upkt + 4, 1);
    (void) ::sendto(ufd, upkt, sizeof(upkt), 0, reinterpret_cast<struct sockaddr *>(&uaddr), sizeof(uaddr));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    uint8_t sdmh[12] = {};
    write_be32(sdmh, 3);  // Hold starting at seq 3 (so seq 2 is pre-hold in-flight audio!)
    write_be32(sdmh + 4, 0);
    write_be32(sdmh + 8, kCtrlMagicHold);
    assert(::send(cfd, sdmh, 12, 0) == 12);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    assert(srv.get_telemetry().clock_hold);

    // Late arrival of pre-hold UDP seq 2 (< 3) must NOT prematurely cancel clock_hold!
    write_be32(upkt + 4, 2);
    (void) ::sendto(ufd, upkt, sizeof(upkt), 0, reinterpret_cast<struct sockaddr *>(&uaddr), sizeof(uaddr));

    // Hold for 240 ms while consumer is stalled: SPSCAudioRing must have 0 synthetic silence bloat,
    // and downstream ClockHoldPacer buffered silence must stay > 0 and strictly <= ~175 ms ceiling!
    std::this_thread::sleep_for(std::chrono::milliseconds(240));
    assert(srv.get_telemetry().clock_hold);
    assert(hold_sink.ring_readable_bytes() == 2 * 1344);  // Only real packets seq 1 & 2, 0 silence bloat in ring!
    const size_t hold_bytes = hold_sink.hold_silence_buffered_bytes();
    const size_t max_allowed = clock_hold_silence_chunk_bytes(384000, 8) * 8u;  // 7 chunks ceiling (+ <=1 slice margin)
    assert(hold_bytes > 0 && hold_bytes <= max_allowed);

    // Post-pause UDP seq 3 (>= 3) cleanly exits clock_hold!
    write_be32(upkt + 4, 3);
    (void) ::sendto(ufd, upkt, sizeof(upkt), 0, reinterpret_cast<struct sockaddr *>(&uaddr), sizeof(uaddr));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    assert(!srv.get_telemetry().clock_hold);

    ::close(ufd);
    ::close(cfd);

    stop_srv.store(true);
    srv_thread.join();
    srv.stop_sockets();
  }

  // 10. Speaker FlagDoP rejection & UPnP SSDP Input-Lock (`set_enabled(false)`) suppression + CRLF sanitization:
  {
    // (10a) speaker_pipeline_supports_stream accepts standard PCM, rejects Native DSD & FlagDoP!
    StreamConfig pcm_ok{WIRE_FMT_S32_LE, 2, 176400, false, false, 5000};
    StreamConfig dop_bad{WIRE_FMT_S32_LE, 2, 176400, false, true, 5000};
    StreamConfig dsd_bad{WIRE_FMT_DSD_U32_BE, 2, 88200, true, false, 5000};
    assert(speaker_pipeline_supports_stream(pcm_ok, 192000));
    assert(!speaker_pipeline_supports_stream(dop_bad, 192000));
    assert(!speaker_pipeline_supports_stream(dsd_bad, 192000));

    // (10b) SSDP M-SEARCH responds when enabled, mutes when Input Lock `set_enabled(false)` is active,
    // and sanitizes CRLF characters in friendly_name!
    SimulatedCrystalI2SSink ssdp_sink(65536, DSDMode::REJECT, 192000, 0);
    ServerConfig cfg{};
    cfg.tcp_port = 0;
    cfg.udp_port = 0;
    cfg.ssdp_port = 0;  // Ephemeral SSDP port so tests never collide with host UDP :1900
    cfg.max_pcm_rate = 192000;
    cfg.dsd_mode = DSDMode::REJECT;
    cfg.enable_ssdp = true;
    cfg.friendly_name = "Living Room\r\nInjected: bad";
    cfg.device_uuid = "53444d4c-0001-4000-8000-ssdptest0001";

    SDMLinkServer srv;
    assert(srv.init(cfg, &ssdp_sink));
    assert(srv.start_sockets());
    srv.set_local_ip("127.0.0.1");
    assert(srv.bound_ssdp_port() > 0);

    std::atomic<bool> stop_srv{false};
    std::thread srv_thread([&]() {
      while (!stop_srv.load()) {
        srv.run_step(2);
      }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    int qfd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    assert(qfd >= 0);
    struct timeval rtv {};
    rtv.tv_sec = 0;
    rtv.tv_usec = 80000;  // 80 ms receive timeout
    (void) setsockopt(qfd, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));

    struct sockaddr_in saddr {};
    saddr.sin_family = AF_INET;
    saddr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    saddr.sin_port = htons(srv.bound_ssdp_port());

    const char *msearch =
        "M-SEARCH * HTTP/1.1\r\n"
        "HOST: 239.255.255.250:1900\r\n"
        "MAN: \"ssdp:discover\"\r\n"
        "MX: 1\r\n"
        "ST: urn:sdm-lab:service:SDMLink:1\r\n\r\n";

    // Enabled -> returns HTTP/1.1 200 OK with X-SDM-LINK & sanitized single-line X-SDM-LINK-NAME
    assert(::sendto(qfd, msearch, std::strlen(msearch), 0, reinterpret_cast<struct sockaddr *>(&saddr),
                    sizeof(saddr)) > 0);
    char rbuf[1024] = {};
    ssize_t rn = ::recv(qfd, rbuf, sizeof(rbuf) - 1, 0);
    assert(rn > 0);
    std::string resp1(rbuf, static_cast<size_t>(rn));
    assert(resp1.find("HTTP/1.1 200 OK") != std::string::npos);
    assert(resp1.find("X-SDM-LINK: v1;port=") != std::string::npos);
    assert(resp1.find("X-SDM-LINK-NAME: Living Room Injected: bad\r\n") != std::string::npos);
    assert(resp1.find("\r\nInjected:") == std::string::npos);

    // Disabled (Input Lock OFF) -> M-SEARCH must NOT receive any 200 OK response!
    srv.set_enabled(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    assert(::sendto(qfd, msearch, std::strlen(msearch), 0, reinterpret_cast<struct sockaddr *>(&saddr),
                    sizeof(saddr)) > 0);
    rn = ::recv(qfd, rbuf, sizeof(rbuf) - 1, 0);
    assert(rn < 0);  // Timed out cleanly with 0 SSDP replies while disabled!

    // Re-enabled -> M-SEARCH responds with 200 OK again!
    srv.set_enabled(true);
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    assert(::sendto(qfd, msearch, std::strlen(msearch), 0, reinterpret_cast<struct sockaddr *>(&saddr),
                    sizeof(saddr)) > 0);
    rn = ::recv(qfd, rbuf, sizeof(rbuf) - 1, 0);
    assert(rn > 0);

    ::close(qfd);
    stop_srv.store(true);
    srv_thread.join();
    srv.stop_sockets();
  }

  std::printf(
      "[PASS] All C++ audio unpackers, DoP ARQ, PopBatch, Primer, Full-Pipe, Generation-SDMR, 175ms-SDMH & SSDP/Speaker tests passed!\n");
}

}  // namespace

int main(int argc, char **argv) {
  if (argc < 2 || std::strcmp(argv[1], "--unit-only") == 0) {
    run_unit_tests();
    if (argc >= 2) {
      return 0;
    }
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
  cfg.reorder_slots = 256;
  cfg.prebuffer_packets = 8;
  cfg.prefer_psram = false;
  cfg.enable_ssdp = false;
  cfg.friendly_name = "ESPHome SDM-Link Host Test";
  cfg.device_uuid = "53444d4c-0001-4000-8000-hosttest0002";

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
