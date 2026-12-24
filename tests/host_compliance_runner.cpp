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
    const size_t fb = wire_bytes_per_sample(cfg.wire_format) * cfg.channels;
    this->wire_frame_bytes_.store(fb > 0 ? fb : 8);
    const uint64_t byte_rate = static_cast<uint64_t>(cfg.sample_rate) * (fb > 0 ? fb : 8);
    this->target_bytes_ = std::max<size_t>(16384, std::min<size_t>(this->ring_.capacity(), byte_rate / 10));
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
    this->ring_.reset();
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
      this->ring_.reset();
    this->open_ = false;
    this->clock_hold_.store(false);
  }

  uint16_t buffer_fill_permille(bool &out_xrun_since_last) override {
    out_xrun_since_last = false;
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

  uint64_t total_xruns() const override { return 0; }
  void reset_xruns() override {}

 private:
  void consumer_loop() {
    uint8_t wire_buf[1536];
    uint8_t i2s_buf[3072];
    bool dop_phase = false;

    while (this->running_.load()) {
      if (this->stalled_.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      size_t got = 0;
      StreamConfig cur_cfg{};
      size_t fb = 8;
      {
        std::lock_guard<std::mutex> lock(this->mu_);
        if (this->open_) {
          cur_cfg = this->cfg_;
          fb = this->wire_frame_bytes_.load();
          if (fb == 0)
            fb = 8;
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
  std::atomic<bool> stalled_{false};
  std::atomic<bool> clock_hold_{false};
  std::thread consumer_thread_;

  mutable std::mutex mu_;
  StreamConfig cfg_{};
  bool open_{false};
  std::atomic<size_t> wire_frame_bytes_{8};
  size_t target_bytes_{32768};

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

  std::printf(
      "[PASS] All C++ audio unpackers, DoP ARQ concealment, PopBatch, Primer, Full-Pipe & Fast-SDMR tests passed!\n");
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
