#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <mutex>
#include <string>

namespace esphome {
namespace sdm_link {

// ============================================================================
// SDM-Link v1 (draft-sholokhov-sdmlink-00 / IANA "sdmlink" tcp+udp) Constants
// Synced with canonical reference implementation sdm-ctl v0.8.8
// ============================================================================

static constexpr char kMagicSession[4] = {'S', 'D', 'M', 'L'};
static constexpr char kMagicAck[4] = {'S', 'A', 'C', 'K'};
static constexpr char kMagicUDP[2] = {'S', 'U'};
static constexpr uint8_t kProtoVersion = 1;

static constexpr uint16_t kDefaultPort = 49153;
static constexpr uint16_t kDefaultClockHoldMs = 5000;

// SessionHeader.Flags (offset 5)
static constexpr uint8_t kFlagDSD = 1u << 0;        // 0x01: 1-bit Native DSD stream
static constexpr uint8_t kFlagDoP = 1u << 1;        // 0x02: DSD-over-PCM (0x05/0xFA) inside S32_LE
static constexpr uint8_t kFlagCRC32 = 1u << 2;      // 0x04: IEEE 802.3 CRC-32 per packet
static constexpr uint8_t kFlagUDPIso = 1u << 3;     // 0x08: Isochronous MTU-locked UDP data plane
static constexpr uint8_t kFlagClockHold = 1u << 4;  // 0x10: Zero-DC DAC PLL clock retention
static constexpr uint8_t kFlagStreamCRC = 1u << 5;  // 0x20: End-to-End StreamCRC32 proof ("SDMV")

// TCP In-Band Control Opcodes (in PacketHeader.crc32 when payload_len == 0)
static constexpr uint32_t kCtrlMagicEOS = 0x00000000u;       // Graceful End-of-Stream
static constexpr uint32_t kCtrlMagicReconfig = 0x53444D52u;  // "SDMR": In-Band Reconfig / Gapless Next Track
static constexpr uint32_t kCtrlMagicHold = 0x53444D48u;      // "SDMH": Enter Clock-Hold zero-DC pause
static constexpr uint32_t kCtrlMagicVerify = 0x53444D56u;    // "SDMV": End-to-End StreamCRC32 barrier (+ 4B BE CRC)

// SessionHeader.Format (offset 6..7)
enum WireFormat : uint16_t {
  WIRE_FMT_S16_LE = 0,
  WIRE_FMT_S24_3LE = 1,
  WIRE_FMT_S32_LE = 2,
  WIRE_FMT_DSD_U32_BE = 3,
  WIRE_FMT_DSD_U32_LE = 4,
};

// AckPacket.StatusFlags (offset 10..11)
static constexpr uint16_t kAckOK = 1u << 0;         // 0x0001: Stream healthy / accepted
static constexpr uint16_t kAckXRUN = 1u << 1;       // 0x0002: Hardware / buffer underrun occurred
static constexpr uint16_t kAckRejected = 1u << 2;   // 0x0004: Session rejected
static constexpr uint16_t kAckUDPIso = 1u << 3;     // 0x0008: Isochronous UDP mode active
static constexpr uint16_t kAckNACK = 1u << 4;       // 0x0010: Selective ARQ retransmit request
static constexpr uint16_t kAckGapless = 1u << 5;    // 0x0020: Reused open hardware audio clock without break
static constexpr uint16_t kAckStreamCRC = 1u << 6;  // 0x0040: Supports "SDMV" hardware DMA CRC-32 proof
static constexpr uint16_t kAckVerified = 1u << 7;   // 0x0080: Response to "SDMV" verification

// UDPPacketHeader.Flags (offset 10..11)
static constexpr uint16_t kUDPFlagRetransmit = 1u << 0;  // 0x0001: Selective ARQ retransmit datagram
static constexpr uint16_t kUDPFlagEOS = 1u << 1;         // 0x0002: End-of-segment marker

// Packet sizing
static constexpr size_t kSessionFixedBytes = 32;
static constexpr size_t kTCPHeaderBytes = 12;
static constexpr size_t kAckPacketBytes = 12;
static constexpr size_t kUDPHeaderBytes = 16;
static constexpr size_t kDefaultUDPPayload = 1344;
static constexpr size_t kMaxUDPPayload = 1440;
static constexpr size_t kMaxUDPDatagram = kUDPHeaderBytes + kMaxUDPPayload;
static constexpr size_t kMaxStreamNameLen = 512;
static constexpr size_t kMaxTCPChunkBytes = 65536;
static constexpr size_t kPopBatchBufferBytes = 16384;  // Coalesce up to 12 UDP datagrams per SPSC write

// DSD handling policy on receiver
enum class DSDMode : uint8_t {
  REJECT = 0,  // PCM-only DAC: reject Native DSD formats (Format 3 & 4) with AckRejected
  DOP = 1,     // Pack Native DSD_U32_BE/LE losslessly into DoP (0x05/0xFA) over 2x rate S32_LE I2S
  NATIVE = 2,  // Output raw 32-bit Native DSD bitstream directly to I2S
};

// Alignment-safe Big-Endian wire helpers (safe on Xtensa, RISC-V, ARM, x86)
inline uint16_t read_be16(const uint8_t *p) {
  return (static_cast<uint16_t>(p[0]) << 8) | static_cast<uint16_t>(p[1]);
}

inline uint32_t read_be32(const uint8_t *p) {
  return (static_cast<uint32_t>(p[0]) << 24) | (static_cast<uint32_t>(p[1]) << 16) |
         (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

inline void write_be16(uint8_t *p, uint16_t v) {
  p[0] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  p[1] = static_cast<uint8_t>(v & 0xFFu);
}

inline void write_be32(uint8_t *p, uint32_t v) {
  p[0] = static_cast<uint8_t>((v >> 24) & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
  p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  p[3] = static_cast<uint8_t>(v & 0xFFu);
}

// IEEE 802.3 CRC-32 (polynomial 0xEDB88320), matching Go hash/crc32.Update(prev, IEEETable, data)
uint32_t crc32_ieee_update(uint32_t prev_crc, const uint8_t *data, size_t len);
inline uint32_t crc32_ieee(const uint8_t *data, size_t len) { return crc32_ieee_update(0, data, len); }

// Monotonic microsecond clock (esp_timer_get_time() on ESP32, steady_clock on POSIX)
uint64_t monotonic_micros();
inline uint64_t monotonic_millis() { return monotonic_micros() / 1000ULL; }

// Format helpers
size_t wire_bytes_per_sample(uint16_t wire_fmt);
const char *wire_format_name(uint16_t wire_fmt, bool is_dop = false);
size_t optimal_udp_payload_bytes(size_t frame_bytes);

struct SessionHeader {
  uint8_t version{kProtoVersion};
  uint8_t flags{0};
  uint16_t format{WIRE_FMT_S32_LE};
  uint16_t channels{2};
  uint32_t sample_rate{48000};
  uint32_t period_frames{168};
  uint16_t clock_hold_ms{0};
  std::string stream_name;

  uint32_t effective_clock_hold_ms(uint32_t default_hold_ms = kDefaultClockHoldMs) const {
    if ((this->flags & kFlagClockHold) == 0)
      return 0;
    return this->clock_hold_ms == 0 ? default_hold_ms : static_cast<uint32_t>(this->clock_hold_ms);
  }
};

struct PacketHeader {
  uint32_t seq{0};
  uint32_t payload_len{0};
  uint32_t crc32{0};
};

struct UDPPacketHeader {
  uint16_t session_id{0};
  uint32_t seq{0};
  uint16_t payload_len{0};
  uint16_t flags{0};
  uint32_t crc32{0};
};

struct AckPacket {
  uint32_t ack_seq{0};
  uint16_t buffer_fill_permille{0};
  uint16_t status_flags{0};
};

inline uint32_t encode_handshake_udp(uint16_t session_id, uint16_t udp_port) {
  return (static_cast<uint32_t>(session_id) << 16) | static_cast<uint32_t>(udp_port);
}

bool parse_udp_packet(const uint8_t *pkt, size_t pkt_len, UDPPacketHeader &out_hdr, const uint8_t *&out_payload);
void encode_ack_packet(uint8_t out_raw[kAckPacketBytes], const AckPacket &ack);

// ============================================================================
// Lock-Free Single-Producer Single-Consumer (SPSC) Byte Ring Buffer
// Connects ProtocolTask (producer) -> AudioWriterTask (consumer) with 0 locks.
// Generation-guarded (sdm-ctl v0.8.8 Fix 4 parity): stale readers or late
// close/abort calls from a superseded segment generation are strict no-ops.
// ============================================================================
class SPSCAudioRing {
 public:
  SPSCAudioRing() = default;
  ~SPSCAudioRing();

  SPSCAudioRing(const SPSCAudioRing &) = delete;
  SPSCAudioRing &operator=(const SPSCAudioRing &) = delete;

  bool init(size_t capacity_bytes, bool prefer_psram = true);
  void clear_from_producer();
  void reset();

  // Claim a fresh segment generation (resets head/tail, clears aborted flag, increments generation >= 1).
  uint64_t claim_generation();

  // Abort & discard queued bytes ONLY if current ring generation matches expected_gen (0 = unconditional).
  void abort_generation(uint64_t expected_gen);

  uint64_t generation() const { return this->gen_.load(std::memory_order_acquire); }
  bool is_aborted() const { return this->aborted_.load(std::memory_order_acquire); }

  size_t capacity() const { return this->capacity_; }
  bool using_psram() const { return this->in_psram_; }

  size_t readable_bytes() const;
  size_t writable_bytes() const;

  // Producer API (ProtocolTask only)
  size_t write(const uint8_t *src, size_t len);

  // Consumer API (AudioWriterTask only)
  size_t read(uint8_t *dst, size_t max_len);
  size_t read_gen(uint64_t expected_gen, uint8_t *dst, size_t max_len, bool *out_closed = nullptr);
  void discard_all_from_consumer();

 private:
  uint8_t *buf_{nullptr};
  size_t capacity_{0};  // Rounded up to power of 2 for fast mask wrap
  size_t mask_{0};
  bool in_psram_{false};
  bool custom_alloc_{false};
  alignas(64) std::atomic<size_t> head_{0};      // Written by producer
  alignas(64) std::atomic<size_t> tail_{0};      // Written by consumer
  alignas(64) std::atomic<uint64_t> gen_{1};     // Monotonic segment generation (>= 1)
  std::atomic<bool> aborted_{false};             // Aborted flag for current generation
};

// Generation-bound consumer handle for SPSCAudioRing (mirrors sdm-ctl v0.8.8 reusablePipeReader):
// guarantees that a late close() or stale read() after a same-track "SDMR" switch can never
// abort or steal bytes from a newly claimed segment generation.
class SPSCRingReader {
 public:
  SPSCRingReader() = default;
  explicit SPSCRingReader(SPSCAudioRing *ring)
      : ring_(ring), gen_(ring != nullptr ? ring->generation() : 0), released_(false) {}

  SPSCRingReader(const SPSCRingReader &) = delete;
  SPSCRingReader &operator=(const SPSCRingReader &) = delete;

  uint64_t generation() const { return this->gen_; }
  bool is_released() const { return this->released_.load(std::memory_order_acquire); }

  size_t read(uint8_t *dst, size_t max_len, bool *out_closed = nullptr) {
    if (this->released_.load(std::memory_order_acquire) || this->ring_ == nullptr) {
      if (out_closed != nullptr)
        *out_closed = true;
      return 0;
    }
    bool closed = false;
    const size_t n = this->ring_->read_gen(this->gen_, dst, max_len, &closed);
    if (closed) {
      this->released_.store(true, std::memory_order_release);
    }
    if (out_closed != nullptr)
      *out_closed = closed;
    return n;
  }

  // Strictly idempotent & generation-guarded: only aborts the ring if this reader has not
  // already been released AND the ring is still on `this->gen_`.
  void close() {
    bool expected = false;
    if (this->released_.compare_exchange_strong(expected, true, std::memory_order_acq_rel) &&
        this->ring_ != nullptr) {
      this->ring_->abort_generation(this->gen_);
    }
  }

  // Mark reader finished on graceful drain/EOF so subsequent late close() is a no-op.
  void release_on_eof() { this->released_.store(true, std::memory_order_release); }

 private:
  SPSCAudioRing *ring_{nullptr};
  uint64_t gen_{0};
  std::atomic<bool> released_{false};
};

// ============================================================================
// Zero-Allocation O(1) Sequence Reorder & Selective NACK ARQ Ring
// Supports PopBatch coalescing and zero-DC Native DSD (0x69) / DoP (0x05/0xFA)
// packet-loss concealment (sdm-ctl v0.8.7 parity).
// ============================================================================
class UDPReorderRing {
 public:
  UDPReorderRing() = default;
  ~UDPReorderRing();

  UDPReorderRing(const UDPReorderRing &) = delete;
  UDPReorderRing &operator=(const UDPReorderRing &) = delete;

  bool init(size_t num_slots = 32, size_t prebuffer_packets = 8, bool prefer_psram = true);
  void reset(bool is_dsd, size_t default_chunk_bytes);
  void reset_for_stream(bool is_dsd, bool is_dop, uint16_t channels, size_t default_chunk_bytes);

  void push(uint32_t seq, uint16_t flags, const uint8_t *payload, size_t len, uint64_t now_us);
  void mark_eos();

  struct PopResult {
    size_t bytes{0};
    uint32_t nack_seq{0};
    uint16_t nack_count{0};
    bool done{false};
  };

  struct NackProbe {
    uint32_t nack_seq{0};
    uint16_t nack_count{0};
  };

  // Pop a single contiguous audio datagram into dst (len >= kMaxUDPPayload).
  PopResult pop(uint8_t *dst, size_t dst_cap, uint64_t now_us);

  // Coalesce as many contiguous ready datagrams as fit into dst_cap in one pass.
  PopResult pop_batch(uint8_t *dst, size_t dst_cap, uint64_t now_us);

  // Check for sequence gaps and issue Selective NACKs even when downstream audio ring is temporarily full.
  NackProbe peek_nack(uint64_t now_us);

  uint32_t last_played_seq() const { return this->next_seq_ > 0 ? (this->next_seq_ - 1) : 0; }
  uint64_t retransmitted() const { return this->retransmitted_; }
  uint64_t substituted() const { return this->substituted_; }
  size_t buffered_count() const { return this->buffered_; }
  size_t slot_count() const { return this->num_slots_; }
  bool using_psram() const { return this->in_psram_; }

 private:
  struct Slot {
    uint32_t seq{0};
    uint16_t len{0};
    bool valid{false};
    uint64_t received_us{0};
    uint8_t data[kMaxUDPPayload];
  };

  Slot *slots_{nullptr};
  size_t num_slots_{0};
  size_t prebuffer_pkts_{8};
  bool in_psram_{false};
  bool custom_alloc_{false};

  bool has_init_{false};
  bool started_{false};
  bool eos_seen_{false};
  uint32_t eos_seq_{0};
  uint32_t next_seq_{0};
  uint32_t max_seq_{0};
  size_t buffered_{0};
  size_t last_pkt_size_{kDefaultUDPPayload};
  bool is_dsd_{false};
  bool is_dop_{false};
  uint16_t channels_{2};

  uint32_t last_nack_seq_{0};
  uint64_t last_nack_us_{0};

  uint64_t retransmitted_{0};
  uint64_t substituted_{0};
};

// ============================================================================
// Abstract Audio Sink Interface (Implemented by Direct ESP-IDF I2S, ESPHome
// Speaker, or POSIX Host Crystal Simulator for RFC Compliance Testing)
// ============================================================================
struct StreamConfig {
  uint16_t wire_format{WIRE_FMT_S32_LE};
  uint16_t channels{2};
  uint32_t sample_rate{48000};
  bool is_dsd{false};
  bool is_dop{false};
  uint32_t clock_hold_ms{kDefaultClockHoldMs};

  bool matches_hardware(const StreamConfig &other) const {
    return this->wire_format == other.wire_format && this->channels == other.channels &&
           this->sample_rate == other.sample_rate && this->is_dsd == other.is_dsd && this->is_dop == other.is_dop;
  }
};

class AudioSink {
 public:
  virtual ~AudioSink() = default;

  // Validate whether format/channels/rate are supported before accepting SessionHeader.
  virtual bool supports(const StreamConfig &cfg) const = 0;

  // Configure (or gaplessly reuse) hardware audio clock and DMA ring.
  // Sets out_gapless = true if existing hardware stream stayed open without clock break.
  virtual bool configure_stream(const StreamConfig &cfg, bool &out_gapless) = 0;

  // Reset per-segment E2E DMA CRC-32 accumulator at start of a new segment / after "SDMV".
  virtual void reset_segment_crc() = 0;

  // Return currently writable frame-aligned byte space in the audio sink buffer (non-blocking).
  virtual size_t writable_bytes() const = 0;

  // Push frame-aligned wire-format audio payload into the audio sink buffer.
  // Returns number of bytes accepted (0..len).
  virtual size_t write_frames(const uint8_t *data, size_t len) = 0;

  // Toggle explicit Clock-Hold zero-DC silence injection ("SDMH").
  virtual void set_clock_hold(bool active) = 0;

  // Immediately discard unread queued audio bytes (used on live same-track "SDMR" DSP rate/mode switch).
  virtual void discard_queued() = 0;

  // Wait up to timeout_ms for queued audio bytes in the jitter buffer to be committed to DMA.
  virtual void drain_queued(uint32_t timeout_ms) = 0;

  // Stop active playback (entering optional warm tail clock-hold or muting cleanly).
  virtual void stop_stream(bool abort_immediately = false) = 0;

  // Return current jitter/DMA buffer occupancy in permille (0..1000) and latch/clear XRUN flag.
  virtual uint16_t buffer_fill_permille(bool &out_xrun_since_last) = 0;

  // Wait up to timeout_ms for committed DMA byte count to reach expected_bytes, then return
  // hardware DMA CRC-32 and reset segment CRC accumulator for any subsequent gapless segment.
  virtual bool verify_and_reset_stream_crc(uint32_t expected_crc, uint64_t expected_bytes, uint64_t substituted,
                                           uint32_t timeout_ms, uint32_t &out_dma_crc) = 0;

  // Cumulative hardware underrun counter.
  virtual uint64_t total_xruns() const = 0;
  virtual void reset_xruns() = 0;
};

// ============================================================================
// Live Session Telemetry Snapshot (Thread-Safe Copy for ESPHome Main Loop)
// ============================================================================
struct TelemetrySnapshot {
  bool enabled{true};
  bool active{false};
  bool clock_hold{false};
  bool is_dsd{false};
  bool is_dop{false};
  bool stream_verified{false};
  uint16_t listen_port{kDefaultPort};
  uint16_t udp_port{kDefaultPort};
  uint16_t buffer_fill_permille{0};
  uint32_t sample_rate{0};
  uint16_t channels{0};
  uint64_t segments{0};
  uint64_t packets{0};
  uint64_t retransmits{0};
  uint64_t substituted{0};
  uint64_t crc_errors{0};
  uint64_t xruns{0};
  std::string transport;      // "", "udp-iso", "tcp"
  std::string client;         // "192.168.1.10:54321"
  std::string stream_name;    // UTF-8 track / modulator label
  std::string format_name;    // "S32_LE", "DoP (S32_LE)", "DSD_U32_BE", etc.
  std::string stream_crc32;   // "0x1234ABCD"
};

struct ServerConfig {
  uint16_t tcp_port{kDefaultPort};
  uint16_t udp_port{kDefaultPort};
  uint16_t ssdp_port{1900};  // Default UPnP SSDP port 1900 (0 = ephemeral port for unit tests)
  uint32_t max_pcm_rate{384000};
  uint16_t max_dsd_multiplier{0};  // 0, 64, 128, 256, 512
  uint16_t max_channels{2};
  uint32_t default_clock_hold_ms{kDefaultClockHoldMs};
  DSDMode dsd_mode{DSDMode::REJECT};
  size_t reorder_slots{32};
  size_t prebuffer_packets{8};
  bool prefer_psram{true};
  bool enable_ssdp{true};
  std::string friendly_name{"ESPHome SDM-Link"};
  std::string device_uuid{"sdmlink-esp32-0000"};
};

// ============================================================================
// Portable SDM-Link v1 Protocol Server (TCP Control/Fallback + UDP-ISO + SSDP)
// Single-threaded BSD socket event loop: 100% safe on ESP-IDF lwIP without
// CONFIG_LWIP_NETCONN_FULLDUPLEX!
// ============================================================================
class SDMLinkServer {
 public:
  SDMLinkServer() = default;
  ~SDMLinkServer();

  SDMLinkServer(const SDMLinkServer &) = delete;
  SDMLinkServer &operator=(const SDMLinkServer &) = delete;

  bool init(const ServerConfig &cfg, AudioSink *sink);
  bool start_sockets();
  void stop_sockets();

  // Execute one iteration of the server loop (blocks up to poll_timeout_ms in select()).
  // Call continuously inside a dedicated FreeRTOS task or POSIX thread.
  void run_step(uint32_t poll_timeout_ms = 4);

  // Thread-safe runtime controls (callable from ESPHome main loop / HA switches & buttons)
  void set_enabled(bool enabled);
  bool is_enabled() const { return this->enabled_.load(std::memory_order_relaxed); }
  void request_disconnect();
  void reset_statistics();

  // Optional local IPv4 updater for SSDP LOCATION header
  void set_local_ip(const std::string &ip);

  uint16_t bound_tcp_port() const { return this->bound_tcp_port_.load(std::memory_order_relaxed); }
  uint16_t bound_udp_port() const { return this->bound_udp_port_.load(std::memory_order_relaxed); }
  uint16_t bound_ssdp_port() const { return this->bound_ssdp_port_.load(std::memory_order_relaxed); }
  bool reorder_using_psram() const { return this->reorder_ring_.using_psram(); }

  TelemetrySnapshot get_telemetry() const;

 private:
  enum class SessionState : uint8_t {
    IDLE = 0,
    STREAMING_UDP_ISO = 1,
    STREAMING_TCP = 2,
  };

  uint16_t alloc_session_id();
  void accept_pending_client();
  void close_active_session(bool abort_sink);
  bool begin_segment(const SessionHeader &hdr, bool is_reconfig, bool same_track_switch = false);
  uint16_t compute_smoothed_fill_permille(bool &out_xrun);

  // Socket I/O helpers (single-thread owned)
  bool read_exact(int fd, uint8_t *dst, size_t len, uint32_t timeout_ms);
  bool write_exact(int fd, const uint8_t *src, size_t len, uint32_t timeout_ms = 500);
  bool send_ack(const AckPacket &ack);
  bool read_session_header(int fd, SessionHeader &out_hdr, uint32_t timeout_ms = 2500);
  bool read_packet_header(int fd, PacketHeader &out_ph, uint32_t timeout_ms = 2500);

  // UDP-ISO & TCP segment processors
  void drain_udp_socket();
  void pump_reorder_ring();
  void handle_udp_iso_control_readable();
  void handle_tcp_mode_readable();
  void wait_and_flush_udp_tail(uint32_t target_eos_seq, uint32_t max_wait_ms);

  // UPnP SSDP discovery (`urn:sdm-lab:service:SDMLink:1` + `X-SDM-LINK`)
  bool start_ssdp_socket();
  void handle_ssdp_readable();
  void send_ssdp_alive();
  void send_ssdp_byebye();
  std::string build_x_sdm_link_header() const;

  ServerConfig cfg_{};
  AudioSink *sink_{nullptr};
  UDPReorderRing reorder_ring_;

  int listen_fd_{-1};
  int udp_fd_{-1};
  int ssdp_fd_{-1};
  int client_fd_{-1};

  std::atomic<uint16_t> bound_tcp_port_{0};
  std::atomic<uint16_t> bound_udp_port_{0};
  std::atomic<uint16_t> bound_ssdp_port_{0};
  std::atomic<bool> enabled_{true};
  std::atomic<bool> disconnect_requested_{false};
  std::atomic<bool> stats_reset_requested_{false};

  SessionState state_{SessionState::IDLE};
  StreamConfig active_stream_{};
  std::string active_stream_name_;
  bool sink_open_{false};
  bool check_crc_{false};
  bool want_stream_crc_{false};
  uint16_t active_session_id_{0};
  uint16_t next_session_id_{0};
  float smoothed_fill_permille_{-1.0f};

  bool clock_hold_active_{false};
  uint32_t clock_hold_seq_{0};
  uint64_t clock_hold_until_us_{0};
  uint64_t last_beacon_us_{0};
  uint64_t last_ssdp_alive_us_{0};
  uint64_t ssdp_followup_alive_us_{0};
  bool ssdp_joined_{false};
  bool ssdp_was_enabled_{true};

  uint64_t seg_wire_bytes_{0};
  uint64_t seg_packets_{0};

  // Pre-allocated scratch buffers (0 heap allocations in hot loop; off task stack)
  uint8_t udp_rx_buf_[kMaxUDPDatagram + 16]{};
  uint8_t pop_batch_buf_[kPopBatchBufferBytes]{};
  uint8_t tcp_chunk_buf_[kMaxTCPChunkBytes]{};
  size_t tcp_pending_bytes_{0};
  size_t tcp_pending_offset_{0};
  uint32_t tcp_pending_seq_{0};

  mutable std::mutex telemetry_mu_;
  std::string local_ip_;
  TelemetrySnapshot telemetry_{};
};

}  // namespace sdm_link
}  // namespace esphome
