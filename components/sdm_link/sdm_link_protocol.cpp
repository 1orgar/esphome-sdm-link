#include "sdm_link_protocol.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>

#if defined(ESP_PLATFORM) || defined(USE_ESP32)
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <lwip/inet.h>
#include <lwip/netdb.h>
#include <lwip/sockets.h>
#include <sys/select.h>
#include <unistd.h>
#else
#include <arpa/inet.h>
#include <chrono>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

#ifndef MSG_DONTWAIT
#define MSG_DONTWAIT 0
#endif

namespace esphome {
namespace sdm_link {

namespace {

static constexpr uint64_t kGapMaxWaitUs = 45000ULL;      // 45 ms max ARQ wait before zero-DC substitution
static constexpr uint64_t kNackCooldownUs = 12000ULL;    // 12 ms per-sequence NACK cooldown
static constexpr uint64_t kBeaconIntervalUs = 50000ULL;  // 20 Hz (50 ms) SACK buffer-fill beacon
static constexpr uint64_t kSSDPAliveUs = 30000000ULL;    // 30 s periodic SSDP NOTIFY ssdp:alive
static constexpr char kSSDPMulticastIP[] = "239.255.255.250";
static constexpr uint16_t kSSDPPort = 1900;

// Compile-time IEEE 802.3 CRC-32 lookup table (polynomial 0xEDB88320)
constexpr std::array<uint32_t, 256> make_crc32_table() {
  std::array<uint32_t, 256> table{};
  for (uint32_t i = 0; i < 256; ++i) {
    uint32_t c = i;
    for (int bit = 0; bit < 8; ++bit) {
      c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
    }
    table[i] = c;
  }
  return table;
}

static constexpr auto kCRC32Table = make_crc32_table();

void *alloc_arena(size_t bytes, bool prefer_psram, bool &out_in_psram, bool &out_custom) {
  out_in_psram = false;
  out_custom = false;
#if defined(ESP_PLATFORM) || defined(USE_ESP32)
  if (prefer_psram) {
    void *p = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p != nullptr) {
      out_in_psram = true;
      out_custom = true;
      std::memset(p, 0, bytes);
      return p;
    }
  }
  void *p = heap_caps_malloc(bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  if (p != nullptr) {
    out_custom = true;
    std::memset(p, 0, bytes);
    return p;
  }
#else
  (void) prefer_psram;
#endif
  void *fallback = std::calloc(1, bytes);
  return fallback;
}

void free_arena(void *ptr, bool custom_alloc) {
  if (ptr == nullptr)
    return;
#if defined(ESP_PLATFORM) || defined(USE_ESP32)
  if (custom_alloc) {
    heap_caps_free(ptr);
    return;
  }
#else
  (void) custom_alloc;
#endif
  std::free(ptr);
}

void set_socket_nonblocking(int fd, bool nonblocking) {
  if (fd < 0)
    return;
  int flags = fcntl(fd, F_GETFL, 0);
  if (flags < 0)
    return;
  if (nonblocking) {
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);
  } else {
    fcntl(fd, F_SETFL, flags & ~O_NONBLOCK);
  }
}

void apply_audio_socket_qos(int fd, bool is_tcp) {
  if (fd < 0)
    return;
  // Mark DSCP EF (0xB8 = 46 << 2, RFC 3246 Expedited Forwarding) per draft-sholokhov-sdmlink-00
  int tos = 0xB8;
  (void) setsockopt(fd, IPPROTO_IP, IP_TOS, &tos, sizeof(tos));

#ifdef SO_NOSIGPIPE
  int one = 1;
  (void) setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif

  if (is_tcp) {
    int nodelay = 1;
    (void) setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
  }
}

size_t next_power_of_two(size_t n) {
  if (n < 1024)
    n = 1024;
  size_t p = 1024;
  while (p < n && p < (1u << 24)) {
    p <<= 1;
  }
  return p;
}

std::string to_upper_ascii(const std::string &s) {
  std::string out = s;
  for (char &c : out) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
  }
  return out;
}

std::string trim_ascii(const std::string &s) {
  size_t b = 0;
  while (b < s.size() && (s[b] == ' ' || s[b] == '\t' || s[b] == '\r' || s[b] == '\n'))
    ++b;
  size_t e = s.size();
  while (e > b && (s[e - 1] == ' ' || s[e - 1] == '\t' || s[e - 1] == '\r' || s[e - 1] == '\n'))
    --e;
  return s.substr(b, e - b);
}

std::string sanitize_ssdp_header(const std::string &s) {
  std::string out;
  out.reserve(s.size());
  bool prev_newline = false;
  for (char c : s) {
    if (c == '\r' || c == '\n') {
      if (!prev_newline && !out.empty() && out.back() != ' ') {
        out.push_back(' ');
      }
      prev_newline = true;
    } else {
      prev_newline = false;
      out.push_back(c);
    }
  }
  return trim_ascii(out);
}

}  // namespace

// ============================================================================
// Utility Functions
// ============================================================================

uint32_t crc32_ieee_update(uint32_t prev_crc, const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0)
    return prev_crc;
  uint32_t crc = ~prev_crc;
  for (size_t i = 0; i < len; ++i) {
    crc = kCRC32Table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
  }
  return ~crc;
}

uint64_t monotonic_micros() {
#if defined(ESP_PLATFORM) || defined(USE_ESP32)
  return static_cast<uint64_t>(esp_timer_get_time());
#else
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(now).count());
#endif
}

size_t wire_bytes_per_sample(uint16_t wire_fmt) {
  switch (wire_fmt) {
    case WIRE_FMT_S16_LE:
      return 2;
    case WIRE_FMT_S24_3LE:
      return 3;
    case WIRE_FMT_S32_LE:
    case WIRE_FMT_DSD_U32_BE:
    case WIRE_FMT_DSD_U32_LE:
      return 4;
    default:
      return 0;
  }
}

const char *wire_format_name(uint16_t wire_fmt, bool is_dop) {
  if (is_dop && wire_fmt == WIRE_FMT_S32_LE)
    return "DoP (S32_LE)";
  switch (wire_fmt) {
    case WIRE_FMT_S16_LE:
      return "S16_LE";
    case WIRE_FMT_S24_3LE:
      return "S24_3LE";
    case WIRE_FMT_S32_LE:
      return "S32_LE";
    case WIRE_FMT_DSD_U32_BE:
      return "DSD_U32_BE";
    case WIRE_FMT_DSD_U32_LE:
      return "DSD_U32_LE";
    default:
      return "UNKNOWN";
  }
}

size_t optimal_udp_payload_bytes(size_t frame_bytes) {
  if (frame_bytes == 0)
    return kDefaultUDPPayload;
  size_t n = (kDefaultUDPPayload / frame_bytes) * frame_bytes;
  return n > 0 ? n : frame_bytes;
}

bool parse_udp_packet(const uint8_t *pkt, size_t pkt_len, UDPPacketHeader &out_hdr, const uint8_t *&out_payload) {
  if (pkt == nullptr || pkt_len < kUDPHeaderBytes)
    return false;
  if (pkt[0] != static_cast<uint8_t>(kMagicUDP[0]) || pkt[1] != static_cast<uint8_t>(kMagicUDP[1]))
    return false;

  out_hdr.session_id = read_be16(pkt + 2);
  out_hdr.seq = read_be32(pkt + 4);
  out_hdr.payload_len = read_be16(pkt + 8);
  out_hdr.flags = read_be16(pkt + 10);
  out_hdr.crc32 = read_be32(pkt + 12);

  if (out_hdr.payload_len > kMaxUDPPayload || (kUDPHeaderBytes + out_hdr.payload_len) > pkt_len)
    return false;

  out_payload = pkt + kUDPHeaderBytes;
  return true;
}

void encode_ack_packet(uint8_t out_raw[kAckPacketBytes], const AckPacket &ack) {
  std::memcpy(out_raw, kMagicAck, 4);
  write_be32(out_raw + 4, ack.ack_seq);
  write_be16(out_raw + 8, ack.buffer_fill_permille);
  write_be16(out_raw + 10, ack.status_flags);
}

// ============================================================================
// SPSCAudioRing Implementation
// ============================================================================

SPSCAudioRing::~SPSCAudioRing() {
  free_arena(this->buf_, this->custom_alloc_);
  this->buf_ = nullptr;
}

bool SPSCAudioRing::init(size_t capacity_bytes, bool prefer_psram) {
  free_arena(this->buf_, this->custom_alloc_);
  this->buf_ = nullptr;

  const size_t cap = next_power_of_two(capacity_bytes);
  this->buf_ = static_cast<uint8_t *>(alloc_arena(cap, prefer_psram, this->in_psram_, this->custom_alloc_));
  if (this->buf_ == nullptr) {
    this->capacity_ = 0;
    this->mask_ = 0;
    return false;
  }
  this->capacity_ = cap;
  this->mask_ = cap - 1;
  this->reset();
  return true;
}

void SPSCAudioRing::reset() { (void) this->claim_generation(); }

uint64_t SPSCAudioRing::claim_generation() {
  uint64_t next_g = this->gen_.load(std::memory_order_relaxed) + 1ULL;
  if (next_g == 0)
    next_g = 1ULL;
  this->aborted_.store(true, std::memory_order_release);
  this->head_.store(0, std::memory_order_release);
  this->tail_.store(0, std::memory_order_release);
  this->gen_.store(next_g, std::memory_order_release);
  this->aborted_.store(false, std::memory_order_release);
  return next_g;
}

void SPSCAudioRing::abort_generation(uint64_t expected_gen) {
  const uint64_t cur_g = this->gen_.load(std::memory_order_acquire);
  if (expected_gen != 0 && cur_g != expected_gen) {
    return;  // Stale close/abort from a previous segment generation -> strict no-op!
  }
  this->aborted_.store(true, std::memory_order_release);
  const size_t h = this->head_.load(std::memory_order_acquire);
  this->tail_.store(h, std::memory_order_release);
}

void SPSCAudioRing::clear_from_producer() {
  const size_t t = this->tail_.load(std::memory_order_acquire);
  this->head_.store(t, std::memory_order_release);
}

void SPSCAudioRing::discard_all_from_consumer() {
  const size_t h = this->head_.load(std::memory_order_acquire);
  this->tail_.store(h, std::memory_order_release);
}

size_t SPSCAudioRing::readable_bytes() const {
  if (this->aborted_.load(std::memory_order_acquire))
    return 0;
  const size_t h = this->head_.load(std::memory_order_acquire);
  const size_t t = this->tail_.load(std::memory_order_acquire);
  return h >= t ? (h - t) : 0;
}

size_t SPSCAudioRing::writable_bytes() const {
  if (this->capacity_ == 0 || this->aborted_.load(std::memory_order_acquire))
    return 0;
  const size_t used = this->readable_bytes();
  return used >= this->capacity_ ? 0 : (this->capacity_ - used);
}

size_t SPSCAudioRing::write(const uint8_t *src, size_t len) {
  if (this->buf_ == nullptr || src == nullptr || len == 0 || this->aborted_.load(std::memory_order_acquire))
    return 0;

  const size_t h = this->head_.load(std::memory_order_relaxed);
  const size_t t = this->tail_.load(std::memory_order_acquire);
  const size_t used = h >= t ? (h - t) : 0;
  if (used >= this->capacity_)
    return 0;

  const size_t avail = this->capacity_ - used;
  const size_t to_write = std::min(len, avail);
  const size_t first_idx = h & this->mask_;
  const size_t first_chunk = std::min(to_write, this->capacity_ - first_idx);

  std::memcpy(this->buf_ + first_idx, src, first_chunk);
  if (to_write > first_chunk) {
    std::memcpy(this->buf_, src + first_chunk, to_write - first_chunk);
  }

  this->head_.store(h + to_write, std::memory_order_release);
  return to_write;
}

size_t SPSCAudioRing::read(uint8_t *dst, size_t max_len) {
  return this->read_gen(0, dst, max_len, nullptr);
}

size_t SPSCAudioRing::read_gen(uint64_t expected_gen, uint8_t *dst, size_t max_len, bool *out_closed) {
  if (out_closed != nullptr)
    *out_closed = false;
  if (this->buf_ == nullptr || dst == nullptr || max_len == 0)
    return 0;

  if (this->aborted_.load(std::memory_order_acquire) ||
      (expected_gen != 0 && this->gen_.load(std::memory_order_acquire) != expected_gen)) {
    if (out_closed != nullptr)
      *out_closed = true;
    return 0;
  }

  const size_t t = this->tail_.load(std::memory_order_relaxed);
  const size_t h = this->head_.load(std::memory_order_acquire);
  if (expected_gen != 0 && this->gen_.load(std::memory_order_acquire) != expected_gen) {
    if (out_closed != nullptr)
      *out_closed = true;
    return 0;
  }
  const size_t avail = h >= t ? (h - t) : 0;
  if (avail == 0)
    return 0;

  const size_t to_read = std::min(max_len, avail);
  const size_t first_idx = t & this->mask_;
  const size_t first_chunk = std::min(to_read, this->capacity_ - first_idx);

  std::memcpy(dst, this->buf_ + first_idx, first_chunk);
  if (to_read > first_chunk) {
    std::memcpy(dst + first_chunk, this->buf_, to_read - first_chunk);
  }

  if (expected_gen != 0 && this->gen_.load(std::memory_order_acquire) != expected_gen) {
    if (out_closed != nullptr)
      *out_closed = true;
    return 0;
  }
  this->tail_.store(t + to_read, std::memory_order_release);
  return to_read;
}

// ============================================================================
// UDPReorderRing Implementation (PopBatch + DoP Zero-DC Concealment)
// ============================================================================

UDPReorderRing::~UDPReorderRing() {
  free_arena(this->slots_, this->custom_alloc_);
  this->slots_ = nullptr;
}

bool UDPReorderRing::init(size_t num_slots, size_t prebuffer_packets, bool prefer_psram) {
  free_arena(this->slots_, this->custom_alloc_);
  this->slots_ = nullptr;

  if (num_slots < 16)
    num_slots = 16;
  if (num_slots > 2048)
    num_slots = 2048;
  size_t p2 = 16;
  while (p2 < num_slots)
    p2 <<= 1;
  num_slots = p2;

  if (prebuffer_packets < 1)
    prebuffer_packets = 1;
  if (prebuffer_packets > num_slots / 2)
    prebuffer_packets = num_slots / 2;

  this->slots_ =
      static_cast<Slot *>(alloc_arena(num_slots * sizeof(Slot), prefer_psram, this->in_psram_, this->custom_alloc_));
  if (this->slots_ == nullptr) {
    this->num_slots_ = 0;
    return false;
  }

  this->num_slots_ = num_slots;
  this->prebuffer_pkts_ = prebuffer_packets;
  this->reset(false, kDefaultUDPPayload);
  return true;
}

void UDPReorderRing::reset(bool is_dsd, size_t default_chunk_bytes) {
  this->reset_for_stream(is_dsd, false, 2, default_chunk_bytes);
}

void UDPReorderRing::reset_for_stream(bool is_dsd, bool is_dop, uint16_t channels, size_t default_chunk_bytes) {
  if (default_chunk_bytes == 0 || default_chunk_bytes > kMaxUDPPayload)
    default_chunk_bytes = kDefaultUDPPayload;
  for (size_t i = 0; i < this->num_slots_; ++i) {
    this->slots_[i].valid = false;
    this->slots_[i].seq = 0;
    this->slots_[i].len = 0;
    this->slots_[i].received_us = 0;
  }
  this->has_init_ = false;
  this->started_ = false;
  this->eos_seen_ = false;
  this->eos_seq_ = 0;
  this->next_seq_ = 0;
  this->max_seq_ = 0;
  this->buffered_ = 0;
  this->last_pkt_size_ = default_chunk_bytes;
  this->is_dsd_ = is_dsd;
  this->is_dop_ = is_dop;
  this->channels_ = channels > 0 ? channels : 2;
  this->last_nack_seq_ = 0;
  this->last_nack_us_ = 0;
  this->retransmitted_ = 0;
  this->substituted_ = 0;
}

void UDPReorderRing::push(uint32_t seq, uint16_t flags, const uint8_t *payload, size_t len, uint64_t now_us) {
  if (this->slots_ == nullptr || this->num_slots_ == 0)
    return;

  if ((flags & kUDPFlagEOS) != 0 || len == 0 || payload == nullptr) {
    this->eos_seen_ = true;
    this->eos_seq_ = seq;
    this->started_ = true;
    return;
  }

  if (len > kMaxUDPPayload)
    return;

  if (!this->has_init_) {
    this->has_init_ = true;
    this->next_seq_ = (seq <= 8) ? 1u : seq;
    this->max_seq_ = seq;
  } else {
    const int64_t diff = static_cast<int64_t>(seq) - static_cast<int64_t>(this->next_seq_);
    if (diff < 0) {
      return;  // Already played or substituted stale packet
    }
    if (diff >= static_cast<int64_t>(this->num_slots_)) {
      // Large sequence jump forward: resync ring cleanly to avoid deadlock
      for (size_t i = 0; i < this->num_slots_; ++i) {
        this->slots_[i].valid = false;
      }
      this->next_seq_ = seq;
      this->max_seq_ = seq;
      this->buffered_ = 0;
    }
    if (seq > this->max_seq_) {
      this->max_seq_ = seq;
    }
  }

  Slot &slot = this->slots_[seq % this->num_slots_];
  if (!slot.valid || slot.seq != seq) {
    slot.seq = seq;
    slot.valid = true;
    slot.len = static_cast<uint16_t>(len);
    slot.received_us = now_us;
    std::memcpy(slot.data, payload, len);
    this->buffered_++;
    this->last_pkt_size_ = len;
    if ((flags & kUDPFlagRetransmit) != 0) {
      this->retransmitted_++;
    }
  }

  if (!this->started_ && this->buffered_ >= this->prebuffer_pkts_) {
    this->started_ = true;
  }
}

void UDPReorderRing::mark_eos() {
  this->eos_seen_ = true;
  this->started_ = true;
  if (this->eos_seq_ == 0) {
    this->eos_seq_ = this->max_seq_ + 1;
  }
}

UDPReorderRing::NackProbe UDPReorderRing::peek_nack(uint64_t now_us) {
  NackProbe out{};
  if (this->slots_ == nullptr || this->num_slots_ == 0 || !this->has_init_ || !this->started_)
    return out;
  if (this->max_seq_ <= this->next_seq_)
    return out;

  const Slot &cur = this->slots_[this->next_seq_ % this->num_slots_];
  if (cur.valid && cur.seq == this->next_seq_)
    return out;  // No gap at head

  uint16_t missing = 0;
  for (uint32_t s = this->next_seq_; s < this->max_seq_ && missing < 16; ++s) {
    const Slot &probe = this->slots_[s % this->num_slots_];
    if (probe.valid && probe.seq == s)
      break;
    missing++;
  }
  if (missing == 0)
    missing = 1;

  if (this->last_nack_seq_ != this->next_seq_ || (now_us - this->last_nack_us_) >= kNackCooldownUs) {
    this->last_nack_seq_ = this->next_seq_;
    this->last_nack_us_ = now_us;
    out.nack_seq = this->next_seq_;
    out.nack_count = missing;
  }
  return out;
}

UDPReorderRing::PopResult UDPReorderRing::pop(uint8_t *dst, size_t dst_cap, uint64_t now_us) {
  const size_t single_cap = std::min<size_t>(dst_cap, kMaxUDPPayload);
  return this->pop_batch(dst, single_cap, now_us);
}

UDPReorderRing::PopResult UDPReorderRing::pop_batch(uint8_t *dst, size_t dst_cap, uint64_t now_us) {
  PopResult res{};
  if (this->slots_ == nullptr || this->num_slots_ == 0 || dst == nullptr || dst_cap == 0)
    return res;

  if (!this->has_init_) {
    res.done = this->eos_seen_;
    return res;
  }
  if (!this->started_) {
    return res;
  }
  if (this->eos_seen_ && this->buffered_ == 0 && this->next_seq_ >= this->eos_seq_) {
    res.done = true;
    return res;
  }

  // Fast-path: coalesce all contiguous valid packets that fit into dst_cap (sdm-ctl v0.8.1 PopBatch parity)
  while (true) {
    Slot &cur = this->slots_[this->next_seq_ % this->num_slots_];
    if (!cur.valid || cur.seq != this->next_seq_)
      break;

    const size_t pkt_len = static_cast<size_t>(cur.len);
    if (res.bytes > 0 && (res.bytes + pkt_len) > dst_cap)
      return res;

    const size_t copy_len = std::min(pkt_len, dst_cap);
    std::memcpy(dst + res.bytes, cur.data, copy_len);
    cur.valid = false;
    if (this->buffered_ > 0)
      this->buffered_--;
    this->next_seq_++;
    res.bytes += copy_len;

    if (res.bytes + kMaxUDPPayload > dst_cap)
      break;
  }

  if (res.bytes > 0) {
    return res;
  }

  if (this->eos_seen_ && this->next_seq_ > this->max_seq_) {
    res.done = true;
    return res;
  }
  if (this->max_seq_ <= this->next_seq_) {
    return res;
  }

  // Sequence gap detected: count up to 16 contiguous missing datagrams for Selective NACK ARQ
  const NackProbe nack = this->peek_nack(now_us);
  res.nack_seq = nack.nack_seq;
  res.nack_count = nack.nack_count;

  // Conceal unrecoverable lost packet with zero-DC silence if deadline expired:
  // - Native DSD: 0x69
  // - DoP (FlagDoP S32_LE): alternating 0x05696900 / 0xFA696900 so DAC DoP lock never drops! (v0.8.7)
  // - PCM: 0x00
  const uint32_t gap_total = this->max_seq_ - this->next_seq_;
  const Slot &newest = this->slots_[this->max_seq_ % this->num_slots_];
  const size_t high_water =
      this->num_slots_ > 64 ? (this->num_slots_ - 32) : (this->num_slots_ > 8 ? (this->num_slots_ - 8) : (this->num_slots_ / 2));

  if (gap_total >= high_water || this->eos_seen_ ||
      (newest.valid && (now_us - newest.received_us) > kGapMaxWaitUs)) {
    size_t fill_bytes = this->last_pkt_size_;
    if (fill_bytes == 0 || fill_bytes > dst_cap)
      fill_bytes = std::min(kDefaultUDPPayload, dst_cap);

    const size_t dop_pair_bytes = static_cast<size_t>(this->channels_) * 8u;
    if (this->is_dop_ && this->channels_ > 0 && (fill_bytes % dop_pair_bytes) == 0) {
      const size_t frames = fill_bytes / (static_cast<size_t>(this->channels_) * 4u);
      size_t off = 0;
      for (size_t f = 0; f < frames; ++f) {
        const uint8_t marker = ((f & 1u) != 0) ? 0xFAu : 0x05u;
        for (uint16_t ch = 0; ch < this->channels_; ++ch) {
          dst[off + 0] = 0x00;
          dst[off + 1] = 0x69;
          dst[off + 2] = 0x69;
          dst[off + 3] = marker;
          off += 4;
        }
      }
    } else {
      std::memset(dst, this->is_dsd_ ? 0x69 : 0x00, fill_bytes);
    }

    this->substituted_++;
    this->next_seq_++;
    res.bytes = fill_bytes;
    return res;
  }

  return res;
}

// ============================================================================
// SDMLinkServer Implementation
// ============================================================================

SDMLinkServer::~SDMLinkServer() { this->stop_sockets(); }

bool SDMLinkServer::init(const ServerConfig &cfg, AudioSink *sink) {
  if (sink == nullptr)
    return false;
  this->cfg_ = cfg;
  this->cfg_.friendly_name = sanitize_ssdp_header(cfg.friendly_name);
  this->cfg_.device_uuid = sanitize_ssdp_header(cfg.device_uuid);
  if (this->cfg_.udp_port == 0)
    this->cfg_.udp_port = this->cfg_.tcp_port;
  this->sink_ = sink;

  if (!this->reorder_ring_.init(cfg.reorder_slots, cfg.prebuffer_packets, cfg.prefer_psram))
    return false;

  std::lock_guard<std::mutex> lock(this->telemetry_mu_);
  this->telemetry_ = TelemetrySnapshot{};
  this->telemetry_.enabled = this->enabled_.load(std::memory_order_relaxed);
  this->telemetry_.listen_port = this->cfg_.tcp_port;
  this->telemetry_.udp_port = this->cfg_.udp_port;
  return true;
}

bool SDMLinkServer::start_sockets() {
  this->stop_sockets();

  // 1. TCP Control & Fallback Listener
  this->listen_fd_ = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
  if (this->listen_fd_ < 0)
    return false;

  int one = 1;
  (void) setsockopt(this->listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  struct sockaddr_in tcp_addr {};
  tcp_addr.sin_family = AF_INET;
  tcp_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  tcp_addr.sin_port = htons(this->cfg_.tcp_port);

  if (::bind(this->listen_fd_, reinterpret_cast<struct sockaddr *>(&tcp_addr), sizeof(tcp_addr)) < 0 ||
      ::listen(this->listen_fd_, 4) < 0) {
    ::close(this->listen_fd_);
    this->listen_fd_ = -1;
    return false;
  }
  set_socket_nonblocking(this->listen_fd_, true);

  socklen_t alen = sizeof(tcp_addr);
  uint16_t actual_tcp_port = this->cfg_.tcp_port;
  if (::getsockname(this->listen_fd_, reinterpret_cast<struct sockaddr *>(&tcp_addr), &alen) == 0) {
    actual_tcp_port = ntohs(tcp_addr.sin_port);
  }
  this->bound_tcp_port_.store(actual_tcp_port, std::memory_order_relaxed);

  // 2. Isochronous UDP Data Plane Socket
  this->udp_fd_ = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (this->udp_fd_ < 0) {
    ::close(this->listen_fd_);
    this->listen_fd_ = -1;
    return false;
  }
  (void) setsockopt(this->udp_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  int rcvbuf = 262144;
  (void) setsockopt(this->udp_fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
  apply_audio_socket_qos(this->udp_fd_, false);

  uint16_t desired_udp_port = (this->cfg_.udp_port == this->cfg_.tcp_port && this->cfg_.tcp_port == 0)
                                  ? actual_tcp_port
                                  : this->cfg_.udp_port;
  struct sockaddr_in udp_addr {};
  udp_addr.sin_family = AF_INET;
  udp_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  udp_addr.sin_port = htons(desired_udp_port);

  if (::bind(this->udp_fd_, reinterpret_cast<struct sockaddr *>(&udp_addr), sizeof(udp_addr)) < 0) {
    udp_addr.sin_port = 0;
    if (::bind(this->udp_fd_, reinterpret_cast<struct sockaddr *>(&udp_addr), sizeof(udp_addr)) < 0) {
      ::close(this->udp_fd_);
      this->udp_fd_ = -1;
      ::close(this->listen_fd_);
      this->listen_fd_ = -1;
      return false;
    }
  }
  set_socket_nonblocking(this->udp_fd_, true);

  alen = sizeof(udp_addr);
  uint16_t actual_udp_port = desired_udp_port;
  if (::getsockname(this->udp_fd_, reinterpret_cast<struct sockaddr *>(&udp_addr), &alen) == 0) {
    actual_udp_port = ntohs(udp_addr.sin_port);
  }
  this->bound_udp_port_.store(actual_udp_port, std::memory_order_relaxed);

  // 3. Optional UPnP SSDP Discovery Socket (`239.255.255.250:1900`)
  if (this->cfg_.enable_ssdp) {
    (void) this->start_ssdp_socket();
  }

  {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.listen_port = actual_tcp_port;
    this->telemetry_.udp_port = actual_udp_port;
  }
  return true;
}

void SDMLinkServer::stop_sockets() {
  this->close_active_session(true);
  if (this->ssdp_fd_ >= 0) {
    if (this->cfg_.enable_ssdp && this->ssdp_joined_ && this->ssdp_was_enabled_) {
      this->send_ssdp_byebye();
    }
    ::close(this->ssdp_fd_);
    this->ssdp_fd_ = -1;
  }
  this->bound_ssdp_port_.store(0, std::memory_order_relaxed);
  this->ssdp_joined_ = false;
  this->last_ssdp_alive_us_ = 0;
  this->ssdp_followup_alive_us_ = 0;
  if (this->udp_fd_ >= 0) {
    ::close(this->udp_fd_);
    this->udp_fd_ = -1;
  }
  if (this->listen_fd_ >= 0) {
    ::close(this->listen_fd_);
    this->listen_fd_ = -1;
  }
}

void SDMLinkServer::set_enabled(bool enabled) {
  this->enabled_.store(enabled, std::memory_order_release);
  if (!enabled) {
    this->disconnect_requested_.store(true, std::memory_order_release);
  }
  std::lock_guard<std::mutex> lock(this->telemetry_mu_);
  this->telemetry_.enabled = enabled;
}

void SDMLinkServer::request_disconnect() { this->disconnect_requested_.store(true, std::memory_order_relaxed); }

void SDMLinkServer::reset_statistics() { this->stats_reset_requested_.store(true, std::memory_order_relaxed); }

void SDMLinkServer::set_local_ip(const std::string &ip) {
  std::lock_guard<std::mutex> lock(this->telemetry_mu_);
  if (this->local_ip_ != ip) {
    this->local_ip_ = ip;
    this->ssdp_joined_ = false;
  }
}

TelemetrySnapshot SDMLinkServer::get_telemetry() const {
  std::lock_guard<std::mutex> lock(this->telemetry_mu_);
  TelemetrySnapshot snap = this->telemetry_;
  if (this->sink_ != nullptr) {
    snap.xruns = this->sink_->total_xruns();
  }
  return snap;
}

uint16_t SDMLinkServer::alloc_session_id() {
  this->next_session_id_++;
  if (this->next_session_id_ == 0 || this->next_session_id_ == this->active_session_id_) {
    this->next_session_id_++;
    if (this->next_session_id_ == 0)
      this->next_session_id_ = 1;
  }
  return this->next_session_id_;
}

uint16_t SDMLinkServer::compute_smoothed_fill_permille(bool &out_xrun) {
  const uint16_t raw_fill = this->sink_->buffer_fill_permille(out_xrun);
  // EMA low-pass filter (alpha = 0.30) removes discrete DMA batch step jumps so sender 600‰ PI-PLL never hunts!
  if (this->smoothed_fill_permille_ < 0.0f || out_xrun) {
    this->smoothed_fill_permille_ = static_cast<float>(raw_fill);
  } else {
    this->smoothed_fill_permille_ += 0.30f * (static_cast<float>(raw_fill) - this->smoothed_fill_permille_);
  }
  int out = static_cast<int>(this->smoothed_fill_permille_ + 0.5f);
  if (out < 0)
    out = 0;
  if (out > 1000)
    out = 1000;
  return static_cast<uint16_t>(out);
}

void SDMLinkServer::run_step(uint32_t poll_timeout_ms) {
  if (this->listen_fd_ < 0 || this->udp_fd_ < 0)
    return;

  if (this->disconnect_requested_.exchange(false, std::memory_order_relaxed)) {
    this->close_active_session(false);
  }

  if (this->stats_reset_requested_.exchange(false, std::memory_order_relaxed)) {
    if (this->sink_ != nullptr) {
      this->sink_->reset_xruns();
    }
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.segments = this->state_ == SessionState::IDLE ? 0 : 1;
    this->telemetry_.packets = 0;
    this->telemetry_.retransmits = 0;
    this->telemetry_.substituted = 0;
    this->telemetry_.crc_errors = 0;
    this->telemetry_.xruns = 0;
    this->seg_packets_ = 0;
  }

  // Lazy SSDP multicast group join once Wi-Fi/Ethernet IPv4 is assigned
  if (this->cfg_.enable_ssdp && this->ssdp_fd_ >= 0 && !this->ssdp_joined_) {
    std::string cur_ip;
    {
      std::lock_guard<std::mutex> lock(this->telemetry_mu_);
      cur_ip = this->local_ip_;
    }
    if (!cur_ip.empty() && cur_ip != "0.0.0.0") {
      struct ip_mreq mreq {};
      mreq.imr_multiaddr.s_addr = inet_addr(kSSDPMulticastIP);
      mreq.imr_interface.s_addr = inet_addr(cur_ip.c_str());
      if (setsockopt(this->ssdp_fd_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) == 0) {
        this->ssdp_joined_ = true;
      } else {
        mreq.imr_interface.s_addr = htonl(INADDR_ANY);
        if (setsockopt(this->ssdp_fd_, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) == 0) {
          this->ssdp_joined_ = true;
        }
      }
    }
  }

  // If TCP Mode B has a stalled full buffer, probe for abrupt peer TCP disconnect (EOF)
  // or a pipelined in-band control packet ("SDMR" / "SDME") without consuming audio payload
  if (this->client_fd_ >= 0 && this->state_ == SessionState::STREAMING_TCP && this->tcp_pending_bytes_ > 0) {
    uint8_t peek_hdr[kTCPHeaderBytes] = {};
    const ssize_t pn = ::recv(this->client_fd_, peek_hdr, sizeof(peek_hdr), MSG_PEEK | MSG_DONTWAIT);
    if (pn == 0 || (pn < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      this->close_active_session(true);
    } else if (pn == static_cast<ssize_t>(kTCPHeaderBytes) && read_be32(peek_hdr + 4) == 0 &&
               this->sink_ != nullptr && this->sink_->writable_bytes() == 0) {
      const uint32_t ctrl = read_be32(peek_hdr + 8);
      if (ctrl == kCtrlMagicReconfig || ctrl == kCtrlMagicEOS) {
        this->tcp_pending_bytes_ = 0;
        this->tcp_pending_offset_ = 0;
      }
    }
  }

  fd_set rfds;
  FD_ZERO(&rfds);
  int max_fd = this->listen_fd_;
  FD_SET(this->listen_fd_, &rfds);

  FD_SET(this->udp_fd_, &rfds);
  if (this->udp_fd_ > max_fd)
    max_fd = this->udp_fd_;

  if (this->ssdp_fd_ >= 0) {
    FD_SET(this->ssdp_fd_, &rfds);
    if (this->ssdp_fd_ > max_fd)
      max_fd = this->ssdp_fd_;
  }

  const bool tcp_backpressured = (this->state_ == SessionState::STREAMING_TCP && this->tcp_pending_bytes_ > 0);
  const bool watch_client = (this->client_fd_ >= 0) && !tcp_backpressured;
  if (watch_client) {
    FD_SET(this->client_fd_, &rfds);
    if (this->client_fd_ > max_fd)
      max_fd = this->client_fd_;
  }

  const uint32_t effective_poll_ms = tcp_backpressured ? std::min<uint32_t>(poll_timeout_ms, 1u) : poll_timeout_ms;
  struct timeval tv {};
  tv.tv_sec = static_cast<long>(effective_poll_ms / 1000u);
  tv.tv_usec = static_cast<long>((effective_poll_ms % 1000u) * 1000u);

  const int ready = ::select(max_fd + 1, &rfds, nullptr, nullptr, &tv);
  if (ready > 0) {
    if (this->ssdp_fd_ >= 0 && FD_ISSET(this->ssdp_fd_, &rfds)) {
      this->handle_ssdp_readable();
    }
    if (FD_ISSET(this->udp_fd_, &rfds)) {
      this->drain_udp_socket();
    }
    if (FD_ISSET(this->listen_fd_, &rfds)) {
      this->accept_pending_client();
    }
    if (watch_client && this->client_fd_ >= 0 && FD_ISSET(this->client_fd_, &rfds)) {
      if (this->state_ == SessionState::STREAMING_UDP_ISO) {
        this->handle_udp_iso_control_readable();
      } else if (this->state_ == SessionState::STREAMING_TCP) {
        this->handle_tcp_mode_readable();
      }
    }
  } else if (this->state_ == SessionState::STREAMING_UDP_ISO) {
    this->drain_udp_socket();
  }

  const uint64_t now_us = monotonic_micros();
  const bool is_enabled = this->enabled_.load(std::memory_order_acquire);

  // Synchronize UPnP SSDP advertisement with Input Lock (`enabled`) on the socket-owner thread:
  // send `ssdp:byebye` when disabled, and double `ssdp:alive` (0 ms + 1500 ms per UPnP DA 1.1) when enabled!
  if (this->ssdp_was_enabled_ && !is_enabled) {
    this->ssdp_was_enabled_ = false;
    this->ssdp_followup_alive_us_ = 0;
    if (this->cfg_.enable_ssdp && this->ssdp_fd_ >= 0 && this->ssdp_joined_) {
      this->send_ssdp_byebye();
    }
  } else if (!this->ssdp_was_enabled_ && is_enabled) {
    this->ssdp_was_enabled_ = true;
    this->last_ssdp_alive_us_ = 0;
    this->ssdp_followup_alive_us_ = 0;
  }

  if (is_enabled && this->cfg_.enable_ssdp && this->ssdp_fd_ >= 0 && this->ssdp_joined_) {
    if (this->last_ssdp_alive_us_ == 0 || (now_us - this->last_ssdp_alive_us_) >= kSSDPAliveUs) {
      const bool first_announce = (this->last_ssdp_alive_us_ == 0);
      this->last_ssdp_alive_us_ = now_us;
      this->send_ssdp_alive();
      if (first_announce) {
        this->ssdp_followup_alive_us_ = now_us + 1500000ULL;  // Second UPnP DA 1.1 startup alive (+1.5 s)
      }
    } else if (this->ssdp_followup_alive_us_ > 0 && now_us >= this->ssdp_followup_alive_us_) {
      this->ssdp_followup_alive_us_ = 0;
      this->send_ssdp_alive();
    }
  }

  // Pump UDP reorder ring -> AudioSink & check 20 Hz SACK beacon / Clock-Hold expiration
  if (this->state_ == SessionState::STREAMING_UDP_ISO && this->client_fd_ >= 0) {
    this->pump_reorder_ring();

    if (this->state_ == SessionState::STREAMING_UDP_ISO && this->client_fd_ >= 0) {
      if (this->clock_hold_active_ && this->clock_hold_until_us_ > 0 && now_us > this->clock_hold_until_us_) {
        this->close_active_session(false);
        return;
      }

      if ((now_us - this->last_beacon_us_) >= kBeaconIntervalUs) {
        this->last_beacon_us_ = now_us;
        bool xrun = false;
        const uint16_t fill = this->compute_smoothed_fill_permille(xrun);
        uint16_t flags = kAckOK | kAckUDPIso;
        if (xrun)
          flags |= kAckXRUN;

        AckPacket beacon{};
        beacon.ack_seq = this->reorder_ring_.last_played_seq();
        beacon.buffer_fill_permille = fill;
        beacon.status_flags = flags;
        if (!this->send_ack(beacon)) {
          this->close_active_session(false);
          return;
        }

        std::lock_guard<std::mutex> lock(this->telemetry_mu_);
        this->telemetry_.buffer_fill_permille = fill;
      }
    }
  } else if (this->state_ == SessionState::STREAMING_TCP && this->client_fd_ >= 0) {
    if (this->tcp_pending_bytes_ > 0) {
      const size_t rem = this->tcp_pending_bytes_ - this->tcp_pending_offset_;
      const size_t w = this->sink_->write_frames(this->tcp_chunk_buf_ + this->tcp_pending_offset_, rem);
      this->tcp_pending_offset_ += w;
      if (this->tcp_pending_offset_ >= this->tcp_pending_bytes_) {
        this->tcp_pending_bytes_ = 0;
        this->tcp_pending_offset_ = 0;
        bool xrun = false;
        const uint16_t fill = this->compute_smoothed_fill_permille(xrun);
        AckPacket ack{};
        ack.ack_seq = this->tcp_pending_seq_;
        ack.buffer_fill_permille = fill;
        ack.status_flags = kAckOK | (xrun ? kAckXRUN : 0);
        if (!this->send_ack(ack)) {
          this->close_active_session(false);
          return;
        }
        std::lock_guard<std::mutex> lock(this->telemetry_mu_);
        this->telemetry_.buffer_fill_permille = fill;
      }
    }

    if (this->clock_hold_active_ && this->clock_hold_until_us_ > 0 && now_us > this->clock_hold_until_us_) {
      this->close_active_session(false);
    }
  }
}

void SDMLinkServer::accept_pending_client() {
  struct sockaddr_in peer {};
  socklen_t plen = sizeof(peer);
  int fd = ::accept(this->listen_fd_, reinterpret_cast<struct sockaddr *>(&peer), &plen);
  if (fd < 0)
    return;

  apply_audio_socket_qos(fd, true);

  SessionHeader hdr{};
  if (!this->read_session_header(fd, hdr, 2500)) {
    ::close(fd);
    return;
  }

  if (!this->enabled_.load(std::memory_order_relaxed)) {
    uint8_t raw[kAckPacketBytes];
    encode_ack_packet(raw, AckPacket{0, 0, kAckRejected});
    (void) this->write_exact(fd, raw, sizeof(raw), 300);
    ::close(fd);
    return;
  }

  const size_t bps = wire_bytes_per_sample(hdr.format);
  const bool fmt_is_native_dsd = (hdr.format == WIRE_FMT_DSD_U32_BE || hdr.format == WIRE_FMT_DSD_U32_LE);
  const bool is_dsd = ((hdr.flags & kFlagDSD) != 0) || fmt_is_native_dsd;
  const bool is_dop = !is_dsd && ((hdr.flags & kFlagDoP) != 0) && (hdr.format == WIRE_FMT_S32_LE);

  bool valid = (bps > 0) && (hdr.channels >= 1 && hdr.channels <= this->cfg_.max_channels) && (hdr.sample_rate >= 8000);
  if (valid) {
    if (fmt_is_native_dsd) {
      if (this->cfg_.dsd_mode == DSDMode::REJECT) {
        valid = false;
      } else if (this->cfg_.max_dsd_multiplier > 0) {
        const uint32_t max_dsd_frame_rate = (static_cast<uint32_t>(this->cfg_.max_dsd_multiplier) / 64u) * 96000u;
        if (hdr.sample_rate > max_dsd_frame_rate)
          valid = false;
      }
    } else if (hdr.sample_rate > this->cfg_.max_pcm_rate) {
      valid = false;
    }
  }

  StreamConfig candidate{};
  candidate.wire_format = hdr.format;
  candidate.channels = hdr.channels;
  candidate.sample_rate = hdr.sample_rate;
  candidate.is_dsd = is_dsd;
  candidate.is_dop = is_dop;
  candidate.clock_hold_ms = hdr.effective_clock_hold_ms(this->cfg_.default_clock_hold_ms);

  if (!valid || !this->sink_->supports(candidate)) {
    uint8_t raw[kAckPacketBytes];
    encode_ack_packet(raw, AckPacket{0, 0, kAckRejected});
    (void) this->write_exact(fd, raw, sizeof(raw), 300);
    ::close(fd);
    return;
  }

  // Valid new session: cleanly preempt any prior active client
  this->close_active_session(true);

  char ip_buf[INET_ADDRSTRLEN] = {};
  inet_ntop(AF_INET, &peer.sin_addr, ip_buf, sizeof(ip_buf));
  char client_label[64] = {};
  std::snprintf(client_label, sizeof(client_label), "%s:%u", ip_buf, static_cast<unsigned>(ntohs(peer.sin_port)));

  this->client_fd_ = fd;
  set_socket_nonblocking(this->client_fd_, true);

  {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.active = true;
    this->telemetry_.client = client_label;
    this->telemetry_.stream_verified = false;
    this->telemetry_.stream_crc32.clear();
  }

  if (!this->begin_segment(hdr, false, false)) {
    uint8_t raw[kAckPacketBytes];
    encode_ack_packet(raw, AckPacket{0, 0, kAckRejected});
    (void) this->write_exact(this->client_fd_, raw, sizeof(raw), 300);
    this->close_active_session(true);
  }
}

bool SDMLinkServer::begin_segment(const SessionHeader &hdr, bool is_reconfig, bool same_track_switch) {
  const size_t bps = wire_bytes_per_sample(hdr.format);
  if (bps == 0 || hdr.channels == 0 || hdr.channels > this->cfg_.max_channels || hdr.sample_rate < 8000)
    return false;

  const bool fmt_is_native_dsd = (hdr.format == WIRE_FMT_DSD_U32_BE || hdr.format == WIRE_FMT_DSD_U32_LE);
  if (fmt_is_native_dsd && this->cfg_.dsd_mode == DSDMode::REJECT)
    return false;
  if (!fmt_is_native_dsd && hdr.sample_rate > this->cfg_.max_pcm_rate)
    return false;

  StreamConfig next_cfg{};
  next_cfg.wire_format = hdr.format;
  next_cfg.channels = hdr.channels;
  next_cfg.sample_rate = hdr.sample_rate;
  next_cfg.is_dsd = ((hdr.flags & kFlagDSD) != 0) || fmt_is_native_dsd;
  next_cfg.is_dop = !next_cfg.is_dsd && ((hdr.flags & kFlagDoP) != 0) && (hdr.format == WIRE_FMT_S32_LE);
  next_cfg.clock_hold_ms = hdr.effective_clock_hold_ms(this->cfg_.default_clock_hold_ms);

  if (!this->sink_->supports(next_cfg))
    return false;

  bool gapless = false;
  if (is_reconfig && this->sink_open_ && this->active_stream_.matches_hardware(next_cfg)) {
    gapless = true;
    this->sink_->set_clock_hold(false);
  } else {
    if (this->sink_open_) {
      if (same_track_switch) {
        // Live DSP rate/mode switch on the currently playing track (sdm-ctl v0.8.7):
        // discard stale buffered old-rate audio immediately instead of waiting for drain!
        this->sink_->discard_queued();
      } else {
        this->sink_->drain_queued(120);
      }
    }
    if (!this->sink_->configure_stream(next_cfg, gapless))
      return false;
    if (!is_reconfig || same_track_switch)
      gapless = false;
    this->smoothed_fill_permille_ = -1.0f;
  }

  this->sink_->reset_segment_crc();
  this->sink_open_ = true;
  this->active_stream_ = next_cfg;
  this->active_stream_name_ = hdr.stream_name;
  this->check_crc_ = (hdr.flags & kFlagCRC32) != 0;
  this->want_stream_crc_ = (hdr.flags & kFlagStreamCRC) != 0;
  this->clock_hold_active_ = false;
  this->clock_hold_seq_ = 0;
  this->clock_hold_until_us_ = 0;
  this->seg_wire_bytes_ = 0;
  this->seg_packets_ = 0;
  this->tcp_pending_bytes_ = 0;
  this->tcp_pending_offset_ = 0;
  this->tcp_pending_seq_ = 0;

  const bool want_udp_iso = (hdr.flags & kFlagUDPIso) != 0;
  uint16_t ack_flags = kAckOK;
  if (gapless)
    ack_flags |= kAckGapless;
  if (this->want_stream_crc_)
    ack_flags |= kAckStreamCRC;

  uint32_t ack_seq = 0;
  if (want_udp_iso) {
    ack_flags |= kAckUDPIso;
    this->active_session_id_ = this->alloc_session_id();
    const size_t frame_bytes = bps * hdr.channels;
    this->reorder_ring_.reset_for_stream(next_cfg.is_dsd, next_cfg.is_dop, next_cfg.channels,
                                         optimal_udp_payload_bytes(frame_bytes));
    while (::recv(this->udp_fd_, this->udp_rx_buf_, sizeof(this->udp_rx_buf_), MSG_DONTWAIT) > 0) {
    }
    ack_seq = encode_handshake_udp(this->active_session_id_, this->bound_udp_port_.load(std::memory_order_relaxed));
    this->state_ = SessionState::STREAMING_UDP_ISO;
    this->last_beacon_us_ = monotonic_micros();
  } else {
    this->active_session_id_ = 0;
    this->state_ = SessionState::STREAMING_TCP;
  }

  if (!this->send_ack(AckPacket{ack_seq, 0, ack_flags}))
    return false;

  {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.active = true;
    this->telemetry_.clock_hold = false;
    this->telemetry_.is_dsd = next_cfg.is_dsd || next_cfg.is_dop;
    this->telemetry_.is_dop = next_cfg.is_dop || (fmt_is_native_dsd && this->cfg_.dsd_mode == DSDMode::DOP);
    this->telemetry_.sample_rate = next_cfg.sample_rate;
    this->telemetry_.channels = next_cfg.channels;
    this->telemetry_.transport = want_udp_iso ? "udp-iso" : "tcp";
    this->telemetry_.stream_name =
        hdr.stream_name.empty() ? ("SDM-Link (" + this->telemetry_.client + ")") : hdr.stream_name;
    this->telemetry_.format_name = wire_format_name(hdr.format, next_cfg.is_dop);
    this->telemetry_.segments++;
  }
  return true;
}

void SDMLinkServer::close_active_session(bool abort_sink) {
  if (this->state_ == SessionState::STREAMING_UDP_ISO) {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.retransmits += this->reorder_ring_.retransmitted();
    this->telemetry_.substituted += this->reorder_ring_.substituted();
  }

  this->active_session_id_ = 0;
  this->active_stream_name_.clear();
  this->state_ = SessionState::IDLE;
  this->clock_hold_active_ = false;
  this->clock_hold_seq_ = 0;
  this->clock_hold_until_us_ = 0;
  this->smoothed_fill_permille_ = -1.0f;
  this->tcp_pending_bytes_ = 0;
  this->tcp_pending_offset_ = 0;
  this->tcp_pending_seq_ = 0;

  if (this->client_fd_ >= 0) {
    ::close(this->client_fd_);
    this->client_fd_ = -1;
  }

  if (this->sink_open_ && this->sink_ != nullptr) {
    this->sink_->set_clock_hold(false);
    this->sink_->stop_stream(abort_sink);
    this->sink_open_ = false;
  }

  std::lock_guard<std::mutex> lock(this->telemetry_mu_);
  this->telemetry_.active = false;
  this->telemetry_.clock_hold = false;
  this->telemetry_.buffer_fill_permille = 0;
  this->telemetry_.sample_rate = 0;
  this->telemetry_.channels = 0;
  this->telemetry_.is_dsd = false;
  this->telemetry_.is_dop = false;
  this->telemetry_.transport.clear();
  this->telemetry_.client.clear();
  this->telemetry_.stream_name.clear();
  this->telemetry_.format_name.clear();
}

void SDMLinkServer::drain_udp_socket() {
  for (int batch = 0; batch < 64; ++batch) {
    const ssize_t n = ::recv(this->udp_fd_, this->udp_rx_buf_, sizeof(this->udp_rx_buf_), MSG_DONTWAIT);
    if (n <= 0)
      break;

    if (this->state_ != SessionState::STREAMING_UDP_ISO || this->active_session_id_ == 0)
      continue;

    UDPPacketHeader hdr{};
    const uint8_t *payload = nullptr;
    if (!parse_udp_packet(this->udp_rx_buf_, static_cast<size_t>(n), hdr, payload))
      continue;
    if (hdr.session_id != this->active_session_id_)
      continue;

    const size_t frame_bytes =
        wire_bytes_per_sample(this->active_stream_.wire_format) * static_cast<size_t>(this->active_stream_.channels);
    if (hdr.payload_len > 0 && frame_bytes > 0 && (hdr.payload_len % frame_bytes) != 0)
      continue;

    if (this->check_crc_ && hdr.payload_len > 0) {
      if (crc32_ieee(payload, hdr.payload_len) != hdr.crc32) {
        std::lock_guard<std::mutex> lock(this->telemetry_mu_);
        this->telemetry_.crc_errors++;
        continue;
      }
    }

    this->reorder_ring_.push(hdr.seq, hdr.flags, payload, hdr.payload_len, monotonic_micros());
    this->seg_packets_++;
    {
      std::lock_guard<std::mutex> lock(this->telemetry_mu_);
      this->telemetry_.packets++;
    }
  }
}

void SDMLinkServer::pump_reorder_ring() {
  const uint64_t now_us = monotonic_micros();
  for (int iter = 0; iter < 16; ++iter) {
    const size_t space = this->sink_->writable_bytes();
    if (space < kMaxUDPPayload) {
      // Downstream audio ring is temporarily saturated (e.g. large DSP burst):
      // never block the TCP/UDP control loop (avoids full-pipe deadlock on TCP drop / SDMR!),
      // while still probing for missing gaps so Selective NACK ARQ stays responsive.
      const auto nack = this->reorder_ring_.peek_nack(now_us);
      if (nack.nack_count > 0 && this->client_fd_ >= 0) {
        AckPacket pkt{nack.nack_seq, nack.nack_count, static_cast<uint16_t>(kAckNACK | kAckUDPIso)};
        if (!this->send_ack(pkt)) {
          this->close_active_session(false);
        }
      }
      return;
    }

    const size_t batch_cap = std::min<size_t>(space, sizeof(this->pop_batch_buf_));
    const auto res = this->reorder_ring_.pop_batch(this->pop_batch_buf_, batch_cap, now_us);

    if (res.nack_count > 0 && this->client_fd_ >= 0) {
      AckPacket nack{};
      nack.ack_seq = res.nack_seq;
      nack.buffer_fill_permille = res.nack_count;
      nack.status_flags = kAckNACK | kAckUDPIso;
      if (!this->send_ack(nack)) {
        this->close_active_session(false);
        return;
      }
    }

    if (res.bytes > 0) {
      const size_t written = this->sink_->write_frames(this->pop_batch_buf_, res.bytes);
      this->seg_wire_bytes_ += written;

      // Only exit Clock-Hold once post-pause resume packets (seq >= clock_hold_seq_) arrive;
      // pre-hold in-flight UDP datagrams (seq < clock_hold_seq_) drain cleanly without cancelling hold!
      if (this->clock_hold_active_ &&
          (this->clock_hold_seq_ == 0 || this->reorder_ring_.last_played_seq() >= this->clock_hold_seq_)) {
        this->clock_hold_active_ = false;
        this->clock_hold_seq_ = 0;
        this->sink_->set_clock_hold(false);
        std::lock_guard<std::mutex> lock(this->telemetry_mu_);
        this->telemetry_.clock_hold = false;
      }
    }

    if (res.done || res.bytes == 0)
      break;
  }
}

void SDMLinkServer::wait_and_flush_udp_tail(uint32_t target_eos_seq, uint32_t max_wait_ms) {
  if (target_eos_seq > 1) {
    const uint64_t deadline_us = monotonic_micros() + static_cast<uint64_t>(max_wait_ms) * 1000ULL;
    while (monotonic_micros() < deadline_us) {
      this->drain_udp_socket();
      this->pump_reorder_ring();
      if (this->reorder_ring_.last_played_seq() + 1 >= target_eos_seq)
        break;
      struct timeval tv {
        0, 1500
      };
      ::select(this->udp_fd_ + 1, nullptr, nullptr, nullptr, &tv);
    }
  }
  this->reorder_ring_.mark_eos();
  this->pump_reorder_ring();
}

void SDMLinkServer::handle_udp_iso_control_readable() {
  PacketHeader ph{};
  if (!this->read_packet_header(this->client_fd_, ph, 500)) {
    // Peer closed TCP control connection -> immediate RFC 8085 cleanup without blocking on full pipe!
    if (this->sink_ != nullptr && this->sink_->writable_bytes() >= kMaxUDPPayload) {
      this->wait_and_flush_udp_tail(0, 10);
    }
    this->close_active_session(true);
    return;
  }

  if (ph.payload_len != 0) {
    uint32_t rem = ph.payload_len;
    while (rem > 0) {
      const size_t chunk = std::min<size_t>(rem, sizeof(this->tcp_chunk_buf_));
      if (!this->read_exact(this->client_fd_, this->tcp_chunk_buf_, chunk, 500)) {
        this->close_active_session(true);
        return;
      }
      rem -= static_cast<uint32_t>(chunk);
    }
    return;
  }

  switch (ph.crc32) {
    case kCtrlMagicVerify: {
      uint8_t crc_raw[4];
      if (!this->read_exact(this->client_fd_, crc_raw, sizeof(crc_raw), 1000)) {
        this->close_active_session(false);
        return;
      }
      const uint32_t expected_crc = read_be32(crc_raw);
      this->wait_and_flush_udp_tail(ph.seq, 80);

      uint32_t dma_crc = 0;
      const bool matched = this->sink_->verify_and_reset_stream_crc(
          expected_crc, this->seg_wire_bytes_, this->reorder_ring_.substituted(), 250, dma_crc);
      this->seg_wire_bytes_ = 0;

      char hex_buf[16] = {};
      std::snprintf(hex_buf, sizeof(hex_buf), "0x%08X", static_cast<unsigned>(dma_crc));
      {
        std::lock_guard<std::mutex> lock(this->telemetry_mu_);
        this->telemetry_.stream_verified = matched;
        this->telemetry_.stream_crc32 = hex_buf;
      }

      AckPacket reply{};
      reply.ack_seq = dma_crc;
      reply.buffer_fill_permille = matched ? 1 : 0;
      reply.status_flags = kAckOK | kAckUDPIso | kAckVerified;
      if (!this->send_ack(reply)) {
        this->close_active_session(false);
      }
      break;
    }

    case kCtrlMagicHold: {
      uint32_t hold_ms = this->active_stream_.clock_hold_ms;
      if (hold_ms == 0)
        hold_ms = this->cfg_.default_clock_hold_ms > 0 ? this->cfg_.default_clock_hold_ms : kDefaultClockHoldMs;
      this->clock_hold_until_us_ = monotonic_micros() + static_cast<uint64_t>(hold_ms) * 1000ULL;
      this->clock_hold_seq_ = ph.seq;
      this->clock_hold_active_ = true;
      this->sink_->set_clock_hold(true);
      std::lock_guard<std::mutex> lock(this->telemetry_mu_);
      this->telemetry_.clock_hold = true;
      break;
    }

    case kCtrlMagicReconfig: {
      SessionHeader next_hdr{};
      if (!this->read_session_header(this->client_fd_, next_hdr, 2000)) {
        this->close_active_session(false);
        return;
      }
      this->clock_hold_active_ = false;
      this->clock_hold_seq_ = 0;
      this->sink_->set_clock_hold(false);

      const bool next_native_dsd =
          (next_hdr.format == WIRE_FMT_DSD_U32_BE || next_hdr.format == WIRE_FMT_DSD_U32_LE);
      const bool next_dsd = ((next_hdr.flags & kFlagDSD) != 0) || next_native_dsd;
      const bool next_dop = !next_dsd && ((next_hdr.flags & kFlagDoP) != 0) && (next_hdr.format == WIRE_FMT_S32_LE);

      const bool same_track_param_change =
          !this->active_stream_name_.empty() && (next_hdr.stream_name == this->active_stream_name_) &&
          (next_hdr.sample_rate != this->active_stream_.sample_rate ||
           next_hdr.format != this->active_stream_.wire_format || next_hdr.channels != this->active_stream_.channels ||
           next_dsd != this->active_stream_.is_dsd || next_dop != this->active_stream_.is_dop);

      if (same_track_param_change) {
        // Immediately invalidate old SessionID so in-flight old-rate UDP datagrams cannot touch the ring
        this->active_session_id_ = 0;
      } else {
        this->wait_and_flush_udp_tail(ph.seq, 60);
      }

      {
        std::lock_guard<std::mutex> lock(this->telemetry_mu_);
        this->telemetry_.retransmits += this->reorder_ring_.retransmitted();
        this->telemetry_.substituted += this->reorder_ring_.substituted();
      }

      if (!this->begin_segment(next_hdr, true, same_track_param_change)) {
        (void) this->send_ack(AckPacket{0, 0, kAckRejected});
        this->close_active_session(true);
      }
      break;
    }

    case kCtrlMagicEOS:
    default: {
      this->clock_hold_active_ = false;
      this->sink_->set_clock_hold(false);
      this->wait_and_flush_udp_tail(ph.seq, 60);
      this->close_active_session(false);
      break;
    }
  }
}

void SDMLinkServer::handle_tcp_mode_readable() {
  PacketHeader ph{};
  if (!this->read_packet_header(this->client_fd_, ph, 1500)) {
    this->close_active_session(true);
    return;
  }

  if (ph.payload_len == 0) {
    switch (ph.crc32) {
      case kCtrlMagicVerify: {
        uint8_t crc_raw[4];
        if (!this->read_exact(this->client_fd_, crc_raw, sizeof(crc_raw), 1000)) {
          this->close_active_session(false);
          return;
        }
        const uint32_t expected_crc = read_be32(crc_raw);
        uint32_t dma_crc = 0;
        const bool matched =
            this->sink_->verify_and_reset_stream_crc(expected_crc, this->seg_wire_bytes_, 0, 250, dma_crc);
        this->seg_wire_bytes_ = 0;

        char hex_buf[16] = {};
        std::snprintf(hex_buf, sizeof(hex_buf), "0x%08X", static_cast<unsigned>(dma_crc));
        {
          std::lock_guard<std::mutex> lock(this->telemetry_mu_);
          this->telemetry_.stream_verified = matched;
          this->telemetry_.stream_crc32 = hex_buf;
        }

        if (!this->send_ack(AckPacket{dma_crc, static_cast<uint16_t>(matched ? 1 : 0), kAckOK | kAckVerified})) {
          this->close_active_session(false);
        }
        return;
      }

      case kCtrlMagicReconfig: {
        SessionHeader next_hdr{};
        if (!this->read_session_header(this->client_fd_, next_hdr, 2000)) {
          this->close_active_session(false);
          return;
        }
        this->clock_hold_active_ = false;
        this->sink_->set_clock_hold(false);

        const bool next_native_dsd =
            (next_hdr.format == WIRE_FMT_DSD_U32_BE || next_hdr.format == WIRE_FMT_DSD_U32_LE);
        const bool next_dsd = ((next_hdr.flags & kFlagDSD) != 0) || next_native_dsd;
        const bool next_dop =
            !next_dsd && ((next_hdr.flags & kFlagDoP) != 0) && (next_hdr.format == WIRE_FMT_S32_LE);

        const bool same_track_param_change =
            !this->active_stream_name_.empty() && (next_hdr.stream_name == this->active_stream_name_) &&
            (next_hdr.sample_rate != this->active_stream_.sample_rate ||
             next_hdr.format != this->active_stream_.wire_format || next_hdr.channels != this->active_stream_.channels ||
             next_dsd != this->active_stream_.is_dsd || next_dop != this->active_stream_.is_dop);

        if (!this->begin_segment(next_hdr, true, same_track_param_change)) {
          (void) this->send_ack(AckPacket{0, 0, kAckRejected});
          this->close_active_session(true);
        }
        return;
      }

      case kCtrlMagicHold: {
        uint32_t hold_ms = this->active_stream_.clock_hold_ms;
        if (hold_ms == 0)
          hold_ms = this->cfg_.default_clock_hold_ms > 0 ? this->cfg_.default_clock_hold_ms : kDefaultClockHoldMs;
        this->clock_hold_until_us_ = monotonic_micros() + static_cast<uint64_t>(hold_ms) * 1000ULL;
        this->clock_hold_active_ = true;
        this->sink_->set_clock_hold(true);
        {
          std::lock_guard<std::mutex> lock(this->telemetry_mu_);
          this->telemetry_.clock_hold = true;
        }
        if (!this->send_ack(AckPacket{ph.seq, 0, kAckOK})) {
          this->close_active_session(false);
        }
        return;
      }

      case kCtrlMagicEOS:
      default:
        this->close_active_session(false);
        return;
    }
  }

  const size_t frame_bytes =
      wire_bytes_per_sample(this->active_stream_.wire_format) * static_cast<size_t>(this->active_stream_.channels);
  if (ph.payload_len > kMaxTCPChunkBytes || (frame_bytes > 0 && (ph.payload_len % frame_bytes) != 0)) {
    this->close_active_session(true);
    return;
  }

  if (!this->read_exact(this->client_fd_, this->tcp_chunk_buf_, ph.payload_len, 2500)) {
    this->close_active_session(false);
    return;
  }

  if (this->clock_hold_active_) {
    this->clock_hold_active_ = false;
    this->sink_->set_clock_hold(false);
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.clock_hold = false;
  }

  if (this->check_crc_ && crc32_ieee(this->tcp_chunk_buf_, ph.payload_len) != ph.crc32) {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.crc_errors++;
    return;
  }

  this->seg_packets_ = ph.seq;
  this->seg_wire_bytes_ += ph.payload_len;
  {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    this->telemetry_.packets++;
  }

  const size_t written = this->sink_->write_frames(this->tcp_chunk_buf_, ph.payload_len);
  if (written < ph.payload_len) {
    this->tcp_pending_bytes_ = ph.payload_len;
    this->tcp_pending_offset_ = written;
    this->tcp_pending_seq_ = ph.seq;
    return;
  }

  bool xrun = false;
  const uint16_t fill = this->compute_smoothed_fill_permille(xrun);
  if (!this->send_ack(AckPacket{ph.seq, fill, static_cast<uint16_t>(kAckOK | (xrun ? kAckXRUN : 0))})) {
    this->close_active_session(false);
    return;
  }
  std::lock_guard<std::mutex> lock(this->telemetry_mu_);
  this->telemetry_.buffer_fill_permille = fill;
}

// ============================================================================
// Blocking-with-Timeout Exact Read/Write on Non-Blocking Sockets
// ============================================================================

bool SDMLinkServer::read_exact(int fd, uint8_t *dst, size_t len, uint32_t timeout_ms) {
  if (fd < 0)
    return false;
  size_t got = 0;
  const uint64_t deadline_us = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;

  while (got < len) {
    const ssize_t n = ::recv(fd, dst + got, len - got, 0);
    if (n > 0) {
      got += static_cast<size_t>(n);
      continue;
    }
    if (n == 0)
      return false;

    if (errno == EINTR)
      continue;
    if (errno != EAGAIN && errno != EWOULDBLOCK)
      return false;

    const uint64_t now_us = monotonic_micros();
    if (now_us >= deadline_us)
      return false;

    const uint64_t rem_us = deadline_us - now_us;
    fd_set rfds;
    FD_ZERO(&rfds);
    FD_SET(fd, &rfds);
    struct timeval tv {};
    tv.tv_sec = static_cast<long>(rem_us / 1000000ULL);
    tv.tv_usec = static_cast<long>(rem_us % 1000000ULL);
    if (::select(fd + 1, &rfds, nullptr, nullptr, &tv) <= 0)
      return false;
  }
  return true;
}

bool SDMLinkServer::write_exact(int fd, const uint8_t *src, size_t len, uint32_t timeout_ms) {
  if (fd < 0)
    return false;
  size_t sent = 0;
  const uint64_t deadline_us = monotonic_micros() + static_cast<uint64_t>(timeout_ms) * 1000ULL;

  while (sent < len) {
    const ssize_t n = ::send(fd, src + sent, len - sent, MSG_NOSIGNAL);
    if (n > 0) {
      sent += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR)
      continue;
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
      return false;

    const uint64_t now_us = monotonic_micros();
    if (now_us >= deadline_us)
      return false;

    const uint64_t rem_us = deadline_us - now_us;
    fd_set wfds;
    FD_ZERO(&wfds);
    FD_SET(fd, &wfds);
    struct timeval tv {};
    tv.tv_sec = static_cast<long>(rem_us / 1000000ULL);
    tv.tv_usec = static_cast<long>(rem_us % 1000000ULL);
    if (::select(fd + 1, nullptr, &wfds, nullptr, &tv) <= 0)
      return false;
  }
  return true;
}

bool SDMLinkServer::send_ack(const AckPacket &ack) {
  uint8_t raw[kAckPacketBytes];
  encode_ack_packet(raw, ack);
  return this->write_exact(this->client_fd_, raw, sizeof(raw), 400);
}

bool SDMLinkServer::read_session_header(int fd, SessionHeader &out_hdr, uint32_t timeout_ms) {
  uint8_t raw[kSessionFixedBytes];
  if (!this->read_exact(fd, raw, sizeof(raw), timeout_ms))
    return false;

  if (std::memcmp(raw, kMagicSession, 4) != 0)
    return false;
  if (raw[4] != kProtoVersion)
    return false;

  const uint16_t name_len = read_be16(raw + 30);
  if (name_len > kMaxStreamNameLen)
    return false;

  out_hdr.version = raw[4];
  out_hdr.flags = raw[5];
  out_hdr.format = read_be16(raw + 6);
  out_hdr.channels = read_be16(raw + 8);
  out_hdr.sample_rate = read_be32(raw + 10);
  out_hdr.period_frames = read_be32(raw + 14);
  out_hdr.clock_hold_ms = read_be16(raw + 18);
  out_hdr.stream_name.clear();

  if (name_len > 0) {
    out_hdr.stream_name.resize(name_len);
    if (!this->read_exact(fd, reinterpret_cast<uint8_t *>(&out_hdr.stream_name[0]), name_len, timeout_ms))
      return false;
  }
  return true;
}

bool SDMLinkServer::read_packet_header(int fd, PacketHeader &out_ph, uint32_t timeout_ms) {
  uint8_t raw[kTCPHeaderBytes];
  if (!this->read_exact(fd, raw, sizeof(raw), timeout_ms))
    return false;

  out_ph.seq = read_be32(raw);
  out_ph.payload_len = read_be32(raw + 4);
  out_ph.crc32 = read_be32(raw + 8);
  return true;
}

// ============================================================================
// UPnP SSDP Discovery (`urn:sdm-lab:service:SDMLink:1` + `X-SDM-LINK`)
// ============================================================================

bool SDMLinkServer::start_ssdp_socket() {
  int fd = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (fd < 0)
    return false;

  int one = 1;
  (void) setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
#ifdef SO_REUSEPORT
  (void) setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &one, sizeof(one));
#endif
  unsigned char ttl = 4;  // VLAN SSDP-relay friendly (matches sdm-ctl)
  (void) setsockopt(fd, IPPROTO_IP, IP_MULTICAST_TTL, &ttl, sizeof(ttl));
  unsigned char loop = 1;
  (void) setsockopt(fd, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));

  struct sockaddr_in addr {};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(this->cfg_.ssdp_port);

  if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    ::close(fd);
    return false;
  }
  set_socket_nonblocking(fd, true);

  socklen_t alen = sizeof(addr);
  uint16_t actual_ssdp_port = this->cfg_.ssdp_port;
  if (::getsockname(fd, reinterpret_cast<struct sockaddr *>(&addr), &alen) == 0) {
    actual_ssdp_port = ntohs(addr.sin_port);
  }
  this->bound_ssdp_port_.store(actual_ssdp_port, std::memory_order_relaxed);
  this->ssdp_was_enabled_ = this->enabled_.load(std::memory_order_acquire);
  this->ssdp_fd_ = fd;
  return true;
}

std::string SDMLinkServer::build_x_sdm_link_header() const {
  std::string formats = "s16_le,s24_3le,s32_le";
  if (this->cfg_.dsd_mode != DSDMode::REJECT && this->cfg_.max_dsd_multiplier > 0) {
    formats += ",dsd_u32_be,dsd_u32_le";
  }
  char buf[256] = {};
  std::snprintf(buf, sizeof(buf),
                "v1;port=%u;udp_port=%u;transport=udp-iso,tcp;mtu=1360;dsd=%u;pcm=%u;"
                "features=reconfig,clock-hold,stream-crc;formats=%s",
                static_cast<unsigned>(this->bound_tcp_port_.load(std::memory_order_relaxed)),
                static_cast<unsigned>(this->bound_udp_port_.load(std::memory_order_relaxed)),
                static_cast<unsigned>(this->cfg_.dsd_mode == DSDMode::REJECT ? 0 : this->cfg_.max_dsd_multiplier),
                static_cast<unsigned>(this->cfg_.max_pcm_rate), formats.c_str());
  return std::string(buf);
}

void SDMLinkServer::handle_ssdp_readable() {
  char buf[1024];
  struct sockaddr_in src {};
  socklen_t slen = sizeof(src);
  const ssize_t n =
      ::recvfrom(this->ssdp_fd_, buf, sizeof(buf) - 1, MSG_DONTWAIT, reinterpret_cast<struct sockaddr *>(&src), &slen);
  if (n <= 0)
    return;
  // Drain datagram first so select() never spins, then suppress SSDP discovery while Input Lock disables SDM-Link!
  if (!this->enabled_.load(std::memory_order_acquire))
    return;
  buf[n] = '\0';

  const std::string pkt(buf, static_cast<size_t>(n));
  const std::string upper = to_upper_ascii(pkt);
  if (upper.rfind("M-SEARCH ", 0) != 0 || upper.find("SSDP:DISCOVER") == std::string::npos)
    return;

  std::string st_val;
  size_t pos = 0;
  while (pos < pkt.size()) {
    size_t eol = pkt.find('\n', pos);
    if (eol == std::string::npos)
      eol = pkt.size();
    std::string line = trim_ascii(pkt.substr(pos, eol - pos));
    pos = eol + 1;
    const size_t colon = line.find(':');
    if (colon != std::string::npos) {
      std::string key = to_upper_ascii(trim_ascii(line.substr(0, colon)));
      if (key == "ST") {
        st_val = trim_ascii(line.substr(colon + 1));
        break;
      }
    }
  }

  const std::string st_upper = to_upper_ascii(st_val);
  const bool match = (st_upper == "URN:SDM-LAB:SERVICE:SDMLINK:1") ||
                     (st_upper == "URN:SDM-LAB-ORG:SERVICE:SDMLINK:1") || (st_upper == "SSDP:ALL");
  if (!match)
    return;

  std::string ip;
  {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    ip = this->local_ip_;
  }
  if (ip.empty() || ip == "0.0.0.0")
    return;

  const std::string reply_st = (st_upper == "URN:SDM-LAB-ORG:SERVICE:SDMLINK:1")
                                   ? "urn:sdm-lab-org:service:SDMLink:1"
                                   : "urn:sdm-lab:service:SDMLink:1";
  const std::string xlink = this->build_x_sdm_link_header();
  const uint16_t tcp_port = this->bound_tcp_port_.load(std::memory_order_relaxed);

  char resp[832] = {};
  const int rlen = std::snprintf(resp, sizeof(resp),
                                 "HTTP/1.1 200 OK\r\n"
                                 "CACHE-CONTROL: max-age=1800\r\n"
                                 "EXT:\r\n"
                                 "LOCATION: http://%s:%u/sdmlink\r\n"
                                 "SERVER: ESPHome/1.0 UPnP/1.1 SDM-Link/1.0\r\n"
                                 "ST: %s\r\n"
                                 "USN: uuid:%s::%s\r\n"
                                 "X-SDM-LINK: %s\r\n"
                                 "X-SDM-LINK-NAME: %s\r\n"
                                 "BOOTID.UPNP.ORG: 1\r\n"
                                 "CONFIGID.UPNP.ORG: 1\r\n\r\n",
                                 ip.c_str(), static_cast<unsigned>(tcp_port), reply_st.c_str(),
                                 this->cfg_.device_uuid.c_str(), reply_st.c_str(), xlink.c_str(),
                                 this->cfg_.friendly_name.c_str());
  if (rlen > 0 && static_cast<size_t>(rlen) < sizeof(resp)) {
    (void) ::sendto(this->ssdp_fd_, resp, static_cast<size_t>(rlen), 0, reinterpret_cast<struct sockaddr *>(&src),
                    slen);
  }
}

void SDMLinkServer::send_ssdp_alive() {
  if (this->ssdp_fd_ < 0 || !this->enabled_.load(std::memory_order_acquire))
    return;

  std::string ip;
  {
    std::lock_guard<std::mutex> lock(this->telemetry_mu_);
    ip = this->local_ip_;
  }
  if (ip.empty() || ip == "0.0.0.0")
    return;

  const uint16_t dst_port = this->cfg_.ssdp_port > 0 ? this->cfg_.ssdp_port : kSSDPPort;
  struct sockaddr_in dst {};
  dst.sin_family = AF_INET;
  dst.sin_addr.s_addr = inet_addr(kSSDPMulticastIP);
  dst.sin_port = htons(dst_port);

  const char *nt = "urn:sdm-lab:service:SDMLink:1";
  const std::string xlink = this->build_x_sdm_link_header();
  const uint16_t tcp_port = this->bound_tcp_port_.load(std::memory_order_relaxed);

  char msg[832] = {};
  const int mlen = std::snprintf(msg, sizeof(msg),
                                 "NOTIFY * HTTP/1.1\r\n"
                                 "HOST: %s:%u\r\n"
                                 "CACHE-CONTROL: max-age=1800\r\n"
                                 "LOCATION: http://%s:%u/sdmlink\r\n"
                                 "NT: %s\r\n"
                                 "NTS: ssdp:alive\r\n"
                                 "SERVER: ESPHome/1.0 UPnP/1.1 SDM-Link/1.0\r\n"
                                 "USN: uuid:%s::%s\r\n"
                                 "X-SDM-LINK: %s\r\n"
                                 "X-SDM-LINK-NAME: %s\r\n"
                                 "BOOTID.UPNP.ORG: 1\r\n"
                                 "CONFIGID.UPNP.ORG: 1\r\n\r\n",
                                 kSSDPMulticastIP, static_cast<unsigned>(kSSDPPort), ip.c_str(),
                                 static_cast<unsigned>(tcp_port), nt, this->cfg_.device_uuid.c_str(), nt, xlink.c_str(),
                                 this->cfg_.friendly_name.c_str());
  if (mlen > 0 && static_cast<size_t>(mlen) < sizeof(msg)) {
    (void) ::sendto(this->ssdp_fd_, msg, static_cast<size_t>(mlen), 0, reinterpret_cast<struct sockaddr *>(&dst),
                    sizeof(dst));
  }
}

void SDMLinkServer::send_ssdp_byebye() {
  if (this->ssdp_fd_ < 0)
    return;

  const uint16_t dst_port = this->cfg_.ssdp_port > 0 ? this->cfg_.ssdp_port : kSSDPPort;
  struct sockaddr_in dst {};
  dst.sin_family = AF_INET;
  dst.sin_addr.s_addr = inet_addr(kSSDPMulticastIP);
  dst.sin_port = htons(dst_port);

  const char *nt = "urn:sdm-lab:service:SDMLink:1";
  char msg[512] = {};
  const int mlen = std::snprintf(msg, sizeof(msg),
                                 "NOTIFY * HTTP/1.1\r\n"
                                 "HOST: %s:%u\r\n"
                                 "NT: %s\r\n"
                                 "NTS: ssdp:byebye\r\n"
                                 "USN: uuid:%s::%s\r\n"
                                 "BOOTID.UPNP.ORG: 1\r\n"
                                 "CONFIGID.UPNP.ORG: 1\r\n\r\n",
                                 kSSDPMulticastIP, static_cast<unsigned>(kSSDPPort), nt,
                                 this->cfg_.device_uuid.c_str(), nt);
  if (mlen > 0 && static_cast<size_t>(mlen) < sizeof(msg)) {
    (void) ::sendto(this->ssdp_fd_, msg, static_cast<size_t>(mlen), 0, reinterpret_cast<struct sockaddr *>(&dst),
                    sizeof(dst));
  }
}

}  // namespace sdm_link
}  // namespace esphome
