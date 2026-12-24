# `esphome-sdm-link` — SDM-Link v1 External Component for ESPHome

[![CI](https://github.com/1orgar/esphome-sdm-link/actions/workflows/ci.yml/badge.svg)](https://github.com/1orgar/esphome-sdm-link/actions/workflows/ci.yml)
[![Release Firmware](https://github.com/1orgar/esphome-sdm-link/actions/workflows/release.yml/badge.svg)](https://github.com/1orgar/esphome-sdm-link/actions/workflows/release.yml)

Native bit-perfect **[`SDM-Link v1`](https://sdm-lab.org/spec/)** ([IETF `draft-sholokhov-sdmlink-00`](https://datatracker.ietf.org/doc/draft-sholokhov-sdmlink/), official IANA service **`sdmlink`** `tcp`/`udp` `[IANA #1499563]`) isochronous network audio receiver external component for **ESP32 / ESP32-S3 / ESP32-P4 / ESP32-C6** microcontrollers running **ESPHome** (ESP-IDF ≥ 5.0, synced with **`sdm-ctl v0.8.8`**).

Turns an ESP32 board paired with an external I²S DAC (`PCM5102A`, `ES9038Q2M`, `AK4493`, `CS43131`, `MAX98357A`, etc.) into a low-noise, DAC-asynchronous network audio endpoint with native **Home Assistant** telemetry and controls — passing all **7 / 7 RFC conformance checks** (`sdm-ctl --verify-sdm-link`).

---

## Key Features

- **Full `SDM-Link v1` Wire Protocol Stack (`:49153/tcp+udp`)**
  - **Mode A (`FlagUDPIso = 0x08`)** — MTU-locked `1360 B` isochronous UDP datagrams (`16 B` `"SU"` header + `1344 B` frame-aligned payload), **DSCP `EF (0xB8)`** socket QoS, zero-allocation O(1) sequence reorder ring with coalesced **`PopBatch`** draining, instant selective **`AckNACK` ARQ** packet-loss recovery (with phase-preserving `0x05/0xFA` zero-DC DoP & `0x69` Native DSD concealment), and EMA-smoothed **`20 Hz SACK` (`BufferFillPermille`)** buffer telemetry driving the sender's `600‰`-centered PI-PLL pacer against the DAC's local crystal oscillator.
  - **Mode B (`FlagUDPIso = 0x00`)** — synchronous Pure TCP fallback over the persistent control connection.
  - **In-Band `"SDMR"` (`True Gapless`, `Multi-Rate Hot-Switch` & `Generation-Guarded Fast Same-Track DSP Switch`)** — seamless track transitions without interrupting I²S `BCLK`/`LRCLK`/`MCLK` (`AckGapless = 0x0020`), dynamic on-the-fly sample-rate switching, and `< 5 ms` generation-isolated stale-buffer abort when live DSP oversampling/format parameters change mid-track on the same `StreamName` (e.g., **AMR** / HQ NOS live filter switching, immune to late old-segment reader/close races and false `AckXRUN` spikes).
  - **Zero-DC Clock-Hold `"SDMH"` (`~175 ms` Ceiling) & Base-Rate I²S Framing Primer** — keeps the external DAC PLL locked across pauses and track boundaries using even-frame-aligned clickless zero-DC silence (`0x00` PCM, balanced `0x69` Native DSD, alternating `0x05696900` / `0xFA696900` DoP) strictly bounded by a `~175 ms` (`7 × 25 ms`) hold ceiling so DMA/speaker rings never bloat with dead silence, paired with an automatic `20 ms` base-rate (`44.1 / 48.0 kHz` `S32_LE`) MCLK/BCLK framing primer on cold-start `>= 352.8 kHz` NOS, DSD/DoP, and cross-crystal transitions.
  - **End-to-End Bit-Perfect Verification `"SDMV"` (`FlagStreamCRC`)** — computes IEEE 802.3 `CRC-32` directly on the hardware I²S DMA commit slice and verifies 100% bit-exact delivery against the sender's pre-network `StreamCRC32` (`AckVerified = 0x0080`).
- **Two Selectable Audio Backends**
  1. **`mode: i2s_direct` (Default, Recommended)** — direct **ESP-IDF `driver/i2s_std.h`** DMA engine running in a dedicated high-priority FreeRTOS task pinned to `Core 1` (`APP_CPU`) with IRAM-safe I²S ISR (`CONFIG_I2S_ISR_IRAM_SAFE`), **APLL** support, configurable `MCLK` (`128x` / `256x` / `384x` / `512x`), `16 / 24 / 32-bit` PCM up to `384 kHz`, lossless **Native DSD → DoP (`0x05/0xFA`)** packing (`dsd_mode: dop`) or raw 1-bit Native DSD output (`dsd_mode: native`), and hardware `mute_pin` / `dsd_pin` GPIO control.
  2. **`mode: speaker`** — forwards incoming PCM streams into an existing ESPHome `speaker:` pipeline (`i2s_audio`, `resampler`, `mixer`) so the same DAC/amplifier can be shared with Home Assistant TTS announcements.
- **PSRAM-Aware Lock-Free Buffering**
  - Automatically allocates the lock-free SPSC audio jitter ring and UDP ARQ reorder slots in `SPIRAM` when PSRAM is available (e.g., `ESP32-S3` / `ESP32-WROVER` / `ESP32-P4`), keeping internal SRAM free for Wi-Fi and the Home Assistant API stack.
- **Dual Zero-Config Network Discovery**
  - **DNS-SD / mDNS (IANA `sdmlink`)**: advertises official IANA-registered `_sdmlink._tcp.local.` and `_sdmlink._udp.local.` services with `proto=sdmlink-v1`, `udp=iso`, `mtu=1360`, `features=reconfig,clock-hold,stream-crc`, `dsd`, and `pcm` TXT records.
  - **UPnP / SSDP**: built-in `urn:sdm-lab:service:SDMLink:1` multicast responder (`239.255.255.250:1900`, `TTL=4` for cross-VLAN SSDP relays) with `X-SDM-LINK` and `X-SDM-LINK-NAME` headers — works out of the box with [`sdm-ctl --send-sdm-link auto`](https://github.com/1orgar/sdm-ctl).

---

## Quick Start in ESPHome YAML

### Option 1 — Single-Line Import via `packages:` (Component + All Home Assistant Entities)

Override your I²S pins in `substitutions:` and import a ready-made remote package directly from GitHub:

```yaml
substitutions:
  sdm_bclk_pin: GPIO26
  sdm_lrclk_pin: GPIO25
  sdm_dout_pin: GPIO22
  sdm_max_pcm_rate: "192000"

packages:
  # Full package (Direct I2S DMA + HA sensors, status, input lock switch & buttons):
  sdm_link: github://1orgar/esphome-sdm-link/packages/sdm_link_i2s.yaml@main

  # Or minimal transport-only package (zero extra Home Assistant entities):
  # sdm_link: github://1orgar/esphome-sdm-link/packages/sdm_link_i2s_minimal.yaml@main

  # Or ESP32-S3 PSRAM (256 KB) + DSD-over-PCM (DoP up to DSD128 / 384 kHz) package:
  # sdm_link: github://1orgar/esphome-sdm-link/packages/sdm_link_s3_dsd_dop.yaml@main
```

### Option 2 — Direct `external_components:` Configuration (Full Manual Control)

Import `sdm_link` via GitHub shorthand (`@main` or pinned to a release tag such as `@v0.1.0`). Using `framework: type: esp-idf` and `power_save_mode: none` on Wi-Fi is strongly recommended to eliminate modem-sleep UDP jitter:

```yaml
esp32:
  board: esp32dev
  framework:
    type: esp-idf

wifi:
  ssid: !secret wifi_ssid
  password: !secret wifi_password
  power_save_mode: none

mdns:

external_components:
  - source: github://1orgar/esphome-sdm-link@v0.2.1
    components: [sdm_link]

sdm_link:
  id: sdm_rx
  name: "Living Room DAC"
  port: 49153
  mode: i2s_direct
  bclk_pin: GPIO26
  lrclk_pin: GPIO25
  dout_pin: GPIO22
  # mclk_pin: GPIO0          # Optional (for DACs requiring external MCLK)
  # mute_pin:                # Optional (e.g., PCM5102A XSMT soft-mute pin)
  #   number: GPIO21
  #   inverted: true
  use_apll: true
  max_pcm_rate: 192000
  dsd_mode: reject           # reject | dop | native
```

### Option 3 — Adoptable Manifests (`dashboard_import:`) & Pre-Built Releases (`manifest.json`)

- [`firmware/`](firmware/) provides standalone adoptable manifests ([`firmware/esp32-dac.yaml`](firmware/esp32-dac.yaml) and [`firmware/esp32-s3-dac.yaml`](firmware/esp32-s3-dac.yaml)) with `dashboard_import:`, `improv_serial:`, and `captive_portal:`.
- Tagged releases ([Releases](https://github.com/1orgar/esphome-sdm-link/releases)) publish pre-compiled `.factory.bin` and `.ota.bin` images alongside a `manifest.json` compatible with **ESP-Web-Tools** and **ESPHome `update: platform: http_request`**.

Complete example configurations are available in [`examples/`](examples/):
- [`examples/one-line-package.yaml`](examples/one-line-package.yaml) — single-line `packages:` import.
- [`examples/esp32-i2s-dac-direct.yaml`](examples/esp32-i2s-dac-direct.yaml) — classic ESP32 + external I²S DAC + full Home Assistant entity suite.
- [`examples/esp32-s3-psram-dsd-dop.yaml`](examples/esp32-s3-psram-dsd-dop.yaml) — ESP32-S3 with Octal PSRAM (256 KB ring), lossless `DSD64/DSD128 → DoP`, and automatic 12V amplifier trigger relay.
- [`examples/esp32-esphome-speaker.yaml`](examples/esp32-esphome-speaker.yaml) — integration with ESPHome's `speaker:` / `mixer` / `resampler` pipeline.

---

## Configuration Reference (`sdm_link:`)

| Option | Default | Description |
| :--- | :---: | :--- |
| `name` | `friendly_name` | Endpoint display name advertised in SSDP (`X-SDM-LINK-NAME`) and logs |
| `port` | `49153` | TCP control & Mode B fallback listen port |
| `udp_port` | `= port` | Isochronous UDP audio listen port (Mode A) |
| `mode` | `i2s_direct` | `i2s_direct` (direct ESP-IDF I²S DMA) or `speaker` (ESPHome speaker pipeline) |
| `i2s_port` | `0` | Hardware I²S controller index (`0` or `1`) |
| `bclk_pin` | — | I²S Bit Clock GPIO (`BCLK` / `SCK`) |
| `lrclk_pin` (`ws_pin`) | — | I²S Word Select GPIO (`LRCLK` / `WS` / `LCK`) |
| `dout_pin` | — | I²S Data Out GPIO (`DOUT` / `DIN` on DAC) |
| `mclk_pin` | unset | Optional Master Clock GPIO (`MCLK`) |
| `mute_pin` | unset | Optional hardware DAC mute GPIO (supports full pin schema with `inverted: true`) |
| `dsd_pin` | unset | Optional Native DSD mode indicator GPIO (driven `HIGH` during `dsd_mode: native`) |
| `comm_format` | `stand_i2s` | Bus format: `stand_i2s` (Philips), `stand_msb` (Left-Justified), `stand_pcm_short` |
| `slot_bit_width` | `32` | I²S slot width (`32` for lossless MSB-aligned 16/24/32-bit framing, or `16`) |
| `mclk_multiple` | `256` | `MCLK` multiplier (`128`, `256`, `384`, `512`; auto-stepped to `128` above `192 kHz`) |
| `use_apll` | `true` | Use fractional Audio PLL on SoCs with `SOC_I2S_SUPPORTS_APLL` |
| `framing_primer` | `true` | Clock 20 ms base-rate (`44.1/48 kHz` `S32_LE`) MCLK/BCLK primer on `>= 352.8 kHz`, DSD/DoP & cross-grid switches |
| `max_pcm_rate` | `384000` | Maximum accepted PCM sample rate in Hz (`8000..768000`) |
| `dsd_mode` | `reject` | `reject` (PCM/DoP only), `dop` (lossless Native DSD → DoP 2×Fs), `native` (raw 1-bit DSD) |
| `max_dsd_multiplier` | auto | Maximum accepted Native DSD multiplier (`0`, `64`, `128`, `256`, `512`) |
| `buffer_size` | `65536` | SPSC audio ring buffer capacity in bytes (`16384..2097152`, up to `2 MiB` in PSRAM) |
| `target_buffer_ms` | `100` | Nominal buffer window in ms (steered around `600‰` / `60%` by sender PI-PLL) |
| `reorder_slots` | `32` | Power-of-two UDP ARQ reorder ring slots (`16..2048`) |
| `prebuffer_packets` | `8` | Initial UDP datagrams prebuffered before starting DMA output |
| `use_psram` | `true` | Allocate audio & reorder buffers in PSRAM when available |
| `clock_hold_ms` | `5000` | Zero-DC DAC PLL Clock-Hold retention timeout in ms (`0..60000`) |
| `enable_mdns` | `true` | Register `_sdmlink._tcp` via ESP-IDF / ESPHome `mdns:` |
| `enable_ssdp` | `true` | Enable built-in UPnP SSDP discovery responder (`239.255.255.250:1900`) |
| `on_stream_start` | — | ESPHome automation trigger fired when an SDM-Link stream starts |
| `on_stream_stop` | — | ESPHome automation trigger fired when an SDM-Link stream stops |
| `on_xrun` | — | ESPHome automation trigger fired on a hardware buffer underrun (XRUN) |

---

## Home Assistant Entities

- **`binary_sensor`** (`platform: sdm_link`): `active`, `clock_hold`, `is_dsd`, `stream_verified`
- **`sensor`** (`platform: sdm_link`): `sample_rate` (Hz), `buffer_fill` (%), `packets`, `retransmits`, `substituted`, `crc_errors`, `xruns`, `segments`
- **`text_sensor`** (`platform: sdm_link`): `status`, `stream_name`, `format`, `transport`, `client`, `stream_crc32`
- **`switch`** (`platform: sdm_link`): `enabled` (lock/unlock incoming SDM-Link sessions)
- **`button`** (`platform: sdm_link`): `disconnect` (drop active client), `reset_stats` (clear XRUN & ARQ counters)

---

## Conformance Verification & Streaming with `sdm-ctl`

Once your ESP32 is flashed and connected to the network, run the non-intrusive 7-stage RFC conformance verifier (uses silent `0x00` frames) or stream lossless audio from [`sdm-ctl`](https://github.com/1orgar/sdm-ctl):

```bash
# Auto-discover the ESP32 via UPnP SSDP and run the 7-stage RFC conformance audit:
sdm-ctl --verify-sdm-link auto

# Or target an explicit ESP32 IP address:
sdm-ctl --verify-sdm-link 192.168.1.85:49153

# Stream multiple lossless tracks gaplessly (FLAC / WAV / AIFF / DSF / DFF) to the ESP32:
sdm-ctl --send-sdm-link 192.168.1.85:49153 --sdm-source "01.flac,02.flac"
```

### Local Host C++ Engine & RFC Conformance Tests (macOS / Linux)

```bash
make -C tests test
make -C tests verify SDM_CTL_DIR=/path/to/sdm-ctl
```

---

## Specification & References

- **IETF Internet-Draft (`draft-sholokhov-sdmlink-00`):** https://datatracker.ietf.org/doc/draft-sholokhov-sdmlink/
- **IANA Service Name Registry (`sdmlink` `tcp` & `udp`, `[IANA #1499563]`):** https://www.iana.org/assignments/service-names-port-numbers
- **SDM-Link Specification Portal (`sdm-lab.org`):** https://sdm-lab.org/spec/
- **Canonical Reference Sender & Linux ALSA Endpoint (`sdm-ctl`):** https://github.com/1orgar/sdm-ctl

---

## License

[MIT](LICENSE)
