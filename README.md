# `esphome-sdm-link` — ESPHome External Component для протокола `SDM-Link v1`

[![CI](https://github.com/1orgar/esphome-sdm-link/actions/workflows/ci.yml/badge.svg)](https://github.com/1orgar/esphome-sdm-link/actions/workflows/ci.yml)
[![Release Firmware](https://github.com/1orgar/esphome-sdm-link/actions/workflows/release.yml/badge.svg)](https://github.com/1orgar/esphome-sdm-link/actions/workflows/release.yml)

Нативный приёмник бинарного изохронного аудио-протокола **[`SDM-Link v1`](https://sdm-lab.org/spec/)** ([IETF `draft-sholokhov-sdmlink-00`](https://datatracker.ietf.org/doc/draft-sholokhov-sdmlink/)) для микроконтроллеров семейства **ESP32 / ESP32-S3 / ESP32-P4 / ESP32-C6** под управлением **ESPHome** (ESP-IDF ≥ 5.0).

Превращает плату ESP32 с внешним I²S ЦАПом (`PCM5102A`, `ES9038Q2M`, `AK4493`, `CS43131`, `MAX98357A` и др.) в малошумящий bit-perfect сетевой аудио-эндпоинт с интеграцией в **Home Assistant**, проходящий все **7 из 7 этапов RFC-аудита совместимости** (`sdm-ctl --verify-sdm-link`).

---

## Возможности

- **Полный стек `SDM-Link v1` (`:49153/tcp+udp`)**
  - **Mode A (`FlagUDPIso = 0x08`)** — MTU-фиксированные изохронные UDP-датаграммы (`1360 B` = `16 B` `"SU"` + `1344 B` payload), маркировка **DSCP `EF (0xB8)`**, кольцо переупорядочивания без аллокаций в горячем цикле, мгновенный селективный дозапрос потерь **`AckNACK` ARQ** и обратный маяк заполнения буфера **`20 Гц SACK` (`BufferFillPermille`)** для плавной подстройки PI-PLL отправителя под локальный кварц ЦАПа.
  - **Mode B (`FlagUDPIso = 0x00`)** — синхронный Pure TCP fallback в том же управляющем сокете.
  - **In-Band `"SDMR"` (`True Gapless` + `Multi-Rate Hot-Switch`)** — бесшовная смена треков без разрыва I²S BCLK/LRCLK/MCLK (`AckGapless = 0x0020`) и переключение частоты дискретизации на лету внутри одной TCP/UDP-сессии.
  - **Zero-DC Clock-Hold `"SDMH"`** — удержание PLL ЦАПа без щелчков истинной тишиной (`0x00` PCM, `0x69` Native DSD, чередующийся `0x05696900`/`0xFA696900` DoP) на время пауз и межтрековых переходов.
  - **Сквозная верификация бит-перфектности `"SDMV"` (`FlagStreamCRC`)** — побитовый расчёт IEEE 802.3 `CRC-32` непосредственно на срезе записи в I²S DMA и математическая сверка с `StreamCRC32` отправителя (`AckVerified = 0x0080`).
- **Два аудио-бэкенда на выбор**
  1. **`mode: i2s_direct` (по умолчанию, рекомендуется)** — прямой драйвер **ESP-IDF 5.x `driver/i2s_std.h`** в выделенной высокоприоритетной задаче FreeRTOS на `Core 1` (`APP_CPU`), поддержка **APLL**, `MCLK` (`128x`/`256x`/`384x`/`512x`), `16/24/32-bit` PCM до `384 кГц`, упаковки **Native DSD → DoP (`0x05/0xFA`)** без потерь (`dsd_mode: dop`) либо прямого 1-битного вывода (`dsd_mode: native`), аппаратных пинов `mute_pin` и `dsd_pin`.
  2. **`mode: speaker`** — передача PCM-потока в стандартный пайплайн ESPHome `speaker:` (`i2s_audio`, `resampler`, `mixer`) для совместного использования акустики с голосовыми уведомлениями Home Assistant.
- **Автоматическое использование PSRAM**
  - При наличии PSRAM (например, на `ESP32-S3` / `ESP32-WROVER` / `ESP32-P4`) SPSC джиттер-кольцо и буфер ARQ автоматически размещаются в `SPIRAM`, оставляя внутреннюю SRAM свободной для Wi-Fi и стека Home Assistant API.
- **Двойное автообнаружение в сети (`zero-config`)**
  - **DNS-SD / mDNS**: публикация `_sdmlink._tcp.local.` с TXT-записями `proto=sdmlink-v1`, `udp=iso`, `mtu=1360`, `features=reconfig,clock-hold,stream-crc`.
  - **UPnP / SSDP**: встроенный responder `urn:sdm-lab:service:SDMLink:1` (`239.255.255.250:1900`, `TTL=4` для межсетевых VLAN SSDP-релеев) с заголовками `X-SDM-LINK` и `X-SDM-LINK-NAME` — работает с `sdm-ctl --send-sdm-link auto` из коробки.

---

## Способы подключения в ESPHome YAML

### Вариант 1 — В одну строку через `packages:` (компонент + все сенсоры Home Assistant)

Достаточно переопределить пины I²S в `substitutions:` и подключить удалённый пакет из GitHub:

```yaml
substitutions:
  sdm_bclk_pin: GPIO26
  sdm_lrclk_pin: GPIO25
  sdm_dout_pin: GPIO22
  sdm_max_pcm_rate: "192000"

packages:
  # Полный пакет (I2S Direct + сенсоры, статус, кнопка сброса и switch блокировки):
  sdm_link: github://1orgar/esphome-sdm-link/packages/sdm_link_i2s.yaml@main

  # Либо минимальный пакет без лишних сущностей Home Assistant:
  # sdm_link: github://1orgar/esphome-sdm-link/packages/sdm_link_i2s_minimal.yaml@main

  # Либо пакет для ESP32-S3 с PSRAM (256 КБ) и DSD-over-PCM (DoP до DSD128 / 384 кГц):
  # sdm_link: github://1orgar/esphome-sdm-link/packages/sdm_link_s3_dsd_dop.yaml@main
```

### Вариант 2 — Напрямую через `external_components:` (полный ручной контроль)

Подключите репозиторий через GitHub shorthand `github://1orgar/esphome-sdm-link@main` (или привяжите к релизному тегу `@v0.1.0`):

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
  - source: github://1orgar/esphome-sdm-link@main
    components: [sdm_link]

sdm_link:
  id: sdm_rx
  name: "Living Room DAC"
  port: 49153
  mode: i2s_direct
  bclk_pin: GPIO26
  lrclk_pin: GPIO25
  dout_pin: GPIO22
  # mclk_pin: GPIO0          # Опционально (для ЦАПов, требующих внешний MCLK)
  # mute_pin:                # Опционально (например, XSMT на PCM5102A)
  #   number: GPIO21
  #   inverted: true
  use_apll: true
  max_pcm_rate: 192000
  dsd_mode: reject           # reject | dop | native
```

### Вариант 3 — Готовые манифесты с `dashboard_import:` и бинарные релизы (`manifest.json`)

- В папке [`firmware/`](firmware/) лежат готовые самодостаточные манифесты ([`firmware/esp32-dac.yaml`](firmware/esp32-dac.yaml), [`firmware/esp32-s3-dac.yaml`](firmware/esp32-s3-dac.yaml)) с поддержкой `dashboard_import:`, `improv_serial:` и `captive_portal:`.
- При пуше тега `v*` GitHub Actions ([`.github/workflows/release.yml`](.github/workflows/release.yml)) автоматически собирает `.factory.bin`, `.ota.bin` и публикует `manifest.json`, совместимый с **ESP-Web-Tools** и **ESPHome `update: platform: http_request`**.

Готовые примеры находятся в папке [`examples/`](examples/):
- [`examples/one-line-package.yaml`](examples/one-line-package.yaml) — подключение в одну строку через `packages:`.
- [`examples/esp32-i2s-dac-direct.yaml`](examples/esp32-i2s-dac-direct.yaml) — классический ESP32 + внешний I²S ЦАП + полный набор сенсоров Home Assistant.
- [`examples/esp32-s3-psram-dsd-dop.yaml`](examples/esp32-s3-psram-dsd-dop.yaml) — ESP32-S3 с Octal PSRAM (256 КБ буфер), поддержкой `DSD64/DSD128` через `DoP` и триггером питания усилителя.
- [`examples/esp32-esphome-speaker.yaml`](examples/esp32-esphome-speaker.yaml) — вывод в стандартный микшер `speaker:` ESPHome.

---

## Справочник параметров `sdm_link:`

| Параметр | По умолчанию | Описание |
| :--- | :---: | :--- |
| `name` | `friendly_name` | Имя эндпоинта в SSDP (`X-SDM-LINK-NAME`) и логах |
| `port` | `49153` | TCP-порт управления и Mode B fallback |
| `udp_port` | `= port` | UDP-порт изохронного аудиопотока (Mode A) |
| `mode` | `i2s_direct` | `i2s_direct` (прямой ESP-IDF I²S DMA) или `speaker` (пайплайн ESPHome) |
| `i2s_port` | `0` | Номер аппаратного контроллера I²S (`0` или `1`) |
| `bclk_pin` | — | GPIO тактовой линии Bit Clock (`BCLK` / `SCK`) |
| `lrclk_pin` (`ws_pin`) | — | GPIO выбора канала Word Select (`LRCLK` / `WS` / `LCK`) |
| `dout_pin` | — | GPIO выхода данных (`DOUT` / `DIN` на ЦАПе) |
| `mclk_pin` | не задан | Опциональный GPIO мастер-клока (`MCLK`) |
| `mute_pin` | не задан | Опциональный GPIO аппаратного Mute ЦАПа (поддерживает `inverted: true`) |
| `dsd_pin` | не задан | Опциональный GPIO индикации режима Native DSD (`HIGH` при `dsd_mode: native`) |
| `comm_format` | `stand_i2s` | Формат шины: `stand_i2s` (Philips), `stand_msb` (Left-Justified), `stand_pcm_short` |
| `slot_bit_width` | `32` | Разрядность I²S-слота (`32` — безпотерьное MSB-выравнивание 16/24/32 бит; либо `16`) |
| `mclk_multiple` | `256` | Множитель `MCLK` (`128`, `256`, `384`, `512`; авто-снижение до `128` при `> 192 кГц`) |
| `use_apll` | `true` | Использовать прецизионный Audio PLL (на чипах с `SOC_I2S_SUPPORTS_APLL`) |
| `max_pcm_rate` | `384000` | Максимальная принимаемая частота PCM в Гц (`8000..768000`) |
| `dsd_mode` | `reject` | `reject` (только PCM/DoP), `dop` (упаковка Native DSD → DoP 2×Fs), `native` (сырой 1-бит DSD) |
| `max_dsd_multiplier` | авто | Максимальный множитель DSD (`0`, `64`, `128`, `256`, `512`) |
| `buffer_size` | `65536` | Размер SPSC кольца аудио-буфера в байтах (`16384..524288`) |
| `target_buffer_ms` | `100` | Целевое окно буферизации в мс (удерживается на уровне `~65%` PI-PLL отправителя) |
| `reorder_slots` | `32` | Число слотов ARQ-кольца UDP (`16`, `32`, `64`, `128`) |
| `prebuffer_packets` | `8` | Число стартовых UDP-пакетов до начала чтения в DMA |
| `use_psram` | `true` | Размещать буферы в PSRAM при её наличии |
| `clock_hold_ms` | `5000` | Длительность удержания PLL ЦАПа тишиной в мс (`0..60000`) |
| `enable_mdns` | `true` | Публиковать `_sdmlink._tcp` через компонент `mdns:` |
| `enable_ssdp` | `true` | Включить встроенный UPnP SSDP responder (`239.255.255.250:1900`) |
| `on_stream_start` | — | Автоматизация ESPHome при старте аудиопотока |
| `on_stream_stop` | — | Автоматизация ESPHome при завершении аудиопотока |
| `on_xrun` | — | Автоматизация ESPHome при опустошении DMA-буфера (XRUN) |

---

## Сущности Home Assistant

- **`binary_sensor`** (`platform: sdm_link`): `active`, `clock_hold`, `is_dsd`, `stream_verified`
- **`sensor`** (`platform: sdm_link`): `sample_rate` (Hz), `buffer_fill` (%), `packets`, `retransmits`, `substituted`, `crc_errors`, `xruns`, `segments`
- **`text_sensor`** (`platform: sdm_link`): `status`, `stream_name`, `format`, `transport`, `client`, `stream_crc32`
- **`switch`** (`platform: sdm_link`): `enabled` (блокировка/разрешение приёма потоков SDM-Link)
- **`button`** (`platform: sdm_link`): `disconnect` (сброс активного клиента), `reset_stats` (обнуление счётчиков XRUN/ARQ)

---

## Проверка совместимости и стриминг с `sdm-ctl`

После прошивки ESP32 вы можете запустить эталонный 7-этапный аудит совместимости RFC (использует 100% беззвучные кадры `0x00`) и отправить поток с вашего Mac / Linux ПК:

```bash
# Автопоиск ESP32 по SSDP и запуск 7-этапного RFC-верификатора:
sdm-ctl --verify-sdm-link auto

# Или по явному IP-адресу ESP32:
sdm-ctl --verify-sdm-link 192.168.1.85:49153

# Бесшовный Gapless-стриминг FLAC / WAV / AIFF / DSF / DFF альбома на ESP32:
sdm-ctl --send-sdm-link 192.168.1.85:49153 --sdm-source "01.flac,02.flac"
```

### Локальные host-тесты движка C++ (macOS / Linux без железа ESP32)

```bash
make -C tests test
make -C tests verify SDM_CTL_DIR=/path/to/sdm-ctl
```

---

## Лицензия

[MIT](LICENSE)
