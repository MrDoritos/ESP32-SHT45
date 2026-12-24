# Drybox Sensor Hub — Design Document

| Field | Value |
| --- | --- |
| **Release Baseline** | [`v1.0.0`](https://github.com/MrDoritos/ESP32-SHT45/releases/tag/v1.0.0) (`c867a73` — *Single Remote Station*) |
| **Status** | Stable single-sender baseline (reference for reviewers & contributors) |
| **Hardware** | 2× ESP32-C3 SuperMini (4 MB flash), SHT45 (I2C `0x44`), protected 4.20 V 18650 (Node A) |
| **SDK / Toolchain** | Native **ESP-IDF v5.3+** (`espressif/mdns ^1.3.0`), host `gcc` (C11) for unit tests |

---

## 1. Purpose, Goals & Non-Goals

### Goals

- **Ultra-low-power wireless sensing (Node A):** Wake from deep sleep on a configurable interval (`10..86400 s`), read high-repeatability temperature and relative humidity from an SHT45 (plus optional battery voltage), transmit a single encrypted ESP-NOW frame, receive an optional config ACK, and return to sleep.
- **Reliable always-on ingestion & serving (Node B):** Stay associated to home Wi-Fi with modem sleep disabled (`WIFI_PS_NONE`), synchronize wall-clock time via SNTP, advertise `http://drybox-hub.local` over mDNS, store years of telemetry in a power-loss-resilient NOR flash ring buffer, and serve both a REST API and a self-contained web dashboard.
- **Simple, zero-dependency operations:** Single-workspace layout, zero external CDNs, persistent history across firmware updates, and host-runnable unit tests for critical CRC and flash-storage invariants.

### Non-Goals (`v1.0.0`)

- **Multi-sender routing / per-node partitions:** `v1.0.0` targets **one** Node A sender paired to **one** Node B receiver (see [§11](#11-known-limitations--future-extension-points) for scaling notes).
- **Wireless dual-OTA:** Both nodes use a single `factory` app partition to maximize ring-buffer capacity on 4 MB flash.
- **TLS / HTTPS / auth:** Designed for a trusted home LAN; plain HTTP keeps app flash small and avoids certificate lifecycle overhead.
- **Onboard charging or fuel gauge:** The 18650 is protected and charged externally.

---

## 2. System Architecture

```mermaid
flowchart LR
    subgraph NodeA["Node A: Drybox Sensor (ESP32-C3, 18650)"]
        SHT["SHT45 (I2C 0x44, GPIO6/7)"]
        ADC["Optional Vbat Divider (GPIO0, ADC1_CH0)"]
        BTN["Optional Wake Btn (GPIO4)"]
        AMAIN["app_main() + RTC_DATA_ATTR"]
        SHT --> AMAIN
        ADC --> AMAIN
        BTN --> AMAIN
    end

    subgraph NodeB["Node B: Receiver / Web Host (ESP32-C3, USB)"]
        ESPNOW["ESP-NOW RX CB (Wi-Fi Task)"]
        Q["rx_queue (16 slots)"]
        STASK["storage_task (prio 3)"]
        BACKLOG["NTP RAM Backlog (32 slots)"]
        RB["ringbuf Partition (2.6875 MB, 688 sectors)"]
        HTTPD["esp_http_server (:80)"]
        UI["Embedded index.html.gz (~10.6 KB)"]
        ESPNOW --> Q --> STASK
        STASK --> BACKLOG --> RB
        STASK --> RB
        RB <--> HTTPD
        UI --> HTTPD
    end

    ROUTER["Home Wi-Fi Router (2.4 GHz, fixed ch 1/6/11)"]
    CLIENT["Browser / curl Client"]

    AMAIN <-->|"Encrypted ESP-NOW (PMK+LMK)"| ESPNOW
    NodeB <-->|"WIFI_MODE_STA, WIFI_PS_NONE, SNTP"| ROUTER
    CLIENT <-->|"HTTP / mDNS (drybox-hub.local)"| HTTPD
```

### Wake-to-Storage Sequence

```mermaid
sequenceDiagram
    participant A as Node A (Sensor)
    participant B_CB as Node B (ESP-NOW RX CB)
    participant B_ST as Node B (storage_task)
    participant F as Flash (ringbuf)

    A->>A: Validate RTC state (magic + CRC16), fallback NVS
    A->>A: Read SHT45 (0xFD, 12 ms) + optional ADC1_CH0
    A->>A: Minimal Wi-Fi STA init (nvs_enable=0, no netif/DHCP)
    A->>B_CB: telemetry_pkt_t (28 B, encrypted)
    B_CB-->>A: Cached ack_cfg_pkt_t (12 B, immediate)
    B_CB->>B_ST: xQueueSend(rx_queue, timeout=0)
    A->>A: Apply newer cfg_seq (write NVS only on change)
    A->>A: Deinit radio, release GPIO6/7, run 1-shot flags, sleep
    B_ST->>B_ST: Update rx_count, missed_seq, active/pending cfg
    alt SNTP synced
        B_ST->>F: Flush NTP backlog + append 16 B sample_rec_t
    else Pre-SNTP
        B_ST->>B_ST: Store in 32-slot RAM backlog
    end
```

---

## 3. Repository Layout

```text
drybox-hub/
├── components/
│   ├── common/                  # Zero-IDF-dependency shared wire & CRC layer
│   │   ├── CMakeLists.txt
│   │   ├── include/
│   │   │   ├── protocol.h       # telemetry_pkt_t, ack_cfg_pkt_t, flags, asserts
│   │   │   ├── defaults.h       # Clamping bounds, channel/mDNS/SNTP/ringbuf constants
│   │   │   └── crc16.h          # CRC16-CCITT-FALSE API
│   │   └── crc16.c              # 256-entry lookup table implementation
│   └── storage/                 # Pluggable flash ring buffer (ESP-IDF + host mock)
│       ├── CMakeLists.txt
│       ├── include/
│       │   └── storage.h        # storage_init/append/query_range/export_csv/stats
│       └── ringbuf.c            # Sector-aligned NOR backend + min/max ts cache
├── node_sensor/                 # Node A firmware project
│   ├── CMakeLists.txt           # EXTRA_COMPONENT_DIRS ../components
│   ├── partitions.csv           # nvs + phy_init + factory (0x140000)
│   ├── sdkconfig.defaults       # Deep-sleep speed, brownout, trimmed Wi-Fi buffers
│   └── main/
│       ├── CMakeLists.txt
│       ├── Kconfig.projbuild    # Node ID, defaults, Vbat ADC/trim, wake button
│       ├── main.c               # Wake flow, RTC state, ADC1, ESP-NOW, sleep
│       └── sht45.h / sht45.c    # ESP-IDF v5.3+ i2c_master SHT45 driver
├── node_receiver/               # Node B firmware project
│   ├── CMakeLists.txt           # EXTRA_COMPONENT_DIRS ../components
│   ├── partitions.csv           # nvs + phy_init + factory + ringbuf (0x2B0000)
│   ├── sdkconfig.defaults       # HTTPD/LwIP sizing
│   └── main/
│       ├── CMakeLists.txt       # EMBED_FILES web/index.html.gz
│       ├── idf_component.yml    # idf >= 5.3.0, espressif/mdns ^1.3.0
│       ├── hub_state.h          # Shared state & config interface
│       ├── main.c               # Wi-Fi STA, ESP-NOW, SNTP, mDNS, backlog, task
│       ├── httpd_api.h / .c     # REST API + chunked JSON/CSV streaming
│       └── web/
│           ├── index.html       # Source dashboard (zero external dependencies)
│           └── index.html.gz    # Pre-compressed asset embedded in firmware flash
├── tests/                       # Host gcc unit tests (-Wall -Wextra -Werror + ASan/UBSan)
│   ├── Makefile
│   └── test_crc16_ringbuf.c
├── secrets.h.example            # Template for gitignored secrets.h
├── README.md                    # Quick-start & operational instructions
└── DESIGN.md                    # This document
```

**Design principle:** `components/common/` and `components/storage/` compile cleanly both under ESP-IDF (`ESP_PLATFORM` defined) and on a Linux/macOS host (`!defined(ESP_PLATFORM)`), letting the exact production ring-buffer code run under AddressSanitizer and UndefinedBehaviorSanitizer.

---

## 4. Hardware Design & Node A Power Considerations

### Power Path & Board Modifications (Node A)

- **Cell:** Single protected 18650 (4.20 V max), charged externally. Remove cell before flashing over USB-C.
- **Schottky Bypass (`PD1`):** Wire battery positive to the cathode (`ME6211 VIN`) side of `PD1` (or jumper `PD1`) to remove `BAT60J` diode drop. Plug/label USB-C while the cell is attached.
- **Power LED Removal:** Desolder the red power LED (or its series resistor) to remove continuous mA-scale bleed.
- **Optional LDO Swap:** Replacing stock `ME6211` (~30–40 µA $I_q$) with e.g. `MCP1700-3302E` (1.6 µA $I_q$, 250 mA max) + 47 µF ceramic output cap lowers the sleep floor further.
- **Brownout Detector:** `CONFIG_ESP_BROWNOUT_DET=y` stays enabled on Node A as a safe TX stop before protection cutoff.

### Node A Pinout

| Function | GPIO | Implementation / Sleep Behavior |
| --- | --- | --- |
| **I2C SDA / SCL** | `GPIO6` / `GPIO7` | `driver/i2c_master.h`, 400 kHz, SHT45 at `0x44`. Avoids `GPIO2`/`GPIO8`/`GPIO9` straps. Reconfigured to `GPIO_MODE_INPUT` (internal pulls disabled) before deep sleep so external breakout pull-ups hold high with zero leakage. |
| **SHT45 $V_{CC}$** | Direct `3.3 V` | Bare IC draws ~80 nA idle. |
| **Optional `Vbat` ADC** | `GPIO0` | `ADC_UNIT_1`, `ADC_CHANNEL_0`, `ADC_ATTEN_DB_12` + curve-fitting calibration (`adc_cali`). Read **before** Wi-Fi starts for lowest noise. |
| **Optional Wake Button** | `GPIO4` | Momentary to GND; `esp_deep_sleep_enable_gpio_wakeup(1ULL << GPIO_NUM_4, ESP_GPIO_WAKEUP_GPIO_LOW)` with `gpio_pullup_en(GPIO_NUM_4)`. |

### Optional Battery Voltage Divider

- Controlled at build time via `CONFIG_NODE_ENABLE_VBAT_ADC` (default `n`).
- Hardware: **1 MΩ + 1 MΩ** divider (`4.20 V → 2.10 V`, `3.00 V → 1.50 V`) + **100 nF** ceramic cap from `GPIO0` to GND (~2.1 µA static drain, ~18.4 mAh/year).
- Sampling (`read_vbat_mv()` in `node_sensor/main/main.c`): 1 dummy read to flush residual mux charge, then 16 samples spaced `100 µs` apart (`esp_rom_delay_us(100)`), sorted, middle 8 averaged (trimmed median), converted via `adc_cali_raw_to_voltage()`, multiplied by `2`, and scaled by `CONFIG_NODE_VBAT_TRIM_PERMILLE / 1000`.
- When disabled, Node A transmits `vbat_mv = 0xFFFF` (`VBAT_UNPOPULATED_MV`) and clears `TEL_FLAG_DIVIDER_EN`; the UI auto-hides the battery card and voltage chart panel.
- Battery `%` shown in the UI is a rough piecewise linear Li-ion OCV estimate (`4.20 V→100%`, `4.06 V→90%`, `3.98 V→80%`, `3.87 V→60%`, `3.79 V→40%`, `3.70 V→20%`, `3.50 V→5%`, `3.20 V→0%`); raw voltage is the primary metric.

---

## 5. Wire Protocol, Sensor Driver & Radio Layer

### Wire Structures (`components/common/include/protocol.h`)

Both ESP-NOW frames are naturally aligned (zero padding), little-endian (native RISC-V), and enforced with `_Static_assert`. Note the field-name difference preserved from the original spec: `telemetry_pkt_t.tx_pwr_qdbm` vs. `ack_cfg_pkt_t.tx_power_qdbm`.

```c
#define PROTO_VER             1
#define VBAT_UNPOPULATED_MV   0xFFFFu

/* telemetry_pkt_t.flags */
#define TEL_FLAG_DIVIDER_EN   (1u << 0)
#define TEL_FLAG_HEATER_RAN   (1u << 1)
#define TEL_FLAG_BROWNOUT_RST (1u << 2)
#define TEL_FLAG_CHAN_SCANNED (1u << 3)

/* ack_cfg_pkt_t.flags */
#define CFG_FLAG_HEATER_PULSE (1u << 0)
#define CFG_FLAG_OTA_HOLD     (1u << 1)
#define CFG_FLAG_RESET_STATS  (1u << 2)

typedef struct {
    uint8_t  ver;
    uint8_t  node_id;
    uint8_t  reset_reason;    /* esp_reset_reason_t */
    uint8_t  flags;
    uint32_t seq;             /* monotonic, RTC_DATA_ATTR */
    int16_t  temp_c_x100;     /* e.g. 2345 = 23.45 C */
    uint16_t rh_x100;         /* e.g.  812 =  8.12 %RH */
    uint16_t vbat_mv;         /* 0xFFFF if ADC disabled */
    uint16_t cfg_seq_ack;     /* last applied ack cfg_seq */
    uint32_t node_uptime_s;   /* RTC-accumulated battery runtime */
    uint32_t wake_count;      /* RTC wake counter */
    int8_t   tx_pwr_qdbm;     /* 0.25 dBm steps; 34 = 8.5 dBm */
    uint8_t  reserved;
    uint16_t prev_awake_ms;   /* active duration of prior wake (clamped <= 65535) */
} telemetry_pkt_t;            /* 28 bytes */

typedef struct {
    uint8_t  ver;
    uint8_t  flags;
    uint16_t cfg_seq;         /* increments on every UI config change (skips 0) */
    uint32_t sleep_interval_s;/* clamped 10..86400 s */
    int8_t   tx_power_qdbm;   /* clamped 8..84 (2..21 dBm max per HW) */
    uint8_t  stay_awake_s;    /* used only when CFG_FLAG_OTA_HOLD set */
    uint16_t reserved;
} ack_cfg_pkt_t;              /* 12 bytes */
```

- **Record flag packing (`proto_pack_record_flags`):** `sample_rec_t.flags` packs `tel_flags` in the upper nibble and `reset_reason` in the lower nibble, clamping `reset_reason >= 15` to `0x0F` so ESP-IDF v5.x reset codes never wrap silently. `/api/status` still exposes the full live `uint8_t reset_reason` from RAM.
- **One-shot config safety:** `cfg_seq` skips `0` on wraparound (`cfg_seq_next()`). Node A only applies config changes and one-shot flags (`HEATER_PULSE`, `OTA_HOLD`, `RESET_STATS`) when `ack.cfg_seq != 0 && ack.cfg_seq != rtc.last_cfg_seq_ack`, preventing replayed ACKs from re-running actions.

### SHT45 Driver (`node_sensor/main/sht45.c`)

- Uses ESP-IDF v5.3+ `driver/i2c_master.h` (replacing deprecated `driver/i2c.h`), port `I2C_NUM_0`, 400 kHz, address `0x44`.
- Sends high-repeatability measurement command `0xFD`, waits an exact **`esp_rom_delay_us(12000)`** (avoiding `vTaskDelay(pdMS_TO_TICKS(10))`, which can return in `<1 ms` at default `CONFIG_FREERTOS_HZ = 100`), reads 6 bytes, and validates Sensirion CRC-8 (`poly = 0x31`, `init = 0xFF`).
- Integer conversion (Sensirion SHT4x datasheet):
  - `temp_c_x100 = -4500 + ((int32_t)raw_t * 17500 + 32767) / 65535`
  - `rh_x100 = clamp(-600 + ((int32_t)raw_rh * 12500 + 32767) / 65535, 0, 10000)`
- On I2C/CRC failure or an all-zero payload (`rx = 00 00 ... 00 00 ...`), sends soft reset `0x94`, waits `2 ms`, and retries once, logging raw hex bytes at `ESP_LOGW`/`ESP_LOGE`.
- Provides `sht45_read_serial()` (`0x89`) for bench diagnostics and `sht45_heater_pulse()` (`0x2F`, medium power 1 s pulse). Heater pulses always execute **after** telemetry TX so self-heating never pollutes the reported reading; `TEL_FLAG_HEATER_RAN` is set on the following wake.

### ESP-NOW, Encryption & Channel Management

- **Security:** `esp_now_set_pmk()` + encrypted peer (`peer.encrypt = true`, 16-byte `LMK`) from `secrets.h`. RX callbacks validate `src_addr`, exact payload length, and `ver == PROTO_VER`.
- **IDF v5.3–v5.5 compatibility:** `esp_now_send_cb_t` is guarded with `#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)`.
- **TX Power:** Clamped to `[8, 84]` in 0.25 dBm steps (default `34` = `8.5 dBm`; hardware caps ESP32-C3 near 20 dBm depending on regulatory domain).
- **Node A fast wake & channel sweep:** Initializes Wi-Fi STA with `cfg.nvs_enable = 0` and `WIFI_STORAGE_RAM` (zero Wi-Fi NVS writes on wake; PHY cal remains in `phy_init`), skips `esp_netif`/LwIP/DHCP/scan, sets locked `rtc_channel`, and listens up to `80 ms` (`ACK_LISTEN_TIMEOUT_MS`) via `xTaskNotifyWait()`. Typical awake time is low because idle ACKs arrive in `<5 ms`. After **3 consecutive missed ACKs** (`CHAN_SCAN_MISS_THRESHOLD`), sweeps `{1, 6, 11}` then `{2..13}` (updating both `esp_wifi_set_channel()` and `esp_now_mod_peer()`), persists any new channel to NVS, and sets `TEL_FLAG_CHAN_SCANNED` on the next wake.
- **Node B channel tracking:** Peer is registered with `peer.channel = 0` so ESP-NOW automatically follows the active `WIFI_MODE_STA` channel. Reconnects to the router via a 3 s one-shot `esp_timer` on disconnect and re-asserts `WIFI_PS_NONE` on `IP_EVENT_STA_GOT_IP`.

---

## 6. Flash Layout & Persistent Ring Buffer

### Partition Tables (4 MB Flash)

**Node B (`node_receiver/partitions.csv`):**

| Name | Type | SubType | Offset | Size | Purpose |
| --- | --- | --- | --- | --- | --- |
| `nvs` | `data` | `nvs` | `0x9000` | `0x6000` (24 KB) | Active/pending config & `cfg_seq` |
| `phy_init` | `data` | `phy` | `0xf000` | `0x1000` (4 KB) | RF PHY calibration |
| `factory` | `app` | `factory` | `0x10000` | `0x140000` (1.25 MB) | Single application image |
| `ringbuf` | `data` | `0x40` | `0x150000` | `0x2B0000` (2.6875 MB) | `688` × 4 KB telemetry sectors |

*(Node A omits `ringbuf`; `nvs`, `phy_init`, and `factory` match the offsets above.)*

### Persistence Across Firmware Updates

- `idf.py flash` and `idf.py app-flash` only write bootloader/partition table/app (`0x0`–`0x14FFFF`) and leave both `nvs` and `ringbuf` untouched.
- History is wiped **only** by `idf.py erase-flash`, changing `ringbuf` offsets/sizes in `partitions.csv`, or breaking `RINGBUF_MAGIC` / `RINGBUF_VERSION`.

### Sector-Aligned On-Flash Layout

Each 4,096-byte sector holds **1 × 16 B header + 255 × 16 B records** (`16 + 255 × 16 = 4,096 B` exact, zero page straddling). Both structs are protected by **CRC16-CCITT-FALSE** over bytes `0..13` (`poly=0x1021`, `init=0xFFFF`, vector `"123456789" → 0x29B1`), implemented via a **256-entry lookup table** in `components/common/crc16.c` (~8× faster than bit-by-bit on ESP32-C3).

```c
typedef struct {
    uint16_t magic;       /* 0xD850 */
    uint16_t version;     /* 1 */
    uint32_t generation;  /* monotonic sector write counter (starts at 1; != 0, 0xFFFFFFFF) */
    uint32_t first_ts_s;  /* Unix epoch of slot 0 */
    uint16_t reserved;
    uint16_t crc16;
} sector_hdr_t;           /* 16 bytes */

typedef struct {
    uint32_t ts_s;        /* Unix epoch seconds (valid until 2106) */
    int16_t  temp_c_x100;
    uint16_t rh_x100;
    uint16_t vbat_mv;     /* 0xFFFF if omitted */
    uint16_t seq_lo;      /* low 16 bits of node seq for gap detection */
    int8_t   rssi_dbm;
    uint8_t  flags;       /* low nibble: reset_reason (<= 0x0F), upper: tel flags */
    uint16_t crc16;
} sample_rec_t;           /* 16 bytes */
```

### Append, Rollover, Recovery & Query Optimization

- **Runtime sizing:** `storage_init()` reads `part->size` dynamically (`num_sectors = size / 4096`), so resizing the partition requires zero C changes.
- **Crash recovery:** On boot, Pass 1 validates all sector headers and picks the highest `generation` as `head_sector`. Pass 2 scans valid sectors to count valid records, count corrupt (torn non-`0xFF`) slots, rebuild per-sector `[sector_min_ts, sector_max_ts]` bounds, and find the first **all-`0xFF`** slot in `head_sector` as `head_slot`. Torn slots are never overwritten.
- **Append & rollover:** Writes one 16 B slot directly (NOR `1→0`). Only when `need_sector_init` or `head_slot == 255` does it erase the next sector (`(head_sector + 1) % num_sectors`), write `sector_hdr_t` (`generation = next_gen++`), and write slot 0. An interrupted erase invalidates only the target sector, preserving the previous generation and all prior history.
- **Fast range queries (`storage_query_range`):**
  - Keeps `sector_min_ts[]` and `sector_max_ts[]` in RAM (updated in O(1) on append, reset on erase) so sectors outside `[from_ts, to_ts]` are skipped with **zero flash reads**.
  - Checks `rec.ts_s < from_ts || rec.ts_s > to_ts` **before** calling CRC16 on boundary sectors.
  - Performs single-pass **min/max bucket downsampling** preserving spikes rather than averaging them away.
- **Thread safety:** A single FreeRTOS mutex protects `esp_partition_*` calls. `storage_export_csv()` locks **per 4 KB sector** (copies to a RAM buffer, unlocks, streams rows) so `storage_task` is never stalled by slow HTTP clients.
- **Pre-SNTP backlog:** Samples arriving before wall-clock time is valid (`>= 1700000000`) are held in a 32-slot RAM ring stamped with monotonic uptime (`mono_s`). Once SNTP locks, entries flush in order using `wall_ts_s - (now_mono_s - entry.mono_s)`. Overflows increment `ntp_backlog_dropped`.

### Retention Capacity (`688` sectors = `175,440` records)

| Interval | Records / Day | Continuous History | Full Wraps / Year |
| --- | --- | --- | --- |
| **1 min** | 1,440 | 121.8 days (~4.0 mo) | 3.00 |
| **5 min** | 288 | 609.2 days (~1.67 yr) | 0.60 |
| **10 min** | 144 | 1,218.3 days (~3.34 yr) | 0.30 |
| **15 min** | 96 | 1,827.5 days (~5.00 yr) | 0.20 |

---

## 7. Execution Model, Concurrency & Key `sdkconfig` Settings

### Node A Wake Flow (`node_sensor/main/main.c`)

1. Capture `t0_us = esp_timer_get_time()`. Validate `RTC_DATA_ATTR` state (`magic`, `version`, `crc16`); load NVS fallback on cold boot.
2. Read SHT45 (before heater), then optional `ADC1_CH0` (before Wi-Fi).
3. Start minimal Wi-Fi STA + encrypted ESP-NOW, send `telemetry_pkt_t`, wait up to `80 ms` for `ack_cfg_pkt_t` (with 3-miss channel sweep if unanswered).
4. Stop & deinit ESP-NOW/Wi-Fi; release `GPIO6`/`GPIO7` to high-Z input.
5. Apply validated config changes (persist NVS **only when changed**), run any pending one-shot flags (`heater_pulse`, `reset_stats`, `ota_hold` keep-awake window).
6. Clamp `prev_awake_ms <= 65535`, advance `node_uptime_s`, `wake_count`, `seq`, seal RTC state CRC, arm timer (+ optional `GPIO4`) wakeup, and enter `esp_deep_sleep_start()`.

### Node B Tasks & Locking (`node_receiver/main/main.c`)

- **Wi-Fi task (`espnow_recv_cb`):** Strictly non-blocking. Validates MAC/length/version, reads cached `s_ack_cache` under `s_state_mux` spinlock, immediately calls `esp_now_send()` to reply before flash activity, and pushes `(pkt, rssi, mono_us)` to `rx_queue` with timeout `0`.
- **`storage_task` (priority `3`, stack `4096`):** Drains `rx_queue` (5 s timeout also flushes SNTP backlog), updates `rx_count` (deduplicating repeated `seq`), `missed_seq`, live snapshot, clears `pending_cfg` when `pkt.cfg_seq_ack == pending_cfg.cfg_seq` (saving NVS only on change), and appends to `ringbuf`. Lower priority than Wi-Fi/httpd prevents flash erases from starving ACKs.
- **`httpd` task (stack `8192`, `lru_purge_enable = true`, `max_uri_handlers = 8`):** Serves embedded gzipped UI and chunked REST responses.

### Notable `sdkconfig.defaults`

- **Node A:** `CONFIG_BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP=y`, `CONFIG_ESP_BROWNOUT_DET=y`, `CONFIG_LOG_DEFAULT_LEVEL_WARN=y`, trimmed Wi-Fi RX/TX buffers (`4` static / `8` dynamic), AMPDU disabled.
- **Node B:** `CONFIG_LOG_DEFAULT_LEVEL_INFO=y`, `CONFIG_HTTPD_MAX_REQ_HDR_LEN=1024`, `CONFIG_HTTPD_MAX_URI_LEN=512`, `CONFIG_LWIP_MAX_SOCKETS=10`, `CONFIG_ESP_MAIN_TASK_STACK_SIZE=4096`.

---

## 8. HTTP REST API & Embedded Dashboard

### Endpoints (`node_receiver/main/httpd_api.c`)

| Endpoint | Method | Response / Notes |
| --- | --- | --- |
| `/` | `GET` | Embedded `web/index.html.gz` (`Content-Encoding: gzip`, `Cache-Control: public, max-age=300`). |
| `/api/status` | `GET` | JSON snapshot: live telemetry (`vbat_mv: null` when unpopulated), `rx_count`, `missed_seq`, `comm_err_pct`, `node_uptime_s`, `rx_uptime_s`, `wake_count`, `reset_reason`, `prev_awake_ms`, NTP backlog stats, `storage` stats, `config.active` vs. `config.pending`. |
| `/api/history` | `GET` | Query: `from`, `to`, `max_points` (default `400`, clamped `10..2000`). Chunked JSON `{from, to, bucket_s, points}` where each row is `[last_ts_s, t_min, t_max, rh_min, rh_max, vbat_min_mv|null, vbat_max_mv|null, last_seq_lo]`. |
| `/api/export.csv` | `GET` | Chunked un-decimated CSV stream (`Content-Disposition: attachment; filename="drybox_history.csv"`). Columns: `timestamp_iso,unix_s,temp_c,rh_pct,vbat_v,seq_lo,rssi_dbm,reset_reason,flags`. |
| `/api/config` | `POST` | JSON body (all fields optional): `sleep_interval_s` (`10..86400`), `tx_power_qdbm` (`8..84`), `heater_pulse`, `ota_hold`, `stay_awake_s` (`0..255`), `reset_stats`. Validates bounds (`400` on error), persists to NVS, bumps `cfg_seq` (skipping `0`), returns `{active, pending}`. |

### Dashboard Architecture (`node_receiver/main/web/index.html`, `10.6 KB` gzipped)

- **Zero external dependencies:** Pure HTML/CSS/JS with a custom multi-panel HTML5 Canvas renderer (Temperature, %RH, and auto-hidden Battery Voltage).
- **Performance design:**
  - Per-panel offscreen **base-layer canvas cache** (gridlines, gap lines, batched min/max bands, midpoint line) — redrawn only on data/range/unit/resize changes.
  - Cached panel dimensions (no `getBoundingClientRect()` layout reflow inside `pointermove`), pre-computed gap array, binary-search hover lookup, and `requestAnimationFrame`-coalesced overlay rendering.
  - **Debounced (`120 ms`) + `AbortController`** history fetches on wheel zoom so scrolling never floods the single-core ESP32-C3 with queued flash scans.
- **Interaction & mobile support:**
  - **Pointer Events** (`touch-action: pan-y`) for smooth vertical page scroll alongside horizontal drag-to-zoom on mobile and tap-to-inspect tooltips.
  - **Drag-select zoom:** Left-click or horizontal touch drag draws a synchronized selection box with live duration pill across all visible panels and zooms into `[t1, t2]` on release (minimum zoom span `60 s`).
  - **`Shift+drag` / middle-mouse pan:** Uses instant `drawImage` horizontal translation during drag and fetches on release.
  - **Live auto-follow:** Time presets (`10m`, `30m`, `1h`, `2h`, `3h`, `6h`, `24h`, `7d`, `30d`, `1y`, `All`) auto-refresh whenever `/api/status` reports a newer sample. Custom zoom/pan pauses live refresh and reveals `Reset / Live`; double-clicking a chart or clicking any preset resumes live mode.
  - **Diagnostics & controls:** Displays `Err: <missed> (<comm_err_pct>%)`, three distinct counters (`Node Battery Uptime`, `Wake Count / Last Reset Reason`, `Receiver Uptime`), storage fill bar + estimated remaining days, °C/°F toggle, CSV export, and Active vs. Pending config form.

---

## 9. Configuration, Secrets & Security

- **`secrets.h` (gitignored, templated by `secrets.h.example`):** Contains `WIFI_SSID`, `WIFI_PASSWORD`, 16-byte `ESPNOW_PMK_KEY` and `ESPNOW_LMK_KEY`, and both boards' base STA MAC addresses (`NODE_A_MAC`, `NODE_B_MAC`). Never commit `secrets.h`.
- **Node A compile-time config (`node_sensor/main/Kconfig.projbuild`):** `CONFIG_NODE_ID`, `CONFIG_NODE_DEFAULT_SLEEP_S`, `CONFIG_NODE_DEFAULT_TX_PWR_QDBM`, `CONFIG_NODE_DEFAULT_CHANNEL`, `CONFIG_NODE_ENABLE_VBAT_ADC`, `CONFIG_NODE_VBAT_TRIM_PERMILLE`, `CONFIG_NODE_ENABLE_WAKE_BUTTON`.
- **Security boundary:** ESP-NOW payloads are encrypted with PMK/LMK and filtered by peer MAC; HTTP endpoints are unauthenticated plain HTTP intended strictly for a private local network (no port forwarding).

---

## 10. Verification & Testing

### Automated Host Checks

- **Unit test suite (`make -C tests test`):** Compiles `crc16.c` and `ringbuf.c` with `gcc -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined` against a simulated NOR flash enforcing `1→0` write rules:
  1. `test_crc16_and_protocol` — standard vector, flag clamping/packing, `cfg_seq_next()` wraparound.
  2. `test_empty_and_single_append` — fresh state, append, reboot recovery.
  3. `test_wraparound_and_csv` — 4-sector rollover (1,200 writes), exact retention, min/max buckets, CSV line count.
  4. `test_torn_write_and_erase_recovery` — mid-write and mid-erase fault injection & skipping.
  5. `test_garbage_fresh_flash` — non-`0xFF` invalid factory flash handling.
  6. `test_sector_pruning_and_crc_table` — lookup-table equivalence vs. bit-by-bit reference and verification that out-of-range queries perform `0` reads and intra-sector queries perform `1` read (live and after reboot).
- **Dashboard JS & asset:** Verified with `node --check`; compressed via `gzip -9 -n -c index.html > index.html.gz` (`10,862` bytes at `v1.0.0`).

### Hardware Bring-Up Checklist

1. Measure Node A deep-sleep current bare (post LED removal & `PD1` bypass), then with SHT45, then with optional 1 MΩ/1 MΩ divider.
2. Verify SHT45 authenticity and wiring via `sht45_read_serial()` (`0x89`) if readings ever report `-45.00 °C` / `0.00 %` or CRC errors.
3. Run an accelerated battery test by queuing `sleep_interval_s = 10` (or `30`) from the dashboard.
4. Test ring-buffer fault recovery on a temporary 16 KB (4-sector) partition before production deployment.
5. Keep the SHT45 physically offset from SuperMini/18650 self-heating and keep the ceramic antenna clear of the steel 18650 cell can.

---

## 11. Known Limitations & Future Extension Points

- **Single sender assumption:** `v1.0.0` registers one encrypted peer (`NODE_A_MAC`) and stores a single un-keyed `sample_rec_t` stream (`node_id` is present in `telemetry_pkt_t` but not stored in `sample_rec_t`). Scaling to multiple dryboxes (ESP32-C3 supports up to `6` encrypted ESP-NOW peers by default) will require:
  - Per-node state table in Node B (`rx_count`, `missed_seq`, active/pending config, `last_seq`, MAC→`node_id` map).
  - Either separate `ringbuf` partitions/files per node, or repurposing/extending the record format (`RINGBUF_VERSION` bump) with `node_id`.
  - Optional `?node_id=` filter on `/api/status`, `/api/history`, `/api/export.csv`, and `/api/config`.
- **Session-scoped link stats:** `rx_count`, `missed_seq`, and `comm_err_pct` live in RAM and reset on Node B reboot (avoiding periodic NVS wear).
- **Flash erase vs. ACK timing:** On single-core ESP32-C3, a 4 KB erase stalls XIP briefly (~20–40 ms) every 255 records; sending ACKs from the Wi-Fi task before queueing into lower-priority `storage_task` plus Node A's `80 ms` listen ceiling keeps drops rare.
- **Keep-awake hold (`CFG_FLAG_OTA_HOLD`):** Currently acts as a bounded serial/bench hold window (`stay_awake_s`), not wireless OTA (single `factory` slot).
- **SHT45 error signaling:** Failed SHT45 reads log locally and transmit `0, 0` because `telemetry_pkt_t.flags` has no dedicated sensor-fault bit yet; a future `PROTO_VER` 2 could assign bit 4 (`TEL_FLAG_SENSOR_ERR`).
- **Adding TLS or dual-OTA later:** Grow `factory` (or add `ota_0`/`ota_1`) in `node_receiver/partitions.csv` and shrink `ringbuf` accordingly; `storage_init()` adapts automatically.
