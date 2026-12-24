# Drybox Sensor Hub (Dual-Node ESP32-C3 / ESP-IDF v5.3+)

Dual-node ESP32-C3 SuperMini (4 MB flash) drybox telemetry system using encrypted ESP-NOW, a power-loss-resilient sector-aligned NOR flash ring buffer, SNTP, mDNS (`http://drybox-hub.local`), and a self-contained HTTP dashboard.

For architecture, wire protocol, flash layout, API specs, and extension notes (baseline `v1.0.0`), see [DESIGN.md](DESIGN.md).

## Layout

- `components/common/` — Shared wire protocol (`protocol.h`), `crc16.c` (CCITT-FALSE), clamping/defaults helpers.
- `components/storage/` — Pluggable storage API (`storage.h`) and 4 KB sector-aligned ring buffer (`ringbuf.c`).
- `node_sensor/` — Node A (battery-powered deep-sleep ESP32-C3 + SHT45 on `GPIO6`/`GPIO7` + optional `Vbat` divider on `GPIO0` + optional wake button on `GPIO4`).
- `node_receiver/` — Node B (always-on Wi-Fi STA receiver, `WIFI_PS_NONE`, `ringbuf` partition, SNTP, mDNS, `esp_http_server`, embedded gzipped UI).
- `tests/` — Host unit tests (`gcc`) verifying CRC16, protocol helpers, NOR flash invariants, wraparound, torn writes/erases, CSV export, and min/max bucketing.
- `secrets.h.example` — Template for gitignored `secrets.h`.

## Quick Start

1. **Copy and edit credentials:**
   ```bash
   cp secrets.h.example secrets.h
   ```
   Fill in `WIFI_SSID`, `WIFI_PASSWORD`, random 16-byte `ESPNOW_PMK_KEY` and `ESPNOW_LMK_KEY`, and both boards' base Wi-Fi STA MAC addresses (`NODE_A_MAC`, `NODE_B_MAC`).

2. **Run host unit tests:**
   ```bash
   make -C tests test
   ```

3. **Build & flash Node B (Receiver):**
   ```bash
   cd node_receiver
   idf.py set-target esp32c3
   idf.py build flash monitor
   ```
   Assign a static DHCP lease on your router and pin the 2.4 GHz radio to channel `1`, `6`, or `11`. Open `http://drybox-hub.local`.

4. **Build & flash Node A (Drybox Sensor):**
   > **Safety:** Remove the 18650 cell before connecting USB-C to flash.
   ```bash
   cd node_sensor
   idf.py set-target esp32c3
   idf.py menuconfig   # Configure Node ID, default channel, optional Vbat ADC & trim
   idf.py build flash monitor
   ```

5. **Updating the embedded web UI:**
   After editing `node_receiver/main/web/index.html`, regenerate the gzip asset before rebuilding:
   ```bash
   gzip -9 -n -c node_receiver/main/web/index.html > node_receiver/main/web/index.html.gz
   ```

## Firmware Updates & Data Persistence

- Logged history lives in the `ringbuf` partition (`0x150000`, size `0x2B0000`) and node/receiver settings live in `nvs` (`0x9000`).
- Running `idf.py flash` or `idf.py app-flash` only rewrites the bootloader/partition table/app (`0x0`–`0x14FFFF`) and **does not erase `ringbuf` or `nvs`**.
- **Never** run `idf.py erase-flash` or change `ringbuf` offsets/sizes in `node_receiver/partitions.csv` if you want to keep logged data.
- Before major updates, back up raw CSV over HTTP:
  ```bash
  curl -o drybox_backup.csv http://drybox-hub.local/api/export.csv
  ```

## Bring-Up Notes

- Measure Node A deep-sleep current bare (red LED removed, `PD1` bypassed), then after adding the SHT45, then after adding the optional 1 MΩ + 1 MΩ divider.
- Run an accelerated battery discharge test by queuing `sleep_interval_s = 10` (or `30`) from the dashboard config panel.
- Verify ring-buffer rollover fault recovery on a temporary 16 KB (4-sector) `ringbuf` partition before flashing the `2.6875 MB` production partition.
