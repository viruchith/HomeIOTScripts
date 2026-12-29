# Maintenance & Operations Guide: ESP32 Door Monitor & Network Watchdog

* **Firmware Source:** [ESP32WROOMInternetTemperatureDoorMonitor.ino](ESP32WROOMInternetTemperatureDoorMonitor.ino) (**`v1.4.1`**, ~2,475 lines)
* **General Reference:** [ESP32 and Raspberry Pi: Home Sensors and Modules Reference Guide](../ESP32%20and%20Raspberry%20Pi%20Home%20Sensors%20and%20Modules%20Reference%20Guide.md)
* **Device ID:** `esp32-hall-01`
* **Device IP:** `http://YOUR_DEVICE_IP/`
* **Hardware:** 38-Pin ESP32-WROOM-32 (`No FS 4MB (2MB APP x2)` partition scheme for OTA)
* **Timezone:** IST (Asia/Kolkata, `IST-5:30`, no DST)
* **Backend Logger:** Raspberry Pi 2B (DietPi) Rust `event-logger` (`POST /events`)
* **Last Updated:** 2026-12-29

---

## 1. Hardware Pin Mapping (38-Pin ESP32-WROOM-32)

| Component | Component Pin | ESP32 GPIO / Pin | Notes |
| :--- | :--- | :--- | :--- |
| **BMP280 Barometric Sensor** (6-pin, I2C `0x76`) | `SDA` | **GPIO 21** | Dedicated I2C bus (`400 kHz`, `50 ms` timeout) |
| | `SCL` | **GPIO 22** | Dedicated I2C bus (moved TM1637 off `21/22` in `v1.4.x`) |
| | `CSB` | **3V3** | Locks I2C mode (do **not** connect to `5V`) |
| | `SDO` | **GND** | Selects I2C address `0x76` |
| | `VCC` | **3V3** | Shared 3.3V rail |
| | `GND` | **GND** | Common ground |
| **TM1637 4-Digit Display** | `CLK` | **GPIO 27** | Bit-banged clock (built-in driver, dedicated GPIO) |
| | `DIO` | **GPIO 26** | Bit-banged data (dedicated GPIO) |
| | `VCC` | **3V3** | Shared 3.3V rail |
| | `GND` | **GND** | Common ground |
| **3.3V Active Buzzer** (2-pin) | `+` (Positive) | **GPIO 25** | Digital HIGH/LOW (shared arbitrator) |
| | `-` (Negative) | **GND** | Common ground |
| **DHT22 Sensor** | `DATA` | **GPIO 4** | Add 4.7kΩ–10kΩ pull-up to 3V3 if bare 4-pin sensor |
| | `VCC` | **3V3** | Shared 3.3V rail |
| | `GND` | **GND** | Common ground |
| **Magnetic Door Sensor** | Wire 1 | **GPIO 32** | Configured as `INPUT_PULLUP` (LOW = CLOSED, HIGH = OPEN) |
| | Wire 2 | **GND** | Polarity does not matter |

### Wiring / Circuit Diagram

![ESP32-WROOM 38-Pin Wiring Diagram](esp32-wroom-temperature-door-monitor-circuit.svg)

> **Schematic note (`v1.4.1`):** The embedded circuit diagram reflects the `v1.4.1` layout: **BMP280** uses hardware I2C on **`GPIO 21` (`SDA`) / `GPIO 22` (`SCL`)** with `CSB → 3V3`, `SDO → GND` (`0x76`), and **TM1637** uses dedicated bit-banged pins **`GPIO 27` (`CLK`) / `GPIO 26` (`DIO`)**. All rails are strictly **3.3 V logic** (do not wire sensors or the 3.3 V active buzzer to `5V`). Add a `4.7k–10kΩ` pull-up between `3V3` and `DATA` only for bare 4-pin DHT22 sensors, and avoid flash pins **`GPIO 6–11`**.

### Board Pinout Reference

![ESP32-WROOM 38-Pin Pinout](esp32-wroom-temperature-door-monitor-pinout.jpg)

### Safe Shutdown & Rewiring
* Unlike a Raspberry Pi, the ESP32 has no OS or local log filesystem. You can safely unplug the USB cable at any time (avoid unplugging mid-flash or during the exact instant of an `arm`/`disarm` command).
* Always unplug USB power before adjusting jumper wires on `3V3`, `GND`, or GPIOs.
* Use a dedicated **5V / 1A–2A USB wall adapter** rather than an unpowered USB hub to prevent Wi-Fi + buzzer brownouts.

---

## 2. Technical Flow & Architecture

```
                        ┌───────────────────────────────────────┐
                        │        38-Pin ESP32-WROOM-32          │
                        │        (http://YOUR_DEVICE_IP)        │
┌──────────────────┐    │  ┌──────────────┐   ┌──────────────┐  │
│ Magnetic Switch  ├───►│  │ Core 1 Tasks │   │ Core 0 Tasks │  │
│ (GPIO 32 / GND)  │    │  │ • doorTask   │   │ • netWatchdog│  │
└──────────────────┘    │  │ • buzzerTask │   │ • telemetry  ├──┼──► POST /events (Bearer Token)
┌──────────────────┐    │  │ • sensorTask │   │ • httpd (OTA)│  │    Raspberry Pi 2B (DietPi)
│ DHT22 (GPIO 4)   ├───►│  │ • displayTask│   │ • control CLI│  │    Rust event-logger
└──────────────────┘    │  └──────┬───────┘   └──────▲───────┘  │
┌──────────────────┐    │         │ Mutex-Protected  │          │
│ BMP280 (0x76)    ├───►│         ▼  Global State    │          │
│ (I2C 21 / 22)    │    │  ┌──────────────┐          │          │
└──────────────────┘    │  │   NVS Flash  │ (armed   │          │
                        │  │ (Preferences)│  flag)   │          │
                        │  └──────────────┘          │          │
                        └─────────┬──────────┬───────┘          │
                                  │          │                  │
                         ┌────────▼──┐   ┌───▼──────────┐
                         │  TM1637   │   │ Active Buzzer│
                         │ (27 / 26) │   │  (GPIO 25)   │
                         └───────────┘   └──────────────┘
```

### Priority Arbitration & `v1.4.1` Hardening
1. **Buzzer Priority:** `Armed Breach Alarm` (180s max, re-checked under `g_state_mux` before clearing; `flushChirpQueue()` on breach; `delayChirpSliced()` ≤ 25 ms slices) > `Network Outage / Restore Synced Beep` (gated on `!isOtaInProgress()`) > `Normal Door / CLI Chirps`.
2. **Display Cycle:** Alternates **3s 12-hour IST clock** (blinking colon, guarded by `isTimeSynced()` before `getLocalTime()`) → **3s DHT22 median temperature** (`--°C` on fault; BMP280 is telemetry/diagnostics only). TM1637 runs on `GPIO 27/26` with dirty-checking on `writeRaw()`/`clear()`. During confirmed outage: blinks `Lost` (`150/200 ms`) with buzzer for 5s, then cycles time → temp → 1s `Lost` until immediate rebound (`conn`, `1000/250 ms` + buzzer for 5s). Exact blink cadence comes from `net_phase_start_ms` and `isNetBlinkOn()`. During OTA: displays static `otA `.
3. **BMP280 Barometric & Cross-Sensor Comparison (`v1.4.1`):**
   * `sensorTask` polls both DHT22 (`GPIO 4`) and BMP280 (`I2C 21/22`, `0x76`, `400 kHz`, `50 ms` timeout) every `2500 ms` with 5-sample median filtering (`MEDIAN_WINDOW = 5`).
   * Configures `Adafruit_BMP280` in `MODE_NORMAL` (`SAMPLING_X2` temp, `SAMPLING_X16` pressure, `FILTER_X4`, `STANDBY_MS_1000`) to avoid `MODE_FORCED` wait loops and minimize self-heating. Validates chip ID (`0x56`/`0x57`/`0x58`; warns on `0x60` BME280).
   * Rate-limited I2C bus recovery (`I2C_BUS_RECOVER_MIN_MS = 5000`) issues up to 9 SCL clock pulses + proper STOP condition before re-initializing `Wire`.
   * Computes QNH sea-level pressure (`sea_level_hpa`) and barometric altitude (`altitude_m`) using `BMP280_REF_NAME` (`"local_ref"` placeholder), `BMP280_REF_ELEVATION_M` (`0.0f` placeholder — set your local elevation before flashing), and `BMP280_REF_SEA_LEVEL_HPA = 1013.25f`. Tracks `temp_delta_c = bmp_temp_c - dht_temp_c` and warns when `|delta| >= 2.0°C` (`TEMP_DIFF_WARN_C`).
   * Emits `sensor.fault` / `sensor.recovered` after `BMP_FAIL_ALERT_THRESHOLD = 6` consecutive failures (~15 s) with `bmp_err` (`OK`, `NO_ACK`, `BAD_CHIPID`, `INIT_FAIL`, `BAD_MODE`, `RANGE`).
4. **Reliability, HTTP & OTA Guards:**
   * **`esp_http_server` + OTA:** Runs in its own `httpd` task (Core 0, priority `2`, `8192 B` stack, `5 s` recv/send timeouts), keeping Core 1 dedicated to door, buzzer, sensor, and display tasks. `POST /update` (`ENABLE_OTA = 1`, `<Update.h>`, `4096 B` streaming buffer) performs constant-time Bearer auth before reading bytes or touching flash (`401`), rejects `multipart/*` (`415`), empty body (`400`), oversized firmware (`413`), busy/rebooting (`409`), and uploads > `90 s` (`408`).
   * **Atomic OTA coordination:** `std::atomic<bool> g_ota_in_progress` and `portMAX_DELAY`-locked `tryBeginOta()` / `scheduleReboot()` commit reboot immediately after `Update.end(true)` succeeds (before `200 OK`) and block `arm`/`disarm`/`reboot` (`409` / `ota_in_progress`) during OTA. `sensorTask`, `telemetryTask`, and `netWatchdogTask` pause while `doorTask` and `buzzerTask` stay active in RAM.
   * **Dual queues & poison protection:** `g_alert_queue` (**16**) has strict priority over `g_telem_queue` (**64**, expanded from 32 for `telemetry.dht22` + `telemetry.bmp280`), with `EVENT_MAX_PAYLOAD = 320 B`. `sensorTask` skips queuing telemetry when offline. Transport errors (`code < 0`) and `502`/`503`/`504`/`408`/`429` retry indefinitely (`1 s → 15 s` backoff, `http.setReuse(false)`); permanent `4xx` drop immediately; suspected poison `500`/`3xx` drop at most 1 event per outage window until the next `2xx`.
   * **Single-owner Wi-Fi & probing:** `WiFi.persistent(false)`, `WiFi.setAutoReconnect(false)`, `WiFi.setSleep(false)`, `WIFI_TX_POWER = WIFI_POWER_11dBm` (close-range router), `WIFI_BACKOFF_INIT_MS = 6000` (max `60000`), `WIFI_ASSOC_GRACE_MS = 12000`, `WIFI_POST_SETTLE_MS = 1500` (`isWifiReadyForPost()`). Probes try TCP:443 first (`1.1.1.1`, `8.8.8.8`, `9.9.9.9`, then `1.1.1.1:53`, `8.8.8.8:53`) with sticky `last_good_target`.
   * **Serialized NVS & Serial bounds:** `g_prefs_mux` (lock order `g_prefs_mux → g_state_mux`) guards `persistCurrentArmedState()`, writing only when `g_state.armed` differs from `g_saved_armed`. `writeSerialLine()` is bounded to `pdMS_TO_TICKS(200)`.
   * **`esp_task_wdt`** (30s hardware watchdog) resets the board if any task stalls; `btStop()` disables Bluetooth to save ~15–20 mA and heap RAM.
5. **Task Allocation (`createTasks()`, lines `2353–2375`):**
   * **Core 1:** `door` (`4096 B`, prio `3`), `buzzer` (`4096 B`, prio `3`), `sensor` (`6144 B`, prio `1`), `display` (`4096 B`, prio `1`).
   * **Core 0:** `net_wdt` (`8192 B`, prio `2`), `telemetry` (`8192 B`, prio `1`), `control` (`6144 B`, prio `1`), `httpd` (`8192 B`, prio `2`).
6. **Observed `v1.4.1` Footprint (`No FS 4MB (2MB APP x2)`):**
   * **Flash:** `1,208,317 / 2,031,616 B` (**59%**)
   * **RAM:** `54,572 / 327,680 B` (**16%**, `123,104 B` min free heap post-boot; all task stack HWMs have `> 2.7 KB` free).

---

## 3. Commands to Test & Operate

### A. HTTP API Commands (`http://YOUR_DEVICE_IP/`)
Replace `<TOKEN>` with your `LOGGER_TOKEN`:

```bash
# Health check (no auth required)
curl -s http://YOUR_DEVICE_IP/health

# Full live diagnostics (no auth required)
curl -s http://YOUR_DEVICE_IP/status

# Arm door monitor (2 quick chirps; triggers breach immediately if door is OPEN)
curl -s -X POST -H "Authorization: Bearer <TOKEN>" http://YOUR_DEVICE_IP/arm

# Disarm door monitor (1 longer chirp; silences any active breach alarm)
curl -s -X POST -H "Authorization: Bearer <TOKEN>" http://YOUR_DEVICE_IP/disarm

# Silence active breach alarm (keeps system ARMED)
curl -s -X POST -H "Authorization: Bearer <TOKEN>" http://YOUR_DEVICE_IP/silence

# Remote reboot (returns 409 while OTA is active)
curl -s -X POST -H "Authorization: Bearer <TOKEN>" http://YOUR_DEVICE_IP/reboot

# Upload raw-binary OTA firmware (see Section 3E below)
curl -f -X POST -H "Authorization: Bearer <TOKEN>" \
  -H "Content-Type: application/octet-stream" -H "Expect:" \
  --data-binary @ESP32Scripts/build/esp32.esp32.esp32/ESP32WROOMInternetTemperatureDoorMonitor.ino.bin \
  http://YOUR_DEVICE_IP/update
```

> **Note:** `/status` uses a `1024 B` buffer and includes `device`, `version`, `bmp_ok`, `bmp_chip_id`, `bmp_fail_count`, `bmp_err`, `bmp_temp_c`, `temp_delta_c`, `pressure_hpa`, `sea_level_hpa`, `altitude_m`, `baro_ref`, `baro_ref_elev_m`, `ota_active`, `reset_reason`, `alert_q`, `telem_q`, `failed_posts`, and `stack_hwm_b`.

### B. Serial Monitor CLI (`115200` baud)
Send any of the following commands followed by Enter:
* `status` or `diag` — Print full JSON state (same payload as `GET /status`, including DHT22, BMP280, queues, memory, OTA state, and `stack_hwm_b`).
* `arm` — Arm and persist to NVS (blocked with `ota_in_progress` during OTA).
* `disarm` — Disarm and persist to NVS (blocked with `ota_in_progress` during OTA).
* `silence` — Silence active breach alarm without disarming.
* `reboot` — Clean software restart (blocked with `ota_in_progress` during OTA).

### C. Raspberry Pi (`event-logger`) Verification Commands
SSH into your Raspberry Pi 2B (DietPi):

```bash
# Watch live service logs
journalctl -u event-logger -f

# Tail today's rotated JSONL log
tail -f /home/dietpi/event-logger/logs/events_$(date +%Y-%m-%d).jsonl

# Verify port 8080 is bound to 0.0.0.0 (not 127.0.0.1)
ss -tlnp | grep 8080

# Local health check on the Pi
curl -i http://127.0.0.1:8080/health
```

### D. Streamed Event Types
`system.boot`, `system.reboot`, `system.ota_failed`, `wifi.connected`, `net.restored`, `door.armed`, `door.disarmed`, `door.silenced`, `door.open`, `door.closed`, `door.breach`, `door.alarm_timeout`, `telemetry.dht22`, `telemetry.bmp280` (`temp_c`, `pressure_hpa`, `sea_level_hpa`, `altitude_m`, `ref`, `dht_temp_c`, `temp_delta_c`, `rssi`), `sensor.fault` (`dht22` / `bmp280`), `sensor.recovered` (`dht22` / `bmp280`).

### E. OTA Update Instructions (`esp32-hall-01`)

> **Note:** Always bump `PROGRAM_VERSION` in [ESP32WROOMInternetTemperatureDoorMonitor.ino](ESP32WROOMInternetTemperatureDoorMonitor.ino) before building so you can confirm the new firmware via `/status`. The board must already be flashed once over USB with the `No FS 4MB (2MB APP x2)` partition scheme (`PartitionScheme=no_fs`).

```bash
# 1. Build firmware .bin (ESP32-WROOM, No FS 4MB OTA partition scheme)
#    (Place the sketch in a matching folder if compiling directly with arduino-cli)
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=no_fs \
  --export-binaries ESP32Scripts/ESP32WROOMInternetTemperatureDoorMonitor.ino

# 2. Extract LOGGER_TOKEN (or export it manually) and upload raw binary
TOKEN=$(sed -n '/LOGGER_TOKEN/,/;/p' ESP32Scripts/ESP32WROOMInternetTemperatureDoorMonitor.ino \
  | sed -n 's/.*"\([^"]*\)".*/\1/p' | head -n1)

curl -f -X POST \
  -H "Authorization: Bearer $TOKEN" \
  -H "Content-Type: application/octet-stream" \
  -H "Expect:" \
  --data-binary @ESP32Scripts/build/esp32.esp32.esp32/ESP32WROOMInternetTemperatureDoorMonitor.ino.bin \
  http://YOUR_DEVICE_IP/update

# 3. Wait ~6-10 s for reboot and verify new version, sensors, and queues
curl -s http://YOUR_DEVICE_IP/status
```

**Expected responses & behavior:**
* Upload: `{"ok":true,"bytes":<size>,"action":"rebooting"}` (`HTTP 200`).
* Use `--data-binary`, **not** `-F` (`multipart/form-data` is rejected with `415`).
* During OTA: TM1637 displays static `otA `, `sensorTask`/`telemetryTask`/`netWatchdogTask` pause, `arm`/`disarm`/`reboot` return `409` (`ota_in_progress`), while `doorTask` and `buzzerTask` stay active in RAM.
* Substitute your device's current DHCP IP for `YOUR_DEVICE_IP`.

---

## 4. Troubleshooting Matrix

| Symptom | Likely Cause | Fix / Verification |
| :--- | :--- | :--- |
| **Display stuck on temp + buzzers silent (fixed after RST)** | Transient Core 1 hang or USB power dip. TM1637 holds its last frame in internal RAM. | Check `data.reset_reason` in Pi's `system.boot` log (`6` = WDT, `9` = brownout). Switch to a dedicated 5V/1A–2A wall adapter and reseat `3V3`/`GND`. |
| **Corrupted characters on Serial Monitor at 115200** | Normal ROM bootloader prints initial reset lines at `74880` baud, or macOS USB-UART sync glitch. | Ignore the first 1–2 lines at reset. If continuous, toggle baud `9600` → `115200`, check board is **ESP32 Dev Module**, and test with a direct USB cable. |
| **No sound from buzzer, but Serial shows `ARMED` / `DISARMED`** | Loose jumper on `GPIO 25` or `GND`, or failed buzzer. | Unplug USB, reseat buzzer `+` (`GPIO 25`) and `-` (`GND`), reboot, and send `arm` / `disarm`. |
| **Display shows `--°C` or `sensor.fault` event logged** | Loose DHT22 `DATA` (`GPIO 4`) wire, missing pull-up resistor, or failed sensor. | Check `3V3`/`GND`/`GPIO 4`. Bare 4-pin DHT22 requires a 4.7kΩ–10kΩ resistor between `VCC` and `DATA`. |
| **`bmp_ok: false` or BMP280 `sensor.fault` logged** | Wrong I2C wiring, `CSB` not tied to `3V3`, `SDO` floating (`0x77` vs `0x76`), or wrong chip (`0x60` BME280). | Check `SDA = GPIO 21`, `SCL = GPIO 22`, `CSB = 3V3`, `SDO = GND`, and inspect `bmp_err` / `bmp_chip_id` in `/status` (`0x56`/`0x57`/`0x58` expected). |
| **Display blank or garbled after upgrade to `v1.4.x`** | TM1637 still wired to old `GPIO 22/21` pins (now used by BMP280 I2C). | Move TM1637 `CLK` to **`GPIO 27`** and `DIO` to **`GPIO 26`**. |
| **`sent` stays `0` or `dropped` increments in `status`** | Pi unreachable, wrong `LOGGER_URL` IP, or mismatched `LOGGER_TOKEN`. | Confirm `curl http://127.0.0.1:8080/health` on Pi, verify `0.0.0.0:8080`, and test `POST /events` with the same bearer token from another LAN device. |
| **Door state always reads `OPEN` or always `CLOSED`** | Loose reed switch wire or magnet misaligned. | Move magnet away/closer while watching `curl -s http://YOUR_DEVICE_IP/status`. Verify wires are on `GPIO 32` and `GND`. |
| **OTA upload (`POST /update`) rejected** | `401` = wrong Bearer token; `408` = upload > `90 s` / weak Wi-Fi; `409` = OTA or reboot already active; `413` = binary too large / wrong partition scheme; `415` = used `-F` multipart instead of `--data-binary`. | Verify `LOGGER_TOKEN`, confirm `No FS 4MB (2MB APP x2)` partition table, and send raw binary with `curl --data-binary` and `-H "Expect:"`. |

### Common `esp_reset_reason()` Codes (`system.boot` event)
* `1` (`ESP_RST_POWERON`) — Normal power-on.
* `3` (`ESP_RST_SW`) — Software reset (`reboot` command).
* `4` (`ESP_RST_PANIC`) — Exception / Guru Meditation crash.
* `6` (`ESP_RST_TASK_WDT`) — Task Watchdog reset (a task stalled > 30s).
* `9` (`ESP_RST_BROWNOUT`) — Power supply voltage dip (upgrade USB adapter/cable).

---

## 5. Legacy Baseline Reference Snapshot (`v1.0`)

> **Note:** The current standalone firmware (`v1.4.1`, with BMP280 on I2C `21/22`, TM1637 on `27/26`, `esp_http_server` OTA, dual queues, and configurable local barometric calibration) lives in [ESP32WROOMInternetTemperatureDoorMonitor.ino](ESP32WROOMInternetTemperatureDoorMonitor.ino). Below is the earlier `v1.0` baseline snapshot kept for historical reference.

**Required Arduino Libraries for `v1.4.1`:** `DHT sensor library` (Adafruit) + `Adafruit BMP280 Library` + `Adafruit Unified Sensor` + `Adafruit BusIO`. Everything else is built into the ESP32 Arduino core.

```cpp
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <DHT.h>
#include <time.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

// ============================================================================
// 1. USER CONFIGURATION (EDIT BEFORE FLASHING)
// ============================================================================
static const char* WIFI_SSID         = "YOUR_WIFI_SSID";
static const char* WIFI_PASS         = "YOUR_WIFI_PASSWORD";

// Neutral Rust event-logger endpoint on Raspberry Pi 2B (DietPi)
static const char* LOGGER_URL        = "http://YOUR_LOGGER_HOST:8080/events";
static const char* LOGGER_TOKEN      = "REPLACE_WITH_SHARED_BEARER_TOKEN";
static const char* DEVICE_ID         = "esp32-door-01";

// Set to true to protect /arm, /disarm, /silence HTTP routes with the same token
static const bool  REQUIRE_HTTP_AUTH = true;

// IST (Asia/Kolkata): UTC+5:30, no DST
static const char* TZ_POSIX          = "IST-5:30";
static const char* NTP_PRIMARY       = "in.pool.ntp.org";
static const char* NTP_SECONDARY     = "pool.ntp.org";

// Debug log verbosity: 0=OFF, 1=ERR, 2=WARN, 3=INFO, 4=DEBUG
#define LOG_LEVEL 3

// ============================================================================
// 2. PINOUT (MATCHES 38-PIN ESP32-WROOM DIAGRAM)
// ============================================================================
static constexpr uint8_t TM1637_CLK_PIN = 22;
static constexpr uint8_t TM1637_DIO_PIN = 21;
static constexpr uint8_t BUZZER_PIN     = 25;
static constexpr uint8_t DHT22_PIN      = 4;
static constexpr uint8_t DOOR_PIN       = 32; // INPUT_PULLUP: LOW = CLOSED, HIGH = OPEN

// ============================================================================
// 3. TIMING & BEHAVIOR CONSTANTS
// ============================================================================
static constexpr uint8_t  DISPLAY_BRIGHTNESS        = 4;      // 0..7
static constexpr uint32_t DEBOUNCE_MS               = 50;
static constexpr uint32_t SENSOR_POLL_MS            = 2500;   // min 2.0s for DHT22
static constexpr uint32_t SENSOR_REPORT_MS          = 60000;  // 60s telemetry stream to Pi
static constexpr size_t   MEDIAN_WINDOW             = 5;
static constexpr uint8_t  DHT_FAIL_ALERT_THRESHOLD  = 6;      // ~15s consecutive failures
static constexpr bool     TEMP_SHOW_DECIMAL         = false;

// Buzzer patterns (ms)
static constexpr uint32_t DOOR_CLOSED_ON_MS         = 1000;
static constexpr uint32_t DOOR_OPEN_ON_MS           = 300;
static constexpr uint32_t DOOR_OPEN_GAP_MS          = 100;
static constexpr uint32_t ALARM_ON_MS               = 120;
static constexpr uint32_t ALARM_OFF_MS              = 80;
static constexpr uint32_t ALARM_MAX_MS              = 180000; // 180s safety timeout
static constexpr uint32_t ARM_CHIRP_ON_MS           = 80;
static constexpr uint32_t ARM_CHIRP_GAP_MS          = 80;
static constexpr uint32_t DISARM_CHIRP_ON_MS        = 350;

// Display cycles (ms)
static constexpr uint32_t TIME_DISPLAY_MS           = 3000;
static constexpr uint32_t COLON_BLINK_MS            = 500;
static constexpr uint32_t TEMP_DISPLAY_MS           = 3000;
static constexpr uint32_t OUTAGE_LOST_MS            = 1000;

// Connectivity watchdog (ms)
static constexpr uint32_t CHECK_INTERVAL_MS         = 2000;
static constexpr uint32_t PROBE_TIMEOUT_MS          = 1000;
static constexpr uint8_t  FAIL_THRESHOLD            = 3;
static constexpr uint32_t OUTAGE_CONFIRM_WAIT_MS    = 5000;
static constexpr uint32_t OUTAGE_ALARM_MS           = 5000;
static constexpr uint32_t OUTAGE_BEEP_ON_MS         = 150;
static constexpr uint32_t OUTAGE_BEEP_OFF_MS        = 200;
static constexpr uint32_t RESTORE_ALERT_MS          = 5000;
static constexpr uint32_t RESTORE_BEEP_ON_MS        = 1000;
static constexpr uint32_t RESTORE_BEEP_OFF_MS       = 250;

// Watchdog & Queues
static constexpr uint32_t WDT_TIMEOUT_SEC           = 30;
static constexpr size_t   EVENT_QUEUE_LEN           = 24;
static constexpr size_t   EVENT_MAX_PAYLOAD         = 256;
static constexpr size_t   CHIRP_QUEUE_LEN           = 8;

struct ProbeTarget {
    const char* ip;
    uint16_t port;
};

static const ProbeTarget FALLBACK_TARGETS[] = {
    { "1.1.1.1",        53  },
    { "8.8.8.8",        53  },
    { "9.9.9.9",        53  },
    { "208.67.222.222", 53  },
    { "1.1.1.1",        443 },
};
static constexpr size_t NUM_TARGETS = sizeof(FALLBACK_TARGETS) / sizeof(FALLBACK_TARGETS[0]);

// ============================================================================
// 4. THREAD-SAFE SERIAL LOGGER (IST TIMESTAMPS)
// ============================================================================
static SemaphoreHandle_t g_log_mux = nullptr;

static void getIstTimestamp(char* out, size_t len) {
    struct tm tm_now;
    if (getLocalTime(&tm_now, 0)) {
        strftime(out, len, "%Y-%m-%d %H:%M:%S IST", &tm_now);
    } else {
        snprintf(out, len, "uptime+%lus", (unsigned long)(millis() / 1000UL));
    }
}

static void logMsg(uint8_t lvl, const char* tag, const char* fmt, ...) {
#if LOG_LEVEL > 0
    if (lvl > LOG_LEVEL) return;
    static const char* LVL_STR[] = { "OFF", "ERR", "WRN", "INF", "DBG" };
    char ts[32];
    char body[192];
    getIstTimestamp(ts, sizeof(ts));

    va_list args;
    va_start(args, fmt);
    vsnprintf(body, sizeof(body), fmt, args);
    va_end(args);

    if (g_log_mux && xSemaphoreTake(g_log_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        Serial.printf("%s [%s] [%s] %s\n", ts, LVL_STR[lvl], tag, body);
        xSemaphoreGive(g_log_mux);
    } else {
        Serial.printf("%s [%s] [%s] %s\n", ts, LVL_STR[lvl], tag, body);
    }
#endif
}

#define LOGE(tag, fmt, ...) logMsg(1, tag, fmt, ##__VA_ARGS__)
#define LOGW(tag, fmt, ...) logMsg(2, tag, fmt, ##__VA_ARGS__)
#define LOGI(tag, fmt, ...) logMsg(3, tag, fmt, ##__VA_ARGS__)
#define LOGD(tag, fmt, ...) logMsg(4, tag, fmt, ##__VA_ARGS__)

// ============================================================================
// 5. WATCHDOG HELPER (CORE 2.x & 3.x)
// ============================================================================
static void initWatchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000U,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    if (esp_task_wdt_reconfigure(&wdt_cfg) != ESP_OK) {
        esp_task_wdt_init(&wdt_cfg);
    }
#else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
}

// ============================================================================
// 6. SHARED STATE & QUEUES
// ============================================================================
enum NetAlertPhase : uint8_t {
    NET_PHASE_NORMAL = 0,
    NET_PHASE_OUTAGE_ALARM,
    NET_PHASE_OUTAGE_SILENT,
    NET_PHASE_RESTORE_ALERT,
};

struct SystemState {
    bool armed;
    bool door_closed;
    bool breach_alarm;
    uint32_t breach_start_ms;
    bool wifi_up;
    bool internet_up;
    NetAlertPhase net_phase;
    bool sync_display_on;
    float temp_c;
    float hum_pct;
    bool sensor_ok;
    uint32_t sensor_fail_count;
    uint32_t dropped_events;
    uint32_t sent_events;
};

static SystemState g_state = {
    false, true, false, 0,
    false, true, NET_PHASE_NORMAL, false,
    NAN, NAN, false, 0,
    0, 0
};

static SemaphoreHandle_t g_state_mux = nullptr;
static Preferences g_prefs;

struct EventItem { char json[EVENT_MAX_PAYLOAD]; };
static QueueHandle_t g_event_queue = nullptr;

struct ChirpCommand { uint8_t pulses; uint16_t on_ms; uint16_t off_ms; };
static QueueHandle_t g_chirp_queue = nullptr;

static void queueChirp(uint8_t pulses, uint16_t on_ms, uint16_t off_ms) {
    if (!g_chirp_queue) return;
    ChirpCommand cmd = { pulses, on_ms, off_ms };
    xQueueSend(g_chirp_queue, &cmd, 0);
}

static void saveArmedState(bool armed) { g_prefs.putBool("armed", armed); }

static void emitEvent(const char* type, const char* severity, const char* data_json) {
    if (!g_event_queue) return;
    EventItem item;
    int n = snprintf(item.json, sizeof(item.json),
        "{\"device\":\"%s\",\"type\":\"%s\",\"severity\":\"%s\",\"data\":%s}",
        DEVICE_ID, type, severity, data_json);
    if (n <= 0 || n >= (int)sizeof(item.json)) return;

    if (xQueueSend(g_event_queue, &item, 0) != pdTRUE) {
        EventItem discarded;
        xQueueReceive(g_event_queue, &discarded, 0);
        xQueueSend(g_event_queue, &item, 0);
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
            g_state.dropped_events++;
            xSemaphoreGive(g_state_mux);
        }
    }
}

// ============================================================================
// 7. THREAD-SAFE BIT-BANGED TM1637 DRIVER
// ============================================================================
class TM1637Driver {
public:
    TM1637Driver(uint8_t clk, uint8_t dio, uint8_t brightness)
        : _clk(clk), _dio(dio), _brightness(brightness > 7 ? 7 : brightness) {}

    void begin() {
        _mux = xSemaphoreCreateMutex();
        pinMode(_clk, OUTPUT);
        pinMode(_dio, OUTPUT);
        digitalWrite(_clk, HIGH);
        digitalWrite(_dio, HIGH);
        clear();
    }

    void writeRaw(const uint8_t segs[4]) {
        if (!_mux || xSemaphoreTake(_mux, pdMS_TO_TICKS(100)) != pdTRUE) return;
        start(); writeByte(0x40); stop();
        start(); writeByte(0xC0);
        for (int i = 0; i < 4; ++i) writeByte(segs[i]);
        stop();
        start(); writeByte(0x88 | _brightness); stop();
        xSemaphoreGive(_mux);
    }

    void clear() {
        if (!_mux || xSemaphoreTake(_mux, pdMS_TO_TICKS(100)) != pdTRUE) return;
        start(); writeByte(0x40); stop();
        start(); writeByte(0xC0);
        for (int i = 0; i < 4; ++i) writeByte(0x00);
        stop();
        start(); writeByte(0x80); stop();
        xSemaphoreGive(_mux);
    }

    void showText(const char* text) {
        uint8_t segs[4] = { 0, 0, 0, 0 };
        size_t len = strlen(text);
        for (size_t i = 0; i < 4 && i < len; ++i) segs[i] = charToSeg(text[i]);
        writeRaw(segs);
    }

    void showTime12h(bool colon_on) {
        struct tm tm_now;
        if (!getLocalTime(&tm_now, 0)) { showText("----"); return; }
        int hr = tm_now.tm_hour % 12; if (hr == 0) hr = 12;
        int mn = tm_now.tm_min;
        uint8_t segs[4] = {
            charToSeg('0' + (hr / 10)), charToSeg('0' + (hr % 10)),
            charToSeg('0' + (mn / 10)), charToSeg('0' + (mn % 10)),
        };
        if (colon_on) segs[1] |= 0x80;
        writeRaw(segs);
    }

    void showTemperature(float temp_c, bool sensor_ok) {
        if (!sensor_ok || isnan(temp_c)) {
            uint8_t segs[4] = { 0x40, 0x40, 0x63, 0x39 };
            writeRaw(segs);
            return;
        }
        int rounded = constrain((int)lroundf(temp_c), -9, 99);
        char num[4];
        snprintf(num, sizeof(num), "%2d", rounded);
        uint8_t segs[4] = { charToSeg(num[0]), charToSeg(num[1]), 0x63, 0x39 };
        writeRaw(segs);
    }

private:
    uint8_t _clk, _dio, _brightness;
    SemaphoreHandle_t _mux = nullptr;
    static void bitDelay() { delayMicroseconds(50); }
    static uint8_t charToSeg(char c) {
        switch (c) {
            case '0': return 0x3F; case '1': return 0x06; case '2': return 0x5B;
            case '3': return 0x4F; case '4': return 0x66; case '5': return 0x6D;
            case '6': return 0x7D; case '7': return 0x07; case '8': return 0x7F;
            case '9': return 0x6F; case '-': return 0x40; case 'C': return 0x39;
            case 'E': return 0x79; case 'r': return 0x50; case 'L': return 0x38;
            case 'o': return 0x5C; case 's': return 0x6D; case 't': return 0x78;
            case 'c': return 0x58; case 'n': return 0x54; default:  return 0x00;
        }
    }
    void start() { digitalWrite(_dio, HIGH); digitalWrite(_clk, HIGH); bitDelay(); digitalWrite(_dio, LOW); bitDelay(); }
    void stop()  { digitalWrite(_clk, LOW); bitDelay(); digitalWrite(_dio, LOW); bitDelay(); digitalWrite(_clk, HIGH); bitDelay(); digitalWrite(_dio, HIGH); bitDelay(); }
    void writeByte(uint8_t data) {
        for (int i = 0; i < 8; ++i) {
            digitalWrite(_clk, LOW); bitDelay();
            digitalWrite(_dio, (data & 0x01) ? HIGH : LOW); bitDelay();
            digitalWrite(_clk, HIGH); bitDelay();
            data >>= 1;
        }
        digitalWrite(_clk, LOW); digitalWrite(_dio, LOW); bitDelay();
        digitalWrite(_clk, HIGH); bitDelay();
        digitalWrite(_clk, LOW); bitDelay();
    }
};

static TM1637Driver g_display(TM1637_CLK_PIN, TM1637_DIO_PIN, DISPLAY_BRIGHTNESS);
static DHT g_dht(DHT22_PIN, DHT22);
static WebServer g_server(80);

// ============================================================================
// 8. COMMAND HANDLERS (HTTP API & SERIAL CLI)
// ============================================================================
static void formatStatusJson(char* out, size_t len) {
    SystemState s;
    xSemaphoreTake(g_state_mux, portMAX_DELAY); s = g_state; xSemaphoreGive(g_state_mux);
    char temp_str[12], hum_str[12];
    if (s.sensor_ok && !isnan(s.temp_c)) snprintf(temp_str, sizeof(temp_str), "%.1f", s.temp_c); else strcpy(temp_str, "null");
    if (s.sensor_ok && !isnan(s.hum_pct)) snprintf(hum_str, sizeof(hum_str), "%.1f", s.hum_pct); else strcpy(hum_str, "null");
    snprintf(out, len,
        "{\"ok\":true,\"armed\":%s,\"door\":\"%s\",\"alarm\":%s,"
        "\"wifi\":%s,\"internet\":%s,\"rssi\":%d,"
        "\"temp_c\":%s,\"humidity_pct\":%s,\"sensor_ok\":%s,"
        "\"uptime_s\":%lu,\"free_heap\":%lu,\"sent\":%lu,\"dropped\":%lu}",
        s.armed ? "true" : "false", s.door_closed ? "CLOSED" : "OPEN", s.breach_alarm ? "true" : "false",
        s.wifi_up ? "true" : "false", s.internet_up ? "true" : "false", s.wifi_up ? WiFi.RSSI() : 0,
        temp_str, hum_str, s.sensor_ok ? "true" : "false",
        (unsigned long)(millis() / 1000UL), (unsigned long)ESP.getFreeHeap(),
        (unsigned long)s.sent_events, (unsigned long)s.dropped_events);
}

static void executeCommand(const char* raw_cmd, char* resp_out, size_t resp_len) {
    if (strcasecmp(raw_cmd, "arm") == 0) {
        bool trigger_breach = false;
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        g_state.armed = true;
        if (!g_state.door_closed) { g_state.breach_alarm = true; g_state.breach_start_ms = millis(); trigger_breach = true; }
        bool closed = g_state.door_closed;
        xSemaphoreGive(g_state_mux);
        saveArmedState(true);
        queueChirp(2, ARM_CHIRP_ON_MS, ARM_CHIRP_GAP_MS);
        LOGI("CMD", "ARMED (door=%s, breach=%d)", closed ? "CLOSED" : "OPEN", trigger_breach);
        char data[64];
        snprintf(data, sizeof(data), "{\"door\":\"%s\",\"breach\":%s}", closed ? "CLOSED" : "OPEN", trigger_breach ? "true" : "false");
        emitEvent("door.armed", trigger_breach ? "warn" : "info", data);
        formatStatusJson(resp_out, resp_len);
    } else if (strcasecmp(raw_cmd, "disarm") == 0) {
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        bool was_alarm = g_state.breach_alarm;
        g_state.armed = false; g_state.breach_alarm = false;
        bool closed = g_state.door_closed;
        xSemaphoreGive(g_state_mux);
        saveArmedState(false);
        digitalWrite(BUZZER_PIN, LOW);
        queueChirp(1, DISARM_CHIRP_ON_MS, 0);
        LOGI("CMD", "DISARMED (was_alarm=%d, door=%s)", was_alarm, closed ? "CLOSED" : "OPEN");
        char data[64];
        snprintf(data, sizeof(data), "{\"was_alarm\":%s,\"door\":\"%s\"}", was_alarm ? "true" : "false", closed ? "CLOSED" : "OPEN");
        emitEvent("door.disarmed", "info", data);
        formatStatusJson(resp_out, resp_len);
    } else if (strcasecmp(raw_cmd, "silence") == 0) {
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        g_state.breach_alarm = false;
        bool armed = g_state.armed, closed = g_state.door_closed;
        xSemaphoreGive(g_state_mux);
        digitalWrite(BUZZER_PIN, LOW);
        LOGI("CMD", "SILENCE (armed=%d, door=%s)", armed, closed ? "CLOSED" : "OPEN");
        char data[64];
        snprintf(data, sizeof(data), "{\"armed\":%s,\"door\":\"%s\"}", armed ? "true" : "false", closed ? "CLOSED" : "OPEN");
        emitEvent("door.silenced", "info", data);
        formatStatusJson(resp_out, resp_len);
    } else if (strcasecmp(raw_cmd, "status") == 0 || strcasecmp(raw_cmd, "diag") == 0) {
        formatStatusJson(resp_out, resp_len);
    } else if (strcasecmp(raw_cmd, "reboot") == 0) {
        snprintf(resp_out, resp_len, "{\"ok\":true,\"action\":\"rebooting\"}");
        emitEvent("system.reboot", "warn", "{\"reason\":\"manual_cmd\"}");
        delay(200);
        ESP.restart();
    } else {
        snprintf(resp_out, resp_len, "{\"ok\":false,\"error\":\"unknown_command\"}");
    }
}

static bool isAuthorizedHttp() {
    if (!REQUIRE_HTTP_AUTH) return true;
    if (!g_server.hasHeader("Authorization")) return false;
    char expected[160];
    snprintf(expected, sizeof(expected), "Bearer %s", LOGGER_TOKEN);
    return g_server.header("Authorization").equals(expected);
}

static void registerHttpRoutes() {
    const char* hdrs[] = { "Authorization" };
    g_server.collectHeaders(hdrs, 1);
    g_server.on("/health", HTTP_GET, []() { g_server.send(200, "application/json", "{\"ok\":true}"); });
    g_server.on("/status", HTTP_GET, []() { char buf[384]; formatStatusJson(buf, sizeof(buf)); g_server.send(200, "application/json", buf); });
    auto handleMutate = [](const char* cmd) {
        if (!isAuthorizedHttp()) { g_server.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}"); return; }
        char buf[384]; executeCommand(cmd, buf, sizeof(buf)); g_server.send(200, "application/json", buf);
    };
    g_server.on("/arm",     HTTP_POST, [handleMutate]() { handleMutate("arm"); });
    g_server.on("/disarm",  HTTP_POST, [handleMutate]() { handleMutate("disarm"); });
    g_server.on("/silence", HTTP_POST, [handleMutate]() { handleMutate("silence"); });
    g_server.on("/reboot",  HTTP_POST, [handleMutate]() { handleMutate("reboot"); });
    g_server.begin();
}

// ============================================================================
// 9. FREERTOS TASKS
// ============================================================================
static void doorTask(void*) {
    esp_task_wdt_add(nullptr);
    bool stable_closed = (digitalRead(DOOR_PIN) == LOW), last_raw = stable_closed;
    uint32_t last_change_ms = millis();
    xSemaphoreTake(g_state_mux, portMAX_DELAY);
    g_state.door_closed = stable_closed;
    if (g_state.armed && !stable_closed) {
        g_state.breach_alarm = true; g_state.breach_start_ms = millis();
        emitEvent("door.breach", "critical", "{\"source\":\"startup\"}");
    }
    xSemaphoreGive(g_state_mux);
    for (;;) {
        esp_task_wdt_reset();
        bool raw_closed = (digitalRead(DOOR_PIN) == LOW);
        if (raw_closed != last_raw) { last_raw = raw_closed; last_change_ms = millis(); }
        if ((millis() - last_change_ms >= DEBOUNCE_MS) && (raw_closed != stable_closed)) {
            stable_closed = raw_closed;
            bool armed_now = false, breach_now = false;
            xSemaphoreTake(g_state_mux, portMAX_DELAY);
            g_state.door_closed = stable_closed; armed_now = g_state.armed;
            if (!stable_closed && armed_now) { g_state.breach_alarm = true; g_state.breach_start_ms = millis(); breach_now = true; }
            xSemaphoreGive(g_state_mux);
            if (stable_closed) {
                emitEvent("door.closed", "info", armed_now ? "{\"armed\":true}" : "{\"armed\":false}");
                if (!breach_now) queueChirp(1, DOOR_CLOSED_ON_MS, 0);
            } else if (breach_now) {
                emitEvent("door.breach", "critical", "{\"armed\":true}");
            } else {
                emitEvent("door.open", "info", "{\"armed\":false}");
                queueChirp(2, DOOR_OPEN_ON_MS, DOOR_OPEN_GAP_MS);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

static void buzzerTask(void*) {
    esp_task_wdt_add(nullptr);
    for (;;) {
        esp_task_wdt_reset();
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        bool breach = g_state.breach_alarm, sync_on = g_state.sync_display_on;
        uint32_t breach_start = g_state.breach_start_ms;
        NetAlertPhase nphase = g_state.net_phase;
        xSemaphoreGive(g_state_mux);

        if (breach) {
            if (millis() - breach_start >= ALARM_MAX_MS) {
                xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.breach_alarm = false; xSemaphoreGive(g_state_mux);
                digitalWrite(BUZZER_PIN, LOW);
                emitEvent("door.alarm_timeout", "warn", "{\"armed\":true}");
                continue;
            }
            digitalWrite(BUZZER_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(ALARM_ON_MS));
            digitalWrite(BUZZER_PIN, LOW);  vTaskDelay(pdMS_TO_TICKS(ALARM_OFF_MS));
            continue;
        }
        if (nphase == NET_PHASE_OUTAGE_ALARM || nphase == NET_PHASE_RESTORE_ALERT) {
            digitalWrite(BUZZER_PIN, sync_on ? HIGH : LOW);
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }
        ChirpCommand cmd;
        if (xQueueReceive(g_chirp_queue, &cmd, pdMS_TO_TICKS(40)) == pdTRUE) {
            for (uint8_t i = 0; i < cmd.pulses; ++i) {
                xSemaphoreTake(g_state_mux, portMAX_DELAY);
                bool abort_c = g_state.breach_alarm || g_state.net_phase == NET_PHASE_OUTAGE_ALARM || g_state.net_phase == NET_PHASE_RESTORE_ALERT;
                xSemaphoreGive(g_state_mux);
                if (abort_c) break;
                digitalWrite(BUZZER_PIN, HIGH); vTaskDelay(pdMS_TO_TICKS(cmd.on_ms));
                digitalWrite(BUZZER_PIN, LOW);
                if (i + 1 < cmd.pulses && cmd.off_ms > 0) vTaskDelay(pdMS_TO_TICKS(cmd.off_ms));
            }
        } else {
            digitalWrite(BUZZER_PIN, LOW);
        }
    }
}

static float calcMedian(const float* arr, size_t count) {
    float tmp[MEDIAN_WINDOW];
    for (size_t i = 0; i < count; ++i) tmp[i] = arr[i];
    for (size_t i = 1; i < count; ++i) {
        float key = tmp[i]; int j = (int)i - 1;
        while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
        tmp[j + 1] = key;
    }
    return tmp[count / 2];
}

static void sensorTask(void*) {
    esp_task_wdt_add(nullptr);
    g_dht.begin();
    float t_win[MEDIAN_WINDOW] = {0}, h_win[MEDIAN_WINDOW] = {0};
    size_t win_idx = 0, win_count = 0;
    uint32_t consec_fails = 0, last_report_ms = 0;
    bool fault_reported = false;
    vTaskDelay(pdMS_TO_TICKS(2000));
    for (;;) {
        esp_task_wdt_reset();
        float raw_t = g_dht.readTemperature(), raw_h = g_dht.readHumidity();
        if (!isnan(raw_t) && !isnan(raw_h) && raw_t >= -40.0f && raw_t <= 80.0f && raw_h >= 0.0f && raw_h <= 100.0f) {
            consec_fails = 0;
            if (fault_reported) { fault_reported = false; emitEvent("sensor.recovered", "info", "{\"sensor\":\"dht22\"}"); }
            t_win[win_idx] = raw_t; h_win[win_idx] = raw_h;
            win_idx = (win_idx + 1) % MEDIAN_WINDOW;
            if (win_count < MEDIAN_WINDOW) win_count++;
            float med_t = calcMedian(t_win, win_count), med_h = calcMedian(h_win, win_count);
            xSemaphoreTake(g_state_mux, portMAX_DELAY);
            g_state.temp_c = med_t; g_state.hum_pct = med_h; g_state.sensor_ok = true; g_state.sensor_fail_count = 0;
            xSemaphoreGive(g_state_mux);
            if (millis() - last_report_ms >= SENSOR_REPORT_MS) {
                last_report_ms = millis();
                char data[96];
                snprintf(data, sizeof(data), "{\"temp_c\":%.1f,\"humidity_pct\":%.1f,\"rssi\":%d}",
                         med_t, med_h, WiFi.isConnected() ? WiFi.RSSI() : 0);
                emitEvent("env.reading", "info", data);
            }
        } else {
            consec_fails++;
            xSemaphoreTake(g_state_mux, portMAX_DELAY);
            g_state.sensor_fail_count = consec_fails;
            if (consec_fails >= DHT_FAIL_ALERT_THRESHOLD) g_state.sensor_ok = false;
            xSemaphoreGive(g_state_mux);
            if (consec_fails == DHT_FAIL_ALERT_THRESHOLD && !fault_reported) {
                fault_reported = true;
                emitEvent("sensor.fault", "error", "{\"sensor\":\"dht22\"}");
                g_dht.begin();
            } else if (consec_fails > 0 && consec_fails % 24 == 0) g_dht.begin();
        }
        vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_MS));
    }
}

static void displayTask(void*) {
    esp_task_wdt_add(nullptr);
    for (;;) {
        esp_task_wdt_reset();
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        NetAlertPhase phase = g_state.net_phase;
        bool sync_on = g_state.sync_display_on, sensor_ok = g_state.sensor_ok;
        float temp_c = g_state.temp_c;
        xSemaphoreGive(g_state_mux);

        if (phase == NET_PHASE_OUTAGE_ALARM) { if (sync_on) g_display.showText("Lost"); else g_display.clear(); vTaskDelay(pdMS_TO_TICKS(40)); continue; }
        if (phase == NET_PHASE_RESTORE_ALERT) { if (sync_on) g_display.showText("conn"); else g_display.clear(); vTaskDelay(pdMS_TO_TICKS(40)); continue; }

        uint32_t start = millis(); bool colon = true;
        while (millis() - start < TIME_DISPLAY_MS) {
            esp_task_wdt_reset();
            xSemaphoreTake(g_state_mux, portMAX_DELAY); NetAlertPhase cur = g_state.net_phase; xSemaphoreGive(g_state_mux);
            if (cur == NET_PHASE_OUTAGE_ALARM || cur == NET_PHASE_RESTORE_ALERT) break;
            g_display.showTime12h(colon); colon = !colon;
            vTaskDelay(pdMS_TO_TICKS(COLON_BLINK_MS));
        }
        start = millis();
        while (millis() - start < TEMP_DISPLAY_MS) {
            esp_task_wdt_reset();
            xSemaphoreTake(g_state_mux, portMAX_DELAY);
            NetAlertPhase cur = g_state.net_phase; sensor_ok = g_state.sensor_ok; temp_c = g_state.temp_c;
            xSemaphoreGive(g_state_mux);
            if (cur == NET_PHASE_OUTAGE_ALARM || cur == NET_PHASE_RESTORE_ALERT) break;
            g_display.showTemperature(temp_c, sensor_ok);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        xSemaphoreTake(g_state_mux, portMAX_DELAY); phase = g_state.net_phase; xSemaphoreGive(g_state_mux);
        if (phase == NET_PHASE_OUTAGE_SILENT) { g_display.showText("Lost"); vTaskDelay(pdMS_TO_TICKS(OUTAGE_LOST_MS)); }
    }
}

static bool probeInternetOnce() {
    if (!WiFi.isConnected()) return false;
    for (size_t i = 0; i < NUM_TARGETS; ++i) {
        WiFiClient client;
        if (client.connect(FALLBACK_TARGETS[i].ip, FALLBACK_TARGETS[i].port, PROBE_TIMEOUT_MS)) { client.stop(); return true; }
    }
    return false;
}

static void netWatchdogTask(void*) {
    esp_task_wdt_add(nullptr);
    uint8_t consec_fails = 0;
    uint32_t first_fail_ms = 0, wifi_backoff_ms = 2000, last_wifi_try_ms = 0;
    bool ntp_configured = false;
    for (;;) {
        esp_task_wdt_reset();
        bool wifi_ok = WiFi.isConnected();
        xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.wifi_up = wifi_ok; xSemaphoreGive(g_state_mux);
        if (!wifi_ok) {
            if (millis() - last_wifi_try_ms >= wifi_backoff_ms) {
                last_wifi_try_ms = millis();
                WiFi.disconnect(false); WiFi.begin(WIFI_SSID, WIFI_PASS);
                wifi_backoff_ms = min<uint32_t>(wifi_backoff_ms * 2, 30000);
            }
        } else {
            wifi_backoff_ms = 2000;
            if (!ntp_configured) {
                configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
                ntp_configured = true;
                emitEvent("wifi.connected", "info", "{\"tz\":\"IST-5:30\"}");
            }
        }
        if (probeInternetOnce()) {
            consec_fails = 0;
            xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.internet_up = true; xSemaphoreGive(g_state_mux);
            vTaskDelay(pdMS_TO_TICKS(CHECK_INTERVAL_MS));
            continue;
        }
        if (consec_fails == 0) first_fail_ms = millis();
        consec_fails++;
        if (consec_fails < FAIL_THRESHOLD) { vTaskDelay(pdMS_TO_TICKS(CHECK_INTERVAL_MS)); continue; }
        uint32_t grace_end = millis() + OUTAGE_CONFIRM_WAIT_MS; bool recovered = false;
        while ((int32_t)(millis() - grace_end) < 0) {
            esp_task_wdt_reset();
            if (probeInternetOnce()) { recovered = true; break; }
            vTaskDelay(pdMS_TO_TICKS(250));
        }
        if (recovered) { consec_fails = 0; continue; }

        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        g_state.internet_up = false; g_state.net_phase = NET_PHASE_OUTAGE_ALARM; g_state.sync_display_on = true;
        xSemaphoreGive(g_state_mux);
        uint32_t alarm_end = millis() + OUTAGE_ALARM_MS; bool restored = false;
        while ((int32_t)(millis() - alarm_end) < 0 && !restored) {
            esp_task_wdt_reset();
            xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.sync_display_on = true; xSemaphoreGive(g_state_mux);
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_BEEP_ON_MS));
            if (probeInternetOnce()) { restored = true; break; }
            xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.sync_display_on = false; xSemaphoreGive(g_state_mux);
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_BEEP_OFF_MS));
            if (probeInternetOnce()) { restored = true; break; }
        }
        if (!restored) {
            xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.net_phase = NET_PHASE_OUTAGE_SILENT; g_state.sync_display_on = false; xSemaphoreGive(g_state_mux);
            while (!restored) {
                esp_task_wdt_reset();
                if (!WiFi.isConnected() && (millis() - last_wifi_try_ms >= wifi_backoff_ms)) {
                    last_wifi_try_ms = millis(); WiFi.disconnect(false); WiFi.begin(WIFI_SSID, WIFI_PASS);
                    wifi_backoff_ms = min<uint32_t>(wifi_backoff_ms * 2, 30000);
                }
                if (probeInternetOnce()) { restored = true; break; }
                vTaskDelay(pdMS_TO_TICKS(200));
            }
        }
        uint32_t downtime_s = (millis() - first_fail_ms) / 1000UL;
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        g_state.internet_up = true; g_state.net_phase = NET_PHASE_RESTORE_ALERT; g_state.sync_display_on = true;
        xSemaphoreGive(g_state_mux);
        char data[64]; snprintf(data, sizeof(data), "{\"downtime_s\":%lu}", (unsigned long)downtime_s);
        emitEvent("net.restored", "info", data);
        uint32_t restore_end = millis() + RESTORE_ALERT_MS;
        while ((int32_t)(millis() - restore_end) < 0) {
            esp_task_wdt_reset();
            xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.sync_display_on = true; xSemaphoreGive(g_state_mux);
            vTaskDelay(pdMS_TO_TICKS(RESTORE_BEEP_ON_MS));
            xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.sync_display_on = false; xSemaphoreGive(g_state_mux);
            vTaskDelay(pdMS_TO_TICKS(RESTORE_BEEP_OFF_MS));
        }
        xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.net_phase = NET_PHASE_NORMAL; g_state.sync_display_on = false; xSemaphoreGive(g_state_mux);
        consec_fails = 0;
    }
}

static void telemetryTask(void*) {
    esp_task_wdt_add(nullptr);
    char auth_header[160];
    snprintf(auth_header, sizeof(auth_header), "Bearer %s", LOGGER_TOKEN);
    EventItem item;
    for (;;) {
        esp_task_wdt_reset();
        if (xQueueReceive(g_event_queue, &item, pdMS_TO_TICKS(500)) != pdTRUE) continue;
        if (!WiFi.isConnected()) { vTaskDelay(pdMS_TO_TICKS(250)); continue; }
        HTTPClient http; http.setConnectTimeout(1500); http.setTimeout(2000);
        if (http.begin(LOGGER_URL)) {
            http.addHeader("Content-Type", "application/json");
            http.addHeader("Authorization", auth_header);
            int code = http.POST((uint8_t*)item.json, strlen(item.json));
            if (code >= 200 && code < 300) {
                xSemaphoreTake(g_state_mux, portMAX_DELAY); g_state.sent_events++; xSemaphoreGive(g_state_mux);
            }
            http.end();
        }
    }
}

static void controlTask(void*) {
    esp_task_wdt_add(nullptr);
    char line[64]; size_t idx = 0;
    for (;;) {
        esp_task_wdt_reset();
        g_server.handleClient();
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (c == '\r' || c == '\n') {
                if (idx > 0) { line[idx] = '\0'; char resp[384]; executeCommand(line, resp, sizeof(resp)); Serial.println(resp); idx = 0; }
            } else if (idx < sizeof(line) - 1) line[idx++] = c;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    btStop();
    g_log_mux = xSemaphoreCreateMutex();
    g_state_mux = xSemaphoreCreateMutex();
    g_event_queue = xQueueCreate(EVENT_QUEUE_LEN, sizeof(EventItem));
    g_chirp_queue = xQueueCreate(CHIRP_QUEUE_LEN, sizeof(ChirpCommand));
    pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
    pinMode(DOOR_PIN, INPUT_PULLUP);
    g_display.begin(); g_display.showText("----");
    g_prefs.begin("door_mon", false);
    g_state.armed = g_prefs.getBool("armed", false);
    WiFi.mode(WIFI_STA); WiFi.setSleep(WIFI_PS_MIN_MODEM); WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
    registerHttpRoutes();
    initWatchdog();
    LOGI("BOOT", "Started %s | armed=%d | reset_reason=%d | free_heap=%lu",
         DEVICE_ID, g_state.armed, (int)esp_reset_reason(), (unsigned long)ESP.getFreeHeap());
    char boot_data[96];
    snprintf(boot_data, sizeof(boot_data), "{\"reset_reason\":%d,\"armed\":%s,\"free_heap\":%lu}",
             (int)esp_reset_reason(), g_state.armed ? "true" : "false", (unsigned long)ESP.getFreeHeap());
    emitEvent("system.boot", "info", boot_data);
    xTaskCreatePinnedToCore(doorTask,        "door",      3072, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(buzzerTask,      "buzzer",    2560, nullptr, 3, nullptr, 1);
    xTaskCreatePinnedToCore(sensorTask,      "sensor",    3584, nullptr, 1, nullptr, 1);
    xTaskCreatePinnedToCore(displayTask,     "display",   3072, nullptr, 1, nullptr, 1);
    xTaskCreatePinnedToCore(netWatchdogTask, "net_wdt",   6144, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(telemetryTask,   "telemetry", 6144, nullptr, 1, nullptr, 0);
    xTaskCreatePinnedToCore(controlTask,     "control",   5120, nullptr, 1, nullptr, 0);
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
```