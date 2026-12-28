# HomeIOTScripts

Hardened ESP32 FreeRTOS firmware sketches, maintenance guides, wiring diagrams, and pinout references for home environment and security monitoring.

Both devices stream JSON events over LAN HTTP (with Bearer authentication) to a local event-logger endpoint, run `esp_http_server` with local diagnostics (`/health`, `/status`, `/reboot`) and authenticated raw-binary OTA updates (`POST /update`), provide a USB serial CLI (`115200` baud), and use hardware task watchdogs for unattended operation.

## Projects

| Project | Version | MCU | Hardware & Highlights | Firmware | Guide | Wiring Diagram | Pinout |
| --- | :---: | --- | --- | --- | --- | --- | --- |
| **Internet Temperature Monitor** (`esp32-c3-bed-01`) | `v1.3.3` | ESP32-C3 Super Mini (single-core, Core 0) | DHT22 (RMT RX, zero IRQ masking), SSD1306 0.96" I2C OLED (`0x3C`, 5 s Env / 5 s Pressure pages, anti-burn-in) + BMP280 (`0x76`) wired in parallel via Y-splices on GPIO 3/4, RGB status LED, OTA | [ESP32C3MiniInternetTemperatureMonitor.ino](ESP32Scripts/ESP32C3MiniInternetTemperatureMonitor.ino) | [Guide](ESP32Scripts/esp32-c3-mini-temperature-monitor-maintenance-guide.md) | [Circuit SVG](ESP32Scripts/esp32-c3-mini-temperature-monitor-circuit.svg) | [Pinout PNG](ESP32Scripts/esp32-c3-mini-temperature-monitor-pinout.png) |
| **Internet Temperature & Door Monitor** (`esp32-hall-01` / `esp32-door-01`) | `v1.3.4` | ESP32-WROOM-32 (38-pin DevKit, dual-core) | Magnetic reed switch (`GPIO 32`), DHT22 (`GPIO 4`), TM1637 4-digit display (`GPIO 22/21`), 3.3 V active buzzer (`GPIO 25`), dual queues + poison protection, OTA | [ESP32WROOMInternetTemperatureDoorMonitor.ino](ESP32Scripts/ESP32WROOMInternetTemperatureDoorMonitor.ino) | [Guide](ESP32Scripts/esp32-wroom-temperature-door-monitor-maintenance-guide.md) | [Circuit SVG](ESP32Scripts/esp32-wroom-temperature-door-monitor-circuit.svg) | [Pinout JPG](ESP32Scripts/esp32-wroom-temperature-door-monitor-pinout.jpg) |

## Reference Guides

- [ESP32 and Raspberry Pi: Home Sensors and Modules Reference Guide](ESP32%20and%20Raspberry%20Pi%20Home%20Sensors%20and%20Modules%20Reference%20Guide.md) — covers ESP32 architecture and power modes, analog/digital signals, UART/I²C/SPI/I²S/1-Wire protocols, pin tables (ESP32 DevKit & Raspberry Pi 40-pin), common sensors/modules, Wi-Fi/ESP-NOW/Bluetooth, NTP, reset/crash codes, and troubleshooting.

## Repository Structure

```text
HomeIOTScripts/
├── README.md
├── ESP32 and Raspberry Pi Home Sensors and Modules Reference Guide.md
└── ESP32Scripts/
    ├── ESP32C3MiniInternetTemperatureMonitor.ino
    ├── ESP32WROOMInternetTemperatureDoorMonitor.ino
    ├── esp32-c3-mini-temperature-monitor-circuit.svg
    ├── esp32-c3-mini-temperature-monitor-maintenance-guide.md
    ├── esp32-c3-mini-temperature-monitor-pinout.png
    ├── esp32-wroom-temperature-door-monitor-circuit.svg
    ├── esp32-wroom-temperature-door-monitor-maintenance-guide.md
    └── esp32-wroom-temperature-door-monitor-pinout.jpg
```

## Configuration Before Flashing

Secrets, tokens, and LAN IP addresses have been redacted across all files. Replace the placeholders in Section 1 (`USER CONFIGURATION`) of each sketch before flashing:

| Constant | Placeholder |
| --- | --- |
| `WIFI_SSID` | `"YOUR_WIFI_SSID"` |
| `WIFI_PASS` | `"YOUR_WIFI_PASSWORD"` |
| `LOGGER_URL` | `"http://YOUR_LOGGER_HOST:8080/events"` |
| `LOGGER_TOKEN` | `"REPLACE_WITH_SHARED_BEARER_TOKEN"` |
| `BMP280_REF_NAME` / `BMP280_REF_ELEVATION_M` | `"local_ref"` / `0.0f` (ESP32-C3 sketch only) |

> **Tip:** Consider moving credentials into an untracked header (such as `secrets.h`) before committing changes after configuring your devices.

### Arduino IDE & OTA Notes

- Arduino IDE expects each `.ino` sketch to live in a folder with the same name as the `.ino` file when opened directly; copy or place the sketch into a matching folder if needed.
- **Partition scheme (required for OTA):** flash both boards once over USB using **`No FS 4MB (2MB APP x2)`** (`PartitionScheme=no_fs`). Subsequent updates can be pushed over LAN via raw-binary `POST /update` (`curl --data-binary`, not `-F`).
- Bump `FW_VERSION` (ESP32-C3) or `PROGRAM_VERSION` (ESP32-WROOM) before each OTA build so you can confirm the switch via `/status`.
  - [ESP32-C3 OTA instructions](ESP32Scripts/esp32-c3-mini-temperature-monitor-maintenance-guide.md#7-ota-update-instructions)
  - [ESP32-WROOM OTA instructions](ESP32Scripts/esp32-wroom-temperature-door-monitor-maintenance-guide.md#e-ota-update-instructions-esp32-hall-01)
- Required libraries:
  - **ESP32-C3 Temperature Monitor:** `Adafruit SSD1306`, `Adafruit GFX Library`, `Adafruit BMP280 Library` (+ `Adafruit Unified Sensor`, `Adafruit BusIO`); built-in RMT RX open-drain DHT22 driver (`driver/rmt_rx.h`) included.
  - **ESP32-WROOM Temperature & Door Monitor:** `DHT sensor library` (Adafruit), `Adafruit Unified Sensor`.
- See each project's maintenance guide for exact board settings, pinout tables, API endpoints, serial CLI commands, event schemas, and troubleshooting steps.
