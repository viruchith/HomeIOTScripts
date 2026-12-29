# HomeIOTScripts

Hardened ESP32 FreeRTOS firmware sketches, maintenance guides, wiring diagrams, pinout references, and 3D-printable enclosures for home environment and security monitoring.

Both devices stream JSON events over LAN HTTP (with Bearer authentication) to a local event-logger endpoint, run `esp_http_server` with local diagnostics (`/health`, `/status`, `/reboot`) and authenticated raw-binary OTA updates (`POST /update`), provide a USB serial CLI (`115200` baud), and use hardware task watchdogs for unattended operation.

## Projects

| Project | Version | MCU | Hardware & Highlights | Firmware | Guide | Wiring Diagram | Pinout |
| --- | :---: | --- | --- | --- | --- | --- | --- |
| **Internet Temperature Monitor** (`esp32-c3-bed-01`) | `v1.3.4` | ESP32-C3 Super Mini (single-core, Core 0) | DHT22 (RMT RX, zero IRQ masking), SSD1306 0.96" I2C OLED (`0x3C`, 5 s Env / 5 s Pressure pages, anti-burn-in) + BMP280 (`0x76`) wired in parallel via Y-splices on GPIO 3/4, RGB status LED, OTA | [ESP32C3MiniInternetTemperatureMonitor.ino](ESP32Scripts/ESP32C3MiniInternetTemperatureMonitor.ino) | [Guide](ESP32Scripts/esp32-c3-mini-temperature-monitor-maintenance-guide.md) | [Circuit SVG](ESP32Scripts/esp32-c3-mini-temperature-monitor-circuit.svg) | [Pinout PNG](ESP32Scripts/esp32-c3-mini-temperature-monitor-pinout.png) |
| **Internet Temperature & Door Monitor** (`esp32-hall-01`) | `v1.4.1` | ESP32-WROOM-32 (38-pin DevKit, dual-core) | Magnetic reed switch (`GPIO 32`), DHT22 (`GPIO 4`), BMP280 (`0x76`, I2C `GPIO 21/22`), TM1637 4-digit display (`GPIO 27/26`), 3.3 V active buzzer (`GPIO 25`), dual queues (`16`/`64`) + poison protection, OTA | [ESP32WROOMInternetTemperatureDoorMonitor.ino](ESP32Scripts/ESP32WROOMInternetTemperatureDoorMonitor.ino) | [Guide](ESP32Scripts/esp32-wroom-temperature-door-monitor-maintenance-guide.md) | [Circuit SVG](ESP32Scripts/esp32-wroom-temperature-door-monitor-circuit.svg) | [Pinout JPG](ESP32Scripts/esp32-wroom-temperature-door-monitor-pinout.jpg) |

## 3D Prints & Enclosures

STL enclosure and accessory files live under [`3dprints/`](3dprints/):

| Target | Files |
| --- | --- |
| **ESP32-C3 Super Mini** | [Base](3dprints/esp32-c3-super-mini/esp32-c3-super-mini-base.stl) · [Lid (2 holes)](3dprints/esp32-c3-super-mini/esp32-c3-super-mini-lid-2-holes.stl) |
| **ESP32-WROOM-32 (38-Pin)** | [Bottom case](3dprints/esp32-wroom-38-pin/ESP32_wroom_bottom_case.stl) · [Top case](3dprints/esp32-wroom-38-pin/ESP32_wroom_case_top.stl) |
| **Raspberry Pi 2 Model B** *(event-logger host)* | [Bottom](3dprints/RPI2ModelB/__raspi_bottom__1_05-RP3BP.STL) · [Deep top](3dprints/RPI2ModelB/__raspi_top_1_06A-3BP_DEEP.STL) · [Snap-in fan module](3dprints/RPI2ModelB/__raspi_module_1_01-SNAP-IN%20FAN.STL) |
| **Misc** | [Flat-Pocket-Whistle-5mm.stl](3dprints/misc/Flat-Pocket-Whistle-5mm.stl) · [whistle.stl](3dprints/misc/whistle.stl) |

## Reference Guides

- [ESP32 and Raspberry Pi: Home Sensors and Modules Reference Guide](ESP32%20and%20Raspberry%20Pi%20Home%20Sensors%20and%20Modules%20Reference%20Guide.md) — covers ESP32 architecture and power modes, analog/digital signals, UART/I²C/SPI/I²S/1-Wire protocols, pin tables (ESP32 DevKit & Raspberry Pi 40-pin), common sensors/modules, Wi-Fi/ESP-NOW/Bluetooth, NTP, reset/crash codes, and troubleshooting.

## Repository Structure

```text
HomeIOTScripts/
├── README.md
├── ESP32 and Raspberry Pi Home Sensors and Modules Reference Guide.md
├── 3dprints/
│   ├── RPI2ModelB/
│   │   ├── __raspi_bottom__1_05-RP3BP.STL
│   │   ├── __raspi_module_1_01-SNAP-IN FAN.STL
│   │   └── __raspi_top_1_06A-3BP_DEEP.STL
│   ├── esp32-c3-super-mini/
│   │   ├── esp32-c3-super-mini-base.stl
│   │   └── esp32-c3-super-mini-lid-2-holes.stl
│   ├── esp32-wroom-38-pin/
│   │   ├── ESP32_wroom_bottom_case.stl
│   │   └── ESP32_wroom_case_top.stl
│   └── misc/
│       ├── Flat-Pocket-Whistle-5mm.stl
│       └── whistle.stl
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
| `BMP280_REF_NAME` / `BMP280_REF_ELEVATION_M` | `"local_ref"` / `0.0f` (both sketches) |

> **Tip:** Consider moving credentials into an untracked header (such as `secrets.h`) before committing changes after configuring your devices.

### Arduino IDE & OTA Notes

- Arduino IDE expects each `.ino` sketch to live in a folder with the same name as the `.ino` file when opened directly; copy or place the sketch into a matching folder if needed.
- **Partition scheme (required for OTA):** flash both boards once over USB using **`No FS 4MB (2MB APP x2)`** (`PartitionScheme=no_fs`). Subsequent updates can be pushed over LAN via raw-binary `POST /update` (`curl --data-binary`, not `-F`).
- Bump `FW_VERSION` (ESP32-C3) or `PROGRAM_VERSION` (ESP32-WROOM) before each OTA build so you can confirm the switch via `/status`.
  - [ESP32-C3 OTA instructions](ESP32Scripts/esp32-c3-mini-temperature-monitor-maintenance-guide.md#7-ota-update-instructions)
  - [ESP32-WROOM OTA instructions](ESP32Scripts/esp32-wroom-temperature-door-monitor-maintenance-guide.md#e-ota-update-instructions-esp32-hall-01)
- Required libraries:
  - **ESP32-C3 Temperature Monitor:** `Adafruit SSD1306`, `Adafruit GFX Library`, `Adafruit BMP280 Library` (+ `Adafruit Unified Sensor`, `Adafruit BusIO`); built-in RMT RX open-drain DHT22 driver (`driver/rmt_rx.h`) included.
  - **ESP32-WROOM Temperature & Door Monitor:** `DHT sensor library` (Adafruit), `Adafruit BMP280 Library`, `Adafruit Unified Sensor`, `Adafruit BusIO`.
- See each project's maintenance guide for exact board settings, pinout tables, API endpoints, serial CLI commands, event schemas, and troubleshooting steps.
