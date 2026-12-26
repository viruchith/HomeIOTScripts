# ESP32 and Raspberry Pi: Home Sensors and Modules Reference Guide

Reference guide · 23 December 2026

## 1. The boards at a glance

**ESP32** is a microcontroller system-on-chip (SoC) from Espressif Systems and the successor to the ESP8266. It runs one program directly on the hardware, usually with FreeRTOS underneath. **Raspberry Pi** (3, 4, 5, Zero) is a single-board computer running Linux. (The Raspberry Pi Pico is a microcontroller and is not covered here.)

| Feature | ESP32 (original) | Raspberry Pi (SBC) |
| --- | --- | --- |
| Processor | Dual-core Xtensa LX6, up to 240 MHz | Quad-core ARM on most models |
| Operating system | None or FreeRTOS | Linux |
| Analog input | Yes (12-bit ADC) | No, needs an external ADC |
| Wireless | Wi-Fi 2.4 GHz, Bluetooth Classic, BLE | Wi-Fi and Bluetooth on most models |
| Logic level | 3.3 V | 3.3 V |
| Power use | Low, with deep sleep | Much higher, no comparable deep sleep |
| Best for | Battery sensors, real-time control | Hub, database, dashboard, camera, AI |

A common home setup uses ESP32 boards as room sensor nodes and one Raspberry Pi as the hub (MQTT broker, Home Assistant, logging).

**Warning:** GPIO pins on both boards are not 5 V tolerant. Use a voltage divider or level shifter for any 5 V signal.

### Chip, module and board

- **ESP32** is the chip (SoC).
- **ESP32-WROOM-32** is a module: the chip plus flash, crystal and antenna. **WROVER** modules add PSRAM.
- **DevKit / NodeMCU-32S** are development boards: a module plus USB-serial, regulator, buttons and pin headers. NodeMCU began as an ESP8266 firmware and board project.
- Newer family members (S2, S3, C3, C6, H2) differ in cores, radios and pinout. This guide describes the original ESP32.

## 2. Inside the ESP32

| Block | Components |
| --- | --- |
| CPU | Dual-core LX6 plus ULP (ultra-low-power) coprocessor |
| Memory | 520 KB SRAM, 448 KB ROM, external SPI flash and PSRAM, cache |
| Wireless | Wi-Fi radio, Bluetooth radio, RF front end |
| Digital I/O | SPI, I²C, UART, I²S, PWM, RMT, PCNT, SDIO, Ethernet MAC, TWAI (CAN) |
| Analog | ADC, DAC, touch sensors |
| Security | AES, RSA, SHA, true random number generator, secure boot, flash encryption |
| Power | PMU, RTC, sleep modes |
| System | Clock generator, timers, watchdogs, interrupt matrix |

### Power modes

Currents are approximate, for the chip alone. Development boards draw more because of the regulator, USB chip and LED.

| Mode | What stays on | Typical current |
| --- | --- | --- |
| Active (Wi-Fi in use) | Everything | 95–240 mA |
| Modem sleep | CPU on, radio mostly off | 20–70 mA |
| Light sleep | CPU paused, RAM kept | about 0.8 mA |
| Deep sleep | RTC, RTC memory, optional ULP | 10–150 µA |
| Hibernation | RTC timer and a few wake pins | about 5 µA |

Deep sleep restarts the program from `setup()` on wake. Keep values you need in `RTC_DATA_ATTR` variables.

### RESET and BOOT buttons

- **RESET (EN)** restarts the chip from a clean state.
- **BOOT (GPIO0)**, held while pressing and releasing RESET, enters the ROM bootloader for flashing. Many boards do this automatically during upload.
- Together they let you recover a crashed or boot-looping program and flash new firmware.

## 3. Analog and digital signals

An **analog** signal varies continuously (for example 0 to 3.3 V from a light sensor). A **digital** signal has two levels, LOW and HIGH. Digital communication sends data as a sequence of those levels and resists noise better.

| Topic | ESP32 | Raspberry Pi |
| --- | --- | --- |
| Read analog | ADC, 12-bit (0–4095) | External ADC: MCP3008 (SPI, 10-bit) or ADS1115 (I²C, 16-bit) |
| Output analog | 8-bit DAC on GPIO25 and GPIO26 | No DAC on the header |
| PWM | LEDC on any output-capable pin | Hardware PWM on a few pins, software PWM elsewhere |

ESP32 ADC cautions:

- The ADC is noisy and non-linear near 0 V and 3.3 V. Average several readings and calibrate.
- **ADC1** (GPIO32–39) works with Wi-Fi on. **ADC2** (GPIO0, 2, 4, 12–15, 25–27) conflicts with Wi-Fi.

### PWM

PWM switches a pin on and off quickly. The **duty cycle** (fraction of time on) sets the average power, which dims LEDs or changes motor speed with little waste. Drive motors, pumps and LED strips through a MOSFET or motor driver, never directly from a pin.

## 4. Serial communication basics

**Serial** means bits travel one after another on a wire. **Parallel** sends several bits at once on several wires.

|  | Synchronous | Asynchronous |
| --- | --- | --- |
| Timing | Shared clock line | No clock; both sides agree on a speed |
| Examples | I²C, SPI, I²S | UART |
| Framing | Clock marks each bit | Start and stop bits mark each byte |
| Speed | Usually higher | Usually moderate |

### Clock pulse

A clock is a repeating LOW/HIGH signal made by the controlling device. Each pulse tells the receiver when to read a data bit. More pulses per second means faster transfer.

### Baud rate

Baud rate is the number of signal symbols per second. In UART one symbol is one bit, so 115200 baud is 115200 bits per second. Common values are 9600 and 115200. Both ends must match, or you see garbled characters.

### UART frame: start and stop bits

```
idle  START  D0 D1 D2 D3 D4 D5 D6 D7  PARITY  STOP  idle
HIGH   LOW   data, least significant first  (optional)  HIGH
```

- The **start bit** pulls the idle line LOW to announce a byte.
- **Data bits** are usually 8.
- The **parity bit** is an optional simple error check.
- The **stop bit** (1 or 2) returns the line HIGH.

The usual format, **8N1** (8 data, no parity, 1 stop), uses 10 bits per byte. So 9600 baud carries about 960 bytes per second and 115200 baud about 11,520.

## 5. The protocols

### UART

Universal Asynchronous Receiver/Transmitter. A point-to-point link between two devices using **TX** (transmit), **RX** (receive) and a shared **GND**.

```
Device A TX ──> RX Device B
Device A RX <── TX Device B
Device A GND ─── GND Device B
```

TX and RX cross over. The ESP32 has three UARTs: UART0 is used for USB programming and the serial monitor, so prefer UART2 for sensors.

### I²C (Inter-Integrated Circuit)

Two wires shared by many devices: **SDA** (serial data) and **SCL** (serial clock). The **controller (master)** starts every transfer and generates the clock. **Targets (slaves)** reply when their address is called.

- Addresses are usually 7-bit, for example BME280 at 0x76 or 0x77 and SSD1306 OLED at 0x3C.
- Both lines need pull-up resistors (about 4.7 kΩ to 3.3 V). Many breakout boards include them.
- Two devices with the same address clash. Change an address jumper, use the second I²C port, or add a TCA9548A multiplexer.
- Every byte is acknowledged (ACK/NACK).

### SPI (Serial Peripheral Interface)

A fast, full-duplex bus using four wires.

| Signal | Other labels | Purpose |
| --- | --- | --- |
| SCK | SCLK, CLK | Clock from the controller |
| MOSI | SDI, DIN, COPI | Controller to peripheral |
| MISO | SDO, DOUT, CIPO | Peripheral to controller |
| CS | SS, CE, NSS | Selects one peripheral (active LOW) |

Devices share SCK, MOSI and MISO, and each needs its own CS pin.

### I²S (Inter-IC Sound)

A digital audio protocol for stereo sound between chips. Lines are bit clock (BCLK/SCK), word select (WS/LRCLK, left or right channel), data, and sometimes a master clock (MCLK). Used by INMP441 microphones and MAX98357A amplifiers. Despite the name, it is unrelated to I²C.

### 1-Wire and single-wire sensors

**1-Wire** (DS18B20 temperature probe) puts several addressed sensors on one data line with a 4.7 kΩ pull-up. **DHT11/DHT22** also use one data line, but with their own protocol, not 1-Wire.

## 6. Speed, strength and distance

None of these ports is more “powerful” electrically; they are all 3.3 V logic. They differ in speed, wiring and device count. SPI is the fastest general-purpose option.

| Protocol | Typical speed | Upper range on ESP32 | Wires (plus GND) | Devices | Practical distance |
| --- | --- | --- | --- | --- | --- |
| SPI | 1–20 MHz | up to 80 MHz on native pins | 3 + 1 CS each | Limited by CS pins | 10–30 cm |
| I²S | 1–3 MHz bit clock for audio | several MHz and above | 3–4 | Usually a pair | Tens of cm |
| I²C | 100 or 400 kHz | about 1 MHz | 2 | Many (address and capacitance limits) | Under 1 m |
| UART | 9600–115200 baud | up to about 5 Mbps | 2 | 2 | A few metres at low baud |
| 1-Wire | about 16 kbps | Set by the protocol | 1 | Many | Tens of metres with good wiring |

Speeds are bus rates; useful data throughput is lower. Distances are rules of thumb that depend on cable, speed and noise.

### How distance affects a link

- Longer wires add **capacitance**, which rounds off signal edges. I²C suffers early (the bus limit is 400 pF).
- Long wires also pick up **noise**, cause reflections and drop voltage.
- Fixes: lower the speed, use twisted pair with ground, adjust pull-ups, or change the physical layer.
- For long runs use **RS-485** (up to about 1200 m at low speed) or **CAN** (ESP32 TWAI plus a transceiver), or place an ESP32 next to the sensor and send data by Wi-Fi or ESP-NOW.

### SPI or I²C?

- Choose **SPI** for speed, low latency or continuous streaming (displays, SD cards, radios).
- Choose **I²C** for many devices with minimal wiring (environment sensors, small OLEDs, clocks).

## 7. Pins

### Labels found on sensor boards

| Label | Meaning |
| --- | --- |
| VCC, VIN, 5V, 3V3 | Power input (check the voltage) |
| GND | Ground, shared by all boards |
| SDA, SCL | I²C data and clock |
| SCK, MOSI, MISO, CS | SPI (some I²C boards print SCL/SDA for SPI SCK/MOSI) |
| TX, RX | UART transmit and receive |
| AO, AOUT | Analog output |
| DO, DOUT, OUT | Digital output, often a threshold set by a potentiometer (on SPI parts DOUT means data out) |
| INT, IRQ, DRDY | Interrupt or data-ready signal |
| EN, RST | Enable or reset |
| ADDR, SDO | Often selects the I²C address |
| XSHUT | Shutdown pin on VL53L0X distance sensors |
| TRIG, ECHO | Ultrasonic trigger and return pulse |

### ESP32 DevKit default pins (GPIO numbers)

| Function | Pins |
| --- | --- |
| I²C | SDA 21, SCL 22 |
| SPI (VSPI) | MOSI 23, MISO 19, SCK 18, CS 5 |
| SPI (HSPI) | MOSI 13, MISO 12, SCK 14, CS 15 |
| UART0 (USB) | TX 1, RX 3 |
| UART2 | TX 17, RX 16 (not free on WROVER) |
| DAC | 25, 26 |
| Touch | 0, 2, 4, 12, 13, 14, 15, 27, 32, 33 |

Many peripheral signals can be remapped to other pins.

Pins to treat with care:

- **6–11** are wired to the flash memory. Do not use them.
- **34–39** are input only, with no internal pull-ups.
- **0, 2, 5, 12, 15** are strapping pins read at boot. A sensor pulling one the wrong way can stop the board booting.

### Raspberry Pi 40-pin header

| Function | GPIO (physical pin) |
| --- | --- |
| I²C1 | SDA 2 (3), SCL 3 (5) |
| SPI0 | MOSI 10 (19), MISO 9 (21), SCLK 11 (23), CE0 8 (24), CE1 7 (26) |
| UART | TXD 14 (8), RXD 15 (10) |
| I²S / PCM | CLK 18 (12), FS 19 (35), DIN 20 (38), DOUT 21 (40) |

Enable I²C, SPI and serial with `sudo raspi-config`. Run `i2cdetect -y 1` to find I²C addresses. In Python, use `gpiozero`, `smbus2`, `spidev` and `pyserial`; the older `RPi.GPIO` library does not work on the Pi 5.

## 8. Sensors and modules for the home

“Digital” below covers both simple on/off outputs and data buses.

### Climate and air quality

| Part | Measures | Signal | Why this interface / notes |
| --- | --- | --- | --- |
| DHT11 / DHT22 | Temperature, humidity | Digital, custom single-wire | Cheap, one pin; slow readings |
| DS18B20 | Temperature | Digital, 1-Wire | Long cables, many probes; waterproof versions |
| BME280 | Temperature, humidity, pressure | I²C or SPI | I²C saves pins, SPI for speed |
| BMP280 | Temperature, pressure | I²C or SPI | No humidity |
| AHT20, SHT31 | Temperature, humidity | I²C | Small data, shares the bus |
| SCD41 | CO₂, temperature, humidity | I²C | True CO₂ sensor |
| MH-Z19 | CO₂ | UART or PWM | Built-in processor streams readings; 5 V power |
| SGP30 | VOC, estimated CO₂ | I²C | Indoor air trend |
| PMS5003 | Dust (PM2.5) | UART | Sends continuous data frames; 5 V power, 3.3 V logic |
| MQ-2 / MQ-135 | Gas, air quality | Analog plus threshold digital | 5 V heater; divide AO; rough readings only |

### Presence, light, distance and safety

| Part | Measures | Signal | Notes |
| --- | --- | --- | --- |
| HC-SR501 PIR | Motion | Digital on/off | Good wake-up source |
| Reed switch | Door or window open | Digital on/off | Use a pull-up |
| LDR | Light level | Analog | Needs a voltage divider |
| BH1750 | Light in lux | I²C | Calibrated readings |
| HC-SR04 | Distance | Digital pulse timing | 5 V ECHO needs a divider |
| VL53L0X | Distance (laser) | I²C | Compact, short range |
| Soil moisture (capacitive) | Soil water | Analog | Lasts longer than resistive probes |
| Rain or water leak | Water | Analog and/or digital | Power only when reading to reduce corrosion |
| Sound module | Noise level | Analog and/or digital | For recording use an I²S microphone |
| ACS712 | Current | Analog | 5 V part; scale the output |
| INA219 | DC voltage and current | I²C | Good for battery monitoring |

MQ sensors are for experiments. Keep certified smoke, gas and CO alarms for safety. Mains voltage wiring should be done with certified, enclosed modules by a qualified person.

### Displays, storage, radio and actuators

| Module | Interface | Why |
| --- | --- | --- |
| SSD1306 OLED | I²C or SPI | I²C for simple text, SPI for faster refresh |
| ILI9341 colour TFT | SPI | Many pixels need bandwidth |
| microSD module | SPI | Fast block transfers, widely supported |
| MFRC522 RFID | SPI (common modules) | Quick exchange with the reader |
| nRF24L01, SX1278 LoRa | SPI | Fast register and packet access |
| DS3231 RTC | I²C | Tiny amounts of data |
| NEO-6M GPS | UART | Streams text (NMEA) continuously |
| DFPlayer Mini | UART | Simple serial commands |
| INMP441 mic, MAX98357A amp | I²S | Continuous digital audio |
| Relay module | Digital output | On/off switching; check the trigger voltage and level |
| Servo | PWM | Pulse width sets the angle |

### microSD on ESP32

Wire CS 5, SCK 18, MOSI 23, MISO 19, plus power and GND, then use the `SD` library. Format the card as FAT32.

```cpp
#include <SPI.h>
#include <SD.h>

void setup() {
  Serial.begin(115200);
  if (!SD.begin(5)) { Serial.println("SD mount failed"); return; }
  File f = SD.open("/log.txt", FILE_APPEND);
  if (f) { f.println("boot"); f.close(); }
}

void loop() {}
```

## 9. Wireless

### Wi-Fi modes

- **STA (station):** the ESP32 joins your existing router.
- **SoftAP:** the ESP32 creates its own network for phones or other boards.
- **AP+STA:** both at once, sharing one radio channel.

A web server can run in any of these modes. The original ESP32 supports 2.4 GHz only.

### ESP-NOW

Espressif’s connectionless protocol for direct ESP-to-ESP messages (ESP8266 and ESP32). No router is needed, start-up is quick (useful for battery nodes), and encryption is optional. The classic payload limit is 250 bytes. Peers are identified by MAC address and must use the same Wi-Fi channel. A Raspberry Pi does not speak it natively, so use one ESP32 as a gateway over USB serial or Wi-Fi.

### Bluetooth Classic and BLE

They are different protocols. The ESP32 can act as client or server.

|  | Classic Bluetooth | BLE |
| --- | --- | --- |
| Traffic | Continuous streaming | Short bursts |
| Power | Higher | Low |
| Uses | Audio, serial link (SPP) | Sensor tags, beacons, phone apps |
| Model | Master and slave | Central/peripheral, GATT services |

iPhones do not support the Classic serial profile, so use BLE for them. Several newer ESP32 variants (S3, C3, C6) have BLE only, and the S2 has no Bluetooth.

## 10. Real time from NTP

The ESP32 can fetch the time from an NTP server over Wi-Fi and keep it with its internal clock, including through deep sleep. The time is lost on power loss and drifts between syncs; add a DS3231 if you need time offline.

```cpp
#include <WiFi.h>
#include <time.h>

void setup() {
  Serial.begin(115200);
  WiFi.begin("SSID", "PASSWORD");
  while (WiFi.status() != WL_CONNECTED) delay(500);
  configTime(19800, 0, "pool.ntp.org");  // India, UTC+5:30
}

void loop() {
  struct tm t;
  if (getLocalTime(&t)) Serial.println(&t, "%d-%m-%Y %H:%M:%S");
  delay(1000);
}
```

## 11. Other built-in features

- **Touch pins** detect a finger through a wire or pad.
- **Hall effect sensor:** the original chip had one, but support was removed in ESP-IDF 5 and Arduino-ESP32 core 3. Use an external part such as the A3144 (on/off) or SS49E (analog).
- **Watchdogs** restart the chip if code hangs.

## 12. Reset reasons, error codes and crashes

### Reset reason in code: `esp_reset_reason()`

| Code | Name (ESP\_RST\_) | Meaning |
| --- | --- | --- |
| 0 | UNKNOWN | Could not be determined |
| 1 | POWERON | Power applied |
| 2 | EXT | External reset pin (not reported this way on the original ESP32) |
| 3 | SW | `esp_restart()` |
| 4 | PANIC | Crash or exception |
| 5 | INT\_WDT | Interrupt watchdog |
| 6 | TASK\_WDT | Task watchdog |
| 7 | WDT | Other watchdog |
| 8 | DEEPSLEEP | Woke from deep sleep |
| 9 | BROWNOUT | Supply voltage dipped |
| 10 | SDIO | Reset over SDIO |

Print it first thing in `setup()`:

```cpp
Serial.printf("Reset reason: %d\n", esp_reset_reason());
```

After deep sleep, `esp_sleep_get_wakeup_cause()` tells you whether a timer, pin, touch pad or ULP woke the chip.

### Boot log codes (`rst:0x..` at 115200 baud)

| Code | Name | Usual cause |
| --- | --- | --- |
| 0x1 | POWERON\_RESET | Power-up or EN button |
| 0x3 | SW\_RESET | Software reset |
| 0x5 | DEEPSLEEP\_RESET | Wake from deep sleep |
| 0x7, 0x8 | TG0WDT\_SYS, TG1WDT\_SYS | Timer group watchdog |
| 0x9 | RTCWDT\_SYS\_RESET | RTC watchdog |
| 0xc | SW\_CPU\_RESET | Software or crash restart |
| 0xf | RTCWDT\_BROWN\_OUT | Weak power supply |
| 0x10 | RTCWDT\_RTC\_RESET | RTC watchdog, sometimes power or strapping trouble |

In the same line, `boot:0x13` means normal boot from flash. A message saying it is waiting for download means it is in bootloader mode.

### Guru Meditation errors

| Message | Likely cause | Try |
| --- | --- | --- |
| LoadProhibited / StoreProhibited | Bad or null pointer | Check pointers and object setup |
| InstrFetchProhibited | Jump to an invalid address | Check function pointers and memory corruption |
| IllegalInstruction | Corrupt code, or a task or non-void function ran off its end | Check task loops and return values |
| IntegerDivideByZero | Division by zero | Check the divisor |
| Stack canary / stack overflow | Task stack too small | Increase stack, shrink local arrays |
| Interrupt wdt timeout | Interrupt handler too slow | Keep handlers short, mark them `IRAM_ATTR` |
| Task watchdog triggered | Loop never yields | Add `delay()` or `vTaskDelay()` |

Use the ESP Exception Decoder or `idf.py monitor` to turn the backtrace into line numbers.

### Wi-Fi codes

`WiFi.status()`: 0 idle, 1 network not found, 3 connected, 4 connect failed, 5 connection lost, 6 disconnected.

Common disconnect reasons: 2 authentication expired, 15 handshake timeout (often a wrong password), 200 beacon timeout (weak signal), 201 network not found, 202 authentication failed.

### Upload errors

| Symptom | Try |
| --- | --- |
| Failed to connect: timed out waiting for packet header | Hold BOOT while upload starts |
| Port not found or busy | Use a data USB cable, install the CP210x or CH340 driver, close other serial monitors |
| Exit status 1 or 2 | A generic failure; read the first error line above it |
| Upload fails with sensors attached | Disconnect parts on strapping pins and UART0 |

## 13. Troubleshooting checklist

1. Is the supply strong enough? Wi-Fi peaks cause brownouts on weak USB ports.
2. Do all boards and modules share GND?
3. Are signal voltages 3.3 V?
4. Are TX and RX crossed, and baud rates equal?
5. Does an I²C scan find the device, and are pull-ups present?
6. Is each SPI device on its own CS pin?
7. Are you avoiding flash pins, strapping pins and ADC2 with Wi-Fi?

## Related Project Documentation

- [HomeIOTScripts README](README.md)
- [ESP32-C3 Mini Temperature Monitor Maintenance Guide](ESP32Scripts/esp32-c3-mini-temperature-monitor-maintenance-guide.md) ([firmware](ESP32Scripts/ESP32C3MiniInternetTemperatureMonitor.ino))
- [ESP32-WROOM Temperature & Door Monitor Maintenance Guide](ESP32Scripts/esp32-wroom-temperature-door-monitor-maintenance-guide.md) ([firmware](ESP32Scripts/ESP32WROOMInternetTemperatureDoorMonitor.ino))
