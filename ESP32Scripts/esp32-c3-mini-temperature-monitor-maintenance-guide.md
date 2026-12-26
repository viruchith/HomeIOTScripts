# BedNetMon — Technical Architecture & Design Documentation

Technical reference for [ESP32C3MiniInternetTemperatureMonitor.ino](ESP32C3MiniInternetTemperatureMonitor.ino) (~2,486 lines), a hardened single-core FreeRTOS environment monitor targeting the **ESP32-C3 Super Mini** (RISC-V, Core 0 only) with **parallel I2C OLED (`0x3C`) + BMP280 (`0x76`)**, open-drain DHT22, and RGB status LED.

> **Security Note:** [ESP32C3MiniInternetTemperatureMonitor.ino](ESP32C3MiniInternetTemperatureMonitor.ino) defines `WIFI_SSID`, `WIFI_PASS`, and `LOGGER_TOKEN` as static string literals in Section 1. Secret values are intentionally redacted in both the source file and this document.
>
> **See also:** [ESP32 and Raspberry Pi: Home Sensors and Modules Reference Guide](../ESP32%20and%20Raspberry%20Pi%20Home%20Sensors%20and%20Modules%20Reference%20Guide.md) for general ESP32/Raspberry Pi protocols, reset codes, and sensor notes.

---

## 1. System Overview & Target Platform

| Property | Value |
| --- | --- |
| **Device ID** | `esp32-c3-bed-01` |
| **Target MCU** | ESP32-C3 Super Mini (single-core 32-bit RISC-V RV32IMC, **Core 0 only**) |
| **Framework** | Arduino-ESP32 over FreeRTOS / ESP-IDF |
| **IDE Board** | `ESP32C3 Dev Module` |
| **USB CDC On Boot** | `Enabled` (set `Disabled` once verified for headless deployment) |
| **Core Debug Level** | `None` |
| **Upload / Serial Speed** | `115200` baud |
| **External Libraries** | `Adafruit SSD1306`, `Adafruit GFX Library`, `Adafruit BMP280 Library` (+ `Adafruit Unified Sensor`, `Adafruit BusIO`) |
| **Sensor Driver** | Built-in self-contained open-drain DHT22 driver (no DHT library) + `Adafruit_BMP280` over shared mutex-guarded I2C |
| **Timezone / NTP** | `IST-5:30` (UTC+5:30, no DST) via `in.pool.ntp.org`, `pool.ntp.org` |
| **Telemetry Backend** | HTTP POST JSON (`telemetry.env` + `telemetry.bmp280` + alerts) to `http://YOUR_LOGGER_HOST:8080/events` (Rust event logger on DietPi) |

### Hardware Architecture & Pinout

| Peripheral | Interface | ESP32-C3 Pin(s) | Notes |
| --- | --- | --- | --- |
| GoldenMorning 0.96" OLED (SSD1306, 128×64, Blue) | Shared I2C (`400 kHz`, addr `0x3C`) | `SDA = GPIO 3`, `SCL = GPIO 4` | Parallel Y-splice with BMP280; reset pin unused (`-1`); `0x3D` fallback |
| BMP280 barometric sensor (6-pin, I2C mode) | Shared I2C (`400 kHz`, addr `0x76`) | `SDA = GPIO 3`, `SCL = GPIO 4`, `CSB = 3V3`, `SDO = GND` | Parallel Y-splice with OLED; `CSB → 3V3` locks I2C mode, `SDO → GND` sets `0x76` |
| DHT22 (3-pin) | Open-drain 1-wire | `DAT = GPIO 5` | `GPIO_MODE_INPUT_OUTPUT_OD` with internal pull-up; primary temp/humidity source |
| 4-pin RGB LED module | PWM (`analogWrite`) | `R = GPIO 6`, `G = GPIO 7`, `B = GPIO 10` | `COMMON_ANODE = false`, brightness `180/255` |
| Strapping pins | Unconnected | `GPIO 2`, `GPIO 8`, `GPIO 9` | Left floating/unconnected for safe boot/flash |

#### Parallel I2C Y-Splice Wiring (OLED + BMP280)

Wire the OLED and BMP280 **in parallel** onto `GPIO 3 (SDA)` and `GPIO 4 (SCL)` — solder the matching lines together into clean Y-splices (plus heat-shrink insulation):

```text
ESP32-C3 Super Mini            OLED (0x3C)         BMP280 (0x76)
───────────────────            ───────────         ─────────────
   GPIO 3 (SDA) ───────┬────────► SDA
                       └────────────────────────────► SDA

   GPIO 4 (SCL) ───────┬────────► SCL
                       └────────────────────────────► SCL

   3V3 ────────────────┼────────► VCC
                       ├────────────────────────────► VCC
                       └────────────────────────────► CSB  (locks I2C mode)

   GND ────────────────┼────────► GND
                       ├────────────────────────────► GND
                       └────────────────────────────► SDO  (sets addr 0x76)
```

> **Tip:** Both boards operate strictly on **3.3V logic**. Do **not** connect either sensor or the BMP280 `CSB` pin to `5V`.

#### Wiring / Circuit Diagram

![ESP32-C3 Super Mini Wiring Diagram](esp32-c3-mini-temperature-monitor-circuit.svg)

#### Board Pinout Reference

![ESP32-C3 Super Mini Pinout](esp32-c3-mini-temperature-monitor-pinout.png)

```mermaid
flowchart LR
    subgraph Hardware["Peripherals"]
        DHT["DHT22 Sensor\n(Open-Drain GPIO 5)"]
        OLED["SSD1306 128x64 OLED\n(I2C 0x3C, Y-splice SDA=3, SCL=4)"]
        BMP["BMP280 Barometer\n(I2C 0x76, Y-splice SDA=3, SCL=4\nCSB=3V3, SDO=GND)"]
        RGB["RGB LED Module\n(R=6, G=7, B=10)"]
        USB["USB Serial CDC\n(115200 baud CLI/Logs)"]
    end

    subgraph MCU["ESP32-C3 Super Mini (Single Core 0)"]
        FW["Firmware\n(6 FreeRTOS Tasks + Task WDT\n+ g_i2c_mux)"]
        BT["Bluetooth Radio\n(Stopped via btStop)"]
    end

    subgraph Network["Local / WAN Network"]
        AP["2.4 GHz Wi-Fi AP\n(STA Mode, No Sleep)"]
        DNS["TCP Probe Targets\n1.1.1.1 / 8.8.8.8 / 9.9.9.9:443\n+ DNS:53 Fallback"]
        LOG["Rust Event Logger\nYOUR_LOGGER_HOST:8080/events"]
        NTP["SNTP Servers\nin.pool.ntp.org | pool.ntp.org"]
        CLIENT["LAN Client\nGET /health, /status\nPOST /reboot"]
    end

    DHT <-->|"~4.5ms read"| FW
    FW -->|"400kHz I2C / 4fps (g_i2c_mux)"| OLED
    FW <-->|"400kHz I2C / 2.5s (g_i2c_mux)"| BMP
    FW -->|"analogWrite PWM"| RGB
    USB <-->|"g_log_mux"| FW
    FW <--> AP
    AP <--> DNS
    AP -->|"HTTP POST + Bearer"| LOG
    AP <--> NTP
    CLIENT <-->|"Port 80 HTTP"| AP
```

---

## 2. Measures Taken for Single-Core (ESP32-C3 Core 0) Execution

Unlike dual-core ESP32 variants where Wi-Fi/TCP/IP can run on Core 0 and application code on Core 1, the **ESP32-C3 executes everything on Core 0**: FreeRTOS kernel, Wi-Fi/lwIP tasks, USB-Serial-JTAG, timers, ISRs, and all user tasks. [ESP32C3MiniInternetTemperatureMonitor.ino](ESP32C3MiniInternetTemperatureMonitor.ino) applies the following deliberate safeguards:

### 2.1 Explicit Core-0 Pinning & Cooperative Priority Tiering
All six worker tasks are created with `xTaskCreatePinnedToCore(..., 0)` (lines 1705–1713), while Arduino's `loop()` is parked with `vTaskDelay(pdMS_TO_TICKS(1000))`. Tasks are split into two priority tiers so real-time supervision preempts bulk rendering and HTTP I/O:

| Task | Handle | Priority | Stack (Bytes) | Core | Cadence / Blocking | Responsibility |
| --- | --- | :---: | :---: | :---: | --- | --- |
| `sensor` | `g_task_sensor` | **2** | 5120 | 0 | 2500 ms (`delayWithWdt`) | DHT22 + BMP280 polling (`g_i2c_mux`), 5-sample medians, `floorf()`, fault tracking, `telemetry.env` + `telemetry.bmp280` queuing |
| `led` | `g_task_led` | **2** | 3072 | 0 | 40 ms (`vTaskDelay`) | Connectivity indicator (solid green / 400 ms blinking red) |
| `net_wdt` | `g_task_net_wdt` | **2** | 8192 | 0 | 5000 ms (500 ms offline) | Sole Wi-Fi owner, backoff reconnect, TCP:443/53 probing, SNTP sync |
| `display` | `g_task_display` | **1** | 5120 | 0 | 250 ms (95 ms anim / 500 ms retry) | SSD1306 4 fps UI (`g_i2c_mux`), anti-burn-in engine, contrast schedule, shared I2C recovery |
| `telemetry` | `g_task_telemetry` | **1** | 8192 | 0 | 100 ms peek / 300 ms offline / 1–15 s backoff | Dual-queue HTTP POST streamer (alerts before telemetry) |
| `control` | `g_task_control` | **1** | 7168 | 0 | 25 ms (`vTaskDelay`) | Optional HTTP server, Serial CLI, safe deferred reboot |
| `loop()` | Arduino default | 1 | — | 0 | 1000 ms (`vTaskDelay`) | Idle stub |

Every task yields explicitly on every loop iteration — there are **no unbounded busy-wait loops**.

### 2.2 Single-Core Task Watchdog Configuration (`idle_core_mask = 0`)
- On ESP-IDF ≥ 5.0, `initWatchdog()` (lines 381–409) calls `esp_task_wdt_reconfigure()` (falling back to `esp_task_wdt_init()`) with:
  - `timeout_ms = 30000` (30 s)
  - `trigger_panic = true`
  - **`idle_core_mask = 0`** — explicitly disables idle-task monitoring on Core 0 so transient CPU bursts (Wi-Fi management, SSD1306 frame pushes, HTTP handshakes) do not trigger false-positive idle starvation panics.
- All 6 application tasks still register directly via `esp_task_wdt_add(nullptr)` (`wdtRegisterCurrentTask()`), ensuring any hung worker forces a hardware reboot.
- Long waits use `delayWithWdt(total_ms, abort_if_offline)`, which slices sleeps into ≤ 500 ms chunks, feeds the WDT on each slice, and aborts early if Wi-Fi drops.
- Blocking socket operations (`probeInternetOnce()` per target and `http.POST()`) are bracketed with `esp_task_wdt_reset()`.

### 2.3 Short Interrupt-Masking Window in the DHT22 Driver
Standard DHT libraries often mask interrupts for 10–80 ms on reads or timeouts, which can crash or stall the Wi-Fi stack and FreeRTOS tick on a single-core ESP32-C3. `readDht22Safe()` (lines 285–347) minimizes critical-section duration:
1. **Stuck-LOW pre-check** runs *before* masking interrupts (20 polls separated by `vTaskDelay(1 ms)`).
2. **Host start pulse** (`1200 us` LOW via `delayMicroseconds(1200)`) executes with **interrupts enabled**.
3. Only the release + handshake + 40-bit timing capture enters `portENTER_CRITICAL(&g_dht_mux)`.
4. Tight microsecond timeouts (`60 us` rise, `120 us` ACK LOW/HIGH, `100 us` bit LOW, `120 us` bit HIGH) guarantee failure exits in **< 1.5 ms** and successful reads complete in **~4.5 ms**.
5. Checksum and physical range validation (`-40..80 °C`, `0..100%`) happen *after* `portEXIT_CRITICAL(&g_dht_mux)`.

### 2.4 Single-Owner Wi-Fi & Controlled Reconnect Handshake
Background auto-reconnect and multi-task `WiFi.*` calls easily cause state races on a single-core Wi-Fi stack. To prevent that:
- `WiFi.setAutoReconnect(false)`, `WiFi.persistent(false)` (avoids flash wear/stalls), `WiFi.softAPdisconnect(true)`, `WiFi.mode(WIFI_STA)`, and `WiFi.setSleep(false)` are configured once in `setup()`.
- **`netWatchdogTask` is the sole owner** of Wi-Fi reconnection and `WiFi.RSSI()` polling; other tasks read cached `g_state.wifi_up` and `g_state.wifi_rssi`.
- During manual reconnect, `netWatchdogTask` sets `g_state.net_reconfiguring = true`, waits **50 ms** so `telemetryTask` skips starting new sockets, calls `WiFi.disconnect(false, false)`, waits **150 ms**, then calls `startWifiSta()`.
- `WIFI_PROBE_SETTLE_MS = 400` and `WIFI_POST_SETTLE_MS = 1500` delay first probe and POST after reconnect so DHCP/ARP/lwIP stabilize first.
- `WiFi.setTxPower(WIFI_POWER_13dBm)` boosts link margin for weak RSSI (`< -75 dBm`); drop to 11/8.5 dBm if unstable at close range.
- Internet probing tries **TCP:443 first** (`1.1.1.1`, `8.8.8.8`, `9.9.9.9`, bypassing ISP port-53 filtering) with DNS:53 fallbacks (`1.1.1.1`, `8.8.8.8`) and `1200 ms` per-target timeout.
- HTTP uses `http.setReuse(false)` with bounded connect (`4000 ms`) and read (`6000 ms`) timeouts.

### 2.5 Bluetooth Disabled & USB CDC Boot Recovery Window
- `btStop()` is executed at boot when `CONFIG_BT_ENABLED` is enabled (lines 1719–1721), freeing RAM and eliminating BT/Wi-Fi coexistence scheduling overhead on Core 0.
- `delay(2500)` immediately after `Serial.begin(115200)` gives the USB-Serial-JTAG CDC interface a clean recovery window before Wi-Fi initializes.

### 2.6 Mutex Discipline, Lock Hierarchy & Non-Blocking Queues
- `g_i2c_mux`, `g_state_mux`, and `g_log_mux` are **FreeRTOS mutexes** (`xSemaphoreCreateMutex()`), providing priority inheritance to mitigate priority inversion between Priority-1 (`display`, `telemetry`, `control`) and Priority-2 (`sensor`, `led`, `net_wdt`) tasks.
- **Strict lock hierarchy:** `g_i2c_mux` (guards `Wire`, `g_oled`, `g_bmp`, `g_i2c_bus_ready`, `g_i2c_bus_epoch`) → `g_state_mux` (`g_state`) → `g_log_mux` (`Serial`). Never nest in reverse, and **never** call `LOG*()` or `emitEvent()` while holding `g_i2c_mux` or `g_state_mux`.
- **Copy-under-lock:** tasks take `g_state_mux` with short bounded timeouts (20–200 ms), snapshot fields into local variables, and release immediately before slow I/O (I2C rendering, `snprintf`, HTTP POST).
- **Non-blocking producers:** `xQueueSend(target, &item, 0)` never stalls `sensor`, `net_wdt`, or `control` when a queue fills.

### 2.7 Shared I2C Bus (`OLED` + `BMP280`), Recovery & Frame Rate Pacing
- Both the **SSD1306 OLED (`0x3C`)** and **BMP280 (`0x76`)** share `GPIO 3 (SDA)` / `GPIO 4 (SCL)` at `400 kHz` with `Wire.setTimeOut(50)` and `g_i2c_mux` (`I2C_MUX_DISPLAY_WAIT_MS = 150`, `I2C_MUX_SENSOR_WAIT_MS = 250`).
- `shouldRecoverSharedBusLocked()` only triggers a full 9-clock bus reset (`recoverI2CBusPins()`) when SDA is stuck LOW or the peer device also fails ACK — rate-limited by `I2C_BUS_RECOVER_MIN_MS = 5000` so a single disconnected sensor never thrashes the healthy peer.
- `g_i2c_bus_epoch` increments on every bus re-init so both `sensorTask` and `displayTask` know to re-initialize their peripheral.
- `initBmp280Locked()` verifies chip ID (`0x56`/`0x57`/`0x58`; flags `0x60` as BME280) and configures `MODE_NORMAL` (`SAMPLING_X2` temp, `SAMPLING_X16` pressure, `FILTER_X4`, `STANDBY_MS_1000`) to minimize self-heating and avoid `MODE_FORCED`'s unbounded wait loop.
- Display updates run at **4 fps** (`250 ms` frame period), keeping Priority-1 rendering overhead light relative to Wi-Fi and sensor work.

### 2.8 Fixed-Size Buffers & Stack High-Water Mark Telemetry
- Events use fixed `EventItem { char json[256]; }` queue slots (alert queue: 16 × 256 B = 4 KB; telemetry queue: 64 × 256 B = 16 KB for `telemetry.env` + `telemetry.bmp280`).
- Logging and CLI responses use fixed stack buffers (`line[256]`, `resp[1024]`, `auth_header[160]`) to limit heap fragmentation.
- `stackHwmBytes()` reports `uxTaskGetStackHighWaterMark(handle) * sizeof(StackType_t)` for all 6 tasks in `/status` and Serial `diag`.

---

## 3. Firmware Technical Flows (Mermaid)

### 3.1 Task, Synchronization & Queue Architecture

```mermaid
flowchart TD
    subgraph Prio2["Priority 2 Tasks (Core 0)"]
        S["sensorTask\n4096 B | 2.5s"]
        L["ledTask\n3072 B | 40ms"]
        N["netWatchdogTask\n8192 B | 5s / 0.5s"]
    end

    subgraph Sync["Synchronization & IPC Primitives"]
        SM["g_state_mux (Mutex)\n+ SystemState g_state"]
        AQ["g_alert_queue\n16 x 256 B (High Priority)"]
        TQ["g_telem_queue\n32 x 256 B (Low Priority)"]
        LM["g_log_mux (Mutex)\nUSB Serial"]
        DM["g_dht_mux (portMUX)\nShort IRQ Mask"]
        WDT["ESP Task WDT\n30s | idle_core_mask=0"]
    end

    subgraph Prio1["Priority 1 Tasks (Core 0)"]
        D["displayTask\n5120 B | 250ms / 95ms"]
        T["telemetryTask\n8192 B | 100ms peek"]
        C["controlTask (optional)\n6144 B | 25ms"]
    end

    S -->|"Critical read"| DM
    S -->|"Write temp/hum/fault\nRead wifi_up/rssi/epoch"| SM
    S -->|"telemetry.env"| TQ
    S -->|"sensor.fault / recovered"| AQ

    N -->|"Write wifi_up, net_reconfiguring,\nrssi, epoch, internet_up"| SM
    N -->|"wifi.connected, net.lost,\nnet.restored"| AQ

    L -->|"Read internet_up"| SM
    D -->|"Read temp/hum/fault\nWrite oled_ok"| SM

    T -->|"Read wifi readiness\nWrite sent/failed/dropped"| SM
    AQ -->|"1. Peek/Pop first"| T
    TQ -->|"2. Peek/Pop if alert Q empty"| T

    C -->|"Read snapshot"| SM
    C -->|"system.reboot"| AQ
    C -->|"CLI output"| LM

    S -.->|"LOG*"| LM
    N -.->|"LOG*"| LM
    D -.->|"LOG*"| LM
    T -.->|"LOG*"| LM

    S -.-> WDT
    L -.-> WDT
    N -.-> WDT
    D -.-> WDT
    T -.-> WDT
    C -.-> WDT
```

### 3.2 Boot & Initialization Flow (`setup()`)

```mermaid
flowchart TD
    A["Power On / Reset"] --> B["Serial.begin(115200)\ndelay(2500) USB CDC window"]
    B --> C["btStop() if CONFIG_BT_ENABLED"]
    C --> D["setenv TZ = IST-5:30\ntzset()"]
    D --> E["Create g_log_mux, g_state_mux,\ng_alert_queue(16), g_telem_queue(32)"]
    E -->|"Any null?"| R1["Serial FATAL -> ESP.restart()"]
    E -->|"OK"| F["Configure RGB pins (6, 7, 10)\nSet initial solid RED"]
    F --> G["Record esp_reset_reason()"]
    G --> H["Wi-Fi STA Manual Setup:\npersistent(false), softAPdisconnect(true),\nsetSleep(false), setAutoReconnect(false),\nstartWifiSta() (TX 8.5 dBm)"]
    H --> I{"ENABLE_HTTP_SERVER == 1?"}
    I -->|"Yes"| J["registerHttpRoutes()\n/health, /status, /reboot"]
    I -->|"No"| K["initWatchdog()\n30s, idle_core_mask=0, panic=true"]
    J --> K
    K --> L["LOGI BOOT + emitEvent('system.boot')"]
    L --> M["createTasks() pinned to Core 0"]
    M -->|"Fail"| R2["LOGE -> ESP.restart()"]
    M -->|"OK"| N["loop(): vTaskDelay(1000ms) idle"]
```

### 3.3 Safe Open-Drain DHT22 Read & Filtering Pipeline

```mermaid
sequenceDiagram
    participant S as sensorTask
    participant P as GPIO 5 (Open-Drain)
    participant CPU as Core 0 Interrupts
    participant Q as Queues / g_state

    S->>P: Poll HIGH up to 20x (vTaskDelay 1ms, IRQs ON)
    alt Never HIGH
        P-->>S: Return DHT_ERR_STUCK_LOW
    else Line idle HIGH
        S->>P: Pull LOW 1200us (IRQs ON)
        S->>CPU: portENTER_CRITICAL(&g_dht_mux)
        S->>P: Release HIGH (pull-up)
        P-->>S: Wait HIGH (<=60us) -> RISE_TO on timeout
        P-->>S: Wait ACK LOW (<=120us) -> NO_ACK_L
        P-->>S: Wait ACK HIGH (<=120us) -> ACK_L_TO
        P-->>S: Wait end ACK (<=120us) -> ACK_H_TO
        loop 40 bits (5 bytes)
            P-->>S: Wait bit HIGH (<=100us) -> BIT_L_TO
            P-->>S: Measure HIGH duration (<=120us) -> BIT_H_TO
            Note over S: > 48us = 1, else 0
        end
        S->>CPU: portEXIT_CRITICAL(&g_dht_mux)
        S->>S: Verify checksum (b0+b1+b2+b3 == b4)
        S->>S: Validate range (-40..80 C, 0..100%)
        alt Valid Reading
            S->>S: Push into 5-sample window -> median -> floorf(temp)
            S->>Q: Update g_state (sensor_fault=false)
            opt wifi_up AND (epoch changed OR >= 60s elapsed)
                S->>Q: emitEvent("telemetry.env") -> g_telem_queue
            end
        else Read Error
            S->>Q: Increment fail count & store last_dht_err
            opt consec_fails == 6
                S->>Q: sensor_fault=true, emitEvent("sensor.fault"), dhtInit()
            end
            opt consec_fails % 24 == 0
                S->>P: Periodic dhtInit() recovery
            end
        end
    end
```

### 3.4 Network & Internet Watchdog State Machine (`netWatchdogTask`)

```mermaid
stateDiagram-v2
    [*] --> BootProbing: Task Start (ever_online = false)

    BootProbing --> BootProbing: Probe fail (poll 500ms, RGB blinking RED)
    BootProbing --> Online: TCP:53 probe OK (emit net.restored if uptime >= 30s)

    Online --> Online: Probe OK (sleep 5000ms)
    Online --> ProbeFailed: Probe fail (1/3 or 2/3)
    ProbeFailed --> Online: Next probe OK (reset consec_fails)
    ProbeFailed --> ProbeFailed: Probe fail (< 3/3, sleep 5000ms)
    ProbeFailed --> GracePeriod: 3/3 consecutive fails (record first_fail_ms)

    GracePeriod --> Online: Probe OK within 5000ms (transient ignored)
    GracePeriod --> OutageConfirmed: Still failing after 5000ms (internet_up=false, emit net.lost)

    OutageConfirmed --> OutageConfirmed: Poll every 500ms (RGB blinking RED, Wi-Fi backoff)
    OutageConfirmed --> Online: Probe OK (emit net.restored + downtime_s, kick SNTP if unsynced)
```

> Every loop state calls `serviceWifiAndNtp()`, which checks `WiFi.status()`, runs exponential backoff reconnects (`15 s -> 30 s -> 60 s` max) with the `net_reconfiguring` handshake, updates `wifi_connect_epoch`, emits `wifi.connected`, and retries SNTP every `30 m` if unsynced while internet is up.

### 3.5 Dual-Queue Event Streamer (`telemetryTask`)

```mermaid
flowchart TD
    A["Loop Start\nesp_task_wdt_reset()"] --> B{"isWifiReadyForPost()?\nwifi_up && !net_reconfiguring\n&& settle >= 500ms"}
    B -->|"No"| B1["retries = 0\nvTaskDelay(300ms)"] --> A
    B -->|"Yes"| C{"xQueuePeek(g_alert_queue, 0)"}
    C -->|"Has alert"| E["active_q = g_alert_queue"]
    C -->|"Empty"| D{"xQueuePeek(g_telem_queue, 100ms)"}
    D -->|"Has telem"| F["active_q = g_telem_queue"]
    D -->|"Empty"| D1["retries = 0, last_q = null"] --> A

    E --> G["Reset retries if active_q changed"]
    F --> G
    G --> H{"Re-verify isWifiReadyForPost()"}
    H -->|"No"| A
    H -->|"Yes"| I["HTTPClient POST (setReuse=false)\nConnect 3s | Read 4s | Bearer Token"]
    I --> J{"HTTP Status Code"}
    J -->|"200..299"| K["Pop from active_q\nretries = 0\nsent_events++"] --> A
    J -->|"400..499\n(not 408, not 429)"| L["Pop (permanent drop)\nretries = 0\ndropped_events++"] --> A
    J -->|"Other / negative\n(timeout, 5xx, 408, 429)"| M["Keep at head of queue\nretries = min(retries+1, 5)\nbackoff = min(1s << (retries-1), 15s)\nfailed_posts++"]
    M --> N["delayWithWdt(backoff, abort_if_offline=true)"] --> A
```

### 3.6 OLED Display & Anti-Burn-In Engine (`displayTask`)

```mermaid
stateDiagram-v2
    [*] --> InitBus: initOledBus() (9-clk recovery + 400kHz I2C)
    InitBus --> UnavailRetry: ACK/begin failed
    InitBus --> NormalRender: Ready (oled_ok = true)

    UnavailRetry --> UnavailRetry: Wait 500ms (retry every 10s)
    UnavailRetry --> NormalRender: initOledBus() succeeds

    NormalRender --> UnavailRetry: 2 consecutive ACK fails (check every 15s)
    NormalRender --> NormalRender: 4 fps (250ms), orbit 60s, contrast 30s, ease k=0.35
    NormalRender --> BurnInAnim: Every 300s (5 min)

    state BurnInAnim {
        [*] --> WipeIn: Steps 0..10 (95ms/step) checkerboard L->R
        WipeIn --> RowSwap: Step 11 flip swap_rows + orbit++
        RowSwap --> WipeOut: Steps 12..22 clear curtain R->L
        WipeOut --> DayInvert: Steps 23..33 invert panel if daytime only
        DayInvert --> Restore: Step 34+ invertDisplay(false)
        Restore --> [*]
    }
    BurnInAnim --> NormalRender: anim_active = false
```

### 3.7 Safe Deferred Reboot Flow (`controlTask` + `telemetryTask`)

```mermaid
sequenceDiagram
    participant U as HTTP Client / Serial CLI
    participant C as controlTask
    participant AQ as g_alert_queue
    participant T as telemetryTask
    participant MCU as ESP32-C3

    U->>C: POST /reboot (Bearer Auth) OR serial "reboot"
    C->>AQ: emitEvent("system.reboot", "warn", {"reason":"manual_cmd"})
    C->>C: g_reboot_pending = true (min +500ms, max +2000ms)
    C-->>U: {"ok":true,"action":"rebooting"}
    par Flush HTTP/Serial Reply & Drain Alert Queue
        T->>AQ: Peek & POST system.reboot
        T->>AQ: Pop on 2xx
    and Check Reboot Gate every 25ms
        C->>C: Wait until (now >= max) OR (now >= min AND alert_queue empty)
    end
    C->>MCU: Serial.flush() -> ESP.restart()
```

---

## 4. Key Techniques & Algorithms

| Technique | Implementation Details |
| --- | --- |
| **Open-Drain DHT22 Driver** | `GPIO_MODE_INPUT_OUTPUT_OD` + internal pull-up; 10-state `DhtErr` enum (`OK`, `STUCK_LOW`, `RISE_TO`, `NO_ACK_L`, `ACK_L_TO`, `ACK_H_TO`, `BIT_L_TO`, `BIT_H_TO`, `CHECKSUM`, `RANGE`); `> 48 us` pulse threshold distinguishes bit `1` (~70 us) from `0` (~26–28 us). |
| **5-Sample Median Filter** | Insertion sort over circular buffer of last `MEDIAN_WINDOW = 5` samples (`calcMedian()`) rejects single-read DHT22 spikes without laggy heavy averaging. |
| **Temperature Quantization** | `floorTempC()` always applies `floorf(med_t)` to compute integer `temp_c` while keeping raw median float `temp_raw_c` in `/status`. |
| **Exponential Gauge Easing** | `eased += (target - eased) * 0.35f` smooths thermometer column, droplet liquid level, and radial gauge needles across 4 fps frames. |
| **Procedural SSD1306 UI** | Rounded bezel + corner rivets, diamond ornamental divider, thermometer with tick marks, sine-wave animated water droplet, 270° radial needle gauge, and flashing double-bordered DHT22 error screen. |
| **Multi-Layer Anti-Burn-In** | (1) 12-point pixel orbit `(dx ∈ [-2..2], dy ∈ [-1..1])` every 60 s; (2) full row swap (Temp/Humidity vertical flip) every 5 min; (3) checkerboard curtain wipe transition; (4) daytime-only full-panel inversion flash; (5) automatic IST night dimming (`0x18` from 22:00–06:30 vs `0x60` daytime). |
| **9-Clock I2C Bus Recovery** | Bit-bangs up to 9 SCL pulses while polling SDA until HIGH, issues a STOP condition, then re-initializes `Wire` at `400 kHz` with a `50 ms` timeout. Triggered on boot and after 2 failed 15 s ACK probes. |
| **Dual-Queue Alert Priority** | `g_alert_queue` (16) is always peeked before `g_telem_queue` (32). Peek-before-pop ensures transient delivery failures do not lose the event at the head of the queue. |
| **HTTP Error Classification** | `200–299` = delivered (pop); `400–499` excluding `408`/`429` = permanent (pop & increment `dropped_events`); network errors, timeouts, `408`, `429`, `5xx` = transient (retain & exponential backoff `1, 2, 4, 8, 15 s`). |
| **Wi-Fi Connect Epoch** | `g_state.wifi_connect_epoch` increments on each reconnect, forcing `sensorTask` to emit a fresh `telemetry.env` immediately instead of waiting up to 60 s. |
| **SNTP + POSIX TZ** | Uses `configTzTime("IST-5:30", "in.pool.ntp.org", "pool.ntp.org")`. Validity check `time(nullptr) >= 1700000000L` (post-Nov 2023). Re-kicks every 30 min if unsynced while online. |
| **Reset-Reason Telemetry** | Captures `esp_reset_reason()` at boot and maps to readable strings (`POWERON`, `SW`, `PANIC`, `INT_WDT`, `TASK_WDT`, `WDT`, `BROWNOUT`, etc.) in both `system.boot` and `/status`. |
| **Thread-Safe Structured Logger** | `LOGE`/`LOGW`/`LOGI`/`LOGD` macro wrappers emit `YYYY-MM-DD HH:MM:SS IST [LVL] [TAG] msg` (or `uptime+Xs` before NTP sync), serialized by `g_log_mux` with a 100 ms timeout. |

---

## 5. Configuration Reference

All user-tunable parameters are grouped at the top of [ESP32C3MiniInternetTemperatureMonitor.ino](ESP32C3MiniInternetTemperatureMonitor.ino#L48-L204).

### 5.1 User Credentials, Endpoints & Feature Toggles

| Symbol | Default / Value | Description |
| --- | --- | --- |
| `WIFI_SSID` | `<redacted>` | 2.4 GHz Wi-Fi network SSID |
| `WIFI_PASS` | `<redacted>` | Wi-Fi passphrase |
| `LOGGER_URL` | `"http://YOUR_LOGGER_HOST:8080/events"` | Target HTTP POST endpoint for events |
| `LOGGER_TOKEN` | `<redacted>` | Shared Bearer token for outbound POSTs and inbound `/reboot` auth |
| `DEVICE_ID` | `"esp32-c3-bed-01"` | Device identifier sent in events, hostname, and `/status` |
| `ENABLE_HTTP_SERVER` | `1` | Enables port-80 WebServer (`/health`, `/status`, `/reboot`) |
| `ENABLE_SERIAL_CLI` | `1` | Enables USB serial command parser (`status`, `diag`, `reboot`) |
| `LOG_LEVEL` | `3` | `0=OFF`, `1=ERR`, `2=WARN`, `3=INFO`, `4=DEBUG` |
| `REQUIRE_HTTP_AUTH` | `true` | Requires `Authorization: Bearer <LOGGER_TOKEN>` on `POST /reboot` |
| `TZ_POSIX` | `"IST-5:30"` | POSIX timezone rule (Asia/Kolkata, no DST) |
| `NTP_PRIMARY` | `"in.pool.ntp.org"` | Primary SNTP server |
| `NTP_SECONDARY` | `"pool.ntp.org"` | Secondary SNTP server |

### 5.2 Hardware Pinout Constants

| Symbol | Value | Description |
| --- | --- | --- |
| `I2C_SDA_PIN` / `I2C_SCL_PIN` | `3` / `4` | Shared I2C pins (parallel Y-splice for SSD1306 OLED + BMP280) |
| `I2C_CLOCK_HZ` / `I2C_TIMEOUT_MS` | `400000` / `50` | I2C Fast Mode clock (400 kHz) and Wire timeout (50 ms) |
| `OLED_ADDR` | `0x3C` | SSD1306 I2C address (`0x3D` fallback) |
| `OLED_WIDTH` / `OLED_HEIGHT` | `128` / `64` | Panel pixel resolution |
| `BMP280_ADDR` | `0x76` | BMP280 I2C address (6-pin module: `CSB = 3V3`, `SDO = GND`) |
| `BMP280_REF_NAME` | `"local_ref"` | Reference location label placeholder (set before flashing) |
| `BMP280_REF_ELEVATION_M` | `0.0f` | Local elevation in meters MSL for QNH sea-level pressure adjustment |
| `BMP280_REF_SEA_LEVEL_HPA` | `1013.25f` | ISA standard sea-level pressure for barometric altitude |
| `DHT22_PIN` | `5` | Open-drain DHT22 data pin |
| `RGB_R_PIN` / `RGB_G_PIN` / `RGB_B_PIN` | `6` / `7` / `10` | PWM output pins for RGB LED |
| `COMMON_ANODE` | `false` | Set `true` if common pin is VCC (`+`) |
| `LED_BRIGHTNESS` | `180` | PWM duty cycle (`0..255`) |

### 5.3 Sensor, OLED & LED Timing Constants

| Symbol | Value | Description |
| --- | --- | --- |
| `SENSOR_BOOT_DELAY_MS` | `3000` | Power-on stabilization wait before first DHT22 read |
| `SENSOR_POLL_MS` | `2500` | Delay between DHT22 reads (datasheet min: 2000 ms) |
| `SENSOR_REPORT_MS` | `60000` | Periodic `telemetry.env` emit interval (60 s) |
| `MEDIAN_WINDOW` | `5` | Circular median filter sample count |
| `DHT_FAIL_ALERT_THRESHOLD` / `BMP_FAIL_ALERT_THRESHOLD` | `6` / `6` | Consecutive failures (~15 s) before `sensor.fault` |
| `TEMP_DIFF_WARN_C` | `2.0f` | Warning log threshold for `\|BMP280 - DHT22\|` |
| `I2C_BUS_RECOVER_MIN_MS` | `5000` | Minimum interval between shared I2C bus resets |
| `I2C_MUX_DISPLAY_WAIT_MS` / `I2C_MUX_SENSOR_WAIT_MS` | `150` / `250` | `g_i2c_mux` acquire timeouts for OLED and BMP280 tasks |
| `OLED_CONTRAST_DAY` / `OLED_CONTRAST_NIGHT` | `0x60` / `0x18` | SSD1306 contrast register values (night: 22:00–06:30 IST) |
| `OLED_FRAME_MS` | `250` | Normal UI frame interval (4 fps) |
| `OLED_ORBIT_STEP_MS` | `60000` | 12-point pixel orbit advance interval (60 s) |
| `BURN_IN_ANIM_INTERVAL_MS` | `300000` | Full wipe + row-swap + invert cycle interval (5 min) |
| `BURN_IN_STEP_MS` | `95` | Frame interval during burn-in animation |
| `OLED_HEALTH_CHECK_MS` | `15000` | Periodic I2C ACK probe interval |
| `OLED_RETRY_MS` | `10000` | Re-init retry interval when OLED is unavailable |
| `TEMP_GAUGE_MIN_C` / `TEMP_GAUGE_MAX_C` | `10.0f` / `45.0f` | Full-scale range for thermometer & radial gauge |
| `LED_RED_ON_MS` / `LED_RED_OFF_MS` | `400` / `400` | Offline blink cadence |
| `LED_SLICE_MS` | `40` | `ledTask` polling slice |

### 5.4 Wi-Fi, Watchdog, Queue & HTTP Constants

| Symbol | Value | Description |
| --- | --- | --- |
| `WIFI_TX_POWER` | `WIFI_POWER_13dBm` | Radio transmit power (drop to 11/8.5 dBm if unstable at close range) |
| `WIFI_BACKOFF_INIT_MS` / `WIFI_BACKOFF_MAX_MS` | `6000` / `60000` | Manual reconnect exponential backoff bounds (`6s→12s→24s→48s→60s`) |
| `WIFI_PROBE_SETTLE_MS` / `WIFI_POST_SETTLE_MS` | `400` / `1500` | Post-connect settle delays before first probe / HTTP POST |
| `CHECK_INTERVAL_MS` | `5000` | Internet probe cadence while online |
| `PROBE_TIMEOUT_MS` | `1200` | Per-target TCP connect timeout |
| `FAIL_THRESHOLD` | `3` | Consecutive failed probes before grace period |
| `OUTAGE_CONFIRM_WAIT_MS` | `5000` | Grace window before declaring outage |
| `OUTAGE_REBOUND_POLL_MS` | `500` | Probe cadence during boot wait or confirmed outage |
| `NTP_RETRY_MS` | `1800000` | Re-kick SNTP interval if unsynced (30 min) |
| `WDT_TIMEOUT_SEC` | `30` | ESP Task Watchdog timeout |
| `ALERT_QUEUE_LEN` / `TELEM_QUEUE_LEN` | `16` / `64` | Event queue depths (`telemetry.env` + `telemetry.bmp280`) |
| `EVENT_MAX_PAYLOAD` | `256` | Max JSON bytes per queued event |
| `HTTP_CONNECT_TIMEOUT_MS` / `HTTP_READ_TIMEOUT_MS` | `4000` / `6000` | Outbound `HTTPClient` timeouts |
| `HTTP_BACKOFF_MAX_EXP` | `5` | Retry backoff steps: `1, 2, 4, 8, 15 s` (capped) |
| `FALLBACK_TARGETS[]` | `1.1.1.1:443`, `8.8.8.8:443`, `9.9.9.9:443`, `1.1.1.1:53`, `8.8.8.8:53` | TCP:443 primary probes + DNS:53 fallbacks |
| `ORBIT_TABLE[]` | 12 `(dx, dy)` entries | Perimeter loop from `(-2,-1)` to `(-2,0)` |

---

## 6. API, Serial CLI & Event Schema

### 6.1 HTTP Endpoints (Port 80, `ENABLE_HTTP_SERVER = 1`)

| Method | Path | Auth Required | Response |
| --- | --- | :---: | --- |
| `GET` | `/health` | No | `{"ok":true}` (`200`) |
| `GET` | `/status` | No | Full diagnostics JSON (1024 B buffer; see fields below) |
| `POST` | `/reboot` | Yes (when `REQUIRE_HTTP_AUTH = true`) | Schedules deferred reboot (`200`); `401` if Bearer token missing/mismatch |

### 6.2 Serial CLI (`115200` baud, CR/LF terminated, `ENABLE_SERIAL_CLI = 1`)

| Command | Action |
| --- | --- |
| `status` or `diag` | Prints the same JSON diagnostics payload as `GET /status` |
| `reboot` | Emits `system.reboot`, schedules deferred restart (500–2000 ms), replies `{"ok":true,"action":"rebooting"}` |
| *(anything else)* | Replies `{"ok":false,"error":"unknown_command"}` |

### 6.3 `/status` JSON Fields

| Group | Fields |
| --- | --- |
| **Identity** | `ok`, `device` |
| **Connectivity** | `wifi`, `internet`, `ntp_synced`, `rssi` |
| **Environment (DHT22)** | `temp_c` (floored int or `null`), `temp_raw_c` (median float or `null`), `temp_source` (`"dht22"`), `humidity_pct` (`null` on fault), `sensor_ok`, `sensor_fail_count`, `dht_err` |
| **Barometric / Compare (BMP280)** | `bmp_ok`, `bmp_chip_id` (hex string), `bmp_fail_count`, `bmp_err`, `bmp_temp_c`, `temp_delta_c`, `pressure_hpa`, `sea_level_hpa`, `altitude_m`, `baro_ref`, `baro_ref_elev_m`, `oled_ok` |
| **Health & Memory** | `reset_reason`, `reset_name`, `uptime_s`, `free_heap`, `min_free_heap` |
| **Queues & Counters** | `alert_q`, `telem_q`, `sent`, `failed_posts`, `dropped` |
| **Task Stack HWM (Bytes)** | `stack_hwm_b.{sensor, display, led, net_wdt, telemetry, control}` |

### 6.4 Outbound Event Envelope & Types

All events posted to `LOGGER_URL` use:
```json
{"device":"esp32-c3-bed-01","type":"<type>","severity":"<severity>","data":{...}}
```

| Event `type` | Severity | Queue | Trigger | `data` Payload |
| --- | --- | --- | --- | --- |
| `system.boot` | `info` | Alert | End of `setup()` | `{"reset_reason":int,"reset_name":"...","free_heap":int,"min_free_heap":int}` |
| `system.reboot` | `warn` | Alert | HTTP/Serial `reboot` | `{"reason":"manual_cmd"}` |
| `wifi.connected` | `info` | Alert | Wi-Fi link transition up | `{"tz":"IST-5:30"}` |
| `net.lost` | `warn` | Alert | Outage confirmed after grace | `{"source":"probe"}` |
| `net.restored` | `info` | Alert | Probe OK after outage (or boot wait ≥ 30 s) | `{"downtime_s":int}` or `{"downtime_s":int,"from_boot":true}` |
| `sensor.fault` | `error` | Alert | 6 consecutive DHT22 or BMP280 failures | `{"sensor":"dht22","reason":"<DhtErr>"}` or `{"sensor":"bmp280","reason":"<BmpErr>","chip_id":"0x.."}` |
| `sensor.recovered` | `info` | Alert | First valid read after fault | `{"sensor":"dht22"}` or `{"sensor":"bmp280"}` |
| `telemetry.env` | `info` | Telemetry | Every 60 s or on `wifi_connect_epoch` change | `{"temp_c":int,"humidity_pct":float,"rssi":int}` |
| `telemetry.bmp280` | `info` | Telemetry | Every 60 s or on `wifi_connect_epoch` change | `{"temp_c":float,"pressure_hpa":float,"sea_level_hpa":float,"altitude_m":float,"ref":"...","dht_temp_c":float\|null,"temp_delta_c":float\|null,"rssi":int}` |

---

## 7. Engineering Observations & Tradeoffs

- **Brief single-core IRQ masking:** `portENTER_CRITICAL(&g_dht_mux)` blocks interrupts on Core 0 for ~4.5 ms during a valid DHT22 frame (every 2.5 s). This is a deliberate hardware-timing tradeoff; tight timeouts bound failures to < 1.5 ms.
- **Plain HTTP transport:** Both outbound telemetry (`LOGGER_URL`) and inbound `POST /reboot` use unencrypted HTTP with a Bearer token — intended for a trusted home LAN. Switch to HTTPS/mTLS if exposed beyond a segmented LAN.
- **Hardcoded secrets:** Move `WIFI_SSID`, `WIFI_PASS`, and `LOGGER_TOKEN` to an untracked header (e.g., `secrets.h`) before publishing or committing source code.
- **Unauthenticated `/status`:** `GET /health` and `GET /status` intentionally omit auth for lightweight local monitoring; only `POST /reboot` enforces `REQUIRE_HTTP_AUTH`.
- **Minor `String` allocation:** `isAuthorizedHttp()` calls `g_server.header("Authorization").equals(expected)` (temporary `String` managed by `WebServer`); all core telemetry/logging paths avoid dynamic `String` objects.
- **Serial CLI mutex wait:** `writeSerialLine()` waits with `portMAX_DELAY` on `g_log_mux` (not `g_state_mux`), which is safe as long as loggers release `g_log_mux` promptly after `Serial.write()`.
