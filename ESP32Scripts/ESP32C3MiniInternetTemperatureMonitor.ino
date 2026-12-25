// ============================================================================
// ESP32-C3 Super Mini Hardened Environment Monitor (Bedroom Unit)
// Hardware:
//   - GoldenMorning 0.96" I2C OLED (SSD1306, BLUE) -> SDA=3, SCL=4
//   - DHT22 (3-pin)                               -> DAT=5
//   - 4-Pin RGB LED module                        -> R=6, G=7, B=10
//   - (Strapping pins GPIO 2, GPIO 8, GPIO 9 left unconnected)
//
// Libraries required (Arduino Library Manager):
//   - Adafruit SSD1306
//   - Adafruit GFX Library
//   (Self-contained open-drain DHT22 driver built in — no DHT library needed)
//
// Arduino IDE Settings:
//   - Board: ESP32C3 Dev Module
//   - USB CDC On Boot: Enabled (set Disabled once verified if running headless)
//   - Core Debug Level: None
//   - Upload Speed: 115200
//
// Documentation & Diagrams:
//   - Guide:   esp32-c3-mini-temperature-monitor-maintenance-guide.md
//   - Circuit: esp32-c3-mini-temperature-monitor-circuit.svg
//   - Pinout:  esp32-c3-mini-temperature-monitor-pinout.png
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <time.h>
#include <stdlib.h>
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
static const char* WIFI_SSID        = "YOUR_WIFI_SSID";
static const char* WIFI_PASS        = "YOUR_WIFI_PASSWORD";

// Neutral Rust event-logger endpoint on Raspberry Pi 2B (DietPi)
static const char* LOGGER_URL       = "http://YOUR_LOGGER_HOST:8080/events";
static const char* LOGGER_TOKEN     = "REPLACE_WITH_SHARED_BEARER_TOKEN";
static const char* DEVICE_ID         = "esp32-c3-bed-01";

// Feature toggles (set to 0 to strip what you do not need)
#define ENABLE_HTTP_SERVER 1   // Exposes /health, /status, /reboot
#define ENABLE_SERIAL_CLI  1   // Accepts status / diag / reboot over USB serial
#define LOG_LEVEL          3   // 0=OFF, 1=ERR, 2=WARN, 3=INFO, 4=DEBUG

#if ENABLE_HTTP_SERVER
#include <WebServer.h>
static const bool  REQUIRE_HTTP_AUTH = true;
#endif

// IST (Asia/Kolkata): UTC+5:30, no DST
static const char* TZ_POSIX          = "IST-5:30";
static const char* NTP_PRIMARY       = "in.pool.ntp.org";
static const char* NTP_SECONDARY     = "pool.ntp.org";

// ============================================================================
// 2. PINOUT & HARDWARE CONSTANTS
// ============================================================================
static constexpr uint8_t  OLED_SDA_PIN    = 3;
static constexpr uint8_t  OLED_SCL_PIN    = 4;
static constexpr uint8_t  OLED_ADDR       = 0x3C;   // Switch to 0x3D if needed
static constexpr int      OLED_WIDTH      = 128;
static constexpr int      OLED_HEIGHT     = 64;
static constexpr uint32_t OLED_I2C_HZ     = 400000;

static constexpr uint8_t  DHT22_PIN       = 5;

static constexpr uint8_t  RGB_R_PIN       = 6;
static constexpr uint8_t  RGB_G_PIN       = 7;
static constexpr uint8_t  RGB_B_PIN       = 10;
static constexpr bool     COMMON_ANODE    = false;  // true if 4th pin is '+' / VCC
static constexpr uint8_t  LED_BRIGHTNESS  = 180;    // 0..255

// ============================================================================
// 3. TIMING, BURN-IN PROTECTION & WI-FI TUNING
// ============================================================================
static constexpr uint32_t SENSOR_BOOT_DELAY_MS      = 3000;    // DHT22 power-on settle
static constexpr uint32_t SENSOR_POLL_MS            = 2500;    // Min 2.0s for DHT22
static constexpr uint32_t SENSOR_REPORT_MS          = 60000;   // 60s telemetry.env cadence
static constexpr size_t   MEDIAN_WINDOW             = 5;
static constexpr uint8_t  DHT_FAIL_ALERT_THRESHOLD  = 6;       // ~15s consecutive fails

// OLED contrast & anti-burn-in schedule
static constexpr uint8_t  OLED_CONTRAST_DAY         = 0x60;
static constexpr uint8_t  OLED_CONTRAST_NIGHT       = 0x18;    // 22:00-06:30 IST (if NTP synced)
static constexpr uint32_t OLED_FRAME_MS             = 250;     // 4 fps micro-animation
static constexpr uint32_t OLED_ORBIT_STEP_MS        = 60000;   // Pixel-orbit shift every 60s
static constexpr uint32_t BURN_IN_ANIM_INTERVAL_MS  = 300000;  // Wipe + row swap + invert every 5m
static constexpr uint32_t BURN_IN_STEP_MS           = 95;
static constexpr uint32_t OLED_HEALTH_CHECK_MS      = 15000;
static constexpr uint32_t OLED_RETRY_MS             = 10000;

static constexpr float    TEMP_GAUGE_MIN_C          = 10.0f;
static constexpr float    TEMP_GAUGE_MAX_C          = 45.0f;

// RGB LED connectivity indicator (ms)
static constexpr uint32_t LED_RED_ON_MS             = 400;
static constexpr uint32_t LED_RED_OFF_MS            = 400;
static constexpr uint32_t LED_SLICE_MS              = 40;

// Wi-Fi tuning (netWatchdogTask is the sole owner after setup)
static constexpr wifi_power_t WIFI_TX_POWER         = WIFI_POWER_8_5dBm; // Try 11/13 if RSSI < -75
static constexpr uint32_t WIFI_BACKOFF_INIT_MS      = 15000;
static constexpr uint32_t WIFI_BACKOFF_MAX_MS       = 60000;
static constexpr uint32_t WIFI_POST_SETTLE_MS       = 500;     // Allow DHCP/ARP to settle before POST

// Internet & NTP watchdog (ms) — trimmed to 3 targets x 800ms (~2.4s max)
static constexpr uint32_t CHECK_INTERVAL_MS         = 5000;
static constexpr uint32_t PROBE_TIMEOUT_MS          = 800;
static constexpr uint8_t  FAIL_THRESHOLD            = 3;
static constexpr uint32_t OUTAGE_CONFIRM_WAIT_MS    = 5000;
static constexpr uint32_t OUTAGE_REBOUND_POLL_MS    = 500;
static constexpr uint32_t NTP_RETRY_MS              = 1800000; // Re-kick SNTP every 30m if unsynced

// Watchdog, Dual Queues & HTTP Timeouts
static constexpr uint32_t WDT_TIMEOUT_SEC           = 30;
static constexpr size_t   ALERT_QUEUE_LEN           = 16;      // system/wifi/net/sensor alerts
static constexpr size_t   TELEM_QUEUE_LEN           = 32;      // telemetry.env readings
static constexpr size_t   EVENT_MAX_PAYLOAD         = 256;
static constexpr uint32_t HTTP_CONNECT_TIMEOUT_MS   = 3000;
static constexpr uint32_t HTTP_READ_TIMEOUT_MS      = 4000;
static constexpr uint8_t  HTTP_BACKOFF_MAX_EXP      = 5;       // 1s, 2s, 4s, 8s, 15s (capped)

struct ProbeTarget {
    IPAddress ip;
    uint16_t  port;
};

static const ProbeTarget FALLBACK_TARGETS[] = {
    { IPAddress(1, 1, 1, 1), 53 }, // Cloudflare DNS
    { IPAddress(8, 8, 8, 8), 53 }, // Google DNS
    { IPAddress(9, 9, 9, 9), 53 }, // Quad9 DNS
};
static constexpr size_t NUM_TARGETS = sizeof(FALLBACK_TARGETS) / sizeof(FALLBACK_TARGETS[0]);

struct OffsetXY { int8_t dx; int8_t dy; };
static const OffsetXY ORBIT_TABLE[] = {
    { -2, -1 }, { -1, -1 }, {  0, -1 }, {  1, -1 }, {  2, -1 }, {  2,  0 },
    {  2,  1 }, {  1,  1 }, {  0,  1 }, { -1,  1 }, { -2,  1 }, { -2,  0 },
};
static constexpr size_t ORBIT_COUNT = sizeof(ORBIT_TABLE) / sizeof(ORBIT_TABLE[0]);

static TaskHandle_t g_task_sensor    = nullptr;
static TaskHandle_t g_task_display   = nullptr;
static TaskHandle_t g_task_led       = nullptr;
static TaskHandle_t g_task_net_wdt   = nullptr;
static TaskHandle_t g_task_telemetry = nullptr;
static TaskHandle_t g_task_control   = nullptr;

// Declared before the first function so Arduino's auto-prototype generator
// sees DhtErr when forward-declaring dhtErrStr / readDht22Safe / composeErrorFrame.
enum DhtErr : uint8_t {
    DHT_OK = 0,
    DHT_ERR_STUCK_LOW,
    DHT_ERR_RISE_TO,
    DHT_ERR_NO_ACK_L,
    DHT_ERR_ACK_L_TO,
    DHT_ERR_ACK_H_TO,
    DHT_ERR_BIT_L_TO,
    DHT_ERR_BIT_H_TO,
    DHT_ERR_CHECKSUM,
    DHT_ERR_RANGE,
};

// ============================================================================
// 4. TIME, RESET-REASON & THREAD-SAFE LOGGER
// ============================================================================
static SemaphoreHandle_t g_log_mux = nullptr;

static bool isTimeSynced() {
    return time(nullptr) >= 1700000000L; // Past Nov 2023
}

static bool isNightHoursIst() {
    if (!isTimeSynced()) return false;
    struct tm tm_now;
    if (!getLocalTime(&tm_now, 0)) return false;
    int mins = tm_now.tm_hour * 60 + tm_now.tm_min;
    return (mins >= 22 * 60) || (mins < 6 * 60 + 30); // 22:00 - 06:30 IST
}

static void getIstTimestamp(char* out, size_t len) {
    struct tm tm_now;
    if (isTimeSynced() && getLocalTime(&tm_now, 0)) {
        strftime(out, len, "%Y-%m-%d %H:%M:%S IST", &tm_now);
    } else {
        snprintf(out, len, "uptime+%lus", (unsigned long)(millis() / 1000UL));
    }
}

static const char* resetReasonStr(int r) {
    switch (r) {
        case ESP_RST_UNKNOWN:   return "UNKNOWN";
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT";
        case ESP_RST_SW:        return "SW";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "OTHER";
    }
}

static const char* httpErrLabel(int code) {
    switch (code) {
        case -1:  return "conn_refused";
        case -2:  return "send_hdr_failed";
        case -3:  return "send_payload_failed";
        case -4:  return "not_connected";
        case -5:  return "conn_lost";
        case -6:  return "no_stream";
        case -7:  return "no_http_server";
        case -11: return "read_timeout";
        default:  return "http_err";
    }
}

static void logMsg(uint8_t lvl, const char* tag, const char* fmt, ...) {
#if LOG_LEVEL > 0
    if (lvl > LOG_LEVEL || lvl >= 5) return;
    static const char* LVL_STR[] = { "OFF", "ERR", "WRN", "INF", "DBG" };
    char ts[32];
    char body[192];
    char line[256];
    getIstTimestamp(ts, sizeof(ts));

    va_list args;
    va_start(args, fmt);
    vsnprintf(body, sizeof(body), fmt, args);
    va_end(args);

    int n = snprintf(line, sizeof(line), "%s [%s] [%s] %s\n", ts, LVL_STR[lvl], tag, body);
    if (n <= 0) return;
    size_t len = (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1;

    if (!g_log_mux) {
        Serial.write((const uint8_t*)line, len);
    } else if (xSemaphoreTake(g_log_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        Serial.write((const uint8_t*)line, len);
        xSemaphoreGive(g_log_mux);
    }
#else
    (void)lvl; (void)tag; (void)fmt;
#endif
}

#if ENABLE_SERIAL_CLI
static void writeSerialLine(const char* line) {
    bool locked = false;
    if (g_log_mux) {
        if (xSemaphoreTake(g_log_mux, portMAX_DELAY) != pdTRUE) return;
        locked = true;
    }
    Serial.println(line);
    if (locked) xSemaphoreGive(g_log_mux);
}
#endif

#define LOGE(tag, fmt, ...) logMsg(1, tag, fmt, ##__VA_ARGS__)
#define LOGW(tag, fmt, ...) logMsg(2, tag, fmt, ##__VA_ARGS__)
#define LOGI(tag, fmt, ...) logMsg(3, tag, fmt, ##__VA_ARGS__)
#define LOGD(tag, fmt, ...) logMsg(4, tag, fmt, ##__VA_ARGS__)

// ============================================================================
// 5. OPEN-DRAIN DHT22 DRIVER (FAST FAIL <1.5ms, NO 80ms INTERRUPT LOCK)
// ============================================================================
static const char* dhtErrStr(DhtErr err) {
    switch (err) {
        case DHT_OK:            return "OK";
        case DHT_ERR_STUCK_LOW: return "STUCK_LOW";
        case DHT_ERR_RISE_TO:   return "RISE_TO";
        case DHT_ERR_NO_ACK_L:  return "NO_ACK_L";
        case DHT_ERR_ACK_L_TO:  return "ACK_L_TO";
        case DHT_ERR_ACK_H_TO:  return "ACK_H_TO";
        case DHT_ERR_BIT_L_TO:  return "BIT_L_TO";
        case DHT_ERR_BIT_H_TO:  return "BIT_H_TO";
        case DHT_ERR_CHECKSUM:  return "CHECKSUM";
        case DHT_ERR_RANGE:     return "RANGE";
        default:                return "UNKNOWN";
    }
}

static portMUX_TYPE g_dht_mux = portMUX_INITIALIZER_UNLOCKED;

static void dhtInit() {
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << DHT22_PIN);
    cfg.mode         = GPIO_MODE_INPUT_OUTPUT_OD;
    cfg.pull_up_en   = GPIO_PULLUP_ENABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&cfg);
    gpio_set_level((gpio_num_t)DHT22_PIN, 1);
}

static bool dhtWaitLevel(gpio_num_t pin, int target, int64_t timeout_us) {
    int64_t deadline = esp_timer_get_time() + timeout_us;
    while (gpio_get_level(pin) != target) {
        if (esp_timer_get_time() >= deadline) return false;
    }
    return true;
}

static DhtErr readDht22Safe(float& temp_out, float& hum_out) {
    const gpio_num_t pin = (gpio_num_t)DHT22_PIN;

    // 1. Non-blocking idle check before masking interrupts
    bool idle_high = false;
    for (int i = 0; i < 20; ++i) {
        if (gpio_get_level(pin) == 1) {
            idle_high = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    if (!idle_high) return DHT_ERR_STUCK_LOW;

    // 2. Host start pulse (~1.2 ms LOW) with interrupts still enabled
    gpio_set_level(pin, 0);
    delayMicroseconds(1200);

    // 3. Short critical section: fails in <1.5 ms, completes in ~4.5 ms
    uint8_t data[5] = { 0, 0, 0, 0, 0 };
    DhtErr  err     = DHT_OK;

    portENTER_CRITICAL(&g_dht_mux);
    gpio_set_level(pin, 1); // Release open-drain line to pull-up

    if (!dhtWaitLevel(pin, 1, 60)) {
        err = DHT_ERR_RISE_TO;
    } else if (!dhtWaitLevel(pin, 0, 120)) {
        err = DHT_ERR_NO_ACK_L;
    } else if (!dhtWaitLevel(pin, 1, 120)) {
        err = DHT_ERR_ACK_L_TO;
    } else if (!dhtWaitLevel(pin, 0, 120)) {
        err = DHT_ERR_ACK_H_TO;
    } else {
        for (uint8_t i = 0; i < 40; ++i) {
            if (!dhtWaitLevel(pin, 1, 100)) {
                err = DHT_ERR_BIT_L_TO;
                break;
            }
            int64_t t_hi = esp_timer_get_time();
            if (!dhtWaitLevel(pin, 0, 120)) {
                err = DHT_ERR_BIT_H_TO;
                break;
            }
            int64_t hi_us = esp_timer_get_time() - t_hi;
            // DHT22: ~26-28us = 0, ~70us = 1
            if (hi_us > 48) {
                data[i >> 3] |= (uint8_t)(1U << (7U - (i & 7U)));
            }
        }
    }
    portEXIT_CRITICAL(&g_dht_mux);

    if (err != DHT_OK) return err;

    uint8_t sum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (sum != data[4]) return DHT_ERR_CHECKSUM;

    uint16_t raw_h = ((uint16_t)data[0] << 8) | data[1];
    uint16_t raw_t = (((uint16_t)(data[2] & 0x7F)) << 8) | data[3];
    float h = raw_h * 0.1f;
    float t = raw_t * 0.1f;
    if (data[2] & 0x80) t = -t;

    if (t < -40.0f || t > 80.0f || h < 0.0f || h > 100.0f) return DHT_ERR_RANGE;

    temp_out = t;
    hum_out  = h;
    return DHT_OK;
}

// ============================================================================
// 6. SHARED STATE, WATCHDOG HELPERS & DUAL EVENT QUEUES
// ============================================================================
struct SystemState {
    bool     wifi_up;
    bool     net_reconfiguring;    // True during manual disconnect/begin window
    uint32_t wifi_connect_epoch;   // Increments on each Wi-Fi reconnect
    uint32_t wifi_connected_at_ms;
    int8_t   wifi_rssi;            // Cached exclusively by netWatchdogTask
    bool     internet_up;

    bool     has_reading;
    bool     sensor_fault;
    int      temp_floor_c;         // Always FLOOR of median temperature
    float    temp_raw_c;
    float    hum_pct;
    uint32_t sensor_fail_count;
    DhtErr   last_dht_err;

    bool     oled_ok;

    uint32_t dropped_events;
    uint32_t failed_posts;
    uint32_t sent_events;
    int      last_reset_reason;
};

static SystemState g_state = {
    false, false, 0, 0, 0, false,
    false, false, 0, NAN, NAN, 0, DHT_OK,
    false,
    0, 0, 0, 0
};

static SemaphoreHandle_t g_state_mux   = nullptr;
static QueueHandle_t     g_alert_queue = nullptr;
static QueueHandle_t     g_telem_queue = nullptr;

struct EventItem {
    char json[EVENT_MAX_PAYLOAD];
};

static bool initWatchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms     = WDT_TIMEOUT_SEC * 1000U,
        .idle_core_mask = 0,
        .trigger_panic  = true,
    };
    esp_err_t err = esp_task_wdt_reconfigure(&wdt_cfg);
    if (err != ESP_OK) {
        LOGW("WDT", "reconfigure returned %s; trying init.", esp_err_to_name(err));
        err = esp_task_wdt_init(&wdt_cfg);
        if (err != ESP_OK) {
            LOGE("WDT", "init FAILED: %s", esp_err_to_name(err));
            return false;
        }
    }
    LOGI("WDT", "Task watchdog configured (%lus).", (unsigned long)WDT_TIMEOUT_SEC);
    return true;
#else
    esp_err_t err = esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
    if (err != ESP_OK) {
        LOGE("WDT", "init FAILED: %s", esp_err_to_name(err));
        return false;
    }
    LOGI("WDT", "Task watchdog configured (%lus).", (unsigned long)WDT_TIMEOUT_SEC);
    return true;
#endif
}

static void wdtRegisterCurrentTask(const char* name) {
    esp_err_t err = esp_task_wdt_add(nullptr);
    if (err != ESP_OK) {
        LOGE("WDT", "add(%s) FAILED: %s", name, esp_err_to_name(err));
    }
}

static void delayWithWdt(uint32_t total_ms, bool abort_if_offline) {
    uint32_t remaining = total_ms;
    while (remaining > 0) {
        esp_task_wdt_reset();
        if (abort_if_offline) {
            bool ready = false;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(20)) == pdTRUE) {
                ready = g_state.wifi_up && !g_state.net_reconfiguring;
                xSemaphoreGive(g_state_mux);
            }
            if (!ready) return;
        }
        uint32_t slice = remaining > 500 ? 500 : remaining;
        vTaskDelay(pdMS_TO_TICKS(slice));
        remaining -= slice;
    }
    esp_task_wdt_reset();
}

static int floorTempC(float temp_c) {
    return (int)floorf(temp_c);
}

static float clamp01(float v) {
    if (v < 0.0f) return 0.0f;
    if (v > 1.0f) return 1.0f;
    return v;
}

// Safe from any task as long as g_state_mux is NOT held by the caller
static void emitEvent(const char* type, const char* severity, const char* data_json) {
    QueueHandle_t target = (strcmp(type, "telemetry.env") == 0) ? g_telem_queue : g_alert_queue;
    if (!target) return;

    EventItem item;
    int n = snprintf(
        item.json, sizeof(item.json),
        "{\"device\":\"%s\",\"type\":\"%s\",\"severity\":\"%s\",\"data\":%s}",
        DEVICE_ID, type, severity, data_json
    );
    if (n <= 0 || n >= (int)sizeof(item.json)) {
        LOGW("EVENT", "Payload truncated for type=%s", type);
        return;
    }

    if (xQueueSend(target, &item, 0) != pdTRUE) {
        if (g_state_mux && xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_state.dropped_events++;
            xSemaphoreGive(g_state_mux);
        }
        LOGW("EVENT", "Queue full; dropped newest type=%s", type);
    }
}

// ============================================================================
// 7. HARDWARE INSTANCES
// ============================================================================
static Adafruit_SSD1306 g_oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
#if ENABLE_HTTP_SERVER
static WebServer        g_server(80);
#endif

static void setRGB(uint8_t r, uint8_t g, uint8_t b) {
    if (COMMON_ANODE) {
        r = 255 - r;
        g = 255 - g;
        b = 255 - b;
    }
    analogWrite(RGB_R_PIN, r);
    analogWrite(RGB_G_PIN, g);
    analogWrite(RGB_B_PIN, b);
}

// ============================================================================
// 8. I2C BUS RECOVERY & DECORATIVE ANTI-BURN-IN OLED RENDERING
// ============================================================================
static void recoverI2CBus() {
    pinMode(OLED_SDA_PIN, INPUT_PULLUP);
    pinMode(OLED_SCL_PIN, OUTPUT);
    digitalWrite(OLED_SCL_PIN, HIGH);
    delayMicroseconds(10);

    for (int i = 0; i < 9; ++i) {
        if (digitalRead(OLED_SDA_PIN) == HIGH) break;
        digitalWrite(OLED_SCL_PIN, LOW);
        delayMicroseconds(10);
        digitalWrite(OLED_SCL_PIN, HIGH);
        delayMicroseconds(10);
    }

    pinMode(OLED_SDA_PIN, OUTPUT);
    digitalWrite(OLED_SDA_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(OLED_SCL_PIN, HIGH);
    delayMicroseconds(10);
}

static bool probeOledAck() {
    Wire.beginTransmission(OLED_ADDR);
    return Wire.endTransmission() == 0;
}

static void setOledContrast(uint8_t contrast) {
    g_oled.ssd1306_command(SSD1306_SETCONTRAST);
    g_oled.ssd1306_command(contrast);
}

static bool initOledBus(uint8_t contrast) {
    Wire.end();
    delay(15);
    recoverI2CBus();

    Wire.begin(OLED_SDA_PIN, OLED_SCL_PIN);
    Wire.setClock(OLED_I2C_HZ);
    Wire.setTimeOut(50);

    if (!probeOledAck()) return false;
    if (!g_oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR)) return false;

    g_oled.invertDisplay(false);
    setOledContrast(contrast);
    g_oled.setTextWrap(false);
    g_oled.setTextColor(SSD1306_WHITE);
    g_oled.clearDisplay();
    g_oled.display();
    return true;
}

static void drawFrameAndRivets(int fx, int fy) {
    g_oled.drawRoundRect(fx, fy, 124, 62, 5, SSD1306_WHITE);
    g_oled.drawPixel(fx + 3,   fy + 3,  SSD1306_WHITE);
    g_oled.drawPixel(fx + 120, fy + 3,  SSD1306_WHITE);
    g_oled.drawPixel(fx + 3,   fy + 58, SSD1306_WHITE);
    g_oled.drawPixel(fx + 120, fy + 58, SSD1306_WHITE);
}

static void drawOrnamentalDivider(int fx, int y) {
    for (int x = fx + 8; x <= fx + 54; x += 3) g_oled.drawPixel(x, y, SSD1306_WHITE);
    for (int x = fx + 70; x <= fx + 115; x += 3) g_oled.drawPixel(x, y, SSD1306_WHITE);

    int cx = fx + 62;
    g_oled.drawLine(cx, y - 2, cx + 2, y, SSD1306_WHITE);
    g_oled.drawLine(cx + 2, y, cx, y + 2, SSD1306_WHITE);
    g_oled.drawLine(cx, y + 2, cx - 2, y, SSD1306_WHITE);
    g_oled.drawLine(cx - 2, y, cx, y - 2, SSD1306_WHITE);
    g_oled.drawPixel(cx - 5, y, SSD1306_WHITE);
    g_oled.drawPixel(cx + 5, y, SSD1306_WHITE);
}

static void drawThermometerIcon(int cx, int top_y, float level01) {
    g_oled.drawRoundRect(cx - 3, top_y, 7, 16, 3, SSD1306_WHITE);
    g_oled.drawCircle(cx, top_y + 18, 5, SSD1306_WHITE);
    g_oled.fillRect(cx - 2, top_y + 12, 5, 5, SSD1306_BLACK);

    g_oled.fillCircle(cx, top_y + 18, 3, SSD1306_WHITE);
    g_oled.drawPixel(cx - 2, top_y + 16, SSD1306_BLACK);

    int fill_h = (int)lroundf(clamp01(level01) * 11.0f);
    if (fill_h > 0) {
        g_oled.fillRect(cx - 1, (top_y + 15) - fill_h, 3, fill_h + 1, SSD1306_WHITE);
    }
    g_oled.drawFastHLine(cx + 5, top_y + 3, 2, SSD1306_WHITE);
    g_oled.drawFastHLine(cx + 5, top_y + 7, 2, SSD1306_WHITE);
    g_oled.drawFastHLine(cx + 5, top_y + 11, 2, SSD1306_WHITE);
}

static void drawDropletIcon(int cx, int top_y, float level01, uint8_t frame) {
    const int tip_y = top_y;
    const int cy    = top_y + 13;

    g_oled.fillTriangle(cx, tip_y, cx - 5, cy - 3, cx + 5, cy - 3, SSD1306_WHITE);
    g_oled.fillCircle(cx, cy, 6, SSD1306_WHITE);

    g_oled.fillTriangle(cx, tip_y + 2, cx - 4, cy - 3, cx + 4, cy - 3, SSD1306_BLACK);
    g_oled.fillCircle(cx, cy, 4, SSD1306_BLACK);

    float lvl = clamp01(level01);
    int base_surf_y = (cy + 4) - (int)lroundf(lvl * 12.0f);
    bool show_wave = (lvl > 0.04f && lvl < 0.96f);

    for (int dx = -4; dx <= 4; ++dx) {
        int wave = show_wave ? (int)lroundf(sinf(dx * 0.9f + frame * 0.7f) * 1.0f) : 0;
        int start_y = base_surf_y + wave;
        if (start_y < tip_y + 3) start_y = tip_y + 3;

        for (int y = start_y; y <= cy + 4; ++y) {
            bool inside = false;
            if (y >= cy - 2) {
                int dy = y - cy;
                inside = (dx * dx + dy * dy) <= 16;
            } else {
                int max_hw = ((y - (tip_y + 2)) * 4) / 9;
                inside = abs(dx) <= max_hw;
            }
            if (inside) g_oled.drawPixel(cx + dx, y, SSD1306_WHITE);
        }
    }

    int glint_y = cy - 1;
    bool glint_filled = (glint_y >= base_surf_y);
    g_oled.drawPixel(cx - 2, glint_y, glint_filled ? SSD1306_BLACK : SSD1306_WHITE);
}

static void drawRadialGauge(int cx, int cy, int r, float level01) {
    float lvl = clamp01(level01);
    const float start_deg = 135.0f;
    const float sweep_deg = 270.0f;
    float target_deg = start_deg + lvl * sweep_deg;

    for (float deg = start_deg; deg <= start_deg + sweep_deg + 0.1f; deg += 15.0f) {
        float rad = deg * 0.01745329f;
        g_oled.drawPixel(cx + (int)lroundf(cosf(rad) * r),
                         cy + (int)lroundf(sinf(rad) * r), SSD1306_WHITE);
    }
    for (float deg = start_deg; deg <= target_deg; deg += 7.0f) {
        float rad = deg * 0.01745329f;
        g_oled.drawPixel(cx + (int)lroundf(cosf(rad) * r),
                         cy + (int)lroundf(sinf(rad) * r), SSD1306_WHITE);
        g_oled.drawPixel(cx + (int)lroundf(cosf(rad) * (r - 1)),
                         cy + (int)lroundf(sinf(rad) * (r - 1)), SSD1306_WHITE);
    }

    g_oled.fillCircle(cx + (int)lroundf(cosf(start_deg * 0.01745329f) * r),
                      cy + (int)lroundf(sinf(start_deg * 0.01745329f) * r), 1, SSD1306_WHITE);
    g_oled.fillCircle(cx + (int)lroundf(cosf((start_deg + sweep_deg) * 0.01745329f) * r),
                      cy + (int)lroundf(sinf((start_deg + sweep_deg) * 0.01745329f) * r), 1, SSD1306_WHITE);

    float needle_rad = target_deg * 0.01745329f;
    g_oled.drawLine(cx, cy,
                    cx + (int)lroundf(cosf(needle_rad) * (r - 3)),
                    cy + (int)lroundf(sinf(needle_rad) * (r - 3)),
                    SSD1306_WHITE);
    g_oled.fillCircle(cx, cy, 2, SSD1306_WHITE);
}

static void drawTempRow(int fx, int row_top, bool has_reading, int temp_floor_c, float eased_lvl) {
    drawThermometerIcon(fx + 13, row_top + 1, eased_lvl);

    if (!has_reading) {
        g_oled.setTextSize(3);
        g_oled.setCursor(fx + 27, row_top + 3);
        g_oled.print("--");
        g_oled.drawCircle(fx + 67, row_top + 6, 3, SSD1306_WHITE);
        g_oled.drawCircle(fx + 67, row_top + 6, 2, SSD1306_WHITE);
        g_oled.setTextSize(2);
        g_oled.setCursor(fx + 73, row_top + 9);
        g_oled.print('C');
    } else if (temp_floor_c >= 0 && temp_floor_c <= 99) {
        char buf[6];
        snprintf(buf, sizeof(buf), "%2d", temp_floor_c);
        g_oled.setTextSize(3);
        g_oled.setCursor(fx + 27, row_top + 3);
        g_oled.print(buf);
        g_oled.drawCircle(fx + 67, row_top + 6, 3, SSD1306_WHITE);
        g_oled.drawCircle(fx + 67, row_top + 6, 2, SSD1306_WHITE);
        g_oled.setTextSize(2);
        g_oled.setCursor(fx + 73, row_top + 9);
        g_oled.print('C');
    } else {
        char buf[8];
        snprintf(buf, sizeof(buf), "%d", temp_floor_c);
        g_oled.setTextSize(2);
        g_oled.setCursor(fx + 27, row_top + 6);
        g_oled.print(buf);
        int tx = fx + 27 + (int)strlen(buf) * 12;
        g_oled.drawCircle(tx + 4, row_top + 8, 2, SSD1306_WHITE);
        g_oled.setCursor(tx + 9, row_top + 6);
        g_oled.print('C');
    }

    drawRadialGauge(fx + 107, row_top + 13, 11, eased_lvl);
}

static void drawHumRow(int fx, int row_top, bool has_reading, float hum_pct,
                       float eased_lvl, uint8_t frame) {
    drawDropletIcon(fx + 13, row_top + 3, eased_lvl, frame);

    if (!has_reading) {
        g_oled.setTextSize(3);
        g_oled.setCursor(fx + 27, row_top + 3);
        g_oled.print("--");
        g_oled.setTextSize(2);
        g_oled.setCursor(fx + 68, row_top + 8);
        g_oled.print('%');
    } else {
        float h_clamped = constrain(hum_pct, 0.0f, 100.0f);
        int tenths = (int)lroundf(h_clamped * 10.0f);
        int whole  = tenths / 10;
        int frac   = tenths % 10;

        if (whole < 100) {
            char buf[6];
            snprintf(buf, sizeof(buf), "%2d", whole);
            g_oled.setTextSize(3);
            g_oled.setCursor(fx + 27, row_top + 3);
            g_oled.print(buf);
            g_oled.fillRect(fx + 62, row_top + 21, 2, 2, SSD1306_WHITE);
            g_oled.setTextSize(1);
            g_oled.setCursor(fx + 66, row_top + 16);
            g_oled.print(frac);
            g_oled.setTextSize(2);
            g_oled.setCursor(fx + 75, row_top + 8);
            g_oled.print('%');
        } else {
            g_oled.setTextSize(2);
            g_oled.setCursor(fx + 27, row_top + 6);
            g_oled.print("100%");
        }
    }

    drawRadialGauge(fx + 107, row_top + 13, 11, eased_lvl);
}

static void composeEnvFrame(bool has_reading, int temp_floor_c, float hum_pct,
                            float eased_temp_lvl, float eased_hum_lvl,
                            uint8_t frame, int8_t dx, int8_t dy, bool swap_rows) {
    int fx = 2 + dx;
    int fy = 1 + dy;

    g_oled.clearDisplay();
    drawFrameAndRivets(fx, fy);
    drawOrnamentalDivider(fx, fy + 31);

    if (!swap_rows) {
        drawTempRow(fx, fy + 3,  has_reading, temp_floor_c, eased_temp_lvl);
        drawHumRow (fx, fy + 34, has_reading, hum_pct, eased_hum_lvl, frame);
    } else {
        drawHumRow (fx, fy + 3,  has_reading, hum_pct, eased_hum_lvl, frame);
        drawTempRow(fx, fy + 34, has_reading, temp_floor_c, eased_temp_lvl);
    }
}

static void composeErrorFrame(uint32_t fail_count, DhtErr dht_err,
                              uint8_t frame, int8_t dx, int8_t dy) {
    int fx = 2 + dx;
    int fy = 1 + dy;

    g_oled.clearDisplay();
    g_oled.drawRoundRect(fx, fy, 124, 62, 5, SSD1306_WHITE);
    if ((frame / 2) % 2 == 0) {
        g_oled.drawRoundRect(fx + 2, fy + 2, 120, 58, 4, SSD1306_WHITE);
    }

    g_oled.fillTriangle(fx + 22, fy + 9, fx + 6, fy + 37, fx + 38, fy + 37, SSD1306_WHITE);
    g_oled.fillRect(fx + 21, fy + 18, 3, 10, SSD1306_BLACK);
    g_oled.fillRect(fx + 21, fy + 31, 3, 3, SSD1306_BLACK);

    g_oled.setTextSize(2);
    g_oled.setCursor(fx + 46, fy + 7);
    g_oled.print("ERROR");

    g_oled.setTextSize(1);
    g_oled.setCursor(fx + 46, fy + 24);
    g_oled.print("DHT22 FAULT");

    g_oled.setCursor(fx + 46, fy + 33);
    g_oled.print(dhtErrStr(dht_err));

    for (int x = fx + 8; x <= fx + 115; x += 3) g_oled.drawPixel(x, fy + 44, SSD1306_WHITE);
    char fbuf[24];
    snprintf(fbuf, sizeof(fbuf), "FAILS:%lu  --C --.-%%", (unsigned long)fail_count);
    g_oled.setCursor(fx + 8, fy + 49);
    g_oled.print(fbuf);
}

static void overlayCurtainMask(int x_start, int x_end, int lead_x, bool checkerboard_only) {
    if (x_start < 0) x_start = 0;
    if (x_end > OLED_WIDTH) x_end = OLED_WIDTH;

    for (int x = x_start; x < x_end; ++x) {
        for (int y = 0; y < OLED_HEIGHT; ++y) {
            if (checkerboard_only) {
                g_oled.drawPixel(x, y, ((x + y) & 1) ? SSD1306_WHITE : SSD1306_BLACK);
            } else {
                g_oled.drawPixel(x, y, SSD1306_BLACK);
            }
        }
    }
    for (int y = 0; y < OLED_HEIGHT; ++y) {
        int bx = lead_x + ((y / 8) & 1);
        for (int w = -2; w <= 2; ++w) {
            int px = bx + w;
            if (px >= 0 && px < OLED_WIDTH) g_oled.drawPixel(px, y, SSD1306_WHITE);
        }
    }
}

// ============================================================================
// 9. COMMAND HANDLERS & DIAGNOSTICS (OPTIONAL HTTP API & SERIAL CLI)
// ============================================================================
#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
static bool     g_reboot_pending = false;
static uint32_t g_reboot_min_ms  = 0;
static uint32_t g_reboot_max_ms  = 0;
#endif

static uint32_t stackHwmBytes(TaskHandle_t handle) {
    if (!handle) return 0;
    return (uint32_t)uxTaskGetStackHighWaterMark(handle) * (uint32_t)sizeof(StackType_t);
}

static void formatStatusJson(char* out, size_t len) {
    if (!out || len == 0) return;
    SystemState s;
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(200)) == pdTRUE) {
        s = g_state;
        xSemaphoreGive(g_state_mux);
    } else {
        snprintf(out, len, "{\"ok\":false,\"error\":\"state_lock_timeout\"}");
        return;
    }

    char temp_str[12], raw_str[12], hum_str[12];
    if (s.has_reading && !s.sensor_fault) {
        snprintf(temp_str, sizeof(temp_str), "%d", s.temp_floor_c);
        snprintf(raw_str, sizeof(raw_str), "%.1f", s.temp_raw_c);
        snprintf(hum_str, sizeof(hum_str), "%.1f", s.hum_pct);
    } else {
        strcpy(temp_str, "null");
        strcpy(raw_str, "null");
        strcpy(hum_str, "null");
    }

    int written = snprintf(
        out, len,
        "{\"ok\":true,\"device\":\"%s\","
        "\"wifi\":%s,\"internet\":%s,\"ntp_synced\":%s,\"rssi\":%d,"
        "\"temp_c\":%s,\"temp_raw_c\":%s,\"humidity_pct\":%s,"
        "\"sensor_ok\":%s,\"sensor_fail_count\":%lu,\"dht_err\":\"%s\",\"oled_ok\":%s,"
        "\"reset_reason\":%d,\"reset_name\":\"%s\",\"uptime_s\":%lu,"
        "\"free_heap\":%lu,\"min_free_heap\":%lu,"
        "\"alert_q\":%u,\"telem_q\":%u,"
        "\"sent\":%lu,\"failed_posts\":%lu,\"dropped\":%lu,"
        "\"stack_hwm_b\":{\"sensor\":%lu,\"display\":%lu,\"led\":%lu,"
        "\"net_wdt\":%lu,\"telemetry\":%lu,\"control\":%lu}}",
        DEVICE_ID,
        s.wifi_up ? "true" : "false",
        s.internet_up ? "true" : "false",
        isTimeSynced() ? "true" : "false",
        (int)s.wifi_rssi,
        temp_str, raw_str, hum_str,
        (!s.sensor_fault && s.has_reading) ? "true" : "false",
        (unsigned long)s.sensor_fail_count,
        dhtErrStr(s.last_dht_err),
        s.oled_ok ? "true" : "false",
        s.last_reset_reason,
        resetReasonStr(s.last_reset_reason),
        (unsigned long)(millis() / 1000UL),
        (unsigned long)ESP.getFreeHeap(),
        (unsigned long)ESP.getMinFreeHeap(),
        (unsigned)uxQueueMessagesWaiting(g_alert_queue),
        (unsigned)uxQueueMessagesWaiting(g_telem_queue),
        (unsigned long)s.sent_events,
        (unsigned long)s.failed_posts,
        (unsigned long)s.dropped_events,
        (unsigned long)stackHwmBytes(g_task_sensor),
        (unsigned long)stackHwmBytes(g_task_display),
        (unsigned long)stackHwmBytes(g_task_led),
        (unsigned long)stackHwmBytes(g_task_net_wdt),
        (unsigned long)stackHwmBytes(g_task_telemetry),
        (unsigned long)stackHwmBytes(g_task_control)
    );
    if (written < 0 || (size_t)written >= len) {
        snprintf(out, len, "{\"ok\":false,\"error\":\"status_response_too_large\"}");
    }
}

#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
static void executeCommand(const char* raw_cmd, char* resp_out, size_t resp_len) {
    if (strcasecmp(raw_cmd, "status") == 0 || strcasecmp(raw_cmd, "diag") == 0) {
        formatStatusJson(resp_out, resp_len);
    }
    else if (strcasecmp(raw_cmd, "reboot") == 0) {
        if (!g_reboot_pending) {
            uint32_t now = millis();
            g_reboot_pending = true;
            g_reboot_min_ms  = now + 500;   // Ensure HTTP/Serial reply flushes
            g_reboot_max_ms  = now + 2000;  // Best-effort window for system.reboot POST
            LOGW("CMD", "Manual reboot scheduled.");
            emitEvent("system.reboot", "warn", "{\"reason\":\"manual_cmd\"}");
            snprintf(resp_out, resp_len, "{\"ok\":true,\"action\":\"rebooting\"}");
        } else {
            snprintf(resp_out, resp_len, "{\"ok\":true,\"action\":\"reboot_already_scheduled\"}");
        }
    }
    else {
        snprintf(resp_out, resp_len, "{\"ok\":false,\"error\":\"unknown_command\"}");
    }
}
#endif

#if ENABLE_HTTP_SERVER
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

    g_server.on("/health", HTTP_GET, []() {
        g_server.send(200, "application/json", "{\"ok\":true}");
    });
    g_server.on("/status", HTTP_GET, []() {
        char buf[768];
        formatStatusJson(buf, sizeof(buf));
        g_server.send(200, "application/json", buf);
    });
    g_server.on("/reboot", HTTP_POST, []() {
        if (!isAuthorizedHttp()) {
            g_server.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
            return;
        }
        char buf[128];
        executeCommand("reboot", buf, sizeof(buf));
        g_server.send(200, "application/json", buf);
    });
    g_server.begin();
}
#endif

// ============================================================================
// 10. FREERTOS TASKS (ALL PINNED TO CORE 0 ON SINGLE-CORE ESP32-C3)
// ============================================================================

// --- TASK A: Open-Drain DHT22 Polling + Median + FLOOR + telemetry.env ---
static float calcMedian(const float* arr, size_t count) {
    float tmp[MEDIAN_WINDOW];
    for (size_t i = 0; i < count; ++i) tmp[i] = arr[i];
    for (size_t i = 1; i < count; ++i) {
        float key = tmp[i];
        int j = (int)i - 1;
        while (j >= 0 && tmp[j] > key) {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }
    return tmp[count / 2];
}

static void sensorTask(void*) {
    wdtRegisterCurrentTask("sensor");
    dhtInit();

    float    t_win[MEDIAN_WINDOW] = { 0 };
    float    h_win[MEDIAN_WINDOW] = { 0 };
    size_t   win_idx = 0, win_count = 0;
    uint32_t consec_fails = 0;
    bool     fault_reported = false;
    uint32_t last_sent_epoch = 0;
    uint32_t last_report_ms  = 0;

    delayWithWdt(SENSOR_BOOT_DELAY_MS, false);

    for (;;) {
        esp_task_wdt_reset();
        float  raw_t = NAN, raw_h = NAN;
        DhtErr err   = readDht22Safe(raw_t, raw_h);

        if (err == DHT_OK) {
            consec_fails = 0;
            if (fault_reported) {
                fault_reported = false;
                LOGI("DHT22", "Sensor recovered.");
                emitEvent("sensor.recovered", "info", "{\"sensor\":\"dht22\"}");
            }

            t_win[win_idx] = raw_t;
            h_win[win_idx] = raw_h;
            win_idx = (win_idx + 1) % MEDIAN_WINDOW;
            if (win_count < MEDIAN_WINDOW) win_count++;

            float med_t   = calcMedian(t_win, win_count);
            float med_h   = calcMedian(h_win, win_count);
            int   t_floor = floorTempC(med_t);

            bool     wifi_up    = false;
            int8_t   rssi_cache = 0;
            uint32_t wifi_epoch = 0;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.has_reading       = true;
                g_state.sensor_fault      = false;
                g_state.temp_raw_c        = med_t;
                g_state.temp_floor_c      = t_floor;
                g_state.hum_pct           = med_h;
                g_state.sensor_fail_count = 0;
                g_state.last_dht_err      = DHT_OK;
                wifi_up    = g_state.wifi_up;
                rssi_cache = g_state.wifi_rssi;
                wifi_epoch = g_state.wifi_connect_epoch;
                xSemaphoreGive(g_state_mux);
            }

            bool due = (wifi_epoch != last_sent_epoch) ||
                       (millis() - last_report_ms >= SENSOR_REPORT_MS);
            if (wifi_up && due) {
                last_sent_epoch = wifi_epoch;
                last_report_ms  = millis();
                char data[96];
                snprintf(data, sizeof(data),
                         "{\"temp_c\":%d,\"humidity_pct\":%.1f,\"rssi\":%d}",
                         t_floor, med_h, (int)rssi_cache);
                emitEvent("telemetry.env", "info", data);
                LOGD("DHT22", "Queued telemetry.env temp_c=%d (raw=%.1f) hum=%.1f%% rssi=%d",
                     t_floor, med_t, med_h, (int)rssi_cache);
            }
        } else {
            consec_fails++;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sensor_fail_count = consec_fails;
                g_state.last_dht_err      = err;
                if (consec_fails >= DHT_FAIL_ALERT_THRESHOLD) {
                    g_state.sensor_fault = true;
                }
                xSemaphoreGive(g_state_mux);
            }

            LOGD("DHT22", "Read failed (%s) count=%lu",
                 dhtErrStr(err), (unsigned long)consec_fails);

            if (consec_fails == DHT_FAIL_ALERT_THRESHOLD && !fault_reported) {
                fault_reported = true;
                LOGE("DHT22", "Fault (%s) after %lu consecutive fails. Re-initializing pin.",
                     dhtErrStr(err), (unsigned long)consec_fails);
                char fdata[64];
                snprintf(fdata, sizeof(fdata),
                         "{\"sensor\":\"dht22\",\"reason\":\"%s\"}", dhtErrStr(err));
                emitEvent("sensor.fault", "error", fdata);
                dhtInit();
            } else if (consec_fails > 0 && (consec_fails % 24 == 0)) {
                dhtInit();
            }
        }

        delayWithWdt(SENSOR_POLL_MS, false);
    }
}

// --- TASK B: Decorative SSD1306 Display + Anti-Burn-In Engine ---
static void displayTask(void*) {
    wdtRegisterCurrentTask("display");

    uint8_t active_contrast = isNightHoursIst() ? OLED_CONTRAST_NIGHT : OLED_CONTRAST_DAY;
    bool    oled_ready = initOledBus(active_contrast);
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.oled_ok = oled_ready;
        xSemaphoreGive(g_state_mux);
    }
    if (!oled_ready) {
        LOGE("OLED", "SSD1306 init failed at 0x%02X (SDA=%u SCL=%u). Will retry.",
             OLED_ADDR, OLED_SDA_PIN, OLED_SCL_PIN);
    }

    uint32_t last_retry_ms    = millis();
    uint32_t last_health_ms   = millis();
    uint32_t last_contrast_ms = millis();
    uint32_t last_orbit_ms    = millis();
    uint32_t last_anim_ms     = millis();

    uint8_t  ack_fails        = 0;
    uint8_t  frame            = 0;
    size_t   orbit_idx        = 0;
    bool     swap_rows        = false;
    bool     anim_active      = false;
    int      anim_step        = 0;
    float    eased_temp_lvl   = 0.0f;
    float    eased_hum_lvl    = 0.0f;

    for (;;) {
        esp_task_wdt_reset();
        uint32_t now = millis();

        if (!oled_ready) {
            if (now - last_retry_ms >= OLED_RETRY_MS) {
                last_retry_ms = now;
                active_contrast = isNightHoursIst() ? OLED_CONTRAST_NIGHT : OLED_CONTRAST_DAY;
                oled_ready = initOledBus(active_contrast);
                if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                    g_state.oled_ok = oled_ready;
                    xSemaphoreGive(g_state_mux);
                }
                if (oled_ready) {
                    ack_fails = 0;
                    LOGI("OLED", "SSD1306 recovered.");
                }
            }
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }

        if (now - last_health_ms >= OLED_HEALTH_CHECK_MS) {
            last_health_ms = now;
            if (!probeOledAck()) {
                ack_fails++;
                if (ack_fails >= 2) {
                    LOGW("OLED", "I2C ACK lost; scheduling re-init.");
                    oled_ready = false;
                    anim_active = false;
                    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
                        g_state.oled_ok = false;
                        xSemaphoreGive(g_state_mux);
                    }
                    continue;
                }
            } else {
                ack_fails = 0;
            }
        }

        if (now - last_contrast_ms >= 30000) {
            last_contrast_ms = now;
            uint8_t target = isNightHoursIst() ? OLED_CONTRAST_NIGHT : OLED_CONTRAST_DAY;
            if (target != active_contrast) {
                active_contrast = target;
                setOledContrast(active_contrast);
            }
        }

        if (!anim_active && (now - last_orbit_ms >= OLED_ORBIT_STEP_MS)) {
            last_orbit_ms = now;
            orbit_idx = (orbit_idx + 1) % ORBIT_COUNT;
        }

        if (!anim_active && (now - last_anim_ms >= BURN_IN_ANIM_INTERVAL_MS)) {
            last_anim_ms = now;
            anim_active  = true;
            anim_step    = 0;
        }

        bool     has_reading = false, sensor_fault = false;
        int      temp_floor_c = 0;
        float    hum_pct = 0.0f;
        uint32_t fail_count = 0;
        DhtErr   dht_err = DHT_OK;

        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            has_reading  = g_state.has_reading;
            sensor_fault = g_state.sensor_fault;
            temp_floor_c = g_state.temp_floor_c;
            hum_pct      = g_state.hum_pct;
            fail_count   = g_state.sensor_fail_count;
            dht_err      = g_state.last_dht_err;
            xSemaphoreGive(g_state_mux);
        }

        float target_t = has_reading
            ? clamp01(((float)temp_floor_c - TEMP_GAUGE_MIN_C) /
                      (TEMP_GAUGE_MAX_C - TEMP_GAUGE_MIN_C))
            : 0.0f;
        float target_h = has_reading ? clamp01(hum_pct / 100.0f) : 0.0f;

        eased_temp_lvl += (target_t - eased_temp_lvl) * 0.35f;
        eased_hum_lvl  += (target_h - eased_hum_lvl) * 0.35f;

        int8_t dx = ORBIT_TABLE[orbit_idx].dx;
        int8_t dy = ORBIT_TABLE[orbit_idx].dy;

        if (anim_active) {
            bool night = isNightHoursIst();

            if (sensor_fault) composeErrorFrame(fail_count, dht_err, frame, dx, dy);
            else composeEnvFrame(has_reading, temp_floor_c, hum_pct,
                                 eased_temp_lvl, eased_hum_lvl, frame, dx, dy, swap_rows);

            if (anim_step <= 10) {
                int cx = (anim_step * OLED_WIDTH) / 10;
                overlayCurtainMask(0, cx, cx, true);
                g_oled.display();
            } else if (anim_step == 11) {
                swap_rows = !swap_rows;
                orbit_idx = (orbit_idx + 1) % ORBIT_COUNT;
                overlayCurtainMask(0, OLED_WIDTH, OLED_WIDTH - 1, true);
                g_oled.display();
            } else if (anim_step <= 22) {
                int cx = OLED_WIDTH - (((anim_step - 12) * OLED_WIDTH) / 10);
                overlayCurtainMask(0, cx, cx, false);
                g_oled.display();
            } else if (anim_step <= 33) {
                if (!night && anim_step == 23) g_oled.invertDisplay(true);
                g_oled.display();
            } else {
                g_oled.invertDisplay(false);
                g_oled.display();
                anim_active = false;
            }

            anim_step++;
            frame++;
            vTaskDelay(pdMS_TO_TICKS(BURN_IN_STEP_MS));
            continue;
        }

        if (sensor_fault) {
            composeErrorFrame(fail_count, dht_err, frame, dx, dy);
        } else {
            composeEnvFrame(has_reading, temp_floor_c, hum_pct,
                            eased_temp_lvl, eased_hum_lvl, frame, dx, dy, swap_rows);
        }
        g_oled.display();

        frame++;
        vTaskDelay(pdMS_TO_TICKS(OLED_FRAME_MS));
    }
}

// --- TASK C: RGB LED Connectivity Indicator ---
static void ledTask(void*) {
    wdtRegisterCurrentTask("led");
    bool     red_on = true;
    uint32_t phase_start_ms = millis();
    int8_t   last_mode = -1;

    for (;;) {
        esp_task_wdt_reset();

        bool net_up = false;
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
            net_up = g_state.internet_up;
            xSemaphoreGive(g_state_mux);
        }

        if (net_up) {
            if (last_mode != 2) {
                setRGB(0, LED_BRIGHTNESS, 0); // Solid GREEN when internet is up
                last_mode = 2;
            }
            vTaskDelay(pdMS_TO_TICKS(LED_SLICE_MS));
            continue;
        }

        uint32_t now = millis();
        uint32_t dur = red_on ? LED_RED_ON_MS : LED_RED_OFF_MS;
        if (last_mode == 2 || last_mode == -1) {
            red_on = true;
            phase_start_ms = now;
        } else if (now - phase_start_ms >= dur) {
            red_on = !red_on;
            phase_start_ms = now;
        }

        int8_t target_mode = red_on ? 1 : 0;
        if (last_mode != target_mode) {
            if (red_on) setRGB(LED_BRIGHTNESS, 0, 0);
            else        setRGB(0, 0, 0);
            last_mode = target_mode;
        }

        vTaskDelay(pdMS_TO_TICKS(LED_SLICE_MS));
    }
}

// --- TASK D: Sole Wi-Fi Owner + Internet Watchdog + Offline/NTP Rebound ---
static bool probeInternetOnce() {
    if (WiFi.status() != WL_CONNECTED) return false;
    for (size_t i = 0; i < NUM_TARGETS; ++i) {
        esp_task_wdt_reset();
        WiFiClient client;
        if (client.connect(FALLBACK_TARGETS[i].ip, FALLBACK_TARGETS[i].port, PROBE_TIMEOUT_MS)) {
            client.stop();
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return false;
}

static void startWifiSta() {
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    WiFi.setTxPower(WIFI_TX_POWER);
}

static void serviceWifiAndNtp(bool& was_wifi_up, bool& ntp_was_synced,
                              uint32_t& wifi_backoff_ms, uint32_t& last_wifi_try_ms,
                              uint32_t& last_ntp_kick_ms, bool internet_now) {
    bool   wifi_ok = (WiFi.status() == WL_CONNECTED);
    int8_t rssi    = wifi_ok ? (int8_t)WiFi.RSSI() : 0;

    if (wifi_ok) {
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.wifi_up           = true;
            g_state.net_reconfiguring = false;
            g_state.wifi_rssi         = rssi;
            if (!was_wifi_up) {
                g_state.wifi_connect_epoch++;
                g_state.wifi_connected_at_ms = millis();
            }
            xSemaphoreGive(g_state_mux);
        }

        if (!was_wifi_up) {
            wifi_backoff_ms = WIFI_BACKOFF_INIT_MS;
            if (!isTimeSynced()) {
                configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
                last_ntp_kick_ms = millis();
            }
            IPAddress ip = WiFi.localIP();
            char ip_text[16];
            snprintf(ip_text, sizeof(ip_text), "%u.%u.%u.%u",
                     (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3]);
            LOGI("NET", "Wi-Fi connected IP=%s RSSI=%d (NTP %s).",
                 ip_text, (int)rssi, isTimeSynced() ? "synced" : "pending");
            emitEvent("wifi.connected", "info", "{\"tz\":\"IST-5:30\"}");
        }
    } else {
        if (was_wifi_up) {
            LOGW("WIFI", "Link lost (status=%d).", (int)WiFi.status());
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.wifi_up   = false;
                g_state.wifi_rssi = 0;
                xSemaphoreGive(g_state_mux);
            }
            // Retry shortly after an unexpected drop rather than waiting full backoff
            last_wifi_try_ms = millis() - (wifi_backoff_ms > 2000 ? wifi_backoff_ms - 2000 : 0);
        } else if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_state.wifi_up   = false;
            g_state.wifi_rssi = 0;
            xSemaphoreGive(g_state_mux);
        }

        // Manual reconnect only (WiFi.setAutoReconnect(false) prevents state races)
        if (millis() - last_wifi_try_ms >= wifi_backoff_ms) {
            last_wifi_try_ms = millis();
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.net_reconfiguring = true;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(50)); // Let telemetryTask skip launching new POSTs

            LOGW("WIFI", "Manual reconnect (status=%d, backoff=%lums)...",
                 (int)WiFi.status(), (unsigned long)wifi_backoff_ms);
            WiFi.disconnect(false, false);
            vTaskDelay(pdMS_TO_TICKS(150));
            startWifiSta();
            wifi_backoff_ms = min<uint32_t>(wifi_backoff_ms * 2, WIFI_BACKOFF_MAX_MS);

            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.net_reconfiguring = false;
                xSemaphoreGive(g_state_mux);
            }
        }
    }
    was_wifi_up = wifi_ok;

    bool synced_now = isTimeSynced();
    if (synced_now && !ntp_was_synced) {
        LOGI("NTP", "Time synchronized to IST.");
    } else if (!synced_now && internet_now && (millis() - last_ntp_kick_ms >= NTP_RETRY_MS)) {
        LOGW("NTP", "Still unsynced with internet up; retrying SNTP.");
        configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
        last_ntp_kick_ms = millis();
    }
    ntp_was_synced = synced_now;
}

static void netWatchdogTask(void*) {
    wdtRegisterCurrentTask("net_wdt");

    bool     was_wifi_up      = false;
    bool     ntp_was_synced   = isTimeSynced();
    bool     ever_online      = false;
    uint8_t  consec_fails     = 0;
    uint32_t first_fail_ms    = 0;
    uint32_t wifi_backoff_ms  = WIFI_BACKOFF_INIT_MS;
    uint32_t last_wifi_try_ms = millis();
    uint32_t last_ntp_kick_ms = millis();

    for (;;) {
        esp_task_wdt_reset();
        serviceWifiAndNtp(was_wifi_up, ntp_was_synced, wifi_backoff_ms,
                          last_wifi_try_ms, last_ntp_kick_ms, ever_online);

        if (probeInternetOnce()) {
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.internet_up = true;
                xSemaphoreGive(g_state_mux);
            }

            if (!ever_online) {
                ever_online = true;
                uint32_t boot_wait_s = millis() / 1000UL;
                if (!isTimeSynced()) {
                    configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
                    last_ntp_kick_ms = millis();
                }
                LOGI("NET", "Internet verified online (uptime=%lus) -> RGB solid GREEN.",
                     (unsigned long)boot_wait_s);
                if (boot_wait_s >= 30) {
                    char data[64];
                    snprintf(data, sizeof(data), "{\"downtime_s\":%lu,\"from_boot\":true}",
                             (unsigned long)boot_wait_s);
                    emitEvent("net.restored", "info", data);
                }
            } else if (consec_fails > 0) {
                LOGI("NET", "Transient recovered after %u failed probe(s).", consec_fails);
            }

            consec_fails = 0;
            delayWithWdt(CHECK_INTERVAL_MS, false);
            continue;
        }

        if (!ever_online) {
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.internet_up = false;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_REBOUND_POLL_MS));
            continue;
        }

        if (consec_fails == 0) first_fail_ms = millis();
        consec_fails++;
        LOGW("NET", "PROBE FAILED: Attempt %u/%u", consec_fails, FAIL_THRESHOLD);

        if (consec_fails < FAIL_THRESHOLD) {
            delayWithWdt(CHECK_INTERVAL_MS, false);
            continue;
        }

        LOGI("NET", "GRACE PERIOD: Waiting %lums before confirming outage.",
             (unsigned long)OUTAGE_CONFIRM_WAIT_MS);
        uint32_t grace_end = millis() + OUTAGE_CONFIRM_WAIT_MS;
        bool recovered = false;
        while ((int32_t)(millis() - grace_end) < 0) {
            esp_task_wdt_reset();
            serviceWifiAndNtp(was_wifi_up, ntp_was_synced, wifi_backoff_ms,
                              last_wifi_try_ms, last_ntp_kick_ms, false);
            if (probeInternetOnce()) {
                recovered = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        if (recovered) {
            LOGI("NET", "Transient recovered during grace period.");
            consec_fails = 0;
            continue;
        }

        LOGW("NET", "OUTAGE CONFIRMED -> RGB blinking RED until restored.");
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.internet_up = false;
            xSemaphoreGive(g_state_mux);
        }
        emitEvent("net.lost", "warn", "{\"source\":\"probe\"}");

        while (!probeInternetOnce()) {
            esp_task_wdt_reset();
            serviceWifiAndNtp(was_wifi_up, ntp_was_synced, wifi_backoff_ms,
                              last_wifi_try_ms, last_ntp_kick_ms, false);
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_REBOUND_POLL_MS));
        }

        uint32_t downtime_s = (millis() - first_fail_ms) / 1000UL;
        consec_fails = 0;
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.internet_up = true;
            xSemaphoreGive(g_state_mux);
        }
        if (!isTimeSynced()) {
            configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
            last_ntp_kick_ms = millis();
        }
        LOGI("NET", "INTERNET RESTORED after %lus -> RGB solid GREEN.",
             (unsigned long)downtime_s);
        char data[64];
        snprintf(data, sizeof(data), "{\"downtime_s\":%lu}", (unsigned long)downtime_s);
        emitEvent("net.restored", "info", data);
    }
}

// --- TASK E: Dual-Queue EveLog Streamer (Alerts First, Retry Transients) ---
static bool isWifiReadyForPost() {
    bool ready = false;
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
        ready = g_state.wifi_up &&
                !g_state.net_reconfiguring &&
                (millis() - g_state.wifi_connected_at_ms >= WIFI_POST_SETTLE_MS);
        xSemaphoreGive(g_state_mux);
    }
    return ready;
}

static void telemetryTask(void*) {
    wdtRegisterCurrentTask("telemetry");
    char auth_header[160];
    snprintf(auth_header, sizeof(auth_header), "Bearer %s", LOGGER_TOKEN);

    EventItem     item;
    QueueHandle_t last_q  = nullptr;
    uint8_t       retries = 0;

    for (;;) {
        esp_task_wdt_reset();

        if (!isWifiReadyForPost()) {
            retries = 0;
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }

        // Alerts take strict priority; short 100ms idle poll wakes immediately on push
        QueueHandle_t active_q = nullptr;
        if (xQueuePeek(g_alert_queue, &item, 0) == pdTRUE) {
            active_q = g_alert_queue;
        } else if (xQueuePeek(g_telem_queue, &item, pdMS_TO_TICKS(100)) == pdTRUE) {
            active_q = g_telem_queue;
        } else {
            retries = 0;
            last_q  = nullptr;
            continue;
        }

        if (active_q != last_q) {
            retries = 0;
            last_q  = active_q;
        }

        // Re-verify Wi-Fi right before opening HTTP socket
        if (!isWifiReadyForPost()) {
            retries = 0;
            continue;
        }

        int        code = -1;
        HTTPClient http;
        http.setReuse(false);
        http.setConnectTimeout(HTTP_CONNECT_TIMEOUT_MS);
        http.setTimeout(HTTP_READ_TIMEOUT_MS);

        esp_task_wdt_reset();
        if (http.begin(LOGGER_URL)) {
            http.addHeader("Content-Type", "application/json");
            http.addHeader("Authorization", auth_header);
            if (isWifiReadyForPost()) {
                code = http.POST((uint8_t*)item.json, strlen(item.json));
            }
            http.end();
        } else {
            LOGW("HTTP", "Unable to initialize POST.");
        }
        esp_task_wdt_reset();

        bool delivered = (code >= 200 && code < 300);
        bool permanent = (code >= 400 && code < 500 && code != 408 && code != 429);

        if (delivered) {
            xQueueReceive(active_q, &item, 0);
            retries = 0;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sent_events++;
                xSemaphoreGive(g_state_mux);
            }
            LOGD("HTTP", "Event delivered (%d)", code);
        } else if (permanent) {
            xQueueReceive(active_q, &item, 0);
            retries = 0;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.dropped_events++;
                xSemaphoreGive(g_state_mux);
            }
            LOGE("HTTP", "Permanent HTTP %d; dropped %s event (%u bytes).",
                 code, (active_q == g_alert_queue) ? "alert" : "telemetry",
                 (unsigned)strlen(item.json));
        } else {
            if (retries < HTTP_BACKOFF_MAX_EXP) retries++;
            uint32_t backoff_ms = min<uint32_t>(1000UL << (retries - 1), 15000UL);
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.failed_posts++;
                xSemaphoreGive(g_state_mux);
            }
            LOGW("HTTP", "Transient POST fail code=%d (%s); backoff %lums (step %u/%u).",
                 code, httpErrLabel(code), (unsigned long)backoff_ms,
                 retries, HTTP_BACKOFF_MAX_EXP);
            delayWithWdt(backoff_ms, true);
        }
    }
}

// --- TASK F: Optional HTTP Server, Serial CLI & Safe Deferred Reboot ---
#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
static void controlTask(void*) {
    wdtRegisterCurrentTask("control");
#if ENABLE_SERIAL_CLI
    char line[64];
    size_t idx = 0;
#endif

    for (;;) {
        esp_task_wdt_reset();
#if ENABLE_HTTP_SERVER
        g_server.handleClient();
#endif
#if ENABLE_SERIAL_CLI
        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (c == '\r' || c == '\n') {
                if (idx > 0) {
                    line[idx] = '\0';
                    char resp[768];
                    executeCommand(line, resp, sizeof(resp));
                    writeSerialLine(resp);
                    idx = 0;
                }
            } else if (idx < sizeof(line) - 1) {
                line[idx++] = c;
            }
        }
#endif
        if (g_reboot_pending) {
            uint32_t now      = millis();
            bool     min_done = (int32_t)(now - g_reboot_min_ms) >= 0;
            bool     max_done = (int32_t)(now - g_reboot_max_ms) >= 0;
            bool     q_empty  = (uxQueueMessagesWaiting(g_alert_queue) == 0);
            if (max_done || (min_done && q_empty)) {
                LOGW("CMD", "Executing deferred restart now.");
                Serial.flush();
                ESP.restart();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}
#endif

// ============================================================================
// 11. SETUP & LOOP
// ============================================================================
static bool createTasks() {
    if (xTaskCreatePinnedToCore(sensorTask,      "sensor",    4096, nullptr, 2, &g_task_sensor,    0) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(ledTask,         "led",       3072, nullptr, 2, &g_task_led,       0) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(displayTask,     "display",   5120, nullptr, 1, &g_task_display,   0) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(netWatchdogTask, "net_wdt",   8192, nullptr, 2, &g_task_net_wdt,   0) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(telemetryTask,   "telemetry", 8192, nullptr, 1, &g_task_telemetry, 0) != pdPASS) return false;
#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
    if (xTaskCreatePinnedToCore(controlTask,     "control",   6144, nullptr, 1, &g_task_control,   0) != pdPASS) return false;
#endif
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(2500); // Recovery window for USB CDC before Wi-Fi starts

#if defined(CONFIG_BT_ENABLED) && CONFIG_BT_ENABLED
    btStop();
#endif

    setenv("TZ", TZ_POSIX, 1);
    tzset();

    g_log_mux     = xSemaphoreCreateMutex();
    g_state_mux   = xSemaphoreCreateMutex();
    g_alert_queue = xQueueCreate(ALERT_QUEUE_LEN, sizeof(EventItem));
    g_telem_queue = xQueueCreate(TELEM_QUEUE_LEN, sizeof(EventItem));
    if (!g_log_mux || !g_state_mux || !g_alert_queue || !g_telem_queue) {
        Serial.println("FATAL: unable to allocate sync resources.");
        delay(100);
        ESP.restart();
        while (true) delay(1000);
    }

    pinMode(RGB_R_PIN, OUTPUT);
    pinMode(RGB_G_PIN, OUTPUT);
    pinMode(RGB_B_PIN, OUTPUT);
    setRGB(LED_BRIGHTNESS, 0, 0);

    int reset_reason = (int)esp_reset_reason();
    g_state.last_reset_reason = reset_reason;

    // Single-owner manual Wi-Fi (no background auto-reconnect races, no flash writes)
    WiFi.persistent(false);
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(DEVICE_ID);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(false);
    startWifiSta();

#if ENABLE_HTTP_SERVER
    registerHttpRoutes();
#endif
    initWatchdog();

    LOGI("BOOT", "Started %s | url=%s | reset=%d (%s) | free_heap=%lu",
         DEVICE_ID, LOGGER_URL, reset_reason, resetReasonStr(reset_reason),
         (unsigned long)ESP.getFreeHeap());

    char boot_data[144];
    snprintf(boot_data, sizeof(boot_data),
             "{\"reset_reason\":%d,\"reset_name\":\"%s\",\"free_heap\":%lu,\"min_free_heap\":%lu}",
             reset_reason, resetReasonStr(reset_reason),
             (unsigned long)ESP.getFreeHeap(),
             (unsigned long)ESP.getMinFreeHeap());
    emitEvent("system.boot", "info", boot_data);

    if (!createTasks()) {
        LOGE("BOOT", "Task creation failed; restarting.");
        delay(100);
        ESP.restart();
        while (true) delay(1000);
    }
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}