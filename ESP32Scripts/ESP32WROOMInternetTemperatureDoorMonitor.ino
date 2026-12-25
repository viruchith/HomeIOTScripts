// ============================================================================
// ESP32-WROOM-32 (38-Pin) Internet Temperature & Door Monitor
// Documentation & Diagrams:
//   - Guide:   esp32-wroom-temperature-door-monitor-maintenance-guide.md
//   - Circuit: esp32-wroom-temperature-door-monitor-circuit.svg
//   - Pinout:  esp32-wroom-temperature-door-monitor-pinout.jpg
// ============================================================================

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
static const char* WIFI_SSID        = "YOUR_WIFI_SSID";
static const char* WIFI_PASS        = "YOUR_WIFI_PASSWORD";

// Neutral Rust event-logger endpoint on Raspberry Pi 2B (DietPi)
static const char* LOGGER_URL       = "http://YOUR_LOGGER_HOST:8080/events";
static const char* LOGGER_TOKEN     = "REPLACE_WITH_SHARED_BEARER_TOKEN";
static const char* DEVICE_ID        = "esp32-hall-01";
static const char* PROGRAM_VERSION  = "1.2";

// Set to true to protect /arm, /disarm, /silence, /reboot HTTP routes
static const bool  REQUIRE_HTTP_AUTH = true;

// IST (Asia/Kolkata): UTC+5:30, no DST
static const char* TZ_POSIX         = "IST-5:30";
static const char* NTP_PRIMARY      = "in.pool.ntp.org";
static const char* NTP_SECONDARY    = "pool.ntp.org";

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

// Watchdog, Queues & HTTP Retries
static constexpr uint32_t WDT_TIMEOUT_SEC           = 30;
static constexpr size_t   EVENT_QUEUE_LEN           = 32;
static constexpr size_t   EVENT_MAX_PAYLOAD         = 256;
static constexpr size_t   CHIRP_QUEUE_LEN           = 8;
static constexpr uint8_t  HTTP_MAX_RETRIES_PER_ITEM = 5;

struct ProbeTarget {
    const char* ip;
    uint16_t port;
};

static const ProbeTarget FALLBACK_TARGETS[] = {
    { "1.1.1.1",        53  }, // Cloudflare DNS
    { "8.8.8.8",        53  }, // Google DNS
    { "9.9.9.9",        53  }, // Quad9 DNS
    { "208.67.222.222", 53  }, // OpenDNS
    { "1.1.1.1",        443 }, // Cloudflare HTTPS
};
static constexpr size_t NUM_TARGETS = sizeof(FALLBACK_TARGETS) / sizeof(FALLBACK_TARGETS[0]);

// Task Handles (used for stack high-water mark diagnostics in /status)
static TaskHandle_t g_task_door      = nullptr;
static TaskHandle_t g_task_buzzer    = nullptr;
static TaskHandle_t g_task_sensor    = nullptr;
static TaskHandle_t g_task_display   = nullptr;
static TaskHandle_t g_task_net_wdt   = nullptr;
static TaskHandle_t g_task_telemetry = nullptr;
static TaskHandle_t g_task_control   = nullptr;

// ============================================================================
// 4. THREAD-SAFE SERIAL LOGGER (IST TIMESTAMPS, ZERO HEAP CHURN)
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
#endif
}

static void writeSerialLine(const char* line) {
    bool locked = false;
    if (g_log_mux) {
        if (xSemaphoreTake(g_log_mux, portMAX_DELAY) != pdTRUE) return;
        locked = true;
    }
    Serial.println(line);
    if (locked) xSemaphoreGive(g_log_mux);
}

#define LOGE(tag, fmt, ...) logMsg(1, tag, fmt, ##__VA_ARGS__)
#define LOGW(tag, fmt, ...) logMsg(2, tag, fmt, ##__VA_ARGS__)
#define LOGI(tag, fmt, ...) logMsg(3, tag, fmt, ##__VA_ARGS__)
#define LOGD(tag, fmt, ...) logMsg(4, tag, fmt, ##__VA_ARGS__)

// ============================================================================
// 5. WATCHDOG HELPER (COMPATIBLE WITH ESP32 ARDUINO CORE 2.x & 3.x)
// ============================================================================
static void initWatchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = WDT_TIMEOUT_SEC * 1000U,
        .idle_core_mask = 0,
        .trigger_panic = true,
    };
    esp_err_t err = esp_task_wdt_reconfigure(&wdt_cfg);
    if (err != ESP_OK) {
        esp_task_wdt_init(&wdt_cfg);
    }
#else
    esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
#endif
}

// ============================================================================
// 6. SHARED STATE & OUTBOUND EVENT STREAMING QUEUE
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
    bool sync_display_on; // Synchronized blink state for "Lost" / "conn" + buzzer

    float temp_c;
    float hum_pct;
    bool sensor_ok;
    uint32_t sensor_fail_count;

    uint32_t dropped_events;
    uint32_t failed_posts;
    uint32_t sent_events;
    int      last_reset_reason;
};

static SystemState g_state = {
    false, true, false, 0,
    false, false, NET_PHASE_NORMAL, false,
    NAN, NAN, false, 0,
    0, 0, 0, 0
};

static SemaphoreHandle_t g_state_mux = nullptr;
static Preferences g_prefs;

struct EventItem {
    char json[EVENT_MAX_PAYLOAD];
};
static QueueHandle_t g_event_queue = nullptr;

struct ChirpCommand {
    uint8_t pulses;
    uint16_t on_ms;
    uint16_t off_ms;
};
static QueueHandle_t g_chirp_queue = nullptr;

static void queueChirp(uint8_t pulses, uint16_t on_ms, uint16_t off_ms) {
    if (!g_chirp_queue) return;
    ChirpCommand cmd = { pulses, on_ms, off_ms };
    xQueueSend(g_chirp_queue, &cmd, 0);
}

static void saveArmedState(bool armed) {
    if (g_prefs.putBool("armed", armed) != 1) {
        LOGE("PREFS", "Failed to persist armed state.");
    }
}

// Safe to call from any task as long as g_state_mux is NOT already held by caller
static void emitEvent(const char* type, const char* severity, const char* data_json) {
    if (!g_event_queue) return;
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

    if (xQueueSend(g_event_queue, &item, 0) != pdTRUE) {
        // Never evict the head while telemetry may be posting its peeked copy.
        if (g_state_mux && xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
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

    bool begin() {
        _mux = xSemaphoreCreateMutex();
        if (!_mux) return false;
        pinMode(_clk, OUTPUT);
        pinMode(_dio, OUTPUT);
        digitalWrite(_clk, HIGH);
        digitalWrite(_dio, HIGH);
        clear();
        return true;
    }

    void writeRaw(const uint8_t segs[4]) {
        if (!_mux || xSemaphoreTake(_mux, pdMS_TO_TICKS(150)) != pdTRUE) return;
        start();
        writeByte(0x40);
        stop();

        start();
        writeByte(0xC0);
        for (int i = 0; i < 4; ++i) writeByte(segs[i]);
        stop();

        start();
        writeByte(0x88 | _brightness);
        stop();
        xSemaphoreGive(_mux);
    }

    void clear() {
        if (!_mux || xSemaphoreTake(_mux, pdMS_TO_TICKS(150)) != pdTRUE) return;
        start();
        writeByte(0x40);
        stop();

        start();
        writeByte(0xC0);
        for (int i = 0; i < 4; ++i) writeByte(0x00);
        stop();

        start();
        writeByte(0x80);
        stop();
        xSemaphoreGive(_mux);
    }

    void showText(const char* text) {
        uint8_t segs[4] = { 0, 0, 0, 0 };
        size_t len = strlen(text);
        for (size_t i = 0; i < 4 && i < len; ++i) {
            segs[i] = charToSeg(text[i]);
        }
        writeRaw(segs);
    }

    void showTime12h(bool colon_on) {
        struct tm tm_now;
        if (!getLocalTime(&tm_now, 0)) {
            showText("----");
            return;
        }
        int hr = tm_now.tm_hour % 12;
        if (hr == 0) hr = 12;
        int mn = tm_now.tm_min;
        uint8_t segs[4] = {
            charToSeg('0' + (hr / 10)),
            charToSeg('0' + (hr % 10)),
            charToSeg('0' + (mn / 10)),
            charToSeg('0' + (mn % 10)),
        };
        if (colon_on) segs[1] |= 0x80;
        writeRaw(segs);
    }

    void showTemperature(float temp_c, bool sensor_ok) {
        if (!sensor_ok || isnan(temp_c)) {
            uint8_t segs[4] = { 0x40, 0x40, 0x63, 0x39 }; // "--°C"
            writeRaw(segs);
            return;
        }
        if (TEMP_SHOW_DECIMAL && temp_c >= 0.0f && temp_c < 100.0f) {
            int tenths = constrain((int)floorf(temp_c * 10.0f), 0, 999);
            uint8_t segs[4] = {
                charToSeg('0' + ((tenths / 100) % 10)),
                (uint8_t)(charToSeg('0' + ((tenths / 10) % 10)) | 0x80),
                charToSeg('0' + (tenths % 10)),
                0x63, // °
            };
            writeRaw(segs);
            return;
        }
        int floored = constrain((int)floorf(temp_c), -9, 99);
        char num[4];
        snprintf(num, sizeof(num), "%2d", floored);
        uint8_t segs[4] = {
            charToSeg(num[0]),
            charToSeg(num[1]),
            0x63, // °
            0x39, // C
        };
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
            case 'c': return 0x58; case 'n': return 0x54; case ' ': return 0x00;
            default:  return 0x00;
        }
    }

    void start() {
        digitalWrite(_dio, HIGH);
        digitalWrite(_clk, HIGH);
        bitDelay();
        digitalWrite(_dio, LOW);
        bitDelay();
    }

    void stop() {
        digitalWrite(_clk, LOW);
        bitDelay();
        digitalWrite(_dio, LOW);
        bitDelay();
        digitalWrite(_clk, HIGH);
        bitDelay();
        digitalWrite(_dio, HIGH);
        bitDelay();
    }

    void writeByte(uint8_t data) {
        for (int i = 0; i < 8; ++i) {
            digitalWrite(_clk, LOW);
            bitDelay();
            digitalWrite(_dio, (data & 0x01) ? HIGH : LOW);
            bitDelay();
            digitalWrite(_clk, HIGH);
            bitDelay();
            data >>= 1;
        }
        // Clock through 9th ACK bit safely without stalling if display unplugged
        digitalWrite(_clk, LOW);
        digitalWrite(_dio, LOW);
        bitDelay();
        digitalWrite(_clk, HIGH);
        bitDelay();
        digitalWrite(_clk, LOW);
        bitDelay();
    }
};

static TM1637Driver g_display(TM1637_CLK_PIN, TM1637_DIO_PIN, DISPLAY_BRIGHTNESS);
static DHT g_dht(DHT22_PIN, DHT22);
static WebServer g_server(80);

// ============================================================================
// 8. COMMAND HANDLERS & DIAGNOSTICS (SHARED BY HTTP API & SERIAL CLI)
// ============================================================================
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

    char temp_str[12], hum_str[12];
    if (s.sensor_ok && !isnan(s.temp_c)) snprintf(temp_str, sizeof(temp_str), "%.1f", s.temp_c);
    else strcpy(temp_str, "null");
    if (s.sensor_ok && !isnan(s.hum_pct)) snprintf(hum_str, sizeof(hum_str), "%.1f", s.hum_pct);
    else strcpy(hum_str, "null");

    int written = snprintf(
        out, len,
        "{\"ok\":true,\"device\":\"%s\",\"armed\":%s,\"door\":\"%s\",\"alarm\":%s,"
        "\"wifi\":%s,\"internet\":%s,\"rssi\":%d,"
        "\"temp_c\":%s,\"humidity_pct\":%s,\"sensor_ok\":%s,"
        "\"reset_reason\":%d,\"uptime_s\":%lu,"
        "\"free_heap\":%lu,\"min_free_heap\":%lu,"
        "\"sent\":%lu,\"failed_posts\":%lu,\"dropped\":%lu,"
        "\"stack_hwm_b\":{\"door\":%lu,\"buzzer\":%lu,\"sensor\":%lu,"
        "\"display\":%lu,\"net_wdt\":%lu,\"telemetry\":%lu,\"control\":%lu}}",
        DEVICE_ID,
        s.armed ? "true" : "false",
        s.door_closed ? "CLOSED" : "OPEN",
        s.breach_alarm ? "true" : "false",
        s.wifi_up ? "true" : "false",
        s.internet_up ? "true" : "false",
        s.wifi_up ? WiFi.RSSI() : 0,
        temp_str, hum_str,
        s.sensor_ok ? "true" : "false",
        s.last_reset_reason,
        (unsigned long)(millis() / 1000UL),
        (unsigned long)ESP.getFreeHeap(),
        (unsigned long)ESP.getMinFreeHeap(),
        (unsigned long)s.sent_events,
        (unsigned long)s.failed_posts,
        (unsigned long)s.dropped_events,
        (unsigned long)stackHwmBytes(g_task_door),
        (unsigned long)stackHwmBytes(g_task_buzzer),
        (unsigned long)stackHwmBytes(g_task_sensor),
        (unsigned long)stackHwmBytes(g_task_display),
        (unsigned long)stackHwmBytes(g_task_net_wdt),
        (unsigned long)stackHwmBytes(g_task_telemetry),
        (unsigned long)stackHwmBytes(g_task_control)
    );
    if (written < 0 || (size_t)written >= len) {
        snprintf(out, len, "{\"ok\":false,\"error\":\"status_response_too_large\"}");
    }
}

static void executeCommand(const char* raw_cmd, char* resp_out, size_t resp_len) {
    if (strcasecmp(raw_cmd, "arm") == 0) {
        bool trigger_breach = false;
        bool closed = true;
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        g_state.armed = true;
        closed = g_state.door_closed;
        if (!closed) {
            g_state.breach_alarm = true;
            g_state.breach_start_ms = millis();
            trigger_breach = true;
        }
        xSemaphoreGive(g_state_mux);

        saveArmedState(true);
        queueChirp(2, ARM_CHIRP_ON_MS, ARM_CHIRP_GAP_MS);
        LOGI("CMD", "ARMED (door=%s, breach=%d)", closed ? "CLOSED" : "OPEN", trigger_breach);

        char data[64];
        snprintf(data, sizeof(data), "{\"door\":\"%s\",\"breach\":%s}",
                 closed ? "CLOSED" : "OPEN", trigger_breach ? "true" : "false");
        emitEvent("door.armed", trigger_breach ? "warn" : "info", data);
        formatStatusJson(resp_out, resp_len);
    }
    else if (strcasecmp(raw_cmd, "disarm") == 0) {
        bool was_alarm = false;
        bool closed = true;
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        was_alarm = g_state.breach_alarm;
        g_state.armed = false;
        g_state.breach_alarm = false;
        closed = g_state.door_closed;
        xSemaphoreGive(g_state_mux);

        saveArmedState(false);
        queueChirp(1, DISARM_CHIRP_ON_MS, 0);
        LOGI("CMD", "DISARMED (was_alarm=%d, door=%s)", was_alarm, closed ? "CLOSED" : "OPEN");

        char data[64];
        snprintf(data, sizeof(data), "{\"was_alarm\":%s,\"door\":\"%s\"}",
                 was_alarm ? "true" : "false", closed ? "CLOSED" : "OPEN");
        emitEvent("door.disarmed", "info", data);
        formatStatusJson(resp_out, resp_len);
    }
    else if (strcasecmp(raw_cmd, "silence") == 0) {
        bool armed = false;
        bool closed = true;
        xSemaphoreTake(g_state_mux, portMAX_DELAY);
        g_state.breach_alarm = false;
        armed = g_state.armed;
        closed = g_state.door_closed;
        xSemaphoreGive(g_state_mux);

        LOGI("CMD", "SILENCE (armed=%d, door=%s)", armed, closed ? "CLOSED" : "OPEN");

        char data[64];
        snprintf(data, sizeof(data), "{\"armed\":%s,\"door\":\"%s\"}",
                 armed ? "true" : "false", closed ? "CLOSED" : "OPEN");
        emitEvent("door.silenced", "info", data);
        formatStatusJson(resp_out, resp_len);
    }
    else if (strcasecmp(raw_cmd, "status") == 0 || strcasecmp(raw_cmd, "diag") == 0) {
        formatStatusJson(resp_out, resp_len);
    }
    else if (strcasecmp(raw_cmd, "reboot") == 0) {
        snprintf(resp_out, resp_len, "{\"ok\":true,\"action\":\"rebooting\"}");
        LOGW("CMD", "Manual reboot requested.");
        char data[96];
        snprintf(data, sizeof(data), "{\"reason\":\"manual_cmd\",\"version\":\"%s\"}", PROGRAM_VERSION);
        emitEvent("system.reboot", "warn", data);
        delay(250);
        ESP.restart();
    }
    else {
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

    g_server.on("/health", HTTP_GET, []() {
        g_server.send(200, "application/json", "{\"ok\":true}");
    });
    g_server.on("/status", HTTP_GET, []() {
        char buf[640];
        formatStatusJson(buf, sizeof(buf));
        g_server.send(200, "application/json", buf);
    });
    auto handleMutate = [](const char* cmd) {
        if (!isAuthorizedHttp()) {
            g_server.send(401, "application/json", "{\"ok\":false,\"error\":\"unauthorized\"}");
            return;
        }
        char buf[640];
        executeCommand(cmd, buf, sizeof(buf));
        g_server.send(200, "application/json", buf);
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

// --- TASK A: Door Reed Switch (Debounced Polling on Core 1) ---
static void doorTask(void*) {
    esp_task_wdt_add(nullptr);
    bool stable_closed = (digitalRead(DOOR_PIN) == LOW);
    bool last_raw = stable_closed;
    uint32_t last_change_ms = millis();
    bool startup_breach = false;

    xSemaphoreTake(g_state_mux, portMAX_DELAY);
    g_state.door_closed = stable_closed;
    if (g_state.armed && !stable_closed) {
        g_state.breach_alarm = true;
        g_state.breach_start_ms = millis();
        startup_breach = true;
    }
    xSemaphoreGive(g_state_mux);

    // Emit outside mutex to eliminate any nested lock risk
    if (startup_breach) {
        LOGW("DOOR", "BREACH on startup: Door OPEN while ARMED!");
        emitEvent("door.breach", "critical", "{\"source\":\"startup\"}");
    }

    for (;;) {
        esp_task_wdt_reset();
        bool raw_closed = (digitalRead(DOOR_PIN) == LOW);
        if (raw_closed != last_raw) {
            last_raw = raw_closed;
            last_change_ms = millis();
        }
        if ((millis() - last_change_ms >= DEBOUNCE_MS) && (raw_closed != stable_closed)) {
            stable_closed = raw_closed;
            bool armed_now = false;
            bool breach_now = false;

            xSemaphoreTake(g_state_mux, portMAX_DELAY);
            g_state.door_closed = stable_closed;
            armed_now = g_state.armed;
            if (!stable_closed && armed_now) {
                g_state.breach_alarm = true;
                g_state.breach_start_ms = millis();
                breach_now = true;
            }
            xSemaphoreGive(g_state_mux);

            if (stable_closed) {
                LOGI("DOOR", "Door CLOSED (mode=%s)", armed_now ? "ARMED" : "DISARMED");
                emitEvent("door.closed", "info",
                          armed_now ? "{\"armed\":true}" : "{\"armed\":false}");
                if (!breach_now) {
                    queueChirp(1, DOOR_CLOSED_ON_MS, 0);
                }
            } else if (breach_now) {
                LOGW("DOOR", "BREACH: Door OPEN while ARMED! Sounding alarm.");
                emitEvent("door.breach", "critical", "{\"armed\":true}");
            } else {
                LOGI("DOOR", "Door OPEN (mode=DISARMED)");
                emitEvent("door.open", "info", "{\"armed\":false}");
                queueChirp(2, DOOR_OPEN_ON_MS, DOOR_OPEN_GAP_MS);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

// --- TASK B: Priority Buzzer Arbitrator (Core 1) ---
static void buzzerTask(void*) {
    esp_task_wdt_add(nullptr);
    for (;;) {
        esp_task_wdt_reset();

        bool breach = false, sync_on = false;
        uint32_t breach_start = 0;
        NetAlertPhase nphase = NET_PHASE_NORMAL;

        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            breach = g_state.breach_alarm;
            breach_start = g_state.breach_start_ms;
            nphase = g_state.net_phase;
            sync_on = g_state.sync_display_on;
            xSemaphoreGive(g_state_mux);
        }

        // Priority 1: Armed Breach Alarm
        if (breach) {
            if (millis() - breach_start >= ALARM_MAX_MS) {
                if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                    g_state.breach_alarm = false;
                    xSemaphoreGive(g_state_mux);
                }
                digitalWrite(BUZZER_PIN, LOW);
                LOGW("ALARM", "Alarm max timeout (%lus) reached; silencing (still ARMED).",
                     (unsigned long)(ALARM_MAX_MS / 1000UL));
                emitEvent("door.alarm_timeout", "warn", "{\"armed\":true}");
                continue;
            }
            digitalWrite(BUZZER_PIN, HIGH);
            vTaskDelay(pdMS_TO_TICKS(ALARM_ON_MS));
            digitalWrite(BUZZER_PIN, LOW);
            vTaskDelay(pdMS_TO_TICKS(ALARM_OFF_MS));
            continue;
        }

        // Priority 2: Network Outage / Restore synced beep
        if (nphase == NET_PHASE_OUTAGE_ALARM || nphase == NET_PHASE_RESTORE_ALERT) {
            digitalWrite(BUZZER_PIN, sync_on ? HIGH : LOW);
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }

        // Priority 3: Short confirmation / door chirps
        ChirpCommand cmd;
        if (xQueueReceive(g_chirp_queue, &cmd, pdMS_TO_TICKS(40)) == pdTRUE) {
            for (uint8_t i = 0; i < cmd.pulses; ++i) {
                bool abort_chirp = false;
                if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
                    abort_chirp = g_state.breach_alarm ||
                                  g_state.net_phase == NET_PHASE_OUTAGE_ALARM ||
                                  g_state.net_phase == NET_PHASE_RESTORE_ALERT;
                    xSemaphoreGive(g_state_mux);
                }
                if (abort_chirp) break;

                digitalWrite(BUZZER_PIN, HIGH);
                vTaskDelay(pdMS_TO_TICKS(cmd.on_ms));
                digitalWrite(BUZZER_PIN, LOW);
                if (i + 1 < cmd.pulses && cmd.off_ms > 0) {
                    vTaskDelay(pdMS_TO_TICKS(cmd.off_ms));
                }
            }
        } else {
            digitalWrite(BUZZER_PIN, LOW);
        }
    }
}

// --- TASK C: DHT22 Polling + Median Smoothing + Fault Recovery (Core 1) ---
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
    esp_task_wdt_add(nullptr);
    g_dht.begin();

    float t_win[MEDIAN_WINDOW] = { 0 };
    float h_win[MEDIAN_WINDOW] = { 0 };
    size_t win_idx = 0, win_count = 0;
    uint32_t consec_fails = 0;
    bool fault_reported = false;
    uint32_t last_report_ms = 0;

    vTaskDelay(pdMS_TO_TICKS(2500)); // Allow DHT22 extra stabilization time after boot

    for (;;) {
        esp_task_wdt_reset();
        float raw_t = g_dht.readTemperature();
        float raw_h = g_dht.readHumidity();

        bool valid = !isnan(raw_t) && !isnan(raw_h) &&
                     raw_t >= -40.0f && raw_t <= 80.0f &&
                     raw_h >= 0.0f && raw_h <= 100.0f;

        if (valid) {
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

            float med_t = calcMedian(t_win, win_count);
            float med_h = calcMedian(h_win, win_count);

            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.temp_c = med_t;
                g_state.hum_pct = med_h;
                g_state.sensor_ok = true;
                g_state.sensor_fail_count = 0;
                xSemaphoreGive(g_state_mux);
            }

            if (millis() - last_report_ms >= SENSOR_REPORT_MS) {
                last_report_ms = millis();
                char data[96];
                snprintf(data, sizeof(data),
                         "{\"temp_c\":%.1f,\"humidity_pct\":%.1f,\"rssi\":%d}",
                         med_t, med_h, WiFi.isConnected() ? WiFi.RSSI() : 0);
                emitEvent("telemetry.env", "info", data);
                LOGD("DHT22", "Temp=%.1fC Hum=%.1f%%", med_t, med_h);
            }
        } else {
            consec_fails++;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sensor_fail_count = consec_fails;
                if (consec_fails >= DHT_FAIL_ALERT_THRESHOLD) g_state.sensor_ok = false;
                xSemaphoreGive(g_state_mux);
            }

            if (consec_fails == DHT_FAIL_ALERT_THRESHOLD && !fault_reported) {
                fault_reported = true;
                LOGE("DHT22", "Hardware read fault (%lu consecutive failures). Re-initializing.",
                     (unsigned long)consec_fails);
                emitEvent("sensor.fault", "error", "{\"sensor\":\"dht22\"}");
                g_dht.begin();
            } else if (consec_fails > 0 && consec_fails % 24 == 0) {
                g_dht.begin();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_MS));
    }
}

// --- TASK D: TM1637 Display Cycle (Core 1) ---
static void displayTask(void*) {
    esp_task_wdt_add(nullptr);
    for (;;) {
        esp_task_wdt_reset();

        NetAlertPhase phase = NET_PHASE_NORMAL;
        bool sync_on = false, sensor_ok = false;
        float temp_c = NAN;

        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            phase = g_state.net_phase;
            sync_on = g_state.sync_display_on;
            sensor_ok = g_state.sensor_ok;
            temp_c = g_state.temp_c;
            xSemaphoreGive(g_state_mux);
        }

        if (phase == NET_PHASE_OUTAGE_ALARM) {
            if (sync_on) g_display.showText("Lost");
            else g_display.clear();
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }
        if (phase == NET_PHASE_RESTORE_ALERT) {
            if (sync_on) g_display.showText("conn");
            else g_display.clear();
            vTaskDelay(pdMS_TO_TICKS(40));
            continue;
        }

        // Normal or silent outage cycle: 3s 12h clock (blinking colon)
        uint32_t start = millis();
        bool colon = true;
        while (millis() - start < TIME_DISPLAY_MS) {
            esp_task_wdt_reset();
            NetAlertPhase cur = NET_PHASE_NORMAL;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
                cur = g_state.net_phase;
                xSemaphoreGive(g_state_mux);
            }
            if (cur == NET_PHASE_OUTAGE_ALARM || cur == NET_PHASE_RESTORE_ALERT) break;

            g_display.showTime12h(colon);
            colon = !colon;
            vTaskDelay(pdMS_TO_TICKS(COLON_BLINK_MS));
        }

        // 3s Temperature
        start = millis();
        while (millis() - start < TEMP_DISPLAY_MS) {
            esp_task_wdt_reset();
            NetAlertPhase cur = NET_PHASE_NORMAL;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
                cur = g_state.net_phase;
                sensor_ok = g_state.sensor_ok;
                temp_c = g_state.temp_c;
                xSemaphoreGive(g_state_mux);
            }
            if (cur == NET_PHASE_OUTAGE_ALARM || cur == NET_PHASE_RESTORE_ALERT) break;

            g_display.showTemperature(temp_c, sensor_ok);
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        // Extra 1s "Lost" during prolonged silent outage
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
            phase = g_state.net_phase;
            xSemaphoreGive(g_state_mux);
        }
        if (phase == NET_PHASE_OUTAGE_SILENT) {
            g_display.showText("Lost");
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_LOST_MS));
        }
    }
}

// --- TASK E: Wi-Fi Manager + Connectivity Watchdog (Core 0) ---
static bool probeInternetOnce() {
    if (!WiFi.isConnected()) return false;
    for (size_t i = 0; i < NUM_TARGETS; ++i) {
        WiFiClient client;
        if (client.connect(FALLBACK_TARGETS[i].ip, FALLBACK_TARGETS[i].port, PROBE_TIMEOUT_MS)) {
            client.stop();
            return true;
        }
    }
    return false;
}

static void netWatchdogTask(void*) {
    esp_task_wdt_add(nullptr);
    uint8_t consec_fails = 0;
    uint32_t first_fail_ms = 0;
    uint32_t wifi_backoff_ms = 2000;
    uint32_t last_wifi_try_ms = 0;
    bool ntp_configured = false;

    for (;;) {
        esp_task_wdt_reset();
        bool wifi_ok = WiFi.isConnected();

        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.wifi_up = wifi_ok;
            xSemaphoreGive(g_state_mux);
        }

        if (!wifi_ok) {
            if (millis() - last_wifi_try_ms >= wifi_backoff_ms) {
                last_wifi_try_ms = millis();
                LOGW("WIFI", "Disconnected. Reconnecting (backoff %lums)...", (unsigned long)wifi_backoff_ms);
                WiFi.disconnect(false);
                WiFi.begin(WIFI_SSID, WIFI_PASS);
                wifi_backoff_ms = min<uint32_t>(wifi_backoff_ms * 2, 30000);
            }
        } else {
            wifi_backoff_ms = 2000;
            if (!ntp_configured) {
                configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
                ntp_configured = true;
                IPAddress ip = WiFi.localIP();
                char ip_text[16];
                snprintf(ip_text, sizeof(ip_text), "%u.%u.%u.%u",
                         (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3]);
                LOGI("NET", "Wi-Fi connected IP=%s RSSI=%d. NTP sync started (IST-5:30).",
                     ip_text, WiFi.RSSI());
                emitEvent("wifi.connected", "info", "{\"tz\":\"IST-5:30\"}");
            }
        }

        if (probeInternetOnce()) {
            if (consec_fails > 0) {
                LOGI("NET", "TRANSIENT RECOVERED after %u failed probe(s).", consec_fails);
            }
            consec_fails = 0;
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.internet_up = true;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(CHECK_INTERVAL_MS));
            continue;
        }

        // Probe failed
        if (consec_fails == 0) first_fail_ms = millis();
        consec_fails++;
        LOGW("NET", "PROBE FAILED: Attempt %u/%u", consec_fails, FAIL_THRESHOLD);

        if (consec_fails < FAIL_THRESHOLD) {
            vTaskDelay(pdMS_TO_TICKS(CHECK_INTERVAL_MS));
            continue;
        }

        // Grace period (5s) before confirming outage
        LOGI("NET", "GRACE PERIOD: Waiting %lums before confirming outage.", (unsigned long)OUTAGE_CONFIRM_WAIT_MS);
        uint32_t grace_end = millis() + OUTAGE_CONFIRM_WAIT_MS;
        bool recovered = false;
        while ((int32_t)(millis() - grace_end) < 0) {
            esp_task_wdt_reset();
            if (probeInternetOnce()) {
                recovered = true;
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(250));
        }
        if (recovered) {
            LOGI("NET", "TRANSIENT RECOVERED during grace period; alarm skipped.");
            consec_fails = 0;
            continue;
        }

        // Confirmed outage
        LOGW("NET", "OUTAGE CONFIRMED: Sounding %lums alarm & blinking 'Lost'.",
             (unsigned long)OUTAGE_ALARM_MS);
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.internet_up = false;
            g_state.net_phase = NET_PHASE_OUTAGE_ALARM;
            g_state.sync_display_on = true;
            xSemaphoreGive(g_state_mux);
        }

        uint32_t alarm_end = millis() + OUTAGE_ALARM_MS;
        bool restored = false;
        while ((int32_t)(millis() - alarm_end) < 0 && !restored) {
            esp_task_wdt_reset();
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sync_display_on = true;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_BEEP_ON_MS));

            if (probeInternetOnce()) { restored = true; break; }

            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sync_display_on = false;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(OUTAGE_BEEP_OFF_MS));

            if (probeInternetOnce()) { restored = true; break; }
        }

        // Phase 2: Silent cycle until immediate rebound
        if (!restored) {
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.net_phase = NET_PHASE_OUTAGE_SILENT;
                g_state.sync_display_on = false;
                xSemaphoreGive(g_state_mux);
            }

            while (!restored) {
                esp_task_wdt_reset();
                if (!WiFi.isConnected() && (millis() - last_wifi_try_ms >= wifi_backoff_ms)) {
                    last_wifi_try_ms = millis();
                    WiFi.disconnect(false);
                    WiFi.begin(WIFI_SSID, WIFI_PASS);
                    wifi_backoff_ms = min<uint32_t>(wifi_backoff_ms * 2, 30000);
                }
                if (probeInternetOnce()) {
                    restored = true;
                    break;
                }
                vTaskDelay(pdMS_TO_TICKS(200)); // Immediate rebound polling
            }
        }

        // Connection restored
        uint32_t downtime_s = (millis() - first_fail_ms) / 1000UL;
        LOGI("NET", "CONNECTION RESTORED after %lus downtime.", (unsigned long)downtime_s);
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.internet_up = true;
            g_state.net_phase = NET_PHASE_RESTORE_ALERT;
            g_state.sync_display_on = true;
            xSemaphoreGive(g_state_mux);
        }

        char data[64];
        snprintf(data, sizeof(data), "{\"downtime_s\":%lu}", (unsigned long)downtime_s);
        emitEvent("net.restored", "info", data);

        uint32_t restore_end = millis() + RESTORE_ALERT_MS;
        while ((int32_t)(millis() - restore_end) < 0) {
            esp_task_wdt_reset();
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sync_display_on = true;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(RESTORE_BEEP_ON_MS));

            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.sync_display_on = false;
                xSemaphoreGive(g_state_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(RESTORE_BEEP_OFF_MS));
        }

        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
            g_state.net_phase = NET_PHASE_NORMAL;
            g_state.sync_display_on = false;
            xSemaphoreGive(g_state_mux);
        }
        consec_fails = 0;
    }
}

// --- TASK F: Stream Events to Raspberry Pi Rust Event Logger (Core 0) ---
// Uses xQueuePeek so system.boot and door.* events are preserved until sent.
static void telemetryTask(void*) {
    esp_task_wdt_add(nullptr);
    char auth_header[160];
    snprintf(auth_header, sizeof(auth_header), "Bearer %s", LOGGER_TOKEN);
    EventItem item;
    uint8_t retries = 0;

    for (;;) {
        esp_task_wdt_reset();

        if (!WiFi.isConnected()) {
            vTaskDelay(pdMS_TO_TICKS(300));
            continue;
        }

        if (xQueuePeek(g_event_queue, &item, pdMS_TO_TICKS(500)) != pdTRUE) {
            retries = 0;
            continue;
        }

        bool delivered = false;
        HTTPClient http;
        http.setConnectTimeout(1500);
        http.setTimeout(2000);
        if (http.begin(LOGGER_URL)) {
            http.addHeader("Content-Type", "application/json");
            http.addHeader("Authorization", auth_header);
            int code = http.POST((uint8_t*)item.json, strlen(item.json));
            if (code >= 200 && code < 300) {
                delivered = true;
                if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                    g_state.sent_events++;
                    xSemaphoreGive(g_state_mux);
                }
                LOGD("HTTP", "Event sent (%d)", code);
            } else {
                LOGW("HTTP", "Event POST failed code=%d (retry %u/%u)",
                     code, retries + 1, HTTP_MAX_RETRIES_PER_ITEM);
                if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                    g_state.failed_posts++;
                    xSemaphoreGive(g_state_mux);
                }
            }
            http.end();
        } else {
            LOGW("HTTP", "Unable to initialize event POST.");
            if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                g_state.failed_posts++;
                xSemaphoreGive(g_state_mux);
            }
        }

        if (delivered) {
            xQueueReceive(g_event_queue, &item, 0);
            retries = 0;
        } else {
            retries++;
            if (retries >= HTTP_MAX_RETRIES_PER_ITEM) {
                xQueueReceive(g_event_queue, &item, 0);
                retries = 0;
                if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
                    g_state.dropped_events++;
                    xSemaphoreGive(g_state_mux);
                }
                LOGE("HTTP", "Dropped event after %u failed POST attempts.",
                     HTTP_MAX_RETRIES_PER_ITEM);
            } else {
                vTaskDelay(pdMS_TO_TICKS(500 * retries));
            }
        }
    }
}

// --- TASK G: HTTP Server & Serial CLI (Core 0) ---
static void controlTask(void*) {
    esp_task_wdt_add(nullptr);
    char line[64];
    size_t idx = 0;

    for (;;) {
        esp_task_wdt_reset();
        g_server.handleClient();

        while (Serial.available() > 0) {
            char c = (char)Serial.read();
            if (c == '\r' || c == '\n') {
                if (idx > 0) {
                    line[idx] = '\0';
                    char resp[640];
                    executeCommand(line, resp, sizeof(resp));
                    writeSerialLine(resp);
                    idx = 0;
                }
            } else if (idx < sizeof(line) - 1) {
                line[idx++] = c;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ============================================================================
// 10. SETUP & LOOP
// ============================================================================
static bool createTasks() {
    if (xTaskCreatePinnedToCore(doorTask, "door", 4096, nullptr, 3, &g_task_door, 1) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(buzzerTask, "buzzer", 4096, nullptr, 3, &g_task_buzzer, 1) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(sensorTask, "sensor", 5120, nullptr, 1, &g_task_sensor, 1) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(displayTask, "display", 4096, nullptr, 1, &g_task_display, 1) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(netWatchdogTask, "net_wdt", 8192, nullptr, 2, &g_task_net_wdt, 0) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(telemetryTask, "telemetry", 8192, nullptr, 1, &g_task_telemetry, 0) != pdPASS) return false;
    if (xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 1, &g_task_control, 0) != pdPASS) return false;
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(1000); // Allow USB-UART bridge to settle cleanly before boot logs

    // Disable Bluetooth to save ~15-20mA and heap RAM
    btStop();

    Serial.printf("PROGRAM VERSION: %s\n", PROGRAM_VERSION);


    g_log_mux = xSemaphoreCreateMutex();
    g_state_mux = xSemaphoreCreateMutex();
    g_event_queue = xQueueCreate(EVENT_QUEUE_LEN, sizeof(EventItem));
    g_chirp_queue = xQueueCreate(CHIRP_QUEUE_LEN, sizeof(ChirpCommand));
    if (!g_log_mux || !g_state_mux || !g_event_queue || !g_chirp_queue) {
        Serial.println("FATAL: unable to allocate synchronization resources.");
        delay(100);
        ESP.restart();
        while (true) delay(1000);
    }

    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
    pinMode(DOOR_PIN, INPUT_PULLUP);

    if (!g_display.begin()) {
        LOGE("BOOT", "Unable to allocate display mutex.");
        delay(100);
        ESP.restart();
        while (true) delay(1000);
    }
    g_display.showText("----");

    // Capture reset reason & persisted armed state
    int reset_reason = (int)esp_reset_reason();
    g_prefs.begin("door_mon", false);
    g_state.armed = g_prefs.getBool("armed", false);
    g_state.last_reset_reason = reset_reason;

    // Configure Wi-Fi for power efficiency + auto-reconnect
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(WIFI_PS_MIN_MODEM);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    // Configure IST timezone
    configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);

    registerHttpRoutes();
    initWatchdog();

    LOGI("BOOT", "Started %s (v%s) | armed=%d | reset_reason=%d | free_heap=%lu",
         DEVICE_ID, PROGRAM_VERSION, g_state.armed, reset_reason, (unsigned long)ESP.getFreeHeap());

    // Preserved in queue until Wi-Fi connects (via xQueuePeek in telemetryTask)
    char boot_data[160];
    snprintf(boot_data, sizeof(boot_data),
             "{\"version\":\"%s\",\"reset_reason\":%d,\"armed\":%s,\"free_heap\":%lu,\"min_free_heap\":%lu}",
             PROGRAM_VERSION,
             reset_reason, g_state.armed ? "true" : "false",
             (unsigned long)ESP.getFreeHeap(),
             (unsigned long)ESP.getMinFreeHeap());
    emitEvent("system.boot", "info", boot_data);

    // Spawn FreeRTOS tasks across both cores with hardened stack sizes.
    if (!createTasks()) {
        LOGE("BOOT", "Unable to create all FreeRTOS tasks; restarting.");
        delay(100);
        ESP.restart();
        while (true) delay(1000);
    }
}

void loop() {
    // All work runs inside pinned FreeRTOS tasks; yield idle loop.
    vTaskDelay(pdMS_TO_TICKS(1000));
}