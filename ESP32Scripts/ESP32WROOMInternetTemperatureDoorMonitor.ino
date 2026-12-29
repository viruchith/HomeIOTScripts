// ============================================================================
// ESP32-WROOM-32 (38-Pin) Internet Temperature, Pressure & Door Monitor
// Documentation & Diagrams:
//   - Guide:   esp32-wroom-temperature-door-monitor-maintenance-guide.md
//   - Circuit: esp32-wroom-temperature-door-monitor-circuit.svg
//   - Pinout:  esp32-wroom-temperature-door-monitor-pinout.jpg
// ============================================================================

#include <Adafruit_BMP280.h>
#include <Arduino.h>
#include <DHT.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <Wire.h>
#include <atomic>
#include <esp_http_server.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

// ============================================================================
// 1. USER CONFIGURATION (EDIT BEFORE FLASHING)
// ============================================================================
static const char *WIFI_SSID = "YOUR_WIFI_SSID";
static const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";

// Neutral Rust event-logger endpoint on Raspberry Pi 2B (DietPi)
// Event types emitted include:
//   - telemetry.dht22  -> DHT22 temp/humidity
//   - telemetry.bmp280 -> BMP280 temp/pressure calibrated for local elevation
//     ("telemetry.bmp280" =
//     ["temp_c","pressure_hpa","sea_level_hpa","altitude_m","ref","dht_temp_c","temp_delta_c","rssi"])
static const char *LOGGER_URL = "http://YOUR_LOGGER_HOST:8080/events";
static const char *LOGGER_TOKEN = "REPLACE_WITH_SHARED_BEARER_TOKEN";
static const char *DEVICE_ID = "esp32-hall-01";
static const char *PROGRAM_VERSION = "1.4.1";

// Feature toggle: set to 0 to strip authenticated raw-binary POST /update OTA
#define ENABLE_OTA 1

// Set to true to protect /arm, /disarm, /silence, /reboot, /update HTTP routes
static const bool REQUIRE_HTTP_AUTH = true;

// IST (Asia/Kolkata): UTC+5:30, no DST
static const char *TZ_POSIX = "IST-5:30";
static const char *NTP_PRIMARY = "in.pool.ntp.org";
static const char *NTP_SECONDARY = "pool.ntp.org";

// Debug log verbosity: 0=OFF, 1=ERR, 2=WARN, 3=INFO, 4=DEBUG
#define LOG_LEVEL 3

// ============================================================================
// 2. PINOUT (MATCHES 38-PIN ESP32-WROOM DIAGRAM)
// ============================================================================
// I2C bus (BMP280 only — CSB -> 3V3 for I2C mode, SDO -> GND for 0x76)
static constexpr uint8_t I2C_SDA_PIN = 21;
static constexpr uint8_t I2C_SCL_PIN = 22;
static constexpr uint32_t I2C_CLOCK_HZ = 400000;
static constexpr uint32_t I2C_TIMEOUT_MS = 50;

static constexpr uint8_t BMP280_ADDR = 0x76;
// Barometric reference: <CITY>, <STATE> (<LAT> N, <LON> E, set local
// elevation in meters MSL)
static const char *BMP280_REF_NAME = "local_ref";
static constexpr float BMP280_REF_ELEVATION_M = 0.0f;
static constexpr float BMP280_REF_SEA_LEVEL_HPA = 1013.25f;

// TM1637 (bit-banged on dedicated GPIOs — separate from I2C bus)
static constexpr uint8_t TM1637_CLK_PIN = 27;
static constexpr uint8_t TM1637_DIO_PIN = 26;
static constexpr uint8_t BUZZER_PIN = 25;
static constexpr uint8_t DHT22_PIN = 4;
static constexpr uint8_t DOOR_PIN =
    32; // INPUT_PULLUP: LOW = CLOSED, HIGH = OPEN

// ============================================================================
// 3. TIMING & BEHAVIOR CONSTANTS
// ============================================================================
static constexpr uint8_t DISPLAY_BRIGHTNESS = 4; // 0..7
static constexpr uint32_t DEBOUNCE_MS = 50;
static constexpr uint32_t SENSOR_POLL_MS = 2500; // min 2.0s for DHT22
static constexpr uint32_t SENSOR_REPORT_MS =
    60000; // 60s telemetry stream to Pi
static constexpr size_t MEDIAN_WINDOW = 5;
static constexpr uint8_t DHT_FAIL_ALERT_THRESHOLD =
    6; // ~15s consecutive failures
static constexpr uint8_t BMP_FAIL_ALERT_THRESHOLD =
    6; // ~15s consecutive failures
static constexpr float TEMP_DIFF_WARN_C =
    2.0f; // Warn if |BMP280 - DHT22| >= 2.0 C
static constexpr uint32_t I2C_BUS_RECOVER_MIN_MS =
    5000; // Rate-limit full I2C bus resets
static constexpr bool TEMP_SHOW_DECIMAL = false;

// Buzzer patterns (ms)
static constexpr uint32_t DOOR_CLOSED_ON_MS = 1000;
static constexpr uint32_t DOOR_OPEN_ON_MS = 300;
static constexpr uint32_t DOOR_OPEN_GAP_MS = 100;
static constexpr uint32_t ALARM_ON_MS = 120;
static constexpr uint32_t ALARM_OFF_MS = 80;
static constexpr uint32_t ALARM_MAX_MS = 180000; // 180s safety timeout
static constexpr uint32_t ARM_CHIRP_ON_MS = 80;
static constexpr uint32_t ARM_CHIRP_GAP_MS = 80;
static constexpr uint32_t DISARM_CHIRP_ON_MS = 350;

// Display cycles (ms)
static constexpr uint32_t TIME_DISPLAY_MS = 3000;
static constexpr uint32_t COLON_BLINK_MS = 500;
static constexpr uint32_t TEMP_DISPLAY_MS = 3000;
static constexpr uint32_t OUTAGE_LOST_MS = 1000;

// Connectivity watchdog (ms)
static constexpr uint32_t CHECK_INTERVAL_MS = 2000;
static constexpr uint32_t PROBE_TIMEOUT_MS = 1000;
static constexpr uint8_t FAIL_THRESHOLD = 3;
static constexpr uint32_t OUTAGE_CONFIRM_WAIT_MS = 5000;
static constexpr uint32_t OUTAGE_ALARM_MS = 5000;
static constexpr uint32_t OUTAGE_BEEP_ON_MS = 150;
static constexpr uint32_t OUTAGE_BEEP_OFF_MS = 200;
static constexpr uint32_t RESTORE_ALERT_MS = 5000;
static constexpr uint32_t RESTORE_BEEP_ON_MS = 1000;
static constexpr uint32_t RESTORE_BEEP_OFF_MS = 250;

// Watchdog, Dual Queues & HTTP Retries
static constexpr uint32_t WDT_TIMEOUT_SEC = 30;
static constexpr size_t ALERT_QUEUE_LEN =
    16; // door.*/system.*/wifi.*/net.*/sensor.*
static constexpr size_t TELEM_QUEUE_LEN =
    64; // telemetry.dht22 + telemetry.bmp280
static constexpr size_t EVENT_MAX_PAYLOAD = 320;
static constexpr size_t CHIRP_QUEUE_LEN = 8;
static constexpr uint8_t HTTP_POISON_MAX_RETRIES =
    5; // Drop at most 1 suspected poison 500/3xx per outage window
static constexpr uint8_t HTTP_BACKOFF_MAX_EXP =
    5; // 1s, 2s, 4s, 8s, 15s (capped)
static constexpr wifi_power_t WIFI_TX_POWER =
    WIFI_POWER_11dBm; // Reduced for close-range router (-11 dBm RSSI)
static constexpr uint32_t WIFI_BACKOFF_INIT_MS = 6000;
static constexpr uint32_t WIFI_BACKOFF_MAX_MS = 60000;
static constexpr uint32_t WIFI_ASSOC_GRACE_MS =
    12000; // Don't abort in-flight assoc/DHCP
static constexpr uint32_t WIFI_POST_SETTLE_MS =
    1500; // Let DHCP/ARP/lwIP settle before first POST
static constexpr uint32_t OTA_TIMEOUT_MS =
    90000; // Max total OTA upload duration (90s)
static constexpr uint32_t HTTPD_IO_TIMEOUT_SEC =
    5;                                         // Socket recv/send timeout (s)
static constexpr size_t OTA_CHUNK_SIZE = 4096; // 4 KB OTA write buffer

struct ProbeTarget {
  IPAddress ip;
  uint16_t port;
};

static const ProbeTarget FALLBACK_TARGETS[] = {
    {IPAddress(1, 1, 1, 1), 443}, // Cloudflare HTTPS (TCP handshake only)
    {IPAddress(8, 8, 8, 8), 443}, // Google HTTPS (TCP handshake only)
    {IPAddress(9, 9, 9, 9), 443}, // Quad9 HTTPS (TCP handshake only)
    {IPAddress(1, 1, 1, 1), 53},  // Cloudflare DNS fallback
    {IPAddress(8, 8, 8, 8), 53},  // Google DNS fallback
};
static constexpr size_t NUM_TARGETS =
    sizeof(FALLBACK_TARGETS) / sizeof(FALLBACK_TARGETS[0]);

// Task Handles (used for stack high-water mark diagnostics in /status)
static TaskHandle_t g_task_door = nullptr;
static TaskHandle_t g_task_buzzer = nullptr;
static TaskHandle_t g_task_sensor = nullptr;
static TaskHandle_t g_task_display = nullptr;
static TaskHandle_t g_task_net_wdt = nullptr;
static TaskHandle_t g_task_telemetry = nullptr;
static TaskHandle_t g_task_control = nullptr;

// Declared before the first function so Arduino's auto-prototype generator sees
// these enums.
enum NetAlertPhase : uint8_t {
  NET_PHASE_NORMAL = 0,
  NET_PHASE_OUTAGE_ALARM,
  NET_PHASE_OUTAGE_SILENT,
  NET_PHASE_RESTORE_ALERT,
};

enum BmpErr : uint8_t {
  BMP_OK = 0,
  BMP_ERR_NO_ACK,
  BMP_ERR_BAD_CHIPID,
  BMP_ERR_INIT_FAIL,
  BMP_ERR_BAD_MODE,
  BMP_ERR_RANGE,
};

// ============================================================================
// 4. THREAD-SAFE SERIAL LOGGER (IST TIMESTAMPS, ZERO HEAP CHURN)
// ============================================================================
static SemaphoreHandle_t g_log_mux = nullptr;

static bool isTimeSynced() {
  return time(nullptr) >= 1700000000L; // Past Nov 2023
}

static void getIstTimestamp(char *out, size_t len) {
  struct tm tm_now;
  if (isTimeSynced() && getLocalTime(&tm_now, 0)) {
    strftime(out, len, "%Y-%m-%d %H:%M:%S IST", &tm_now);
  } else {
    snprintf(out, len, "uptime+%lus", (unsigned long)(millis() / 1000UL));
  }
}

static void logMsg(uint8_t lvl, const char *tag, const char *fmt, ...) {
#if LOG_LEVEL > 0
  if (lvl > LOG_LEVEL || lvl >= 5)
    return;
  static const char *LVL_STR[] = {"OFF", "ERR", "WRN", "INF", "DBG"};
  char ts[32];
  char body[192];
  char line[256];
  getIstTimestamp(ts, sizeof(ts));

  va_list args;
  va_start(args, fmt);
  vsnprintf(body, sizeof(body), fmt, args);
  va_end(args);

  int n = snprintf(line, sizeof(line), "%s [%s] [%s] %s\n", ts, LVL_STR[lvl],
                   tag, body);
  if (n <= 0)
    return;
  size_t len = (size_t)n < sizeof(line) ? (size_t)n : sizeof(line) - 1;

  if (!g_log_mux) {
    Serial.write((const uint8_t *)line, len);
  } else if (xSemaphoreTake(g_log_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
    Serial.write((const uint8_t *)line, len);
    xSemaphoreGive(g_log_mux);
  }
#endif
}

static void writeSerialLine(const char *line) {
  bool locked = false;
  if (g_log_mux) {
    if (xSemaphoreTake(g_log_mux, pdMS_TO_TICKS(200)) != pdTRUE)
      return;
    locked = true;
  }
  Serial.println(line);
  if (locked)
    xSemaphoreGive(g_log_mux);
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
struct SystemState {
  bool armed;
  bool door_closed;
  bool breach_alarm;
  uint32_t breach_start_ms;

  bool wifi_up;
  uint32_t wifi_connected_at_ms;
  bool internet_up;
  NetAlertPhase net_phase;
  uint32_t net_phase_start_ms; // Drives synchronized millis()-based beep/blink
                               // patterns

  float temp_c;
  float hum_pct;
  bool sensor_ok;
  uint32_t sensor_fail_count;

  bool bmp_ok;
  bool bmp_has_reading;
  bool bmp_fault;
  float bmp_temp_c;
  float bmp_pressure_hpa;
  float bmp_sea_level_hpa;
  float bmp_altitude_m;
  float
      temp_delta_c; // BMP280 median - DHT22 median (NAN if either unavailable)
  uint32_t bmp_fail_count;
  BmpErr last_bmp_err;
  uint8_t bmp_chip_id;

  uint32_t dropped_events;
  uint32_t failed_posts;
  uint32_t sent_events;
  int last_reset_reason;
};

static SystemState g_state = {
    false, true, false, 0,     false, 0,     false,  NET_PHASE_NORMAL,
    0,     NAN,  NAN,   false, 0,     false, false,  false,
    NAN,   NAN,  NAN,   NAN,   NAN,   0,     BMP_OK, 0,
    0,     0,    0,     0};

static SemaphoreHandle_t g_state_mux = nullptr;
static SemaphoreHandle_t g_prefs_mux = nullptr;
static Preferences g_prefs;
static bool g_saved_armed = false; // Guarded by g_prefs_mux

struct EventItem {
  char json[EVENT_MAX_PAYLOAD];
};
static QueueHandle_t g_alert_queue = nullptr;
static QueueHandle_t g_telem_queue = nullptr;

// Single source of truth for OTA state (never fails on mutex timeout)
static std::atomic<bool> g_ota_in_progress{false};

// Reboot coordination guarded by g_state_mux (shared across httpd and
// controlTask)
enum RebootResult : uint8_t {
  REBOOT_SCHEDULED = 0,
  REBOOT_ALREADY_PENDING,
  REBOOT_BLOCKED_OTA,
};

static bool g_reboot_pending = false;
static uint32_t g_reboot_min_ms = 0;
static uint32_t g_reboot_max_ms = 0;

static inline bool isOtaInProgress() {
  return g_ota_in_progress.load(std::memory_order_acquire);
}

static inline void setOtaInProgress(bool active) {
  g_ota_in_progress.store(active, std::memory_order_release);
}

static RebootResult scheduleReboot(uint32_t min_delay_ms, uint32_t max_delay_ms,
                                   bool allow_during_ota = false) {
  RebootResult res = REBOOT_ALREADY_PENDING;
  if (!g_state_mux)
    return res;
  xSemaphoreTake(g_state_mux, portMAX_DELAY);
  if (g_reboot_pending) {
    res = REBOOT_ALREADY_PENDING;
  } else if (!allow_during_ota &&
             g_ota_in_progress.load(std::memory_order_acquire)) {
    res = REBOOT_BLOCKED_OTA;
  } else {
    uint32_t now = millis();
    g_reboot_pending = true;
    g_reboot_min_ms = now + min_delay_ms;
    g_reboot_max_ms = now + max_delay_ms;
    res = REBOOT_SCHEDULED;
  }
  xSemaphoreGive(g_state_mux);
  return res;
}

static bool shouldExecuteReboot() {
  bool due = false;
  if (g_state_mux && xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
    if (g_reboot_pending) {
      uint32_t now = millis();
      bool min_done = (int32_t)(now - g_reboot_min_ms) >= 0;
      bool max_done = (int32_t)(now - g_reboot_max_ms) >= 0;
      bool q_empty = (uxQueueMessagesWaiting(g_alert_queue) == 0);
      due = max_done || (min_done && q_empty);
    }
    xSemaphoreGive(g_state_mux);
  }
  return due;
}

#if ENABLE_OTA
static bool tryBeginOta() {
  if (!g_state_mux)
    return false;
  bool claimed = false;
  xSemaphoreTake(g_state_mux, portMAX_DELAY);
  if (!g_ota_in_progress.load(std::memory_order_acquire) && !g_reboot_pending) {
    g_ota_in_progress.store(true, std::memory_order_release);
    claimed = true;
  }
  xSemaphoreGive(g_state_mux);
  return claimed;
}
#endif

struct ChirpCommand {
  uint8_t pulses;
  uint16_t on_ms;
  uint16_t off_ms;
};
static QueueHandle_t g_chirp_queue = nullptr;

static void queueChirp(uint8_t pulses, uint16_t on_ms, uint16_t off_ms) {
  if (!g_chirp_queue)
    return;
  ChirpCommand cmd = {pulses, on_ms, off_ms};
  if (xQueueSend(g_chirp_queue, &cmd, 0) != pdTRUE) {
    LOGD("BUZZ", "Chirp queue full; dropped chirp.");
  }
}

static void flushChirpQueue() {
  if (g_chirp_queue)
    xQueueReset(g_chirp_queue);
}

static bool isNetBlinkOn(NetAlertPhase phase, uint32_t phase_start_ms) {
  uint32_t elapsed = millis() - phase_start_ms;
  if (phase == NET_PHASE_OUTAGE_ALARM) {
    return (elapsed % (OUTAGE_BEEP_ON_MS + OUTAGE_BEEP_OFF_MS)) <
           OUTAGE_BEEP_ON_MS;
  }
  if (phase == NET_PHASE_RESTORE_ALERT) {
    return (elapsed % (RESTORE_BEEP_ON_MS + RESTORE_BEEP_OFF_MS)) <
           RESTORE_BEEP_ON_MS;
  }
  return false;
}

// Lock hierarchy: g_prefs_mux -> g_state_mux. Always persists the latest live
// g_state.armed.
static void persistCurrentArmedState() {
  if (!g_prefs_mux || !g_state_mux)
    return;
  if (xSemaphoreTake(g_prefs_mux, portMAX_DELAY) != pdTRUE)
    return;
  bool latest_armed = false;
  xSemaphoreTake(g_state_mux, portMAX_DELAY);
  latest_armed = g_state.armed;
  xSemaphoreGive(g_state_mux);
  if (latest_armed != g_saved_armed) {
    if (g_prefs.putBool("armed", latest_armed) == 1) {
      g_saved_armed = latest_armed;
    } else {
      LOGE("PREFS", "Failed to persist armed state.");
    }
  }
  xSemaphoreGive(g_prefs_mux);
}

// Safe to call from any task as long as g_state_mux is NOT already held by
// caller
static void emitEvent(const char *type, const char *severity,
                      const char *data_json) {
  QueueHandle_t target =
      (strncmp(type, "telemetry.", 10) == 0) ? g_telem_queue : g_alert_queue;
  if (!target)
    return;
  EventItem item;
  int n = snprintf(
      item.json, sizeof(item.json),
      "{\"device\":\"%s\",\"type\":\"%s\",\"severity\":\"%s\",\"data\":%s}",
      DEVICE_ID, type, severity, data_json);
  if (n <= 0 || n >= (int)sizeof(item.json)) {
    LOGW("EVENT", "Payload truncated for type=%s", type);
    return;
  }

  if (xQueueSend(target, &item, 0) != pdTRUE) {
    if (g_state_mux &&
        xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
      g_state.dropped_events++;
      xSemaphoreGive(g_state_mux);
    }
    LOGW("EVENT", "Queue full; dropped type=%s", type);
  }
}

static void delayWithWdt(uint32_t total_ms, bool abort_if_offline) {
  uint32_t remaining = total_ms;
  while (remaining > 0) {
    esp_task_wdt_reset();
    if (abort_if_offline && (!WiFi.isConnected() || isOtaInProgress()))
      return;
    uint32_t slice = remaining > 500 ? 500 : remaining;
    vTaskDelay(pdMS_TO_TICKS(slice));
    remaining -= slice;
  }
  esp_task_wdt_reset();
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
    if (!_mux)
      return false;
    pinMode(_clk, OUTPUT);
    pinMode(_dio, OUTPUT);
    digitalWrite(_clk, HIGH);
    digitalWrite(_dio, HIGH);
    clear();
    return true;
  }

  void writeRaw(const uint8_t segs[4]) {
    if (!_mux || xSemaphoreTake(_mux, pdMS_TO_TICKS(150)) != pdTRUE)
      return;
    if (_has_last && _last_on && memcmp(_last_segs, segs, 4) == 0) {
      xSemaphoreGive(_mux);
      return;
    }
    start();
    writeByte(0x40);
    stop();

    start();
    writeByte(0xC0);
    for (int i = 0; i < 4; ++i)
      writeByte(segs[i]);
    stop();

    start();
    writeByte(0x88 | _brightness);
    stop();
    memcpy(_last_segs, segs, 4);
    _has_last = true;
    _last_on = true;
    xSemaphoreGive(_mux);
  }

  void clear() {
    if (!_mux || xSemaphoreTake(_mux, pdMS_TO_TICKS(150)) != pdTRUE)
      return;
    if (_has_last && !_last_on) {
      xSemaphoreGive(_mux);
      return;
    }
    start();
    writeByte(0x40);
    stop();

    start();
    writeByte(0xC0);
    for (int i = 0; i < 4; ++i)
      writeByte(0x00);
    stop();

    start();
    writeByte(0x80);
    stop();
    memset(_last_segs, 0, 4);
    _has_last = true;
    _last_on = false;
    xSemaphoreGive(_mux);
  }

  void showText(const char *text) {
    uint8_t segs[4] = {0, 0, 0, 0};
    size_t len = strlen(text);
    for (size_t i = 0; i < 4 && i < len; ++i) {
      segs[i] = charToSeg(text[i]);
    }
    writeRaw(segs);
  }

  void showTime12h(bool colon_on) {
    struct tm tm_now;
    if (!isTimeSynced() || !getLocalTime(&tm_now, 0)) {
      showText("----");
      return;
    }
    int hr = tm_now.tm_hour % 12;
    if (hr == 0)
      hr = 12;
    int mn = tm_now.tm_min;
    uint8_t segs[4] = {
        charToSeg('0' + (hr / 10)),
        charToSeg('0' + (hr % 10)),
        charToSeg('0' + (mn / 10)),
        charToSeg('0' + (mn % 10)),
    };
    if (colon_on)
      segs[1] |= 0x80;
    writeRaw(segs);
  }

  void showTemperature(float temp_c, bool sensor_ok) {
    if (!sensor_ok || isnan(temp_c)) {
      uint8_t segs[4] = {0x40, 0x40, 0x63, 0x39}; // "--°C"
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
  uint8_t _last_segs[4] = {0, 0, 0, 0};
  bool _has_last = false;
  bool _last_on = false;
  SemaphoreHandle_t _mux = nullptr;

  static void bitDelay() { delayMicroseconds(50); }

  static uint8_t charToSeg(char c) {
    switch (c) {
    case '0':
      return 0x3F;
    case '1':
      return 0x06;
    case '2':
      return 0x5B;
    case '3':
      return 0x4F;
    case '4':
      return 0x66;
    case '5':
      return 0x6D;
    case '6':
      return 0x7D;
    case '7':
      return 0x07;
    case '8':
      return 0x7F;
    case '9':
      return 0x6F;
    case '-':
      return 0x40;
    case 'C':
      return 0x39;
    case 'E':
      return 0x79;
    case 'r':
      return 0x50;
    case 'L':
      return 0x38;
    case 'o':
      return 0x5C;
    case 's':
      return 0x6D;
    case 't':
      return 0x78;
    case 'c':
      return 0x58;
    case 'n':
      return 0x54;
    case 'A':
      return 0x77;
    case ' ':
      return 0x00;
    default:
      return 0x00;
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

static TM1637Driver g_display(TM1637_CLK_PIN, TM1637_DIO_PIN,
                              DISPLAY_BRIGHTNESS);
static DHT g_dht(DHT22_PIN, DHT22);
static Adafruit_BMP280 g_bmp(&Wire);
static httpd_handle_t g_httpd = nullptr;

// ============================================================================
// 7b. BMP280 I2C DRIVER & LOCAL BARO CALIBRATION (OWNED SOLELY BY sensorTask)
// ============================================================================
static bool g_i2c_bus_ready = false;
static uint32_t g_i2c_last_recover_ms = 0;

static const char *bmpErrStr(BmpErr err) {
  switch (err) {
  case BMP_OK:
    return "OK";
  case BMP_ERR_NO_ACK:
    return "NO_ACK";
  case BMP_ERR_BAD_CHIPID:
    return "BAD_CHIPID";
  case BMP_ERR_INIT_FAIL:
    return "INIT_FAIL";
  case BMP_ERR_BAD_MODE:
    return "BAD_MODE";
  case BMP_ERR_RANGE:
    return "RANGE";
  default:
    return "UNKNOWN";
  }
}

static bool isValidBmp280ChipId(uint8_t id) {
  return (id == 0x58 || id == 0x57 || id == 0x56);
}

static float calcSeaLevelHpa(float pressure_hpa, float elevation_m) {
  return pressure_hpa / powf(1.0f - (elevation_m / 44330.0f), 5.255f);
}

static float calcAltitudeM(float pressure_hpa, float sea_level_hpa) {
  return 44330.0f * (1.0f - powf(pressure_hpa / sea_level_hpa, 0.1903f));
}

static void recoverI2CBusPins() {
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
  pinMode(I2C_SCL_PIN, OUTPUT);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(10);

  for (int i = 0; i < 9; ++i) {
    if (digitalRead(I2C_SDA_PIN) == HIGH)
      break;
    digitalWrite(I2C_SCL_PIN, LOW);
    delayMicroseconds(10);
    digitalWrite(I2C_SCL_PIN, HIGH);
    delayMicroseconds(10);
  }

  // Generate a proper I2C STOP condition (SDA rising while SCL is HIGH)
  pinMode(I2C_SDA_PIN, OUTPUT);
  digitalWrite(I2C_SDA_PIN, LOW);
  delayMicroseconds(10);
  digitalWrite(I2C_SCL_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(I2C_SDA_PIN, HIGH);
  delayMicroseconds(10);
  pinMode(I2C_SDA_PIN, INPUT_PULLUP);
}

static bool probeI2cAck(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool readI2cReg8(uint8_t addr, uint8_t reg, uint8_t &val_out) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((int)addr, 1) != 1)
    return false;
  val_out = Wire.read();
  return true;
}

static bool ensureI2CBus(bool force_recover) {
  if (g_i2c_bus_ready && !force_recover)
    return true;

  uint32_t now = millis();
  if (g_i2c_bus_ready && force_recover &&
      (now - g_i2c_last_recover_ms < I2C_BUS_RECOVER_MIN_MS)) {
    return false; // Rate-limited so a missing/faulty device doesn't thrash the
                  // bus
  }

  if (g_i2c_bus_ready) {
    Wire.end();
    vTaskDelay(pdMS_TO_TICKS(15));
  }
  recoverI2CBusPins();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  g_i2c_bus_ready = true;
  g_i2c_last_recover_ms = millis();
  return true;
}

static BmpErr initBmp280(uint8_t &chip_id_out) {
  ensureI2CBus(false);

  if (!probeI2cAck(BMP280_ADDR)) {
    if (ensureI2CBus(true)) {
      if (!probeI2cAck(BMP280_ADDR))
        return BMP_ERR_NO_ACK;
    } else {
      return BMP_ERR_NO_ACK;
    }
  }

  uint8_t chip_id = 0;
  if (!readI2cReg8(BMP280_ADDR, BMP280_REGISTER_CHIPID, chip_id)) {
    return BMP_ERR_NO_ACK;
  }
  chip_id_out = chip_id;
  if (!isValidBmp280ChipId(chip_id)) {
    return BMP_ERR_BAD_CHIPID;
  }

  if (!g_bmp.begin(BMP280_ADDR, chip_id)) {
    return BMP_ERR_INIT_FAIL;
  }

  // Low self-heating indoor profile: 2x temp, 16x press, 4x IIR, 1000ms standby
  // (avoid MODE_FORCED takeForcedMeasurement()'s unbounded status wait loop)
  g_bmp.setSampling(Adafruit_BMP280::MODE_NORMAL, Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16, Adafruit_BMP280::FILTER_X4,
                    Adafruit_BMP280::STANDBY_MS_1000);

  return BMP_OK;
}

static BmpErr readBmp280(float &temp_out, float &press_hpa_out) {
  if (!probeI2cAck(BMP280_ADDR)) {
    return BMP_ERR_NO_ACK;
  }

  uint8_t ctrl = 0;
  if (!readI2cReg8(BMP280_ADDR, BMP280_REGISTER_CONTROL, ctrl)) {
    return BMP_ERR_NO_ACK;
  }
  if ((ctrl & 0x03) != Adafruit_BMP280::MODE_NORMAL) {
    return BMP_ERR_BAD_MODE; // Sensor reset itself to sleep/forced
  }

  float t = g_bmp.readTemperature();
  float p_hpa = g_bmp.readPressure() * 0.01f;

  if (!isfinite(t) || !isfinite(p_hpa) || t < -40.0f || t > 85.0f ||
      p_hpa < 300.0f || p_hpa > 1100.0f) {
    return BMP_ERR_RANGE;
  }

  temp_out = t;
  press_hpa_out = p_hpa;
  return BMP_OK;
}

// ============================================================================
// 8. COMMAND HANDLERS & DIAGNOSTICS (SHARED BY HTTP API & SERIAL CLI)
// ============================================================================
static uint32_t stackHwmBytes(TaskHandle_t handle) {
  if (!handle)
    return 0;
  return (uint32_t)uxTaskGetStackHighWaterMark(handle) *
         (uint32_t)sizeof(StackType_t);
}

static void formatStatusJson(char *out, size_t len) {
  if (!out || len == 0)
    return;
  SystemState s;
  if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(200)) == pdTRUE) {
    s = g_state;
    xSemaphoreGive(g_state_mux);
  } else {
    snprintf(out, len, "{\"ok\":false,\"error\":\"state_lock_timeout\"}");
    return;
  }

  char temp_str[12], hum_str[12];
  if (s.sensor_ok && !isnan(s.temp_c))
    snprintf(temp_str, sizeof(temp_str), "%.1f", s.temp_c);
  else
    strcpy(temp_str, "null");
  if (s.sensor_ok && !isnan(s.hum_pct))
    snprintf(hum_str, sizeof(hum_str), "%.1f", s.hum_pct);
  else
    strcpy(hum_str, "null");

  char bmp_temp_str[12], bmp_p_str[12], bmp_slp_str[12], bmp_alt_str[12],
      delta_str[12];
  if (s.bmp_has_reading && !s.bmp_fault) {
    snprintf(bmp_temp_str, sizeof(bmp_temp_str), "%.1f", s.bmp_temp_c);
    snprintf(bmp_p_str, sizeof(bmp_p_str), "%.1f", s.bmp_pressure_hpa);
    snprintf(bmp_slp_str, sizeof(bmp_slp_str), "%.1f", s.bmp_sea_level_hpa);
    snprintf(bmp_alt_str, sizeof(bmp_alt_str), "%.1f", s.bmp_altitude_m);
    if (isfinite(s.temp_delta_c)) {
      snprintf(delta_str, sizeof(delta_str), "%.1f", s.temp_delta_c);
    } else {
      strcpy(delta_str, "null");
    }
  } else {
    strcpy(bmp_temp_str, "null");
    strcpy(bmp_p_str, "null");
    strcpy(bmp_slp_str, "null");
    strcpy(bmp_alt_str, "null");
    strcpy(delta_str, "null");
  }

  int written = snprintf(
      out, len,
      "{\"ok\":true,\"device\":\"%s\",\"version\":\"%s\",\"armed\":%s,\"door\":"
      "\"%s\",\"alarm\":%s,"
      "\"wifi\":%s,\"internet\":%s,\"rssi\":%d,"
      "\"temp_c\":%s,\"humidity_pct\":%s,\"sensor_ok\":%s,"
      "\"bmp_ok\":%s,\"bmp_chip_id\":\"0x%02X\",\"bmp_fail_count\":%lu,\"bmp_"
      "err\":\"%s\","
      "\"bmp_temp_c\":%s,\"temp_delta_c\":%s,"
      "\"pressure_hpa\":%s,\"sea_level_hpa\":%s,\"altitude_m\":%s,"
      "\"baro_ref\":\"%s\",\"baro_ref_elev_m\":%.1f,"
      "\"ota_active\":%s,"
      "\"reset_reason\":%d,\"uptime_s\":%lu,"
      "\"free_heap\":%lu,\"min_free_heap\":%lu,"
      "\"sent\":%lu,\"failed_posts\":%lu,\"dropped\":%lu,"
      "\"alert_q\":%u,\"telem_q\":%u,"
      "\"stack_hwm_b\":{\"door\":%lu,\"buzzer\":%lu,\"sensor\":%lu,"
      "\"display\":%lu,\"net_wdt\":%lu,\"telemetry\":%lu,\"control\":%lu}}",
      DEVICE_ID, PROGRAM_VERSION, s.armed ? "true" : "false",
      s.door_closed ? "CLOSED" : "OPEN", s.breach_alarm ? "true" : "false",
      s.wifi_up ? "true" : "false", s.internet_up ? "true" : "false",
      s.wifi_up ? WiFi.RSSI() : 0, temp_str, hum_str,
      s.sensor_ok ? "true" : "false",
      (!s.bmp_fault && s.bmp_has_reading) ? "true" : "false",
      (unsigned)s.bmp_chip_id, (unsigned long)s.bmp_fail_count,
      bmpErrStr(s.last_bmp_err), bmp_temp_str, delta_str, bmp_p_str,
      bmp_slp_str, bmp_alt_str, BMP280_REF_NAME, BMP280_REF_ELEVATION_M,
      isOtaInProgress() ? "true" : "false", s.last_reset_reason,
      (unsigned long)(millis() / 1000UL), (unsigned long)ESP.getFreeHeap(),
      (unsigned long)ESP.getMinFreeHeap(), (unsigned long)s.sent_events,
      (unsigned long)s.failed_posts, (unsigned long)s.dropped_events,
      (unsigned)uxQueueMessagesWaiting(g_alert_queue),
      (unsigned)uxQueueMessagesWaiting(g_telem_queue),
      (unsigned long)stackHwmBytes(g_task_door),
      (unsigned long)stackHwmBytes(g_task_buzzer),
      (unsigned long)stackHwmBytes(g_task_sensor),
      (unsigned long)stackHwmBytes(g_task_display),
      (unsigned long)stackHwmBytes(g_task_net_wdt),
      (unsigned long)stackHwmBytes(g_task_telemetry),
      (unsigned long)stackHwmBytes(g_task_control));
  if (written < 0 || (size_t)written >= len) {
    snprintf(out, len,
             "{\"ok\":false,\"error\":\"status_response_too_large\"}");
  }
}

static void executeCommand(const char *raw_cmd, char *resp_out,
                           size_t resp_len) {
  if (strcasecmp(raw_cmd, "arm") == 0) {
    if (isOtaInProgress()) {
      snprintf(resp_out, resp_len,
               "{\"ok\":false,\"error\":\"ota_in_progress\"}");
      return;
    }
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

    if (trigger_breach)
      flushChirpQueue();
    else
      queueChirp(2, ARM_CHIRP_ON_MS, ARM_CHIRP_GAP_MS);
    persistCurrentArmedState();
    LOGI("CMD", "ARMED (door=%s, breach=%d)", closed ? "CLOSED" : "OPEN",
         trigger_breach);

    char data[64];
    snprintf(data, sizeof(data), "{\"door\":\"%s\",\"breach\":%s}",
             closed ? "CLOSED" : "OPEN", trigger_breach ? "true" : "false");
    emitEvent("door.armed", trigger_breach ? "warn" : "info", data);
    formatStatusJson(resp_out, resp_len);
  } else if (strcasecmp(raw_cmd, "disarm") == 0) {
    if (isOtaInProgress()) {
      snprintf(resp_out, resp_len,
               "{\"ok\":false,\"error\":\"ota_in_progress\"}");
      return;
    }
    bool was_alarm = false;
    bool closed = true;
    xSemaphoreTake(g_state_mux, portMAX_DELAY);
    was_alarm = g_state.breach_alarm;
    g_state.armed = false;
    g_state.breach_alarm = false;
    closed = g_state.door_closed;
    xSemaphoreGive(g_state_mux);

    queueChirp(1, DISARM_CHIRP_ON_MS, 0);
    persistCurrentArmedState();
    LOGI("CMD", "DISARMED (was_alarm=%d, door=%s)", was_alarm,
         closed ? "CLOSED" : "OPEN");

    char data[64];
    snprintf(data, sizeof(data), "{\"was_alarm\":%s,\"door\":\"%s\"}",
             was_alarm ? "true" : "false", closed ? "CLOSED" : "OPEN");
    emitEvent("door.disarmed", "info", data);
    formatStatusJson(resp_out, resp_len);
  } else if (strcasecmp(raw_cmd, "silence") == 0) {
    bool armed = false;
    bool closed = true;
    xSemaphoreTake(g_state_mux, portMAX_DELAY);
    g_state.breach_alarm = false;
    armed = g_state.armed;
    closed = g_state.door_closed;
    xSemaphoreGive(g_state_mux);

    LOGI("CMD", "SILENCE (armed=%d, door=%s)", armed,
         closed ? "CLOSED" : "OPEN");

    char data[64];
    snprintf(data, sizeof(data), "{\"armed\":%s,\"door\":\"%s\"}",
             armed ? "true" : "false", closed ? "CLOSED" : "OPEN");
    emitEvent("door.silenced", "info", data);
    formatStatusJson(resp_out, resp_len);
  } else if (strcasecmp(raw_cmd, "status") == 0 ||
             strcasecmp(raw_cmd, "diag") == 0) {
    formatStatusJson(resp_out, resp_len);
  } else if (strcasecmp(raw_cmd, "reboot") == 0) {
    RebootResult r = scheduleReboot(500, 2000, false);
    if (r == REBOOT_SCHEDULED) {
      LOGW("CMD", "Manual reboot scheduled.");
      char data[96];
      snprintf(data, sizeof(data),
               "{\"reason\":\"manual_cmd\",\"version\":\"%s\"}",
               PROGRAM_VERSION);
      emitEvent("system.reboot", "warn", data);
      snprintf(resp_out, resp_len, "{\"ok\":true,\"action\":\"rebooting\"}");
    } else if (r == REBOOT_BLOCKED_OTA) {
      LOGW("CMD", "Manual reboot blocked: OTA in progress.");
      snprintf(resp_out, resp_len,
               "{\"ok\":false,\"error\":\"ota_in_progress\"}");
    } else {
      snprintf(resp_out, resp_len,
               "{\"ok\":true,\"action\":\"reboot_already_scheduled\"}");
    }
  } else {
    snprintf(resp_out, resp_len,
             "{\"ok\":false,\"error\":\"unknown_command\"}");
  }
}

static bool constantTimeStrEq(const char *a, const char *b) {
  size_t la = strlen(a);
  size_t lb = strlen(b);
  size_t max_len = la > lb ? la : lb;
  uint8_t diff = (uint8_t)(la ^ lb);
  for (size_t i = 0; i < max_len; ++i) {
    uint8_t ca = (i < la) ? (uint8_t)a[i] : 0;
    uint8_t cb = (i < lb) ? (uint8_t)b[i] : 0;
    diff |= (uint8_t)(ca ^ cb);
  }
  return diff == 0;
}

static bool isAuthorizedHttpReq(httpd_req_t *req) {
  if (!REQUIRE_HTTP_AUTH)
    return true;
  size_t hdr_len = httpd_req_get_hdr_value_len(req, "Authorization");
  if (hdr_len == 0 || hdr_len >= 160)
    return false;
  char hdr[160];
  if (httpd_req_get_hdr_value_str(req, "Authorization", hdr, sizeof(hdr)) !=
      ESP_OK)
    return false;
  char expected[160];
  snprintf(expected, sizeof(expected), "Bearer %s", LOGGER_TOKEN);
  return constantTimeStrEq(hdr, expected);
}

static esp_err_t sendJsonResp(httpd_req_t *req, const char *status,
                              const char *json, bool close_conn = false) {
  httpd_resp_set_status(req, status);
  httpd_resp_set_type(req, "application/json");
  if (close_conn) {
    httpd_resp_set_hdr(req, "Connection", "close");
  }
  return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t httpHealthHandler(httpd_req_t *req) {
  return sendJsonResp(req, "200 OK", "{\"ok\":true}");
}

static esp_err_t httpStatusHandler(httpd_req_t *req) {
  char buf[1024];
  formatStatusJson(buf, sizeof(buf));
  return sendJsonResp(req, "200 OK", buf);
}

static esp_err_t httpMutateCmd(httpd_req_t *req, const char *cmd) {
  if (!isAuthorizedHttpReq(req)) {
    return sendJsonResp(req, "401 Unauthorized",
                        "{\"ok\":false,\"error\":\"unauthorized\"}", true);
  }
  char buf[1024];
  executeCommand(cmd, buf, sizeof(buf));
  const char *status = (strstr(buf, "\"ota_in_progress\"") != nullptr)
                           ? "409 Conflict"
                           : "200 OK";
  return sendJsonResp(req, status, buf, true);
}

static esp_err_t httpArmHandler(httpd_req_t *req) {
  return httpMutateCmd(req, "arm");
}
static esp_err_t httpDisarmHandler(httpd_req_t *req) {
  return httpMutateCmd(req, "disarm");
}
static esp_err_t httpSilenceHandler(httpd_req_t *req) {
  return httpMutateCmd(req, "silence");
}
static esp_err_t httpRebootHandler(httpd_req_t *req) {
  return httpMutateCmd(req, "reboot");
}

#if ENABLE_OTA
static esp_err_t httpUpdateHandler(httpd_req_t *req) {
  // 1. Authenticate BEFORE reading any body bytes or touching flash
  if (!isAuthorizedHttpReq(req)) {
    return sendJsonResp(req, "401 Unauthorized",
                        "{\"ok\":false,\"error\":\"unauthorized\"}", true);
  }

  // 2. Expect raw binary body (curl --data-binary @firmware.bin)
  char ctype[64] = "";
  if (httpd_req_get_hdr_value_len(req, "Content-Type") > 0) {
    httpd_req_get_hdr_value_str(req, "Content-Type", ctype, sizeof(ctype));
    if (strncasecmp(ctype, "multipart/", 10) == 0) {
      return sendJsonResp(req, "415 Unsupported Media Type",
                          "{\"ok\":false,\"error\":\"use_raw_binary_body\"}",
                          true);
    }
  }

  if (req->content_len <= 0) {
    return sendJsonResp(req, "400 Bad Request",
                        "{\"ok\":false,\"error\":\"missing_or_empty_body\"}",
                        true);
  }
  size_t total_len = (size_t)req->content_len;
  if (total_len > ESP.getFreeSketchSpace()) {
    return sendJsonResp(req, "413 Payload Too Large",
                        "{\"ok\":false,\"error\":\"firmware_too_large\"}",
                        true);
  }

  // 3. Atomically claim OTA slot under g_state_mux
  if (!tryBeginOta()) {
    return sendJsonResp(req, "409 Conflict",
                        "{\"ok\":false,\"error\":\"ota_busy\"}", true);
  }
  // Silence any active outage/restore buzzer immediately during OTA
  xSemaphoreTake(g_state_mux, portMAX_DELAY);
  g_state.net_phase = NET_PHASE_NORMAL;
  xSemaphoreGive(g_state_mux);
  vTaskDelay(pdMS_TO_TICKS(
      50)); // Let sensor/telemetry/display settle out of active ops

  LOGI("OTA", "Update started (%lu bytes).", (unsigned long)total_len);
  if (!Update.begin(total_len, U_FLASH)) {
    char resp[128];
    snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"%s\"}",
             Update.errorString());
    LOGE("OTA", "Update.begin failed: %s", Update.errorString());
    setOtaInProgress(false);
    emitEvent("system.ota_failed", "warn", "{\"reason\":\"begin_error\"}");
    return sendJsonResp(req, "500 Internal Server Error", resp, true);
  }

  uint8_t *buf = (uint8_t *)malloc(OTA_CHUNK_SIZE);
  if (!buf) {
    Update.abort();
    setOtaInProgress(false);
    emitEvent("system.ota_failed", "warn", "{\"reason\":\"oom\"}");
    return sendJsonResp(req, "500 Internal Server Error",
                        "{\"ok\":false,\"error\":\"out_of_memory\"}", true);
  }

  // 4. Stream body with socket recv timeout (5s) + total elapsed cap (90s)
  uint32_t start_ms = millis();
  size_t remaining = total_len;
  size_t total_written = 0;

  while (remaining > 0) {
    if ((uint32_t)(millis() - start_ms) > OTA_TIMEOUT_MS) {
      LOGW("OTA", "Upload exceeded %lums; aborting.",
           (unsigned long)OTA_TIMEOUT_MS);
      free(buf);
      Update.abort();
      setOtaInProgress(false);
      emitEvent("system.ota_failed", "warn", "{\"reason\":\"timeout\"}");
      return sendJsonResp(req, "408 Request Timeout",
                          "{\"ok\":false,\"error\":\"upload_timeout\"}", true);
    }

    size_t want = remaining < OTA_CHUNK_SIZE ? remaining : OTA_CHUNK_SIZE;
    int received = httpd_req_recv(req, (char *)buf, want);
    if (received == HTTPD_SOCK_ERR_TIMEOUT) {
      LOGW("OTA", "Socket recv timed out at %lu/%lu bytes; aborting.",
           (unsigned long)total_written, (unsigned long)total_len);
      free(buf);
      Update.abort();
      setOtaInProgress(false);
      emitEvent("system.ota_failed", "warn", "{\"reason\":\"recv_timeout\"}");
      return sendJsonResp(req, "408 Request Timeout",
                          "{\"ok\":false,\"error\":\"recv_timeout\"}", true);
    }
    if (received <= 0) {
      LOGW("OTA", "Socket recv failed (%d) at %lu/%lu bytes; aborting.",
           received, (unsigned long)total_written, (unsigned long)total_len);
      free(buf);
      Update.abort();
      setOtaInProgress(false);
      emitEvent("system.ota_failed", "warn", "{\"reason\":\"recv_error\"}");
      return sendJsonResp(req, "400 Bad Request",
                          "{\"ok\":false,\"error\":\"recv_error\"}", true);
    }

    size_t written = Update.write(buf, (size_t)received);
    if (written != (size_t)received) {
      char resp[128];
      snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"%s\"}",
               Update.errorString());
      LOGE("OTA", "Update.write failed at %lu bytes: %s",
           (unsigned long)total_written, Update.errorString());
      free(buf);
      Update.abort();
      setOtaInProgress(false);
      emitEvent("system.ota_failed", "warn", "{\"reason\":\"write_error\"}");
      return sendJsonResp(req, "500 Internal Server Error", resp, true);
    }

    remaining -= (size_t)received;
    total_written += written;
  }

  free(buf);

  // 5. Finalize image & commit reboot BEFORE sending response
  if (!Update.end(true)) {
    char resp[128];
    snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"%s\"}",
             Update.errorString());
    LOGE("OTA", "Update.end failed: %s", Update.errorString());
    Update.abort();
    setOtaInProgress(false);
    emitEvent("system.ota_failed", "warn", "{\"reason\":\"end_error\"}");
    return sendJsonResp(req, "500 Internal Server Error", resp, true);
  }

  scheduleReboot(500, 1000, true); // Guaranteed under portMAX_DELAY; keep
                                   // ota_in_progress=true until restart
  LOGI("OTA", "Update complete (%lu bytes). Reboot scheduled.",
       (unsigned long)total_written);

  char resp[128];
  snprintf(resp, sizeof(resp),
           "{\"ok\":true,\"bytes\":%lu,\"action\":\"rebooting\"}",
           (unsigned long)total_written);
  return sendJsonResp(req, "200 OK", resp, true);
}
#endif

static void startHttpServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.server_port = 80;
  cfg.task_priority = 2;
  cfg.stack_size = 8192;
  cfg.core_id = 0;
  cfg.max_uri_handlers = 8;
  cfg.recv_wait_timeout = HTTPD_IO_TIMEOUT_SEC;
  cfg.send_wait_timeout = HTTPD_IO_TIMEOUT_SEC;
  cfg.lru_purge_enable = true;

  esp_err_t err = httpd_start(&g_httpd, &cfg);
  if (err != ESP_OK) {
    LOGE("HTTPD", "httpd_start failed: %s", esp_err_to_name(err));
    g_httpd = nullptr;
    return;
  }

  const httpd_uri_t uri_health = {"/health", HTTP_GET, httpHealthHandler,
                                  nullptr};
  const httpd_uri_t uri_status = {"/status", HTTP_GET, httpStatusHandler,
                                  nullptr};
  const httpd_uri_t uri_arm = {"/arm", HTTP_POST, httpArmHandler, nullptr};
  const httpd_uri_t uri_disarm = {"/disarm", HTTP_POST, httpDisarmHandler,
                                  nullptr};
  const httpd_uri_t uri_silence = {"/silence", HTTP_POST, httpSilenceHandler,
                                   nullptr};
  const httpd_uri_t uri_reboot = {"/reboot", HTTP_POST, httpRebootHandler,
                                  nullptr};
  httpd_register_uri_handler(g_httpd, &uri_health);
  httpd_register_uri_handler(g_httpd, &uri_status);
  httpd_register_uri_handler(g_httpd, &uri_arm);
  httpd_register_uri_handler(g_httpd, &uri_disarm);
  httpd_register_uri_handler(g_httpd, &uri_silence);
  httpd_register_uri_handler(g_httpd, &uri_reboot);
#if ENABLE_OTA
  const httpd_uri_t uri_update = {"/update", HTTP_POST, httpUpdateHandler,
                                  nullptr};
  httpd_register_uri_handler(g_httpd, &uri_update);
#endif
  LOGI("HTTPD", "esp_http_server started on port 80 (recv_timeout=%lus).",
       (unsigned long)HTTPD_IO_TIMEOUT_SEC);
}

// ============================================================================
// 9. FREERTOS TASKS
// ============================================================================

// --- TASK A: Door Reed Switch (Debounced Polling on Core 1) ---
static void doorTask(void *) {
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
    if ((millis() - last_change_ms >= DEBOUNCE_MS) &&
        (raw_closed != stable_closed)) {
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
        flushChirpQueue();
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
static bool delayChirpSliced(uint32_t dur_ms) {
  uint32_t remaining = dur_ms;
  while (remaining > 0) {
    esp_task_wdt_reset();
    bool abort_chirp = false;
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
      abort_chirp = g_state.breach_alarm ||
                    (!isOtaInProgress() &&
                     (g_state.net_phase == NET_PHASE_OUTAGE_ALARM ||
                      g_state.net_phase == NET_PHASE_RESTORE_ALERT));
      xSemaphoreGive(g_state_mux);
    }
    if (abort_chirp)
      return false;
    uint32_t slice = remaining > 25 ? 25 : remaining;
    vTaskDelay(pdMS_TO_TICKS(slice));
    remaining -= slice;
  }
  return true;
}

static void buzzerTask(void *) {
  esp_task_wdt_add(nullptr);
  for (;;) {
    esp_task_wdt_reset();

    bool breach = false;
    uint32_t breach_start = 0;
    NetAlertPhase nphase = NET_PHASE_NORMAL;
    uint32_t nphase_start = 0;

    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      breach = g_state.breach_alarm;
      breach_start = g_state.breach_start_ms;
      nphase = g_state.net_phase;
      nphase_start = g_state.net_phase_start_ms;
      xSemaphoreGive(g_state_mux);
    }

    // Priority 1: Armed Breach Alarm
    if (breach) {
      if (millis() - breach_start >= ALARM_MAX_MS) {
        // Re-check under lock so a fresh re-breach is never cancelled
        bool timed_out = false;
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
          if (g_state.breach_alarm &&
              (millis() - g_state.breach_start_ms >= ALARM_MAX_MS)) {
            g_state.breach_alarm = false;
            timed_out = true;
          }
          xSemaphoreGive(g_state_mux);
        }
        if (timed_out) {
          digitalWrite(BUZZER_PIN, LOW);
          LOGW("ALARM",
               "Alarm max timeout (%lus) reached; silencing (still ARMED).",
               (unsigned long)(ALARM_MAX_MS / 1000UL));
          emitEvent("door.alarm_timeout", "warn", "{\"armed\":true}");
        }
        continue;
      }
      digitalWrite(BUZZER_PIN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(ALARM_ON_MS));
      digitalWrite(BUZZER_PIN, LOW);
      vTaskDelay(pdMS_TO_TICKS(ALARM_OFF_MS));
      continue;
    }

    // Priority 2: Network Outage / Restore beep (millis()-driven, silenced
    // during OTA)
    if (!isOtaInProgress() && (nphase == NET_PHASE_OUTAGE_ALARM ||
                               nphase == NET_PHASE_RESTORE_ALERT)) {
      digitalWrite(BUZZER_PIN, isNetBlinkOn(nphase, nphase_start) ? HIGH : LOW);
      vTaskDelay(pdMS_TO_TICKS(25));
      continue;
    }

    // Priority 3: Short confirmation / door chirps (sliced for instant breach
    // preemption)
    ChirpCommand cmd;
    if (xQueueReceive(g_chirp_queue, &cmd, pdMS_TO_TICKS(40)) == pdTRUE) {
      for (uint8_t i = 0; i < cmd.pulses; ++i) {
        digitalWrite(BUZZER_PIN, HIGH);
        bool ok = delayChirpSliced(cmd.on_ms);
        digitalWrite(BUZZER_PIN, LOW);
        if (!ok)
          break;
        if (i + 1 < cmd.pulses && cmd.off_ms > 0) {
          if (!delayChirpSliced(cmd.off_ms))
            break;
        }
      }
    } else {
      digitalWrite(BUZZER_PIN, LOW);
    }
  }
}

// --- TASK C: DHT22 + BMP280 Polling + Median Smoothing + Fault Recovery (Core
// 1) ---
static float calcMedian(const float *arr, size_t count) {
  float tmp[MEDIAN_WINDOW];
  for (size_t i = 0; i < count; ++i)
    tmp[i] = arr[i];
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

static void sensorTask(void *) {
  esp_task_wdt_add(nullptr);
  g_dht.begin();

  // DHT22 rolling state
  float t_win[MEDIAN_WINDOW] = {0};
  float h_win[MEDIAN_WINDOW] = {0};
  size_t win_idx = 0, win_count = 0;
  uint32_t consec_fails = 0;
  bool fault_reported = false;
  uint32_t last_dht_report_ms = 0;
  bool dht_has_valid = false;
  float dht_med_t_last = NAN;
  float dht_med_h_last = NAN;

  // BMP280 rolling state (sole owner of Wire & g_bmp; no contention with
  // TM1637)
  float bmp_t_win[MEDIAN_WINDOW] = {0};
  float bmp_p_win[MEDIAN_WINDOW] = {0};
  size_t bmp_idx = 0, bmp_count = 0;
  bool bmp_ready = false;
  uint8_t bmp_chip_id = 0;
  uint32_t bmp_consec_fails = 0;
  bool bmp_fault_reported = false;
  uint32_t last_bmp_report_ms = 0;

  delayWithWdt(2500, false); // Allow DHT22 extra stabilization time after boot

  for (;;) {
    esp_task_wdt_reset();
    if (isOtaInProgress()) {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    // 1. Poll DHT22 (GPIO 4 — never holds g_state_mux)
    float raw_t = g_dht.readTemperature();
    float raw_h = g_dht.readHumidity();

    bool dht_ok_now = !isnan(raw_t) && !isnan(raw_h) && raw_t >= -40.0f &&
                      raw_t <= 80.0f && raw_h >= 0.0f && raw_h <= 100.0f;
    bool dht_just_recovered = false;
    bool dht_just_faulted = false;

    if (dht_ok_now) {
      consec_fails = 0;
      if (fault_reported) {
        fault_reported = false;
        dht_just_recovered = true;
      }
      t_win[win_idx] = raw_t;
      h_win[win_idx] = raw_h;
      win_idx = (win_idx + 1) % MEDIAN_WINDOW;
      if (win_count < MEDIAN_WINDOW)
        win_count++;

      dht_med_t_last = calcMedian(t_win, win_count);
      dht_med_h_last = calcMedian(h_win, win_count);
      dht_has_valid = true;
    } else {
      consec_fails++;
      if (consec_fails == DHT_FAIL_ALERT_THRESHOLD && !fault_reported) {
        fault_reported = true;
        dht_just_faulted = true;
        g_dht.begin();
      } else if (consec_fails > 0 && consec_fails % 24 == 0) {
        g_dht.begin();
      }
    }

    esp_task_wdt_reset();
    if (isOtaInProgress()) {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    // 2. Poll BMP280 (I2C 0x76 on SDA=21/SCL=22 — never holds g_state_mux)
    BmpErr bmp_err = BMP_ERR_NO_ACK;
    float bmp_raw_t = NAN;
    float bmp_raw_p = NAN;
    uint8_t seen_chip_id = bmp_chip_id;
    bool bmp_inited_now = false;

    if (!bmp_ready) {
      BmpErr init_err = initBmp280(seen_chip_id);
      if (init_err == BMP_OK) {
        bmp_ready = true;
        bmp_chip_id = seen_chip_id;
        bmp_inited_now = true;
        bmp_err = readBmp280(bmp_raw_t, bmp_raw_p);
        if (bmp_err == BMP_ERR_NO_ACK || bmp_err == BMP_ERR_BAD_MODE) {
          bmp_ready = false;
        }
      } else {
        bmp_err = init_err;
      }
    } else {
      bmp_err = readBmp280(bmp_raw_t, bmp_raw_p);
      if (bmp_err == BMP_ERR_NO_ACK || bmp_err == BMP_ERR_BAD_MODE) {
        bmp_ready = false;
      }
    }

    if (bmp_inited_now) {
      LOGI("BMP280", "Initialized at 0x%02X (chip_id=0x%02X, ref=%s %.1fm).",
           BMP280_ADDR, (unsigned)bmp_chip_id, BMP280_REF_NAME,
           BMP280_REF_ELEVATION_M);
    }

    bool bmp_ok_now = (bmp_err == BMP_OK);
    bool bmp_just_recovered = false;
    bool bmp_just_faulted = false;
    float bmp_med_t = NAN;
    float bmp_med_p_hpa = NAN;
    float bmp_slp_hpa = NAN;
    float bmp_alt_m = NAN;
    float temp_delta_c = NAN;

    if (bmp_ok_now) {
      bmp_consec_fails = 0;
      if (bmp_fault_reported) {
        bmp_fault_reported = false;
        bmp_just_recovered = true;
      }

      bmp_t_win[bmp_idx] = bmp_raw_t;
      bmp_p_win[bmp_idx] = bmp_raw_p;
      bmp_idx = (bmp_idx + 1) % MEDIAN_WINDOW;
      if (bmp_count < MEDIAN_WINDOW)
        bmp_count++;

      bmp_med_t = calcMedian(bmp_t_win, bmp_count);
      bmp_med_p_hpa = calcMedian(bmp_p_win, bmp_count);
      bmp_slp_hpa = calcSeaLevelHpa(bmp_med_p_hpa, BMP280_REF_ELEVATION_M);
      bmp_alt_m = calcAltitudeM(bmp_med_p_hpa, BMP280_REF_SEA_LEVEL_HPA);
      if (dht_has_valid && !fault_reported && isfinite(dht_med_t_last)) {
        temp_delta_c = bmp_med_t - dht_med_t_last;
      }
    } else {
      bmp_consec_fails++;
      if (bmp_consec_fails == BMP_FAIL_ALERT_THRESHOLD && !bmp_fault_reported) {
        bmp_fault_reported = true;
        bmp_just_faulted = true;
      }
    }

    // 3. Emit fault/recovery alerts (outside all mutexes)
    if (dht_just_recovered) {
      LOGI("DHT22", "Sensor recovered.");
      emitEvent("sensor.recovered", "info", "{\"sensor\":\"dht22\"}");
    } else if (dht_just_faulted) {
      LOGE("DHT22",
           "Hardware read fault (%lu consecutive failures). Re-initializing.",
           (unsigned long)consec_fails);
      emitEvent("sensor.fault", "error", "{\"sensor\":\"dht22\"}");
    }

    if (bmp_just_recovered) {
      LOGI("BMP280", "Sensor recovered.");
      emitEvent("sensor.recovered", "info", "{\"sensor\":\"bmp280\"}");
    } else if (bmp_just_faulted) {
      LOGE("BMP280", "Fault (%s, chip_id=0x%02X) after %lu consecutive fails.",
           bmpErrStr(bmp_err), (unsigned)seen_chip_id,
           (unsigned long)bmp_consec_fails);
      char fdata[96];
      snprintf(
          fdata, sizeof(fdata),
          "{\"sensor\":\"bmp280\",\"reason\":\"%s\",\"chip_id\":\"0x%02X\"}",
          bmpErrStr(bmp_err), (unsigned)seen_chip_id);
      emitEvent("sensor.fault", "error", fdata);
    } else if (!bmp_ok_now) {
      if (bmp_err == BMP_ERR_BAD_CHIPID && bmp_consec_fails == 1) {
        LOGW("BMP280",
             "Unexpected chip_id=0x%02X at 0x%02X (expected 0x56/0x57/0x58; "
             "0x60=BME280).",
             (unsigned)seen_chip_id, BMP280_ADDR);
      } else {
        LOGD("BMP280", "Read failed (%s) count=%lu", bmpErrStr(bmp_err),
             (unsigned long)bmp_consec_fails);
      }
    }

    // 4. Snapshot both sensors into g_state atomically (DHT22 remains display
    // source)
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (dht_ok_now) {
        g_state.temp_c = dht_med_t_last;
        g_state.hum_pct = dht_med_h_last;
        g_state.sensor_ok = true;
        g_state.sensor_fail_count = 0;
      } else {
        g_state.sensor_fail_count = consec_fails;
        if (consec_fails >= DHT_FAIL_ALERT_THRESHOLD)
          g_state.sensor_ok = false;
      }

      if (bmp_ok_now) {
        g_state.bmp_ok = true;
        g_state.bmp_has_reading = true;
        g_state.bmp_fault = false;
        g_state.bmp_temp_c = bmp_med_t;
        g_state.bmp_pressure_hpa = bmp_med_p_hpa;
        g_state.bmp_sea_level_hpa = bmp_slp_hpa;
        g_state.bmp_altitude_m = bmp_alt_m;
        g_state.temp_delta_c = temp_delta_c;
        g_state.bmp_fail_count = 0;
        g_state.last_bmp_err = BMP_OK;
        g_state.bmp_chip_id = bmp_chip_id;
      } else {
        g_state.bmp_ok = false;
        g_state.bmp_fail_count = bmp_consec_fails;
        g_state.last_bmp_err = bmp_err;
        g_state.bmp_chip_id = seen_chip_id;
        if (bmp_consec_fails >= BMP_FAIL_ALERT_THRESHOLD) {
          g_state.bmp_fault = true;
          g_state.temp_delta_c = NAN;
        }
      }
      xSemaphoreGive(g_state_mux);
    }

    // 5. Emit separate telemetry streams (telemetry.dht22 & telemetry.bmp280)
    bool wifi_ready = (WiFi.status() == WL_CONNECTED) &&
                      (WiFi.localIP() != IPAddress(0, 0, 0, 0));
    if (wifi_ready) {
      uint32_t now = millis();
      int rssi_now = WiFi.RSSI();

      if (dht_ok_now && (now - last_dht_report_ms >= SENSOR_REPORT_MS)) {
        last_dht_report_ms = now;
        char data[96];
        snprintf(data, sizeof(data),
                 "{\"temp_c\":%.1f,\"humidity_pct\":%.1f,\"rssi\":%d}",
                 dht_med_t_last, dht_med_h_last, rssi_now);
        emitEvent("telemetry.dht22", "info", data);
        LOGD("DHT22", "Temp=%.1fC Hum=%.1f%%", dht_med_t_last, dht_med_h_last);
      }

      if (bmp_ok_now && (now - last_bmp_report_ms >= SENSOR_REPORT_MS)) {
        last_bmp_report_ms = now;
        char dht_t_str[12], delta_str[12];
        if (isfinite(temp_delta_c)) {
          snprintf(dht_t_str, sizeof(dht_t_str), "%.1f", dht_med_t_last);
          snprintf(delta_str, sizeof(delta_str), "%.1f", temp_delta_c);
        } else {
          strcpy(dht_t_str, "null");
          strcpy(delta_str, "null");
        }
        char bdata[192];
        snprintf(
            bdata, sizeof(bdata),
            "{\"temp_c\":%.1f,\"pressure_hpa\":%.1f,\"sea_level_hpa\":%.1f,"
            "\"altitude_m\":%.1f,\"ref\":\"%s\",\"dht_temp_c\":%s,"
            "\"temp_delta_c\":%s,\"rssi\":%d}",
            bmp_med_t, bmp_med_p_hpa, bmp_slp_hpa, bmp_alt_m, BMP280_REF_NAME,
            dht_t_str, delta_str, rssi_now);
        emitEvent("telemetry.bmp280", "info", bdata);

        if (isfinite(temp_delta_c)) {
          if (fabsf(temp_delta_c) >= TEMP_DIFF_WARN_C) {
            LOGW("CMP",
                 "Temp drift: DHT22=%.1fC | BMP280=%.1fC | delta=%+.1fC | "
                 "P=%.1fhPa SLP=%.1fhPa (%s %.0fm)",
                 dht_med_t_last, bmp_med_t, temp_delta_c, bmp_med_p_hpa,
                 bmp_slp_hpa, BMP280_REF_NAME, BMP280_REF_ELEVATION_M);
          } else {
            LOGI("CMP",
                 "Temp compare: DHT22=%.1fC | BMP280=%.1fC | delta=%+.1fC | "
                 "P=%.1fhPa SLP=%.1fhPa (%s %.0fm)",
                 dht_med_t_last, bmp_med_t, temp_delta_c, bmp_med_p_hpa,
                 bmp_slp_hpa, BMP280_REF_NAME, BMP280_REF_ELEVATION_M);
          }
        } else {
          LOGI("BMP280",
               "Queued telemetry.bmp280 T=%.1fC P=%.1fhPa SLP=%.1fhPa "
               "Alt=%.1fm (%s)",
               bmp_med_t, bmp_med_p_hpa, bmp_slp_hpa, bmp_alt_m,
               BMP280_REF_NAME);
        }
      }
    }

    delayWithWdt(SENSOR_POLL_MS, false);
  }
}

// --- TASK D: TM1637 Display Cycle (Core 1) ---
static void displayTask(void *) {
  esp_task_wdt_add(nullptr);
  bool ota_drawn = false;
  for (;;) {
    esp_task_wdt_reset();

    if (isOtaInProgress()) {
      if (!ota_drawn) {
        g_display.showText("otA ");
        ota_drawn = true;
      }
      vTaskDelay(pdMS_TO_TICKS(150));
      continue;
    }
    ota_drawn = false;

    NetAlertPhase phase = NET_PHASE_NORMAL;
    uint32_t phase_start = 0;
    bool sensor_ok = false;
    float temp_c = NAN;

    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      phase = g_state.net_phase;
      phase_start = g_state.net_phase_start_ms;
      sensor_ok = g_state.sensor_ok;
      temp_c = g_state.temp_c;
      xSemaphoreGive(g_state_mux);
    }

    if (phase == NET_PHASE_OUTAGE_ALARM) {
      if (isNetBlinkOn(phase, phase_start))
        g_display.showText("Lost");
      else
        g_display.clear();
      vTaskDelay(pdMS_TO_TICKS(35));
      continue;
    }
    if (phase == NET_PHASE_RESTORE_ALERT) {
      if (isNetBlinkOn(phase, phase_start))
        g_display.showText("conn");
      else
        g_display.clear();
      vTaskDelay(pdMS_TO_TICKS(35));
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
      if (cur == NET_PHASE_OUTAGE_ALARM || cur == NET_PHASE_RESTORE_ALERT ||
          isOtaInProgress())
        break;

      g_display.showTime12h(colon);
      colon = !colon;
      vTaskDelay(pdMS_TO_TICKS(COLON_BLINK_MS));
    }

    if (isOtaInProgress())
      continue;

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
      if (cur == NET_PHASE_OUTAGE_ALARM || cur == NET_PHASE_RESTORE_ALERT ||
          isOtaInProgress())
        break;

      g_display.showTemperature(temp_c, sensor_ok);
      vTaskDelay(pdMS_TO_TICKS(500));
    }

    if (isOtaInProgress())
      continue;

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

// --- TASK E: Sole Wi-Fi Owner + Connectivity Watchdog (Core 0) ---
static bool probeInternetOnce(size_t &last_good_idx) {
  if (WiFi.status() != WL_CONNECTED || WiFi.localIP() == IPAddress(0, 0, 0, 0))
    return false;
  for (size_t offset = 0; offset < NUM_TARGETS; ++offset) {
    size_t idx = (last_good_idx + offset) % NUM_TARGETS;
    esp_task_wdt_reset();
    if (isOtaInProgress() || WiFi.status() != WL_CONNECTED)
      return false;
    WiFiClient client;
    if (client.connect(FALLBACK_TARGETS[idx].ip, FALLBACK_TARGETS[idx].port,
                       PROBE_TIMEOUT_MS)) {
      client.stop();
      last_good_idx = idx;
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return false;
}

static void setNetPhase(NetAlertPhase phase, bool internet_up) {
  if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_state.internet_up = internet_up;
    g_state.net_phase = phase;
    g_state.net_phase_start_ms = millis();
    xSemaphoreGive(g_state_mux);
  }
}

static void startWifiSta() {
  WiFi.setTxPower(WIFI_TX_POWER); // Set TX power before starting STA join
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

static void maybeReconnectWifi(bool wifi_ok, IPAddress local_ip,
                               uint32_t &wifi_backoff_ms,
                               uint32_t &last_wifi_try_ms,
                               bool &ntp_configured) {
  if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
    if (wifi_ok && !g_state.wifi_up) {
      g_state.wifi_connected_at_ms = millis();
    }
    g_state.wifi_up = wifi_ok;
    xSemaphoreGive(g_state_mux);
  }

  if (wifi_ok) {
    wifi_backoff_ms = WIFI_BACKOFF_INIT_MS;
    if (!ntp_configured) {
      configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
      ntp_configured = true;
      char ip_text[16];
      snprintf(ip_text, sizeof(ip_text), "%u.%u.%u.%u", (unsigned)local_ip[0],
               (unsigned)local_ip[1], (unsigned)local_ip[2],
               (unsigned)local_ip[3]);
      LOGI("NET", "Wi-Fi connected IP=%s RSSI=%d. NTP sync started (IST-5:30).",
           ip_text, WiFi.RSSI());
      emitEvent("wifi.connected", "info", "{\"tz\":\"IST-5:30\"}");
    }
    return;
  }

  if (isOtaInProgress())
    return;

  wl_status_t st = WiFi.status();
  bool assoc_in_flight =
      (st == WL_IDLE_STATUS) ||
      (st == WL_CONNECTED && local_ip == IPAddress(0, 0, 0, 0));
  uint32_t wait_ms = assoc_in_flight
                         ? max<uint32_t>(wifi_backoff_ms, WIFI_ASSOC_GRACE_MS)
                         : wifi_backoff_ms;

  if (millis() - last_wifi_try_ms >= wait_ms) {
    last_wifi_try_ms = millis();
    LOGW("WIFI",
         "Disconnected (status=%d). Manual reconnect (backoff %lums)...",
         (int)st, (unsigned long)wifi_backoff_ms);
    WiFi.disconnect(false, false);
    vTaskDelay(pdMS_TO_TICKS(150));
    startWifiSta();
    wifi_backoff_ms = min<uint32_t>(wifi_backoff_ms * 2, WIFI_BACKOFF_MAX_MS);
  }
}

static void netWatchdogTask(void *) {
  esp_task_wdt_add(nullptr);
  uint8_t consec_fails = 0;
  uint32_t first_fail_ms = 0;
  uint32_t wifi_backoff_ms = WIFI_BACKOFF_INIT_MS;
  uint32_t last_wifi_try_ms = millis();
  size_t last_good_target = 0;
  bool ntp_configured = false;

  for (;;) {
    esp_task_wdt_reset();
    if (isOtaInProgress()) {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    IPAddress local_ip = WiFi.localIP();
    bool wifi_ok =
        (WiFi.status() == WL_CONNECTED) && (local_ip != IPAddress(0, 0, 0, 0));

    maybeReconnectWifi(wifi_ok, local_ip, wifi_backoff_ms, last_wifi_try_ms,
                       ntp_configured);

    if (probeInternetOnce(last_good_target)) {
      if (consec_fails > 0) {
        LOGI("NET", "TRANSIENT RECOVERED after %u failed probe(s).",
             consec_fails);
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
    if (consec_fails == 0)
      first_fail_ms = millis();
    consec_fails++;
    LOGW("NET", "PROBE FAILED: Attempt %u/%u", consec_fails, FAIL_THRESHOLD);

    if (consec_fails < FAIL_THRESHOLD) {
      vTaskDelay(pdMS_TO_TICKS(CHECK_INTERVAL_MS));
      continue;
    }

    // Grace period (5s) before confirming outage
    LOGI("NET", "GRACE PERIOD: Waiting %lums before confirming outage.",
         (unsigned long)OUTAGE_CONFIRM_WAIT_MS);
    uint32_t grace_end = millis() + OUTAGE_CONFIRM_WAIT_MS;
    bool recovered = false;
    bool paused_for_ota = false;
    while ((int32_t)(millis() - grace_end) < 0) {
      esp_task_wdt_reset();
      if (isOtaInProgress()) {
        paused_for_ota = true;
        break;
      }
      if (probeInternetOnce(last_good_target)) {
        recovered = true;
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(250));
    }
    if (paused_for_ota) {
      consec_fails = 0;
      continue;
    }
    if (recovered) {
      LOGI("NET", "TRANSIENT RECOVERED during grace period; alarm skipped.");
      consec_fails = 0;
      continue;
    }

    // Confirmed outage: buzzerTask and displayTask drive the 150/200ms pattern
    // from millis()
    LOGW("NET", "OUTAGE CONFIRMED: Sounding %lums alarm & blinking 'Lost'.",
         (unsigned long)OUTAGE_ALARM_MS);
    setNetPhase(NET_PHASE_OUTAGE_ALARM, false);

    uint32_t alarm_end = millis() + OUTAGE_ALARM_MS;
    bool restored = false;
    while ((int32_t)(millis() - alarm_end) < 0 && !restored) {
      esp_task_wdt_reset();
      if (isOtaInProgress())
        break;
      if (probeInternetOnce(last_good_target)) {
        restored = true;
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(150));
    }
    if (isOtaInProgress()) {
      consec_fails = 0;
      continue;
    }

    // Phase 2: Silent cycle until immediate rebound
    if (!restored) {
      setNetPhase(NET_PHASE_OUTAGE_SILENT, false);

      while (!restored) {
        esp_task_wdt_reset();
        if (isOtaInProgress())
          break;
        IPAddress ip_now = WiFi.localIP();
        bool w_ok = (WiFi.status() == WL_CONNECTED) &&
                    (ip_now != IPAddress(0, 0, 0, 0));
        maybeReconnectWifi(w_ok, ip_now, wifi_backoff_ms, last_wifi_try_ms,
                           ntp_configured);
        if (probeInternetOnce(last_good_target)) {
          restored = true;
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
      }
    }
    if (isOtaInProgress()) {
      consec_fails = 0;
      continue;
    }

    // Connection restored
    uint32_t downtime_s = (millis() - first_fail_ms) / 1000UL;
    LOGI("NET", "CONNECTION RESTORED after %lus downtime.",
         (unsigned long)downtime_s);
    setNetPhase(NET_PHASE_RESTORE_ALERT, true);

    char data[64];
    snprintf(data, sizeof(data), "{\"downtime_s\":%lu}",
             (unsigned long)downtime_s);
    emitEvent("net.restored", "info", data);

    uint32_t restore_end = millis() + RESTORE_ALERT_MS;
    while ((int32_t)(millis() - restore_end) < 0 && !isOtaInProgress()) {
      esp_task_wdt_reset();
      vTaskDelay(pdMS_TO_TICKS(100));
    }

    setNetPhase(NET_PHASE_NORMAL, true);
    consec_fails = 0;
  }
}

// --- TASK F: Dual-Queue Event Streamer to Raspberry Pi (Core 0) ---
// Alerts take strict priority. Transport errors & proxy 502/503/504/408/429
// retry indefinitely with backoff. Suspected poison 500/3xx drops at most 1
// event per outage window.
static bool isWifiReadyForPost() {
  if (isOtaInProgress() || WiFi.status() != WL_CONNECTED)
    return false;
  bool ready = false;
  if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
    ready = g_state.wifi_up &&
            (millis() - g_state.wifi_connected_at_ms >= WIFI_POST_SETTLE_MS);
    xSemaphoreGive(g_state_mux);
  }
  return ready;
}

static void telemetryTask(void *) {
  esp_task_wdt_add(nullptr);
  char auth_header[160];
  snprintf(auth_header, sizeof(auth_header), "Bearer %s", LOGGER_TOKEN);
  EventItem item;
  QueueHandle_t last_q = nullptr;
  uint8_t retries = 0;
  uint8_t srv_err_retries = 0;
  bool poison_drop_used = false;

  for (;;) {
    esp_task_wdt_reset();

    if (!isWifiReadyForPost()) {
      retries = 0;
      srv_err_retries = 0;
      vTaskDelay(pdMS_TO_TICKS(300));
      continue;
    }

    QueueHandle_t active_q = nullptr;
    if (xQueuePeek(g_alert_queue, &item, 0) == pdTRUE) {
      active_q = g_alert_queue;
    } else if (xQueuePeek(g_telem_queue, &item, pdMS_TO_TICKS(200)) == pdTRUE) {
      active_q = g_telem_queue;
    } else {
      retries = 0;
      srv_err_retries = 0;
      last_q = nullptr;
      continue;
    }

    if (active_q != last_q) {
      retries = 0;
      srv_err_retries = 0;
      last_q = active_q;
    }

    if (!isWifiReadyForPost()) {
      continue;
    }

    int code = -1;
    HTTPClient http;
    http.setReuse(false);
    http.setConnectTimeout(1500);
    http.setTimeout(2500);
    if (http.begin(LOGGER_URL)) {
      http.addHeader("Content-Type", "application/json");
      http.addHeader("Authorization", auth_header);
      if (isWifiReadyForPost()) {
        code = http.POST((uint8_t *)item.json, strlen(item.json));
      }
      http.end();
    } else {
      LOGW("HTTP", "Unable to initialize event POST.");
    }
    esp_task_wdt_reset();

    bool delivered = (code >= 200 && code < 300);
    bool permanent = (code >= 400 && code < 500 && code != 408 && code != 429);
    bool is_proxy_down = (code == 502 || code == 503 || code == 504 ||
                          code == 408 || code == 429);
    bool is_poison_cand = (code >= 500 && code < 600 && !is_proxy_down) ||
                          (code >= 300 && code < 400);

    if (delivered) {
      xQueueReceive(active_q, &item, 0);
      retries = 0;
      srv_err_retries = 0;
      poison_drop_used = false;
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.sent_events++;
        xSemaphoreGive(g_state_mux);
      }
      LOGD("HTTP", "Event sent (%d)", code);
    } else if (permanent) {
      xQueueReceive(active_q, &item, 0);
      retries = 0;
      srv_err_retries = 0;
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.dropped_events++;
        xSemaphoreGive(g_state_mux);
      }
      LOGE("HTTP", "Permanent HTTP %d; dropped %s event.", code,
           (active_q == g_alert_queue) ? "alert" : "telemetry");
    } else if (is_poison_cand && !poison_drop_used &&
               ++srv_err_retries >= HTTP_POISON_MAX_RETRIES) {
      xQueueReceive(active_q, &item, 0);
      retries = 0;
      srv_err_retries = 0;
      poison_drop_used = true;
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.failed_posts++;
        g_state.dropped_events++;
        xSemaphoreGive(g_state_mux);
      }
      LOGE("HTTP",
           "HTTP %d persisted after %u attempts; dropped 1 suspected poison %s "
           "event (further drops paused until next 2xx).",
           code, HTTP_POISON_MAX_RETRIES,
           (active_q == g_alert_queue) ? "alert" : "telemetry");
    } else {
      if (!is_poison_cand)
        srv_err_retries = 0;
      if (retries < HTTP_BACKOFF_MAX_EXP)
        retries++;
      uint32_t backoff_ms = min<uint32_t>(1000UL << (retries - 1), 15000UL);
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.failed_posts++;
        xSemaphoreGive(g_state_mux);
      }
      LOGW("HTTP", "Transient POST fail code=%d; backoff %lums (step %u/%u).",
           code, (unsigned long)backoff_ms, retries, HTTP_BACKOFF_MAX_EXP);
      delayWithWdt(backoff_ms, true);
    }
  }
}

// --- TASK G: Serial CLI & Safe Deferred Reboot (HTTP runs on esp_http_server
// task) ---
static void controlTask(void *) {
  esp_task_wdt_add(nullptr);
  char line[64];
  size_t idx = 0;

  for (;;) {
    esp_task_wdt_reset();

    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '\r' || c == '\n') {
        if (idx > 0) {
          line[idx] = '\0';
          char resp[1024];
          executeCommand(line, resp, sizeof(resp));
          writeSerialLine(resp);
          idx = 0;
        }
      } else if (idx < sizeof(line) - 1) {
        line[idx++] = c;
      }
    }

    if (shouldExecuteReboot()) {
      LOGW("CMD", "Executing deferred restart now.");
      Serial.flush();
      ESP.restart();
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ============================================================================
// 10. SETUP & LOOP
// ============================================================================
static bool createTasks() {
  if (xTaskCreatePinnedToCore(doorTask, "door", 4096, nullptr, 3, &g_task_door,
                              1) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(buzzerTask, "buzzer", 4096, nullptr, 3,
                              &g_task_buzzer, 1) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(sensorTask, "sensor", 6144, nullptr, 1,
                              &g_task_sensor, 1) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(displayTask, "display", 4096, nullptr, 1,
                              &g_task_display, 1) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(netWatchdogTask, "net_wdt", 8192, nullptr, 2,
                              &g_task_net_wdt, 0) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(telemetryTask, "telemetry", 8192, nullptr, 1,
                              &g_task_telemetry, 0) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 1,
                              &g_task_control, 0) != pdPASS)
    return false;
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
  g_prefs_mux = xSemaphoreCreateMutex();
  g_alert_queue = xQueueCreate(ALERT_QUEUE_LEN, sizeof(EventItem));
  g_telem_queue = xQueueCreate(TELEM_QUEUE_LEN, sizeof(EventItem));
  g_chirp_queue = xQueueCreate(CHIRP_QUEUE_LEN, sizeof(ChirpCommand));
  if (!g_log_mux || !g_state_mux || !g_prefs_mux || !g_alert_queue ||
      !g_telem_queue || !g_chirp_queue) {
    Serial.println("FATAL: unable to allocate synchronization resources.");
    delay(100);
    ESP.restart();
    while (true)
      delay(1000);
  }

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  pinMode(DOOR_PIN, INPUT_PULLUP);

  if (!g_display.begin()) {
    LOGE("BOOT", "Unable to allocate display mutex.");
    delay(100);
    ESP.restart();
    while (true)
      delay(1000);
  }
  g_display.showText("----");

  // Capture reset reason & persisted armed state
  int reset_reason = (int)esp_reset_reason();
  g_prefs.begin("door_mon", false);
  g_saved_armed = g_prefs.getBool("armed", false);
  g_state.armed = g_saved_armed;
  g_state.last_reset_reason = reset_reason;

  // Single-owner manual Wi-Fi (no auto-reconnect races, low latency for alarm
  // commands)
  WiFi.persistent(false);
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_ID);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);
  startWifiSta();

  // Configure IST timezone
  configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);

  startHttpServer();
  initWatchdog();

  LOGI("BOOT",
       "Started %s (v%s) | armed=%d | baro=BMP280(0x%02X, ref=%s %.0fm) | "
       "reset_reason=%d | free_heap=%lu",
       DEVICE_ID, PROGRAM_VERSION, g_state.armed, BMP280_ADDR, BMP280_REF_NAME,
       BMP280_REF_ELEVATION_M, reset_reason, (unsigned long)ESP.getFreeHeap());

  // Preserved in queue until Wi-Fi connects (via xQueuePeek in telemetryTask)
  char boot_data[160];
  snprintf(boot_data, sizeof(boot_data),
           "{\"version\":\"%s\",\"reset_reason\":%d,\"armed\":%s,\"free_heap\":"
           "%lu,\"min_free_heap\":%lu}",
           PROGRAM_VERSION, reset_reason, g_state.armed ? "true" : "false",
           (unsigned long)ESP.getFreeHeap(),
           (unsigned long)ESP.getMinFreeHeap());
  emitEvent("system.boot", "info", boot_data);

  // Spawn FreeRTOS tasks across both cores with hardened stack sizes.
  if (!createTasks()) {
    LOGE("BOOT", "Unable to create all FreeRTOS tasks; restarting.");
    delay(100);
    ESP.restart();
    while (true)
      delay(1000);
  }
}

void loop() {
  // All work runs inside pinned FreeRTOS tasks; yield idle loop.
  vTaskDelay(pdMS_TO_TICKS(1000));
}