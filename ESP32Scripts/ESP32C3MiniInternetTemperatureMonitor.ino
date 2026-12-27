// ============================================================================
// ESP32-C3 Super Mini Hardened Environment Monitor (Bedroom Unit)
// Hardware:
//   - GoldenMorning 0.96" I2C OLED (SSD1306, BLUE) -> SDA=3, SCL=4 (0x3C)
//   - BMP280 barometric sensor (6-pin, I2C mode)   -> SDA=3, SCL=4 (0x76,
//   CSB=VCC, SDO=GND)
//   - DHT22 (3-pin)                               -> DAT=5
//   - 4-Pin RGB LED module                        -> R=6, G=7, B=10
//   - (Strapping pins GPIO 2, GPIO 8, GPIO 9 left unconnected)
//
// Libraries required (Arduino Library Manager):
//   - Adafruit SSD1306
//   - Adafruit GFX Library
//   - Adafruit BMP280 Library (+ Adafruit Unified Sensor, Adafruit BusIO)
//   (Self-contained open-drain DHT22 driver built in — no DHT library needed)
//
// Arduino IDE Settings:
//   - Board: ESP32C3 Dev Module
//   - USB CDC On Boot: Enabled (set Disabled once verified if running headless)
//   - Core Debug Level: None
//   - Upload Speed: 115200
// ============================================================================

#include <Adafruit_BMP280.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Arduino.h>
#include <HTTPClient.h>
#include <WiFi.h>
#include <Wire.h>
#include <atomic>
#include <driver/gpio.h>
#include <driver/rmt_rx.h>
#include <esp_idf_version.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// ============================================================================
// 1. USER CONFIGURATION (EDIT BEFORE FLASHING)
// ============================================================================
static const char *WIFI_SSID = "YOUR_WIFI_SSID";
static const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";

// Neutral Rust event-logger endpoint on Raspberry Pi 2B (DietPi)
// Event types emitted:
//   - telemetry.dht22  -> events_YYYY-MM-DD.jsonl + telemetry_YYYY-MM-DD.csv
//   (DHT22)
//   - telemetry.bmp280 -> events_YYYY-MM-DD.jsonl +
//   telemetry_bmp280_YYYY-MM-DD.csv
//     (add to EveLog config.toml under [csv_mirrors]:
//      "telemetry.bmp280" =
//      ["temp_c","pressure_hpa","sea_level_hpa","altitude_m","ref","dht_temp_c","temp_delta_c","rssi"])
static const char *LOGGER_URL = "http://YOUR_LOGGER_HOST:8080/events";
static const char *LOGGER_TOKEN = "REPLACE_WITH_SHARED_BEARER_TOKEN";
static const char *DEVICE_ID = "esp32-c3-bed-01";
static const char *FW_VERSION = "1.3.3";

// Feature toggles (set to 0 to strip what you do not need)
#define ENABLE_HTTP_SERVER 1 // Exposes /health, /status, /reboot
#define ENABLE_OTA                                                             \
  1 // Exposes authenticated POST /update (requires ENABLE_HTTP_SERVER=1)
#define ENABLE_SERIAL_CLI 1 // Accepts status / diag / reboot over USB serial
#define LOG_LEVEL 3         // 0=OFF, 1=ERR, 2=WARN, 3=INFO, 4=DEBUG

#if ENABLE_HTTP_SERVER
#include <esp_http_server.h>
#if ENABLE_OTA
#include <Update.h>
#endif
static const bool REQUIRE_HTTP_AUTH = true;
#endif

// IST (Asia/Kolkata): UTC+5:30, no DST
static const char *TZ_POSIX = "IST-5:30";
static const char *NTP_PRIMARY = "in.pool.ntp.org";
static const char *NTP_SECONDARY = "pool.ntp.org";

// ============================================================================
// 2. PINOUT & HARDWARE CONSTANTS
// ============================================================================
// Shared I2C bus (SSD1306 OLED + BMP280)
static constexpr uint8_t I2C_SDA_PIN = 3;
static constexpr uint8_t I2C_SCL_PIN = 4;
static constexpr uint32_t I2C_CLOCK_HZ = 400000;
static constexpr uint32_t I2C_TIMEOUT_MS = 50;

static constexpr uint8_t OLED_ADDR = 0x3C; // Switch to 0x3D if needed
static constexpr int OLED_WIDTH = 128;
static constexpr int OLED_HEIGHT = 64;

static constexpr uint8_t BMP280_ADDR = 0x76; // 6-pin module: CSB=VCC, SDO=GND
// Barometric reference: <CITY>, <STATE> (<LAT> N, <LON> E, set local
// elevation in meters MSL)
static const char *BMP280_REF_NAME = "local_ref";
static constexpr float BMP280_REF_ELEVATION_M = 0.0f;
static constexpr float BMP280_REF_SEA_LEVEL_HPA = 1013.25f;

static constexpr uint8_t DHT22_PIN = 5;

static constexpr uint8_t RGB_R_PIN = 6;
static constexpr uint8_t RGB_G_PIN = 7;
static constexpr uint8_t RGB_B_PIN = 10;
static constexpr bool COMMON_ANODE = false;    // true if 4th pin is '+' / VCC
static constexpr uint8_t LED_BRIGHTNESS = 180; // 0..255

// ============================================================================
// 3. TIMING, BURN-IN PROTECTION & WI-FI TUNING
// ============================================================================
static constexpr uint32_t SENSOR_BOOT_DELAY_MS = 3000; // DHT22 power-on settle
static constexpr uint32_t SENSOR_POLL_MS = 2500;       // Min 2.0s for DHT22
static constexpr uint32_t SENSOR_REPORT_MS = 60000;    // 60s telemetry cadence
static constexpr size_t MEDIAN_WINDOW = 5;
static constexpr uint8_t DHT_FAIL_ALERT_THRESHOLD = 6; // ~15s consecutive fails
static constexpr uint8_t BMP_FAIL_ALERT_THRESHOLD = 6; // ~15s consecutive fails
static constexpr float TEMP_DIFF_WARN_C =
    2.0f; // Warn if |BMP280 - DHT22| >= 2.0 C
static constexpr uint32_t I2C_BUS_RECOVER_MIN_MS =
    5000; // Rate-limit full bus resets
static constexpr uint32_t I2C_MUX_DISPLAY_WAIT_MS = 150;
static constexpr uint32_t I2C_MUX_SENSOR_WAIT_MS = 250;

// OLED contrast & anti-burn-in schedule
static constexpr uint8_t OLED_CONTRAST_DAY = 0x60;
static constexpr uint8_t OLED_CONTRAST_NIGHT =
    0x18; // 22:00-06:30 IST (if NTP synced)
static constexpr uint32_t OLED_FRAME_MS = 250; // 4 fps micro-animation
static constexpr uint32_t OLED_ENV_PAGE_MS =
    5000; // Temp & humidity page duration
static constexpr uint32_t OLED_PRESS_PAGE_MS =
    5000; // Barometric pressure page duration
static constexpr uint32_t OLED_ORBIT_STEP_MS =
    60000; // Pixel-orbit shift every 60s
static constexpr uint32_t BURN_IN_ANIM_INTERVAL_MS =
    300000; // Wipe + row swap + invert every 5m
static constexpr uint32_t BURN_IN_STEP_MS = 95;
static constexpr uint32_t OLED_HEALTH_CHECK_MS = 15000;
static constexpr uint32_t OLED_RETRY_MS = 10000;

static constexpr float TEMP_GAUGE_MIN_C = 10.0f;
static constexpr float TEMP_GAUGE_MAX_C = 45.0f;
static constexpr float PRESS_GAUGE_MIN_HPA =
    955.0f; // Station pressure dial range
static constexpr float PRESS_GAUGE_MAX_HPA = 1015.0f;

// RGB LED connectivity indicator (ms)
static constexpr uint32_t LED_RED_ON_MS = 400;
static constexpr uint32_t LED_RED_OFF_MS = 400;
static constexpr uint32_t LED_SLICE_MS = 40;

// Wi-Fi tuning (netWatchdogTask is the sole owner after setup)
static constexpr wifi_power_t WIFI_TX_POWER =
    WIFI_POWER_13dBm; // +4.5 dB over 8.5 dBm for weak RSSI (<-75 dBm); drop to
                      // 11/8.5 if unstable at close range
static constexpr uint32_t WIFI_BACKOFF_INIT_MS =
    6000; // Fast initial retry (6s->12s->24s->48s->60s)
static constexpr uint32_t WIFI_BACKOFF_MAX_MS = 60000;
static constexpr uint32_t WIFI_PROBE_SETTLE_MS =
    400; // Let ARP/gateway settle before first TCP probe
static constexpr uint32_t WIFI_POST_SETTLE_MS =
    1500; // Let DHCP/ARP/lwIP settle before first HTTP POST
static constexpr uint32_t WIFI_ASSOC_GRACE_MS =
    12000; // Don't interrupt in-flight assoc/DHCP before 12s

// Internet & NTP watchdog (ms) — TCP 443 first (bypasses ISP port-53
// filtering), sticky target
static constexpr uint32_t CHECK_INTERVAL_MS = 5000;
static constexpr uint32_t PROBE_TIMEOUT_MS = 1200;
static constexpr uint8_t FAIL_THRESHOLD = 3;
static constexpr uint32_t OUTAGE_CONFIRM_WAIT_MS = 5000;
static constexpr uint32_t OUTAGE_REBOUND_POLL_MS = 500;
static constexpr uint32_t NTP_RETRY_MS =
    1800000; // Re-kick SNTP every 30m if unsynced

// Watchdog, Dual Queues & HTTP Timeouts
static constexpr uint32_t WDT_TIMEOUT_SEC = 30;
static constexpr size_t ALERT_QUEUE_LEN = 16; // system/wifi/net/sensor alerts
static constexpr size_t TELEM_QUEUE_LEN =
    64; // telemetry.dht22 + telemetry.bmp280
static constexpr size_t EVENT_MAX_PAYLOAD = 320;
static constexpr uint32_t HTTP_CONNECT_TIMEOUT_MS = 4000;
static constexpr uint32_t HTTP_READ_TIMEOUT_MS = 6000;
static constexpr uint8_t HTTP_BACKOFF_MAX_EXP =
    5; // 1s, 2s, 4s, 8s, 15s (capped)
static constexpr uint8_t HTTP_5XX_MAX_RETRIES =
    5; // Drop 1 suspected poison event (500/3xx) per outage window
static constexpr uint32_t OTA_TIMEOUT_MS =
    90000; // Max total OTA upload duration (90s)
static constexpr uint32_t HTTPD_IO_TIMEOUT_SEC =
    5;                                         // Socket recv/send timeout (s)
static constexpr size_t OTA_CHUNK_SIZE = 4096; // 4 KB OTA write buffer
static constexpr uint8_t BMP_BUSY_FAULT_THRESHOLD =
    24; // ~60s consecutive I2C mutex skips -> fault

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

struct OffsetXY {
  int8_t dx;
  int8_t dy;
};
static const OffsetXY ORBIT_TABLE[] = {
    {-2, -1}, {-1, -1}, {0, -1}, {1, -1}, {2, -1}, {2, 0},
    {2, 1},   {1, 1},   {0, 1},  {-1, 1}, {-2, 1}, {-2, 0},
};
static constexpr size_t ORBIT_COUNT =
    sizeof(ORBIT_TABLE) / sizeof(ORBIT_TABLE[0]);

static TaskHandle_t g_task_sensor = nullptr;
static TaskHandle_t g_task_display = nullptr;
static TaskHandle_t g_task_led = nullptr;
static TaskHandle_t g_task_net_wdt = nullptr;
static TaskHandle_t g_task_telemetry = nullptr;
static TaskHandle_t g_task_control = nullptr;

// Declared before the first function so Arduino's auto-prototype generator
// sees DhtErr / BmpErr when forward-declaring helper functions.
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
  DHT_ERR_RMT_INIT,
  DHT_ERR_RMT_RECV,
  DHT_ERR_RMT_TIMEOUT,
  DHT_ERR_RMT_SYMS,
};

enum BmpErr : uint8_t {
  BMP_OK = 0,
  BMP_ERR_BUS_BUSY,
  BMP_ERR_NO_ACK,
  BMP_ERR_BAD_CHIPID,
  BMP_ERR_INIT_FAIL,
  BMP_ERR_BAD_MODE,
  BMP_ERR_RANGE,
};

// ============================================================================
// 4. TIME, RESET-REASON & THREAD-SAFE LOGGER
// ============================================================================
static SemaphoreHandle_t g_log_mux = nullptr;

static bool isTimeSynced() {
  return time(nullptr) >= 1700000000L; // Past Nov 2023
}

static bool isNightHoursIst() {
  if (!isTimeSynced())
    return false;
  struct tm tm_now;
  if (!getLocalTime(&tm_now, 0))
    return false;
  int mins = tm_now.tm_hour * 60 + tm_now.tm_min;
  return (mins >= 22 * 60) || (mins < 6 * 60 + 30); // 22:00 - 06:30 IST
}

static void getIstTimestamp(char *out, size_t len) {
  struct tm tm_now;
  if (isTimeSynced() && getLocalTime(&tm_now, 0)) {
    strftime(out, len, "%Y-%m-%d %H:%M:%S IST", &tm_now);
  } else {
    snprintf(out, len, "uptime+%lus", (unsigned long)(millis() / 1000UL));
  }
}

static const char *resetReasonStr(int r) {
  switch (r) {
  case ESP_RST_UNKNOWN:
    return "UNKNOWN";
  case ESP_RST_POWERON:
    return "POWERON";
  case ESP_RST_EXT:
    return "EXT";
  case ESP_RST_SW:
    return "SW";
  case ESP_RST_PANIC:
    return "PANIC";
  case ESP_RST_INT_WDT:
    return "INT_WDT";
  case ESP_RST_TASK_WDT:
    return "TASK_WDT";
  case ESP_RST_WDT:
    return "WDT";
  case ESP_RST_DEEPSLEEP:
    return "DEEPSLEEP";
  case ESP_RST_BROWNOUT:
    return "BROWNOUT";
  case ESP_RST_SDIO:
    return "SDIO";
  default:
    return "OTHER";
  }
}

static const char *httpErrLabel(int code) {
  switch (code) {
  case -1:
    return "conn_refused";
  case -2:
    return "send_hdr_failed";
  case -3:
    return "send_payload_failed";
  case -4:
    return "not_connected";
  case -5:
    return "conn_lost";
  case -6:
    return "no_stream";
  case -7:
    return "no_http_server";
  case -11:
    return "read_timeout";
  default:
    return "http_err";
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
#else
  (void)lvl;
  (void)tag;
  (void)fmt;
#endif
}

#if ENABLE_SERIAL_CLI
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
#endif

#define LOGE(tag, fmt, ...) logMsg(1, tag, fmt, ##__VA_ARGS__)
#define LOGW(tag, fmt, ...) logMsg(2, tag, fmt, ##__VA_ARGS__)
#define LOGI(tag, fmt, ...) logMsg(3, tag, fmt, ##__VA_ARGS__)
#define LOGD(tag, fmt, ...) logMsg(4, tag, fmt, ##__VA_ARGS__)

// ============================================================================
// 5. OPEN-DRAIN DHT22 DRIVER (RMT RX HARDWARE CAPTURE — NO INTERRUPT MASKING)
// ============================================================================
static const char *dhtErrStr(DhtErr err) {
  switch (err) {
  case DHT_OK:
    return "OK";
  case DHT_ERR_STUCK_LOW:
    return "STUCK_LOW";
  case DHT_ERR_RISE_TO:
    return "RISE_TO";
  case DHT_ERR_NO_ACK_L:
    return "NO_ACK_L";
  case DHT_ERR_ACK_L_TO:
    return "ACK_L_TO";
  case DHT_ERR_ACK_H_TO:
    return "ACK_H_TO";
  case DHT_ERR_BIT_L_TO:
    return "BIT_L_TO";
  case DHT_ERR_BIT_H_TO:
    return "BIT_H_TO";
  case DHT_ERR_CHECKSUM:
    return "CHECKSUM";
  case DHT_ERR_RANGE:
    return "RANGE";
  case DHT_ERR_RMT_INIT:
    return "RMT_INIT";
  case DHT_ERR_RMT_RECV:
    return "RMT_RECV";
  case DHT_ERR_RMT_TIMEOUT:
    return "RMT_TIMEOUT";
  case DHT_ERR_RMT_SYMS:
    return "RMT_SYMS";
  default:
    return "UNKNOWN";
  }
}

static constexpr size_t DHT_RMT_MEM_BLOCKS =
    48; // 1 hardware block on ESP32-C3 (48 symbols)
static constexpr size_t DHT_RMT_BUF_SYMS =
    64; // Holds start release + ACK + 40 bits + trailing stop

static rmt_channel_handle_t g_dht_rx_chan = nullptr;
static SemaphoreHandle_t g_dht_rx_sem = nullptr;
static volatile size_t g_dht_rx_syms = 0;
static rmt_symbol_word_t g_dht_rmt_buf[DHT_RMT_BUF_SYMS];

static bool IRAM_ATTR dhtRmtRxDone(rmt_channel_handle_t,
                                   const rmt_rx_done_event_data_t *edata,
                                   void *) {
  g_dht_rx_syms = edata->num_symbols;
  BaseType_t high_prio_woken = pdFALSE;
  if (g_dht_rx_sem) {
    xSemaphoreGiveFromISR(g_dht_rx_sem, &high_prio_woken);
  }
  return (high_prio_woken == pdTRUE);
}

static void dhtConfigOpenDrainPin() {
  gpio_config_t cfg = {};
  cfg.pin_bit_mask = (1ULL << DHT22_PIN);
  cfg.mode = GPIO_MODE_INPUT_OUTPUT_OD;
  cfg.pull_up_en = GPIO_PULLUP_ENABLE;
  cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
  cfg.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&cfg);
  gpio_set_level((gpio_num_t)DHT22_PIN, 1);
}

static void dhtInit() {
  if (!g_dht_rx_sem) {
    g_dht_rx_sem = xSemaphoreCreateBinary();
  }

  if (g_dht_rx_chan) {
    rmt_disable(g_dht_rx_chan);
    rmt_del_channel(g_dht_rx_chan);
    g_dht_rx_chan = nullptr;
  }

  rmt_rx_channel_config_t rx_cfg = {};
  rx_cfg.gpio_num = (gpio_num_t)DHT22_PIN;
  rx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  rx_cfg.resolution_hz = 1000000; // 1 tick = 1 us
  rx_cfg.mem_block_symbols = DHT_RMT_MEM_BLOCKS;
  rx_cfg.intr_priority = 0;

  if (rmt_new_rx_channel(&rx_cfg, &g_dht_rx_chan) == ESP_OK) {
    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = dhtRmtRxDone;
    if (rmt_rx_register_event_callbacks(g_dht_rx_chan, &cbs, nullptr) !=
        ESP_OK) {
      rmt_del_channel(g_dht_rx_chan);
      g_dht_rx_chan = nullptr;
    }
  }

  // Re-apply open-drain + pull-up after RMT attaches gpio_matrix_in
  dhtConfigOpenDrainPin();
}

static bool nextRmtPulse(const rmt_symbol_word_t *buf, size_t sym_count,
                         size_t &half_idx, uint8_t &level_out,
                         uint16_t &dur_out) {
  size_t sym_idx = half_idx >> 1;
  if (sym_idx >= sym_count)
    return false;
  if ((half_idx & 1U) == 0) {
    if (buf[sym_idx].duration0 == 0)
      return false;
    level_out = (uint8_t)buf[sym_idx].level0;
    dur_out = (uint16_t)buf[sym_idx].duration0;
  } else {
    if (buf[sym_idx].duration1 == 0)
      return false;
    level_out = (uint8_t)buf[sym_idx].level1;
    dur_out = (uint16_t)buf[sym_idx].duration1;
  }
  half_idx++;
  return true;
}

static DhtErr readDht22Safe(float &temp_out, float &hum_out) {
  const gpio_num_t pin = (gpio_num_t)DHT22_PIN;
  if (!g_dht_rx_chan || !g_dht_rx_sem) {
    return DHT_ERR_RMT_INIT; // sensorTask re-inits on fault/periodic schedule
  }

  // 1. Non-blocking idle check
  bool idle_high = false;
  for (int i = 0; i < 20; ++i) {
    if (gpio_get_level(pin) == 1) {
      idle_high = true;
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  if (!idle_high)
    return DHT_ERR_STUCK_LOW;

  // 2. Host start pulse (~1.2 ms LOW) with RMT still disabled so it ignores
  // this pulse
  gpio_set_level(pin, 0);
  delayMicroseconds(1200);

  // 3. Arm RMT RX BEFORE releasing line so the first edge is never missed
  xSemaphoreTake(g_dht_rx_sem, 0); // Clear any stale token
  g_dht_rx_syms = 0;

  if (rmt_enable(g_dht_rx_chan) != ESP_OK) {
    gpio_set_level(pin, 1);
    return DHT_ERR_RMT_RECV;
  }

  rmt_receive_config_t rx_conf = {};
  rx_conf.signal_range_min_ns = 3000;   // Ignore <3 us glitches
  rx_conf.signal_range_max_ns = 250000; // End frame after 250 us idle

  esp_err_t rerr = rmt_receive(g_dht_rx_chan, g_dht_rmt_buf,
                               sizeof(g_dht_rmt_buf), &rx_conf);
  gpio_set_level(pin, 1); // Release open-drain line to pull-up immediately

  if (rerr != ESP_OK) {
    rmt_disable(g_dht_rx_chan);
    return DHT_ERR_RMT_RECV;
  }

  // Wait up to 20 ms for hardware capture (no interrupt masking!)
  bool got_rx = (xSemaphoreTake(g_dht_rx_sem, pdMS_TO_TICKS(20)) == pdTRUE);
  rmt_disable(g_dht_rx_chan);
  if (!got_rx)
    return DHT_ERR_RMT_TIMEOUT;

  size_t sym_count = g_dht_rx_syms;
  if (sym_count == 0 || sym_count > DHT_RMT_BUF_SYMS)
    return DHT_ERR_RMT_SYMS;

  // 4. Locate DHT22 ACK pair directly over RMT symbols (~80 us LOW + ~80 us
  // HIGH)
  size_t scan_idx = 0;
  size_t data_idx = 0;
  bool found_ack = false;
  bool saw_ack_low = false;
  uint8_t prev_lvl = 2;
  uint16_t prev_dur = 0;
  uint8_t lvl = 0;
  uint16_t dur = 0;

  while (nextRmtPulse(g_dht_rmt_buf, sym_count, scan_idx, lvl, dur)) {
    if (prev_lvl == 0 && prev_dur >= 60 && prev_dur <= 120) {
      saw_ack_low = true;
      if (lvl == 1 && dur >= 60 && dur <= 120) {
        found_ack = true;
        data_idx = scan_idx;
        break;
      }
    }
    prev_lvl = lvl;
    prev_dur = dur;
  }
  if (!found_ack) {
    return saw_ack_low ? DHT_ERR_ACK_H_TO : DHT_ERR_NO_ACK_L;
  }

  // 5. Decode 40 data bits (each: ~50 us LOW + ~26-28 us HIGH='0' or ~70 us
  // HIGH='1')
  uint8_t data[5] = {0, 0, 0, 0, 0};
  for (uint8_t b = 0; b < 40; ++b) {
    if (!nextRmtPulse(g_dht_rmt_buf, sym_count, data_idx, lvl, dur) ||
        lvl != 0 || dur < 25 || dur > 85) {
      return DHT_ERR_BIT_L_TO;
    }
    if (!nextRmtPulse(g_dht_rmt_buf, sym_count, data_idx, lvl, dur) ||
        lvl != 1 || dur < 15 || dur > 110) {
      return DHT_ERR_BIT_H_TO;
    }
    if (dur > 48) {
      data[b >> 3] |= (uint8_t)(1U << (7U - (b & 7U)));
    }
  }

  uint8_t sum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
  if (sum != data[4])
    return DHT_ERR_CHECKSUM;

  uint16_t raw_h = ((uint16_t)data[0] << 8) | data[1];
  uint16_t raw_t = (((uint16_t)(data[2] & 0x7F)) << 8) | data[3];
  float h = raw_h * 0.1f;
  float t = raw_t * 0.1f;
  if (data[2] & 0x80)
    t = -t;

  if (t < -40.0f || t > 80.0f || h < 0.0f || h > 100.0f)
    return DHT_ERR_RANGE;

  temp_out = t;
  hum_out = h;
  return DHT_OK;
}

// ============================================================================
// 6. SHARED STATE, WATCHDOG HELPERS & DUAL EVENT QUEUES
// ============================================================================
struct SystemState {
  bool wifi_up;
  bool net_reconfiguring;      // True during manual disconnect/begin window
  uint32_t wifi_connect_epoch; // Increments on each Wi-Fi reconnect
  uint32_t wifi_connected_at_ms;
  int8_t wifi_rssi; // Cached exclusively by netWatchdogTask
  bool internet_up;

  bool has_reading;
  bool sensor_fault;
  int temp_floor_c; // Final display/telemetry.dht22 value: FLOOR of DHT22
                    // median
  float temp_raw_c; // DHT22 median temperature
  float hum_pct;    // DHT22 median humidity
  uint32_t sensor_fail_count;
  DhtErr last_dht_err;

  bool bmp_ok;
  bool bmp_has_reading;
  bool bmp_fault;
  float bmp_temp_c;        // BMP280 median temperature
  float bmp_pressure_hpa;  // Station (QFE) median pressure
  float bmp_sea_level_hpa; // Sea-level (QNH) adjusted for local elevation
  float bmp_altitude_m;    // Barometric altitude vs ISA 1013.25 hPa
  float
      temp_delta_c; // BMP280 median - DHT22 median (NAN if either unavailable)
  uint32_t bmp_fail_count;
  BmpErr last_bmp_err;
  uint8_t bmp_chip_id;

  bool oled_ok;

  uint32_t dropped_events;
  uint32_t failed_posts;
  uint32_t sent_events;
  int last_reset_reason;
};

static SystemState g_state = {
    false, false, 0,      0,     0,     false, false, false, 0,   NAN,
    NAN,   0,     DHT_OK, false, false, false, NAN,   NAN,   NAN, NAN,
    NAN,   0,     BMP_OK, 0,     false, 0,     0,     0,     0};

// Lock hierarchy (never nest in reverse, never call LOG/emitEvent while
// holding):
//   g_i2c_mux (Wire, g_oled, g_bmp, g_i2c_bus_ready, g_i2c_bus_epoch)
//   g_state_mux (g_state)
//   g_log_mux (Serial)
static SemaphoreHandle_t g_i2c_mux = nullptr;
static SemaphoreHandle_t g_state_mux = nullptr;
static QueueHandle_t g_alert_queue = nullptr;
static QueueHandle_t g_telem_queue = nullptr;

// Shared I2C bus state — guarded exclusively by g_i2c_mux
static bool g_i2c_bus_ready = false;
static uint32_t g_i2c_bus_epoch = 0;
static uint32_t g_i2c_last_recover_ms = 0;

struct EventItem {
  char json[EVENT_MAX_PAYLOAD];
};

static bool initWatchdog() {
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  esp_task_wdt_config_t wdt_cfg = {
      .timeout_ms = WDT_TIMEOUT_SEC * 1000U,
      .idle_core_mask = 0,
      .trigger_panic = true,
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
  LOGI("WDT", "Task watchdog configured (%lus).",
       (unsigned long)WDT_TIMEOUT_SEC);
  return true;
#else
  esp_err_t err = esp_task_wdt_init(WDT_TIMEOUT_SEC, true);
  if (err != ESP_OK) {
    LOGE("WDT", "init FAILED: %s", esp_err_to_name(err));
    return false;
  }
  LOGI("WDT", "Task watchdog configured (%lus).",
       (unsigned long)WDT_TIMEOUT_SEC);
  return true;
#endif
}

static void wdtRegisterCurrentTask(const char *name) {
  esp_err_t err = esp_task_wdt_add(nullptr);
  if (err != ESP_OK) {
    LOGE("WDT", "add(%s) FAILED: %s", name, esp_err_to_name(err));
  }
}

// Single source of truth for OTA state (never fails on mutex timeout)
static std::atomic<bool> g_ota_in_progress{false};

// Reboot coordination guarded by g_state_mux (wait indefinitely: lock is held
// for microseconds only)
enum RebootResult : uint8_t {
  REBOOT_SCHEDULED = 0,
  REBOOT_ALREADY_PENDING,
  REBOOT_BLOCKED_OTA,
};

#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
static bool g_reboot_pending = false;
static uint32_t g_reboot_min_ms = 0;
static uint32_t g_reboot_max_ms = 0;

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
#endif

static inline bool isOtaInProgress() {
  return g_ota_in_progress.load(std::memory_order_acquire);
}

static inline void setOtaInProgress(bool active) {
  g_ota_in_progress.store(active, std::memory_order_release);
}

#if ENABLE_HTTP_SERVER && ENABLE_OTA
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
      if (!ready)
        return;
    }
    uint32_t slice = remaining > 500 ? 500 : remaining;
    vTaskDelay(pdMS_TO_TICKS(slice));
    remaining -= slice;
  }
  esp_task_wdt_reset();
}

static int floorTempC(float temp_c) { return (int)floorf(temp_c); }

static float clamp01(float v) {
  if (v < 0.0f)
    return 0.0f;
  if (v > 1.0f)
    return 1.0f;
  return v;
}

// Safe from any task as long as g_state_mux and g_i2c_mux are NOT held by the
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
    LOGW("EVENT", "Queue full; dropped newest type=%s", type);
  }
}

// ============================================================================
// 7. HARDWARE INSTANCES
// ============================================================================
static Adafruit_SSD1306 g_oled(OLED_WIDTH, OLED_HEIGHT, &Wire, -1, I2C_CLOCK_HZ,
                               I2C_CLOCK_HZ);
static Adafruit_BMP280 g_bmp(&Wire);
#if ENABLE_HTTP_SERVER
static httpd_handle_t g_httpd = nullptr;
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
// 8. SHARED I2C BUS (MUTEX-GUARDED), BMP280 DRIVER & OLED RENDERING
// ============================================================================
static const char *bmpErrStr(BmpErr err) {
  switch (err) {
  case BMP_OK:
    return "OK";
  case BMP_ERR_BUS_BUSY:
    return "BUS_BUSY";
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

// All *Locked helpers MUST be called while holding g_i2c_mux.
static bool probeI2cAckLocked(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool readI2cReg8Locked(uint8_t addr, uint8_t reg, uint8_t &val_out) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0)
    return false;
  if (Wire.requestFrom((int)addr, 1) != 1)
    return false;
  val_out = Wire.read();
  return true;
}

static bool ensureI2CBusLocked(bool force_recover) {
  if (g_i2c_bus_ready && !force_recover)
    return true;

  uint32_t now = millis();
  if (g_i2c_bus_ready && force_recover &&
      (now - g_i2c_last_recover_ms < I2C_BUS_RECOVER_MIN_MS)) {
    return false; // Rate-limited so missing devices don't thrash the bus
  }

  if (g_i2c_bus_ready) {
    Wire.end();
    delay(15);
  }
  recoverI2CBusPins();

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(I2C_CLOCK_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);

  g_i2c_bus_ready = true;
  g_i2c_bus_epoch++;
  g_i2c_last_recover_ms = millis();
  return true;
}

static bool shouldRecoverSharedBusLocked(uint8_t failed_addr,
                                         uint8_t peer_addr) {
  (void)failed_addr;
  // Recover the shared bus only if SDA looks stuck LOW or the peer device also
  // fails ACK.
  if (digitalRead(I2C_SDA_PIN) == LOW)
    return true;
  return !probeI2cAckLocked(peer_addr);
}

static void setOledContrastLocked(uint8_t contrast) {
  g_oled.ssd1306_command(SSD1306_SETCONTRAST);
  g_oled.ssd1306_command(contrast);
}

static bool initOledLocked(uint8_t contrast, uint32_t &oled_bus_epoch_out) {
  ensureI2CBusLocked(false);

  if (!probeI2cAckLocked(OLED_ADDR)) {
    if (shouldRecoverSharedBusLocked(OLED_ADDR, BMP280_ADDR) &&
        ensureI2CBusLocked(true)) {
      if (!probeI2cAckLocked(OLED_ADDR))
        return false;
    } else {
      return false;
    }
  }

  if (!g_oled.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR, true, false))
    return false;

  g_oled.invertDisplay(false);
  setOledContrastLocked(contrast);
  g_oled.setTextWrap(false);
  g_oled.setTextColor(SSD1306_WHITE);
  g_oled.clearDisplay();
  g_oled.display();
  oled_bus_epoch_out = g_i2c_bus_epoch;
  return true;
}

static BmpErr initBmp280Locked(uint32_t &bmp_bus_epoch_out,
                               uint8_t &chip_id_out) {
  ensureI2CBusLocked(false);

  if (!probeI2cAckLocked(BMP280_ADDR)) {
    if (shouldRecoverSharedBusLocked(BMP280_ADDR, OLED_ADDR) &&
        ensureI2CBusLocked(true)) {
      if (!probeI2cAckLocked(BMP280_ADDR))
        return BMP_ERR_NO_ACK;
    } else {
      return BMP_ERR_NO_ACK;
    }
  }

  uint8_t chip_id = 0;
  if (!readI2cReg8Locked(BMP280_ADDR, BMP280_REGISTER_CHIPID, chip_id)) {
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

  bmp_bus_epoch_out = g_i2c_bus_epoch;
  return BMP_OK;
}

static BmpErr readBmp280Locked(float &temp_out, float &press_hpa_out) {
  if (!probeI2cAckLocked(BMP280_ADDR)) {
    return BMP_ERR_NO_ACK;
  }

  uint8_t ctrl = 0;
  if (!readI2cReg8Locked(BMP280_ADDR, BMP280_REGISTER_CONTROL, ctrl)) {
    return BMP_ERR_NO_ACK;
  }
  if ((ctrl & 0x03) != Adafruit_BMP280::MODE_NORMAL) {
    return BMP_ERR_BAD_MODE; // Sensor reset itself to sleep/forced
  }

  float t = g_bmp.readTemperature();
  float p_pa = g_bmp.readPressure();
  float p_hpa = p_pa * 0.01f;

  if (!isfinite(t) || !isfinite(p_hpa) || t < -40.0f || t > 85.0f ||
      p_hpa < 300.0f || p_hpa > 1100.0f) {
    return BMP_ERR_RANGE;
  }

  temp_out = t;
  press_hpa_out = p_hpa;
  return BMP_OK;
}

static void drawFrameAndRivets(int fx, int fy) {
  g_oled.drawRoundRect(fx, fy, 124, 62, 5, SSD1306_WHITE);
  g_oled.drawPixel(fx + 3, fy + 3, SSD1306_WHITE);
  g_oled.drawPixel(fx + 120, fy + 3, SSD1306_WHITE);
  g_oled.drawPixel(fx + 3, fy + 58, SSD1306_WHITE);
  g_oled.drawPixel(fx + 120, fy + 58, SSD1306_WHITE);
}

static void drawOrnamentalDivider(int fx, int y) {
  for (int x = fx + 8; x <= fx + 54; x += 3)
    g_oled.drawPixel(x, y, SSD1306_WHITE);
  for (int x = fx + 70; x <= fx + 115; x += 3)
    g_oled.drawPixel(x, y, SSD1306_WHITE);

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
    g_oled.fillRect(cx - 1, (top_y + 15) - fill_h, 3, fill_h + 1,
                    SSD1306_WHITE);
  }
  g_oled.drawFastHLine(cx + 5, top_y + 3, 2, SSD1306_WHITE);
  g_oled.drawFastHLine(cx + 5, top_y + 7, 2, SSD1306_WHITE);
  g_oled.drawFastHLine(cx + 5, top_y + 11, 2, SSD1306_WHITE);
}

static void drawDropletIcon(int cx, int top_y, float level01, uint8_t frame) {
  const int tip_y = top_y;
  const int cy = top_y + 13;

  g_oled.fillTriangle(cx, tip_y, cx - 5, cy - 3, cx + 5, cy - 3, SSD1306_WHITE);
  g_oled.fillCircle(cx, cy, 6, SSD1306_WHITE);

  g_oled.fillTriangle(cx, tip_y + 2, cx - 4, cy - 3, cx + 4, cy - 3,
                      SSD1306_BLACK);
  g_oled.fillCircle(cx, cy, 4, SSD1306_BLACK);

  float lvl = clamp01(level01);
  int base_surf_y = (cy + 4) - (int)lroundf(lvl * 12.0f);
  bool show_wave = (lvl > 0.04f && lvl < 0.96f);

  for (int dx = -4; dx <= 4; ++dx) {
    int wave =
        show_wave ? (int)lroundf(sinf(dx * 0.9f + frame * 0.7f) * 1.0f) : 0;
    int start_y = base_surf_y + wave;
    if (start_y < tip_y + 3)
      start_y = tip_y + 3;

    for (int y = start_y; y <= cy + 4; ++y) {
      bool inside = false;
      if (y >= cy - 2) {
        int dy = y - cy;
        inside = (dx * dx + dy * dy) <= 16;
      } else {
        int max_hw = ((y - (tip_y + 2)) * 4) / 9;
        inside = abs(dx) <= max_hw;
      }
      if (inside)
        g_oled.drawPixel(cx + dx, y, SSD1306_WHITE);
    }
  }

  int glint_y = cy - 1;
  bool glint_filled = (glint_y >= base_surf_y);
  g_oled.drawPixel(cx - 2, glint_y,
                   glint_filled ? SSD1306_BLACK : SSD1306_WHITE);
}

static void drawRadialGauge(int cx, int cy, int r, float level01) {
  float lvl = clamp01(level01);
  const float start_deg = 135.0f;
  const float sweep_deg = 270.0f;
  float target_deg = start_deg + lvl * sweep_deg;

  for (float deg = start_deg; deg <= start_deg + sweep_deg + 0.1f;
       deg += 15.0f) {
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
                    cy + (int)lroundf(sinf(start_deg * 0.01745329f) * r), 1,
                    SSD1306_WHITE);
  g_oled.fillCircle(
      cx + (int)lroundf(cosf((start_deg + sweep_deg) * 0.01745329f) * r),
      cy + (int)lroundf(sinf((start_deg + sweep_deg) * 0.01745329f) * r), 1,
      SSD1306_WHITE);

  float needle_rad = target_deg * 0.01745329f;
  g_oled.drawLine(cx, cy, cx + (int)lroundf(cosf(needle_rad) * (r - 3)),
                  cy + (int)lroundf(sinf(needle_rad) * (r - 3)), SSD1306_WHITE);
  g_oled.fillCircle(cx, cy, 2, SSD1306_WHITE);
}

static void drawTempRow(int fx, int row_top, bool has_reading, int temp_floor_c,
                        float eased_lvl) {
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
    int whole = tenths / 10;
    int frac = tenths % 10;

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
                            uint8_t frame, int8_t dx, int8_t dy,
                            bool swap_rows) {
  int fx = 2 + dx;
  int fy = 1 + dy;

  g_oled.clearDisplay();
  drawFrameAndRivets(fx, fy);
  drawOrnamentalDivider(fx, fy + 31);

  if (!swap_rows) {
    drawTempRow(fx, fy + 3, has_reading, temp_floor_c, eased_temp_lvl);
    drawHumRow(fx, fy + 34, has_reading, hum_pct, eased_hum_lvl, frame);
  } else {
    drawHumRow(fx, fy + 3, has_reading, hum_pct, eased_hum_lvl, frame);
    drawTempRow(fx, fy + 34, has_reading, temp_floor_c, eased_temp_lvl);
  }
}

static void drawBaroIcon(int cx, int cy, int r, float level01) {
  // Classic pocket barometer hanging ring + dial bezel
  g_oled.drawCircle(cx, cy - r - 2, 2, SSD1306_WHITE);
  g_oled.drawCircle(cx, cy, r, SSD1306_WHITE);

  for (int deg = 135; deg <= 405; deg += 45) {
    float rad = (float)deg * 0.01745329f;
    g_oled.drawPixel(cx + (int)lroundf(cosf(rad) * (r - 2)),
                     cy + (int)lroundf(sinf(rad) * (r - 2)), SSD1306_WHITE);
  }

  float needle_rad = (135.0f + clamp01(level01) * 270.0f) * 0.01745329f;
  g_oled.drawLine(cx, cy, cx + (int)lroundf(cosf(needle_rad) * (r - 2)),
                  cy + (int)lroundf(sinf(needle_rad) * (r - 2)), SSD1306_WHITE);
  g_oled.fillCircle(cx, cy, 1, SSD1306_WHITE);
}

static void composePressureFrame(bool bmp_has_reading, float pressure_hpa,
                                 float eased_press_lvl, int8_t dx, int8_t dy) {
  int fx = 2 + dx;
  int fy = 1 + dy;

  g_oled.clearDisplay();
  drawFrameAndRivets(fx, fy);
  drawOrnamentalDivider(fx, fy + 27);

  // Top strip: pocket barometer icon, label, and radial gauge
  drawBaroIcon(fx + 16, fy + 15, 6, eased_press_lvl);
  g_oled.setTextSize(1);
  g_oled.setCursor(fx + 31, fy + 11);
  g_oled.print("BAROMETRIC");
  drawRadialGauge(fx + 105, fy + 14, 8, eased_press_lvl);

  bool valid = bmp_has_reading && isfinite(pressure_hpa);

  if (!valid) {
    const int sx = fx + 15;
    g_oled.setTextSize(3);
    g_oled.setCursor(sx, fy + 34);
    g_oled.print("----");
    g_oled.fillRect(sx + 71, fy + 52, 2, 2, SSD1306_WHITE);
    g_oled.setTextSize(1);
    g_oled.setCursor(sx + 75, fy + 33);
    g_oled.print("hPa");
    g_oled.setTextSize(2);
    g_oled.setCursor(sx + 75, fy + 41);
    g_oled.print('-');
  } else {
    int tenths = (int)lroundf(constrain(pressure_hpa, 0.0f, 1999.9f) * 10.0f);
    int whole = constrain(tenths / 10, 0, 1999);
    int frac = tenths % 10;

    char pbuf[12];
    snprintf(pbuf, sizeof(pbuf), "%d", whole);
    int whole_w = (int)strlen(pbuf) * 18 - 3;
    int total_w = whole_w + 25; // gap(3) + dot(2) + gap(3) + "hPa"(17)
    int sx = fx + (124 - total_w) / 2;

    g_oled.setTextSize(3);
    g_oled.setCursor(sx, fy + 34);
    g_oled.print(pbuf);

    g_oled.fillRect(sx + whole_w + 3, fy + 52, 2, 2, SSD1306_WHITE);
    g_oled.setTextSize(1);
    g_oled.setCursor(sx + whole_w + 8, fy + 33);
    g_oled.print("hPa");
    g_oled.setTextSize(2);
    g_oled.setCursor(sx + whole_w + 8, fy + 41);
    g_oled.print(frac);
  }
}

static void composeBmpErrorFrame(uint32_t fail_count, BmpErr bmp_err,
                                 uint8_t frame, int8_t dx, int8_t dy) {
  int fx = 2 + dx;
  int fy = 1 + dy;

  g_oled.clearDisplay();
  g_oled.drawRoundRect(fx, fy, 124, 62, 5, SSD1306_WHITE);
  if ((frame / 2) % 2 == 0) {
    g_oled.drawRoundRect(fx + 2, fy + 2, 120, 58, 4, SSD1306_WHITE);
  }

  g_oled.fillTriangle(fx + 22, fy + 9, fx + 6, fy + 37, fx + 38, fy + 37,
                      SSD1306_WHITE);
  g_oled.fillRect(fx + 21, fy + 18, 3, 10, SSD1306_BLACK);
  g_oled.fillRect(fx + 21, fy + 31, 3, 3, SSD1306_BLACK);

  g_oled.setTextSize(2);
  g_oled.setCursor(fx + 46, fy + 7);
  g_oled.print("ERROR");

  g_oled.setTextSize(1);
  g_oled.setCursor(fx + 46, fy + 24);
  g_oled.print("BMP280 FAULT");

  g_oled.setCursor(fx + 46, fy + 33);
  g_oled.print(bmpErrStr(bmp_err));

  for (int x = fx + 8; x <= fx + 115; x += 3)
    g_oled.drawPixel(x, fy + 44, SSD1306_WHITE);
  char fbuf[20];
  snprintf(fbuf, sizeof(fbuf), "FAILS:%lu --hPa", (unsigned long)fail_count);
  g_oled.setCursor(fx + 8, fy + 49);
  g_oled.print(fbuf);
}

static void composeOtaFrame(int8_t dx, int8_t dy) {
  int fx = 2 + dx;
  int fy = 1 + dy;

  g_oled.clearDisplay();
  drawFrameAndRivets(fx, fy);
  drawOrnamentalDivider(fx, fy + 33);

  g_oled.setTextSize(2);
  g_oled.setCursor(fx + 20, fy + 10);
  g_oled.print("OTA ...");

  g_oled.setTextSize(1);
  g_oled.setCursor(fx + 17, fy + 43);
  g_oled.print("UPDATING FIRMWARE");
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

  g_oled.fillTriangle(fx + 22, fy + 9, fx + 6, fy + 37, fx + 38, fy + 37,
                      SSD1306_WHITE);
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

  for (int x = fx + 8; x <= fx + 115; x += 3)
    g_oled.drawPixel(x, fy + 44, SSD1306_WHITE);
  char fbuf[24];
  snprintf(fbuf, sizeof(fbuf), "FAILS:%lu  --C --.-%%",
           (unsigned long)fail_count);
  g_oled.setCursor(fx + 8, fy + 49);
  g_oled.print(fbuf);
}

static void overlayCurtainMask(int x_start, int x_end, int lead_x,
                               bool checkerboard_only) {
  if (x_start < 0)
    x_start = 0;
  if (x_end > OLED_WIDTH)
    x_end = OLED_WIDTH;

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
      if (px >= 0 && px < OLED_WIDTH)
        g_oled.drawPixel(px, y, SSD1306_WHITE);
    }
  }
}

// ============================================================================
// 9. COMMAND HANDLERS & DIAGNOSTICS (OPTIONAL HTTP API & SERIAL CLI)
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
      "{\"ok\":true,\"device\":\"%s\",\"fw_version\":\"%s\","
      "\"wifi\":%s,\"internet\":%s,\"ntp_synced\":%s,\"rssi\":%d,"
      "\"temp_c\":%s,\"temp_raw_c\":%s,\"temp_source\":\"dht22\",\"humidity_"
      "pct\":%s,"
      "\"sensor_ok\":%s,\"sensor_fail_count\":%lu,\"dht_err\":\"%s\","
      "\"bmp_ok\":%s,\"bmp_chip_id\":\"0x%02X\",\"bmp_fail_count\":%lu,\"bmp_"
      "err\":\"%s\","
      "\"bmp_temp_c\":%s,\"temp_delta_c\":%s,"
      "\"pressure_hpa\":%s,\"sea_level_hpa\":%s,\"altitude_m\":%s,"
      "\"baro_ref\":\"%s\",\"baro_ref_elev_m\":%.1f,"
      "\"oled_ok\":%s,\"ota_active\":%s,"
      "\"reset_reason\":%d,\"reset_name\":\"%s\",\"uptime_s\":%lu,"
      "\"free_heap\":%lu,\"min_free_heap\":%lu,"
      "\"alert_q\":%u,\"telem_q\":%u,"
      "\"sent\":%lu,\"failed_posts\":%lu,\"dropped\":%lu,"
      "\"stack_hwm_b\":{\"sensor\":%lu,\"display\":%lu,\"led\":%lu,"
      "\"net_wdt\":%lu,\"telemetry\":%lu,\"control\":%lu}}",
      DEVICE_ID, FW_VERSION, s.wifi_up ? "true" : "false",
      s.internet_up ? "true" : "false", isTimeSynced() ? "true" : "false",
      (int)s.wifi_rssi, temp_str, raw_str, hum_str,
      (!s.sensor_fault && s.has_reading) ? "true" : "false",
      (unsigned long)s.sensor_fail_count, dhtErrStr(s.last_dht_err),
      (!s.bmp_fault && s.bmp_has_reading) ? "true" : "false",
      (unsigned)s.bmp_chip_id, (unsigned long)s.bmp_fail_count,
      bmpErrStr(s.last_bmp_err), bmp_temp_str, delta_str, bmp_p_str,
      bmp_slp_str, bmp_alt_str, BMP280_REF_NAME, BMP280_REF_ELEVATION_M,
      s.oled_ok ? "true" : "false", isOtaInProgress() ? "true" : "false",
      s.last_reset_reason, resetReasonStr(s.last_reset_reason),
      (unsigned long)(millis() / 1000UL), (unsigned long)ESP.getFreeHeap(),
      (unsigned long)ESP.getMinFreeHeap(),
      (unsigned)uxQueueMessagesWaiting(g_alert_queue),
      (unsigned)uxQueueMessagesWaiting(g_telem_queue),
      (unsigned long)s.sent_events, (unsigned long)s.failed_posts,
      (unsigned long)s.dropped_events,
      (unsigned long)stackHwmBytes(g_task_sensor),
      (unsigned long)stackHwmBytes(g_task_display),
      (unsigned long)stackHwmBytes(g_task_led),
      (unsigned long)stackHwmBytes(g_task_net_wdt),
      (unsigned long)stackHwmBytes(g_task_telemetry),
      (unsigned long)stackHwmBytes(g_task_control));
  if (written < 0 || (size_t)written >= len) {
    snprintf(out, len,
             "{\"ok\":false,\"error\":\"status_response_too_large\"}");
  }
}

#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
static void executeCommand(const char *raw_cmd, char *resp_out,
                           size_t resp_len) {
  if (strcasecmp(raw_cmd, "status") == 0 || strcasecmp(raw_cmd, "diag") == 0) {
    formatStatusJson(resp_out, resp_len);
  } else if (strcasecmp(raw_cmd, "reboot") == 0) {
    RebootResult r = scheduleReboot(500, 2000, false);
    if (r == REBOOT_SCHEDULED) {
      LOGW("CMD", "Manual reboot scheduled.");
      emitEvent("system.reboot", "warn", "{\"reason\":\"manual_cmd\"}");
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
#endif

#if ENABLE_HTTP_SERVER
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
  return strcmp(hdr, expected) == 0;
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

static esp_err_t httpRebootHandler(httpd_req_t *req) {
  if (!isAuthorizedHttpReq(req)) {
    return sendJsonResp(req, "401 Unauthorized",
                        "{\"ok\":false,\"error\":\"unauthorized\"}", true);
  }
  char buf[128];
  executeCommand("reboot", buf, sizeof(buf));
  const char *status = (strstr(buf, "\"ota_in_progress\"") != nullptr)
                           ? "409 Conflict"
                           : "200 OK";
  return sendJsonResp(req, status, buf, true);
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
  cfg.max_uri_handlers = 4;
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
  const httpd_uri_t uri_reboot = {"/reboot", HTTP_POST, httpRebootHandler,
                                  nullptr};
  httpd_register_uri_handler(g_httpd, &uri_health);
  httpd_register_uri_handler(g_httpd, &uri_status);
  httpd_register_uri_handler(g_httpd, &uri_reboot);
#if ENABLE_OTA
  const httpd_uri_t uri_update = {"/update", HTTP_POST, httpUpdateHandler,
                                  nullptr};
  httpd_register_uri_handler(g_httpd, &uri_update);
#endif
  LOGI("HTTPD", "esp_http_server started on port 80 (recv_timeout=%lus).",
       (unsigned long)HTTPD_IO_TIMEOUT_SEC);
}
#endif

// ============================================================================
// 10. FREERTOS TASKS (ALL PINNED TO CORE 0 ON SINGLE-CORE ESP32-C3)
// ============================================================================

// --- TASK A: DHT22 (primary temp/hum) + BMP280 (baro + temp compare) ---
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
  wdtRegisterCurrentTask("sensor");
  dhtInit();

  // DHT22 rolling state
  float t_win[MEDIAN_WINDOW] = {0};
  float h_win[MEDIAN_WINDOW] = {0};
  size_t win_idx = 0, win_count = 0;
  uint32_t consec_fails = 0;
  bool fault_reported = false;
  uint32_t last_dht_sent_epoch = 0;
  uint32_t last_dht_report_ms = 0;
  bool dht_has_valid = false;
  float dht_med_t_last = NAN;
  float dht_med_h_last = NAN;
  int dht_floor_last = 0;

  // BMP280 rolling state (sole logical owner of g_bmp; Wire guarded by
  // g_i2c_mux)
  float bmp_t_win[MEDIAN_WINDOW] = {0};
  float bmp_p_win[MEDIAN_WINDOW] = {0};
  size_t bmp_idx = 0, bmp_count = 0;
  bool bmp_ready = false;
  uint32_t bmp_bus_epoch = 0;
  uint8_t bmp_chip_id = 0;
  uint32_t bmp_consec_fails = 0;
  uint32_t bmp_busy_skips = 0;
  bool bmp_fault_reported = false;
  uint32_t last_bmp_sent_epoch = 0;
  uint32_t last_bmp_report_ms = 0;

  delayWithWdt(SENSOR_BOOT_DELAY_MS, false);

  for (;;) {
    esp_task_wdt_reset();

    if (isOtaInProgress()) {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }

    // ------------------------------------------------------------------
    // 1. Poll DHT22 (GPIO 5 open-drain — does NOT hold g_i2c_mux)
    // ------------------------------------------------------------------
    float raw_t = NAN, raw_h = NAN;
    DhtErr err = readDht22Safe(raw_t, raw_h);
    bool dht_ok_now = (err == DHT_OK);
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
      dht_floor_last = floorTempC(dht_med_t_last);
      dht_has_valid = true;
    } else {
      consec_fails++;
      if (consec_fails == DHT_FAIL_ALERT_THRESHOLD && !fault_reported) {
        fault_reported = true;
        dht_just_faulted = true;
        dhtInit();
      } else if (consec_fails > 0 && (consec_fails % 24 == 0)) {
        dhtInit();
      }
    }

    // ------------------------------------------------------------------
    // 2. Poll BMP280 on shared I2C bus (under g_i2c_mux, never holding
    // g_state_mux)
    // ------------------------------------------------------------------
    BmpErr bmp_err = BMP_ERR_BUS_BUSY;
    float bmp_raw_t = NAN;
    float bmp_raw_p = NAN;
    uint8_t seen_chip_id = bmp_chip_id;
    bool bmp_inited_now = false;

    if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_SENSOR_WAIT_MS)) ==
        pdTRUE) {
      if (!g_i2c_bus_ready || bmp_bus_epoch != g_i2c_bus_epoch) {
        bmp_ready = false;
      }
      if (!bmp_ready) {
        BmpErr init_err = initBmp280Locked(bmp_bus_epoch, seen_chip_id);
        if (init_err == BMP_OK) {
          bmp_ready = true;
          bmp_chip_id = seen_chip_id;
          bmp_inited_now = true;
          bmp_err = readBmp280Locked(bmp_raw_t, bmp_raw_p);
        } else {
          bmp_err = init_err;
        }
      } else {
        bmp_err = readBmp280Locked(bmp_raw_t, bmp_raw_p);
        if (bmp_err == BMP_ERR_NO_ACK || bmp_err == BMP_ERR_BAD_MODE) {
          bmp_ready = false;
        }
      }
      xSemaphoreGive(g_i2c_mux);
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
      bmp_busy_skips = 0;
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
    } else if (bmp_err != BMP_ERR_BUS_BUSY) {
      bmp_busy_skips = 0;
      bmp_consec_fails++;
      if (bmp_consec_fails == BMP_FAIL_ALERT_THRESHOLD && !bmp_fault_reported) {
        bmp_fault_reported = true;
        bmp_just_faulted = true;
      }
    } else {
      bmp_busy_skips++;
      LOGD("BMP280", "I2C mutex busy; skipped poll (%lu).",
           (unsigned long)bmp_busy_skips);
      if (bmp_busy_skips == BMP_BUSY_FAULT_THRESHOLD && !bmp_fault_reported) {
        bmp_fault_reported = true;
        bmp_just_faulted = true;
      }
    }

    // ------------------------------------------------------------------
    // 3. Emit fault/recovery alerts (outside all mutexes)
    // ------------------------------------------------------------------
    if (dht_just_recovered) {
      LOGI("DHT22", "Sensor recovered.");
      emitEvent("sensor.recovered", "info", "{\"sensor\":\"dht22\"}");
    } else if (dht_just_faulted) {
      LOGE("DHT22",
           "Fault (%s) after %lu consecutive fails. Re-initializing pin.",
           dhtErrStr(err), (unsigned long)consec_fails);
      char fdata[64];
      snprintf(fdata, sizeof(fdata), "{\"sensor\":\"dht22\",\"reason\":\"%s\"}",
               dhtErrStr(err));
      emitEvent("sensor.fault", "error", fdata);
    } else if (!dht_ok_now) {
      LOGD("DHT22", "Read failed (%s) count=%lu", dhtErrStr(err),
           (unsigned long)consec_fails);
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
    } else if (!bmp_ok_now && bmp_err != BMP_ERR_BUS_BUSY) {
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

    // ------------------------------------------------------------------
    // 4. Snapshot into g_state atomically (DHT22 remains final temp source)
    // ------------------------------------------------------------------
    bool wifi_up = false;
    int8_t rssi_cache = 0;
    uint32_t wifi_epoch = 0;
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (dht_ok_now) {
        g_state.has_reading = true;
        g_state.sensor_fault = false;
        g_state.temp_raw_c = dht_med_t_last;
        g_state.temp_floor_c = dht_floor_last;
        g_state.hum_pct = dht_med_h_last;
        g_state.sensor_fail_count = 0;
        g_state.last_dht_err = DHT_OK;
      } else {
        g_state.sensor_fail_count = consec_fails;
        g_state.last_dht_err = err;
        if (consec_fails >= DHT_FAIL_ALERT_THRESHOLD) {
          g_state.sensor_fault = true;
        }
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
      } else if (bmp_err != BMP_ERR_BUS_BUSY) {
        g_state.bmp_ok = false;
        g_state.bmp_fail_count = bmp_consec_fails;
        g_state.last_bmp_err = bmp_err;
        g_state.bmp_chip_id = seen_chip_id;
        if (bmp_consec_fails >= BMP_FAIL_ALERT_THRESHOLD) {
          g_state.bmp_fault = true;
          g_state.temp_delta_c = NAN;
        }
      } else if (bmp_busy_skips >= BMP_BUSY_FAULT_THRESHOLD) {
        g_state.bmp_ok = false;
        g_state.bmp_fail_count = bmp_busy_skips;
        g_state.last_bmp_err = BMP_ERR_BUS_BUSY;
        g_state.bmp_fault = true;
        g_state.temp_delta_c = NAN;
      }

      wifi_up = g_state.wifi_up;
      rssi_cache = g_state.wifi_rssi;
      wifi_epoch = g_state.wifi_connect_epoch;
      xSemaphoreGive(g_state_mux);
    }

    // ------------------------------------------------------------------
    // 5. Emit separate telemetry events + temperature comparison log
    // ------------------------------------------------------------------
    uint32_t now = millis();
    bool dht_due =
        dht_ok_now && ((wifi_epoch != last_dht_sent_epoch) ||
                       (now - last_dht_report_ms >= SENSOR_REPORT_MS));
    bool bmp_due =
        bmp_ok_now && ((wifi_epoch != last_bmp_sent_epoch) ||
                       (now - last_bmp_report_ms >= SENSOR_REPORT_MS));

    if (wifi_up && dht_due) {
      last_dht_sent_epoch = wifi_epoch;
      last_dht_report_ms = now;
      char data[96];
      snprintf(data, sizeof(data),
               "{\"temp_c\":%d,\"humidity_pct\":%.1f,\"rssi\":%d}",
               dht_floor_last, dht_med_h_last, (int)rssi_cache);
      emitEvent("telemetry.dht22", "info", data);
      LOGD("DHT22",
           "Queued telemetry.dht22 temp_c=%d (raw=%.1f) hum=%.1f%% rssi=%d",
           dht_floor_last, dht_med_t_last, dht_med_h_last, (int)rssi_cache);
    }

    if (wifi_up && bmp_due) {
      last_bmp_sent_epoch = wifi_epoch;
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
      snprintf(bdata, sizeof(bdata),
               "{\"temp_c\":%.1f,\"pressure_hpa\":%.1f,\"sea_level_hpa\":%.1f,"
               "\"altitude_m\":%.1f,\"ref\":\"%s\",\"dht_temp_c\":%s,"
               "\"temp_delta_c\":%s,\"rssi\":%d}",
               bmp_med_t, bmp_med_p_hpa, bmp_slp_hpa, bmp_alt_m,
               BMP280_REF_NAME, dht_t_str, delta_str, (int)rssi_cache);
      emitEvent("telemetry.bmp280", "info", bdata);

      if (isfinite(temp_delta_c)) {
        if (fabsf(temp_delta_c) >= TEMP_DIFF_WARN_C) {
          LOGW("CMP",
               "Temp drift: final(DHT22)=%dC (raw=%.1fC) | BMP280=%.1fC | "
               "delta=%+.1fC | P=%.1fhPa SLP=%.1fhPa (%s %.0fm)",
               dht_floor_last, dht_med_t_last, bmp_med_t, temp_delta_c,
               bmp_med_p_hpa, bmp_slp_hpa, BMP280_REF_NAME,
               BMP280_REF_ELEVATION_M);
        } else {
          LOGI("CMP",
               "Temp compare: final(DHT22)=%dC (raw=%.1fC) | BMP280=%.1fC | "
               "delta=%+.1fC | P=%.1fhPa SLP=%.1fhPa (%s %.0fm)",
               dht_floor_last, dht_med_t_last, bmp_med_t, temp_delta_c,
               bmp_med_p_hpa, bmp_slp_hpa, BMP280_REF_NAME,
               BMP280_REF_ELEVATION_M);
        }
      } else {
        LOGI("BMP280",
             "Queued telemetry.bmp280 T=%.1fC P=%.1fhPa SLP=%.1fhPa Alt=%.1fm "
             "(%s)",
             bmp_med_t, bmp_med_p_hpa, bmp_slp_hpa, bmp_alt_m, BMP280_REF_NAME);
      }
    }

    delayWithWdt(SENSOR_POLL_MS, false);
  }
}

// --- TASK B: Decorative SSD1306 Display + Anti-Burn-In Engine ---
static void displayTask(void *) {
  wdtRegisterCurrentTask("display");

  uint8_t active_contrast =
      isNightHoursIst() ? OLED_CONTRAST_NIGHT : OLED_CONTRAST_DAY;
  bool oled_ready = false;
  uint32_t oled_bus_epoch = 0;

  if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS * 2)) ==
      pdTRUE) {
    oled_ready = initOledLocked(active_contrast, oled_bus_epoch);
    xSemaphoreGive(g_i2c_mux);
  }
  if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
    g_state.oled_ok = oled_ready;
    xSemaphoreGive(g_state_mux);
  }
  if (!oled_ready) {
    LOGE("OLED", "SSD1306 init failed at 0x%02X (SDA=%u SCL=%u). Will retry.",
         OLED_ADDR, I2C_SDA_PIN, I2C_SCL_PIN);
  }

  uint32_t last_retry_ms = millis();
  uint32_t last_health_ms = millis();
  uint32_t last_contrast_ms = millis();
  uint32_t last_orbit_ms = millis();
  uint32_t last_anim_ms = millis();
  uint32_t page_start_ms = millis();

  uint8_t ack_fails = 0;
  uint8_t frame = 0;
  size_t orbit_idx = 0;
  bool swap_rows = false;
  bool show_pressure = false;
  bool ota_drawn = false;
  bool anim_active = false;
  bool invert_pending = false;
  int anim_step = 0;
  float eased_temp_lvl = 0.0f;
  float eased_hum_lvl = 0.0f;
  float eased_press_lvl = 0.0f;

  bool last_page_was_press = false;
  bool last_p_fault = false;
  bool last_p_valid = false;
  int last_p_tenths = 0;
  int last_p_lvl_q = -1;
  int8_t last_p_dx = 0;
  int8_t last_p_dy = 0;
  uint32_t last_p_fails = 0;
  uint8_t last_p_err = 0;
  uint8_t last_p_blink = 0;

  for (;;) {
    esp_task_wdt_reset();
    uint32_t now = millis();

    if (!oled_ready) {
      if (now - last_retry_ms >= OLED_RETRY_MS) {
        last_retry_ms = now;
        active_contrast =
            isNightHoursIst() ? OLED_CONTRAST_NIGHT : OLED_CONTRAST_DAY;
        if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS *
                                                    2)) == pdTRUE) {
          oled_ready = initOledLocked(active_contrast, oled_bus_epoch);
          xSemaphoreGive(g_i2c_mux);
        }
        if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
          g_state.oled_ok = oled_ready;
          xSemaphoreGive(g_state_mux);
        }
        if (oled_ready) {
          ack_fails = 0;
          show_pressure = false;
          last_page_was_press = false;
          invert_pending = false;
          page_start_ms = now;
          LOGI("OLED", "SSD1306 recovered.");
        }
      }
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }

    if (now - last_health_ms >= OLED_HEALTH_CHECK_MS) {
      last_health_ms = now;
      bool bus_reset = false;
      bool ack_ok = true;
      if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS)) ==
          pdTRUE) {
        if (!g_i2c_bus_ready || oled_bus_epoch != g_i2c_bus_epoch) {
          bus_reset = true;
        } else {
          ack_ok = probeI2cAckLocked(OLED_ADDR);
        }
        xSemaphoreGive(g_i2c_mux);
      }
      if (bus_reset) {
        oled_ready = false;
        anim_active = false;
        invert_pending = false;
        last_page_was_press = false;
        last_retry_ms = now - OLED_RETRY_MS; // Re-init immediately on next pass
        continue;
      }
      if (!ack_ok) {
        ack_fails++;
        if (ack_fails >= 2) {
          LOGW("OLED", "I2C ACK lost; scheduling re-init.");
          oled_ready = false;
          anim_active = false;
          invert_pending = false;
          last_page_was_press = false;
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
      uint8_t target =
          isNightHoursIst() ? OLED_CONTRAST_NIGHT : OLED_CONTRAST_DAY;
      if (target != active_contrast) {
        if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS)) ==
            pdTRUE) {
          if (g_i2c_bus_ready && oled_bus_epoch == g_i2c_bus_epoch) {
            setOledContrastLocked(target);
            active_contrast = target;
          }
          xSemaphoreGive(g_i2c_mux);
        }
      }
    }

    if (!anim_active && (now - last_orbit_ms >= OLED_ORBIT_STEP_MS)) {
      last_orbit_ms = now;
      orbit_idx = (orbit_idx + 1) % ORBIT_COUNT;
    }

    if (!anim_active && (now - last_anim_ms >= BURN_IN_ANIM_INTERVAL_MS)) {
      last_anim_ms = now;
      anim_active = true;
      anim_step = 0;
    }

    uint32_t page_dur_ms =
        show_pressure ? OLED_PRESS_PAGE_MS : OLED_ENV_PAGE_MS;
    if (!anim_active && (now - page_start_ms >= page_dur_ms)) {
      show_pressure = !show_pressure;
      page_start_ms = now;
    }

    bool has_reading = false, sensor_fault = false;
    int temp_floor_c = 0;
    float hum_pct = 0.0f;
    uint32_t fail_count = 0;
    DhtErr dht_err = DHT_OK;

    bool bmp_has_reading = false, bmp_fault = false;
    float bmp_pressure_hpa = NAN;
    uint32_t bmp_fail_count = 0;
    BmpErr bmp_err = BMP_OK;
    bool ota_active = isOtaInProgress();

    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      has_reading = g_state.has_reading;
      sensor_fault = g_state.sensor_fault;
      temp_floor_c = g_state.temp_floor_c; // DHT22 floored median
      hum_pct = g_state.hum_pct;
      fail_count = g_state.sensor_fail_count;
      dht_err = g_state.last_dht_err;

      bmp_has_reading = g_state.bmp_has_reading;
      bmp_fault = g_state.bmp_fault;
      bmp_pressure_hpa = g_state.bmp_pressure_hpa;
      bmp_fail_count = g_state.bmp_fail_count;
      bmp_err = g_state.last_bmp_err;
      xSemaphoreGive(g_state_mux);
    }

    if (ota_active) {
      if (!ota_drawn) {
        anim_active = false;
        invert_pending = false;
        last_page_was_press = false;
        composeOtaFrame(ORBIT_TABLE[orbit_idx].dx, ORBIT_TABLE[orbit_idx].dy);
        if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS)) ==
            pdTRUE) {
          if (g_i2c_bus_ready && oled_bus_epoch == g_i2c_bus_epoch) {
            g_oled.invertDisplay(false);
            g_oled.display();
            ota_drawn = true;
          } else {
            oled_ready = false;
          }
          xSemaphoreGive(g_i2c_mux);
        }
      }
      vTaskDelay(pdMS_TO_TICKS(OLED_FRAME_MS));
      continue;
    } else if (ota_drawn) {
      ota_drawn = false;
      page_start_ms = now;
    }

    float target_t = has_reading
                         ? clamp01(((float)temp_floor_c - TEMP_GAUGE_MIN_C) /
                                   (TEMP_GAUGE_MAX_C - TEMP_GAUGE_MIN_C))
                         : 0.0f;
    float target_h = has_reading ? clamp01(hum_pct / 100.0f) : 0.0f;
    float target_p = (bmp_has_reading && isfinite(bmp_pressure_hpa))
                         ? clamp01((bmp_pressure_hpa - PRESS_GAUGE_MIN_HPA) /
                                   (PRESS_GAUGE_MAX_HPA - PRESS_GAUGE_MIN_HPA))
                         : 0.0f;

    eased_temp_lvl += (target_t - eased_temp_lvl) * 0.35f;
    eased_hum_lvl += (target_h - eased_hum_lvl) * 0.35f;
    eased_press_lvl += (target_p - eased_press_lvl) * 0.35f;

    int8_t dx = ORBIT_TABLE[orbit_idx].dx;
    int8_t dy = ORBIT_TABLE[orbit_idx].dy;

    // Compose framebuffer in RAM without holding g_i2c_mux
    if (anim_active) {
      bool night = isNightHoursIst();
      bool do_invert = false;
      bool clear_invert = false;

      if (show_pressure) {
        if (bmp_fault)
          composeBmpErrorFrame(bmp_fail_count, bmp_err, frame, dx, dy);
        else
          composePressureFrame(bmp_has_reading, bmp_pressure_hpa,
                               eased_press_lvl, dx, dy);
      } else {
        if (sensor_fault)
          composeErrorFrame(fail_count, dht_err, frame, dx, dy);
        else
          composeEnvFrame(has_reading, temp_floor_c, hum_pct, eased_temp_lvl,
                          eased_hum_lvl, frame, dx, dy, swap_rows);
      }

      if (anim_step <= 10) {
        int cx = (anim_step * OLED_WIDTH) / 10;
        overlayCurtainMask(0, cx, cx, true);
      } else if (anim_step == 11) {
        swap_rows = !swap_rows;
        orbit_idx = (orbit_idx + 1) % ORBIT_COUNT;
        overlayCurtainMask(0, OLED_WIDTH, OLED_WIDTH - 1, true);
      } else if (anim_step <= 22) {
        int cx = OLED_WIDTH - (((anim_step - 12) * OLED_WIDTH) / 10);
        overlayCurtainMask(0, cx, cx, false);
      } else if (anim_step <= 33) {
        if (!night && anim_step == 23)
          invert_pending = true;
        if (invert_pending)
          do_invert = true;
      } else {
        invert_pending = false;
        clear_invert = true;
      }

      if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS)) ==
          pdTRUE) {
        if (g_i2c_bus_ready && oled_bus_epoch == g_i2c_bus_epoch) {
          if (do_invert) {
            g_oled.invertDisplay(true);
            invert_pending = false;
          } else if (clear_invert) {
            g_oled.invertDisplay(false);
            anim_active = false;
            last_page_was_press = false;
            page_start_ms = now;
          }
          g_oled.display();
        } else {
          oled_ready = false;
          anim_active = false;
          invert_pending = false;
          last_page_was_press = false;
        }
        xSemaphoreGive(g_i2c_mux);
        if (clear_invert && !anim_active) {
          anim_step++;
          frame++;
          vTaskDelay(pdMS_TO_TICKS(BURN_IN_STEP_MS));
          continue;
        }
      } else if (clear_invert) {
        // Retry clearing display inversion on next slice
        frame++;
        vTaskDelay(pdMS_TO_TICKS(BURN_IN_STEP_MS));
        continue;
      }

      last_page_was_press = false;
      anim_step++;
      frame++;
      vTaskDelay(pdMS_TO_TICKS(BURN_IN_STEP_MS));
      continue;
    }

    if (show_pressure) {
      bool p_valid = bmp_has_reading && isfinite(bmp_pressure_hpa);
      int p_tenths = p_valid ? (int)lroundf(bmp_pressure_hpa * 10.0f) : 0;
      int p_lvl_q = (int)lroundf(eased_press_lvl * 100.0f);
      uint8_t p_blink = (uint8_t)((frame / 2) % 2);

      bool unchanged =
          last_page_was_press && (last_p_fault == bmp_fault) &&
          (last_p_dx == dx) && (last_p_dy == dy) &&
          (bmp_fault
               ? (last_p_fails == bmp_fail_count &&
                  last_p_err == (uint8_t)bmp_err && last_p_blink == p_blink)
               : (last_p_valid == p_valid && last_p_tenths == p_tenths &&
                  last_p_lvl_q == p_lvl_q));

      if (unchanged) {
        frame++;
        vTaskDelay(pdMS_TO_TICKS(OLED_FRAME_MS));
        continue;
      }

      if (bmp_fault) {
        composeBmpErrorFrame(bmp_fail_count, bmp_err, frame, dx, dy);
      } else {
        composePressureFrame(bmp_has_reading, bmp_pressure_hpa, eased_press_lvl,
                             dx, dy);
      }

      if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS)) ==
          pdTRUE) {
        if (g_i2c_bus_ready && oled_bus_epoch == g_i2c_bus_epoch) {
          g_oled.display();
          last_page_was_press = true;
          last_p_fault = bmp_fault;
          last_p_valid = p_valid;
          last_p_tenths = p_tenths;
          last_p_lvl_q = p_lvl_q;
          last_p_dx = dx;
          last_p_dy = dy;
          last_p_fails = bmp_fail_count;
          last_p_err = (uint8_t)bmp_err;
          last_p_blink = p_blink;
        } else {
          oled_ready = false;
          last_page_was_press = false;
        }
        xSemaphoreGive(g_i2c_mux);
      } else {
        last_page_was_press = false;
      }

      frame++;
      vTaskDelay(pdMS_TO_TICKS(OLED_FRAME_MS));
      continue;
    } else {
      last_page_was_press = false;
      if (sensor_fault) {
        composeErrorFrame(fail_count, dht_err, frame, dx, dy);
      } else {
        composeEnvFrame(has_reading, temp_floor_c, hum_pct, eased_temp_lvl,
                        eased_hum_lvl, frame, dx, dy, swap_rows);
      }
    }

    if (xSemaphoreTake(g_i2c_mux, pdMS_TO_TICKS(I2C_MUX_DISPLAY_WAIT_MS)) ==
        pdTRUE) {
      if (g_i2c_bus_ready && oled_bus_epoch == g_i2c_bus_epoch) {
        g_oled.display();
      } else {
        oled_ready = false;
      }
      xSemaphoreGive(g_i2c_mux);
    }

    frame++;
    vTaskDelay(pdMS_TO_TICKS(OLED_FRAME_MS));
  }
}

// --- TASK C: RGB LED Connectivity Indicator ---
static void ledTask(void *) {
  wdtRegisterCurrentTask("led");
  bool red_on = true;
  uint32_t phase_start_ms = millis();
  int8_t last_mode = -1;

  for (;;) {
    esp_task_wdt_reset();

    bool net_up = false;
    bool ota_active = isOtaInProgress();
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
      net_up = g_state.internet_up;
      xSemaphoreGive(g_state_mux);
    }

    if (ota_active) {
      if (last_mode != 3) {
        setRGB(0, 0, LED_BRIGHTNESS); // Solid BLUE while OTA update is active
        last_mode = 3;
      }
      vTaskDelay(pdMS_TO_TICKS(LED_SLICE_MS));
      continue;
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
    if (last_mode >= 2 || last_mode == -1) {
      red_on = true;
      phase_start_ms = now;
    } else if (now - phase_start_ms >= dur) {
      red_on = !red_on;
      phase_start_ms = now;
    }

    int8_t target_mode = red_on ? 1 : 0;
    if (last_mode != target_mode) {
      if (red_on)
        setRGB(LED_BRIGHTNESS, 0, 0);
      else
        setRGB(0, 0, 0);
      last_mode = target_mode;
    }

    vTaskDelay(pdMS_TO_TICKS(LED_SLICE_MS));
  }
}

// --- TASK D: Sole Wi-Fi Owner + Internet Watchdog + Offline/NTP Rebound ---
static bool probeInternetOnce(size_t &last_good_idx,
                              uint32_t *rtt_ms_out = nullptr) {
  if (WiFi.status() != WL_CONNECTED ||
      WiFi.localIP() == IPAddress(0, 0, 0, 0)) {
    return false;
  }

  for (size_t offset = 0; offset < NUM_TARGETS; ++offset) {
    size_t idx = (last_good_idx + offset) % NUM_TARGETS;
    esp_task_wdt_reset();

    // Abort early if Wi-Fi dropped during an earlier target timeout
    if (WiFi.status() != WL_CONNECTED)
      return false;

    uint32_t t0 = millis();
    WiFiClient client;
    if (client.connect(FALLBACK_TARGETS[idx].ip, FALLBACK_TARGETS[idx].port,
                       PROBE_TIMEOUT_MS)) {
      uint32_t rtt = millis() - t0;
      client.stop();
      last_good_idx = idx;
      if (rtt_ms_out)
        *rtt_ms_out = rtt;
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return false;
}

static void startWifiSta() {
  WiFi.setTxPower(WIFI_TX_POWER); // Set TX power before starting STA join
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

static void serviceWifiAndNtp(bool &was_wifi_up, bool &ntp_was_synced,
                              uint32_t &wifi_backoff_ms,
                              uint32_t &last_wifi_try_ms,
                              uint32_t &last_ntp_kick_ms, bool internet_now) {
  IPAddress local_ip = WiFi.localIP();
  bool wifi_ok =
      (WiFi.status() == WL_CONNECTED) && (local_ip != IPAddress(0, 0, 0, 0));
  int8_t rssi = wifi_ok ? (int8_t)WiFi.RSSI() : 0;

  if (wifi_ok) {
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      g_state.wifi_up = true;
      g_state.net_reconfiguring = false;
      g_state.wifi_rssi = rssi;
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
      char ip_text[16];
      snprintf(ip_text, sizeof(ip_text), "%u.%u.%u.%u", (unsigned)local_ip[0],
               (unsigned)local_ip[1], (unsigned)local_ip[2],
               (unsigned)local_ip[3]);
      LOGI("NET", "Wi-Fi connected IP=%s RSSI=%d (NTP %s).", ip_text, (int)rssi,
           isTimeSynced() ? "synced" : "pending");
      emitEvent("wifi.connected", "info", "{\"tz\":\"IST-5:30\"}");
      // Give router ARP/gateway route a moment before launching the first TCP
      // probe
      vTaskDelay(pdMS_TO_TICKS(WIFI_PROBE_SETTLE_MS));
    }
  } else {
    if (was_wifi_up) {
      LOGW("WIFI", "Link lost (status=%d).", (int)WiFi.status());
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.wifi_up = false;
        g_state.wifi_rssi = 0;
        xSemaphoreGive(g_state_mux);
      }
      // Retry shortly after an unexpected drop rather than waiting full backoff
      last_wifi_try_ms =
          millis() - (wifi_backoff_ms > 2000 ? wifi_backoff_ms - 2000 : 0);
    } else if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
      g_state.wifi_up = false;
      g_state.wifi_rssi = 0;
      xSemaphoreGive(g_state_mux);
    }

    // Manual reconnect only (WiFi.setAutoReconnect(false) prevents state
    // races). Avoid interrupting an active association or DHCP handshake until
    // WIFI_ASSOC_GRACE_MS elapses.
    wl_status_t st = WiFi.status();
    bool assoc_in_flight =
        (st == WL_IDLE_STATUS) ||
        (st == WL_CONNECTED && local_ip == IPAddress(0, 0, 0, 0));
    uint32_t wait_ms = assoc_in_flight
                           ? max<uint32_t>(wifi_backoff_ms, WIFI_ASSOC_GRACE_MS)
                           : wifi_backoff_ms;
    if (!isOtaInProgress() && (millis() - last_wifi_try_ms >= wait_ms)) {
      last_wifi_try_ms = millis();
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.net_reconfiguring = true;
        xSemaphoreGive(g_state_mux);
      }
      vTaskDelay(
          pdMS_TO_TICKS(50)); // Let telemetryTask skip launching new POSTs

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
  } else if (!synced_now && internet_now &&
             (millis() - last_ntp_kick_ms >= NTP_RETRY_MS)) {
    LOGW("NTP", "Still unsynced with internet up; retrying SNTP.");
    configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
    last_ntp_kick_ms = millis();
  }
  ntp_was_synced = synced_now;
}

static void netWatchdogTask(void *) {
  wdtRegisterCurrentTask("net_wdt");

  bool was_wifi_up = false;
  bool ntp_was_synced = isTimeSynced();
  bool ever_online = false;
  bool internet_now = false;
  uint8_t consec_fails = 0;
  size_t last_good_target = 0;
  uint32_t first_fail_ms = 0;
  uint32_t wifi_backoff_ms = WIFI_BACKOFF_INIT_MS;
  uint32_t last_wifi_try_ms = millis();
  uint32_t last_ntp_kick_ms = millis();

  for (;;) {
    esp_task_wdt_reset();
    if (isOtaInProgress()) {
      vTaskDelay(pdMS_TO_TICKS(200));
      continue;
    }
    serviceWifiAndNtp(was_wifi_up, ntp_was_synced, wifi_backoff_ms,
                      last_wifi_try_ms, last_ntp_kick_ms, internet_now);

    uint32_t probe_rtt_ms = 0;
    if (probeInternetOnce(last_good_target, &probe_rtt_ms)) {
      internet_now = true;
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
        IPAddress ok_ip = FALLBACK_TARGETS[last_good_target].ip;
        LOGI("NET",
             "Internet verified online via %u.%u.%u.%u:%u in %lums "
             "(uptime=%lus) -> RGB solid GREEN.",
             (unsigned)ok_ip[0], (unsigned)ok_ip[1], (unsigned)ok_ip[2],
             (unsigned)ok_ip[3],
             (unsigned)FALLBACK_TARGETS[last_good_target].port,
             (unsigned long)probe_rtt_ms, (unsigned long)boot_wait_s);
        if (boot_wait_s >= 30) {
          char data[64];
          snprintf(data, sizeof(data),
                   "{\"downtime_s\":%lu,\"from_boot\":true}",
                   (unsigned long)boot_wait_s);
          emitEvent("net.restored", "info", data);
        }
      } else if (consec_fails > 0) {
        LOGI("NET", "Transient recovered after %u failed probe(s) (rtt=%lums).",
             consec_fails, (unsigned long)probe_rtt_ms);
      }

      consec_fails = 0;
      delayWithWdt(CHECK_INTERVAL_MS, false);
      continue;
    }

    internet_now = false;
    if (!ever_online) {
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.internet_up = false;
        xSemaphoreGive(g_state_mux);
      }
      vTaskDelay(pdMS_TO_TICKS(OUTAGE_REBOUND_POLL_MS));
      continue;
    }

    if (consec_fails == 0)
      first_fail_ms = millis();
    consec_fails++;
    LOGW("NET", "PROBE FAILED: Attempt %u/%u (wifi_status=%d rssi=%d)",
         consec_fails, FAIL_THRESHOLD, (int)WiFi.status(),
         was_wifi_up ? (int)WiFi.RSSI() : 0);

    if (consec_fails < FAIL_THRESHOLD) {
      delayWithWdt(CHECK_INTERVAL_MS, false);
      continue;
    }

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
      serviceWifiAndNtp(was_wifi_up, ntp_was_synced, wifi_backoff_ms,
                        last_wifi_try_ms, last_ntp_kick_ms, false);
      if (probeInternetOnce(last_good_target)) {
        recovered = true;
        break;
      }
      vTaskDelay(pdMS_TO_TICKS(300));
    }
    if (paused_for_ota) {
      consec_fails = 0;
      continue;
    }
    if (recovered) {
      LOGI("NET", "Transient recovered during grace period.");
      consec_fails = 0;
      internet_now = true;
      continue;
    }

    LOGW("NET", "OUTAGE CONFIRMED -> RGB blinking RED until restored.");
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      g_state.internet_up = false;
      xSemaphoreGive(g_state_mux);
    }
    emitEvent("net.lost", "warn", "{\"source\":\"probe\"}");

    while (true) {
      esp_task_wdt_reset();
      if (isOtaInProgress()) {
        vTaskDelay(pdMS_TO_TICKS(200));
        continue;
      }
      if (probeInternetOnce(last_good_target, &probe_rtt_ms))
        break;
      serviceWifiAndNtp(was_wifi_up, ntp_was_synced, wifi_backoff_ms,
                        last_wifi_try_ms, last_ntp_kick_ms, false);
      vTaskDelay(pdMS_TO_TICKS(OUTAGE_REBOUND_POLL_MS));
    }

    uint32_t downtime_s = (millis() - first_fail_ms) / 1000UL;
    consec_fails = 0;
    internet_now = true;
    if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
      g_state.internet_up = true;
      xSemaphoreGive(g_state_mux);
    }
    if (!isTimeSynced()) {
      configTzTime(TZ_POSIX, NTP_PRIMARY, NTP_SECONDARY);
      last_ntp_kick_ms = millis();
    }
    IPAddress ok_ip = FALLBACK_TARGETS[last_good_target].ip;
    LOGI("NET",
         "INTERNET RESTORED after %lus via %u.%u.%u.%u:%u (%lums) -> RGB solid "
         "GREEN.",
         (unsigned long)downtime_s, (unsigned)ok_ip[0], (unsigned)ok_ip[1],
         (unsigned)ok_ip[2], (unsigned)ok_ip[3],
         (unsigned)FALLBACK_TARGETS[last_good_target].port,
         (unsigned long)probe_rtt_ms);
    char data[64];
    snprintf(data, sizeof(data), "{\"downtime_s\":%lu}",
             (unsigned long)downtime_s);
    emitEvent("net.restored", "info", data);
  }
}

// --- TASK E: Dual-Queue EveLog Streamer (Alerts First, Retry Transients) ---
static bool isWifiReadyForPost() {
  if (isOtaInProgress() || WiFi.status() != WL_CONNECTED)
    return false;
  bool ready = false;
  if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(50)) == pdTRUE) {
    ready = g_state.wifi_up && !g_state.net_reconfiguring &&
            (millis() - g_state.wifi_connected_at_ms >= WIFI_POST_SETTLE_MS);
    xSemaphoreGive(g_state_mux);
  }
  return ready;
}

static void telemetryTask(void *) {
  wdtRegisterCurrentTask("telemetry");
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

    // Alerts take strict priority; short 100ms idle poll wakes immediately on
    // push
    QueueHandle_t active_q = nullptr;
    if (xQueuePeek(g_alert_queue, &item, 0) == pdTRUE) {
      active_q = g_alert_queue;
    } else if (xQueuePeek(g_telem_queue, &item, pdMS_TO_TICKS(100)) == pdTRUE) {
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

    // Re-verify Wi-Fi right before opening HTTP socket
    if (!isWifiReadyForPost()) {
      retries = 0;
      srv_err_retries = 0;
      continue;
    }

    int code = -1;
    HTTPClient http;
    http.setReuse(false);
    http.setConnectTimeout(HTTP_CONNECT_TIMEOUT_MS);
    http.setTimeout(HTTP_READ_TIMEOUT_MS);

    esp_task_wdt_reset();
    if (http.begin(LOGGER_URL)) {
      http.addHeader("Content-Type", "application/json");
      http.addHeader("Authorization", auth_header);
      if (isWifiReadyForPost()) {
        code = http.POST((uint8_t *)item.json, strlen(item.json));
      }
      http.end();
    } else {
      LOGW("HTTP", "Unable to initialize POST.");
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
      poison_drop_used =
          false; // Backend healthy again — re-arm poison detection
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.sent_events++;
        xSemaphoreGive(g_state_mux);
      }
      LOGD("HTTP", "Event delivered (%d)", code);
    } else if (permanent) {
      xQueueReceive(active_q, &item, 0);
      retries = 0;
      srv_err_retries = 0;
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.dropped_events++;
        xSemaphoreGive(g_state_mux);
      }
      LOGE("HTTP", "Permanent HTTP %d; dropped %s event (%u bytes).", code,
           (active_q == g_alert_queue) ? "alert" : "telemetry",
           (unsigned)strlen(item.json));
    } else if (is_poison_cand && !poison_drop_used &&
               ++srv_err_retries >= HTTP_5XX_MAX_RETRIES) {
      // Drop at most ONE suspected poison head event until a 2xx delivery
      // succeeds, so a prolonged backend outage never drains the queue.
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
           code, HTTP_5XX_MAX_RETRIES,
           (active_q == g_alert_queue) ? "alert" : "telemetry");
    } else {
      if (!is_poison_cand)
        srv_err_retries = 0;
      if (retries < HTTP_BACKOFF_MAX_EXP)
        retries++;
      uint32_t backoff_ms = min<uint32_t>(1000UL << (retries - 1), 15000UL);
      int8_t fail_rssi = 0;
      if (xSemaphoreTake(g_state_mux, pdMS_TO_TICKS(100)) == pdTRUE) {
        g_state.failed_posts++;
        fail_rssi = g_state.wifi_rssi;
        xSemaphoreGive(g_state_mux);
      }
      LOGW("HTTP",
           "Transient POST fail code=%d (%s) rssi=%d; backoff %lums (step "
           "%u/%u).",
           code, httpErrLabel(code), (int)fail_rssi, (unsigned long)backoff_ms,
           retries, HTTP_BACKOFF_MAX_EXP);
      delayWithWdt(backoff_ms, true);
    }
  }
}

// --- TASK F: Serial CLI & Safe Deferred Reboot (HTTP runs on esp_http_server
// task) ---
#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
static void controlTask(void *) {
  wdtRegisterCurrentTask("control");
#if ENABLE_SERIAL_CLI
  char line[64];
  size_t idx = 0;
#endif

  for (;;) {
    esp_task_wdt_reset();
#if ENABLE_SERIAL_CLI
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
#endif
    if (shouldExecuteReboot()) {
      LOGW("CMD", "Executing deferred restart now.");
      Serial.flush();
      ESP.restart();
    }

    vTaskDelay(pdMS_TO_TICKS(25));
  }
}
#endif

// ============================================================================
// 11. SETUP & LOOP
// ============================================================================
static bool createTasks() {
  if (xTaskCreatePinnedToCore(sensorTask, "sensor", 5120, nullptr, 2,
                              &g_task_sensor, 0) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(ledTask, "led", 3072, nullptr, 2, &g_task_led,
                              0) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(displayTask, "display", 5120, nullptr, 1,
                              &g_task_display, 0) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(netWatchdogTask, "net_wdt", 8192, nullptr, 2,
                              &g_task_net_wdt, 0) != pdPASS)
    return false;
  if (xTaskCreatePinnedToCore(telemetryTask, "telemetry", 8192, nullptr, 1,
                              &g_task_telemetry, 0) != pdPASS)
    return false;
#if ENABLE_HTTP_SERVER || ENABLE_SERIAL_CLI
  if (xTaskCreatePinnedToCore(controlTask, "control", 6144, nullptr, 1,
                              &g_task_control, 0) != pdPASS)
    return false;
#endif
  return true;
}

void setup() {
  Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxTimeoutMs(
      0); // Never block tasks holding g_log_mux when USB host is absent
#endif
  delay(2500); // Recovery window for USB CDC before Wi-Fi starts

#if defined(CONFIG_BT_ENABLED) && CONFIG_BT_ENABLED
  btStop();
#endif

  setenv("TZ", TZ_POSIX, 1);
  tzset();

  g_log_mux = xSemaphoreCreateMutex();
  g_i2c_mux = xSemaphoreCreateMutex();
  g_state_mux = xSemaphoreCreateMutex();
  g_alert_queue = xQueueCreate(ALERT_QUEUE_LEN, sizeof(EventItem));
  g_telem_queue = xQueueCreate(TELEM_QUEUE_LEN, sizeof(EventItem));
  if (!g_log_mux || !g_i2c_mux || !g_state_mux || !g_alert_queue ||
      !g_telem_queue) {
    Serial.println("FATAL: unable to allocate sync resources.");
    delay(100);
    ESP.restart();
    while (true)
      delay(1000);
  }

  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  setRGB(LED_BRIGHTNESS, 0, 0);

  int reset_reason = (int)esp_reset_reason();
  g_state.last_reset_reason = reset_reason;

  // Single-owner manual Wi-Fi (no background auto-reconnect races, no flash
  // writes)
  WiFi.persistent(false);
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(DEVICE_ID);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);
  startWifiSta();

#if ENABLE_HTTP_SERVER
  startHttpServer();
#endif
  initWatchdog();

  LOGI("BOOT",
       "Started %s fw=%s | url=%s | baro=BMP280(0x%02X, ref=%s %.0fm) | "
       "reset=%d (%s) | free_heap=%lu",
       DEVICE_ID, FW_VERSION, LOGGER_URL, BMP280_ADDR, BMP280_REF_NAME,
       BMP280_REF_ELEVATION_M, reset_reason, resetReasonStr(reset_reason),
       (unsigned long)ESP.getFreeHeap());

  char boot_data[144];
  snprintf(boot_data, sizeof(boot_data),
           "{\"fw_version\":\"%s\",\"reset_reason\":%d,\"reset_name\":\"%s\","
           "\"free_heap\":%lu,\"min_free_heap\":%lu}",
           FW_VERSION, reset_reason, resetReasonStr(reset_reason),
           (unsigned long)ESP.getFreeHeap(),
           (unsigned long)ESP.getMinFreeHeap());
  emitEvent("system.boot", "info", boot_data);

  if (!createTasks()) {
    LOGE("BOOT", "Task creation failed; restarting.");
    delay(100);
    ESP.restart();
    while (true)
      delay(1000);
  }
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }