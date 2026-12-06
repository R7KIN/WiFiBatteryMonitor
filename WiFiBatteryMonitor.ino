#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WebServer.h>
#include <WiFiClient.h>
#include <WiFiUdp.h>
#include <Updater.h>
#include <EEPROM.h>
#include <time.h>
#include <stdarg.h>

// Текущая версия прошивки (единый источник для C++, JSON и PROGMEM HTML/JS)
#define FIRMWARE_VERSION "v0.0022a"

// Учётные данные для входа в настройки веб-интерфейса
const char* WEB_AUTH_USER                = "admin";
const char* WEB_AUTH_PASS                = "r7kin";

// Пин кнопки для запуска точки доступа тройным нажатием (кнопка замыкает пин на GND)
const uint8_t AP_BUTTON_PIN              = D2; // GPIO4
const unsigned long BUTTON_DEBOUNCE_MS   = 50UL;
const unsigned long TRIPLE_CLICK_WIN_MS  = 1500UL;

// Пин датчика температуры DS18B20 по умолчанию (1-Wire, требуется подтяжка 4.7 кОм к 3.3 В)
const uint8_t DEFAULT_DS18B20_PIN        = D1; // GPIO5

// Параметры точки доступа для первоначальной настройки
const char* SETUP_AP_SSID                = "ESP8266-AKB-Setup";
const char* SETUP_AP_PASSWORD            = "12345678"; // Минимум 8 символов для WPA2

// Настройки Wi-Fi по умолчанию (если в EEPROM ещё не сохранены)
const char* DEFAULT_WIFI_SSID            = "SSID";
const char* DEFAULT_WIFI_PASSWORD        = "PASS";

// Настройки ThingSpeak по умолчанию
const char* THINGSPEAK_SERVER            = "http://api.thingspeak.com/update";
const char* DEFAULT_WRITE_API_KEY        = "API_KEY";
const bool DEFAULT_TS_ENABLED            = true;
const bool DEFAULT_DS18B20_ENABLED       = false;

// Настройки NTP
const char* NTP_SERVER_1 = "ntp.msk-ix.ru";
const char* NTP_SERVER_2 = "time.windows.com";
const char* NTP_SERVER_3 = "time.nist.gov";

// Настройки EEPROM для сохранения параметров модуля, Wi-Fi, ThingSpeak и DS18B20
const int EEPROM_SIZE          = 384;
const uint32_t TZ_MAGIC        = 0x545A3031; // "TZ01"
const int ADDR_TZ_MAGIC        = 0;
const int ADDR_TZ_INDEX        = 4;

const uint32_t NAME_MAGIC      = 0x4E4D3031; // "NM01"
const int ADDR_NAME_MAGIC      = 16;
const int ADDR_NAME_DATA       = 20;
const int MAX_DEVICE_NAME      = 48;

const uint32_t HIST_MAGIC      = 0x48533031; // "HS01"
const int ADDR_HIST_MAGIC      = 80;
const int ADDR_HIST_SIZE       = 84;

const uint32_t WIFI_MAGIC      = 0x57463031; // "WF01"
const int ADDR_WIFI_MAGIC      = 96;
const int MAX_WIFI_SSID        = 32;
const int MAX_WIFI_PASS        = 64;
const int ADDR_WIFI_SSID       = 100;
const int ADDR_WIFI_PASS       = 134;

const uint32_t SOC_MAGIC       = 0x534F3031; // "SO01"
const int ADDR_SOC_MAGIC       = 204;
const int ADDR_SOC_MIN         = 208;
const int ADDR_SOC_MAX         = 212;

const uint32_t COEF_MAGIC      = 0x43463031; // "CF01"
const int ADDR_COEF_MAGIC      = 220;
const int ADDR_DIVIDER_RATIO   = 224;
const int ADDR_CALIB_FACTOR    = 228;
const int ADDR_EMA_ALPHA       = 232;
const int ADDR_LOW_ALARM_V     = 236;
const int ADDR_CHART_SPAN_V    = 240;
const int ADDR_SAMPLE_SEC      = 244;
const int ADDR_SEND_SEC        = 248;
const int ADDR_HIST_STEP_MIN   = 252;

const uint32_t TS_MAGIC        = 0x54533031; // "TS01"
const int ADDR_TS_MAGIC        = 264;
const int ADDR_TS_ENABLED      = 268;
const int MAX_TS_API_KEY       = 32;
const int ADDR_TS_API_KEY      = 270;

const uint32_t DS_MAGIC        = 0x44533031; // "DS01"
const int ADDR_DS_MAGIC        = 312;
const int ADDR_DS_ENABLED      = 316;
const int ADDR_DS_PIN          = 317;

const int DEFAULT_HISTORY_SIZE = 50;
const int MIN_HISTORY_SIZE     = 5;
const int MAX_HISTORY_SIZE     = 100;

// Кольцевой буфер журнала событий в ОЗУ (не сохраняется в EEPROM)
const int SERIAL_LOG_CAPACITY  = 50;
const int SERIAL_LOG_LINE_LEN  = 240;

struct SerialLogEntry {
  unsigned long seq;
  char text[SERIAL_LOG_LINE_LEN];
};

SerialLogEntry serialLogBuf[SERIAL_LOG_CAPACITY];
int serialLogHead           = 0;
int serialLogCount          = 0;
unsigned long serialLogSeq  = 0;
String serialLineAccum;

struct TimezoneOption {
  const char* id;
  const char* label;
  const char* posixTz;
};

// Популярные часовые пояса (индекс 0 — Европа/Москва по умолчанию)
const TimezoneOption TZ_OPTIONS[] = {
  {"Europe/Moscow",      "Европа/Москва (UTC+3)",        "MSK-3"},
  {"Europe/Kaliningrad", "Европа/Калининград (UTC+2)",   "EET-2"},
  {"Europe/Samara",      "Европа/Самара (UTC+4)",        "SAMT-4"},
  {"Asia/Yekaterinburg", "Азия/Екатеринбург (UTC+5)",    "YEKT-5"},
  {"Asia/Omsk",          "Азия/Омск (UTC+6)",            "OMST-6"},
  {"Asia/Krasnoyarsk",   "Азия/Красноярск (UTC+7)",      "KRAT-7"},
  {"Asia/Irkutsk",       "Азия/Иркутск (UTC+8)",         "IRKT-8"},
  {"Asia/Yakutsk",       "Азия/Якутск (UTC+9)",          "YAKT-9"},
  {"Asia/Vladivostok",   "Азия/Владивосток (UTC+10)",    "VLAT-10"},
  {"Asia/Kamchatka",     "Азия/Камчатка (UTC+12)",       "PETT-12"},
  {"Europe/Berlin",      "Европа/Берлин (UTC+1/+2)",     "CET-1CEST,M3.5.0,M10.5.0/3"},
  {"Europe/London",      "Европа/Лондон (UTC+0/+1)",     "GMT0BST,M3.5.0/1,M10.5.0"},
  {"UTC",                "UTC (UTC+0)",                  "UTC0"}
};
const int TZ_COUNT = sizeof(TZ_OPTIONS) / sizeof(TZ_OPTIONS[0]);

// Безопасные GPIO ESP8266 для 1-Wire (DS18B20): исключены GPIO16, GPIO15, GPIO0, GPIO2
const uint8_t ALLOWED_DS_PINS[] = {5, 4, 14, 12, 13};
const int ALLOWED_DS_PIN_COUNT = sizeof(ALLOWED_DS_PINS) / sizeof(ALLOWED_DS_PINS[0]);

// Значения коэффициентов и интервалов по умолчанию
const float DEFAULT_DIVIDER_RATIO       = 16.2f;   // 1300k + 220k = 1520k / 100k
const float DEFAULT_CALIBRATION_FACTOR  = 1.0241f; // Подстройте по мультиметру
const float DEFAULT_VOLTAGE_EMA_ALPHA   = 0.25f;   // Коэффициент EMA: 0.01..1.00
const float DEFAULT_LOW_VOLTAGE_ALARM_V = 11.50f;  // Порог тревоги низкого напряжения
const float DEFAULT_MIN_CHART_SPAN_V    = 0.50f;   // Минимальный размах оси Y графика
const unsigned long DEFAULT_SAMPLE_SEC  = 60UL;    // Интервал опроса АЦП (сек)
const unsigned long DEFAULT_SEND_SEC    = 60UL;    // Интервал отправки в ThingSpeak (сек, мин. 15)
const unsigned long DEFAULT_HIST_STEP_MIN = 10UL;  // Шаг таблицы истории (мин, 1..360)

// Диапазон оценки заряда по умолчанию (10.50 В -> 0%, 13.30 В -> 100%)
const float DEFAULT_V_MIN_SOC = 10.50f;
const float DEFAULT_V_MAX_SOC = 13.30f;

// Параметры расчёта автономности и времени до полного заряда
const float AUTONOMY_UPPER_MARGIN_V      = 0.50f;     // Допуск 0,50 В от верхнего порога заряда
const float AUTONOMY_MIN_RATE_V_PER_MIN  = 0.0012f;   // Минимальная скорость тренда (В/мин ≈ 0.072 В/ч)
const unsigned long AUTONOMY_BASE_WIN_MS = 900000UL;  // Базовое окно анализа тренда (15 минут)
const unsigned long AUTONOMY_CALC_INT_MS = 60000UL;   // Интервал пересчёта автономности (1 минута)
const long AUTONOMY_MAX_MINUTES          = 599940L;   // Ограничение сверху (9999 часов)

// Активные коэффициенты и параметры (изменяются в настройках и сохраняются в EEPROM)
float dividerRatio                = DEFAULT_DIVIDER_RATIO;
float calibrationFactor           = DEFAULT_CALIBRATION_FACTOR;
float voltageEmaAlpha             = DEFAULT_VOLTAGE_EMA_ALPHA;
float lowVoltageAlarmV            = DEFAULT_LOW_VOLTAGE_ALARM_V;
float minChartSpanV               = DEFAULT_MIN_CHART_SPAN_V;
unsigned long sampleIntervalSec   = DEFAULT_SAMPLE_SEC;
unsigned long sendIntervalSec     = DEFAULT_SEND_SEC;
unsigned long historyStepMin      = DEFAULT_HIST_STEP_MIN;

float vMinSoc = DEFAULT_V_MIN_SOC;
float vMaxSoc = DEFAULT_V_MAX_SOC;

String tsApiKey      = DEFAULT_WRITE_API_KEY;
bool tsEnabled       = DEFAULT_TS_ENABLED;
bool ds18b20Enabled  = DEFAULT_DS18B20_ENABLED;
uint8_t ds18b20Pin    = DEFAULT_DS18B20_PIN;

float lastTempC    = NAN;
bool lastTempValid = false;

// Состояние асинхронного преобразования DS18B20 (чтобы не блокировать loop() на ~780 мс)
bool dsConvInProgress     = false;
unsigned long dsConvStartMs = 0;

struct Measurement {
  unsigned long timestampMs;
  time_t epochTime;
  bool timeSynced;
  float voltage;
  int percent;
  int rawAdc;
  float tempC;
  bool tempValid;
  bool valid;
};

ESP8266WebServer server(80);

Measurement* historyBuf = nullptr;
int historyCapacity     = DEFAULT_HISTORY_SIZE;
int historyHead         = 0;
int historyCount        = 0;

int currentTzIndex = 0;
String deviceName  = "Мониторинг АКБ";
String wifiSsid    = DEFAULT_WIFI_SSID;
String wifiPass    = DEFAULT_WIFI_PASSWORD;

bool setupApActive = false;

// Состояние асинхронного подключения к Wi-Fi
bool wifiConnectInProgress       = false;
unsigned long wifiConnectStartMs = 0;
unsigned long wifiLastRetryMs    = 0;
bool wifiNtpConfiguredForConn    = false;

// Серверная сессия авторизации настроек (по токену)
String activeAdminToken          = "";
unsigned long adminTokenStartMs  = 0;
unsigned long adminTokenTtlMs    = 0;
const unsigned long ADMIN_SESSION_TTL_MS = 3600000UL; // 1 час

// Состояние кнопки для тройного нажатия
uint8_t btnStableState         = HIGH;
uint8_t btnLastReading         = HIGH;
unsigned long btnLastEdgeMs    = 0;
uint8_t btnPressCount          = 0;
unsigned long btnFirstPressMs  = 0;

int lastRawAdc                   = 0;
float lastVoltage                = 0.0f;
int lastPercent                  = 0;
bool voltageFilterInitialized    = false;
float filteredVoltage            = 0.0f;
unsigned long lastSampleTime     = 0;
unsigned long lastSendTime       = 0;
unsigned long lastAutonomyCalcMs = 0;

// Состояние расчёта автономности и заряда
bool autonomyInfinite           = true;
long autonomyMinutes            = -1;          // -1 = бесконечно, >= 0 = расчётные минуты разряда
long chargeMinutes              = -1;          // >= 0 = расчётные минуты до vMaxSoc при динамике заряда
float autonomyRateVPerHour      = 0.0f;        // Скорость изменения напряжения (В/ч)
const char* autonomyStateCode   = "charged";   // "charged", "stable", "charging", "discharging", "empty"

// Контроль изменений для вывода строки состояния только при изменении значений
bool prevStatusLogged        = false;
int prevLoggedRawAdc         = 0;
long prevLoggedVoltageCenti  = 0;
int prevLoggedPercent        = 0;
bool prevLoggedDsEnabled     = false;
uint8_t prevLoggedDsPin      = 255;
bool prevLoggedTempValid     = false;
long prevLoggedTempDeci      = 0;

bool rebootPending            = false;
unsigned long rebootStartMs   = 0;
unsigned long rebootDelayMs   = 300UL;
bool otaSuccess               = false;
String otaErrorMsg            = "";

// Оценка загрузки цикла loop() (%) по доле активного времени
unsigned long cpuWinStartUs   = 0;
unsigned long cpuActiveUs     = 0;
float cpuLoadPercent          = 0.0f;

// --- Вспомогательные функции проверки GPIO и таймеров ---
bool isAllowedDsPin(int pin) {
  for (int i = 0; i < ALLOWED_DS_PIN_COUNT; i++) {
    if ((int)ALLOWED_DS_PINS[i] == pin) {
      return true;
    }
  }
  return false;
}

uint8_t sanitizeDsPin(int pin) {
  if (isAllowedDsPin(pin)) {
    return (uint8_t)pin;
  }
  return DEFAULT_DS18B20_PIN;
}

const char* gpioLabelForPin(uint8_t pin) {
  switch (pin) {
    case 5:  return "D1 (GPIO5)";
    case 4:  return "D2 (GPIO4)";
    case 14: return "D5 (GPIO14)";
    case 12: return "D6 (GPIO12)";
    case 13: return "D7 (GPIO13)";
    default: return "GPIO";
  }
}

bool isElapsed(unsigned long now, unsigned long start, unsigned long interval) {
  return (unsigned long)(now - start) >= interval;
}

bool isElapsed64(unsigned long now, unsigned long start, uint64_t intervalMs) {
  return (uint64_t)(unsigned long)(now - start) >= intervalMs;
}

void armReboot(unsigned long delayMs) {
  rebootPending = true;
  rebootStartMs = millis();
  rebootDelayMs = delayMs;
}

String trimUtf8Bytes(const String& input, size_t maxBytes) {
  if (input.length() <= maxBytes) return input;
  size_t cut = maxBytes;
  while (cut > 0 && (static_cast<uint8_t>(input[cut]) & 0xC0) == 0x80) {
    cut--;
  }
  return input.substring(0, cut);
}

void formatLogPrefix(char* buf, size_t bufLen) {
  if (!buf || bufLen == 0) return;
  time_t now = time(nullptr);
  if (now > 1700000000) {
    struct tm tmInfo;
    localtime_r(&now, &tmInfo);
    snprintf(buf, bufLen, "[%02d:%02d:%02d] ",
             tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  } else {
    unsigned long sec = millis() / 1000UL;
    unsigned long h = sec / 3600UL;
    unsigned long m = (sec % 3600UL) / 60UL;
    unsigned long s = sec % 60UL;
    snprintf(buf, bufLen, "[+%02lu:%02lu:%02lu] ", h, m, s);
  }
}

void pushSerialLogLine(const char* rawLine) {
  if (!rawLine) return;
  char clean[SERIAL_LOG_LINE_LEN];
  size_t cLen = 0;
  for (size_t i = 0; rawLine[i] != '\0' && cLen < (size_t)(SERIAL_LOG_LINE_LEN - 1); i++) {
    if (rawLine[i] != '\r') {
      clean[cLen++] = rawLine[i];
    }
  }
  clean[cLen] = '\0';
  if (cLen == 0) {
    return;
  }

  char prefix[28];
  formatLogPrefix(prefix, sizeof(prefix));

  char combined[SERIAL_LOG_LINE_LEN + 32];
  snprintf(combined, sizeof(combined), "%s%s", prefix, clean);

  String trimmed = trimUtf8Bytes(String(combined), (size_t)(SERIAL_LOG_LINE_LEN - 1));
  serialLogSeq++;
  serialLogBuf[serialLogHead].seq = serialLogSeq;
  trimmed.toCharArray(serialLogBuf[serialLogHead].text, SERIAL_LOG_LINE_LEN);
  serialLogBuf[serialLogHead].text[SERIAL_LOG_LINE_LEN - 1] = '\0';

  serialLogHead = (serialLogHead + 1) % SERIAL_LOG_CAPACITY;
  if (serialLogCount < SERIAL_LOG_CAPACITY) {
    serialLogCount++;
  }
}

void appendToSerialLogBuffer(const char* text) {
  if (!text) return;
  const size_t maxAccumLen = (size_t)(SERIAL_LOG_LINE_LEN - 1);
  serialLineAccum.reserve(SERIAL_LOG_LINE_LEN);
  for (size_t i = 0; text[i] != '\0'; i++) {
    char c = text[i];
    if (c == '\r') continue;
    if (c == '\n') {
      pushSerialLogLine(serialLineAccum.c_str());
      serialLineAccum.remove(0);
    } else if (serialLineAccum.length() < maxAccumLen) {
      serialLineAccum += c;
    }
  }
}

void appendFlashToSerialLogBuffer(const __FlashStringHelper* s) {
  if (!s) return;
  PGM_P p = reinterpret_cast<PGM_P>(s);
  char chunk[65];
  size_t pos = 0;
  while (true) {
    uint8_t c = pgm_read_byte(p++);
    if (c == 0) {
      if (pos > 0) {
        chunk[pos] = '\0';
        appendToSerialLogBuffer(chunk);
      }
      break;
    }
    chunk[pos++] = (char)c;
    if (pos == sizeof(chunk) - 1) {
      chunk[pos] = '\0';
      appendToSerialLogBuffer(chunk);
      pos = 0;
    }
  }
}

void logPrint(const String& s) {
  Serial.print(s);
  appendToSerialLogBuffer(s.c_str());
}

void logPrint(const __FlashStringHelper* s) {
  Serial.print(s);
  appendFlashToSerialLogBuffer(s);
}

void logPrint(char c) {
  Serial.print(c);
  char buf[2] = {c, '\0'};
  appendToSerialLogBuffer(buf);
}

void logPrintln() {
  Serial.println();
  appendToSerialLogBuffer("\n");
}

void logPrintln(const String& s) {
  Serial.println(s);
  appendToSerialLogBuffer(s.c_str());
  appendToSerialLogBuffer("\n");
}

void logPrintln(const __FlashStringHelper* s) {
  Serial.println(s);
  appendFlashToSerialLogBuffer(s);
  appendToSerialLogBuffer("\n");
}

void logPrintln(const IPAddress& ip) {
  char ipBuf[20];
  snprintf(ipBuf, sizeof(ipBuf), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
  Serial.println(ipBuf);
  appendToSerialLogBuffer(ipBuf);
  appendToSerialLogBuffer("\n");
}

void logPrintf(const char* fmt, ...) {
  char buf[256];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  buf[sizeof(buf) - 1] = '\0';
  va_end(args);
  Serial.print(buf);
  appendToSerialLogBuffer(buf);
}

void clearSerialLogBuffer() {
  serialLogHead = 0;
  serialLogCount = 0;
  serialLineAccum.remove(0);
}

bool checkSettingsCredentials() {
  if (!WEB_AUTH_USER || !WEB_AUTH_PASS) {
    return false;
  }
  String u = server.hasArg("user") ? server.arg("user") : server.arg("username");
  String p = server.hasArg("pass") ? server.arg("pass") : server.arg("password");
  if (u.length() == 0 || p.length() == 0) {
    return false;
  }
  return (u == String(WEB_AUTH_USER) && p == String(WEB_AUTH_PASS));
}

String generateSessionToken() {
  uint32_t r1 = ESP.random();
  uint32_t r2 = ESP.random();
  char hexBuf[20];
  snprintf(hexBuf, sizeof(hexBuf), "%08lX%08lX", (unsigned long)r1, (unsigned long)r2);
  return String(hexBuf);
}

String extractRequestAuthToken() {
  if (server.hasHeader("X-Auth-Token")) {
    String t = server.header("X-Auth-Token");
    t.trim();
    if (t.length() > 0) return t;
  }
  if (server.hasArg("token")) {
    String t = server.arg("token");
    t.trim();
    if (t.length() > 0) return t;
  }
  return "";
}

bool isAdminAuthorized() {
  if (activeAdminToken.length() == 0) return false;
  unsigned long now = millis();
  if (isElapsed(now, adminTokenStartMs, adminTokenTtlMs)) {
    activeAdminToken = "";
    return false;
  }
  String tok = extractRequestAuthToken();
  if (tok.length() == 0 || tok != activeAdminToken) {
    return false;
  }
  adminTokenStartMs = now;
  adminTokenTtlMs = ADMIN_SESSION_TTL_MS;
  return true;
}

int clampHistorySize(int val) {
  if (val < MIN_HISTORY_SIZE) return MIN_HISTORY_SIZE;
  if (val > MAX_HISTORY_SIZE) return MAX_HISTORY_SIZE;
  return val;
}

float clampFloat(float val, float minVal, float maxVal, float fallback) {
  if (!isfinite(val)) return fallback;
  if (val < minVal) return minVal;
  if (val > maxVal) return maxVal;
  return val;
}

unsigned long clampULong(unsigned long val, unsigned long minVal, unsigned long maxVal) {
  if (val < minVal) return minVal;
  if (val > maxVal) return maxVal;
  return val;
}

int estimateBatteryPercent(float voltage) {
  if (vMaxSoc <= vMinSoc) {
    return (voltage >= vMaxSoc) ? 100 : 0;
  }
  if (voltage <= vMinSoc) return 0;
  if (voltage >= vMaxSoc) return 100;
  float pct = ((voltage - vMinSoc) / (vMaxSoc - vMinSoc)) * 100.0f;
  if (pct < 0.0f) pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;
  return (int)roundf(pct);
}

// Расчёт примерного времени автономной работы / заряда по тренду напряжения
void calculateAutonomy() {
  float currentV = voltageFilterInitialized ? filteredVoltage : lastVoltage;
  unsigned long nowMs = millis();

  unsigned long winMs = AUTONOMY_BASE_WIN_MS;
  unsigned long fourSamplesMs = sampleIntervalSec * 4000UL;
  if (fourSamplesMs > winMs) {
    winMs = fourSamplesMs;
  }

  double sumT = 0.0;
  double sumV = 0.0;
  double sumTT = 0.0;
  double sumTV = 0.0;
  int n = 0;
  unsigned long oldestTs = nowMs;
  unsigned long newestTs = 0;

  if (historyBuf && historyCount > 0 && historyCapacity > 0) {
    int startIdx = (historyHead - historyCount + historyCapacity) % historyCapacity;
    for (int i = 0; i < historyCount; i++) {
      int idx = (startIdx + i) % historyCapacity;
      const Measurement& m = historyBuf[idx];
      if (!m.valid || !isfinite(m.voltage)) continue;
      unsigned long ageMs = (nowMs >= m.timestampMs) ? (nowMs - m.timestampMs) : 0UL;
      if (ageMs <= winMs) {
        if (n == 0) oldestTs = m.timestampMs;
        newestTs = m.timestampMs;
        double dtMin = (double)(m.timestampMs - oldestTs) / 60000.0;
        sumT  += dtMin;
        sumV  += (double)m.voltage;
        sumTT += dtMin * dtMin;
        sumTV += dtMin * (double)m.voltage;
        n++;
      }
    }
  }

  float slopeVPerMin = 0.0f;
  bool hasTrend = false;
  if (n >= 2 && newestTs > oldestTs && (newestTs - oldestTs) >= 20000UL) {
    double denom = (double)n * sumTT - sumT * sumT;
    if (denom > 1e-6) {
      slopeVPerMin = (float)(((double)n * sumTV - sumT * sumV) / denom);
      hasTrend = true;
    }
  }

  autonomyRateVPerHour = hasTrend ? (slopeVPerMin * 60.0f) : 0.0f;

  bool isDischarging = hasTrend && (slopeVPerMin <= -AUTONOMY_MIN_RATE_V_PER_MIN);
  bool isCharging    = hasTrend && (slopeVPerMin >= AUTONOMY_MIN_RATE_V_PER_MIN);
  bool nearUpper     = (currentV >= (vMaxSoc - AUTONOMY_UPPER_MARGIN_V));

  // 1) Активная динамика разряда: считаем оставшееся время до vMinSoc
  if (isDischarging) {
    autonomyInfinite = false;
    chargeMinutes = -1;
    autonomyStateCode = "discharging";

    float remainingV = currentV - vMinSoc;
    if (remainingV <= 0.0f) {
      autonomyMinutes = 0;
      autonomyStateCode = "empty";
      return;
    }

    float dropRatePerMin = -slopeVPerMin;
    float estMinutes = remainingV / dropRatePerMin;
    if (!isfinite(estMinutes) || estMinutes > (float)AUTONOMY_MAX_MINUTES) {
      autonomyMinutes = AUTONOMY_MAX_MINUTES;
    } else if (estMinutes < 0.0f) {
      autonomyMinutes = 0;
    } else {
      autonomyMinutes = (long)roundf(estMinutes);
    }
    return;
  }

  // 2) Активная динамика заряда: автономность = ∞, считаем время до vMaxSoc
  if (isCharging) {
    autonomyInfinite = true;
    autonomyMinutes = -1;
    autonomyStateCode = "charging";

    float toFullV = vMaxSoc - currentV;
    if (toFullV <= 0.0f) {
      chargeMinutes = 0;
    } else {
      float estChargeMin = toFullV / slopeVPerMin;
      if (!isfinite(estChargeMin) || estChargeMin > (float)AUTONOMY_MAX_MINUTES) {
        chargeMinutes = AUTONOMY_MAX_MINUTES;
      } else if (estChargeMin < 0.0f) {
        chargeMinutes = 0;
      } else {
        chargeMinutes = (long)roundf(estChargeMin);
      }
    }
    return;
  }

  // 3) Напряжение стабильно: у верхнего порога (допуск 0,5 В) -> "Заряжено"
  autonomyInfinite = true;
  autonomyMinutes = -1;
  chargeMinutes = -1;
  autonomyStateCode = nearUpper ? "charged" : "stable";
}

void recalculateHistoryPercent() {
  float refVoltage = voltageFilterInitialized ? filteredVoltage : lastVoltage;
  lastPercent = estimateBatteryPercent(refVoltage);
  if (!historyBuf || historyCapacity <= 0) {
    calculateAutonomy();
    return;
  }
  for (int i = 0; i < historyCapacity; i++) {
    if (historyBuf[i].valid) {
      historyBuf[i].percent = estimateBatteryPercent(historyBuf[i].voltage);
    }
  }
  calculateAutonomy();
}

bool allocateHistoryBuffer(int newCapacity) {
  newCapacity = clampHistorySize(newCapacity);
  Measurement* nextBuf = new (std::nothrow) Measurement[newCapacity];
  if (!nextBuf) {
    logPrintf("[EEPROM] Ошибка выделения RAM под буфер истории (%d записей, freeHeap=%u)\n",
              newCapacity, (unsigned int)ESP.getFreeHeap());
    return false;
  }

  for (int i = 0; i < newCapacity; i++) {
    nextBuf[i].valid = false;
  }

  int keepCount = 0;
  if (historyBuf != nullptr && historyCount > 0) {
    int toCopy = (historyCount < newCapacity) ? historyCount : newCapacity;
    int startIdx = (historyHead - toCopy + historyCapacity) % historyCapacity;
    for (int i = 0; i < toCopy; i++) {
      int srcIdx = (startIdx + i) % historyCapacity;
      nextBuf[i] = historyBuf[srcIdx];
      keepCount++;
    }
  }

  delete[] historyBuf;
  historyBuf = nextBuf;
  historyCapacity = newCapacity;
  historyCount = keepCount;
  historyHead = keepCount % historyCapacity;
  return true;
}

bool eepromCommitSafe(const char* tag) {
  bool ok = EEPROM.commit();
  logPrintf("[EEPROM] Сохранение %s: %s\n", tag, ok ? "OK (commit=true)" : "ОШИБКА (commit=false)");
  return ok;
}

void saveHistorySizeToEeprom(int newSize) {
  newSize = clampHistorySize(newSize);
  logPrintf("[EEPROM] Запись размера истории: %d (адрес %d, magic 0x%08lX)\n",
            newSize, ADDR_HIST_SIZE, (unsigned long)HIST_MAGIC);
  EEPROM.put(ADDR_HIST_MAGIC, HIST_MAGIC);
  EEPROM.put(ADDR_HIST_SIZE, newSize);
  eepromCommitSafe("размера истории");
}

void loadHistorySizeFromEeprom() {
  uint32_t magic = 0;
  int savedSize = DEFAULT_HISTORY_SIZE;
  EEPROM.get(ADDR_HIST_MAGIC, magic);
  EEPROM.get(ADDR_HIST_SIZE, savedSize);

  if (magic == HIST_MAGIC) {
    historyCapacity = clampHistorySize(savedSize);
    logPrintf("[EEPROM] Применён сохранённый размер истории: %d\n", historyCapacity);
  } else {
    historyCapacity = DEFAULT_HISTORY_SIZE;
    logPrintf("[EEPROM] Метка размера истории не найдена, использовано по умолчанию: %d\n",
              historyCapacity);
  }
}

void saveSocRangeToEeprom(float minV, float maxV) {
  if (!isfinite(minV)) minV = DEFAULT_V_MIN_SOC;
  if (!isfinite(maxV)) maxV = DEFAULT_V_MAX_SOC;
  if (minV < 0.0f) minV = 0.0f;
  if (minV > 100.0f) minV = 100.0f;
  if (maxV < 0.0f) maxV = 0.0f;
  if (maxV > 100.0f) maxV = 100.0f;
  if (maxV <= minV) {
    maxV = minV + 0.10f;
  }

  vMinSoc = minV;
  vMaxSoc = maxV;
  recalculateHistoryPercent();

  logPrintf("[EEPROM] Запись диапазона заряда: %.2f - %.2f В (адрес %d, magic 0x%08lX)\n",
            vMinSoc, vMaxSoc, ADDR_SOC_MIN, (unsigned long)SOC_MAGIC);
  EEPROM.put(ADDR_SOC_MAGIC, SOC_MAGIC);
  EEPROM.put(ADDR_SOC_MIN, vMinSoc);
  EEPROM.put(ADDR_SOC_MAX, vMaxSoc);
  eepromCommitSafe("диапазона заряда");
}

void loadSocRangeFromEeprom() {
  uint32_t magic = 0;
  float savedMin = DEFAULT_V_MIN_SOC;
  float savedMax = DEFAULT_V_MAX_SOC;
  EEPROM.get(ADDR_SOC_MAGIC, magic);
  EEPROM.get(ADDR_SOC_MIN, savedMin);
  EEPROM.get(ADDR_SOC_MAX, savedMax);

  if (magic == SOC_MAGIC && isfinite(savedMin) && isfinite(savedMax) &&
      savedMin >= 0.0f && savedMax <= 100.0f && savedMax > savedMin) {
    vMinSoc = savedMin;
    vMaxSoc = savedMax;
    logPrintf("[EEPROM] Применён сохранённый диапазон заряда: %.2f - %.2f В\n", vMinSoc, vMaxSoc);
  } else {
    vMinSoc = DEFAULT_V_MIN_SOC;
    vMaxSoc = DEFAULT_V_MAX_SOC;
    logPrintf("[EEPROM] Метка диапазона заряда не найдена, использован по умолчанию: %.2f - %.2f В\n",
              vMinSoc, vMaxSoc);
  }
}

void saveCoefficientsToEeprom(float newDiv, float newCalib, float newAlpha,
                              float newAlarmV, float newChartSpanV,
                              unsigned long newSampleSec, unsigned long newSendSec,
                              unsigned long newHistStepMin) {
  dividerRatio      = clampFloat(newDiv, 0.10f, 500.0f, DEFAULT_DIVIDER_RATIO);
  calibrationFactor = clampFloat(newCalib, 0.1000f, 10.0000f, DEFAULT_CALIBRATION_FACTOR);
  voltageEmaAlpha   = clampFloat(newAlpha, 0.01f, 1.00f, DEFAULT_VOLTAGE_EMA_ALPHA);
  lowVoltageAlarmV  = clampFloat(newAlarmV, 0.0f, 100.0f, DEFAULT_LOW_VOLTAGE_ALARM_V);
  minChartSpanV     = clampFloat(newChartSpanV, 0.05f, 50.0f, DEFAULT_MIN_CHART_SPAN_V);
  sampleIntervalSec = clampULong(newSampleSec, 5UL, 3600UL);
  sendIntervalSec   = clampULong(newSendSec, 15UL, 86400UL);
  historyStepMin    = clampULong(newHistStepMin, 1UL, 360UL);

  logPrintf("[EEPROM] Запись коэффициентов: div=%.3f, calib=%.4f, alpha=%.2f, alarm=%.2f, span=%.2f, sample=%luс, send=%luс, step=%luмин\n",
            dividerRatio, calibrationFactor, voltageEmaAlpha, lowVoltageAlarmV,
            minChartSpanV, sampleIntervalSec, sendIntervalSec, historyStepMin);

  EEPROM.put(ADDR_COEF_MAGIC, COEF_MAGIC);
  EEPROM.put(ADDR_DIVIDER_RATIO, dividerRatio);
  EEPROM.put(ADDR_CALIB_FACTOR, calibrationFactor);
  EEPROM.put(ADDR_EMA_ALPHA, voltageEmaAlpha);
  EEPROM.put(ADDR_LOW_ALARM_V, lowVoltageAlarmV);
  EEPROM.put(ADDR_CHART_SPAN_V, minChartSpanV);
  EEPROM.put(ADDR_SAMPLE_SEC, sampleIntervalSec);
  EEPROM.put(ADDR_SEND_SEC, sendIntervalSec);
  EEPROM.put(ADDR_HIST_STEP_MIN, historyStepMin);
  eepromCommitSafe("коэффициентов");
}

void loadCoefficientsFromEeprom() {
  uint32_t magic = 0;
  float savedDiv = DEFAULT_DIVIDER_RATIO;
  float savedCalib = DEFAULT_CALIBRATION_FACTOR;
  float savedAlpha = DEFAULT_VOLTAGE_EMA_ALPHA;
  float savedAlarmV = DEFAULT_LOW_VOLTAGE_ALARM_V;
  float savedChartSpanV = DEFAULT_MIN_CHART_SPAN_V;
  unsigned long savedSampleSec = DEFAULT_SAMPLE_SEC;
  unsigned long savedSendSec = DEFAULT_SEND_SEC;
  unsigned long savedHistStepMin = DEFAULT_HIST_STEP_MIN;

  EEPROM.get(ADDR_COEF_MAGIC, magic);
  EEPROM.get(ADDR_DIVIDER_RATIO, savedDiv);
  EEPROM.get(ADDR_CALIB_FACTOR, savedCalib);
  EEPROM.get(ADDR_EMA_ALPHA, savedAlpha);
  EEPROM.get(ADDR_LOW_ALARM_V, savedAlarmV);
  EEPROM.get(ADDR_CHART_SPAN_V, savedChartSpanV);
  EEPROM.get(ADDR_SAMPLE_SEC, savedSampleSec);
  EEPROM.get(ADDR_SEND_SEC, savedSendSec);
  EEPROM.get(ADDR_HIST_STEP_MIN, savedHistStepMin);

  if (magic == COEF_MAGIC) {
    dividerRatio      = clampFloat(savedDiv, 0.10f, 500.0f, DEFAULT_DIVIDER_RATIO);
    calibrationFactor = clampFloat(savedCalib, 0.1000f, 10.0000f, DEFAULT_CALIBRATION_FACTOR);
    voltageEmaAlpha   = clampFloat(savedAlpha, 0.01f, 1.00f, DEFAULT_VOLTAGE_EMA_ALPHA);
    lowVoltageAlarmV  = clampFloat(savedAlarmV, 0.0f, 100.0f, DEFAULT_LOW_VOLTAGE_ALARM_V);
    minChartSpanV     = clampFloat(savedChartSpanV, 0.05f, 50.0f, DEFAULT_MIN_CHART_SPAN_V);
    sampleIntervalSec = clampULong(savedSampleSec, 5UL, 3600UL);
    sendIntervalSec   = clampULong(savedSendSec, 15UL, 86400UL);
    historyStepMin    = (savedHistStepMin == 0UL) ? DEFAULT_HIST_STEP_MIN : clampULong(savedHistStepMin, 1UL, 360UL);
    logPrintf("[EEPROM] Применены сохранённые коэффициенты: div=%.3f, calib=%.4f, alpha=%.2f, step=%luмин\n",
              dividerRatio, calibrationFactor, voltageEmaAlpha, historyStepMin);
  } else {
    dividerRatio      = DEFAULT_DIVIDER_RATIO;
    calibrationFactor = DEFAULT_CALIBRATION_FACTOR;
    voltageEmaAlpha   = DEFAULT_VOLTAGE_EMA_ALPHA;
    lowVoltageAlarmV  = DEFAULT_LOW_VOLTAGE_ALARM_V;
    minChartSpanV     = DEFAULT_MIN_CHART_SPAN_V;
    sampleIntervalSec = DEFAULT_SAMPLE_SEC;
    sendIntervalSec   = DEFAULT_SEND_SEC;
    historyStepMin    = DEFAULT_HIST_STEP_MIN;
    logPrintln(F("[EEPROM] Метка коэффициентов не найдена, использованы значения по умолчанию"));
  }
}

void saveThingSpeakToEeprom(const String& apiKey, bool enabled) {
  String cleanKey = apiKey;
  cleanKey.trim();
  cleanKey = trimUtf8Bytes(cleanKey, (size_t)MAX_TS_API_KEY);
  tsApiKey = cleanKey;
  tsEnabled = enabled;

  logPrintf("[EEPROM] Запись ThingSpeak: enabled=%s, keyLen=%d (адрес %d, magic 0x%08lX)\n",
            tsEnabled ? "true" : "false", tsApiKey.length(), ADDR_TS_MAGIC, (unsigned long)TS_MAGIC);

  EEPROM.put(ADDR_TS_MAGIC, TS_MAGIC);
  EEPROM.write(ADDR_TS_ENABLED, tsEnabled ? 1 : 0);
  for (int i = 0; i < MAX_TS_API_KEY; i++) {
    char c = (i < (int)tsApiKey.length()) ? tsApiKey[i] : '\0';
    EEPROM.write(ADDR_TS_API_KEY + i, c);
  }
  eepromCommitSafe("ThingSpeak");
}

void loadThingSpeakFromEeprom() {
  uint32_t magic = 0;
  EEPROM.get(ADDR_TS_MAGIC, magic);
  uint8_t enByte = EEPROM.read(ADDR_TS_ENABLED);

  char kBuf[MAX_TS_API_KEY + 1];
  for (int i = 0; i < MAX_TS_API_KEY; i++) {
    kBuf[i] = (char)EEPROM.read(ADDR_TS_API_KEY + i);
  }
  kBuf[MAX_TS_API_KEY] = '\0';

  if (magic == TS_MAGIC) {
    tsEnabled = (enByte != 0);
    String loadedKey = String(kBuf);
    loadedKey.trim();
    tsApiKey = loadedKey;
    logPrintf("[EEPROM] Применены настройки ThingSpeak: enabled=%s, keyLen=%d\n",
              tsEnabled ? "true" : "false", tsApiKey.length());
  } else {
    tsEnabled = DEFAULT_TS_ENABLED;
    tsApiKey = String(DEFAULT_WRITE_API_KEY);
    logPrintf("[EEPROM] Метка ThingSpeak не найдена, использованы значения по умолчанию (enabled=%s)\n",
              tsEnabled ? "true" : "false");
  }
}

void applyDs18b20PinHardware(uint8_t newPin) {
  ds18b20Pin = sanitizeDsPin(newPin);
  pinMode(ds18b20Pin, INPUT_PULLUP);
  dsConvInProgress = false;
  lastTempValid = false;
  lastTempC = NAN;
}

void saveDs18b20ToEeprom(bool enabled, uint8_t pin) {
  ds18b20Enabled = enabled;
  applyDs18b20PinHardware(pin);

  logPrintf("[EEPROM] Запись DS18B20: enabled=%s, pin=GPIO%u (%s) (адрес %d, magic 0x%08lX)\n",
            ds18b20Enabled ? "true" : "false", ds18b20Pin, gpioLabelForPin(ds18b20Pin),
            ADDR_DS_MAGIC, (unsigned long)DS_MAGIC);

  EEPROM.put(ADDR_DS_MAGIC, DS_MAGIC);
  EEPROM.write(ADDR_DS_ENABLED, ds18b20Enabled ? 1 : 0);
  EEPROM.write(ADDR_DS_PIN, ds18b20Pin);
  eepromCommitSafe("DS18B20");
}

void loadDs18b20FromEeprom() {
  uint32_t magic = 0;
  EEPROM.get(ADDR_DS_MAGIC, magic);
  uint8_t enByte = EEPROM.read(ADDR_DS_ENABLED);
  uint8_t rawPin = EEPROM.read(ADDR_DS_PIN);

  if (magic == DS_MAGIC) {
    ds18b20Enabled = (enByte != 0);
    applyDs18b20PinHardware(rawPin);
    logPrintf("[EEPROM] Применены настройки DS18B20: enabled=%s, pin=%s\n",
              ds18b20Enabled ? "true" : "false", gpioLabelForPin(ds18b20Pin));
  } else {
    ds18b20Enabled = DEFAULT_DS18B20_ENABLED;
    applyDs18b20PinHardware(DEFAULT_DS18B20_PIN);
    logPrintf("[EEPROM] Метка DS18B20 не найдена, использованы значения по умолчанию: enabled=%s, pin=%s\n",
              ds18b20Enabled ? "true" : "false", gpioLabelForPin(ds18b20Pin));
  }
}

// --- Драйвер 1-Wire для DS18B20 (неблокирующий запуск преобразования) ---
bool owReset(uint8_t pin) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(500);
  noInterrupts();
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(70);
  bool presence = (digitalRead(pin) == LOW);
  interrupts();
  delayMicroseconds(430);
  return presence;
}

void owWriteBit(uint8_t pin, uint8_t bitVal) {
  noInterrupts();
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  if (bitVal) {
    delayMicroseconds(6);
    pinMode(pin, INPUT_PULLUP);
    delayMicroseconds(64);
  } else {
    delayMicroseconds(60);
    pinMode(pin, INPUT_PULLUP);
    delayMicroseconds(10);
  }
  interrupts();
}

uint8_t owReadBit(uint8_t pin) {
  uint8_t bitVal = 0;
  noInterrupts();
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(3);
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(10);
  bitVal = (digitalRead(pin) == HIGH) ? 1 : 0;
  interrupts();
  delayMicroseconds(53);
  return bitVal;
}

void owWriteByte(uint8_t pin, uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    owWriteBit(pin, (data >> i) & 0x01);
  }
}

uint8_t owReadByte(uint8_t pin) {
  uint8_t val = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (owReadBit(pin)) {
      val |= (1U << i);
    }
  }
  return val;
}

uint8_t owCrc8(const uint8_t* addr, uint8_t len) {
  uint8_t crc = 0;
  while (len--) {
    uint8_t inbyte = *addr++;
    for (uint8_t i = 8; i; i--) {
      uint8_t mix = (crc ^ inbyte) & 0x01;
      crc >>= 1;
      if (mix) crc ^= 0x8C;
      inbyte >>= 1;
    }
  }
  return crc;
}

bool startDs18b20Conversion() {
  if (!owReset(ds18b20Pin)) {
    dsConvInProgress = false;
    return false;
  }
  owWriteByte(ds18b20Pin, 0xCC);
  owWriteByte(ds18b20Pin, 0x44);
  dsConvInProgress = true;
  dsConvStartMs = millis();
  return true;
}

bool tryFinishDs18b20Conversion(float& outTempC) {
  if (!dsConvInProgress) return false;
  unsigned long elapsed = (unsigned long)(millis() - dsConvStartMs);
  if (elapsed < 750UL) {
    return false;
  }
  if (owReadBit(ds18b20Pin) == 0 && elapsed < 900UL) {
    return false;
  }

  dsConvInProgress = false;
  if (!owReset(ds18b20Pin)) {
    return false;
  }
  owWriteByte(ds18b20Pin, 0xCC);
  owWriteByte(ds18b20Pin, 0xBE);

  uint8_t scratchpad[9];
  for (uint8_t i = 0; i < 9; i++) {
    scratchpad[i] = owReadByte(ds18b20Pin);
  }

  if (owCrc8(scratchpad, 8) != scratchpad[8]) {
    return false;
  }

  int16_t raw = (int16_t)((scratchpad[1] << 8) | scratchpad[0]);
  float tempC = (float)raw / 16.0f;
  if (tempC < -55.0f || tempC > 125.0f) {
    return false;
  }
  outTempC = tempC;
  return true;
}

bool isTimeSynchronized() {
  time_t now = time(nullptr);
  return (now > 1700000000);
}

void formatLocalTimeBuf(time_t t, bool includeDate, char* buf, size_t bufLen) {
  if (!buf || bufLen == 0) return;
  buf[0] = '\0';
  if (t <= 1700000000) {
    return;
  }
  struct tm tmInfo;
  localtime_r(&t, &tmInfo);
  if (includeDate) {
    snprintf(buf, bufLen, "%02d.%02d.%04d %02d:%02d:%02d",
             tmInfo.tm_mday, tmInfo.tm_mon + 1, tmInfo.tm_year + 1900,
             tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  } else {
    snprintf(buf, bufLen, "%02d:%02d:%02d",
             tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  }
}

void applyTimezone(int index, bool saveToEeprom) {
  if (index < 0 || index >= TZ_COUNT) {
    index = 0;
  }
  currentTzIndex = index;
  setenv("TZ", TZ_OPTIONS[currentTzIndex].posixTz, 1);
  tzset();

  if (saveToEeprom) {
    logPrintf("[EEPROM] Запись часового пояса: index=%d (%s, %s)\n",
              currentTzIndex, TZ_OPTIONS[currentTzIndex].id, TZ_OPTIONS[currentTzIndex].posixTz);
    EEPROM.put(ADDR_TZ_MAGIC, TZ_MAGIC);
    EEPROM.put(ADDR_TZ_INDEX, currentTzIndex);
    eepromCommitSafe("часового пояса");
  }
}

void loadTimezoneFromEeprom() {
  uint32_t magic = 0;
  int savedIndex = 0;
  EEPROM.get(ADDR_TZ_MAGIC, magic);
  EEPROM.get(ADDR_TZ_INDEX, savedIndex);

  if (magic == TZ_MAGIC && savedIndex >= 0 && savedIndex < TZ_COUNT) {
    applyTimezone(savedIndex, false);
    logPrintf("[EEPROM] Применён сохранённый часовой пояс: [%d] %s\n",
              currentTzIndex, TZ_OPTIONS[currentTzIndex].label);
  } else {
    applyTimezone(0, false);
    logPrintf("[EEPROM] Метка часового пояса не найдена, использован по умолчанию: [%d] %s\n",
              currentTzIndex, TZ_OPTIONS[currentTzIndex].label);
  }
}

void saveDeviceNameToEeprom(const String& name) {
  String clean = name;
  clean.trim();
  if (clean.length() == 0) {
    clean = "Мониторинг АКБ";
  }
  clean = trimUtf8Bytes(clean, (size_t)MAX_DEVICE_NAME);
  deviceName = clean;

  logPrintf("[EEPROM] Запись имени модуля: \"%s\" (длина %d)\n",
            deviceName.c_str(), deviceName.length());

  EEPROM.put(ADDR_NAME_MAGIC, NAME_MAGIC);
  for (int i = 0; i < MAX_DEVICE_NAME; i++) {
    char c = (i < (int)deviceName.length()) ? deviceName[i] : '\0';
    EEPROM.write(ADDR_NAME_DATA + i, c);
  }
  eepromCommitSafe("имени модуля");
}

void loadDeviceNameFromEeprom() {
  uint32_t magic = 0;
  EEPROM.get(ADDR_NAME_MAGIC, magic);

  char buf[MAX_DEVICE_NAME + 1];
  for (int i = 0; i < MAX_DEVICE_NAME; i++) {
    buf[i] = (char)EEPROM.read(ADDR_NAME_DATA + i);
  }
  buf[MAX_DEVICE_NAME] = '\0';

  if (magic == NAME_MAGIC) {
    String loaded = String(buf);
    loaded.trim();
    if (loaded.length() > 0) {
      deviceName = trimUtf8Bytes(loaded, (size_t)MAX_DEVICE_NAME);
    } else {
      deviceName = "Мониторинг АКБ";
    }
    logPrintf("[EEPROM] Применено сохранённое имя модуля: \"%s\"\n", deviceName.c_str());
  } else {
    deviceName = "Мониторинг АКБ";
    logPrintf("[EEPROM] Метка имени не найдена, использовано по умолчанию: \"%s\"\n",
              deviceName.c_str());
  }
}

void saveWifiToEeprom(const String& ssid, const String& pass) {
  String cleanSsid = ssid;
  cleanSsid.trim();
  cleanSsid = trimUtf8Bytes(cleanSsid, (size_t)MAX_WIFI_SSID);

  String cleanPass = trimUtf8Bytes(pass, (size_t)MAX_WIFI_PASS);

  wifiSsid = cleanSsid;
  wifiPass = cleanPass;

  logPrintf("[EEPROM] Запись Wi-Fi: SSID=\"%s\" (длина пароля %d)\n",
            wifiSsid.c_str(), wifiPass.length());

  EEPROM.put(ADDR_WIFI_MAGIC, WIFI_MAGIC);
  for (int i = 0; i < MAX_WIFI_SSID; i++) {
    char c = (i < (int)wifiSsid.length()) ? wifiSsid[i] : '\0';
    EEPROM.write(ADDR_WIFI_SSID + i, c);
  }
  for (int i = 0; i < MAX_WIFI_PASS; i++) {
    char c = (i < (int)wifiPass.length()) ? wifiPass[i] : '\0';
    EEPROM.write(ADDR_WIFI_PASS + i, c);
  }
  eepromCommitSafe("Wi-Fi");
}

void loadWifiFromEeprom() {
  uint32_t magic = 0;
  EEPROM.get(ADDR_WIFI_MAGIC, magic);

  char sBuf[MAX_WIFI_SSID + 1];
  char pBuf[MAX_WIFI_PASS + 1];
  for (int i = 0; i < MAX_WIFI_SSID; i++) {
    sBuf[i] = (char)EEPROM.read(ADDR_WIFI_SSID + i);
  }
  sBuf[MAX_WIFI_SSID] = '\0';

  for (int i = 0; i < MAX_WIFI_PASS; i++) {
    pBuf[i] = (char)EEPROM.read(ADDR_WIFI_PASS + i);
  }
  pBuf[MAX_WIFI_PASS] = '\0';

  if (magic == WIFI_MAGIC) {
    String loadedSsid = String(sBuf);
    loadedSsid.trim();
    if (loadedSsid.length() > 0) {
      wifiSsid = trimUtf8Bytes(loadedSsid, (size_t)MAX_WIFI_SSID);
      wifiPass = trimUtf8Bytes(String(pBuf), (size_t)MAX_WIFI_PASS);
      logPrintf("[EEPROM] Применён сохранённый Wi-Fi: \"%s\"\n", wifiSsid.c_str());
      return;
    }
  }

  wifiSsid = DEFAULT_WIFI_SSID;
  wifiPass = DEFAULT_WIFI_PASSWORD;
  logPrintf("[EEPROM] Настройки Wi-Fi не найдены, использованы по умолчанию: \"%s\"\n",
            wifiSsid.c_str());
}

void setupNtpTime() {
  applyTimezone(currentTzIndex, false);
  configTime(TZ_OPTIONS[currentTzIndex].posixTz, NTP_SERVER_1, NTP_SERVER_2, NTP_SERVER_3);
}

int readAveragedAdc(int samples = 32) {
  long sum = 0;
  for (int i = 0; i < samples; i++) {
    sum += analogRead(A0);
    if ((i & 7) == 7) {
      yield();
    }
  }
  return (int)(sum / samples);
}

float readRawBatteryVoltage(int rawAdc) {
  float pinVoltage = (rawAdc / 1023.0f) * 1.0f;
  return pinVoltage * dividerRatio * calibrationFactor;
}

float applyVoltageEma(float measuredVoltage) {
  if (!voltageFilterInitialized) {
    filteredVoltage = measuredVoltage;
    voltageFilterInitialized = true;
  } else {
    filteredVoltage = (voltageEmaAlpha * measuredVoltage) +
                      ((1.0f - voltageEmaAlpha) * filteredVoltage);
  }
  return filteredVoltage;
}

void recordMeasurement(int rawAdc, float voltage, int percent) {
  lastRawAdc = rawAdc;
  lastVoltage = voltage;
  lastPercent = percent;

  if (!historyBuf || historyCapacity <= 0) {
    return;
  }

  unsigned long nowMs = millis();
  time_t nowEpoch = time(nullptr);
  bool synced = (nowEpoch > 1700000000);
  bool tValid = (ds18b20Enabled && lastTempValid && isfinite(lastTempC));

  historyBuf[historyHead].timestampMs = nowMs;
  historyBuf[historyHead].epochTime   = synced ? nowEpoch : 0;
  historyBuf[historyHead].timeSynced  = synced;
  historyBuf[historyHead].voltage     = voltage;
  historyBuf[historyHead].percent     = percent;
  historyBuf[historyHead].rawAdc      = rawAdc;
  historyBuf[historyHead].tempC       = tValid ? lastTempC : NAN;
  historyBuf[historyHead].tempValid   = tValid;
  historyBuf[historyHead].valid       = true;

  historyHead = (historyHead + 1) % historyCapacity;
  if (historyCount < historyCapacity) {
    historyCount++;
  }
}

void printStatus(float voltage, int percent, int rawAdc) {
  long voltageCenti = lroundf(voltage * 100.0f);
  bool tValidNow = (ds18b20Enabled && lastTempValid && isfinite(lastTempC));
  long tempDeciNow = tValidNow ? lroundf(lastTempC * 10.0f) : 0L;

  bool changed = !prevStatusLogged ||
                 (rawAdc != prevLoggedRawAdc) ||
                 (voltageCenti != prevLoggedVoltageCenti) ||
                 (percent != prevLoggedPercent) ||
                 (ds18b20Enabled != prevLoggedDsEnabled) ||
                 (ds18b20Pin != prevLoggedDsPin) ||
                 (tValidNow != prevLoggedTempValid) ||
                 (tValidNow && tempDeciNow != prevLoggedTempDeci);

  if (!changed) {
    return;
  }

  prevStatusLogged = true;
  prevLoggedRawAdc = rawAdc;
  prevLoggedVoltageCenti = voltageCenti;
  prevLoggedPercent = percent;
  prevLoggedDsEnabled = ds18b20Enabled;
  prevLoggedDsPin = ds18b20Pin;
  prevLoggedTempValid = tValidNow;
  prevLoggedTempDeci = tempDeciNow;

  if (ds18b20Enabled) {
    if (tValidNow) {
      logPrintf("[%lu мс] ADC: %d | АКБ (EMA): %.2f В | Заряд: %d%% | DS18B20 (%s): %.2f °C\n",
                millis(), rawAdc, voltage, percent, gpioLabelForPin(ds18b20Pin), lastTempC);
    } else {
      logPrintf("[%lu мс] ADC: %d | АКБ (EMA): %.2f В | Заряд: %d%% | DS18B20 (%s): %s\n",
                millis(), rawAdc, voltage, percent, gpioLabelForPin(ds18b20Pin),
                dsConvInProgress ? "измерение..." : "нет ответа");
    }
  } else {
    logPrintf("[%lu мс] ADC: %d | АКБ (EMA): %.2f В | Заряд (оценка): %d%% | DS18B20: отключён\n",
              millis(), rawAdc, voltage, percent);
  }
  if (voltage < lowVoltageAlarmV) {
    logPrintf("ВНИМАНИЕ: Напряжение АКБ ниже %.2f В (текущее: %.2f В)!\n",
              lowVoltageAlarmV, voltage);
  }
}

void applyWiFiModeAndSleep() {
  WiFiMode_t targetMode = setupApActive ? WIFI_AP : WIFI_STA;
  if (WiFi.getMode() != targetMode) {
    WiFi.mode(targetMode);
  }
  WiFiSleepType_t targetSleep = setupApActive ? WIFI_NONE_SLEEP : WIFI_MODEM_SLEEP;
  WiFi.setSleepMode(targetSleep);
}

void startSetupAccessPoint() {
  logPrintln(F("[AP] Активация точки доступа для настройки (до перезагрузки модуля)..."));
  setupApActive = true;
  wifiConnectInProgress = false;
  wifiNtpConfiguredForConn = false;

  WiFi.persistent(false);
  WiFi.disconnect(true);
  applyWiFiModeAndSleep();

  IPAddress apIp(192, 168, 4, 1);
  IPAddress apGateway(192, 168, 4, 1);
  IPAddress apSubnet(255, 255, 255, 0);

  WiFi.softAPdisconnect(true);
  delay(50);

  if (!WiFi.softAPConfig(apIp, apGateway, apSubnet)) {
    logPrintln(F("[AP] Предупреждение: WiFi.softAPConfig вернул false"));
  }

  bool apOk = WiFi.softAP(SETUP_AP_SSID, SETUP_AP_PASSWORD, 1, false, 4);
  delay(50);

  if (apOk) {
    logPrintf("[AP] Точка доступа запущена: SSID=\"%s\", пароль=\"%s\", IP=%s\n",
              SETUP_AP_SSID, SETUP_AP_PASSWORD, WiFi.softAPIP().toString().c_str());
  } else {
    logPrintln(F("[AP] Ошибка запуска точки доступа"));
  }
}

const int AP_CLIENT_EVENT_CAP = 8;

struct ApClientEvent {
  bool connected;
  uint8_t mac[6];
  uint8_t aid;
};

volatile ApClientEvent apEventQueue[AP_CLIENT_EVENT_CAP];
volatile uint8_t apEventHead  = 0;
volatile uint8_t apEventTail  = 0;
volatile uint8_t apEventCount = 0;

WiFiEventHandler apStationConnectedHandler;
WiFiEventHandler apStationDisconnectedHandler;

void enqueueApClientEvent(bool connected, const uint8_t mac[6], uint8_t aid) {
  noInterrupts();
  if (apEventCount >= AP_CLIENT_EVENT_CAP) {
    apEventTail = (apEventTail + 1) % AP_CLIENT_EVENT_CAP;
    apEventCount--;
  }
  apEventQueue[apEventHead].connected = connected;
  memcpy((void*)apEventQueue[apEventHead].mac, mac, 6);
  apEventQueue[apEventHead].aid = aid;
  apEventHead = (apEventHead + 1) % AP_CLIENT_EVENT_CAP;
  apEventCount++;
  interrupts();
}

void onApStationConnected(const WiFiEventSoftAPModeStationConnected& evt) {
  enqueueApClientEvent(true, evt.mac, evt.aid);
}

void onApStationDisconnected(const WiFiEventSoftAPModeStationDisconnected& evt) {
  enqueueApClientEvent(false, evt.mac, evt.aid);
}

void setupApStationEvents() {
  apStationConnectedHandler = WiFi.onSoftAPModeStationConnected(&onApStationConnected);
  apStationDisconnectedHandler = WiFi.onSoftAPModeStationDisconnected(&onApStationDisconnected);
}

void pollApStationEvents() {
  while (true) {
    ApClientEvent ev;
    bool hasEv = false;
    noInterrupts();
    if (apEventCount > 0) {
      ev.connected = apEventQueue[apEventTail].connected;
      memcpy(ev.mac, (const void*)apEventQueue[apEventTail].mac, 6);
      ev.aid = apEventQueue[apEventTail].aid;
      apEventTail = (apEventTail + 1) % AP_CLIENT_EVENT_CAP;
      apEventCount--;
      hasEv = true;
    }
    interrupts();

    if (!hasEv) break;

    if (ev.connected) {
      logPrintf("[AP] Подключился клиент: MAC %02X:%02X:%02X:%02X:%02X:%02X (AID=%u)\n",
                ev.mac[0], ev.mac[1], ev.mac[2], ev.mac[3], ev.mac[4], ev.mac[5],
                (unsigned int)ev.aid);
    } else {
      logPrintf("[AP] Отключился клиент: MAC %02X:%02X:%02X:%02X:%02X:%02X (AID=%u)\n",
                ev.mac[0], ev.mac[1], ev.mac[2], ev.mac[3], ev.mac[4], ev.mac[5],
                (unsigned int)ev.aid);
    }
  }
}

void pollApButtonTripleClick() {
  unsigned long now = millis();
  uint8_t reading = digitalRead(AP_BUTTON_PIN);

  if (reading != btnLastReading) {
    btnLastEdgeMs = now;
    btnLastReading = reading;
  }

  if (isElapsed(now, btnLastEdgeMs, BUTTON_DEBOUNCE_MS) && reading != btnStableState) {
    btnStableState = reading;

    if (btnStableState == LOW) {
      if (btnPressCount == 0 || isElapsed(now, btnFirstPressMs, TRIPLE_CLICK_WIN_MS)) {
        btnPressCount = 1;
        btnFirstPressMs = now;
      } else {
        btnPressCount++;
      }

      logPrintf("[Кнопка] Нажатие %u/3 на пине D2\n", btnPressCount);

      if (btnPressCount >= 3) {
        btnPressCount = 0;
        btnFirstPressMs = 0;
        startSetupAccessPoint();
      }
    }
  }

  if (btnPressCount > 0 && isElapsed(now, btnFirstPressMs, TRIPLE_CLICK_WIN_MS)) {
    btnPressCount = 0;
    btnFirstPressMs = 0;
  }
}

void startWiFiConnectAsync(bool forceReconnect = false) {
  if (setupApActive) {
    wifiConnectInProgress = false;
    return;
  }
  if (wifiSsid.length() == 0) {
    wifiConnectInProgress = false;
    return;
  }

  if (!forceReconnect && WiFi.status() == WL_CONNECTED && WiFi.SSID() == wifiSsid) {
    wifiConnectInProgress = false;
    return;
  }

  applyWiFiModeAndSleep();
  if (forceReconnect || WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect();
  }

  logPrintf("[Wi-Fi] Подключение к сети \"%s\"...\n", wifiSsid.c_str());
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
  wifiConnectInProgress = true;
  wifiConnectStartMs = millis();
  wifiLastRetryMs = wifiConnectStartMs;
  wifiNtpConfiguredForConn = false;
}

void pollWiFiConnectAsync() {
  if (setupApActive) {
    wifiConnectInProgress = false;
    return;
  }
  if (wifiSsid.length() == 0) return;

  if (WiFi.status() == WL_CONNECTED) {
    if (wifiConnectInProgress || !wifiNtpConfiguredForConn) {
      wifiConnectInProgress = false;
      wifiNtpConfiguredForConn = true;
      logPrint(F("[Wi-Fi] Подключен, IP: "));
      logPrintln(WiFi.localIP());
      setupNtpTime();
    }
    return;
  }

  unsigned long now = millis();
  if (!wifiConnectInProgress) {
    if (isElapsed(now, wifiLastRetryMs, 15000UL)) {
      startWiFiConnectAsync(false);
    }
    return;
  }

  if (isElapsed(now, wifiConnectStartMs, 20000UL)) {
    wifiConnectInProgress = false;
    wifiLastRetryMs = now;
    logPrintln(F("[Wi-Fi] Таймаут подключения (20 с), повторная попытка через 15 с"));
  }
}

// --- Потоковые helpers для JSON без крупных аллокаций String ---
void streamEscapedStr(const char* s) {
  if (!s) return;
  char chunk[129];
  size_t pos = 0;
  for (size_t i = 0; s[i] != '\0'; i++) {
    uint8_t u = static_cast<uint8_t>(s[i]);
    const char* esc = nullptr;
    char hexBuf[8];
    if (u == '\\') esc = "\\\\";
    else if (u == '"') esc = "\\\"";
    else if (u == '\n') esc = "\\n";
    else if (u == '\r') esc = "\\r";
    else if (u == '\t') esc = "\\t";
    else if (u < 0x20) {
      snprintf(hexBuf, sizeof(hexBuf), "\\u%04X", (unsigned int)u);
      esc = hexBuf;
    }

    if (esc) {
      size_t eLen = strlen(esc);
      if (pos + eLen >= sizeof(chunk) - 1) {
        chunk[pos] = '\0';
        server.sendContent(chunk);
        pos = 0;
      }
      memcpy(chunk + pos, esc, eLen);
      pos += eLen;
    } else {
      if (pos >= sizeof(chunk) - 1) {
        chunk[pos] = '\0';
        server.sendContent(chunk);
        pos = 0;
      }
      chunk[pos++] = static_cast<char>(u);
    }
  }
  if (pos > 0) {
    chunk[pos] = '\0';
    server.sendContent(chunk);
  }
}

void streamJsonStrField(const char* key, const char* val, bool trailingComma = true) {
  char head[96];
  snprintf(head, sizeof(head), "\"%s\":\"", key);
  server.sendContent(head);
  streamEscapedStr(val ? val : "");
  server.sendContent(trailingComma ? "\"," : "\"");
}

void streamJsonBoolField(const char* key, bool val, bool trailingComma = true) {
  char buf[96];
  snprintf(buf, sizeof(buf), "\"%s\":%s%s", key, val ? "true" : "false", trailingComma ? "," : "");
  server.sendContent(buf);
}

void streamJsonLongField(const char* key, long val, bool trailingComma = true) {
  char buf[96];
  snprintf(buf, sizeof(buf), "\"%s\":%ld%s", key, val, trailingComma ? "," : "");
  server.sendContent(buf);
}

void streamJsonULongField(const char* key, unsigned long val, bool trailingComma = true) {
  char buf[96];
  snprintf(buf, sizeof(buf), "\"%s\":%lu%s", key, val, trailingComma ? "," : "");
  server.sendContent(buf);
}

void streamJsonFloatField(const char* key, float val, uint8_t dec, bool trailingComma = true) {
  char fmt[24];
  snprintf(fmt, sizeof(fmt), "\"%%s\":%%.%uf%%s", (unsigned int)dec);
  char buf[112];
  snprintf(buf, sizeof(buf), fmt, key, val, trailingComma ? "," : "");
  server.sendContent(buf);
}

void sendToThingSpeak(float voltage, int percent) {
  if (!tsEnabled) {
    return;
  }
  if (tsApiKey.length() == 0) {
    logPrintln(F("[ThingSpeak] Пропуск: API_KEY не задан"));
    return;
  }

  if (setupApActive) {
    return;
  }
  if (WiFi.status() != WL_CONNECTED) {
    logPrintln(F("[ThingSpeak] Пропуск: нет Wi-Fi"));
    startWiFiConnectAsync(false);
    return;
  }

  WiFiClient client;
  HTTPClient http;

  bool hasTemp = (ds18b20Enabled && lastTempValid && isfinite(lastTempC));

  String url;
  url.reserve(160);
  url += THINGSPEAK_SERVER;
  url += "?api_key=";
  url += tsApiKey;
  url += "&field1=";
  url += String(voltage, 2);
  url += "&field2=";
  url += String(percent);

  if (hasTemp) {
    url += "&field3=";
    url += String(lastTempC, 2);
  }

  http.setTimeout(8000);
  if (http.begin(client, url)) {
    int httpCode = http.GET();
    if (httpCode > 0) {
      String body = http.getString();
      body.trim();
      logPrintf("[ThingSpeak] GET %s -> HTTP %d, ответ: %s\n",
                THINGSPEAK_SERVER, httpCode, body.c_str());
    } else {
      logPrintf("[ThingSpeak] GET %s -> ошибка HTTP: %s\n",
                THINGSPEAK_SERVER, http.errorToString(httpCode).c_str());
    }
    http.end();
  } else {
    logPrintf("[ThingSpeak] GET %s -> ошибка инициализации HTTPClient\n", THINGSPEAK_SERVER);
  }
}

void streamDataJson() {
  unsigned long nowMs = millis();
  bool syncedNow = isTimeSynchronized();
  time_t nowEpoch = time(nullptr);
  bool tempOkNow = (ds18b20Enabled && lastTempValid && isfinite(lastTempC));

  char timeBuf[24];
  formatLocalTimeBuf(nowEpoch, true, timeBuf, sizeof(timeBuf));

  char ipBuf[20];
  IPAddress lip = WiFi.localIP();
  snprintf(ipBuf, sizeof(ipBuf), "%u.%u.%u.%u", lip[0], lip[1], lip[2], lip[3]);

  char apIpBuf[20];
  IPAddress aip = WiFi.softAPIP();
  snprintf(apIpBuf, sizeof(apIpBuf), "%u.%u.%u.%u", aip[0], aip[1], aip[2], aip[3]);

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json; charset=utf-8", "");

  server.sendContent("{");
  streamJsonStrField("firmwareVersion", FIRMWARE_VERSION);
  streamJsonStrField("deviceName", deviceName.c_str());
  streamJsonStrField("wifiSsid", wifiSsid.c_str());
  streamJsonBoolField("wifiPassSet", wifiPass.length() > 0);
  streamJsonStrField("tsApiKey", tsApiKey.c_str());
  streamJsonBoolField("tsEnabled", tsEnabled);
  streamJsonBoolField("ds18b20Enabled", ds18b20Enabled);
  streamJsonLongField("ds18b20Pin", (long)ds18b20Pin);
  streamJsonStrField("ds18b20PinLabel", gpioLabelForPin(ds18b20Pin));
  streamJsonBoolField("tempValid", tempOkNow);
  if (tempOkNow) {
    streamJsonFloatField("tempC", lastTempC, 1);
  } else {
    server.sendContent("\"tempC\":null,");
  }
  streamJsonFloatField("vMinSoc", vMinSoc, 2);
  streamJsonFloatField("vMaxSoc", vMaxSoc, 2);
  streamJsonFloatField("dividerRatio", dividerRatio, 3);
  streamJsonFloatField("calibrationFactor", calibrationFactor, 4);
  streamJsonFloatField("emaAlpha", voltageEmaAlpha, 2);
  streamJsonFloatField("lowAlarmV", lowVoltageAlarmV, 2);
  streamJsonFloatField("minChartSpanV", minChartSpanV, 2);
  streamJsonULongField("sampleIntervalSec", sampleIntervalSec);
  streamJsonULongField("sendIntervalSec", sendIntervalSec);
  streamJsonULongField("historyStepMin", historyStepMin);
  streamJsonLongField("historyLimit", historyCapacity);
  streamJsonLongField("minHistoryLimit", MIN_HISTORY_SIZE);
  streamJsonLongField("maxHistoryLimit", MAX_HISTORY_SIZE);

  // Данные расчёта автономности и времени до полного заряда
  streamJsonBoolField("autonomyInfinite", autonomyInfinite);
  streamJsonLongField("autonomyMinutes", autonomyMinutes);
  streamJsonLongField("chargeMinutes", chargeMinutes);
  streamJsonFloatField("autonomyRateVPerHour", autonomyRateVPerHour, 3);
  streamJsonStrField("autonomyState", autonomyStateCode);

  server.sendContent("\"defaults\":{");
  streamJsonLongField("historyLimit", DEFAULT_HISTORY_SIZE);
  streamJsonULongField("historyStepMin", DEFAULT_HIST_STEP_MIN);
  streamJsonFloatField("vMinSoc", DEFAULT_V_MIN_SOC, 2);
  streamJsonFloatField("vMaxSoc", DEFAULT_V_MAX_SOC, 2);
  streamJsonFloatField("dividerRatio", DEFAULT_DIVIDER_RATIO, 3);
  streamJsonFloatField("calibrationFactor", DEFAULT_CALIBRATION_FACTOR, 4);
  streamJsonFloatField("emaAlpha", DEFAULT_VOLTAGE_EMA_ALPHA, 2);
  streamJsonFloatField("lowAlarmV", DEFAULT_LOW_VOLTAGE_ALARM_V, 2);
  streamJsonFloatField("minChartSpanV", DEFAULT_MIN_CHART_SPAN_V, 2);
  streamJsonULongField("sampleIntervalSec", DEFAULT_SAMPLE_SEC);
  streamJsonULongField("sendIntervalSec", DEFAULT_SEND_SEC);
  streamJsonLongField("ds18b20Pin", (long)DEFAULT_DS18B20_PIN, false);
  server.sendContent("},");

  server.sendContent("\"allowedDsPins\":[");
  for (int i = 0; i < ALLOWED_DS_PIN_COUNT; i++) {
    if (i > 0) server.sendContent(",");
    char pBuf[64];
    uint8_t pinNum = ALLOWED_DS_PINS[i];
    snprintf(pBuf, sizeof(pBuf), "{\"pin\":%u,\"label\":\"%s\"}",
             (unsigned int)pinNum, gpioLabelForPin(pinNum));
    server.sendContent(pBuf);
  }
  server.sendContent("],");

  streamJsonULongField("uptimeSec", nowMs / 1000UL);
  streamJsonStrField("ip", ipBuf);
  streamJsonBoolField("apActive", setupApActive);
  streamJsonStrField("apIp", apIpBuf);
  streamJsonStrField("apSsid", SETUP_AP_SSID);
  streamJsonBoolField("wifiConnected", WiFi.status() == WL_CONNECTED);
  streamJsonULongField("freeHeap", (unsigned long)ESP.getFreeHeap());
  streamJsonFloatField("cpuLoad", cpuLoadPercent, 1);
  streamJsonBoolField("timeSynced", syncedNow);
  streamJsonStrField("currentTime", syncedNow ? timeBuf : "");
  streamJsonLongField("tzIndex", currentTzIndex);
  streamJsonStrField("tzId", TZ_OPTIONS[currentTzIndex].id);
  streamJsonStrField("tzLabel", TZ_OPTIONS[currentTzIndex].label);

  server.sendContent("\"timezones\":[");
  for (int i = 0; i < TZ_COUNT; i++) {
    if (i > 0) server.sendContent(",");
    server.sendContent("{");
    streamJsonLongField("index", i);
    streamJsonStrField("id", TZ_OPTIONS[i].id);
    streamJsonStrField("label", TZ_OPTIONS[i].label, false);
    server.sendContent("}");
  }
  server.sendContent("],");

  streamJsonFloatField("voltage", lastVoltage, 2);
  streamJsonLongField("percent", lastPercent);
  streamJsonLongField("rawAdc", lastRawAdc);
  streamJsonBoolField("lowAlarm", lastVoltage < lowVoltageAlarmV);
  streamJsonFloatField("alarmThreshold", lowVoltageAlarmV, 2);
  server.sendContent("\"history\":[");

  if (historyBuf && historyCount > 0 && historyCapacity > 0) {
    int startIdx = (historyHead - historyCount + historyCapacity) % historyCapacity;
    for (int i = 0; i < historyCount; i++) {
      int idx = (startIdx + i) % historyCapacity;
      const Measurement& m = historyBuf[idx];
      unsigned long ageSec = (nowMs >= m.timestampMs) ? ((nowMs - m.timestampMs) / 1000UL) : 0UL;
      unsigned long upSec  = m.timestampMs / 1000UL;

      char rowTimeBuf[16];
      rowTimeBuf[0] = '\0';
      if (m.timeSynced && m.epochTime > 1700000000) {
        formatLocalTimeBuf(m.epochTime, false, rowTimeBuf, sizeof(rowTimeBuf));
      } else if (syncedNow && nowEpoch >= (time_t)ageSec) {
        formatLocalTimeBuf(nowEpoch - (time_t)ageSec, false, rowTimeBuf, sizeof(rowTimeBuf));
      }

      bool rowTempValid = (m.tempValid && isfinite(m.tempC));

      if (i > 0) server.sendContent(",");
      server.sendContent("{");
      streamJsonULongField("tSec", upSec);
      streamJsonULongField("ageSec", ageSec);
      streamJsonStrField("timeStr", rowTimeBuf);
      streamJsonFloatField("v", m.voltage, 2);
      streamJsonLongField("pct", m.percent);
      streamJsonBoolField("tempValid", rowTempValid);
      if (rowTempValid) {
        streamJsonFloatField("tempC", m.tempC, 1, false);
      } else {
        server.sendContent("\"tempC\":null");
      }
      server.sendContent("}");
      if ((i & 3) == 3) {
        yield();
      }
    }
  }

  server.sendContent("]}");
  server.sendContent("");
}

void streamLogsJson() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json; charset=utf-8", "");

  server.sendContent("{");
  streamJsonLongField("capacity", SERIAL_LOG_CAPACITY);
  streamJsonLongField("count", serialLogCount);
  streamJsonULongField("latestSeq", serialLogSeq);
  server.sendContent("\"lines\":[");
  if (serialLogCount > 0) {
    int startIdx = (serialLogHead - serialLogCount + SERIAL_LOG_CAPACITY) % SERIAL_LOG_CAPACITY;
    for (int i = 0; i < serialLogCount; i++) {
      int idx = (startIdx + i) % SERIAL_LOG_CAPACITY;
      if (i > 0) server.sendContent(",");
      server.sendContent("{");
      streamJsonULongField("seq", serialLogBuf[idx].seq);
      streamJsonStrField("text", serialLogBuf[idx].text, false);
      server.sendContent("}");
      if ((i & 3) == 3) {
        yield();
      }
    }
  }
  server.sendContent("]}");
  server.sendContent("");
}

void handleRoot() {
  static const char HTML_PAGE[] PROGMEM =
    "<!DOCTYPE html>\n"
    "<html lang=\"ru\">\n"
    "<head>\n"
    "<meta charset=\"UTF-8\">\n"
    "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
    "<title>Мониторинг АКБ (Локальный)</title>\n"
    "<style>\n"
    "  :root { --bg:#f4f6f9; --card:#fff; --text:#1c2430; --muted:#64748b; --line:#e2e8f0; --accent:#0f766e; --danger:#b91c1c; }\n"
    "  * { box-sizing:border-box; }\n"
    "  body { margin:0; padding:16px; font-family:-apple-system,BlinkMacSystemFont,\"Segoe UI\",Roboto,sans-serif; background:var(--bg); color:var(--text); }\n"
    "  .wrap { max-width:920px; margin:0 auto; }\n"
    "  header { display:flex; flex-wrap:wrap; justify-content:space-between; align-items:center; gap:8px; margin-bottom:10px; }\n"
    "  .header-actions { display:inline-flex; flex-wrap:wrap; align-items:center; gap:6px; }\n"
    "  h1 { margin:0; font-size:1.35rem; }\n"
    "  .edit-btn { padding:5px 10px; border-radius:6px; border:1px solid #cbd5e1; background:#fff; color:var(--text); font-size:0.84rem; cursor:pointer; }\n"
    "  .edit-btn:hover { background:#f8fafc; }\n"
    "  .danger-btn { padding:6px 12px; border-radius:6px; border:1px solid #fecaca; background:#fef2f2; color:var(--danger); font-size:0.86rem; font-weight:600; cursor:pointer; }\n"
    "  .danger-btn:hover { background:#fee2e2; }\n"
    "  .primary-btn { padding:6px 14px; border-radius:6px; border:1px solid var(--accent); background:var(--accent); color:#fff; font-size:0.86rem; font-weight:600; cursor:pointer; }\n"
    "  .primary-btn:disabled, .edit-btn:disabled, .danger-btn:disabled { opacity:0.6; cursor:not-allowed; }\n"
    "  .meta { font-size:0.85rem; color:var(--muted); margin-bottom:14px; }\n"
    "  .auth-panel, .settings-panel { display:none; background:var(--card); border:1px solid var(--line); border-radius:10px; padding:14px; margin-bottom:14px; }\n"
    "  .auth-panel.show, .settings-panel.show { display:block; }\n"
    "  .auth-title { font-size:0.95rem; font-weight:700; margin-bottom:10px; }\n"
    "  .auth-err { font-size:0.84rem; color:var(--danger); font-weight:600; margin-left:6px; }\n"
    "  .settings-section-title { font-size:0.82rem; font-weight:700; text-transform:uppercase; letter-spacing:0.03em; color:var(--accent); margin:12px 0 8px 0; padding-top:10px; border-top:1px solid var(--line); }\n"
    "  .settings-section-title:first-child { margin-top:0; padding-top:0; border-top:none; }\n"
    "  .settings-row { display:flex; flex-wrap:wrap; align-items:center; gap:8px; margin-bottom:10px; }\n"
    "  .settings-row label.fld { font-size:0.88rem; color:var(--muted); font-weight:600; min-width:195px; }\n"
    "  .range-sep { font-size:0.9rem; color:var(--muted); font-weight:600; }\n"
    "  .chk-inline { display:inline-flex; align-items:center; gap:5px; font-size:0.85rem; color:var(--text); cursor:pointer; user-select:none; }\n"
    "  input[type=\"text\"], input[type=\"password\"], input[type=\"number\"], select { padding:6px 8px; border-radius:6px; border:1px solid #cbd5e1; background:#fff; color:var(--text); font-size:0.88rem; }\n"
    "  input[type=\"file\"] { font-size:0.84rem; color:var(--text); max-width:100%; }\n"
    "  .settings-actions { display:flex; flex-wrap:wrap; align-items:center; gap:8px; margin-top:12px; padding-top:10px; border-top:1px solid var(--line); }\n"
    "  .clock-line { font-size:0.84rem; color:var(--muted); margin-top:8px; }\n"
    "  .save-note { font-size:0.84rem; color:var(--accent); margin-left:4px; }\n"
    "  .grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(180px,1fr)); gap:12px; margin-bottom:14px; }\n"
    "  .card { background:var(--card); border:1px solid var(--line); border-radius:10px; padding:14px; }\n"
    "  .label { font-size:0.8rem; color:var(--muted); margin-bottom:6px; }\n"
    "  .val { font-size:1.75rem; font-weight:700; }\n"
    "  .sub { font-size:0.8rem; color:var(--muted); margin-top:4px; }\n"
    "  .alarm { display:none; background:#fef2f2; border:1px solid #fecaca; color:var(--danger); padding:10px 14px; border-radius:8px; font-weight:600; margin-bottom:14px; }\n"
    "  .alarm.show { display:block; }\n"
    "  svg { width:100%; height:260px; display:block; background:#fafbfc; border:1px solid var(--line); border-radius:8px; }\n"
    "  .table-wrap { max-height:300px; overflow-y:auto; border:1px solid var(--line); border-radius:8px; }\n"
    "  table { width:100%; border-collapse:collapse; font-size:0.9rem; }\n"
    "  th, td { padding:8px 10px; border-bottom:1px solid var(--line); text-align:left; }\n"
    "  th { position:sticky; top:0; background:#f8fafc; color:var(--muted); font-weight:600; }\n"
    "  tr:last-child td { border-bottom:none; }\n"
    "</style>\n"
    "</head>\n"
    "<body>\n"
    "<div class=\"wrap\">\n"
    "  <header>\n"
    "    <h1 id=\"deviceTitle\">Мониторинг АКБ</h1>\n"
    "    <div class=\"header-actions\">\n"
    "      <button type=\"button\" class=\"edit-btn\" id=\"settingsToggleBtn\" onclick=\"handleSettingsButtonClick()\">Настройки</button>\n"
    "      <button type=\"button\" class=\"edit-btn\" id=\"logsPageBtn\" onclick=\"window.location.href='/logs'\">Журнал</button>\n"
    "    </div>\n"
    "  </header>\n"
    "\n"
    "  <div class=\"meta\" id=\"metaInfo\">Опрос раз в минуту · Локальный доступ</div>\n"
    "\n"
    "  <div class=\"auth-panel\" id=\"authPanel\">\n"
    "    <div class=\"auth-title\">Авторизация для доступа к настройкам</div>\n"
    "    <form onsubmit=\"submitSettingsAuth(event)\">\n"
    "      <div class=\"settings-row\">\n"
    "        <label class=\"fld\" for=\"authUserInput\">Логин:</label>\n"
    "        <input type=\"text\" id=\"authUserInput\" autocomplete=\"off\" placeholder=\"Логин\">\n"
    "      </div>\n"
    "      <div class=\"settings-row\" style=\"margin-bottom:0;\">\n"
    "        <label class=\"fld\" for=\"authPassInput\">Пароль:</label>\n"
    "        <input type=\"password\" id=\"authPassInput\" autocomplete=\"new-password\" placeholder=\"Пароль\">\n"
    "      </div>\n"
    "      <div class=\"settings-actions\">\n"
    "        <button type=\"submit\" class=\"primary-btn\" id=\"authSubmitBtn\">Войти</button>\n"
    "        <button type=\"button\" class=\"edit-btn\" onclick=\"closeAuthPanel()\">Отмена</button>\n"
    "        <span class=\"auth-err\" id=\"authErrorMsg\"></span>\n"
    "      </div>\n"
    "    </form>\n"
    "  </div>\n"
    "\n"
    "  <div class=\"settings-panel\" id=\"settingsPanel\">\n"
    "    <div class=\"settings-section-title\">Основные параметры</div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"deviceNameInput\">Имя модуля:</label>\n"
    "      <input type=\"text\" id=\"deviceNameInput\" maxlength=\"48\" placeholder=\"Название модуля\">\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"historyLimitInput\">Записей в истории:</label>\n"
    "      <input type=\"number\" id=\"historyLimitInput\" min=\"5\" max=\"100\" step=\"1\" style=\"width:95px;\">\n"
    "      <span class=\"sub\" id=\"historyLimitHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"historyStepMinInput\">Шаг таблицы истории:</label>\n"
    "      <input type=\"number\" id=\"historyStepMinInput\" min=\"1\" max=\"360\" step=\"1\" style=\"width:95px;\">\n"
    "      <span class=\"sub\" id=\"historyStepHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"vMinInput\">Диапазон заряда (0–100%):</label>\n"
    "      <input type=\"number\" id=\"vMinInput\" min=\"0\" max=\"100\" step=\"0.01\" style=\"width:95px;\">\n"
    "      <span class=\"range-sep\">–</span>\n"
    "      <input type=\"number\" id=\"vMaxInput\" min=\"0\" max=\"100\" step=\"0.01\" style=\"width:95px;\">\n"
    "      <span class=\"sub\" id=\"socRangeHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"tzSelect\">Часовой пояс:</label>\n"
    "      <select id=\"tzSelect\"></select>\n"
    "    </div>\n"
    "\n"
    "    <div class=\"settings-section-title\">Коэффициенты, пороги и интервалы</div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"dividerRatioInput\">Коэффициент делителя:</label>\n"
    "      <input type=\"number\" id=\"dividerRatioInput\" min=\"0.1\" max=\"500\" step=\"0.001\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"dividerHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"calibFactorInput\">Калибровка напряжения:</label>\n"
    "      <input type=\"number\" id=\"calibFactorInput\" min=\"0.1\" max=\"10\" step=\"0.0001\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"calibHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"emaAlphaInput\">Сглаживание EMA (alpha):</label>\n"
    "      <input type=\"number\" id=\"emaAlphaInput\" min=\"0.01\" max=\"1\" step=\"0.01\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"emaHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"lowAlarmVInput\">Порог тревоги АКБ:</label>\n"
    "      <input type=\"number\" id=\"lowAlarmVInput\" min=\"0\" max=\"100\" step=\"0.01\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"alarmHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"minChartSpanVInput\">Мин. размах оси Y графика:</label>\n"
    "      <input type=\"number\" id=\"minChartSpanVInput\" min=\"0.05\" max=\"50\" step=\"0.05\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"chartSpanHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"sampleSecInput\">Интервал опроса АЦП:</label>\n"
    "      <input type=\"number\" id=\"sampleSecInput\" min=\"5\" max=\"3600\" step=\"1\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"sampleSecHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"sendSecInput\">Интервал ThingSpeak:</label>\n"
    "      <input type=\"number\" id=\"sendSecInput\" min=\"15\" max=\"86400\" step=\"1\" style=\"width:105px;\">\n"
    "      <span class=\"sub\" id=\"sendSecHint\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "\n"
    "    <div class=\"settings-section-title\">Телеметрия и датчик температуры</div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"tsApiKeyInput\">ThingSpeak API_KEY:</label>\n"
    "      <input type=\"text\" id=\"tsApiKeyInput\" maxlength=\"32\" placeholder=\"Write API Key\" style=\"width:210px;\">\n"
    "      <label class=\"chk-inline\">\n"
    "        <input type=\"checkbox\" id=\"tsEnabledCheck\">\n"
    "        <span>Отправлять данные в ThingSpeak</span>\n"
    "      </label>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"ds18b20EnabledCheck\">Датчик DS18B20:</label>\n"
    "      <label class=\"chk-inline\">\n"
    "        <input type=\"checkbox\" id=\"ds18b20EnabledCheck\">\n"
    "        <span>Опрашивать датчик температуры DS18B20</span>\n"
    "      </label>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"ds18b20PinSelect\">GPIO датчика DS18B20:</label>\n"
    "      <select id=\"ds18b20PinSelect\"></select>\n"
    "      <span class=\"sub\" id=\"dsPinHint\" style=\"margin-top:0;\">1-Wire (подтяжка 4.7 кОм к 3.3 В)</span>\n"
    "    </div>\n"
    "\n"
    "    <div class=\"settings-section-title\">Сеть Wi-Fi</div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"wifiSsidInput\">SSID сети Wi-Fi:</label>\n"
    "      <input type=\"text\" id=\"wifiSsidInput\" maxlength=\"32\" placeholder=\"Имя сети (SSID)\">\n"
    "    </div>\n"
    "    <div class=\"settings-row\" style=\"margin-bottom:0;\">\n"
    "      <label class=\"fld\" for=\"wifiPassInput\">Пароль Wi-Fi:</label>\n"
    "      <input type=\"password\" id=\"wifiPassInput\" maxlength=\"64\" placeholder=\"Оставьте пустым, чтобы не менять\">\n"
    "      <label class=\"chk-inline\">\n"
    "        <input type=\"checkbox\" id=\"showPassCheck\" onchange=\"togglePasswordVisibility()\">\n"
    "        <span>Показать</span>\n"
    "      </label>\n"
    "    </div>\n"
    "\n"
    "    <div class=\"settings-section-title\">Обновление прошивки (OTA, только .bin скетча)</div>\n"
    "    <div class=\"settings-row\" style=\"margin-bottom:4px;\">\n"
    "      <label class=\"fld\" for=\"otaFileInput\">Файл прошивки (.bin):</label>\n"
    "      <input type=\"file\" id=\"otaFileInput\" accept=\".bin,application/octet-stream\">\n"
    "      <button type=\"button\" class=\"primary-btn\" id=\"otaUploadBtn\" onclick=\"uploadOtaFirmware()\">Обновить OTA</button>\n"
    "    </div>\n"
    "    <div class=\"sub\" id=\"otaStatus\" style=\"margin-top:0;\">Загружается только скомпилированный бинарник скетча без образа файловой системы.</div>\n"
    "\n"
    "    <div class=\"settings-actions\">\n"
    "      <button type=\"button\" class=\"primary-btn\" onclick=\"saveSettings()\">Сохранить</button>\n"
    "      <button type=\"button\" class=\"edit-btn\" onclick=\"resetDefaultsToForm()\">Сбросить коэфф.</button>\n"
    "      <button type=\"button\" class=\"danger-btn\" id=\"rebootBtn\" onclick=\"rebootDevice()\">Перезагрузить</button>\n"
    "      <button type=\"button\" class=\"edit-btn\" onclick=\"logoutSettings()\">Выйти</button>\n"
    "      <button type=\"button\" class=\"edit-btn\" onclick=\"closeSettingsPanel()\">Закрыть</button>\n"
    "      <span class=\"save-note\" id=\"settingsStatus\"></span>\n"
    "    </div>\n"
    "    <div class=\"clock-line\" id=\"clockStatus\">Время: синхронизация...</div>\n"
    "  </div>\n"
    "\n"
    "  <div class=\"alarm\" id=\"alarmBox\"></div>\n"
    "\n"
    "  <div class=\"grid\">\n"
    "    <div class=\"card\">\n"
    "      <div class=\"label\">Текущее напряжение</div>\n"
    "      <div class=\"val\" id=\"vNow\">-- В</div>\n"
    "      <div class=\"sub\" id=\"adcNow\">ADC: --</div>\n"
    "    </div>\n"
    "    <div class=\"card\">\n"
    "      <div class=\"label\">Оценка заряда</div>\n"
    "      <div class=\"val\" id=\"pctNow\">--%</div>\n"
    "      <div class=\"sub\" id=\"rangeSub\"></div>\n"
    "    </div>\n"
    "    <div class=\"card\">\n"
    "      <div class=\"label\">Температура (DS18B20)</div>\n"
    "      <div class=\"val\" id=\"tempNow\">-- °C</div>\n"
    "      <div class=\"sub\" id=\"tempSub\">Опрос отключён</div>\n"
    "    </div>\n"
    "    <div class=\"card\">\n"
    "      <div class=\"label\">Автономность</div>\n"
    "      <div class=\"val\" id=\"autonomyNow\">∞</div>\n"
    "      <div class=\"sub\" id=\"autonomySub\">Заряжено</div>\n"
    "    </div>\n"
    "  </div>\n"
    "\n"
    "  <div class=\"card\" style=\"margin-bottom: 14px;\">\n"
    "    <div class=\"label\" id=\"chartTitle\">График напряжения (EMA)</div>\n"
    "    <svg id=\"chart\" viewBox=\"0 0 800 260\" preserveAspectRatio=\"none\"></svg>\n"
    "  </div>\n"
    "\n"
    "  <div class=\"card\">\n"
    "    <div class=\"label\" id=\"historyTableTitle\">История изменений (от новых к старым)</div>\n"
    "    <div class=\"table-wrap\">\n"
    "      <table>\n"
    "        <thead>\n"
    "          <tr>\n"
    "            <th>#</th>\n"
    "            <th>Время</th>\n"
    "            <th>Давность</th>\n"
    "            <th>Напряжение</th>\n"
    "            <th>Заряд</th>\n"
    "            <th>Температура</th>\n"
    "          </tr>\n"
    "        </thead>\n"
    "        <tbody id=\"histBody\">\n"
    "          <tr><td colspan=\"6\">Загрузка...</td></tr>\n"
    "        </tbody>\n"
    "      </table>\n"
    "    </div>\n"
    "  </div>\n"
    "</div>\n"
    "\n"
    "<script>\n"
    "try { sessionStorage.removeItem('akbSettingsAuth'); localStorage.removeItem('akbSettingsAuth'); } catch (e) {}\n"
    "const el = {\n"
    "  deviceTitle: document.getElementById('deviceTitle'),\n"
    "  settingsToggleBtn: document.getElementById('settingsToggleBtn'),\n"
    "  metaInfo: document.getElementById('metaInfo'),\n"
    "  authPanel: document.getElementById('authPanel'),\n"
    "  authUserInput: document.getElementById('authUserInput'),\n"
    "  authPassInput: document.getElementById('authPassInput'),\n"
    "  authErrorMsg: document.getElementById('authErrorMsg'),\n"
    "  authSubmitBtn: document.getElementById('authSubmitBtn'),\n"
    "  settingsPanel: document.getElementById('settingsPanel'),\n"
    "  deviceNameInput: document.getElementById('deviceNameInput'),\n"
    "  historyLimitInput: document.getElementById('historyLimitInput'),\n"
    "  historyStepMinInput: document.getElementById('historyStepMinInput'),\n"
    "  vMinInput: document.getElementById('vMinInput'),\n"
    "  vMaxInput: document.getElementById('vMaxInput'),\n"
    "  tzSelect: document.getElementById('tzSelect'),\n"
    "  dividerRatioInput: document.getElementById('dividerRatioInput'),\n"
    "  calibFactorInput: document.getElementById('calibFactorInput'),\n"
    "  emaAlphaInput: document.getElementById('emaAlphaInput'),\n"
    "  lowAlarmVInput: document.getElementById('lowAlarmVInput'),\n"
    "  minChartSpanVInput: document.getElementById('minChartSpanVInput'),\n"
    "  sampleSecInput: document.getElementById('sampleSecInput'),\n"
    "  sendSecInput: document.getElementById('sendSecInput'),\n"
    "  tsApiKeyInput: document.getElementById('tsApiKeyInput'),\n"
    "  tsEnabledCheck: document.getElementById('tsEnabledCheck'),\n"
    "  ds18b20EnabledCheck: document.getElementById('ds18b20EnabledCheck'),\n"
    "  ds18b20PinSelect: document.getElementById('ds18b20PinSelect'),\n"
    "  wifiSsidInput: document.getElementById('wifiSsidInput'),\n"
    "  wifiPassInput: document.getElementById('wifiPassInput'),\n"
    "  showPassCheck: document.getElementById('showPassCheck'),\n"
    "  otaFileInput: document.getElementById('otaFileInput'),\n"
    "  otaUploadBtn: document.getElementById('otaUploadBtn'),\n"
    "  otaStatus: document.getElementById('otaStatus'),\n"
    "  rebootBtn: document.getElementById('rebootBtn'),\n"
    "  settingsStatus: document.getElementById('settingsStatus'),\n"
    "  clockStatus: document.getElementById('clockStatus'),\n"
    "  alarmBox: document.getElementById('alarmBox'),\n"
    "  vNow: document.getElementById('vNow'),\n"
    "  adcNow: document.getElementById('adcNow'),\n"
    "  pctNow: document.getElementById('pctNow'),\n"
    "  rangeSub: document.getElementById('rangeSub'),\n"
    "  tempNow: document.getElementById('tempNow'),\n"
    "  tempSub: document.getElementById('tempSub'),\n"
    "  autonomyNow: document.getElementById('autonomyNow'),\n"
    "  autonomySub: document.getElementById('autonomySub'),\n"
    "  chartTitle: document.getElementById('chartTitle'),\n"
    "  chart: document.getElementById('chart'),\n"
    "  historyTableTitle: document.getElementById('historyTableTitle'),\n"
    "  histBody: document.getElementById('histBody')\n"
    "};\n"
    "let tzInitialized = false;\n"
    "let dsPinsInitialized = false;\n"
    "let settingsDirty = false;\n"
    "let settingsOpen = false;\n"
    "let settingsAuthorized = false;\n"
    "let sessionAuthToken = '';\n"
    "let otaInProgress = false;\n"
    "let currentFirmwareVersion = \"" FIRMWARE_VERSION "\";\n"
    "let currentDeviceName = \"\";\n"
    "let currentHistoryLimit = null;\n"
    "let currentHistoryStepMin = null;\n"
    "let currentVMin = null;\n"
    "let currentVMax = null;\n"
    "let currentDividerRatio = null;\n"
    "let currentCalibFactor = null;\n"
    "let currentEmaAlpha = null;\n"
    "let currentLowAlarmV = null;\n"
    "let currentMinChartSpanV = null;\n"
    "let currentSampleSec = null;\n"
    "let currentSendSec = null;\n"
    "let currentTzIndex = 0;\n"
    "let currentWifiSsid = \"\";\n"
    "let currentTsApiKey = \"\";\n"
    "let currentTsEnabled = true;\n"
    "let currentDs18b20Enabled = false;\n"
    "let currentDs18b20Pin = 5;\n"
    "let currentDs18b20PinLabel = \"D1 (GPIO5)\";\n"
    "let currentDefaults = null;\n"
    "let lastAutonomySyncMs = 0;\n"
    "let lastAutonomyBaseMin = -1;\n"
    "let lastAutonomyIsInfinite = true;\n"
    "\n"
    "function escapeHtmlAttr(str) {\n"
    "  return String(str)\n"
    "    .replace(/&/g, '&amp;')\n"
    "    .replace(/</g, '&lt;')\n"
    "    .replace(/>/g, '&gt;')\n"
    "    .replace(/\"/g, '&quot;')\n"
    "    .replace(/'/g, '&#39;');\n"
    "}\n"
    "\n"
    "function fmtVoltComma(v) {\n"
    "  return Number(v).toFixed(2).replace('.', ',');\n"
    "}\n"
    "\n"
    "function fmtAutonomyMinutes(mins) {\n"
    "  mins = Math.max(0, Math.round(Number(mins) || 0));\n"
    "  const h = Math.floor(mins / 60);\n"
    "  const m = mins % 60;\n"
    "  if (h <= 0) return `${m} мин`;\n"
    "  if (m === 0) return `${h} ч`;\n"
    "  return `${h} ч ${m} мин`;\n"
    "}\n"
    "\n"
    "function renderHints() {\n"
    "  const def = currentDefaults;\n"
    "  if (!def) return;\n"
    "  document.getElementById('historyLimitHint').textContent = `(5–100, по умолчанию ${def.historyLimit})`;\n"
    "  document.getElementById('historyStepHint').textContent = `мин (1–360, по умолчанию ${def.historyStepMin})`;\n"
    "  document.getElementById('socRangeHint').textContent = `В (по умолчанию ${fmtVoltComma(def.vMinSoc)} – ${fmtVoltComma(def.vMaxSoc)})`;\n"
    "  document.getElementById('dividerHint').textContent = `(по умолчанию ${Number(def.dividerRatio).toFixed(3).replace('.', ',')})`;\n"
    "  document.getElementById('calibHint').textContent = `(множитель, по умолчанию ${Number(def.calibrationFactor).toFixed(4).replace('.', ',')})`;\n"
    "  document.getElementById('emaHint').textContent = `(0,01–1,00; по умолчанию ${Number(def.emaAlpha).toFixed(2).replace('.', ',')})`;\n"
    "  document.getElementById('alarmHint').textContent = `В (по умолчанию ${fmtVoltComma(def.lowAlarmV)})`;\n"
    "  document.getElementById('chartSpanHint').textContent = `В (по умолчанию ${fmtVoltComma(def.minChartSpanV)})`;\n"
    "  document.getElementById('sampleSecHint').textContent = `сек (5–3600, по умолчанию ${def.sampleIntervalSec})`;\n"
    "  document.getElementById('sendSecHint').textContent = `сек (15–86400, по умолчанию ${def.sendIntervalSec})`;\n"
    "}\n"
    "\n"
    "function syncInputsFromState() {\n"
    "  if (currentDeviceName) el.deviceNameInput.value = currentDeviceName;\n"
    "  if (currentHistoryLimit !== null) el.historyLimitInput.value = String(currentHistoryLimit);\n"
    "  if (currentHistoryStepMin !== null) el.historyStepMinInput.value = String(currentHistoryStepMin);\n"
    "  if (currentVMin !== null) el.vMinInput.value = Number(currentVMin).toFixed(2);\n"
    "  if (currentVMax !== null) el.vMaxInput.value = Number(currentVMax).toFixed(2);\n"
    "  if (currentDividerRatio !== null) el.dividerRatioInput.value = Number(currentDividerRatio).toFixed(3);\n"
    "  if (currentCalibFactor !== null) el.calibFactorInput.value = Number(currentCalibFactor).toFixed(4);\n"
    "  if (currentEmaAlpha !== null) el.emaAlphaInput.value = Number(currentEmaAlpha).toFixed(2);\n"
    "  if (currentLowAlarmV !== null) el.lowAlarmVInput.value = Number(currentLowAlarmV).toFixed(2);\n"
    "  if (currentMinChartSpanV !== null) el.minChartSpanVInput.value = Number(currentMinChartSpanV).toFixed(2);\n"
    "  if (currentSampleSec !== null) el.sampleSecInput.value = String(currentSampleSec);\n"
    "  if (currentSendSec !== null) el.sendSecInput.value = String(currentSendSec);\n"
    "  el.tsApiKeyInput.value = currentTsApiKey;\n"
    "  el.tsEnabledCheck.checked = Boolean(currentTsEnabled);\n"
    "  el.ds18b20EnabledCheck.checked = Boolean(currentDs18b20Enabled);\n"
    "  if (dsPinsInitialized && el.ds18b20PinSelect.value !== String(currentDs18b20Pin)) {\n"
    "    el.ds18b20PinSelect.value = String(currentDs18b20Pin);\n"
    "  }\n"
    "  el.wifiSsidInput.value = currentWifiSsid;\n"
    "  if (tzInitialized && el.tzSelect.value !== String(currentTzIndex)) {\n"
    "    el.tzSelect.value = String(currentTzIndex);\n"
    "  }\n"
    "}\n"
    "\n"
    "function resetDefaultsToForm() {\n"
    "  if (!currentDefaults) return;\n"
    "  el.historyStepMinInput.value = String(currentDefaults.historyStepMin);\n"
    "  el.dividerRatioInput.value = Number(currentDefaults.dividerRatio).toFixed(3);\n"
    "  el.calibFactorInput.value = Number(currentDefaults.calibrationFactor).toFixed(4);\n"
    "  el.emaAlphaInput.value = Number(currentDefaults.emaAlpha).toFixed(2);\n"
    "  el.lowAlarmVInput.value = Number(currentDefaults.lowAlarmV).toFixed(2);\n"
    "  el.minChartSpanVInput.value = Number(currentDefaults.minChartSpanV).toFixed(2);\n"
    "  el.sampleSecInput.value = String(currentDefaults.sampleIntervalSec);\n"
    "  el.sendSecInput.value = String(currentDefaults.sendIntervalSec);\n"
    "  if (typeof currentDefaults.ds18b20Pin === 'number') {\n"
    "    el.ds18b20PinSelect.value = String(currentDefaults.ds18b20Pin);\n"
    "  }\n"
    "  settingsDirty = true;\n"
    "  el.settingsStatus.textContent = 'Подставлены значения по умолчанию (нажмите «Сохранить»)';\n"
    "}\n"
    "\n"
    "function updateSettingsButtonLabel() {\n"
    "  const authPanelOpen = el.authPanel.classList.contains('show');\n"
    "  el.settingsToggleBtn.textContent = (settingsOpen || authPanelOpen) ? 'Скрыть настройки' : 'Настройки';\n"
    "}\n"
    "\n"
    "function openSettingsPanelAfterAuth() {\n"
    "  if (!settingsAuthorized || !sessionAuthToken) return;\n"
    "  el.authPanel.classList.remove('show');\n"
    "  el.authErrorMsg.textContent = '';\n"
    "  settingsOpen = true;\n"
    "  el.settingsPanel.classList.add('show');\n"
    "  if (!settingsDirty) syncInputsFromState();\n"
    "  updateSettingsButtonLabel();\n"
    "}\n"
    "\n"
    "function closeSettingsPanel() {\n"
    "  settingsOpen = false;\n"
    "  el.settingsPanel.classList.remove('show');\n"
    "  updateSettingsButtonLabel();\n"
    "}\n"
    "\n"
    "function closeAuthPanel() {\n"
    "  el.authPanel.classList.remove('show');\n"
    "  el.authErrorMsg.textContent = '';\n"
    "  updateSettingsButtonLabel();\n"
    "}\n"
    "\n"
    "function logoutSettings() {\n"
    "  settingsAuthorized = false;\n"
    "  sessionAuthToken = '';\n"
    "  closeSettingsPanel();\n"
    "  el.authUserInput.value = '';\n"
    "  el.authPassInput.value = '';\n"
    "}\n"
    "\n"
    "function handleSettingsButtonClick() {\n"
    "  if (settingsOpen) { closeSettingsPanel(); return; }\n"
    "  if (el.authPanel.classList.contains('show')) { closeAuthPanel(); return; }\n"
    "  if (settingsAuthorized && sessionAuthToken) { openSettingsPanelAfterAuth(); return; }\n"
    "  closeSettingsPanel();\n"
    "  el.authErrorMsg.textContent = '';\n"
    "  el.authPanel.classList.add('show');\n"
    "  updateSettingsButtonLabel();\n"
    "  el.authUserInput.focus();\n"
    "}\n"
    "\n"
    "async function submitSettingsAuth(ev) {\n"
    "  if (ev) ev.preventDefault();\n"
    "  const uVal = el.authUserInput.value;\n"
    "  const pVal = el.authPassInput.value;\n"
    "  if (!uVal || !pVal) {\n"
    "    settingsAuthorized = false; sessionAuthToken = '';\n"
    "    el.authErrorMsg.textContent = 'Введите логин и пароль';\n"
    "    return;\n"
    "  }\n"
    "  el.authSubmitBtn.disabled = true;\n"
    "  el.authErrorMsg.textContent = '';\n"
    "  try {\n"
    "    const body = new URLSearchParams();\n"
    "    body.set('user', uVal);\n"
    "    body.set('pass', pVal);\n"
    "    const res = await fetch('/api/auth', {\n"
    "      method: 'POST',\n"
    "      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },\n"
    "      body: body.toString(),\n"
    "      cache: 'no-store'\n"
    "    });\n"
    "    const out = await res.json().catch(() => ({}));\n"
    "    if (res.status === 200 && out && out.ok === true && out.token) {\n"
    "      settingsAuthorized = true;\n"
    "      sessionAuthToken = String(out.token);\n"
    "      el.authPassInput.value = '';\n"
    "      openSettingsPanelAfterAuth();\n"
    "    } else {\n"
    "      settingsAuthorized = false; sessionAuthToken = '';\n"
    "      closeSettingsPanel();\n"
    "      el.authErrorMsg.textContent = 'Неверный логин или пароль';\n"
    "    }\n"
    "  } catch (e) {\n"
    "    settingsAuthorized = false; sessionAuthToken = '';\n"
    "    closeSettingsPanel();\n"
    "    el.authErrorMsg.textContent = 'Ошибка проверки учётных данных';\n"
    "  } finally {\n"
    "    el.authSubmitBtn.disabled = false;\n"
    "  }\n"
    "}\n"
    "\n"
    "function togglePasswordVisibility() {\n"
    "  el.wifiPassInput.type = el.showPassCheck.checked ? 'text' : 'password';\n"
    "}\n"
    "\n"
    "function uploadOtaFirmware() {\n"
    "  if (!sessionAuthToken) { el.otaStatus.textContent = 'Ошибка: требуется повторная авторизация в настройках'; return; }\n"
    "  if (!el.otaFileInput.files || el.otaFileInput.files.length === 0) { el.otaStatus.textContent = 'Выберите файл прошивки .bin перед загрузкой'; return; }\n"
    "  const file = el.otaFileInput.files[0];\n"
    "  if (!file.name.toLowerCase().endsWith('.bin')) { el.otaStatus.textContent = 'Ошибка: выберите скомпилированный файл с расширением .bin'; return; }\n"
    "  if (file.size === 0) { el.otaStatus.textContent = 'Ошибка: выбран пустой файл'; return; }\n"
    "  otaInProgress = true;\n"
    "  el.otaUploadBtn.disabled = true;\n"
    "  el.otaStatus.textContent = `Загрузка ${file.name} (${Math.round(file.size / 1024)} КБ)... 0%`;\n"
    "  const xhr = new XMLHttpRequest();\n"
    "  xhr.open('POST', '/api/ota?token=' + encodeURIComponent(sessionAuthToken), true);\n"
    "  xhr.setRequestHeader('X-Auth-Token', sessionAuthToken);\n"
    "  xhr.upload.onprogress = function(e) {\n"
    "    if (e.lengthComputable) {\n"
    "      const pct = Math.min(100, Math.round((e.loaded / e.total) * 100));\n"
    "      el.otaStatus.textContent = `Загрузка прошивки: ${pct}% (${Math.round(e.loaded / 1024)} / ${Math.round(e.total / 1024)} КБ)`;\n"
    "    }\n"
    "  };\n"
    "  xhr.onload = function() {\n"
    "    otaInProgress = false; el.otaUploadBtn.disabled = false;\n"
    "    try {\n"
    "      const resp = JSON.parse(xhr.responseText || '{}');\n"
    "      if (xhr.status >= 200 && xhr.status < 300 && resp.ok) {\n"
    "        el.otaStatus.textContent = 'Прошивка записана! Модуль перезагружается, страница обновится через 8 сек...';\n"
    "        setTimeout(() => { window.location.reload(); }, 8000);\n"
    "      } else {\n"
    "        el.otaStatus.textContent = 'Ошибка OTA: ' + (resp.error || ('HTTP ' + xhr.status));\n"
    "      }\n"
    "    } catch (err) {\n"
    "      if (xhr.status >= 200 && xhr.status < 300) {\n"
    "        el.otaStatus.textContent = 'Обновление завершено, модуль перезагружается...';\n"
    "        setTimeout(() => { window.location.reload(); }, 8000);\n"
    "      } else {\n"
    "        el.otaStatus.textContent = 'Ошибка при загрузке OTA (HTTP ' + xhr.status + ')';\n"
    "      }\n"
    "    }\n"
    "  };\n"
    "  xhr.onerror = function() {\n"
    "    otaInProgress = false; el.otaUploadBtn.disabled = false;\n"
    "    el.otaStatus.textContent = 'Сетевая ошибка при отправке .bin файла';\n"
    "  };\n"
    "  const formData = new FormData();\n"
    "  formData.append('firmware', file, file.name);\n"
    "  xhr.send(formData);\n"
    "}\n"
    "\n"
    "async function saveSettings() {\n"
    "  const nameVal = el.deviceNameInput.value.trim();\n"
    "  const limitVal = parseInt(el.historyLimitInput.value, 10);\n"
    "  const stepMinVal = parseInt(el.historyStepMinInput.value, 10);\n"
    "  const vMinVal = parseFloat(el.vMinInput.value);\n"
    "  const vMaxVal = parseFloat(el.vMaxInput.value);\n"
    "  const divVal = parseFloat(el.dividerRatioInput.value);\n"
    "  const calibVal = parseFloat(el.calibFactorInput.value);\n"
    "  const alphaVal = parseFloat(el.emaAlphaInput.value);\n"
    "  const alarmVal = parseFloat(el.lowAlarmVInput.value);\n"
    "  const spanVal = parseFloat(el.minChartSpanVInput.value);\n"
    "  const sampleSecVal = parseInt(el.sampleSecInput.value, 10);\n"
    "  const sendSecVal = parseInt(el.sendSecInput.value, 10);\n"
    "  const tzVal = parseInt(el.tzSelect.value, 10);\n"
    "  const tsKeyVal = el.tsApiKeyInput.value.trim();\n"
    "  const tsEnVal = el.tsEnabledCheck.checked ? '1' : '0';\n"
    "  const dsEnVal = el.ds18b20EnabledCheck.checked ? '1' : '0';\n"
    "  const dsPinVal = parseInt(el.ds18b20PinSelect.value, 10);\n"
    "  const ssidVal = el.wifiSsidInput.value.trim();\n"
    "  const passVal = el.wifiPassInput.value;\n"
    "\n"
    "  if (!sessionAuthToken) { el.settingsStatus.textContent = 'Требуется авторизация в настройках'; return; }\n"
    "  if (!isNaN(vMinVal) && !isNaN(vMaxVal) && vMaxVal <= vMinVal) { el.settingsStatus.textContent = 'Верхняя граница заряда должна быть больше нижней'; return; }\n"
    "  if (!isNaN(divVal) && divVal <= 0) { el.settingsStatus.textContent = 'Коэффициент делителя должен быть больше 0'; return; }\n"
    "  if (!isNaN(calibVal) && calibVal <= 0) { el.settingsStatus.textContent = 'Калибровка напряжения должна быть больше 0'; return; }\n"
    "  if (!isNaN(alphaVal) && (alphaVal < 0.01 || alphaVal > 1.0)) { el.settingsStatus.textContent = 'Коэффициент EMA должен быть от 0,01 до 1,00'; return; }\n"
    "\n"
    "  const params = new URLSearchParams();\n"
    "  params.set('name', nameVal);\n"
    "  if (!isNaN(limitVal)) params.set('historyLimit', String(limitVal));\n"
    "  if (!isNaN(stepMinVal)) params.set('historyStepMin', String(stepMinVal));\n"
    "  if (!isNaN(vMinVal)) params.set('vMinSoc', vMinVal.toFixed(2));\n"
    "  if (!isNaN(vMaxVal)) params.set('vMaxSoc', vMaxVal.toFixed(2));\n"
    "  if (!isNaN(divVal)) params.set('dividerRatio', divVal.toFixed(3));\n"
    "  if (!isNaN(calibVal)) params.set('calibrationFactor', calibVal.toFixed(4));\n"
    "  if (!isNaN(alphaVal)) params.set('emaAlpha', alphaVal.toFixed(2));\n"
    "  if (!isNaN(alarmVal)) params.set('lowAlarmV', alarmVal.toFixed(2));\n"
    "  if (!isNaN(spanVal)) params.set('minChartSpanV', spanVal.toFixed(2));\n"
    "  if (!isNaN(sampleSecVal)) params.set('sampleIntervalSec', String(sampleSecVal));\n"
    "  if (!isNaN(sendSecVal)) params.set('sendIntervalSec', String(sendSecVal));\n"
    "  if (!isNaN(tzVal)) params.set('tzIndex', String(tzVal));\n"
    "  params.set('tsApiKey', tsKeyVal);\n"
    "  params.set('tsEnabled', tsEnVal);\n"
    "  params.set('ds18b20Enabled', dsEnVal);\n"
    "  if (!isNaN(dsPinVal)) params.set('ds18b20Pin', String(dsPinVal));\n"
    "  params.set('wifiSsid', ssidVal);\n"
    "  if (passVal.length > 0) params.set('wifiPass', passVal);\n"
    "\n"
    "  try {\n"
    "    const res = await fetch('/api/settings', {\n"
    "      method: 'POST',\n"
    "      headers: { 'Content-Type': 'application/x-www-form-urlencoded', 'X-Auth-Token': sessionAuthToken },\n"
    "      body: params.toString(),\n"
    "      cache: 'no-store'\n"
    "    });\n"
    "    const out = await res.json();\n"
    "    if (res.status === 401) { logoutSettings(); return; }\n"
    "    settingsDirty = false;\n"
    "    el.wifiPassInput.value = '';\n"
    "    el.settingsStatus.textContent = out.ok\n"
    "      ? (out.wifiReconnecting ? 'Сохранено, переподключение к Wi-Fi...' : 'Сохранено')\n"
    "      : 'Ошибка';\n"
    "    setTimeout(() => { el.settingsStatus.textContent = ''; }, 5000);\n"
    "    await refreshData();\n"
    "  } catch (e) {\n"
    "    el.settingsStatus.textContent = 'Ошибка связи';\n"
    "  }\n"
    "}\n"
    "\n"
    "async function rebootDevice() {\n"
    "  if (!sessionAuthToken) { el.settingsStatus.textContent = 'Требуется авторизация в настройках'; return; }\n"
    "  el.rebootBtn.disabled = true;\n"
    "  el.settingsStatus.textContent = 'Перезагрузка модуля...';\n"
    "  try {\n"
    "    await fetch('/api/reboot', { method: 'POST', headers: { 'X-Auth-Token': sessionAuthToken }, cache: 'no-store' });\n"
    "  } catch (e) {}\n"
    "  setTimeout(() => { el.settingsStatus.textContent = 'Модуль перезагружается, подождите 5–10 сек...'; }, 1000);\n"
    "}\n"
    "\n"
    "function fmtSec(sec) {\n"
    "  sec = Math.max(0, Math.floor(sec));\n"
    "  const h = Math.floor(sec / 3600), m = Math.floor((sec % 3600) / 60), s = sec % 60;\n"
    "  return [h, m, s].map(n => String(n).padStart(2, '0')).join(':');\n"
    "}\n"
    "\n"
    "function populateTimezones(zones, activeIdx) {\n"
    "  if (!tzInitialized && Array.isArray(zones) && zones.length > 0) {\n"
    "    el.tzSelect.innerHTML = zones.map(z => `<option value=\"${z.index}\">${escapeHtmlAttr(z.label)}</option>`).join('');\n"
    "    tzInitialized = true;\n"
    "  }\n"
    "  if (!settingsDirty && el.tzSelect.value !== String(activeIdx)) el.tzSelect.value = String(activeIdx);\n"
    "}\n"
    "\n"
    "function populateDsPins(pins, activePin) {\n"
    "  if (!dsPinsInitialized && Array.isArray(pins) && pins.length > 0) {\n"
    "    el.ds18b20PinSelect.innerHTML = pins.map(p => `<option value=\"${p.pin}\">${escapeHtmlAttr(p.label)}</option>`).join('');\n"
    "    dsPinsInitialized = true;\n"
    "  }\n"
    "  if (!settingsDirty && el.ds18b20PinSelect.value !== String(activePin)) el.ds18b20PinSelect.value = String(activePin);\n"
    "}\n"
    "\n"
    "function renderChart(hist) {\n"
    "  const W = 800, H = 260, padL = 52, padR = 16, padT = 16, padB = 28;\n"
    "  const plotW = W - padL - padR, plotH = H - padT - padB;\n"
    "  const minSpanV = Math.max(0.05, Number(currentMinChartSpanV) || 0.50);\n"
    "  if (!hist || hist.length === 0) {\n"
    "    el.chart.innerHTML = '<text x=\"400\" y=\"130\" text-anchor=\"middle\" fill=\"#64748b\" font-size=\"14\">Нет данных для графика</text>';\n"
    "    return;\n"
    "  }\n"
    "  let rawMin = Infinity, rawMax = -Infinity;\n"
    "  for (let i = 0; i < hist.length; i++) { if (hist[i].v < rawMin) rawMin = hist[i].v; if (hist[i].v > rawMax) rawMax = hist[i].v; }\n"
    "  const span = rawMax - rawMin;\n"
    "  let minV, maxV;\n"
    "  if (span < minSpanV) { const center = (rawMin + rawMax) / 2; minV = center - minSpanV / 2; maxV = center + minSpanV / 2; }\n"
    "  else { const pad = span * 0.1; minV = rawMin - pad; maxV = rawMax + pad; }\n"
    "  let out = '';\n"
    "  const ticks = 4;\n"
    "  for (let i = 0; i <= ticks; i++) {\n"
    "    const ratio = i / ticks, y = padT + plotH * (1 - ratio), val = minV + (maxV - minV) * ratio;\n"
    "    out += `<line x1=\"${padL}\" y1=\"${y.toFixed(1)}\" x2=\"${W - padR}\" y2=\"${y.toFixed(1)}\" stroke=\"#e2e8f0\" stroke-width=\"1\"/>`;\n"
    "    out += `<text x=\"${padL - 8}\" y=\"${(y + 4).toFixed(1)}\" text-anchor=\"end\" fill=\"#64748b\" font-size=\"11\">${val.toFixed(2)}В</text>`;\n"
    "  }\n"
    "  out += `<text x=\"${padL}\" y=\"${H - 8}\" fill=\"#64748b\" font-size=\"11\">-${hist.length - 1} шаг</text>`;\n"
    "  out += `<text x=\"${W - padR}\" y=\"${H - 8}\" text-anchor=\"end\" fill=\"#64748b\" font-size=\"11\">сейчас</text>`;\n"
    "  const pts = hist.map((item, idx) => {\n"
    "    const x = hist.length === 1 ? padL + plotW / 2 : padL + (idx / (hist.length - 1)) * plotW;\n"
    "    const norm = (item.v - minV) / (maxV - minV);\n"
    "    const y = padT + plotH * (1 - norm);\n"
    "    return `${x.toFixed(1)},${y.toFixed(1)}`;\n"
    "  });\n"
    "  const areaPts = `${pts[0].split(',')[0]},${padT + plotH} ${pts.join(' ')} ${pts[pts.length - 1].split(',')[0]},${padT + plotH}`;\n"
    "  out += `<polygon points=\"${areaPts}\" fill=\"rgba(15,118,110,0.12)\"/>`;\n"
    "  out += `<polyline points=\"${pts.join(' ')}\" fill=\"none\" stroke=\"#0f766e\" stroke-width=\"2.5\"/>`;\n"
    "  pts.forEach((p, idx) => {\n"
    "    const [cx, cy] = p.split(',');\n"
    "    const lblTime = hist[idx].timeStr || ('+' + fmtSec(hist[idx].tSec));\n"
    "    out += `<circle cx=\"${cx}\" cy=\"${cy}\" r=\"3\" fill=\"#0f766e\"><title>${hist[idx].v.toFixed(2)} В (${escapeHtmlAttr(lblTime)})</title></circle>`;\n"
    "  });\n"
    "  el.chart.innerHTML = out;\n"
    "}\n"
    "\n"
    "function renderTable(hist) {\n"
    "  if (!hist || hist.length === 0) { el.histBody.innerHTML = '<tr><td colspan=\"6\">Данных пока нет</td></tr>'; return; }\n"
    "  const stepSec = Math.max(1, Number(currentHistoryStepMin) || 10) * 60;\n"
    "  const maxRows = 5, picked = [];\n"
    "  let lastPickedTSec = null;\n"
    "  for (let i = hist.length - 1; i >= 0 && picked.length < maxRows; i--) {\n"
    "    const m = hist[i];\n"
    "    if (lastPickedTSec === null || (lastPickedTSec - m.tSec) >= stepSec) { picked.push(m); lastPickedTSec = m.tSec; }\n"
    "  }\n"
    "  el.histBody.innerHTML = picked.map((m, idx) => {\n"
    "    const displayTime = m.timeStr ? m.timeStr : ('+' + fmtSec(m.tSec) + ' (аптайм)');\n"
    "    const tempCell = (m.tempValid && typeof m.tempC === 'number') ? `${m.tempC.toFixed(1)} °C` : '--';\n"
    "    return `<tr><td>${idx + 1}</td><td>${escapeHtmlAttr(displayTime)}</td><td>${fmtSec(m.ageSec)} назад</td><td><b>${m.v.toFixed(2)} В</b></td><td>${m.pct}%</td><td>${tempCell}</td></tr>`;\n"
    "  }).join('');\n"
    "}\n"
    "\n"
    "function tickLocalDischargeAutonomy() {\n"
    "  if (lastAutonomyIsInfinite || lastAutonomyBaseMin < 0 || lastAutonomySyncMs <= 0) return;\n"
    "  const elapsedMin = Math.floor((Date.now() - lastAutonomySyncMs) / 60000);\n"
    "  const curMin = Math.max(0, lastAutonomyBaseMin - elapsedMin);\n"
    "  el.autonomyNow.textContent = fmtAutonomyMinutes(curMin);\n"
    "  el.autonomySub.textContent = 'Разряжается';\n"
    "}\n"
    "\n"
    "async function refreshData() {\n"
    "  if (otaInProgress) return;\n"
    "  try {\n"
    "    const res = await fetch('/api/data', { cache: 'no-store' });\n"
    "    if (!res.ok) return;\n"
    "    const d = await res.json();\n"
    "    if (typeof d.firmwareVersion === 'string' && d.firmwareVersion.length > 0) currentFirmwareVersion = d.firmwareVersion;\n"
    "    if (d.defaults && typeof d.defaults === 'object') { currentDefaults = d.defaults; renderHints(); }\n"
    "    if (d.deviceName) { currentDeviceName = d.deviceName; el.deviceTitle.textContent = currentDeviceName; }\n"
    "    if (d.historyLimit) currentHistoryLimit = d.historyLimit;\n"
    "    if (typeof d.historyStepMin === 'number') currentHistoryStepMin = d.historyStepMin;\n"
    "    if (typeof d.vMinSoc === 'number') currentVMin = d.vMinSoc;\n"
    "    if (typeof d.vMaxSoc === 'number') currentVMax = d.vMaxSoc;\n"
    "    if (typeof d.dividerRatio === 'number') currentDividerRatio = d.dividerRatio;\n"
    "    if (typeof d.calibrationFactor === 'number') currentCalibFactor = d.calibrationFactor;\n"
    "    if (typeof d.emaAlpha === 'number') currentEmaAlpha = d.emaAlpha;\n"
    "    if (typeof d.lowAlarmV === 'number') currentLowAlarmV = d.lowAlarmV;\n"
    "    if (typeof d.minChartSpanV === 'number') currentMinChartSpanV = d.minChartSpanV;\n"
    "    if (typeof d.sampleIntervalSec === 'number') currentSampleSec = d.sampleIntervalSec;\n"
    "    if (typeof d.sendIntervalSec === 'number') currentSendSec = d.sendIntervalSec;\n"
    "    if (typeof d.tzIndex === 'number') currentTzIndex = d.tzIndex;\n"
    "    if (typeof d.wifiSsid === 'string') currentWifiSsid = d.wifiSsid;\n"
    "    if (typeof d.tsApiKey === 'string') currentTsApiKey = d.tsApiKey;\n"
    "    if (typeof d.tsEnabled === 'boolean') currentTsEnabled = d.tsEnabled;\n"
    "    if (typeof d.ds18b20Enabled === 'boolean') currentDs18b20Enabled = d.ds18b20Enabled;\n"
    "    if (typeof d.ds18b20Pin === 'number') currentDs18b20Pin = d.ds18b20Pin;\n"
    "    if (typeof d.ds18b20PinLabel === 'string') currentDs18b20PinLabel = d.ds18b20PinLabel;\n"
    "    populateTimezones(d.timezones, currentTzIndex);\n"
    "    populateDsPins(d.allowedDsPins, currentDs18b20Pin);\n"
    "    if (!settingsDirty) syncInputsFromState();\n"
    "    el.historyTableTitle.textContent = `История изменений (от новых к старым, шаг ${currentHistoryStepMin} мин)`;\n"
    "    el.vNow.textContent = `${d.voltage.toFixed(2)} В`;\n"
    "    el.adcNow.textContent = `ADC: ${d.rawAdc} · K=${Number(currentCalibFactor).toFixed(4)}`;\n"
    "    el.pctNow.textContent = `${d.percent}%`;\n"
    "    el.rangeSub.textContent = `Диапазон ${fmtVoltComma(currentVMin)} – ${fmtVoltComma(currentVMax)} В`;\n"
    "    if (!d.ds18b20Enabled) { el.tempNow.textContent = '-- °C'; el.tempSub.textContent = `Опрос отключён (${currentDs18b20PinLabel})`; }\n"
    "    else if (d.tempValid && typeof d.tempC === 'number') { el.tempNow.textContent = `${d.tempC.toFixed(1)} °C`; el.tempSub.textContent = `Датчик DS18B20 (${currentDs18b20PinLabel})`; }\n"
    "    else { el.tempNow.textContent = '-- °C'; el.tempSub.textContent = `Нет ответа (${currentDs18b20PinLabel})`; }\n"
    "    lastAutonomyIsInfinite = (d.autonomyInfinite !== false);\n"
    "    if (lastAutonomyIsInfinite) {\n"
    "      lastAutonomyBaseMin = -1;\n"
    "      el.autonomyNow.textContent = '∞';\n"
    "      if (d.autonomyState === 'charging') {\n"
    "        const toFullV = Number(currentVMax) - Number(d.voltage);\n"
    "        if (toFullV <= 0 || Number(d.chargeMinutes) === 0) {\n"
    "          el.autonomySub.textContent = 'Заряд завершен';\n"
    "        } else {\n"
    "          const etaCharge = (typeof d.chargeMinutes === 'number' && d.chargeMinutes > 0)\n"
    "            ? ` · ~${fmtAutonomyMinutes(d.chargeMinutes)}`\n"
    "            : '';\n"
    "          el.autonomySub.textContent = `Заряжается${etaCharge}`;\n"
    "        }\n"
    "      } else if (d.autonomyState === 'charged') {\n"
    "        el.autonomySub.textContent = 'Заряжено';\n"
    "      } else {\n"
    "        el.autonomySub.textContent = 'Напряжение стабильно';\n"
    "      }\n"
    "    } else {\n"
    "      lastAutonomySyncMs = Date.now();\n"
    "      lastAutonomyBaseMin = Math.max(0, Number(d.autonomyMinutes) || 0);\n"
    "      el.autonomyNow.textContent = fmtAutonomyMinutes(lastAutonomyBaseMin);\n"
    "      el.autonomySub.textContent = 'Разряжается';\n"
    "    }\n"
    "    el.chartTitle.textContent = `График напряжения (шаг ${currentSampleSec} с, EMA α=${Number(currentEmaAlpha).toFixed(2)})`;\n"
    "    const heapKb = (d.freeHeap / 1024).toFixed(1);\n"
    "    const apPart = d.apActive ? ` · AP: ${d.apSsid} (${d.apIp})` : '';\n"
    "    el.metaInfo.textContent = `Версия: ${currentFirmwareVersion} · IP: ${d.ip} · Wi-Fi: ${d.wifiConnected ? (d.wifiSsid || 'подключён') : 'офлайн'}${apPart} · RAM: ${d.freeHeap} Б (${heapKb} КБ) · CPU: ${d.cpuLoad.toFixed(1)}% · Uptime: ${fmtSec(d.uptimeSec)}`;\n"
    "    el.clockStatus.textContent = d.timeSynced ? `Время: ${d.currentTime}` : 'Время: не синхронизировано (показывается время от старта)';\n"
    "    if (d.lowAlarm) { el.alarmBox.textContent = `ВНИМАНИЕ: Напряжение АКБ ниже ${d.alarmThreshold.toFixed(2)} В (текущее: ${d.voltage.toFixed(2)} В)!`; el.alarmBox.classList.add('show'); }\n"
    "    else { el.alarmBox.classList.remove('show'); }\n"
    "    renderChart(d.history);\n"
    "    renderTable(d.history);\n"
    "  } catch (e) {}\n"
    "}\n"
    "['deviceNameInput','historyLimitInput','historyStepMinInput','vMinInput','vMaxInput','dividerRatioInput','calibFactorInput','emaAlphaInput','lowAlarmVInput','minChartSpanVInput','sampleSecInput','sendSecInput','tsApiKeyInput','tsEnabledCheck','ds18b20EnabledCheck','ds18b20PinSelect','tzSelect','wifiSsidInput','wifiPassInput'].forEach(id => {\n"
    "  const node = document.getElementById(id);\n"
    "  if (node) { node.addEventListener('input', () => { settingsDirty = true; }); node.addEventListener('change', () => { settingsDirty = true; }); }\n"
    "});\n"
    "refreshData();\n"
    "setInterval(refreshData, 10000);\n"
    "setInterval(tickLocalDischargeAutonomy, 60000);\n"
    "</script>\n"
    "</body>\n"
    "</html>\n";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", HTML_PAGE);
}

void handleLogsPage() {
  static const char LOGS_PAGE[] PROGMEM =
    "<!DOCTYPE html>\n"
    "<html lang=\"ru\">\n"
    "<head>\n"
    "<meta charset=\"UTF-8\">\n"
    "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">\n"
    "<title>Журнал событий — Мониторинг АКБ</title>\n"
    "<style>\n"
    "  :root { --bg:#f4f6f9; --card:#fff; --text:#1c2430; --muted:#64748b; --line:#e2e8f0; }\n"
    "  * { box-sizing:border-box; }\n"
    "  body { margin:0; padding:16px; font-family:-apple-system,BlinkMacSystemFont,\"Segoe UI\",Roboto,sans-serif; background:var(--bg); color:var(--text); }\n"
    "  .wrap { max-width:920px; margin:0 auto; }\n"
    "  header { display:flex; flex-wrap:wrap; justify-content:space-between; align-items:center; gap:8px; margin-bottom:12px; }\n"
    "  h1 { margin:0; font-size:1.35rem; }\n"
    "  .card { background:var(--card); border:1px solid var(--line); border-radius:10px; padding:14px; }\n"
    "  .log-header { display:flex; flex-wrap:wrap; justify-content:space-between; align-items:center; gap:8px; margin-bottom:10px; }\n"
    "  .label { font-size:0.85rem; color:var(--muted); }\n"
    "  .log-controls { display:flex; flex-wrap:wrap; align-items:center; gap:8px; }\n"
    "  .chk-inline { display:inline-flex; align-items:center; gap:5px; font-size:0.85rem; color:var(--text); cursor:pointer; user-select:none; }\n"
    "  .edit-btn { padding:5px 10px; border-radius:6px; border:1px solid #cbd5e1; background:#fff; color:var(--text); font-size:0.84rem; cursor:pointer; }\n"
    "  .edit-btn:hover { background:#f8fafc; }\n"
    "  .log-box { margin:0; padding:12px 14px; min-height:360px; max-height:70vh; overflow-y:auto; background:#0f172a; color:#e2e8f0; border-radius:8px; border:1px solid #1e293b; font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace; font-size:0.82rem; line-height:1.45; white-space:pre-wrap; word-break:break-word; }\n"
    "</style>\n"
    "</head>\n"
    "<body>\n"
    "<div class=\"wrap\">\n"
    "  <header>\n"
    "    <h1 id=\"logsPageTitle\">Журнал событий</h1>\n"
    "    <div><button type=\"button\" class=\"edit-btn\" onclick=\"window.location.href='/'\">На главную</button></div>\n"
    "  </header>\n"
    "  <div class=\"card\">\n"
    "    <div class=\"log-header\">\n"
    "      <div class=\"label\" id=\"serialLogTitle\">Журнал событий (Serial Monitor, ОЗУ)</div>\n"
    "      <div class=\"log-controls\">\n"
    "        <label class=\"chk-inline\"><input type=\"checkbox\" id=\"logAutoScrollCheck\" checked><span>Автопрокрутка</span></label>\n"
    "        <button type=\"button\" class=\"edit-btn\" onclick=\"refreshLogs()\">Обновить</button>\n"
    "        <button type=\"button\" class=\"edit-btn\" onclick=\"clearLogs()\">Очистить</button>\n"
    "      </div>\n"
    "    </div>\n"
    "    <pre class=\"log-box\" id=\"serialLogBox\">Загрузка журнала...</pre>\n"
    "  </div>\n"
    "</div>\n"
    "<script>\n"
    "const logBoxEl = document.getElementById('serialLogBox');\n"
    "const logTitleEl = document.getElementById('serialLogTitle');\n"
    "const logAutoEl = document.getElementById('logAutoScrollCheck');\n"
    "async function refreshLogs() {\n"
    "  try {\n"
    "    const res = await fetch('/api/logs', { cache: 'no-store' });\n"
    "    if (!res.ok) return;\n"
    "    const data = await res.json();\n"
    "    const lines = Array.isArray(data.lines) ? data.lines : [];\n"
    "    logTitleEl.textContent = `Журнал событий (Serial Monitor, ОЗУ: ${data.count || 0} / ${data.capacity || 50})`;\n"
    "    logBoxEl.textContent = lines.length > 0 ? lines.map(item => item.text).join('\\n') : 'Журнал пуст';\n"
    "    if (logAutoEl.checked) logBoxEl.scrollTop = logBoxEl.scrollHeight;\n"
    "  } catch (e) {}\n"
    "}\n"
    "async function clearLogs() {\n"
    "  try { await fetch('/api/logs/clear', { method: 'POST', cache: 'no-store' }); await refreshLogs(); } catch (e) {}\n"
    "}\n"
    "refreshLogs();\n"
    "setInterval(refreshLogs, 10000);\n"
    "</script>\n"
    "</body>\n"
    "</html>\n";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", LOGS_PAGE);
}

void handleApiAuth() {
  server.sendHeader("Cache-Control", "no-store");
  if (checkSettingsCredentials()) {
    activeAdminToken = generateSessionToken();
    adminTokenStartMs = millis();
    adminTokenTtlMs = ADMIN_SESSION_TTL_MS;
    logPrintln(F("[Auth] Успешный вход в настройки"));
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "application/json; charset=utf-8", "");
    server.sendContent("{\"ok\":true,");
    streamJsonStrField("token", activeAdminToken.c_str(), false);
    server.sendContent("}");
    server.sendContent("");
  } else {
    logPrintln(F("[Auth] Неудачная попытка входа в настройки"));
    server.send(401, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Invalid credentials\"}");
  }
}

void handleApiData() {
  server.sendHeader("Cache-Control", "no-store");
  streamDataJson();
}

void handleApiLogs() {
  server.sendHeader("Cache-Control", "no-store");
  streamLogsJson();
}

void handleApiLogsClear() {
  clearSerialLogBuffer();
  logPrintln(F("[Журнал] Буфер событий в ОЗУ очищен пользователем"));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", "{\"ok\":true}");
}

void handleSaveSettings() {
  server.sendHeader("Cache-Control", "no-store");
  if (!isAdminAuthorized()) {
    logPrintln(F("[Auth] Отклонён неавторизованный запрос /api/settings"));
    server.send(401, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Unauthorized\"}");
    return;
  }

  logPrintln(F("[EEPROM] Получен запрос /api/settings (сохранение настроек)"));
  if (server.hasArg("name")) {
    String candidateName = server.arg("name");
    candidateName.trim();
    if (candidateName.length() == 0) candidateName = "Мониторинг АКБ";
    candidateName = trimUtf8Bytes(candidateName, (size_t)MAX_DEVICE_NAME);
    if (candidateName != deviceName) {
      saveDeviceNameToEeprom(candidateName);
    }
  }
  if (server.hasArg("historyLimit")) {
    int requested = clampHistorySize(server.arg("historyLimit").toInt());
    if (requested != historyCapacity && allocateHistoryBuffer(requested)) {
      saveHistorySizeToEeprom(historyCapacity);
    }
  }
  if (server.hasArg("vMinSoc") && server.hasArg("vMaxSoc")) {
    float newMin = server.arg("vMinSoc").toFloat();
    float newMax = server.arg("vMaxSoc").toFloat();
    if (fabsf(newMin - vMinSoc) > 0.001f || fabsf(newMax - vMaxSoc) > 0.001f) {
      saveSocRangeToEeprom(newMin, newMax);
    }
  }

  float nextDiv               = server.hasArg("dividerRatio") ? server.arg("dividerRatio").toFloat() : dividerRatio;
  float nextCalib             = server.hasArg("calibrationFactor") ? server.arg("calibrationFactor").toFloat() : calibrationFactor;
  float nextAlpha             = server.hasArg("emaAlpha") ? server.arg("emaAlpha").toFloat() : voltageEmaAlpha;
  float nextAlarmV            = server.hasArg("lowAlarmV") ? server.arg("lowAlarmV").toFloat() : lowVoltageAlarmV;
  float nextChartSpan         = server.hasArg("minChartSpanV") ? server.arg("minChartSpanV").toFloat() : minChartSpanV;
  unsigned long nextSampleSec = server.hasArg("sampleIntervalSec")
                                  ? (unsigned long)server.arg("sampleIntervalSec").toInt()
                                  : sampleIntervalSec;
  unsigned long nextSendSec   = server.hasArg("sendIntervalSec")
                                  ? (unsigned long)server.arg("sendIntervalSec").toInt()
                                  : sendIntervalSec;
  unsigned long nextStepMin   = server.hasArg("historyStepMin")
                                  ? (unsigned long)server.arg("historyStepMin").toInt()
                                  : historyStepMin;

  bool coefChanged = (fabsf(nextDiv - dividerRatio) > 0.0001f) ||
                     (fabsf(nextCalib - calibrationFactor) > 0.00001f) ||
                     (fabsf(nextAlpha - voltageEmaAlpha) > 0.001f) ||
                     (fabsf(nextAlarmV - lowVoltageAlarmV) > 0.001f) ||
                     (fabsf(nextChartSpan - minChartSpanV) > 0.001f) ||
                     (nextSampleSec != sampleIntervalSec) ||
                     (nextSendSec != sendIntervalSec) ||
                     (nextStepMin != historyStepMin);

  if (coefChanged) {
    saveCoefficientsToEeprom(nextDiv, nextCalib, nextAlpha, nextAlarmV,
                             nextChartSpan, nextSampleSec, nextSendSec, nextStepMin);
    calculateAutonomy();
  }

  if (server.hasArg("tsApiKey") || server.hasArg("tsEnabled")) {
    String nextKey = server.hasArg("tsApiKey") ? server.arg("tsApiKey") : tsApiKey;
    nextKey.trim();
    nextKey = trimUtf8Bytes(nextKey, (size_t)MAX_TS_API_KEY);
    bool nextTsEn = server.hasArg("tsEnabled")
                      ? (server.arg("tsEnabled") == "1" || server.arg("tsEnabled") == "true")
                      : tsEnabled;
    if (nextKey != tsApiKey || nextTsEn != tsEnabled) {
      saveThingSpeakToEeprom(nextKey, nextTsEn);
    }
  }

  if (server.hasArg("ds18b20Enabled") || server.hasArg("ds18b20Pin")) {
    bool nextDsEn = server.hasArg("ds18b20Enabled")
                      ? (server.arg("ds18b20Enabled") == "1" || server.arg("ds18b20Enabled") == "true")
                      : ds18b20Enabled;
    uint8_t nextDsPin = server.hasArg("ds18b20Pin")
                          ? sanitizeDsPin(server.arg("ds18b20Pin").toInt())
                          : ds18b20Pin;

    if (nextDsEn != ds18b20Enabled || nextDsPin != ds18b20Pin) {
      saveDs18b20ToEeprom(nextDsEn, nextDsPin);
      if (ds18b20Enabled) {
        startDs18b20Conversion();
      }
    }
  }

  if (server.hasArg("tzIndex")) {
    int idx = server.arg("tzIndex").toInt();
    if (idx >= 0 && idx < TZ_COUNT && idx != currentTzIndex) {
      applyTimezone(idx, true);
      if (WiFi.status() == WL_CONNECTED) {
        setupNtpTime();
      }
    }
  }

  bool wifiReconnecting = false;
  if (server.hasArg("wifiSsid")) {
    String newSsid = server.arg("wifiSsid");
    newSsid.trim();
    newSsid = trimUtf8Bytes(newSsid, (size_t)MAX_WIFI_SSID);
    bool passProvided = server.hasArg("wifiPass") && server.arg("wifiPass").length() > 0;
    String newPass = passProvided ? trimUtf8Bytes(server.arg("wifiPass"), (size_t)MAX_WIFI_PASS) : wifiPass;
    bool wifiChanged = (newSsid != wifiSsid) || (newPass != wifiPass);
    if (wifiChanged) {
      saveWifiToEeprom(newSsid, newPass);
      if (wifiSsid.length() > 0) {
        wifiReconnecting = true;
        startWiFiConnectAsync(true);
      }
    }
  }

  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "application/json; charset=utf-8", "");
  server.sendContent("{\"ok\":true,");
  streamJsonStrField("deviceName", deviceName.c_str());
  streamJsonLongField("historyLimit", historyCapacity);
  streamJsonULongField("historyStepMin", historyStepMin);
  streamJsonFloatField("vMinSoc", vMinSoc, 2);
  streamJsonFloatField("vMaxSoc", vMaxSoc, 2);
  streamJsonFloatField("dividerRatio", dividerRatio, 3);
  streamJsonFloatField("calibrationFactor", calibrationFactor, 4);
  streamJsonFloatField("emaAlpha", voltageEmaAlpha, 2);
  streamJsonFloatField("lowAlarmV", lowVoltageAlarmV, 2);
  streamJsonFloatField("minChartSpanV", minChartSpanV, 2);
  streamJsonULongField("sampleIntervalSec", sampleIntervalSec);
  streamJsonULongField("sendIntervalSec", sendIntervalSec);
  streamJsonStrField("tsApiKey", tsApiKey.c_str());
  streamJsonBoolField("tsEnabled", tsEnabled);
  streamJsonBoolField("ds18b20Enabled", ds18b20Enabled);
  streamJsonLongField("ds18b20Pin", (long)ds18b20Pin);
  streamJsonStrField("ds18b20PinLabel", gpioLabelForPin(ds18b20Pin));
  streamJsonLongField("tzIndex", currentTzIndex);
  streamJsonStrField("wifiSsid", wifiSsid.c_str());
  streamJsonBoolField("wifiPassSet", wifiPass.length() > 0);
  streamJsonBoolField("wifiReconnecting", wifiReconnecting, false);
  server.sendContent("}");
  server.sendContent("");
}

void handleOtaUpload() {
  if (!isAdminAuthorized()) {
    return;
  }

  HTTPUpload& upload = server.upload();

  if (upload.status == UPLOAD_FILE_START) {
    otaSuccess = false;
    otaErrorMsg = "";
    WiFiUDP::stopAll();
    logPrintf("[OTA] Старт обновления скетча (.bin): %s\n", upload.filename.c_str());

    uint32_t freeSpace = ESP.getFreeSketchSpace();
    uint32_t maxSketchSpace = (freeSpace > 0x1000) ? ((freeSpace - 0x1000) & 0xFFFFF000) : 0;
    if (maxSketchSpace == 0 || !Update.begin(maxSketchSpace, U_FLASH)) {
      otaErrorMsg = Update.getErrorString();
      logPrintf("[OTA] Ошибка Update.begin: %s\n", otaErrorMsg.c_str());
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (!Update.hasError()) {
      size_t written = Update.write(upload.buf, upload.currentSize);
      if (written != upload.currentSize) {
        otaErrorMsg = Update.getErrorString();
        logPrintf("[OTA] Ошибка записи блока (%u из %u): %s\n",
                  (unsigned int)written, (unsigned int)upload.currentSize, otaErrorMsg.c_str());
        Update.printError(Serial);
      }
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (!Update.hasError() && Update.end(true)) {
      otaSuccess = true;
      logPrintf("[OTA] Успешно записано %u байт скетча. Перезагрузка через 400 мс...\n",
                (unsigned int)upload.totalSize);
      armReboot(400UL);
    } else {
      otaErrorMsg = Update.getErrorString();
      logPrintf("[OTA] Завершение с ошибкой: %s\n", otaErrorMsg.c_str());
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.end();
    otaSuccess = false;
    otaErrorMsg = "Передача прервана";
    logPrintln(F("[OTA] Обновление прервано клиентом"));
  }
}

void handleOtaDone() {
  server.sendHeader("Cache-Control", "no-store");
  if (!isAdminAuthorized()) {
    server.send(401, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Unauthorized\"}");
    return;
  }
  if (otaSuccess && !Update.hasError()) {
    server.send(200, "application/json; charset=utf-8",
                "{\"ok\":true,\"rebooting\":true}");
  } else {
    String err = otaErrorMsg.length() > 0 ? otaErrorMsg : "Ошибка обновления OTA";
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(400, "application/json; charset=utf-8", "");
    server.sendContent("{\"ok\":false,");
    streamJsonStrField("error", err.c_str(), false);
    server.sendContent("}");
    server.sendContent("");
  }
}

void handleReboot() {
  server.sendHeader("Cache-Control", "no-store");
  if (!isAdminAuthorized()) {
    server.send(401, "application/json; charset=utf-8", "{\"ok\":false,\"error\":\"Unauthorized\"}");
    return;
  }
  logPrintln(F("[Система] Получен запрос /api/reboot, перезагрузка через 300 мс"));
  server.send(200, "application/json; charset=utf-8", "{\"ok\":true,\"rebooting\":true}");
  armReboot(300UL);
}

void setupWebServer() {
  server.collectHeaders("X-Auth-Token");

  server.on("/", HTTP_GET, handleRoot);
  server.on("/logs", HTTP_GET, handleLogsPage);
  server.on("/api/auth", HTTP_POST, handleApiAuth);
  server.on("/api/data", HTTP_GET, handleApiData);
  server.on("/api/logs", HTTP_GET, handleApiLogs);
  server.on("/api/logs/clear", HTTP_POST, handleApiLogsClear);
  server.on("/api/settings", HTTP_POST, handleSaveSettings);
  server.on("/api/settings", HTTP_GET, handleSaveSettings);
  server.on("/api/ota", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.on("/api/reboot", HTTP_POST, handleReboot);
  server.begin();
  logPrintln(F("Локальный веб-сервер запущен на порту 80 (авторизация настроек: admin)"));
}

void sampleAndStoreVoltage() {
  int rawAdc     = readAveragedAdc(32);
  float rawVBat  = readRawBatteryVoltage(rawAdc);
  float vBat     = applyVoltageEma(rawVBat);
  int soc        = estimateBatteryPercent(vBat);

  if (ds18b20Enabled && !dsConvInProgress) {
    startDs18b20Conversion();
  } else if (!ds18b20Enabled) {
    dsConvInProgress = false;
    lastTempValid = false;
    lastTempC = NAN;
  }

  recordMeasurement(rawAdc, vBat, soc);
  calculateAutonomy();
  printStatus(vBat, soc, rawAdc);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  serialLineAccum.reserve(SERIAL_LOG_LINE_LEN);

  logPrintf("[Система] Версия прошивки: %s\n", FIRMWARE_VERSION);
  logPrintf("=== Мониторинг АКБ на ESP8266 NodeMCU %s by R7KIN 2026 ===\n", FIRMWARE_VERSION);
  logPrintf("[EEPROM] Инициализация области размером %d байт\n", EEPROM_SIZE);

  pinMode(AP_BUTTON_PIN, INPUT_PULLUP);
  btnStableState = digitalRead(AP_BUTTON_PIN);
  btnLastReading = btnStableState;

  EEPROM.begin(EEPROM_SIZE);
  loadTimezoneFromEeprom();
  loadDeviceNameFromEeprom();
  loadHistorySizeFromEeprom();
  loadSocRangeFromEeprom();
  loadCoefficientsFromEeprom();
  loadThingSpeakFromEeprom();
  loadDs18b20FromEeprom();
  loadWifiFromEeprom();
  allocateHistoryBuffer(historyCapacity);

  setupApStationEvents();
  applyWiFiModeAndSleep();
  startWiFiConnectAsync(false);
  setupWebServer();

  sampleAndStoreVoltage();

  unsigned long nowMs = millis();
  lastSampleTime     = nowMs;
  lastSendTime       = nowMs;
  lastAutonomyCalcMs = nowMs;
  cpuWinStartUs      = micros();
}

void loop() {
  unsigned long iterStartUs = micros();

  pollApButtonTripleClick();
  pollApStationEvents();
  pollWiFiConnectAsync();

  if (ds18b20Enabled && dsConvInProgress) {
    float finishedTemp = NAN;
    if (tryFinishDs18b20Conversion(finishedTemp)) {
      lastTempC = finishedTemp;
      lastTempValid = true;
      if (historyBuf && historyCapacity > 0 && historyCount > 0) {
        int lastIdx = (historyHead - 1 + historyCapacity) % historyCapacity;
        if (historyBuf[lastIdx].valid && !isElapsed(millis(), historyBuf[lastIdx].timestampMs, 5000UL)) {
          historyBuf[lastIdx].tempC = lastTempC;
          historyBuf[lastIdx].tempValid = true;
        }
      }
      printStatus(lastVoltage, lastPercent, lastRawAdc);
    }
  }

  if (rebootPending && isElapsed(millis(), rebootStartMs, rebootDelayMs)) {
    Serial.flush();
    EEPROM.end();
    ESP.restart();
  }

  server.handleClient();

  unsigned long nowMs = millis();
  uint64_t sampleIntervalMs = (uint64_t)sampleIntervalSec * 1000ULL;
  uint64_t sendIntervalMs   = (uint64_t)sendIntervalSec * 1000ULL;

  if (isElapsed64(nowMs, lastSampleTime, sampleIntervalMs)) {
    lastSampleTime = nowMs;
    sampleAndStoreVoltage();
  }

  // Пересчёт времени автономной работы / заряда раз в минуту
  if (isElapsed(nowMs, lastAutonomyCalcMs, AUTONOMY_CALC_INT_MS)) {
    lastAutonomyCalcMs = nowMs;
    calculateAutonomy();
  }

  if (isElapsed64(nowMs, lastSendTime, sendIntervalMs)) {
    lastSendTime = nowMs;
    sendToThingSpeak(lastVoltage, lastPercent);
  }

  unsigned long iterEndUs = micros();
  cpuActiveUs += (unsigned long)(iterEndUs - iterStartUs);

  unsigned long winElapsedUs = (unsigned long)(iterEndUs - cpuWinStartUs);
  if (winElapsedUs >= 1000000UL) {
    float load = (cpuActiveUs * 100.0f) / (float)winElapsedUs;
    if (load > 100.0f) load = 100.0f;
    if (load < 0.0f) load = 0.0f;
    cpuLoadPercent = load;
    cpuActiveUs = 0;
    cpuWinStartUs = micros();
  }

  delay(10);
}