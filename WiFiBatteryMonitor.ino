#include <ESP8266WiFi.h>
#include <ESP8266HTTPClient.h>
#include <ESP8266WebServer.h>
#include <WiFiClient.h>
#include <EEPROM.h>
#include <time.h>

// Настройки Wi-Fi по умолчанию (если в EEPROM ещё не сохранены)
const char* DEFAULT_WIFI_SSID     = "SSID";
const char* DEFAULT_WIFI_PASSWORD = "PASSWORD";

// Настройки ThingSpeak
const char* THINGSPEAK_SERVER = "http://api.thingspeak.com/update";
const String WRITE_API_KEY    = "API_KEY";

// Настройки NTP
const char* NTP_SERVER_1 = "ntp.msk-ix.ru";
const char* NTP_SERVER_2 = "time.windows.com";
const char* NTP_SERVER_3 = "time.nist.gov";

// Настройки EEPROM для сохранения параметров модуля и Wi-Fi
const int EEPROM_SIZE        = 384;
const uint32_t TZ_MAGIC      = 0x545A3031; // "TZ01"
const int ADDR_TZ_MAGIC      = 0;
const int ADDR_TZ_INDEX      = 4;

const uint32_t NAME_MAGIC    = 0x4E4D3031; // "NM01"
const int ADDR_NAME_MAGIC    = 16;
const int ADDR_NAME_DATA     = 20;
const int MAX_DEVICE_NAME    = 48;

const uint32_t HIST_MAGIC    = 0x48533031; // "HS01"
const int ADDR_HIST_MAGIC    = 80;
const int ADDR_HIST_SIZE     = 84;

const uint32_t WIFI_MAGIC    = 0x57463031; // "WF01"
const int ADDR_WIFI_MAGIC    = 96;
const int MAX_WIFI_SSID      = 32;
const int MAX_WIFI_PASS      = 64;
const int ADDR_WIFI_SSID     = 100;
const int ADDR_WIFI_PASS     = 134;

const uint32_t SOC_MAGIC     = 0x534F3031; // "SO01"
const int ADDR_SOC_MAGIC     = 204;
const int ADDR_SOC_MIN       = 208;
const int ADDR_SOC_MAX       = 212;

const int DEFAULT_HISTORY_SIZE = 50;
const int MIN_HISTORY_SIZE     = 5;
const int MAX_HISTORY_SIZE     = 100;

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

// Интервал отправки данных (60 секунд; минимум ThingSpeak — 15000 мс)
const unsigned long SEND_INTERVAL_MS = 60000;

// Интервал локального опроса напряжения и записи в историю (1 раз в минуту)
const unsigned long SAMPLE_INTERVAL_MS = 60000;

// Делитель: верхнее плечо 1300k (доп.) + 220k (встроенное) = 1520k, нижнее = 100k -> 16.2
const float DIVIDER_RATIO       = 16.2f;
float CALIBRATION_FACTOR        = 1.0241f; // Подстройте по мультиметру
const float LOW_VOLTAGE_ALARM_V = 11.50f;

// Диапазон оценки заряда по умолчанию (10.50 В -> 0%, 13.30 В -> 100%)
const float DEFAULT_V_MIN_SOC = 10.50f;
const float DEFAULT_V_MAX_SOC = 13.30f;

float vMinSoc = DEFAULT_V_MIN_SOC;
float vMaxSoc = DEFAULT_V_MAX_SOC;

struct Measurement {
  unsigned long timestampMs;
  time_t epochTime;
  bool timeSynced;
  float voltage;
  int percent;
  int rawAdc;
  bool valid;
};

ESP8266WebServer server(80);

Measurement* historyBuf = nullptr;
int historyCapacity     = DEFAULT_HISTORY_SIZE;
int historyHead         = 0; // Индекс следующей записи
int historyCount        = 0; // Текущее число записей (0..historyCapacity)

int currentTzIndex = 0;
String deviceName  = "Мониторинг АКБ";
String wifiSsid    = DEFAULT_WIFI_SSID;
String wifiPass    = DEFAULT_WIFI_PASSWORD;

int lastRawAdc               = 0;
float lastVoltage            = 0.0f;
int lastPercent              = 0;
unsigned long lastSampleTime = 0;
unsigned long lastSendTime   = 0;

bool rebootPending           = false;
unsigned long rebootAtMs     = 0;

// Оценка загрузки CPU (%) по доле активного времени в loop()
unsigned long cpuWinStartUs  = 0;
unsigned long cpuActiveUs    = 0;
float cpuLoadPercent         = 0.0f;

int clampHistorySize(int val) {
  if (val < MIN_HISTORY_SIZE) return MIN_HISTORY_SIZE;
  if (val > MAX_HISTORY_SIZE) return MAX_HISTORY_SIZE;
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

void recalculateHistoryPercent() {
  lastPercent = estimateBatteryPercent(lastVoltage);
  if (!historyBuf || historyCapacity <= 0) {
    return;
  }
  for (int i = 0; i < historyCapacity; i++) {
    if (historyBuf[i].valid) {
      historyBuf[i].percent = estimateBatteryPercent(historyBuf[i].voltage);
    }
  }
}

bool allocateHistoryBuffer(int newCapacity) {
  newCapacity = clampHistorySize(newCapacity);
  Measurement* nextBuf = new (std::nothrow) Measurement[newCapacity];
  if (!nextBuf) {
    Serial.printf("[EEPROM] Ошибка выделения RAM под буфер истории (%d записей)\n", newCapacity);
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

void saveHistorySizeToEeprom(int newSize) {
  newSize = clampHistorySize(newSize);
  Serial.printf("[EEPROM] Запись размера истории: %d (адрес %d, magic 0x%08lX)\n",
                newSize, ADDR_HIST_SIZE, (unsigned long)HIST_MAGIC);
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(ADDR_HIST_MAGIC, HIST_MAGIC);
  EEPROM.put(ADDR_HIST_SIZE, newSize);
  bool ok = EEPROM.commit();
  EEPROM.end();
  Serial.printf("[EEPROM] Сохранение размера истории (%d): %s\n",
                newSize, ok ? "OK (commit=true)" : "ОШИБКА (commit=false)");
}

void loadHistorySizeFromEeprom() {
  EEPROM.begin(EEPROM_SIZE);
  uint32_t magic = 0;
  int savedSize = DEFAULT_HISTORY_SIZE;
  EEPROM.get(ADDR_HIST_MAGIC, magic);
  EEPROM.get(ADDR_HIST_SIZE, savedSize);
  EEPROM.end();

  Serial.printf("[EEPROM] Чтение размера истории: magic=0x%08lX (ожидалось 0x%08lX), rawSize=%d\n",
                (unsigned long)magic, (unsigned long)HIST_MAGIC, savedSize);

  if (magic == HIST_MAGIC) {
    historyCapacity = clampHistorySize(savedSize);
    Serial.printf("[EEPROM] Применён сохранённый размер истории: %d\n", historyCapacity);
  } else {
    historyCapacity = DEFAULT_HISTORY_SIZE;
    Serial.printf("[EEPROM] Метка размера истории не найдена, использовано по умолчанию: %d\n",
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

  Serial.printf("[EEPROM] Запись диапазона заряда: %.2f - %.2f В (адрес %d, magic 0x%08lX)\n",
                vMinSoc, vMaxSoc, ADDR_SOC_MIN, (unsigned long)SOC_MAGIC);
  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(ADDR_SOC_MAGIC, SOC_MAGIC);
  EEPROM.put(ADDR_SOC_MIN, vMinSoc);
  EEPROM.put(ADDR_SOC_MAX, vMaxSoc);
  bool ok = EEPROM.commit();
  EEPROM.end();
  Serial.printf("[EEPROM] Сохранение диапазона заряда (%.2f - %.2f В): %s\n",
                vMinSoc, vMaxSoc, ok ? "OK (commit=true)" : "ОШИБКА (commit=false)");
}

void loadSocRangeFromEeprom() {
  EEPROM.begin(EEPROM_SIZE);
  uint32_t magic = 0;
  float savedMin = DEFAULT_V_MIN_SOC;
  float savedMax = DEFAULT_V_MAX_SOC;
  EEPROM.get(ADDR_SOC_MAGIC, magic);
  EEPROM.get(ADDR_SOC_MIN, savedMin);
  EEPROM.get(ADDR_SOC_MAX, savedMax);
  EEPROM.end();

  Serial.printf("[EEPROM] Чтение диапазона заряда: magic=0x%08lX (ожидалось 0x%08lX), raw=%.2f..%.2f\n",
                (unsigned long)magic, (unsigned long)SOC_MAGIC, savedMin, savedMax);

  if (magic == SOC_MAGIC && isfinite(savedMin) && isfinite(savedMax) &&
      savedMin >= 0.0f && savedMax <= 100.0f && savedMax > savedMin) {
    vMinSoc = savedMin;
    vMaxSoc = savedMax;
    Serial.printf("[EEPROM] Применён сохранённый диапазон заряда: %.2f - %.2f В\n", vMinSoc, vMaxSoc);
  } else {
    vMinSoc = DEFAULT_V_MIN_SOC;
    vMaxSoc = DEFAULT_V_MAX_SOC;
    Serial.printf("[EEPROM] Метка диапазона заряда не найдена, использован по умолчанию: %.2f - %.2f В\n",
                  vMinSoc, vMaxSoc);
  }
}

bool isTimeSynchronized() {
  time_t now = time(nullptr);
  return (now > 1700000000);
}

String formatLocalTime(time_t t, bool includeDate = false) {
  if (t <= 1700000000) {
    return "";
  }
  struct tm tmInfo;
  localtime_r(&t, &tmInfo);
  char buf[24];
  if (includeDate) {
    snprintf(buf, sizeof(buf), "%02d.%02d.%04d %02d:%02d:%02d",
             tmInfo.tm_mday, tmInfo.tm_mon + 1, tmInfo.tm_year + 1900,
             tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  } else {
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d",
             tmInfo.tm_hour, tmInfo.tm_min, tmInfo.tm_sec);
  }
  return String(buf);
}

void applyTimezone(int index, bool saveToEeprom) {
  if (index < 0 || index >= TZ_COUNT) {
    index = 0;
  }
  currentTzIndex = index;
  setenv("TZ", TZ_OPTIONS[currentTzIndex].posixTz, 1);
  tzset();

  if (saveToEeprom) {
    Serial.printf("[EEPROM] Запись часового пояса: index=%d (%s, %s)\n",
                  currentTzIndex, TZ_OPTIONS[currentTzIndex].id, TZ_OPTIONS[currentTzIndex].posixTz);
    EEPROM.begin(EEPROM_SIZE);
    EEPROM.put(ADDR_TZ_MAGIC, TZ_MAGIC);
    EEPROM.put(ADDR_TZ_INDEX, currentTzIndex);
    bool ok = EEPROM.commit();
    EEPROM.end();
    Serial.printf("[EEPROM] Сохранение часового пояса (%d): %s\n",
                  currentTzIndex, ok ? "OK (commit=true)" : "ОШИБКА (commit=false)");
  }
}

void loadTimezoneFromEeprom() {
  EEPROM.begin(EEPROM_SIZE);
  uint32_t magic = 0;
  int savedIndex = 0;
  EEPROM.get(ADDR_TZ_MAGIC, magic);
  EEPROM.get(ADDR_TZ_INDEX, savedIndex);
  EEPROM.end();

  Serial.printf("[EEPROM] Чтение часового пояса: magic=0x%08lX (ожидалось 0x%08lX), rawIndex=%d\n",
                (unsigned long)magic, (unsigned long)TZ_MAGIC, savedIndex);

  if (magic == TZ_MAGIC && savedIndex >= 0 && savedIndex < TZ_COUNT) {
    applyTimezone(savedIndex, false);
    Serial.printf("[EEPROM] Применён сохранённый часовой пояс: [%d] %s\n",
                  currentTzIndex, TZ_OPTIONS[currentTzIndex].label);
  } else {
    applyTimezone(0, false); // По умолчанию Европа/Москва
    Serial.printf("[EEPROM] Метка часового пояса не найдена, использован по умолчанию: [%d] %s\n",
                  currentTzIndex, TZ_OPTIONS[currentTzIndex].label);
  }
}

void saveDeviceNameToEeprom(const String& name) {
  String clean = name;
  clean.trim();
  if (clean.length() == 0) {
    clean = "Мониторинг АКБ";
  }
  if (clean.length() > MAX_DEVICE_NAME) {
    clean = clean.substring(0, MAX_DEVICE_NAME);
  }
  deviceName = clean;

  Serial.printf("[EEPROM] Запись имени модуля: \"%s\" (длина %d)\n",
                deviceName.c_str(), deviceName.length());

  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(ADDR_NAME_MAGIC, NAME_MAGIC);
  for (int i = 0; i < MAX_DEVICE_NAME; i++) {
    char c = (i < (int)deviceName.length()) ? deviceName[i] : '\0';
    EEPROM.write(ADDR_NAME_DATA + i, c);
  }
  bool ok = EEPROM.commit();
  EEPROM.end();
  Serial.printf("[EEPROM] Сохранение имени модуля (\"%s\"): %s\n",
                deviceName.c_str(), ok ? "OK (commit=true)" : "ОШИБКА (commit=false)");
}

void loadDeviceNameFromEeprom() {
  EEPROM.begin(EEPROM_SIZE);
  uint32_t magic = 0;
  EEPROM.get(ADDR_NAME_MAGIC, magic);

  char buf[MAX_DEVICE_NAME + 1];
  for (int i = 0; i < MAX_DEVICE_NAME; i++) {
    buf[i] = (char)EEPROM.read(ADDR_NAME_DATA + i);
  }
  buf[MAX_DEVICE_NAME] = '\0';
  EEPROM.end();

  Serial.printf("[EEPROM] Чтение имени модуля: magic=0x%08lX (ожидалось 0x%08lX), raw=\"%s\"\n",
                (unsigned long)magic, (unsigned long)NAME_MAGIC, buf);

  if (magic == NAME_MAGIC) {
    String loaded = String(buf);
    loaded.trim();
    if (loaded.length() > 0) {
      deviceName = loaded;
    } else {
      deviceName = "Мониторинг АКБ";
    }
    Serial.printf("[EEPROM] Применён сохранённое имя модуля: \"%s\"\n", deviceName.c_str());
  } else {
    deviceName = "Мониторинг АКБ";
    Serial.printf("[EEPROM] Метка имени не найдена, использовано по умолчанию: \"%s\"\n",
                  deviceName.c_str());
  }
}

void saveWifiToEeprom(const String& ssid, const String& pass) {
  String cleanSsid = ssid;
  cleanSsid.trim();
  if (cleanSsid.length() > MAX_WIFI_SSID) {
    cleanSsid = cleanSsid.substring(0, MAX_WIFI_SSID);
  }

  String cleanPass = pass;
  if (cleanPass.length() > MAX_WIFI_PASS) {
    cleanPass = cleanPass.substring(0, MAX_WIFI_PASS);
  }

  wifiSsid = cleanSsid;
  wifiPass = cleanPass;

  Serial.printf("[EEPROM] Запись Wi-Fi: SSID=\"%s\" (длина пароля %d)\n",
                wifiSsid.c_str(), wifiPass.length());

  EEPROM.begin(EEPROM_SIZE);
  EEPROM.put(ADDR_WIFI_MAGIC, WIFI_MAGIC);
  for (int i = 0; i < MAX_WIFI_SSID; i++) {
    char c = (i < (int)wifiSsid.length()) ? wifiSsid[i] : '\0';
    EEPROM.write(ADDR_WIFI_SSID + i, c);
  }
  for (int i = 0; i < MAX_WIFI_PASS; i++) {
    char c = (i < (int)wifiPass.length()) ? wifiPass[i] : '\0';
    EEPROM.write(ADDR_WIFI_PASS + i, c);
  }
  bool ok = EEPROM.commit();
  EEPROM.end();
  Serial.printf("[EEPROM] Сохранение Wi-Fi (\"%s\"): %s\n",
                wifiSsid.c_str(), ok ? "OK (commit=true)" : "ОШИБКА (commit=false)");
}

void loadWifiFromEeprom() {
  EEPROM.begin(EEPROM_SIZE);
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
  EEPROM.end();

  Serial.printf("[EEPROM] Чтение Wi-Fi: magic=0x%08lX (ожидалось 0x%08lX), SSID=\"%s\"\n",
                (unsigned long)magic, (unsigned long)WIFI_MAGIC, sBuf);

  if (magic == WIFI_MAGIC) {
    String loadedSsid = String(sBuf);
    loadedSsid.trim();
    if (loadedSsid.length() > 0) {
      wifiSsid = loadedSsid;
      wifiPass = String(pBuf);
      Serial.printf("[EEPROM] Применён сохранённый Wi-Fi: \"%s\"\n", wifiSsid.c_str());
      return;
    }
  }

  wifiSsid = DEFAULT_WIFI_SSID;
  wifiPass = DEFAULT_WIFI_PASSWORD;
  Serial.printf("[EEPROM] Настройки Wi-Fi не найдены, использованы по умолчанию: \"%s\"\n",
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
    delay(3);
  }
  return (int)(sum / samples);
}

float readBatteryVoltage() {
  int raw = readAveragedAdc(32);
  float pinVoltage = (raw / 1023.0f) * 1.0f;
  return pinVoltage * DIVIDER_RATIO * CALIBRATION_FACTOR;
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

  historyBuf[historyHead].timestampMs = nowMs;
  historyBuf[historyHead].epochTime   = synced ? nowEpoch : 0;
  historyBuf[historyHead].timeSynced  = synced;
  historyBuf[historyHead].voltage     = voltage;
  historyBuf[historyHead].percent     = percent;
  historyBuf[historyHead].rawAdc      = rawAdc;
  historyBuf[historyHead].valid       = true;

  historyHead = (historyHead + 1) % historyCapacity;
  if (historyCount < historyCapacity) {
    historyCount++;
  }
}

void printStatus(float voltage, int percent, int rawAdc) {
  Serial.printf("[%lu мс] ADC: %d | АКБ: %.2f В | Заряд (оценка): %d%%\n",
                millis(), rawAdc, voltage, percent);
  if (voltage < LOW_VOLTAGE_ALARM_V) {
    Serial.printf("ВНИМАНИЕ: Напряжение АКБ ниже %.2f В (текущее: %.2f В)!\n",
                  LOW_VOLTAGE_ALARM_V, voltage);
  }
}

void connectWiFi(bool forceReconnect = false) {
  if (wifiSsid.length() == 0) {
    Serial.println(F("SSID Wi-Fi не задан, подключение пропущено"));
    return;
  }

  if (!forceReconnect && WiFi.status() == WL_CONNECTED && WiFi.SSID() == wifiSsid) {
    return;
  }

  Serial.print(F("Подключение к Wi-Fi: "));
  Serial.println(wifiSsid);

  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_MODEM_SLEEP);
  if (forceReconnect || WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect();
    delay(100);
  }
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());

  unsigned long startAttempt = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 20000) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print(F("Wi-Fi подключен, IP: "));
    Serial.println(WiFi.localIP());
    setupNtpTime();
  } else {
    Serial.println(F("Не удалось подключиться к Wi-Fi"));
  }
}

void sendToThingSpeak(float voltage, int percent) {
  connectWiFi(false);
  if (WiFi.status() != WL_CONNECTED) {
    Serial.println(F("Отправка отменена: нет подключения к Wi-Fi"));
    return;
  }

  WiFiClient client;
  HTTPClient http;

  String url = String(THINGSPEAK_SERVER) +
               "?api_key=" + WRITE_API_KEY +
               "&field1=" + String(voltage, 2) +
               "&field2=" + String(percent);

  Serial.print(F("Запрос ThingSpeak: "));
  Serial.println(url);

  http.setTimeout(8000);
  if (http.begin(client, url)) {
    int httpCode = http.GET();
    if (httpCode > 0) {
      Serial.print(F("HTTP код: "));
      Serial.print(httpCode);
      Serial.print(F(" | Ответ ThingSpeak: "));
      Serial.println(http.getString());
    } else {
      Serial.print(F("Ошибка HTTP: "));
      Serial.println(http.errorToString(httpCode));
    }
    http.end();
  } else {
    Serial.println(F("Ошибка инициализации HTTPClient"));
  }
}

String escapeJson(const String& s) {
  String out;
  out.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '\\') out += "\\\\";
    else if (c == '"') out += "\\\"";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "\\r";
    else out += c;
  }
  return out;
}

String buildDataJson() {
  unsigned long nowMs = millis();
  bool syncedNow = isTimeSynchronized();
  time_t nowEpoch = time(nullptr);

  String json = "{";
  json += "\"deviceName\":\"" + escapeJson(deviceName) + "\",";
  json += "\"wifiSsid\":\"" + escapeJson(wifiSsid) + "\",";
  json += "\"wifiPass\":\"" + escapeJson(wifiPass) + "\",";
  json += "\"vMinSoc\":" + String(vMinSoc, 2) + ",";
  json += "\"vMaxSoc\":" + String(vMaxSoc, 2) + ",";
  json += "\"historyLimit\":" + String(historyCapacity) + ",";
  json += "\"minHistoryLimit\":" + String(MIN_HISTORY_SIZE) + ",";
  json += "\"maxHistoryLimit\":" + String(MAX_HISTORY_SIZE) + ",";
  json += "\"uptimeSec\":" + String(nowMs / 1000UL) + ",";
  json += "\"ip\":\"" + WiFi.localIP().toString() + "\",";
  json += "\"wifiConnected\":" + String(WiFi.status() == WL_CONNECTED ? "true" : "false") + ",";
  json += "\"freeHeap\":" + String(ESP.getFreeHeap()) + ",";
  json += "\"cpuLoad\":" + String(cpuLoadPercent, 1) + ",";
  json += "\"timeSynced\":" + String(syncedNow ? "true" : "false") + ",";
  json += "\"currentTime\":\"" + escapeJson(syncedNow ? formatLocalTime(nowEpoch, true) : "") + "\",";
  json += "\"tzIndex\":" + String(currentTzIndex) + ",";
  json += "\"tzId\":\"" + escapeJson(TZ_OPTIONS[currentTzIndex].id) + "\",";
  json += "\"tzLabel\":\"" + escapeJson(TZ_OPTIONS[currentTzIndex].label) + "\",";
  json += "\"timezones\":[";
  for (int i = 0; i < TZ_COUNT; i++) {
    if (i > 0) json += ",";
    json += "{\"index\":" + String(i) +
            ",\"id\":\"" + escapeJson(TZ_OPTIONS[i].id) + "\"" +
            ",\"label\":\"" + escapeJson(TZ_OPTIONS[i].label) + "\"}";
  }
  json += "],";
  json += "\"voltage\":" + String(lastVoltage, 2) + ",";
  json += "\"percent\":" + String(lastPercent) + ",";
  json += "\"rawAdc\":" + String(lastRawAdc) + ",";
  json += "\"lowAlarm\":" + String(lastVoltage < LOW_VOLTAGE_ALARM_V ? "true" : "false") + ",";
  json += "\"alarmThreshold\":" + String(LOW_VOLTAGE_ALARM_V, 2) + ",";
  json += "\"history\":[";

  if (historyBuf && historyCount > 0 && historyCapacity > 0) {
    int startIdx = (historyHead - historyCount + historyCapacity) % historyCapacity;
    for (int i = 0; i < historyCount; i++) {
      int idx = (startIdx + i) % historyCapacity;
      const Measurement& m = historyBuf[idx];
      unsigned long ageSec = (nowMs >= m.timestampMs) ? ((nowMs - m.timestampMs) / 1000UL) : 0UL;
      unsigned long upSec  = m.timestampMs / 1000UL;

      String timeStr = "";
      if (m.timeSynced && m.epochTime > 1700000000) {
        timeStr = formatLocalTime(m.epochTime, false);
      } else if (syncedNow && nowEpoch >= (time_t)ageSec) {
        timeStr = formatLocalTime(nowEpoch - (time_t)ageSec, false);
      }

      if (i > 0) json += ",";
      json += "{\"tSec\":" + String(upSec) +
              ",\"ageSec\":" + String(ageSec) +
              ",\"timeStr\":\"" + escapeJson(timeStr) + "\"" +
              ",\"v\":" + String(m.voltage, 2) +
              ",\"pct\":" + String(m.percent) + "}";
    }
  }

  json += "]}";
  return json;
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
    "  :root {\n"
    "    --bg: #f4f6f9;\n"
    "    --card: #ffffff;\n"
    "    --text: #1c2430;\n"
    "    --muted: #64748b;\n"
    "    --line: #e2e8f0;\n"
    "    --accent: #0f766e;\n"
    "    --danger: #b91c1c;\n"
    "  }\n"
    "  * { box-sizing: border-box; }\n"
    "  body {\n"
    "    margin: 0;\n"
    "    padding: 16px;\n"
    "    font-family: -apple-system, BlinkMacSystemFont, \"Segoe UI\", Roboto, sans-serif;\n"
    "    background: var(--bg);\n"
    "    color: var(--text);\n"
    "  }\n"
    "  .wrap { max-width: 920px; margin: 0 auto; }\n"
    "  header {\n"
    "    display: flex;\n"
    "    flex-wrap: wrap;\n"
    "    justify-content: space-between;\n"
    "    align-items: center;\n"
    "    gap: 8px;\n"
    "    margin-bottom: 10px;\n"
    "  }\n"
    "  h1 { margin: 0; font-size: 1.35rem; }\n"
    "  .edit-btn {\n"
    "    padding: 5px 10px;\n"
    "    border-radius: 6px;\n"
    "    border: 1px solid #cbd5e1;\n"
    "    background: #fff;\n"
    "    color: var(--text);\n"
    "    font-size: 0.84rem;\n"
    "    cursor: pointer;\n"
    "  }\n"
    "  .edit-btn:hover { background: #f8fafc; }\n"
    "  .danger-btn {\n"
    "    padding: 6px 12px;\n"
    "    border-radius: 6px;\n"
    "    border: 1px solid #fecaca;\n"
    "    background: #fef2f2;\n"
    "    color: var(--danger);\n"
    "    font-size: 0.86rem;\n"
    "    font-weight: 600;\n"
    "    cursor: pointer;\n"
    "  }\n"
    "  .danger-btn:hover { background: #fee2e2; }\n"
    "  .primary-btn {\n"
    "    padding: 6px 14px;\n"
    "    border-radius: 6px;\n"
    "    border: 1px solid var(--accent);\n"
    "    background: var(--accent);\n"
    "    color: #fff;\n"
    "    font-size: 0.86rem;\n"
    "    font-weight: 600;\n"
    "    cursor: pointer;\n"
    "  }\n"
    "  .meta { font-size: 0.85rem; color: var(--muted); margin-bottom: 14px; }\n"
    "  .settings-panel {\n"
    "    display: none;\n"
    "    background: var(--card);\n"
    "    border: 1px solid var(--line);\n"
    "    border-radius: 10px;\n"
    "    padding: 14px;\n"
    "    margin-bottom: 14px;\n"
    "  }\n"
    "  .settings-panel.show { display: block; }\n"
    "  .settings-row {\n"
    "    display: flex;\n"
    "    flex-wrap: wrap;\n"
    "    align-items: center;\n"
    "    gap: 8px;\n"
    "    margin-bottom: 10px;\n"
    "  }\n"
    "  .settings-row label.fld { font-size: 0.88rem; color: var(--muted); font-weight: 600; min-width: 155px; }\n"
    "  .range-sep { font-size: 0.9rem; color: var(--muted); font-weight: 600; }\n"
    "  .chk-inline { display: inline-flex; align-items: center; gap: 5px; font-size: 0.85rem; color: var(--text); cursor: pointer; user-select: none; }\n"
    "  input[type=\"text\"], input[type=\"password\"], input[type=\"number\"], select {\n"
    "    padding: 6px 8px;\n"
    "    border-radius: 6px;\n"
    "    border: 1px solid #cbd5e1;\n"
    "    background: #fff;\n"
    "    color: var(--text);\n"
    "    font-size: 0.88rem;\n"
    "  }\n"
    "  .settings-actions { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; margin-top: 12px; padding-top: 10px; border-top: 1px solid var(--line); }\n"
    "  .clock-line { font-size: 0.84rem; color: var(--muted); margin-top: 8px; }\n"
    "  .save-note { font-size: 0.84rem; color: var(--accent); margin-left: 4px; }\n"
    "  .grid {\n"
    "    display: grid;\n"
    "    grid-template-columns: repeat(auto-fit, minmax(180px, 1fr));\n"
    "    gap: 12px;\n"
    "    margin-bottom: 14px;\n"
    "  }\n"
    "  .card {\n"
    "    background: var(--card);\n"
    "    border: 1px solid var(--line);\n"
    "    border-radius: 10px;\n"
    "    padding: 14px;\n"
    "  }\n"
    "  .label { font-size: 0.8rem; color: var(--muted); margin-bottom: 6px; }\n"
    "  .val { font-size: 1.75rem; font-weight: 700; }\n"
    "  .sub { font-size: 0.8rem; color: var(--muted); margin-top: 4px; }\n"
    "  .alarm {\n"
    "    display: none;\n"
    "    background: #fef2f2;\n"
    "    border: 1px solid #fecaca;\n"
    "    color: var(--danger);\n"
    "    padding: 10px 14px;\n"
    "    border-radius: 8px;\n"
    "    font-weight: 600;\n"
    "    margin-bottom: 14px;\n"
    "  }\n"
    "  .alarm.show { display: block; }\n"
    "  svg {\n"
    "    width: 100%;\n"
    "    height: 260px;\n"
    "    display: block;\n"
    "    background: #fafbfc;\n"
    "    border: 1px solid var(--line);\n"
    "    border-radius: 8px;\n"
    "  }\n"
    "  .table-wrap {\n"
    "    max-height: 300px;\n"
    "    overflow-y: auto;\n"
    "    border: 1px solid var(--line);\n"
    "    border-radius: 8px;\n"
    "  }\n"
    "  table { width: 100%; border-collapse: collapse; font-size: 0.9rem; }\n"
    "  th, td { padding: 8px 10px; border-bottom: 1px solid var(--line); text-align: left; }\n"
    "  th { position: sticky; top: 0; background: #f8fafc; color: var(--muted); font-weight: 600; }\n"
    "  tr:last-child td { border-bottom: none; }\n"
    "</style>\n"
    "</head>\n"
    "<body>\n"
    "<div class=\"wrap\">\n"
    "  <header>\n"
    "    <h1 id=\"deviceTitle\">Мониторинг АКБ</h1>\n"
    "    <div>\n"
    "      <button type=\"button\" class=\"edit-btn\" id=\"settingsToggleBtn\" onclick=\"toggleSettings()\">Настройки</button>\n"
    "    </div>\n"
    "  </header>\n"
    "\n"
    "  <div class=\"meta\" id=\"metaInfo\">Опрос раз в минуту · Локальный доступ</div>\n"
    "\n"
    "  <div class=\"settings-panel\" id=\"settingsPanel\">\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"deviceNameInput\">Имя модуля:</label>\n"
    "      <input type=\"text\" id=\"deviceNameInput\" maxlength=\"48\" placeholder=\"Название модуля\">\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"historyLimitInput\">Записей в истории:</label>\n"
    "      <input type=\"number\" id=\"historyLimitInput\" min=\"5\" max=\"100\" step=\"1\" style=\"width:90px;\">\n"
    "      <span class=\"sub\" style=\"margin-top:0;\">(5–100, по умолчанию 50)</span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"vMinInput\">Диапазон:</label>\n"
    "      <input type=\"number\" id=\"vMinInput\" min=\"0\" max=\"100\" step=\"0.01\" style=\"width:90px;\">\n"
    "      <span class=\"range-sep\">–</span>\n"
    "      <input type=\"number\" id=\"vMaxInput\" min=\"0\" max=\"100\" step=\"0.01\" style=\"width:90px;\">\n"
    "      <span class=\"sub\" style=\"margin-top:0;\">В (по умолчанию 10,50 – 13,30)</span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"tzSelect\">Часовой пояс:</label>\n"
    "      <select id=\"tzSelect\"></select>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"wifiScanSelect\">Доступные сети Wi-Fi:</label>\n"
    "      <select id=\"wifiScanSelect\" style=\"min-width:210px;\" onchange=\"pickScannedWifi()\">\n"
    "        <option value=\"\">-- Выберите сеть после сканирования --</option>\n"
    "      </select>\n"
    "      <button type=\"button\" class=\"edit-btn\" id=\"scanWifiBtn\" onclick=\"scanWifiNetworks()\">Сканировать</button>\n"
    "      <span class=\"sub\" id=\"scanStatus\" style=\"margin-top:0;\"></span>\n"
    "    </div>\n"
    "    <div class=\"settings-row\">\n"
    "      <label class=\"fld\" for=\"wifiSsidInput\">SSID сети Wi-Fi:</label>\n"
    "      <input type=\"text\" id=\"wifiSsidInput\" maxlength=\"32\" placeholder=\"Имя сети (SSID)\">\n"
    "    </div>\n"
    "    <div class=\"settings-row\" style=\"margin-bottom:0;\">\n"
    "      <label class=\"fld\" for=\"wifiPassInput\">Пароль Wi-Fi:</label>\n"
    "      <input type=\"password\" id=\"wifiPassInput\" maxlength=\"64\" placeholder=\"Пароль сети\">\n"
    "      <label class=\"chk-inline\">\n"
    "        <input type=\"checkbox\" id=\"showPassCheck\" onchange=\"togglePasswordVisibility()\">\n"
    "        <span>Показать</span>\n"
    "      </label>\n"
    "    </div>\n"
    "    <div class=\"settings-actions\">\n"
    "      <button type=\"button\" class=\"primary-btn\" onclick=\"saveSettings()\">Сохранить</button>\n"
    "      <button type=\"button\" class=\"danger-btn\" id=\"rebootBtn\" onclick=\"rebootDevice()\">Перезагрузить</button>\n"
    "      <button type=\"button\" class=\"edit-btn\" onclick=\"toggleSettings()\">Закрыть</button>\n"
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
    "      <div class=\"sub\" id=\"rangeSub\">Диапазон 10,50 – 13,30 В</div>\n"
    "    </div>\n"
    "    <div class=\"card\">\n"
    "      <div class=\"label\">Записей в истории</div>\n"
    "      <div class=\"val\" id=\"cntNow\">0 / 50</div>\n"
    "      <div class=\"sub\" id=\"upNow\">Аптайм: --</div>\n"
    "    </div>\n"
    "  </div>\n"
    "\n"
    "  <div class=\"card\" style=\"margin-bottom: 14px;\">\n"
    "    <div class=\"label\">График напряжения (последние показания в истории, шаг 1 мин)</div>\n"
    "    <svg id=\"chart\" viewBox=\"0 0 800 260\" preserveAspectRatio=\"none\"></svg>\n"
    "  </div>\n"
    "\n"
    "  <div class=\"card\">\n"
    "    <div class=\"label\">История изменений (от новых к старым, шаг 5 мин)</div>\n"
    "    <div class=\"table-wrap\">\n"
    "      <table>\n"
    "        <thead>\n"
    "          <tr>\n"
    "            <th>#</th>\n"
    "            <th>Время</th>\n"
    "            <th>Давность</th>\n"
    "            <th>Напряжение</th>\n"
    "            <th>Заряд</th>\n"
    "          </tr>\n"
    "        </thead>\n"
    "        <tbody id=\"histBody\">\n"
    "          <tr><td colspan=\"5\">Загрузка...</td></tr>\n"
    "        </tbody>\n"
    "      </table>\n"
    "    </div>\n"
    "  </div>\n"
    "</div>\n"
    "\n"
    "<script>\n"
    "let tzInitialized = false;\n"
    "let settingsDirty = false;\n"
    "let settingsOpen = false;\n"
    "let currentDeviceName = \"Мониторинг АКБ\";\n"
    "let currentHistoryLimit = 50;\n"
    "let currentVMin = 10.50;\n"
    "let currentVMax = 13.30;\n"
    "let currentTzIndex = 0;\n"
    "let currentWifiSsid = \"\";\n"
    "let currentWifiPass = \"\";\n"
    "\n"
    "function fmtVoltComma(v) {\n"
    "  return Number(v).toFixed(2).replace('.', ',');\n"
    "}\n"
    "\n"
    "function syncInputsFromState() {\n"
    "  document.getElementById('deviceNameInput').value = currentDeviceName;\n"
    "  document.getElementById('historyLimitInput').value = String(currentHistoryLimit);\n"
    "  document.getElementById('vMinInput').value = Number(currentVMin).toFixed(2);\n"
    "  document.getElementById('vMaxInput').value = Number(currentVMax).toFixed(2);\n"
    "  document.getElementById('wifiSsidInput').value = currentWifiSsid;\n"
    "  document.getElementById('wifiPassInput').value = currentWifiPass;\n"
    "  const sel = document.getElementById('tzSelect');\n"
    "  if (tzInitialized && sel.value !== String(currentTzIndex)) {\n"
    "    sel.value = String(currentTzIndex);\n"
    "  }\n"
    "}\n"
    "\n"
    "function toggleSettings() {\n"
    "  settingsOpen = !settingsOpen;\n"
    "  document.getElementById('settingsPanel').classList.toggle('show', settingsOpen);\n"
    "  document.getElementById('settingsToggleBtn').textContent = settingsOpen ? 'Скрыть настройки' : 'Настройки';\n"
    "  if (settingsOpen && !settingsDirty) {\n"
    "    syncInputsFromState();\n"
    "  }\n"
    "}\n"
    "\n"
    "function togglePasswordVisibility() {\n"
    "  const chk = document.getElementById('showPassCheck');\n"
    "  const inp = document.getElementById('wifiPassInput');\n"
    "  inp.type = chk.checked ? 'text' : 'password';\n"
    "}\n"
    "\n"
    "function pickScannedWifi() {\n"
    "  const sel = document.getElementById('wifiScanSelect');\n"
    "  if (sel.value) {\n"
    "    document.getElementById('wifiSsidInput').value = sel.value;\n"
    "    settingsDirty = true;\n"
    "  }\n"
    "}\n"
    "\n"
    "async function scanWifiNetworks() {\n"
    "  const btn = document.getElementById('scanWifiBtn');\n"
    "  const st = document.getElementById('scanStatus');\n"
    "  const sel = document.getElementById('wifiScanSelect');\n"
    "  btn.disabled = true;\n"
    "  st.textContent = 'Сканирование...';\n"
    "  try {\n"
    "    const res = await fetch('/api/wifi/scan', { cache: 'no-store' });\n"
    "    const data = await res.json();\n"
    "    const nets = Array.isArray(data.networks) ? data.networks : [];\n"
    "    sel.innerHTML = '<option value=\"\">-- Выберите сеть (' + nets.length + ') --</option>' +\n"
    "      nets.map(n => {\n"
    "        const enc = n.open ? 'открытая' : 'защищена';\n"
    "        const esc = n.ssid.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/\"/g, '&quot;');\n"
    "        return `<option value=\"${esc}\">${esc} (${n.rssi} dBm, ${enc})</option>`;\n"
    "      }).join('');\n"
    "    st.textContent = `Найдено сетей: ${nets.length}`;\n"
    "  } catch (e) {\n"
    "    st.textContent = 'Ошибка сканирования';\n"
    "  } finally {\n"
    "    btn.disabled = false;\n"
    "  }\n"
    "}\n"
    "\n"
    "async function saveSettings() {\n"
    "  const nameVal = document.getElementById('deviceNameInput').value.trim();\n"
    "  const limitVal = parseInt(document.getElementById('historyLimitInput').value, 10);\n"
    "  const vMinVal = parseFloat(document.getElementById('vMinInput').value);\n"
    "  const vMaxVal = parseFloat(document.getElementById('vMaxInput').value);\n"
    "  const tzVal = parseInt(document.getElementById('tzSelect').value, 10);\n"
    "  const ssidVal = document.getElementById('wifiSsidInput').value.trim();\n"
    "  const passVal = document.getElementById('wifiPassInput').value;\n"
    "  const statusEl = document.getElementById('settingsStatus');\n"
    "\n"
    "  if (!isNaN(vMinVal) && !isNaN(vMaxVal) && vMaxVal <= vMinVal) {\n"
    "    statusEl.textContent = 'Верхняя граница должна быть больше нижней';\n"
    "    return;\n"
    "  }\n"
    "\n"
    "  const params = new URLSearchParams();\n"
    "  params.set('name', nameVal);\n"
    "  if (!isNaN(limitVal)) {\n"
    "    params.set('historyLimit', String(limitVal));\n"
    "  }\n"
    "  if (!isNaN(vMinVal)) {\n"
    "    params.set('vMinSoc', vMinVal.toFixed(2));\n"
    "  }\n"
    "  if (!isNaN(vMaxVal)) {\n"
    "    params.set('vMaxSoc', vMaxVal.toFixed(2));\n"
    "  }\n"
    "  if (!isNaN(tzVal)) {\n"
    "    params.set('tzIndex', String(tzVal));\n"
    "  }\n"
    "  params.set('wifiSsid', ssidVal);\n"
    "  params.set('wifiPass', passVal);\n"
    "\n"
    "  try {\n"
    "    const res = await fetch('/api/settings', {\n"
    "      method: 'POST',\n"
    "      headers: { 'Content-Type': 'application/x-www-form-urlencoded' },\n"
    "      body: params.toString(),\n"
    "      cache: 'no-store'\n"
    "    });\n"
    "    const out = await res.json();\n"
    "    settingsDirty = false;\n"
    "    statusEl.textContent = out.ok\n"
    "      ? (out.wifiReconnecting ? 'Сохранено, переподключение к Wi-Fi...' : 'Сохранено')\n"
    "      : 'Ошибка';\n"
    "    setTimeout(() => { statusEl.textContent = ''; }, 5000);\n"
    "    await refreshData();\n"
    "  } catch (e) {\n"
    "    statusEl.textContent = 'Ошибка связи';\n"
    "  }\n"
    "}\n"
    "\n"
    "async function rebootDevice() {\n"
    "  const btn = document.getElementById('rebootBtn');\n"
    "  const statusEl = document.getElementById('settingsStatus');\n"
    "  btn.disabled = true;\n"
    "  statusEl.textContent = 'Перезагрузка модуля...';\n"
    "  try {\n"
    "    await fetch('/api/reboot', { method: 'POST', cache: 'no-store' });\n"
    "  } catch (e) {\n"
    "    // Соединение может оборваться сразу при перезапуске\n"
    "  }\n"
    "  setTimeout(() => {\n"
    "    statusEl.textContent = 'Модуль перезагружается, подождите 5–10 сек...';\n"
    "  }, 1000);\n"
    "}\n"
    "\n"
    "function fmtSec(sec) {\n"
    "  sec = Math.max(0, Math.floor(sec));\n"
    "  const h = Math.floor(sec / 3600);\n"
    "  const m = Math.floor((sec % 3600) / 60);\n"
    "  const s = sec % 60;\n"
    "  return [h, m, s].map(n => String(n).padStart(2, '0')).join(':');\n"
    "}\n"
    "\n"
    "function populateTimezones(zones, activeIdx) {\n"
    "  const sel = document.getElementById('tzSelect');\n"
    "  if (!tzInitialized && Array.isArray(zones) && zones.length > 0) {\n"
    "    sel.innerHTML = zones.map(z =>\n"
    "      `<option value=\"${z.index}\">${z.label}</option>`\n"
    "    ).join('');\n"
    "    tzInitialized = true;\n"
    "  }\n"
    "  if (!settingsDirty && sel.value !== String(activeIdx)) {\n"
    "    sel.value = String(activeIdx);\n"
    "  }\n"
    "}\n"
    "\n"
    "function renderChart(hist) {\n"
    "  const svg = document.getElementById('chart');\n"
    "  const W = 800, H = 260;\n"
    "  const padL = 52, padR = 16, padT = 16, padB = 28;\n"
    "  const plotW = W - padL - padR;\n"
    "  const plotH = H - padT - padB;\n"
    "\n"
    "  if (!hist || hist.length === 0) {\n"
    "    svg.innerHTML = '<text x=\"400\" y=\"130\" text-anchor=\"middle\" fill=\"#64748b\" font-size=\"14\">Нет данных для графика</text>';\n"
    "    return;\n"
    "  }\n"
    "\n"
    "  let minV = Math.min(...hist.map(x => x.v));\n"
    "  let maxV = Math.max(...hist.map(x => x.v));\n"
    "  if (Math.abs(maxV - minV) < 0.2) {\n"
    "    minV -= 0.2;\n"
    "    maxV += 0.2;\n"
    "  } else {\n"
    "    const pad = (maxV - minV) * 0.1;\n"
    "    minV -= pad;\n"
    "    maxV += pad;\n"
    "  }\n"
    "\n"
    "  let out = '';\n"
    "  const ticks = 4;\n"
    "  for (let i = 0; i <= ticks; i++) {\n"
    "    const ratio = i / ticks;\n"
    "    const y = padT + plotH * (1 - ratio);\n"
    "    const val = minV + (maxV - minV) * ratio;\n"
    "    out += `<line x1=\"${padL}\" y1=\"${y.toFixed(1)}\" x2=\"${W - padR}\" y2=\"${y.toFixed(1)}\" stroke=\"#e2e8f0\" stroke-width=\"1\"/>`;\n"
    "    out += `<text x=\"${padL - 8}\" y=\"${(y + 4).toFixed(1)}\" text-anchor=\"end\" fill=\"#64748b\" font-size=\"11\">${val.toFixed(2)}В</text>`;\n"
    "  }\n"
    "\n"
    "  out += `<text x=\"${padL}\" y=\"${H - 8}\" fill=\"#64748b\" font-size=\"11\">-${hist.length - 1} шаг</text>`;\n"
    "  out += `<text x=\"${W - padR}\" y=\"${H - 8}\" text-anchor=\"end\" fill=\"#64748b\" font-size=\"11\">сейчас</text>`;\n"
    "\n"
    "  const pts = hist.map((item, idx) => {\n"
    "    const x = hist.length === 1\n"
    "      ? padL + plotW / 2\n"
    "      : padL + (idx / (hist.length - 1)) * plotW;\n"
    "    const norm = (item.v - minV) / (maxV - minV);\n"
    "    const y = padT + plotH * (1 - norm);\n"
    "    return `${x.toFixed(1)},${y.toFixed(1)}`;\n"
    "  });\n"
    "\n"
    "  const areaPts = `${pts[0].split(',')[0]},${padT + plotH} ${pts.join(' ')} ${pts[pts.length - 1].split(',')[0]},${padT + plotH}`;\n"
    "  out += `<polygon points=\"${areaPts}\" fill=\"rgba(15,118,110,0.12)\"/>`;\n"
    "  out += `<polyline points=\"${pts.join(' ')}\" fill=\"none\" stroke=\"#0f766e\" stroke-width=\"2.5\"/>`;\n"
    "\n"
    "  pts.forEach((p, idx) => {\n"
    "    const [cx, cy] = p.split(',');\n"
    "    const lblTime = hist[idx].timeStr || ('+' + fmtSec(hist[idx].tSec));\n"
    "    out += `<circle cx=\"${cx}\" cy=\"${cy}\" r=\"3\" fill=\"#0f766e\"><title>${hist[idx].v.toFixed(2)} В (${lblTime})</title></circle>`;\n"
    "  });\n"
    "\n"
    "  svg.innerHTML = out;\n"
    "}\n"
    "\n"
    "function renderTable(hist) {\n"
    "  const body = document.getElementById('histBody');\n"
    "  if (!hist || hist.length === 0) {\n"
    "    body.innerHTML = '<tr><td colspan=\"5\">Данных пока нет</td></tr>';\n"
    "    return;\n"
    "  }\n"
    "  const stepSec = 300;\n"
    "  const maxRows = 5;\n"
    "  const picked = [];\n"
    "  let lastPickedTSec = null;\n"
    "  for (let i = hist.length - 1; i >= 0 && picked.length < maxRows; i--) {\n"
    "    const m = hist[i];\n"
    "    if (lastPickedTSec === null || (lastPickedTSec - m.tSec) >= stepSec) {\n"
    "      picked.push(m);\n"
    "      lastPickedTSec = m.tSec;\n"
    "    }\n"
    "  }\n"
    "  const rows = picked.map((m, idx) => {\n"
    "    const displayTime = m.timeStr ? m.timeStr : ('+' + fmtSec(m.tSec) + ' (аптайм)');\n"
    "    return `<tr>` +\n"
    "      `<td>${idx + 1}</td>` +\n"
    "      `<td>${displayTime}</td>` +\n"
    "      `<td>${fmtSec(m.ageSec)} назад</td>` +\n"
    "      `<td><b>${m.v.toFixed(2)} В</b></td>` +\n"
    "      `<td>${m.pct}%</td>` +\n"
    "      `</tr>`;\n"
    "  });\n"
    "  body.innerHTML = rows.join('');\n"
    "}\n"
    "\n"
    "async function refreshData() {\n"
    "  try {\n"
    "    const res = await fetch('/api/data', { cache: 'no-store' });\n"
    "    if (!res.ok) return;\n"
    "    const d = await res.json();\n"
    "\n"
    "    if (d.deviceName) {\n"
    "      currentDeviceName = d.deviceName;\n"
    "      document.getElementById('deviceTitle').textContent = currentDeviceName;\n"
    "    }\n"
    "    if (d.historyLimit) {\n"
    "      currentHistoryLimit = d.historyLimit;\n"
    "    }\n"
    "    if (typeof d.vMinSoc === 'number') {\n"
    "      currentVMin = d.vMinSoc;\n"
    "    }\n"
    "    if (typeof d.vMaxSoc === 'number') {\n"
    "      currentVMax = d.vMaxSoc;\n"
    "    }\n"
    "    if (typeof d.tzIndex === 'number') {\n"
    "      currentTzIndex = d.tzIndex;\n"
    "    }\n"
    "    if (typeof d.wifiSsid === 'string') {\n"
    "      currentWifiSsid = d.wifiSsid;\n"
    "    }\n"
    "    if (typeof d.wifiPass === 'string') {\n"
    "      currentWifiPass = d.wifiPass;\n"
    "    }\n"
    "\n"
    "    populateTimezones(d.timezones, currentTzIndex);\n"
    "    if (!settingsDirty) {\n"
    "      syncInputsFromState();\n"
    "    }\n"
    "\n"
    "    document.getElementById('vNow').textContent = `${d.voltage.toFixed(2)} В`;\n"
    "    document.getElementById('adcNow').textContent = `ADC: ${d.rawAdc}`;\n"
    "    document.getElementById('pctNow').textContent = `${d.percent}%`;\n"
    "    document.getElementById('rangeSub').textContent = `Диапазон ${fmtVoltComma(currentVMin)} – ${fmtVoltComma(currentVMax)} В`;\n"
    "    document.getElementById('cntNow').textContent = `${d.history.length} / ${currentHistoryLimit}`;\n"
    "    document.getElementById('upNow').textContent = `Аптайм: ${fmtSec(d.uptimeSec)}`;\n"
    "\n"
    "    const heapKb = (d.freeHeap / 1024).toFixed(1);\n"
    "    document.getElementById('metaInfo').textContent =\n"
    "      `IP: ${d.ip} · Wi-Fi: ${d.wifiConnected ? (d.wifiSsid || 'подключён') : 'офлайн'} · ` +\n"
    "      `Свободно RAM: ${d.freeHeap} Б (${heapKb} КБ) · CPU: ${d.cpuLoad.toFixed(1)}% · ` +\n"
    "      `Uptime: ${fmtSec(d.uptimeSec)}`;\n"
    "\n"
    "    document.getElementById('clockStatus').textContent = d.timeSynced\n"
    "      ? `Время: ${d.currentTime}`\n"
    "      : 'Время: не синхронизировано (показывается время от старта)';\n"
    "\n"
    "    const alarmBox = document.getElementById('alarmBox');\n"
    "    if (d.lowAlarm) {\n"
    "      alarmBox.textContent = `ВНИМАНИЕ: Напряжение АКБ ниже ${d.alarmThreshold.toFixed(2)} В (текущее: ${d.voltage.toFixed(2)} В)!`;\n"
    "      alarmBox.classList.add('show');\n"
    "    } else {\n"
    "      alarmBox.classList.remove('show');\n"
    "    }\n"
    "\n"
    "    renderChart(d.history);\n"
    "    renderTable(d.history);\n"
    "  } catch (e) {\n"
    "    // В локальной сети при обрыве связи просто ждём следующий опрос\n"
    "  }\n"
    "}\n"
    "\n"
    "['deviceNameInput', 'historyLimitInput', 'vMinInput', 'vMaxInput', 'tzSelect', 'wifiSsidInput', 'wifiPassInput'].forEach(id => {\n"
    "  const el = document.getElementById(id);\n"
    "  if (el) {\n"
    "    el.addEventListener('input', () => { settingsDirty = true; });\n"
    "    el.addEventListener('change', () => { settingsDirty = true; });\n"
    "  }\n"
    "});\n"
    "\n"
    "refreshData();\n"
    "setInterval(refreshData, 10000);\n"
    "</script>\n"
    "</body>\n"
    "</html>\n";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/html; charset=utf-8", HTML_PAGE);
}

void handleApiData() {
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", buildDataJson());
}

void handleWifiScan() {
  Serial.println(F("[Wi-Fi] Запуск сканирования доступных сетей"));
  int n = WiFi.scanNetworks(false, true);
  String json = "{\"networks\":[";
  if (n > 0) {
    bool first = true;
    for (int i = 0; i < n; i++) {
      String ssid = WiFi.SSID(i);
      if (ssid.length() == 0) continue;
      if (!first) json += ",";
      first = false;
      bool isOpen = (WiFi.encryptionType(i) == ENC_TYPE_NONE);
      json += "{\"ssid\":\"" + escapeJson(ssid) + "\"" +
              ",\"rssi\":" + String(WiFi.RSSI(i)) +
              ",\"open\":" + String(isOpen ? "true" : "false") + "}";
    }
  }
  json += "]}";
  WiFi.scanDelete();
  Serial.printf("[Wi-Fi] Сканирование завершено, найдено %d сетей\n", n > 0 ? n : 0);

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", json);
}

void handleSaveSettings() {
  Serial.println(F("[EEPROM] Получен запрос /api/settings (сохранение всех настроек)"));
  if (server.hasArg("name")) {
    saveDeviceNameToEeprom(server.arg("name"));
  }
  if (server.hasArg("historyLimit")) {
    int requested = clampHistorySize(server.arg("historyLimit").toInt());
    if (allocateHistoryBuffer(requested)) {
      saveHistorySizeToEeprom(historyCapacity);
    }
  }
  if (server.hasArg("vMinSoc") && server.hasArg("vMaxSoc")) {
    float newMin = server.arg("vMinSoc").toFloat();
    float newMax = server.arg("vMaxSoc").toFloat();
    saveSocRangeToEeprom(newMin, newMax);
  }
  if (server.hasArg("tzIndex")) {
    int idx = server.arg("tzIndex").toInt();
    if (idx >= 0 && idx < TZ_COUNT) {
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
    String newPass = server.hasArg("wifiPass") ? server.arg("wifiPass") : wifiPass;
    bool wifiChanged = (newSsid != wifiSsid) || (newPass != wifiPass);
    saveWifiToEeprom(newSsid, newPass);
    if (wifiChanged && newSsid.length() > 0) {
      wifiReconnecting = true;
      connectWiFi(true);
    }
  }

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8",
              "{\"ok\":true,\"deviceName\":\"" + escapeJson(deviceName) +
              "\",\"historyLimit\":" + String(historyCapacity) +
              ",\"vMinSoc\":" + String(vMinSoc, 2) +
              ",\"vMaxSoc\":" + String(vMaxSoc, 2) +
              ",\"tzIndex\":" + String(currentTzIndex) +
              ",\"wifiSsid\":\"" + escapeJson(wifiSsid) + "\"" +
              ",\"wifiReconnecting\":" + String(wifiReconnecting ? "true" : "false") + "}");
}

void handleReboot() {
  Serial.println(F("[Система] Получен запрос /api/reboot, перезагрузка через 300 мс"));
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", "{\"ok\":true,\"rebooting\":true}");
  rebootPending = true;
  rebootAtMs = millis() + 300UL;
}

void setupWebServer() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/data", HTTP_GET, handleApiData);
  server.on("/api/wifi/scan", HTTP_GET, handleWifiScan);
  server.on("/api/settings", HTTP_POST, handleSaveSettings);
  server.on("/api/settings", HTTP_GET, handleSaveSettings);
  server.on("/api/reboot", HTTP_POST, handleReboot);
  server.begin();
  Serial.println(F("Локальный веб-сервер запущен на порту 80"));
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(F("=== Мониторинг АКБ на ESP8266 NodeMCU v0.0003a by R7KIN 2026 ==="));
  Serial.printf("[EEPROM] Инициализация области размером %d байт\n", EEPROM_SIZE);

  loadTimezoneFromEeprom();
  loadDeviceNameFromEeprom();
  loadHistorySizeFromEeprom();
  loadSocRangeFromEeprom();
  loadWifiFromEeprom();
  allocateHistoryBuffer(historyCapacity);

  WiFi.setSleepMode(WIFI_MODEM_SLEEP);
  connectWiFi(false);
  setupWebServer();

  int rawAdc = readAveragedAdc(32);
  float vBat = readBatteryVoltage();
  int soc    = estimateBatteryPercent(vBat);

  recordMeasurement(rawAdc, vBat, soc);
  printStatus(vBat, soc, rawAdc);
  sendToThingSpeak(vBat, soc);

  unsigned long nowMs = millis();
  lastSampleTime = nowMs;
  lastSendTime   = nowMs;
  cpuWinStartUs  = micros();
}

void loop() {
  unsigned long iterStartUs = micros();

  if (rebootPending && (long)(millis() - rebootAtMs) >= 0) {
    Serial.flush();
    ESP.restart();
  }

  server.handleClient();

  if (WiFi.status() == WL_CONNECTED) {
    WiFi.setSleepMode(WIFI_MODEM_SLEEP);
  }

  unsigned long nowMs = millis();

  if (nowMs - lastSampleTime >= SAMPLE_INTERVAL_MS) {
    lastSampleTime = nowMs;

    int rawAdc = readAveragedAdc(32);
    float vBat = readBatteryVoltage();
    int soc    = estimateBatteryPercent(vBat);

    recordMeasurement(rawAdc, vBat, soc);
    printStatus(vBat, soc, rawAdc);
  }

  if (nowMs - lastSendTime >= SEND_INTERVAL_MS) {
    lastSendTime = nowMs;
    sendToThingSpeak(lastVoltage, lastPercent);
  }

  unsigned long iterEndUs = micros();
  cpuActiveUs += (iterEndUs - iterStartUs);

  unsigned long winElapsedUs = iterEndUs - cpuWinStartUs;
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
