/*
  Test wiring:
  - DS1603L VCC -> ESP32 5V/VIN or suitable external sensor supply
  - DS1603L GND -> ESP32 GND
  - DS1603L TX  -> ESP32 GPIO4
  - DS1603L RX  -> not connected

  Required Arduino libraries:
  - ESP32 board support
  - PubSubClient
  - DS1603L by wvmarle

  Copy ../ibc_tank_monitor/secrets_example.h to this folder as secrets.h,
  or keep compiling from a folder where secrets.h already exists.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <esp_err.h>
#include <esp_sleep.h>
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <DS1603L.h>
#include <time.h>

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#if __has_include("secrets.h")
#include "secrets.h"
#else
#include "../ibc_tank_monitor/secrets_example.h"
#warning "Using secrets_example.h. Copy it to secrets.h and enter real WiFi/MQTT credentials."
#endif

// ------------------------- Serial logging -------------------------
// DEBUG_SERIAL = false: Produktivbetrieb ohne USB -> kein Serial.begin, alle Logs
// werden zu No-Ops (spart ~100 ms Wachzeit/Wake, UART bleibt aus). Diagnose laeuft
// ueber das MQTT-debug-Topic. Fuer Debugging am Kabel auf true setzen und neu flashen.
#define DEBUG_SERIAL false
#if DEBUG_SERIAL
#define LOG_BEGIN()    \
  do                   \
  {                    \
    Serial.begin(115200); \
    delay(50);         \
  } while (0)
#define LOG(...) Serial.print(__VA_ARGS__)
#define LOGLN(...) Serial.println(__VA_ARGS__)
#define LOGF(...) Serial.printf(__VA_ARGS__)
#define LOG_FLUSH() Serial.flush()
#else
#define LOG_BEGIN()
#define LOG(...)
#define LOGLN(...)
#define LOGF(...)
#define LOG_FLUSH()
#endif

// ------------------------- Hardware pins -------------------------
static constexpr int SENSOR_UART_RX_PIN = 4;
static constexpr int SENSOR_UART_TX_PIN = 17; // Not connected; kept for HardwareSerial setup.
static constexpr int BATTERY_ADC_PIN = 33;

// ------------------------- Timing -------------------------
static constexpr uint64_t SECONDS_TO_US = 1000000ULL;
static constexpr uint32_t WAKE_INTERVAL_SECONDS = 5UL * 60UL;
static constexpr uint32_t WATCHDOG_TIMEOUT_SECONDS = 30;
static constexpr uint32_t SENSOR_WARMUP_MS = 500; // Sensor ist dauerhaft versorgt -> kein langer Warmup noetig; Flush + Frame-Wait synchronisieren ein.
static constexpr uint32_t SENSOR_READ_TIMEOUT_MS = 6000;
static constexpr uint32_t SENSOR_SAMPLE_INTERVAL_MS = 120;
static constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 12000;
static constexpr uint32_t MQTT_CONNECT_TIMEOUT_MS = 5000;
static constexpr uint16_t MQTT_SOCKET_TIMEOUT_SECONDS = 2;
static constexpr uint32_t NTP_SYNC_TIMEOUT_MS = 3000; // Laeuft parallel zum MQTT-Connect; RTC behaelt Zeit ueber Deep Sleep, daher meist sofort fertig.
static constexpr uint32_t OTA_HTTP_TIMEOUT_MS = 8000;
static constexpr uint32_t MQTT_FLUSH_MS = 120;

// ------------------------- DS1603L UART -------------------------
static constexpr uint32_t DS1603_BAUD = 9600;
static constexpr uint8_t REQUIRED_VALID_SAMPLES = 3;
static constexpr uint8_t MAX_SAMPLES = 11;
static constexpr uint8_t SENSOR_STABLE_SAMPLE_TARGET = 3;
static constexpr uint16_t SENSOR_MIN_MM = 20;
static constexpr uint16_t SENSOR_MAX_MM = 2000;
static constexpr uint16_t SENSOR_INVALID_MM = 65535;
static constexpr uint16_t SENSOR_STABLE_WINDOW_MM = 5;
static constexpr uint8_t SENSOR_FRAME_MIN_BYTES = 4;
static constexpr uint32_t SENSOR_FIRST_FRAME_TIMEOUT_MS = 1000;
static constexpr uint16_t SENSOR_FLUSH_MAX_BYTES = 128;
static constexpr uint32_t SENSOR_FLUSH_TIMEOUT_MS = 100;
static constexpr bool SENSOR_SAMPLE_DEBUG = false;

// ------------------------- Tank calibration -------------------------
static constexpr float TANK_USABLE_HEIGHT_MM = 1000.0f;
static constexpr float TANK_USABLE_LITERS = 1000.0f;
static constexpr float SENSOR_OFFSET_MM = 0.0f;

// ------------------------- Battery calibration -------------------------
static constexpr float ADC_REFERENCE_VOLTAGE = 3.30f;
static constexpr float ADC_MAX_COUNTS = 4095.0f;
static constexpr float BATTERY_DIVIDER_R1_OHMS = 27000.0f;
static constexpr float BATTERY_DIVIDER_R2_OHMS = 100000.0f;
static constexpr float BATTERY_CALIBRATION_FACTOR = 1.00f; // Abgleich: 4,10 V real / 4,19 V gemessen.

// ------------------------- MQTT topics -------------------------
static constexpr const char *DEVICE_ID = "ibc_tank_monitor";
static constexpr const char *DEVICE_NAME = "IBC Tank Monitor";
static constexpr int FIRMWARE_VERSION = 6;
static constexpr const char *STATE_TOPIC = "home/ibc_tank/state";
static constexpr const char *DEBUG_TOPIC = "home/ibc_tank/debug";
static constexpr const char *DISCOVERY_PREFIX = "homeassistant";
static constexpr const char *NTP_SERVER = "pool.ntp.org";
static constexpr const char *NTP_SERVER_2 = "time.google.com";
static constexpr const char *NTP_SERVER_3 = "time.cloudflare.com";
static constexpr const char *BERLIN_TIMEZONE = "CET-1CEST,M3.5.0,M10.5.0/3";
static constexpr uint32_t HOME_ASSISTANT_EXPIRE_AFTER_SECONDS = WAKE_INTERVAL_SECONDS * 3;
static constexpr uint32_t DISCOVERY_PUBLISH_EVERY_WAKEUPS = 12;
static constexpr uint8_t DISCOVERY_ENTITY_COUNT = 16;
// Absichtlich alle Entitaeten in einem Wake publizieren -> Discovery ist sofort vollstaendig.
// Fuer Lastverteilung kleiner setzen (z. B. 6); die Resume-Logik in publishHomeAssistantDiscovery
// nimmt das ueber discoveryEntityIndex automatisch auf.
static constexpr uint8_t DISCOVERY_ENTITIES_PER_WAKE = DISCOVERY_ENTITY_COUNT;

// ------------------------- OTA update -------------------------
static constexpr bool OTA_ENABLED = true;
static constexpr uint32_t OTA_CHECK_EVERY_WAKEUPS = 12; // 12 * 5 minutes = hourly.
static constexpr const char *OTA_HOST = "192.168.99.3";
static constexpr uint16_t OTA_PORT = 8082;
static constexpr const char *OTA_BASE_PATH = "/Updates/TankSensor/";
static constexpr bool OTA_USE_MAC_FILENAME = true;
static constexpr const char *OTA_STATIC_FILENAME = "TankSensor";
static constexpr const char *OTA_FALLBACK_VERSION_FILENAME = "version.txt";
static constexpr const char *OTA_FALLBACK_FIRMWARE_FILENAME = "firmware.bin";

RTC_DATA_ATTR uint32_t bootCount = 0;
RTC_DATA_ATTR uint32_t consecutiveSensorErrors = 0;
RTC_DATA_ATTR int lastValidLevelMm = -1;
RTC_DATA_ATTR float lastValidPercent = NAN;
RTC_DATA_ATTR uint32_t otaWakeCounter = 0;
RTC_DATA_ATTR int otaLastRemoteVersion = 0;
RTC_DATA_ATTR int otaLastHttpCode = 0;
RTC_DATA_ATTR char otaLastResult[32] = "not_checked";
RTC_DATA_ATTR uint32_t discoveryWakeCounter = 0;
RTC_DATA_ATTR uint8_t discoveryEntityIndex = 0;

HardwareSerial SensorSerial(2);
DS1603L tankSensor(SensorSerial);
WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

struct TankMeasurement
{
  bool valid = false;
  uint16_t rawMm = 0;
  float levelMm = NAN;
  float percent = NAN;
  float liters = NAN;
  uint8_t sampleCount = 0;
  uint16_t lastSampleMm = 0;
  uint32_t readMs = 0;
  char error[48] = "not_measured";
};

void resetWatchdog()
{
  esp_task_wdt_reset();
}

void pauseWatchdogForOta()
{
  esp_task_wdt_delete(NULL);
}

void resumeWatchdogAfterOta()
{
  esp_task_wdt_add(NULL);
  resetWatchdog();
}

void enableWatchdog()
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t config;
  config.timeout_ms = WATCHDOG_TIMEOUT_SECONDS * 1000;
  config.idle_core_mask = (1 << portNUM_PROCESSORS) - 1;
  config.trigger_panic = true;
  const esp_err_t initResult = esp_task_wdt_init(&config);
  if (initResult == ESP_ERR_INVALID_STATE)
  {
    esp_task_wdt_reconfigure(&config);
  }
#else
  esp_task_wdt_init(WATCHDOG_TIMEOUT_SECONDS, true);
#endif
  esp_task_wdt_add(NULL);
}

void delayWithWatchdog(uint32_t delayMs)
{
  const uint32_t started = millis();
  while ((millis() - started) < delayMs)
  {
    delay(100);
    resetWatchdog();
  }
}

void flushSensorSerial()
{
  const uint32_t started = millis();
  uint16_t flushedBytes = 0;

  while (SensorSerial.available() > 0 &&
         flushedBytes < SENSOR_FLUSH_MAX_BYTES &&
         (millis() - started) < SENSOR_FLUSH_TIMEOUT_MS)
  {
    SensorSerial.read();
    flushedBytes++;
    if ((flushedBytes % 16) == 0)
    {
      resetWatchdog();
      delay(1);
    }
  }

  if (SENSOR_SAMPLE_DEBUG && flushedBytes > 0)
  {
    LOGF("DS1603L flushed startup bytes: %u\n", flushedBytes);
  }
}

bool waitForSensorFrameBytes()
{
  const uint32_t started = millis();
  while ((millis() - started) < SENSOR_FIRST_FRAME_TIMEOUT_MS)
  {
    if (SensorSerial.available() >= SENSOR_FRAME_MIN_BYTES)
    {
      if (SENSOR_SAMPLE_DEBUG)
      {
        LOGF("DS1603L first frame bytes available after %lu ms\n",
                      static_cast<unsigned long>(millis() - started));
      }
      return true;
    }

    delay(25);
    resetWatchdog();
  }

  if (SENSOR_SAMPLE_DEBUG)
  {
    LOGLN(F("DS1603L first frame wait timed out"));
  }
  return false;
}

float clampFloat(float value, float low, float high)
{
  if (value < low)
  {
    return low;
  }
  if (value > high)
  {
    return high;
  }
  return value;
}

void sortSamples(uint16_t *samples, uint8_t count)
{
  for (uint8_t i = 1; i < count; ++i)
  {
    const uint16_t key = samples[i];
    int8_t j = i - 1;
    while (j >= 0 && samples[j] > key)
    {
      samples[j + 1] = samples[j];
      --j;
    }
    samples[j + 1] = key;
  }
}

bool recentSamplesStable(const uint16_t *samples, uint8_t count)
{
  if (count < SENSOR_STABLE_SAMPLE_TARGET)
  {
    return false;
  }

  uint16_t low = samples[count - SENSOR_STABLE_SAMPLE_TARGET];
  uint16_t high = low;
  for (uint8_t i = count - SENSOR_STABLE_SAMPLE_TARGET + 1; i < count; ++i)
  {
    if (samples[i] < low)
    {
      low = samples[i];
    }
    if (samples[i] > high)
    {
      high = samples[i];
    }
  }

  return (high - low) <= SENSOR_STABLE_WINDOW_MM;
}

void trimString(String &value)
{
  value.trim();
  value.replace("\r", "");
  value.replace("\n", "");
}

void setOtaLastResult(const char *result)
{
  strlcpy(otaLastResult, result, sizeof(otaLastResult));
}

const char *resetReasonText(esp_reset_reason_t reason)
{
  switch (reason)
  {
  case ESP_RST_POWERON:
    return "power_on";
  case ESP_RST_EXT:
    return "external";
  case ESP_RST_SW:
    return "software";
  case ESP_RST_PANIC:
    return "panic";
  case ESP_RST_INT_WDT:
    return "interrupt_watchdog";
  case ESP_RST_TASK_WDT:
    return "task_watchdog";
  case ESP_RST_WDT:
    return "watchdog";
  case ESP_RST_DEEPSLEEP:
    return "deep_sleep";
  case ESP_RST_BROWNOUT:
    return "brownout";
  case ESP_RST_SDIO:
    return "sdio";
  default:
    return "unknown";
  }
}

const char *wakeReasonText(esp_sleep_wakeup_cause_t reason)
{
  switch (reason)
  {
  case ESP_SLEEP_WAKEUP_EXT0:
    return "ext0";
  case ESP_SLEEP_WAKEUP_EXT1:
    return "ext1";
  case ESP_SLEEP_WAKEUP_TIMER:
    return "timer";
  case ESP_SLEEP_WAKEUP_TOUCHPAD:
    return "touchpad";
  case ESP_SLEEP_WAKEUP_ULP:
    return "ulp";
#if defined(ESP_SLEEP_WAKEUP_GPIO)
  case ESP_SLEEP_WAKEUP_GPIO:
    return "gpio";
#endif
#if defined(ESP_SLEEP_WAKEUP_UART)
  case ESP_SLEEP_WAKEUP_UART:
    return "uart";
#endif
  case ESP_SLEEP_WAKEUP_UNDEFINED:
  default:
    return "undefined";
  }
}

void formatBerlinTimestamp(char *timestamp, size_t timestampSize, const struct tm &timeinfo)
{
  char compactTimestamp[32];
  strftime(compactTimestamp, sizeof(compactTimestamp), "%Y-%m-%dT%H:%M:%S%z", &timeinfo);

  const size_t length = strlen(compactTimestamp);
  if (length >= 5 && (compactTimestamp[length - 5] == '+' || compactTimestamp[length - 5] == '-') &&
      timestampSize >= length + 2)
  {
    snprintf(
        timestamp,
        timestampSize,
        "%.*s%c%c%c:%c%c",
        static_cast<int>(length - 5),
        compactTimestamp,
        compactTimestamp[length - 5],
        compactTimestamp[length - 4],
        compactTimestamp[length - 3],
        compactTimestamp[length - 2],
        compactTimestamp[length - 1]);
    return;
  }

  strlcpy(timestamp, compactTimestamp, timestampSize);
}

struct TankMeasurement readTankLevel()
{
  struct TankMeasurement result;
  uint16_t samples[MAX_SAMPLES] = {0};
  uint8_t sampleCount = 0;
  uint8_t startupInvalidCount = 0;
  bool sawValidSample = false;
  uint16_t lastSample = 0;
  const uint32_t sensorStarted = millis();

  SensorSerial.begin(DS1603_BAUD, SERIAL_8N1, SENSOR_UART_RX_PIN, SENSOR_UART_TX_PIN);
  tankSensor.begin();

  delayWithWatchdog(SENSOR_WARMUP_MS);
  flushSensorSerial();
  waitForSensorFrameBytes();

  const uint32_t started = millis();
  while ((millis() - started) < SENSOR_READ_TIMEOUT_MS && sampleCount < MAX_SAMPLES)
  {
    const uint16_t sample = tankSensor.readSensor();
    lastSample = sample;

    if (sample >= SENSOR_MIN_MM && sample <= SENSOR_MAX_MM)
    {
      if (!sawValidSample && startupInvalidCount > 0 && SENSOR_SAMPLE_DEBUG)
      {
        LOGF("DS1603L ignored startup invalid samples: %u\n", startupInvalidCount);
      }
      sawValidSample = true;
      samples[sampleCount++] = sample;

      if (SENSOR_SAMPLE_DEBUG)
      {
        LOG(F("DS1603L sample: "));
        LOG(sample);
        LOGLN(F(" mm"));
      }

      if (recentSamplesStable(samples, sampleCount))
      {
        if (SENSOR_SAMPLE_DEBUG)
        {
          LOGF("DS1603L stable after %u valid samples\n", sampleCount);
        }
        break;
      }
    }
    else if (sample == SENSOR_INVALID_MM)
    {
      if (!sawValidSample)
      {
        startupInvalidCount++;
      }
      else if (SENSOR_SAMPLE_DEBUG)
      {
        LOGLN(F("DS1603L sample ignored: no valid frame / timeout"));
      }
    }
    else if (SENSOR_SAMPLE_DEBUG)
    {
      LOGLN(F("DS1603L sample rejected by range check"));
    }

    delay(SENSOR_SAMPLE_INTERVAL_MS);
    resetWatchdog();
  }

  SensorSerial.end();
  result.sampleCount = sampleCount;
  result.lastSampleMm = lastSample;
  result.readMs = millis() - sensorStarted;

  if (sampleCount < REQUIRED_VALID_SAMPLES)
  {
    snprintf(result.error, sizeof(result.error), "sensor_samples_%u_last_%u", sampleCount, lastSample);
    consecutiveSensorErrors++;
    return result;
  }

  sortSamples(samples, sampleCount);
  const uint16_t medianRawMm = samples[sampleCount / 2];
  const float correctedLevelMm = static_cast<float>(medianRawMm) + SENSOR_OFFSET_MM;
  const float percent = clampFloat((correctedLevelMm / TANK_USABLE_HEIGHT_MM) * 100.0f, 0.0f, 100.0f);

  result.valid = true;
  result.rawMm = medianRawMm;
  result.levelMm = clampFloat(correctedLevelMm, 0.0f, TANK_USABLE_HEIGHT_MM);
  result.percent = percent;
  result.liters = (percent / 100.0f) * TANK_USABLE_LITERS;
  snprintf(result.error, sizeof(result.error), "none");

  consecutiveSensorErrors = 0;
  lastValidLevelMm = static_cast<int>(result.levelMm);
  lastValidPercent = result.percent;

  return result;
}

float readBatteryVoltage()
{
  analogReadResolution(12);
  analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);

  uint32_t total = 0;
  static constexpr uint8_t reads = 8;
  for (uint8_t i = 0; i < reads; ++i)
  {
    total += analogRead(BATTERY_ADC_PIN);
    delay(3);
  }

  const float adc = static_cast<float>(total) / reads;
  const float pinVoltage = (adc / ADC_MAX_COUNTS) * ADC_REFERENCE_VOLTAGE;
  const float dividerFactor = (BATTERY_DIVIDER_R1_OHMS + BATTERY_DIVIDER_R2_OHMS) / BATTERY_DIVIDER_R2_OHMS;
  return pinVoltage * dividerFactor * BATTERY_CALIBRATION_FACTOR;
}

bool connectWiFi()
{
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setSleep(false);

#if defined(WIFI_STATIC_LOCAL_IP) && defined(WIFI_STATIC_GATEWAY) && defined(WIFI_STATIC_SUBNET)
  IPAddress localIp;
  IPAddress gateway;
  IPAddress subnet;
  IPAddress dns1;
  IPAddress dns2;

  if (localIp.fromString(WIFI_STATIC_LOCAL_IP) &&
      gateway.fromString(WIFI_STATIC_GATEWAY) &&
      subnet.fromString(WIFI_STATIC_SUBNET))
  {
#if defined(WIFI_STATIC_DNS1)
    dns1.fromString(WIFI_STATIC_DNS1);
#else
    dns1 = gateway;
#endif
#if defined(WIFI_STATIC_DNS2)
    dns2.fromString(WIFI_STATIC_DNS2);
#else
    dns2 = dns1;
#endif
    WiFi.config(localIp, gateway, subnet, dns1, dns2);
  }
  else
  {
    LOGLN(F("WiFi static IP config invalid, using DHCP"));
  }
#endif

  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  const uint32_t started = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - started) < WIFI_CONNECT_TIMEOUT_MS)
  {
    delay(250);
    resetWatchdog();
  }

  return WiFi.status() == WL_CONNECTED;
}

// SNTP nicht-blockierend starten. Bewusst frueh aufrufen (direkt nach WiFi-Connect),
// damit DNS + NTP-Roundtrip parallel zum nachfolgenden MQTT-Connect laufen koennen.
void beginTimeSync()
{
  configTime(0, 0, NTP_SERVER, NTP_SERVER_2, NTP_SERVER_3);
}

// Wartet (bis NTP_SYNC_TIMEOUT_MS) auf gueltige Zeit und formatiert den Berlin-Zeitstempel.
// Sollte spaet (nach dem MQTT-Connect) aufgerufen werden; dann ist NTP meist schon fertig
// und diese Funktion kehrt sofort zurueck.
bool finishTimeSync(char *berlinTimestamp, size_t berlinTimestampSize)
{
  strlcpy(berlinTimestamp, "unsynced", berlinTimestampSize);

  const uint32_t started = millis();
  while ((millis() - started) < NTP_SYNC_TIMEOUT_MS)
  {
    const time_t now = time(nullptr);
    if (now > 1700000000)
    {
      setenv("TZ", BERLIN_TIMEZONE, 1);
      tzset();

      struct tm berlinTime;
      localtime_r(&now, &berlinTime);
      formatBerlinTimestamp(berlinTimestamp, berlinTimestampSize, berlinTime);

      setenv("TZ", "UTC0", 1);
      tzset();
      return true;
    }
    delay(250);
    resetWatchdog();
  }

  return false;
}

bool connectMqtt()
{
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  mqtt.setSocketTimeout(MQTT_SOCKET_TIMEOUT_SECONDS);
  if (!mqtt.setBufferSize(2048))
  {
    LOGLN(F("MQTT buffer resize failed"));
  }

  const uint32_t started = millis();
  while (!mqtt.connected() && (millis() - started) < MQTT_CONNECT_TIMEOUT_MS)
  {
    const bool connected = mqtt.connect(DEVICE_ID, MQTT_USER, MQTT_PASSWORD);

    if (connected)
    {
      return true;
    }

    delay(250);
    resetWatchdog();
  }

  return false;
}

bool shouldCheckOta()
{
  if (!OTA_ENABLED)
  {
    return false;
  }

  // Erster Boot nach Power-On / USB-Flash (RTC genullt) -> sofort pruefen.
  // Nach OTA-Selbstupdate via ESP.restart() bleibt bootCount erhalten (> 1),
  // daher keine sofortige Wiederholung und keine Update-Schleife.
  if (bootCount <= 1)
  {
    otaWakeCounter = 0;
    return true;
  }

  otaWakeCounter++;
  if (otaWakeCounter >= OTA_CHECK_EVERY_WAKEUPS)
  {
    otaWakeCounter = 0;
    return true;
  }

  return false;
}

String otaFilenameBase()
{
  if (!OTA_USE_MAC_FILENAME)
  {
    return String(OTA_STATIC_FILENAME);
  }

  String mac = WiFi.macAddress();
  mac.replace(":", "");
  mac.toUpperCase();
  return mac;
}

String otaPathForExtension(const char *extension)
{
  String path = String(OTA_BASE_PATH);
  path.concat(otaFilenameBase());
  path.concat(extension);
  return path;
}

String otaFallbackPath(const char *filename)
{
  String path = String(OTA_BASE_PATH);
  path.concat(filename);
  return path;
}

bool fetchFirmwareVersionFromPath(const String &versionPath, int &remoteVersion)
{
  HTTPClient http;
  WiFiClient otaClient;

  http.setConnectTimeout(OTA_HTTP_TIMEOUT_MS);
  http.setTimeout(OTA_HTTP_TIMEOUT_MS);

  LOG(F("OTA version path: "));
  LOGLN(versionPath);

  if (!http.begin(otaClient, OTA_HOST, OTA_PORT, versionPath))
  {
    LOGLN(F("OTA version check failed: invalid host/path"));
    return false;
  }

  const int statusCode = http.GET();
  if (statusCode != HTTP_CODE_OK)
  {
    otaLastHttpCode = statusCode;
    LOGF("OTA version check failed: HTTP %d\n", statusCode);
    http.end();
    otaClient.stop();
    delay(100);
    return false;
  }
  otaLastHttpCode = statusCode;

  String versionText = http.getString();
  http.end();
  otaClient.stop();
  delay(100);
  trimString(versionText);

  if (versionText.length() == 0)
  {
    LOGLN(F("OTA version check failed: empty version"));
    return false;
  }

  remoteVersion = versionText.toInt();
  if (remoteVersion <= 0)
  {
    LOG(F("OTA version check failed: invalid version text: "));
    LOGLN(versionText);
    return false;
  }

  return true;
}

bool fetchRemoteFirmwareVersion(int &remoteVersion, String &firmwarePath)
{
  const String primaryVersionPath = otaPathForExtension(".version");
  if (fetchFirmwareVersionFromPath(primaryVersionPath, remoteVersion))
  {
    firmwarePath = otaPathForExtension(".bin");
    return true;
  }

  const String fallbackVersionPath = otaFallbackPath(OTA_FALLBACK_VERSION_FILENAME);
  if (fetchFirmwareVersionFromPath(fallbackVersionPath, remoteVersion))
  {
    firmwarePath = otaFallbackPath(OTA_FALLBACK_FIRMWARE_FILENAME);
    return true;
  }

  return false;
}

// Entscheidet, ob ein OTA-Update vorliegt. Setzt ota_last_result entsprechend
// ("skipped"/"version_check_failed"/"current"/"updating") und liefert true, wenn
// ein neueres Firmware-Image heruntergeladen werden soll. Macht selbst noch KEINEN
// Download, damit der Aufrufer vorher den Status "updating" veroeffentlichen kann.
bool prepareOtaUpdate(String &firmwarePath)
{
  if (!shouldCheckOta())
  {
    setOtaLastResult("skipped");
    LOGLN(F("OTA check skipped this wake cycle"));
    return false;
  }

  LOGF("OTA current version: %d\n", FIRMWARE_VERSION);
  LOGF("OTA server: http://%s:%u%s\n", OTA_HOST, OTA_PORT, OTA_BASE_PATH);
  LOG(F("OTA filename base: "));
  LOGLN(otaFilenameBase());

  int remoteVersion = 0;
  if (!fetchRemoteFirmwareVersion(remoteVersion, firmwarePath))
  {
    setOtaLastResult("version_check_failed");
    LOGLN(F("OTA version check failed on all configured paths"));
    return false;
  }
  otaLastRemoteVersion = remoteVersion;

  LOGF("OTA remote version: %d\n", remoteVersion);

  if (remoteVersion <= FIRMWARE_VERSION)
  {
    setOtaLastResult("current");
    LOGLN(F("OTA firmware already current"));
    delay(250);
    resetWatchdog();
    return false;
  }

  setOtaLastResult("updating");
  LOG(F("OTA update available, will download path: "));
  LOGLN(firmwarePath);
  return true;
}

// Fuehrt den eigentlichen Firmware-Download durch. Sollte erst aufgerufen werden,
// nachdem der Status "updating" via MQTT veroeffentlicht wurde.
void performOtaDownload(const String &firmwarePath)
{
  WiFiClient updateClient;
  updateClient.setTimeout(OTA_HTTP_TIMEOUT_MS / 1000); // Sekunden; bricht haengenden Download ab (WDT ist hier pausiert).
  httpUpdate.rebootOnUpdate(false);
  httpUpdate.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);

  LOGLN(F("OTA pausing task watchdog during firmware download"));
  pauseWatchdogForOta();
  const t_httpUpdate_return result = httpUpdate.update(updateClient, OTA_HOST, OTA_PORT, firmwarePath);
  resumeWatchdogAfterOta();

  switch (result)
  {
  case HTTP_UPDATE_FAILED:
    setOtaLastResult("failed");
    LOGF("OTA update failed, error %d: %s\n",
                  httpUpdate.getLastError(),
                  httpUpdate.getLastErrorString().c_str());
    break;
  case HTTP_UPDATE_NO_UPDATES:
    setOtaLastResult("no_updates");
    LOGLN(F("OTA no update reported by server"));
    break;
  case HTTP_UPDATE_OK:
    setOtaLastResult("ok");
    LOGLN(F("OTA update ok, restarting now"));
    LOG_FLUSH();
    delay(250);
    ESP.restart();
    break;
  }
}

void publishDiscoveryEntity(const char *objectId, const char *name, const char *stateClass,
                            const char *deviceClass, const char *unit, const char *valueTemplate,
                            int8_t suggestedDisplayPrecision = -1)
{
  char topic[160];
  char payload[768];
  snprintf(topic, sizeof(topic), "%s/sensor/%s/%s/config", DISCOVERY_PREFIX, DEVICE_ID, objectId);

  snprintf(
      payload,
      sizeof(payload),
      "{\"name\":\"%s\",\"unique_id\":\"%s_%s\",\"state_topic\":\"%s\","
      "\"value_template\":\"%s\","
      "\"expire_after\":%lu,"
      "\"device\":{\"identifiers\":[\"%s\"],"
      "\"name\":\"%s\",\"manufacturer\":\"DIY\",\"model\":\"ESP32 DS1603L IBC Monitor\"}",
      name,
      DEVICE_ID,
      objectId,
      STATE_TOPIC,
      valueTemplate,
      static_cast<unsigned long>(HOME_ASSISTANT_EXPIRE_AFTER_SECONDS),
      DEVICE_ID,
      DEVICE_NAME);

  if (stateClass && stateClass[0] != '\0')
  {
    strlcat(payload, ",\"state_class\":\"", sizeof(payload));
    strlcat(payload, stateClass, sizeof(payload));
    strlcat(payload, "\"", sizeof(payload));
  }
  if (deviceClass && deviceClass[0] != '\0')
  {
    strlcat(payload, ",\"device_class\":\"", sizeof(payload));
    strlcat(payload, deviceClass, sizeof(payload));
    strlcat(payload, "\"", sizeof(payload));
  }
  if (unit && unit[0] != '\0')
  {
    strlcat(payload, ",\"unit_of_measurement\":\"", sizeof(payload));
    strlcat(payload, unit, sizeof(payload));
    strlcat(payload, "\"", sizeof(payload));
  }
  if (suggestedDisplayPrecision >= 0)
  {
    char precisionPayload[40];
    snprintf(precisionPayload, sizeof(precisionPayload), ",\"suggested_display_precision\":%d", suggestedDisplayPrecision);
    strlcat(payload, precisionPayload, sizeof(payload));
  }
  strlcat(payload, "}", sizeof(payload));

  const bool published = mqtt.publish(topic, payload, true);
  if (!published)
  {
    LOG(F("MQTT discovery publish failed: "));
    LOGLN(topic);
  }
  mqtt.loop();
  resetWatchdog();
}

void publishBinaryDiscoveryEntity()
{
  char topic[168];
  char payload[768];
  snprintf(topic, sizeof(topic), "%s/binary_sensor/%s/valid/config", DISCOVERY_PREFIX, DEVICE_ID);
  snprintf(
      payload,
      sizeof(payload),
      "{\"name\":\"IBC Measurement Valid\",\"unique_id\":\"%s_valid\","
      "\"state_topic\":\"%s\","
      "\"value_template\":\"{{ 'ON' if value_json.valid else 'OFF' }}\","
      "\"payload_on\":\"ON\",\"payload_off\":\"OFF\",\"expire_after\":%lu,"
      "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\","
      "\"manufacturer\":\"DIY\",\"model\":\"ESP32 DS1603L IBC Monitor\"}}",
      DEVICE_ID,
      STATE_TOPIC,
      static_cast<unsigned long>(HOME_ASSISTANT_EXPIRE_AFTER_SECONDS),
      DEVICE_ID,
      DEVICE_NAME);
  const bool published = mqtt.publish(topic, payload, true);
  if (!published)
  {
    LOG(F("MQTT discovery publish failed: "));
    LOGLN(topic);
  }
  mqtt.loop();
  resetWatchdog();
}

bool shouldPublishDiscovery()
{
  if (discoveryEntityIndex < DISCOVERY_ENTITY_COUNT)
  {
    return true;
  }

  discoveryWakeCounter++;
  if (discoveryWakeCounter >= DISCOVERY_PUBLISH_EVERY_WAKEUPS)
  {
    discoveryWakeCounter = 0;
    discoveryEntityIndex = 0;
    return true;
  }

  return false;
}

void publishDiscoveryEntityByIndex(uint8_t index)
{
  switch (index)
  {
  case 0:
    publishDiscoveryEntity("level_percent", "IBC Fill Level", "measurement", "", "%", "{{ value_json.level_percent }}");
    break;
  case 1:
    publishDiscoveryEntity("level_mm", "IBC Water Height", "measurement", "distance", "mm", "{{ value_json.level_mm }}");
    break;
  case 2:
    publishDiscoveryEntity("raw_mm", "IBC Raw Sensor", "measurement", "distance", "mm", "{{ value_json.raw_mm }}");
    break;
  case 3:
    publishDiscoveryEntity("liters", "IBC Volume", "measurement", "volume", "L", "{{ value_json.liters }}");
    break;
  case 4:
    publishDiscoveryEntity("battery", "IBC Battery", "measurement", "voltage", "V", "{{ value_json.battery_v }}", 2);
    break;
  case 5:
    publishDiscoveryEntity("wifi_rssi", "IBC WiFi RSSI", "measurement", "signal_strength", "dBm", "{{ value_json.rssi }}");
    break;
  case 6:
    publishDiscoveryEntity("sensor_errors", "IBC Consecutive Sensor Errors", "total", "", "", "{{ value_json.sensor_errors }}");
    break;
  case 7:
    publishDiscoveryEntity("firmware_version", "IBC Firmware Version", "", "", "", "{{ value_json.firmware_version }}");
    break;
  case 8:
    publishDiscoveryEntity("awake_ms", "IBC Awake Time", "measurement", "", "ms", "{{ value_json.awake_ms }}");
    break;
  case 9:
    publishDiscoveryEntity("sensor_read_ms", "IBC Sensor Read Time", "measurement", "", "ms", "{{ value_json.sensor_read_ms }}");
    break;
  case 10:
    publishDiscoveryEntity("wifi_connect_ms", "IBC WiFi Connect Time", "measurement", "", "ms", "{{ value_json.wifi_connect_ms }}");
    break;
  case 11:
    publishDiscoveryEntity("mqtt_connect_ms", "IBC MQTT Connect Time", "measurement", "", "ms", "{{ value_json.mqtt_connect_ms }}");
    break;
  case 12:
    publishDiscoveryEntity("sample_count", "IBC Valid Sample Count", "measurement", "", "", "{{ value_json.sample_count }}");
    break;
  case 13:
    publishDiscoveryEntity("ota_last_result", "IBC OTA Last Result", "", "", "", "{{ value_json.ota_last_result }}");
    break;
  case 14:
    publishDiscoveryEntity("timestamp_berlin", "IBC Timestamp Berlin", "", "timestamp", "", "{{ value_json.timestamp_berlin }}");
    break;
  case 15:
    publishBinaryDiscoveryEntity();
    break;
  default:
    break;
  }
}

void publishHomeAssistantDiscovery()
{
  uint8_t publishedThisWake = 0;
  while (discoveryEntityIndex < DISCOVERY_ENTITY_COUNT && publishedThisWake < DISCOVERY_ENTITIES_PER_WAKE)
  {
    LOGF("Publishing Home Assistant discovery entity %u/%u\n",
                  discoveryEntityIndex + 1,
                  DISCOVERY_ENTITY_COUNT);
    publishDiscoveryEntityByIndex(discoveryEntityIndex);
    discoveryEntityIndex++;
    publishedThisWake++;
    mqtt.loop();
    delay(100);
    resetWatchdog();
  }

  if (discoveryEntityIndex >= DISCOVERY_ENTITY_COUNT)
  {
    discoveryWakeCounter = 0;
    LOGLN(F("Home Assistant discovery complete"));
  }
}

bool publishState(const struct TankMeasurement &measurement, float batteryVoltage, int32_t rssi,
                  const char *berlinTimestamp, bool timeSynced,
                  uint32_t awakeMs, uint32_t wifiConnectMs, uint32_t mqttConnectMs,
                  const char *resetReason, const char *wakeReason)
{
  char payload[1536];
  const char *valid = measurement.valid ? "true" : "false";
  const char *synced = timeSynced ? "true" : "false";

  if (measurement.valid)
  {
    const int written = snprintf(
        payload,
        sizeof(payload),
        "{\"valid\":%s,\"raw_mm\":%u,\"level_mm\":%.0f,\"level_percent\":%.1f,"
        "\"liters\":%.0f,\"battery_v\":%.2f,\"rssi\":%ld,\"sensor_errors\":%lu,"
        "\"sample_count\":%u,\"last_sample_mm\":%u,\"sensor_read_ms\":%lu,"
        "\"awake_ms\":%lu,\"wifi_connect_ms\":%lu,\"mqtt_connect_ms\":%lu,"
        "\"reset_reason\":\"%s\",\"wake_reason\":\"%s\","
        "\"ota_last_result\":\"%s\",\"ota_remote_version\":%d,\"ota_http_code\":%d,"
        "\"last_valid_level_mm\":%d,\"last_valid_percent\":%.1f,"
        "\"timestamp_berlin\":\"%s\","
        "\"time_synced\":%s,\"firmware_version\":%d,\"error\":\"%s\",\"boot\":%lu}",
        valid,
        measurement.rawMm,
        measurement.levelMm,
        measurement.percent,
        measurement.liters,
        batteryVoltage,
        static_cast<long>(rssi),
        static_cast<unsigned long>(consecutiveSensorErrors),
        measurement.sampleCount,
        measurement.lastSampleMm,
        static_cast<unsigned long>(measurement.readMs),
        static_cast<unsigned long>(awakeMs),
        static_cast<unsigned long>(wifiConnectMs),
        static_cast<unsigned long>(mqttConnectMs),
        resetReason,
        wakeReason,
        otaLastResult,
        otaLastRemoteVersion,
        otaLastHttpCode,
        lastValidLevelMm,
        lastValidPercent,
        berlinTimestamp,
        synced,
        FIRMWARE_VERSION,
        measurement.error,
        static_cast<unsigned long>(bootCount));
    if (written < 0 || written >= static_cast<int>(sizeof(payload)))
    {
      LOGLN(F("MQTT state payload truncated"));
      return false;
    }
  }
  else
  {
    char levelMmValue[16] = "null";
    char percentValue[16] = "null";
    char litersValue[16] = "null";

    if (lastValidLevelMm >= 0 && !isnan(lastValidPercent))
    {
      snprintf(levelMmValue, sizeof(levelMmValue), "%d", lastValidLevelMm);
      snprintf(percentValue, sizeof(percentValue), "%.1f", lastValidPercent);
      snprintf(litersValue, sizeof(litersValue), "%.0f", (lastValidPercent / 100.0f) * TANK_USABLE_LITERS);
    }

    const int written = snprintf(
        payload,
        sizeof(payload),
        "{\"valid\":%s,\"raw_mm\":null,\"level_mm\":%s,\"level_percent\":%s,"
        "\"liters\":%s,\"battery_v\":%.2f,\"rssi\":%ld,\"sensor_errors\":%lu,"
        "\"sample_count\":%u,\"last_sample_mm\":%u,\"sensor_read_ms\":%lu,"
        "\"awake_ms\":%lu,\"wifi_connect_ms\":%lu,\"mqtt_connect_ms\":%lu,"
        "\"reset_reason\":\"%s\",\"wake_reason\":\"%s\","
        "\"ota_last_result\":\"%s\",\"ota_remote_version\":%d,\"ota_http_code\":%d,"
        "\"last_valid_level_mm\":%d,\"last_valid_percent\":%.1f,"
        "\"timestamp_berlin\":\"%s\","
        "\"time_synced\":%s,\"firmware_version\":%d,\"error\":\"%s\",\"boot\":%lu}",
        valid,
        levelMmValue,
        percentValue,
        litersValue,
        batteryVoltage,
        static_cast<long>(rssi),
        static_cast<unsigned long>(consecutiveSensorErrors),
        measurement.sampleCount,
        measurement.lastSampleMm,
        static_cast<unsigned long>(measurement.readMs),
        static_cast<unsigned long>(awakeMs),
        static_cast<unsigned long>(wifiConnectMs),
        static_cast<unsigned long>(mqttConnectMs),
        resetReason,
        wakeReason,
        otaLastResult,
        otaLastRemoteVersion,
        otaLastHttpCode,
        lastValidLevelMm,
        lastValidPercent,
        berlinTimestamp,
        synced,
        FIRMWARE_VERSION,
        measurement.error,
        static_cast<unsigned long>(bootCount));
    if (written < 0 || written >= static_cast<int>(sizeof(payload)))
    {
      LOGLN(F("MQTT state payload truncated"));
      return false;
    }
  }

  const bool published = mqtt.publish(STATE_TOPIC, payload, true);
  if (!published)
  {
    LOGLN(F("MQTT state publish failed"));
    return false;
  }
  mqtt.loop();
  delay(MQTT_FLUSH_MS);
  resetWatchdog();
  return true;
}

bool publishDebugStatus(const struct TankMeasurement &measurement, float batteryVoltage, int32_t rssi,
                        const char *berlinTimestamp, bool timeSynced,
                        bool statePublished, bool discoveryAttempted,
                        uint32_t awakeMs, uint32_t wifiConnectMs, uint32_t mqttConnectMs,
                        const char *resetReason, const char *wakeReason)
{
  if (!mqtt.connected())
  {
    return false;
  }

  char payload[768];
  const int written = snprintf(
      payload,
      sizeof(payload),
      "{\"boot\":%lu,\"firmware_version\":%d,"
      "\"sensor_valid\":%s,\"error\":\"%s\",\"sample_count\":%u,\"last_sample_mm\":%u,"
      "\"sensor_errors\":%lu,\"wifi_connected\":true,\"mqtt_connected\":true,"
      "\"state_publish\":%s,\"discovery_attempted\":%s,"
      "\"ota_last_result\":\"%s\",\"ota_remote_version\":%d,\"ota_http_code\":%d,"
      "\"reset_reason\":\"%s\",\"wake_reason\":\"%s\","
      "\"rssi\":%ld,\"battery_v\":%.2f,"
      "\"awake_ms\":%lu,\"wifi_connect_ms\":%lu,\"mqtt_connect_ms\":%lu,"
      "\"free_heap\":%lu,\"timestamp_berlin\":\"%s\",\"time_synced\":%s}",
      static_cast<unsigned long>(bootCount),
      FIRMWARE_VERSION,
      measurement.valid ? "true" : "false",
      measurement.error,
      measurement.sampleCount,
      measurement.lastSampleMm,
      static_cast<unsigned long>(consecutiveSensorErrors),
      statePublished ? "true" : "false",
      discoveryAttempted ? "true" : "false",
      otaLastResult,
      otaLastRemoteVersion,
      otaLastHttpCode,
      resetReason,
      wakeReason,
      static_cast<long>(rssi),
      batteryVoltage,
      static_cast<unsigned long>(awakeMs),
      static_cast<unsigned long>(wifiConnectMs),
      static_cast<unsigned long>(mqttConnectMs),
      static_cast<unsigned long>(ESP.getFreeHeap()),
      berlinTimestamp,
      timeSynced ? "true" : "false");

  if (written < 0 || written >= static_cast<int>(sizeof(payload)))
  {
    LOGLN(F("MQTT debug payload truncated"));
    return false;
  }

  const bool published = mqtt.publish(DEBUG_TOPIC, payload, true);
  if (!published)
  {
    LOGLN(F("MQTT debug publish failed"));
    return false;
  }

  mqtt.loop();
  delay(MQTT_FLUSH_MS);
  resetWatchdog();
  return true;
}

void shutdownNetwork()
{
  if (mqtt.connected())
  {
    mqtt.loop();
    delay(30);
    mqtt.disconnect();
    delay(30);
  }

  for (uint8_t i = 0; i < 2; ++i)
  {
    mqtt.loop();
    delay(30);
  }

  WiFi.disconnect(false);
  delay(30);
  WiFi.mode(WIFI_OFF);
  delay(30);
}

void goToSleep()
{
  esp_task_wdt_delete(NULL);
  shutdownNetwork();
  LOG_FLUSH();
  esp_sleep_enable_timer_wakeup(WAKE_INTERVAL_SECONDS * SECONDS_TO_US);
  esp_deep_sleep_start();
}

void setup()
{
  const uint32_t wakeStarted = millis();
  const char *resetReason = resetReasonText(esp_reset_reason());
  const char *wakeReason = wakeReasonText(esp_sleep_get_wakeup_cause());

  setCpuFrequencyMhz(80);
  LOG_BEGIN();

  pinMode(BATTERY_ADC_PIN, INPUT);

  enableWatchdog();
  bootCount++;
  if (discoveryEntityIndex > DISCOVERY_ENTITY_COUNT)
  {
    discoveryEntityIndex = 0;
  }

  LOGLN();
  LOGLN(F("IBC tank monitor active firmware waking"));
  LOGF("Boot: %lu\n", static_cast<unsigned long>(bootCount));
  LOGF("Firmware version: %d\n", FIRMWARE_VERSION);
  LOGF("Reset reason: %s\n", resetReason);
  LOGF("Wake reason: %s\n", wakeReason);
  LOGF("DS1603L UART RX pin: GPIO%d\n", SENSOR_UART_RX_PIN);
  LOGLN(F("Sensor power switch: disabled; sensor must be powered directly"));

  const struct TankMeasurement measurement = readTankLevel();
  const float batteryVoltage = readBatteryVoltage();

  LOGF("Sensor valid: %s, raw: %u mm, level: %.0f mm, percent: %.1f, liters: %.0f, error: %s\n",
                measurement.valid ? "true" : "false",
                measurement.rawMm,
                measurement.levelMm,
                measurement.percent,
                measurement.liters,
                measurement.error);
  LOGF("Sensor diagnostics: valid samples: %u, last sample: %u mm, read time: %lu ms\n",
                measurement.sampleCount,
                measurement.lastSampleMm,
                static_cast<unsigned long>(measurement.readMs));
  LOGF("Battery: %.2f V\n", batteryVoltage);

  const uint32_t wifiConnectStarted = millis();
  const bool wifiConnected = connectWiFi();
  const uint32_t wifiConnectMs = millis() - wifiConnectStarted;

  if (wifiConnected)
  {
    const int32_t rssi = WiFi.RSSI();
    char berlinTimestamp[32];

    beginTimeSync(); // SNTP sofort starten; laeuft parallel zum folgenden MQTT-Connect.

    LOGF("WiFi connected, RSSI: %ld dBm\n", static_cast<long>(rssi));
    LOG(F("ESP IP: "));
    LOGLN(WiFi.localIP());
    LOGF("WiFi connect time: %lu ms\n", static_cast<unsigned long>(wifiConnectMs));

    const uint32_t mqttConnectStarted = millis();
    const bool mqttConnected = connectMqtt();
    const uint32_t mqttConnectMs = millis() - mqttConnectStarted;

    if (mqttConnected)
    {
      const bool timeSynced = finishTimeSync(berlinTimestamp, sizeof(berlinTimestamp));
      LOGF("Timestamp Berlin: %s (%s)\n", berlinTimestamp, timeSynced ? "NTP synced" : "not synced");

      const uint32_t awakeMs = millis() - wakeStarted;
      LOGLN(F("MQTT connected"));
      LOGF("MQTT connect time: %lu ms\n", static_cast<unsigned long>(mqttConnectMs));
      LOGF("Awake time before publish: %lu ms\n", static_cast<unsigned long>(awakeMs));

      const bool statePublished = publishState(measurement, batteryVoltage, rssi, berlinTimestamp, timeSynced,
                                               awakeMs, wifiConnectMs, mqttConnectMs, resetReason, wakeReason);
      LOGF("MQTT state publish: %s\n", statePublished ? "ok" : "failed");

      bool discoveryAttempted = false;
      if (shouldPublishDiscovery())
      {
        discoveryAttempted = true;
        LOGLN(F("Publishing Home Assistant discovery"));
        publishHomeAssistantDiscovery();
      }
      else
      {
        LOGLN(F("Home Assistant discovery skipped this wake cycle"));
      }

      String otaFirmwarePath;
      const bool otaPending = prepareOtaUpdate(otaFirmwarePath);
      if (otaPending)
      {
        // Vor dem (langen) Download den Status veroeffentlichen, damit HA "updating" sieht.
        publishState(measurement, batteryVoltage, rssi, berlinTimestamp, timeSynced,
                     millis() - wakeStarted, wifiConnectMs, mqttConnectMs, resetReason, wakeReason);
        LOGLN(F("OTA status 'updating' published"));
      }

      const bool debugPublished = publishDebugStatus(measurement, batteryVoltage, rssi, berlinTimestamp, timeSynced,
                                                     statePublished, discoveryAttempted,
                                                     millis() - wakeStarted, wifiConnectMs, mqttConnectMs,
                                                     resetReason, wakeReason);
      LOGF("MQTT debug publish: %s\n", debugPublished ? "ok" : "failed");

      if (otaPending)
      {
        performOtaDownload(otaFirmwarePath);
      }
    }
    else
    {
      LOGF("MQTT connection failed after %lu ms, state %d\n",
                    static_cast<unsigned long>(mqttConnectMs),
                    mqtt.state());
    }
  }
  else
  {
    LOGF("WiFi connection failed after %lu ms\n", static_cast<unsigned long>(wifiConnectMs));
  }

  resetWatchdog();
  LOGF("Sleeping for %lu seconds\n", static_cast<unsigned long>(WAKE_INTERVAL_SECONDS));
  goToSleep();
}

void loop()
{
}
