#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <PubSubClient.h>
#ifdef ENV_USE_SHT31
#include <Adafruit_SHT31.h>
#else
#include <Adafruit_SHT4x.h>
#endif
#include <Adafruit_NeoPixel.h>
#include <Adafruit_PM25AQI.h>
#include <Adafruit_LPS2X.h>
#include <Adafruit_AS7341.h>
#include <esp_system.h>
#include <stdarg.h>
#include <time.h>

#ifdef ENV_CONFIG_HEADER
#include ENV_CONFIG_HEADER
#else
#include "config.h"
#endif

namespace {
#ifdef ENV_USE_SHT31
Adafruit_SHT31 sht;
constexpr char kTempHumidityTag[] = "sht31";
constexpr char kTempHumidityModel[] = "SHT31";
#else
Adafruit_SHT4x sht;
constexpr char kTempHumidityTag[] = "sht4x";
constexpr char kTempHumidityModel[] = "SHT45";
#endif
Adafruit_PM25AQI pm25;
Adafruit_LPS25 lps25;
Adafruit_AS7341 as7341;
WiFiClient wifi_client;
WiFiClientSecure wifi_client_secure;
PubSubClient mqtt_client(wifi_client);
Adafruit_NeoPixel status_pixel(NEOPIXEL_NUM, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
bool sensor_ready = false;
uint8_t sensor_read_failures = 0;
bool pm_ready = false;
uint8_t pm_read_failures = 0;
bool lps_ready = false;
bool as7341_ready = false;
unsigned long last_sensor_attempt_ms = 0;
const unsigned long sensor_retry_ms = 5000;
unsigned long last_pm_attempt_ms = 0;
const unsigned long pm_retry_ms = 5000;
unsigned long last_lps_attempt_ms = 0;
const unsigned long lps_retry_ms = 5000;
unsigned long last_as7341_attempt_ms = 0;
const unsigned long as7341_retry_ms = 5000;
unsigned long last_flicker_sample_ms = 0;
const unsigned long flicker_measurement_interval_ms = 15000;
unsigned long last_as7341_spectral_sample_ms = 0;
const unsigned long as7341_spectral_sample_interval_ms = 2000;
bool as7341_has_spectral_cache = false;
uint16_t flicker_hz_cache = 0;
bool flicker_valid_cache = false;
bool flicker_has_measurement = false;
unsigned long flicker_measured_ms = 0;
unsigned long both_ready_since_ms = 0;
unsigned long last_heartbeat_update_ms = 0;
uint8_t last_heartbeat_brightness = 0;

enum class LedMode {
  Boot,
  Mqtt,
  Sensor,
  Heartbeat,
};

LedMode led_mode = LedMode::Boot;
LedMode last_led_mode = LedMode::Boot;

constexpr const char kPm25Tag[] = "pmsa003i";
constexpr const char kLps25Tag[] = "lps25";
constexpr const char kAs7341Tag[] = "as7341";
constexpr const char kStatusTag[] = "status";
constexpr size_t kMqttBufferSize = 1024;

struct As7341Channel {
  as7341_color_channel_t channel;
  const char *suffix;
};

const As7341Channel kAs7341Channels[] = {
    {AS7341_CHANNEL_415nm_F1, "f1_415nm_counts"},
    {AS7341_CHANNEL_445nm_F2, "f2_445nm_counts"},
    {AS7341_CHANNEL_480nm_F3, "f3_480nm_counts"},
    {AS7341_CHANNEL_515nm_F4, "f4_515nm_counts"},
    {AS7341_CHANNEL_555nm_F5, "f5_555nm_counts"},
    {AS7341_CHANNEL_590nm_F6, "f6_590nm_counts"},
    {AS7341_CHANNEL_630nm_F7, "f7_630nm_counts"},
    {AS7341_CHANNEL_680nm_F8, "f8_680nm_counts"},
    {AS7341_CHANNEL_CLEAR, "clear_counts"},
    {AS7341_CHANNEL_NIR, "nir_counts"},
};
constexpr size_t kAs7341ChannelCount =
    sizeof(kAs7341Channels) / sizeof(kAs7341Channels[0]);
uint16_t as7341_channel_cache[kAs7341ChannelCount] = {0};

unsigned long last_publish_ms = 0;
const unsigned long publish_interval_ms =
    static_cast<unsigned long>(PUBLISH_INTERVAL * 1000.0f);
unsigned long last_sensor_status_publish_ms = 0;
const unsigned long sensor_status_publish_interval_ms = 15UL * 60UL * 1000UL;
bool sensor_status_dirty = true;
unsigned long next_wifi_attempt_ms = 0;
unsigned long next_mqtt_attempt_ms = 0;
unsigned long network_failure_since_ms = 0;
uint8_t wifi_attempts = 0;
uint8_t mqtt_attempts = 0;
uint32_t wifi_reconnects = 0;
uint32_t mqtt_reconnects = 0;
bool tls_configuration_error_logged = false;
bool mqtt_was_connected = false;
bool wifi_scan_requested = false;
bool wifi_scan_in_progress = false;

constexpr unsigned long kInitialReconnectDelayMs = 1000;
constexpr unsigned long kMaximumReconnectDelayMs = 60000;
constexpr unsigned long kNetworkRecoveryRestartMs = 30UL * 60UL * 1000UL;
constexpr uint16_t kMqttSocketTimeoutSeconds = 3;
constexpr uint16_t kI2cTimeoutMs = 100;
constexpr time_t kMinimumValidEpoch = 1704067200;  // 2024-01-01T00:00:00Z

String topic_temp_humidity;
String topic_pm25;
String topic_lps25;
String topic_as7341;
String topic_status;
String topic_sensor_info;
String topic_availability;

void log_message(const char *format, ...) {
  char message[192];
  va_list args;
  va_start(args, format);
  vsnprintf(message, sizeof(message), format, args);
  va_end(args);

  time_t now = time(nullptr);
  if (now >= kMinimumValidEpoch) {
    struct tm time_info;
    char timestamp[24];
    gmtime_r(&now, &time_info);
    strftime(timestamp, sizeof(timestamp), "%Y-%m-%dT%H:%M:%SZ", &time_info);
    Serial.printf("[%s] %s\n", timestamp, message);
    return;
  }

  Serial.println(message);
}

String strip_slashes(const char *value) {
  String trimmed(value);
  while (trimmed.length() > 0 && trimmed.charAt(0) == '/') {
    trimmed.remove(0, 1);
  }
  while (trimmed.length() > 0 && trimmed.charAt(trimmed.length() - 1) == '/') {
    trimmed.remove(trimmed.length() - 1);
  }
  return trimmed;
}

String make_topic(const char *channel) {
  String prefix = strip_slashes(SENSOR_PREFIX);
  String location = strip_slashes(LOCATION);
  return prefix + "/" + location + "/" + String(channel);
}

String make_sensor_info_topic() {
  return make_topic("sensor_info");
}

void initialize_topics() {
  topic_temp_humidity = make_topic(kTempHumidityTag);
  topic_pm25 = make_topic(kPm25Tag);
  topic_lps25 = make_topic(kLps25Tag);
  topic_as7341 = make_topic(kAs7341Tag);
  topic_status = make_topic(kStatusTag);
  topic_sensor_info = make_sensor_info_topic();
  topic_availability = make_topic("availability");
}

bool publish_json_topic(const String &topic, const char *payload,
                        const char *summary = nullptr) {
  if (!mqtt_client.publish(topic.c_str(), payload)) {
    mqtt_client.disconnect();
    return false;
  }
  if (summary != nullptr) {
    log_message("Published %s (%s)", topic.c_str(), summary);
  } else {
    log_message("Published %s", topic.c_str());
  }
  return true;
}

bool publish_availability(const char *state) {
  return mqtt_client.publish(topic_availability.c_str(), state, true);
}

void on_wifi_event(WiFiEvent_t event, WiFiEventInfo_t info) {
  if (event == ARDUINO_EVENT_WIFI_STA_GOT_IP) {
    log_message("WiFi connected, IP=%s", WiFi.localIP().toString().c_str());
  } else if (event == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    log_message("WiFi disconnected, reason=%d", info.wifi_sta_disconnected.reason);
    // Reason 201 means the station did not find a matching access point. Run
    // one asynchronous scan so the serial log can show what this ESP32 sees.
    if (info.wifi_sta_disconnected.reason == WIFI_REASON_NO_AP_FOUND &&
        !wifi_scan_in_progress) {
      wifi_scan_requested = true;
    }
  }
}

void service_wifi_diagnostic_scan() {
  if (wifi_scan_requested && !wifi_scan_in_progress) {
    wifi_scan_requested = false;
    WiFi.scanDelete();
    int scan_result = WiFi.scanNetworks(true, true);
    if (scan_result == WIFI_SCAN_FAILED) {
      log_message("WiFi diagnostic scan could not start");
      return;
    }
    wifi_scan_in_progress = true;
    log_message("WiFi diagnostic scan started");
    return;
  }

  if (!wifi_scan_in_progress) {
    return;
  }

  int network_count = WiFi.scanComplete();
  if (network_count == WIFI_SCAN_RUNNING) {
    return;
  }

  wifi_scan_in_progress = false;
  if (network_count == WIFI_SCAN_FAILED) {
    log_message("WiFi diagnostic scan failed");
    return;
  }

  log_message("WiFi diagnostic scan found %d network(s)", network_count);
  for (int index = 0; index < network_count; ++index) {
    log_message("WiFi scan %d: ssid=\"%s\" rssi=%d dBm channel=%d security=%d",
                index + 1, WiFi.SSID(index).c_str(), WiFi.RSSI(index),
                WiFi.channel(index), static_cast<int>(WiFi.encryptionType(index)));
  }
  WiFi.scanDelete();
}

bool publish_sensor_status() {
  // Do not probe every I2C address while the device is running. A peripheral
  // holding the bus can otherwise turn a diagnostic scan into a long stall.
  char info_payload[320];
  snprintf(info_payload, sizeof(info_payload),
           "[{\"address\":\"0x44\",\"type\":\"%s\",\"health\":\"%s\"},"
           "{\"address\":\"0x12\",\"type\":\"PMSA003I\",\"health\":\"%s\"},"
           "{\"address\":\"0x5C\",\"type\":\"LPS25\",\"health\":\"%s\"},"
           "{\"address\":\"0x39\",\"type\":\"AS7341\",\"health\":\"%s\"}]",
           kTempHumidityModel, sensor_ready ? "normal" : "fault", pm_ready ? "normal" : "fault",
           lps_ready ? "normal" : "fault", as7341_ready ? "normal" : "fault");
  if (!mqtt_client.publish(topic_sensor_info.c_str(), info_payload)) {
    mqtt_client.disconnect();
    return false;
  }

  char status_payload[192];
  snprintf(status_payload, sizeof(status_payload),
           "{\"%s\":%u,\"pmsa003i\":%u,\"lps25\":%u,\"as7341\":%u,"
           "\"uptime_s\":%lu,\"wifi_reconnects\":%lu,\"mqtt_reconnects\":%lu}",
           kTempHumidityTag, sensor_ready ? 1U : 0U, pm_ready ? 1U : 0U, lps_ready ? 1U : 0U,
           as7341_ready ? 1U : 0U, millis() / 1000UL, wifi_reconnects,
           mqtt_reconnects);

  char status_summary[96];
  snprintf(status_summary, sizeof(status_summary), "SHT=%u PM=%u LPS=%u AS=%u",
           sensor_ready ? 1U : 0U, pm_ready ? 1U : 0U, lps_ready ? 1U : 0U,
           as7341_ready ? 1U : 0U);
  if (!publish_json_topic(topic_status, status_payload, status_summary)) {
    return false;
  }

  return true;
}

bool has_value(const char *value) {
  return value != nullptr && value[0] != '\0';
}

bool password_is_placeholder() {
  return strcmp(MQTT_PASSWORD, "put password here") == 0;
}

bool init_sensor() {
  for (int attempt = 0; attempt < 5; ++attempt) {
#ifdef ENV_USE_SHT31
    if (sht.begin()) {
      return true;
    }
#else
    if (sht.begin(&Wire)) {
      sht.setPrecision(SHT4X_HIGH_PRECISION);
      return true;
    }
#endif
    delay(200);
  }
  return false;
}

bool read_temperature_humidity(float &temp_c, float &rh_pct) {
#ifdef ENV_USE_SHT31
  return sht.readBoth(&temp_c, &rh_pct);
#else
  sensors_event_t humidity;
  sensors_event_t temperature;
  if (!sht.getEvent(&humidity, &temperature)) {
    return false;
  }
  temp_c = temperature.temperature;
  rh_pct = humidity.relative_humidity;
  return true;
#endif
}

bool init_pm25() {
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (pm25.begin_I2C(&Wire)) {
      return true;
    }
    delay(200);
  }
  return false;
}

bool init_lps25() {
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (lps25.begin_I2C()) {
      return true;
    }
    delay(200);
  }
  return false;
}

bool init_as7341() {
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (as7341.begin()) {
      return true;
    }
    delay(200);
  }
  return false;
}

void ensure_sensor() {
  if (sensor_ready) {
    return;
  }

  unsigned long now = millis();
  if (now - last_sensor_attempt_ms < sensor_retry_ms) {
    return;
  }
  last_sensor_attempt_ms = now;

  bool ready = init_sensor();
  if (sensor_ready != ready) {
    sensor_status_dirty = true;
  }
  sensor_ready = ready;
}

void ensure_pm25() {
  if (pm_ready) {
    return;
  }

  unsigned long now = millis();
  if (now - last_pm_attempt_ms < pm_retry_ms) {
    return;
  }
  last_pm_attempt_ms = now;

  bool ready = init_pm25();
  if (pm_ready != ready) {
    sensor_status_dirty = true;
  }
  pm_ready = ready;
}

void ensure_lps25() {
  if (lps_ready) {
    return;
  }

  unsigned long now = millis();
  if (now - last_lps_attempt_ms < lps_retry_ms) {
    return;
  }
  last_lps_attempt_ms = now;

  bool ready = init_lps25();
  if (lps_ready != ready) {
    sensor_status_dirty = true;
  }
  lps_ready = ready;
}

void ensure_as7341() {
  if (as7341_ready) {
    return;
  }

  unsigned long now = millis();
  if (now - last_as7341_attempt_ms < as7341_retry_ms) {
    return;
  }
  last_as7341_attempt_ms = now;

  bool ready = init_as7341();
  if (as7341_ready != ready) {
    sensor_status_dirty = true;
  }
  as7341_ready = ready;
}

bool sample_as7341_spectral() {
  if (!as7341_ready) {
    return false;
  }

  if (!as7341.readAllChannels()) {
    as7341_ready = false;
    as7341_has_spectral_cache = false;
    sensor_status_dirty = true;
    return false;
  }

  for (size_t i = 0; i < (sizeof(kAs7341Channels) / sizeof(kAs7341Channels[0])); ++i) {
    as7341_channel_cache[i] = as7341.getChannel(kAs7341Channels[i].channel);
  }

  as7341_has_spectral_cache = true;
  last_as7341_spectral_sample_ms = millis();
  return true;
}

void sample_flicker_cache(unsigned long now) {
  if (!as7341_ready) {
    return;
  }

  uint16_t flicker_hz = as7341.detectFlickerHz();

  flicker_hz_cache = flicker_hz;
  flicker_valid_cache = (flicker_hz != 0);
  flicker_has_measurement = true;
  flicker_measured_ms = now;
  last_flicker_sample_ms = now;
}

void service_as7341_sampling(unsigned long now) {
  if (!as7341_ready) {
    return;
  }

  unsigned long elapsed_since_publish = now - last_publish_ms;
  bool publish_due_soon = (elapsed_since_publish >= publish_interval_ms)
                              ? true
                              : (publish_interval_ms - elapsed_since_publish <= 1000);

  if (!publish_due_soon &&
      (!as7341_has_spectral_cache ||
       now - last_as7341_spectral_sample_ms >= as7341_spectral_sample_interval_ms)) {
    sample_as7341_spectral();
  }

  if (!publish_due_soon &&
      (last_flicker_sample_ms == 0 ||
       now - last_flicker_sample_ms >= flicker_measurement_interval_ms)) {
    sample_flicker_cache(now);
  }
}

unsigned long reconnect_delay_ms(uint8_t attempts) {
  uint8_t shift = attempts > 6 ? 6 : attempts;
  unsigned long delay_ms = kInitialReconnectDelayMs << shift;
  return delay_ms > kMaximumReconnectDelayMs ? kMaximumReconnectDelayMs : delay_ms;
}

void service_wifi(unsigned long now) {
  if (WiFi.status() == WL_CONNECTED) {
    wifi_attempts = 0;
    return;
  }

  if (wifi_scan_requested || wifi_scan_in_progress) {
    return;
  }

  if (now - next_wifi_attempt_ms > 0x7fffffffUL) {
    return;
  }

  log_message("WiFi reconnect attempt %u", wifi_attempts + 1U);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  ++wifi_reconnects;
  ++wifi_attempts;
  next_wifi_attempt_ms = now + reconnect_delay_ms(wifi_attempts);
}

void service_mqtt(unsigned long now) {
  if (WiFi.status() != WL_CONNECTED) {
    return;
  }

  if (mqtt_client.connected()) {
    mqtt_was_connected = true;
    mqtt_attempts = 0;
    return;
  }

  if (mqtt_was_connected) {
    mqtt_was_connected = false;
    // The TCP stack can occasionally report a dead socket before the broker
    // has observed its close. Tear it down before scheduling a replacement so
    // this device never competes with its own stale MQTT session.
    mqtt_client.disconnect();
    mqtt_attempts = 1;
    next_mqtt_attempt_ms = now + reconnect_delay_ms(mqtt_attempts);
    log_message("MQTT disconnected, state=%d; retrying in %lu ms", mqtt_client.state(),
                reconnect_delay_ms(mqtt_attempts));
    return;
  }

  if (now - next_mqtt_attempt_ms > 0x7fffffffUL) {
    return;
  }

  if (MQTT_USE_SSL && !has_value(MQTT_ROOT_CA)) {
    if (!tls_configuration_error_logged) {
      log_message("MQTT TLS requires a non-empty MQTT_ROOT_CA");
      tls_configuration_error_logged = true;
    }
    next_mqtt_attempt_ms = now + kMaximumReconnectDelayMs;
    return;
  }

  uint64_t mac = ESP.getEfuseMac();
  char client_id[40];
  snprintf(client_id, sizeof(client_id), "envsense-%012llX",
           static_cast<unsigned long long>(mac));
  bool use_username = has_value(MQTT_USERNAME);
  bool use_password = has_value(MQTT_PASSWORD) && !password_is_placeholder();
  bool connected = false;

  if (use_username && use_password) {
    connected = mqtt_client.connect(client_id, MQTT_USERNAME, MQTT_PASSWORD,
                                    topic_availability.c_str(), 0, true, "offline");
  } else if (use_username) {
    connected = mqtt_client.connect(client_id, MQTT_USERNAME, nullptr,
                                    topic_availability.c_str(), 0, true, "offline");
  } else {
    connected = mqtt_client.connect(client_id, topic_availability.c_str(), 0, true,
                                    "offline");
  }

  if (connected) {
    ++mqtt_reconnects;
    mqtt_was_connected = true;
    mqtt_attempts = 0;
    if (!publish_availability("online")) {
      mqtt_client.disconnect();
      next_mqtt_attempt_ms = now + reconnect_delay_ms(++mqtt_attempts);
      log_message("MQTT availability publish failed");
      return;
    }
    log_message("MQTT connected");
    return;
  }

  log_message("MQTT reconnect failed, state=%d", mqtt_client.state());
  ++mqtt_attempts;
  next_mqtt_attempt_ms = now + reconnect_delay_ms(mqtt_attempts);
}

void service_network_recovery(unsigned long now) {
  if (WiFi.status() == WL_CONNECTED && mqtt_client.connected()) {
    network_failure_since_ms = 0;
    return;
  }

  if (network_failure_since_ms == 0) {
    network_failure_since_ms = now;
  }
  if (now - network_failure_since_ms >= kNetworkRecoveryRestartMs) {
    log_message("Network recovery timeout; restarting");
    delay(50);
    ESP.restart();
  }
}

bool publish_reading() {
  bool published_any = false;

  if (sensor_ready) {
    float temp_c;
    float rh_pct;
    if (!read_temperature_humidity(temp_c, rh_pct)) {
      if (++sensor_read_failures >= 3) {
        sensor_ready = false;
        sensor_read_failures = 0;
        sensor_status_dirty = true;
      }
    } else {
      sensor_read_failures = 0;

      char temp_payload[16];
      char humidity_payload[16];
      snprintf(temp_payload, sizeof(temp_payload), "%.2f", temp_c);
      snprintf(humidity_payload, sizeof(humidity_payload), "%.2f", rh_pct);

      char payload[96];
      snprintf(payload, sizeof(payload), "{\"temp_c\":%s,\"rh_pct\":%s,\"health\":1}",
               temp_payload, humidity_payload);
      char summary[48];
      snprintf(summary, sizeof(summary), "%.1fF, %.0f%%RH",
               temp_c * 9.0f / 5.0f + 32.0f, rh_pct);

      if (!publish_json_topic(topic_temp_humidity, payload, summary)) {
        return false;
      }
      published_any = true;
    }
  }

  if (pm_ready) {
    PM25_AQI_Data data;
    if (pm25.read(&data)) {
      pm_read_failures = 0;
      char pm25_payload[16];
      snprintf(pm25_payload, sizeof(pm25_payload), "%u", data.pm25_standard);
      char payload[64];
      snprintf(payload, sizeof(payload), "{\"pm25_ugm3\":%s,\"health\":1}",
               pm25_payload);
      char summary[32];
      snprintf(summary, sizeof(summary), "%u ug/m3", data.pm25_standard);

      if (!publish_json_topic(topic_pm25, payload, summary)) {
        return false;
      }
      published_any = true;
    } else {
      if (++pm_read_failures >= 3) {
        pm_ready = false;
        pm_read_failures = 0;
        sensor_status_dirty = true;
      }
    }
  }

  if (lps_ready) {
    sensors_event_t pressure_event;
#ifdef ENV_LPS25_PRESSURE_ONLY
    const bool read_ok = lps25.getPressureSensor()->getEvent(&pressure_event);
#else
    sensors_event_t temp_event;
    const bool read_ok = lps25.getEvent(&pressure_event, &temp_event);
#endif
    if (read_ok) {
      char pressure_payload[16];
      snprintf(pressure_payload, sizeof(pressure_payload), "%.2f", pressure_event.pressure);
      char payload[96];
      char summary[48];
#ifdef ENV_LPS25_PRESSURE_ONLY
      snprintf(payload, sizeof(payload), "{\"pressure_hpa\":%s,\"health\":1}", pressure_payload);
      snprintf(summary, sizeof(summary), "%.1f hPa", pressure_event.pressure);
#else
      char temp_payload_lps[16];
      snprintf(temp_payload_lps, sizeof(temp_payload_lps), "%.2f", temp_event.temperature);
      snprintf(payload, sizeof(payload),
               "{\"pressure_hpa\":%s,\"temp_c\":%s,\"health\":1}", pressure_payload,
               temp_payload_lps);
      snprintf(summary, sizeof(summary), "%.1f hPa, %.1fF", pressure_event.pressure,
               temp_event.temperature * 9.0f / 5.0f + 32.0f);
#endif

      if (!publish_json_topic(topic_lps25, payload, summary)) {
        return false;
      }
      published_any = true;
    } else {
      lps_ready = false;
      sensor_status_dirty = true;
    }
  }

  if (as7341_ready) {
    if (!as7341_has_spectral_cache) {
      sample_as7341_spectral();
    }

    if (as7341_has_spectral_cache) {
      char payload[768];
      unsigned long flicker_age_s =
          flicker_has_measurement ? (millis() - flicker_measured_ms) / 1000UL : 0UL;
      snprintf(
          payload, sizeof(payload),
          "{\"health\":1,\"f1_415nm_counts\":%u,\"f2_445nm_counts\":%u,"
          "\"f3_480nm_counts\":%u,\"f4_515nm_counts\":%u,\"f5_555nm_counts\":%u,"
          "\"f6_590nm_counts\":%u,\"f7_630nm_counts\":%u,\"f8_680nm_counts\":%u,"
          "\"clear_counts\":%u,\"nir_counts\":%u,\"flicker_hz\":%u,"
          "\"flicker_age_s\":%lu,\"flicker_valid\":%u,\"flicker_available\":%u}",
          as7341_channel_cache[0], as7341_channel_cache[1], as7341_channel_cache[2],
          as7341_channel_cache[3], as7341_channel_cache[4], as7341_channel_cache[5],
          as7341_channel_cache[6], as7341_channel_cache[7], as7341_channel_cache[8],
          as7341_channel_cache[9], flicker_has_measurement ? flicker_hz_cache : 0U,
          flicker_age_s, flicker_has_measurement && flicker_valid_cache ? 1U : 0U,
          flicker_has_measurement ? 1U : 0U);
      char summary[64];
      snprintf(summary, sizeof(summary), "clear=%u, NIR=%u, flicker=%uHz",
               as7341_channel_cache[8], as7341_channel_cache[9],
               flicker_has_measurement ? flicker_hz_cache : 0U);

      if (!publish_json_topic(topic_as7341, payload, summary)) {
        return false;
      }
      published_any = true;
    }
  }

  return published_any;
}
void set_status_color(uint8_t red, uint8_t green, uint8_t blue) {
  status_pixel.setPixelColor(0, status_pixel.Color(red, green, blue));
  status_pixel.show();
}

void update_heartbeat(unsigned long now) {
  const unsigned long period_ms = 5000;
  const unsigned long on_ms = 150;
  const uint8_t heartbeat_brightness = 24;

  unsigned long phase = now % period_ms;
  uint8_t brightness = (phase < on_ms) ? heartbeat_brightness : 0;

  if (brightness != last_heartbeat_brightness) {
    last_heartbeat_brightness = brightness;
    set_status_color(0, brightness, 0);
  }
}

void update_status_led() {
  unsigned long now = millis();
  bool mqtt_ok = mqtt_client.connected();
  bool sensor_ok = sensor_ready;

  if (mqtt_ok && sensor_ok) {
    if (both_ready_since_ms == 0) {
      both_ready_since_ms = now;
    }
    if (now - both_ready_since_ms >= 1000) {
      led_mode = LedMode::Heartbeat;
      update_heartbeat(now);
      return;
    }
    led_mode = LedMode::Sensor;
  } else {
    both_ready_since_ms = 0;
    if (mqtt_ok) {
      led_mode = LedMode::Mqtt;
    } else if (sensor_ok) {
      led_mode = LedMode::Sensor;
    } else {
      led_mode = LedMode::Boot;
    }
  }

  if (led_mode == LedMode::Heartbeat) {
    update_heartbeat(now);
    last_led_mode = led_mode;
    return;
  }

  if (led_mode == last_led_mode) {
    return;
  }

  switch (led_mode) {
    case LedMode::Boot:
      set_status_color(255, 0, 0);
      break;
    case LedMode::Mqtt:
      set_status_color(0, 0, 255);
      break;
    case LedMode::Sensor:
      set_status_color(0, 255, 0);
      break;
    case LedMode::Heartbeat:
      break;
  }
  last_led_mode = led_mode;
}
}  // namespace

void setup() {
  Serial.begin(115200);
  delay(50);
  log_message("Boot reset reason=%d", static_cast<int>(esp_reset_reason()));
#ifdef NEOPIXEL_POWER
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, NEOPIXEL_POWER_ON);
#endif
  status_pixel.begin();
  set_status_color(255, 0, 0);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setTimeOut(kI2cTimeoutMs);
  sensor_ready = init_sensor();
  pm_ready = init_pm25();
  lps_ready = init_lps25();
  as7341_ready = init_as7341();

  if (MQTT_USE_SSL) {
    if (!has_value(MQTT_ROOT_CA)) {
      log_message("MQTT TLS is enabled but MQTT_ROOT_CA is empty");
    } else {
      wifi_client_secure.setCACert(MQTT_ROOT_CA);
    }
    mqtt_client.setClient(wifi_client_secure);
  }

  mqtt_client.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt_client.setKeepAlive(60);
  mqtt_client.setSocketTimeout(kMqttSocketTimeoutSeconds);
  mqtt_client.setBufferSize(kMqttBufferSize);

  initialize_topics();
  configTime(0, 0, "pool.ntp.org", "time.nist.gov");
  WiFi.onEvent(on_wifi_event);
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);
  enableLoopWDT();

  service_wifi(millis());
  service_as7341_sampling(millis());
  update_status_led();
}

void loop() {
  unsigned long now = millis();
  service_wifi_diagnostic_scan();
  service_wifi(now);
  service_mqtt(now);
  service_network_recovery(now);

  ensure_sensor();
  ensure_pm25();
  ensure_lps25();
  ensure_as7341();
  service_as7341_sampling(millis());
  mqtt_client.loop();
  update_status_led();

  now = millis();
  bool status_due = mqtt_client.connected() &&
                    (sensor_status_dirty || last_sensor_status_publish_ms == 0 ||
                     now - last_sensor_status_publish_ms >=
                         sensor_status_publish_interval_ms);

  if (status_due) {
    if (publish_sensor_status()) {
      last_sensor_status_publish_ms = now;
      sensor_status_dirty = false;
    } else {
      return;
    }
  }

  if (mqtt_client.connected() &&
      now - last_publish_ms >= publish_interval_ms) {
    if (sensor_ready || pm_ready || lps_ready || as7341_ready) {
      if (publish_reading()) {
        last_publish_ms = now;
      }
    } else {
      last_publish_ms = now;
    }
  }

  delay(10);
}
