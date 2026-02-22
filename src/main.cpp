#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <Adafruit_SHT4x.h>
#include <Adafruit_NeoPixel.h>
#include <Adafruit_PM25AQI.h>
#include <Adafruit_LPS2X.h>
#include <Adafruit_AS7341.h>

#include "config.h"

namespace {
Adafruit_SHT4x sht4;
Adafruit_PM25AQI pm25;
Adafruit_LPS25 lps25;
Adafruit_AS7341 as7341;
WiFiClient wifi_client;
WiFiClientSecure wifi_client_secure;
PubSubClient mqtt_client(wifi_client);
Adafruit_NeoPixel status_pixel(NEOPIXEL_NUM, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
bool sensor_ready = false;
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

constexpr const char kSht4xTag[] = "sht4x";
constexpr const char kPm25Tag[] = "pmsa003i";
constexpr const char kLps25Tag[] = "lps25";
constexpr const char kAs7341Tag[] = "as7341";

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

String make_topic(const char *sensor_tag, const char *measurement) {
  String prefix = strip_slashes(SENSOR_PREFIX);
  String location = strip_slashes(LOCATION);
  return prefix + "/" + location + "/" + String(sensor_tag) + "_" + measurement;
}

String make_sensor_info_topic() {
  String prefix = strip_slashes(SENSOR_PREFIX);
  String location = strip_slashes(LOCATION);
  return prefix + "/" + location + "/sensor_info";
}

const char *sensor_type_for_address(uint8_t address) {
  switch (address) {
    case 0x12:
      return "PMSA003I";
    case 0x39:
      return "AS7341";
    case 0x44:
    case 0x45:
      return "SHT45";
    case 0x5C:
    case 0x5D:
      return "LPS25";
    default:
      return "unknown";
  }
}

const char *health_for_address(uint8_t address) {
  switch (address) {
    case 0x12:
      return pm_ready ? "normal" : "fault";
    case 0x39:
      return as7341_ready ? "normal" : "fault";
    case 0x44:
    case 0x45:
      return sensor_ready ? "normal" : "fault";
    case 0x5C:
    case 0x5D:
      return lps_ready ? "normal" : "fault";
    default:
      return "unknown";
  }
}

bool publish_sensor_status() {
  String payload = "[";
  bool first = true;

  for (uint8_t address = 1; address < 0x78; ++address) {
    Wire.beginTransmission(address);
    uint8_t error = Wire.endTransmission();
    if (error != 0) {
      continue;
    }

    if (!first) {
      payload += ",";
    }
    first = false;

    char addr_hex[5];
    snprintf(addr_hex, sizeof(addr_hex), "%02X", address);

    payload += "{\"address\":\"0x";
    payload += addr_hex;
    payload += "\",\"type\":\"";
    payload += sensor_type_for_address(address);
    payload += "\",\"health\":\"";
    payload += health_for_address(address);
    payload += "\"}";
  }

  payload += "]";
  String info_topic = make_sensor_info_topic();
  if (!mqtt_client.publish(info_topic.c_str(), payload.c_str())) {
    mqtt_client.disconnect();
    return false;
  }

  const char *sht_health = sensor_ready ? "1" : "0";
  const char *pm_health = pm_ready ? "1" : "0";
  const char *lps_health = lps_ready ? "1" : "0";
  const char *as_health = as7341_ready ? "1" : "0";

  String sht_health_topic = make_topic(kSht4xTag, "health");
  String pm_health_topic = make_topic(kPm25Tag, "health");
  String lps_health_topic = make_topic(kLps25Tag, "health");
  String as_health_topic = make_topic(kAs7341Tag, "health");

  if (!mqtt_client.publish(sht_health_topic.c_str(), sht_health) ||
      !mqtt_client.publish(pm_health_topic.c_str(), pm_health) ||
      !mqtt_client.publish(lps_health_topic.c_str(), lps_health) ||
      !mqtt_client.publish(as_health_topic.c_str(), as_health)) {
    mqtt_client.disconnect();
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
    if (sht4.begin(&Wire)) {
      sht4.setPrecision(SHT4X_HIGH_PRECISION);
      return true;
    }
    delay(200);
  }
  return false;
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

  sensor_ready = init_sensor();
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

  pm_ready = init_pm25();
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

  lps_ready = init_lps25();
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

  as7341_ready = init_as7341();
}

bool sample_as7341_spectral() {
  if (!as7341_ready) {
    return false;
  }

  if (!as7341.readAllChannels()) {
    as7341_ready = false;
    as7341_has_spectral_cache = false;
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

void connect_wifi() {
  WiFi.mode(WIFI_STA);
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  while (WiFi.status() != WL_CONNECTED) {
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    unsigned long start_ms = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start_ms < 10000) {
      delay(250);
    }

    if (WiFi.status() != WL_CONNECTED) {
      delay(5000);
    }
  }
}

bool connect_mqtt() {
  if (mqtt_client.connected()) {
    return true;
  }

  while (!mqtt_client.connected()) {
    uint64_t mac = ESP.getEfuseMac();
    String client_id = "envsense-" + String(static_cast<uint32_t>(mac), HEX);

    bool connected = false;
    bool use_username = has_value(MQTT_USERNAME);
    bool use_password = has_value(MQTT_PASSWORD) && !password_is_placeholder();

    if (use_username && use_password) {
      connected = mqtt_client.connect(client_id.c_str(), MQTT_USERNAME, MQTT_PASSWORD);
    } else if (use_username) {
      connected = mqtt_client.connect(client_id.c_str(), MQTT_USERNAME, nullptr);
    } else {
      connected = mqtt_client.connect(client_id.c_str());
    }

    if (connected) {
      return true;
    }

    delay(5000);
  }

  return false;
}

bool publish_reading() {
  bool published_any = false;

  if (sensor_ready) {
    sensors_event_t humidity;
    sensors_event_t temperature;
    sht4.getEvent(&humidity, &temperature);

    char temp_payload[16];
    char humidity_payload[16];
    snprintf(temp_payload, sizeof(temp_payload), "%.2f", temperature.temperature);
    snprintf(humidity_payload, sizeof(humidity_payload), "%.2f", humidity.relative_humidity);

    String temp_topic = make_topic(kSht4xTag, "temp_°c");
    String humidity_topic = make_topic(kSht4xTag, "rh_%");

    bool temp_ok = mqtt_client.publish(temp_topic.c_str(), temp_payload);
    bool humidity_ok = mqtt_client.publish(humidity_topic.c_str(), humidity_payload);
    if (!temp_ok || !humidity_ok) {
      mqtt_client.disconnect();
      return false;
    }
    published_any = true;
  }

  if (pm_ready) {
    PM25_AQI_Data data;
    if (pm25.read(&data)) {
      pm_read_failures = 0;
      char pm25_payload[16];
      snprintf(pm25_payload, sizeof(pm25_payload), "%u", data.pm25_standard);
      String pm25_topic = make_topic(kPm25Tag, "pm25_µgm3");
      if (!mqtt_client.publish(pm25_topic.c_str(), pm25_payload)) {
        mqtt_client.disconnect();
        return false;
      }
      published_any = true;
    } else {
      if (++pm_read_failures >= 3) {
        pm_ready = false;
        pm_read_failures = 0;
      }
    }
  }

  if (lps_ready) {
    sensors_event_t pressure_event;
    sensors_event_t temp_event;
    if (lps25.getEvent(&pressure_event, &temp_event)) {
      char pressure_payload[16];
      char temp_payload_lps[16];
      snprintf(pressure_payload, sizeof(pressure_payload), "%.2f", pressure_event.pressure);
      snprintf(temp_payload_lps, sizeof(temp_payload_lps), "%.2f", temp_event.temperature);

      String pressure_topic = make_topic(kLps25Tag, "pressure_hpa");
      String temp_topic_lps = make_topic(kLps25Tag, "temp_°c");
      if (!mqtt_client.publish(pressure_topic.c_str(), pressure_payload) ||
          !mqtt_client.publish(temp_topic_lps.c_str(), temp_payload_lps)) {
        mqtt_client.disconnect();
        return false;
      }
      published_any = true;
    } else {
      lps_ready = false;
    }
  }

  if (as7341_ready) {
    if (!as7341_has_spectral_cache) {
      sample_as7341_spectral();
    }

    if (as7341_has_spectral_cache) {
      for (size_t i = 0; i < (sizeof(kAs7341Channels) / sizeof(kAs7341Channels[0])); ++i) {
        const auto &channel = kAs7341Channels[i];
        char payload[16];
        uint16_t value = as7341_channel_cache[i];
        snprintf(payload, sizeof(payload), "%u", value);
        String topic = make_topic(kAs7341Tag, channel.suffix);
        if (!mqtt_client.publish(topic.c_str(), payload)) {
          mqtt_client.disconnect();
          return false;
        }
      }
      published_any = true;
    }
  }

  if (flicker_has_measurement) {
    char flicker_hz_payload[16];
    char flicker_age_payload[16];
    char flicker_valid_payload[4];

    unsigned long flicker_age_s = (millis() - flicker_measured_ms) / 1000UL;
    snprintf(flicker_hz_payload, sizeof(flicker_hz_payload), "%u", flicker_hz_cache);
    snprintf(flicker_age_payload, sizeof(flicker_age_payload), "%lu", flicker_age_s);
    snprintf(flicker_valid_payload, sizeof(flicker_valid_payload), "%u",
             flicker_valid_cache ? 1 : 0);

    String flicker_hz_topic = make_topic(kAs7341Tag, "flicker_hz");
    String flicker_age_topic = make_topic(kAs7341Tag, "flicker_age_s");
    String flicker_valid_topic = make_topic(kAs7341Tag, "flicker_valid");

    if (!mqtt_client.publish(flicker_hz_topic.c_str(), flicker_hz_payload) ||
        !mqtt_client.publish(flicker_age_topic.c_str(), flicker_age_payload) ||
        !mqtt_client.publish(flicker_valid_topic.c_str(), flicker_valid_payload)) {
      mqtt_client.disconnect();
      return false;
    }
    published_any = true;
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
#ifdef NEOPIXEL_POWER
  pinMode(NEOPIXEL_POWER, OUTPUT);
  digitalWrite(NEOPIXEL_POWER, NEOPIXEL_POWER_ON);
#endif
  status_pixel.begin();
  set_status_color(255, 0, 0);

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  sensor_ready = init_sensor();
  pm_ready = init_pm25();
  lps_ready = init_lps25();
  as7341_ready = init_as7341();

  if (MQTT_USE_SSL) {
    wifi_client_secure.setInsecure();
    mqtt_client.setClient(wifi_client_secure);
  }

  mqtt_client.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt_client.setKeepAlive(60);

  connect_wifi();
  connect_mqtt();
  service_as7341_sampling(millis());
  if (publish_sensor_status()) {
    last_sensor_status_publish_ms = millis();
  }
  update_status_led();
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    connect_wifi();
  }

  if (!mqtt_client.connected()) {
    connect_mqtt();
  }

  ensure_sensor();
  ensure_pm25();
  ensure_lps25();
  ensure_as7341();
  service_as7341_sampling(millis());
  mqtt_client.loop();
  update_status_led();

  unsigned long now = millis();
  if (mqtt_client.connected() &&
      (last_sensor_status_publish_ms == 0 ||
       now - last_sensor_status_publish_ms >= sensor_status_publish_interval_ms)) {
    if (publish_sensor_status()) {
      last_sensor_status_publish_ms = now;
    }
  }

  if (now - last_publish_ms >= publish_interval_ms) {
    if (sensor_ready || pm_ready || lps_ready || as7341_ready) {
      publish_reading();
    }
    last_publish_ms = now;
  }

  delay(10);
}
