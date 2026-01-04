#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <Wire.h>
#include <PubSubClient.h>
#include <Adafruit_SHT4x.h>
#include <Adafruit_NeoPixel.h>

#include "config.h"

namespace {
Adafruit_SHT4x sht4;
WiFiClient wifi_client;
WiFiClientSecure wifi_client_secure;
PubSubClient mqtt_client(wifi_client);
Adafruit_NeoPixel status_pixel(NEOPIXEL_NUM, PIN_NEOPIXEL, NEO_GRB + NEO_KHZ800);
bool sensor_ready = false;
unsigned long last_sensor_attempt_ms = 0;
const unsigned long sensor_retry_ms = 5000;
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

unsigned long last_publish_ms = 0;
const unsigned long publish_interval_ms =
    static_cast<unsigned long>(PUBLISH_INTERVAL * 1000.0f);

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

String make_topic(const char *sensor_type) {
  String prefix = strip_slashes(SENSOR_PREFIX);
  String location = strip_slashes(LOCATION);
  return prefix + "/" + location + "/" + sensor_type;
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
  if (!sensor_ready) {
    return false;
  }

  sensors_event_t humidity;
  sensors_event_t temperature;
  sht4.getEvent(&humidity, &temperature);

  char temp_payload[16];
  char humidity_payload[16];
  snprintf(temp_payload, sizeof(temp_payload), "%.2f", temperature.temperature);
  snprintf(humidity_payload, sizeof(humidity_payload), "%.2f", humidity.relative_humidity);

  String temp_topic = make_topic("temp");
  String humidity_topic = make_topic("humidity");

  bool temp_ok = mqtt_client.publish(temp_topic.c_str(), temp_payload);
  bool humidity_ok = mqtt_client.publish(humidity_topic.c_str(), humidity_payload);
  if (!temp_ok || !humidity_ok) {
    mqtt_client.disconnect();
    return false;
  }

  return true;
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

  if (MQTT_USE_SSL) {
    wifi_client_secure.setInsecure();
    mqtt_client.setClient(wifi_client_secure);
  }

  mqtt_client.setServer(MQTT_BROKER, MQTT_PORT);
  mqtt_client.setKeepAlive(60);

  connect_wifi();
  connect_mqtt();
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
  mqtt_client.loop();
  update_status_led();

  unsigned long now = millis();
  if (now - last_publish_ms >= publish_interval_ms) {
    if (sensor_ready) {
      publish_reading();
    }
    last_publish_ms = now;
  }

  delay(10);
}
