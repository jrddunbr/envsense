#pragma once

#include <stdint.h>

constexpr char SENSOR_PREFIX[] = "sensor";
constexpr char LOCATION[] = "office";
constexpr float PUBLISH_INTERVAL = 30.0f;

constexpr char WIFI_SSID[] = "PUT_WIFI_SSID_HERE";
constexpr char WIFI_PASSWORD[] = "PUT_WIFI_PASSWORD_HERE";

constexpr char MQTT_BROKER[] = "PUT_MQTT_HOST_HERE";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_USERNAME[] = "envsense";
constexpr char MQTT_PASSWORD[] = "put password here";
constexpr bool MQTT_USE_SSL = false;
// Required when MQTT_USE_SSL is true. Paste the broker's PEM CA certificate.
constexpr char MQTT_ROOT_CA[] = "";
constexpr int I2C_SDA_PIN = SDA1;
constexpr int I2C_SCL_PIN = SCL1;
