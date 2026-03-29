#pragma once

// Wi-Fi credentials used by the ESP32-S3 Home Assistant lighting controller.
#define WIFI_SSID     "YOUR_WIFI_SSID"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// MQTT settings are optional for this project right now, but kept here to match the local secrets layout.
#define MQTT_SERVER   "YOUR_MQTT_OR_HA_HOST"
#define MQTT_PORT     1883
#define MQTT_USER     "YOUR_MQTT_USERNAME"
#define MQTT_PASSWORD "YOUR_MQTT_PASSWORD"

// Home Assistant long-lived access token used to read areas and control all lights in the selected area.
#define HA_ACCESS_TOKEN "YOUR_HOME_ASSISTANT_LONG_LIVED_ACCESS_TOKEN"

// Optional Home Assistant overrides.
// If HA_HOST is omitted, the firmware defaults to MQTT_SERVER.
// If HA_PORT is omitted, the firmware defaults to 8123.
// If HA_USE_SSL is omitted, the firmware defaults to 0.
// #define HA_HOST    "YOUR_HOME_ASSISTANT_HOST"
// #define HA_PORT    8123
// #define HA_USE_SSL 0
