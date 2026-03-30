#pragma once

#include "secrets.h"

// Reuse your existing Wi-Fi credentials from secrets.h
#define HA_WIFI_SSID WIFI_SSID
#define HA_WIFI_PASSWORD WIFI_PASSWORD

// By default, assume Home Assistant is on the same host as MQTT.
#ifndef HA_HOST
#define HA_HOST MQTT_SERVER
#endif

#ifndef HA_PORT
#define HA_PORT 8123
#endif

// Add these to secrets.h for Home Assistant access.
#ifndef HA_ACCESS_TOKEN
#define HA_ACCESS_TOKEN "YOUR_LONG_LIVED_ACCESS_TOKEN"
#endif

#ifndef HA_AREA_ID
#define HA_AREA_ID "living_room"
#endif

#ifndef HA_USE_SSL
#define HA_USE_SSL 0
#endif

#ifndef HA_ENABLE_USB_SERIAL_DEBUG
#define HA_ENABLE_USB_SERIAL_DEBUG 1
#endif
