#pragma once

#include <Arduino.h>

struct HALightState {
    String entityId;
    String name;
    int brightnessPercent;
    uint8_t red;
    uint8_t green;
    uint8_t blue;
    uint16_t colorTempKelvin;
    uint16_t minColorTempKelvin;
    uint16_t maxColorTempKelvin;
    bool isOn;
    bool isAvailable;
    bool supportsColor;
    bool supportsColorTemp;
    bool valid;
};

struct HAAreaState {
    String areaId;
    String name;
    bool valid;
};

struct HARgbColor {
    uint8_t red;
    uint8_t green;
    uint8_t blue;
    bool valid;
};

struct HAWhiteTemperature {
    uint16_t kelvin;
    uint16_t minKelvin;
    uint16_t maxKelvin;
    bool valid;
};

bool ha_client_begin();
void ha_client_loop();
bool ha_client_ready();
const char *ha_client_status();

size_t ha_client_area_count();
HAAreaState ha_client_area(size_t index);
bool ha_client_set_selected_area_index(size_t index);
size_t ha_client_selected_area_index();
String ha_client_selected_area_name();
String ha_client_selected_area_id();

size_t ha_client_light_count();
HALightState ha_client_light(size_t index);
int ha_client_area_brightness_percent();
bool ha_client_area_is_on();
bool ha_client_area_supports_color();
bool ha_client_area_supports_color_temp();
uint16_t ha_client_area_arc_color();
HARgbColor ha_client_area_rgb_color();
HAWhiteTemperature ha_client_area_white_temperature();

bool ha_client_has_temperature();
float ha_client_temperature_c();
bool ha_client_has_sun_state();
bool ha_client_sun_is_down();

bool ha_client_set_area_brightness_percent(int percent);
bool ha_client_turn_area_on(int brightnessPercent = -1);
bool ha_client_turn_area_off();
bool ha_client_set_area_candle_mode(int brightnessPercent = -1);
bool ha_client_set_area_rgb_color(uint8_t red, uint8_t green, uint8_t blue, int brightnessPercent = -1);
bool ha_client_set_area_color_temp_kelvin(uint16_t kelvin, int brightnessPercent = -1);
