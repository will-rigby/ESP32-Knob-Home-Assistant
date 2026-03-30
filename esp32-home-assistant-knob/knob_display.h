#pragma once

#include <Arduino.h>
#include <Adafruit_GFX.h>

constexpr uint16_t KNOB_DISPLAY_COLOR_BLACK = 0x0000;
constexpr uint16_t KNOB_DISPLAY_COLOR_WHITE = 0xFFFF;
constexpr uint16_t KNOB_DISPLAY_COLOR_CYAN = 0x07FF;
constexpr uint16_t KNOB_DISPLAY_COLOR_GREEN = 0x07E0;
constexpr uint16_t KNOB_DISPLAY_COLOR_GREY = 0x8410;

bool knob_display_begin();
bool knob_display_ready();
Adafruit_GFX &knob_display_canvas();
void knob_display_flush();
void knob_display_set_backlight_percent(uint8_t percent);
bool knob_display_blit_rgb565(int16_t x, int16_t y, uint16_t width, uint16_t height, const uint16_t *pixels);
