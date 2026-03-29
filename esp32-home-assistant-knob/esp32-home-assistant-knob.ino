#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <EEPROM.h>
#include <math.h>
#include <WiFi.h>
#include "HWCDC.h"
#include "bidi_switch_knob.h"
#include "cst816.h"
#include "ha_client.h"
#include "knob_haptics.h"
#include "knob_display.h"

namespace {

constexpr uint8_t kEncoderPinA = 8;
constexpr uint8_t kEncoderPinB = 7;
constexpr size_t kFallbackLightCount = 4;
constexpr int kDialSteps = 30;
constexpr int kEepromSize = 64;
constexpr int kAreaIndexAddr = 0;
constexpr uint8_t kAreaIndexMarker = 0xA6;
constexpr int kAreaIndexValueAddr = 1;
constexpr size_t kVisibleAreaRows = 4;

enum class ScreenMode {
  Main,
  AreaList,
  ColorPicker,
};

struct LightState {
  const char *name;
  int brightness;
};

LightState gFallbackLights[kFallbackLightCount] = {
    {"Desk", 35},
    {"Lamp", 60},
    {"Hall", 15},
    {"Kitchen", 80},
};

// Encoder callbacks only enqueue direction bits; step math lives in the task below.
EventGroupHandle_t gKnobEvents = nullptr;
knob_handle_t gKnob = nullptr;
// A single render task owns the panel so display flushes cannot overlap.
TaskHandle_t gRenderTaskHandle = nullptr;
size_t gSelectedLight = 0;
int gLastReportedBrightness = -1;
bool gLastRenderedAreaOn = false;
bool gLastRenderedHasTemperature = false;
float gLastRenderedTemperature = NAN;
uint16_t gLastRenderedArcColor = 0;
String gLastHaStatus;
size_t gLastHaLightCount = 0;
size_t gLastHaAreaCount = 0;
size_t gSelectedAreaIndex = 0;
size_t gAreaListOffset = 0;
int gCurrentBrightnessStep = 0;
int gLastNonZeroBrightnessStep = kDialSteps / 2;
ScreenMode gScreenMode = ScreenMode::Main;
bool gTouchWasDown = false;
bool gDisplayInitAttempted = false;
int gLastBacklightPercent = -1;
bool gColorConfirmVisible = false;
bool gColorSelectionValid = false;
uint16_t gColorPickerX = 180;
uint16_t gColorPickerY = 180;
uint8_t gPickerRed = 255;
uint8_t gPickerGreen = 0;
uint8_t gPickerBlue = 0;
unsigned long gLastColorTouchMs = 0;

constexpr EventBits_t kEventLeft = 1 << 0;
constexpr EventBits_t kEventRight = 1 << 1;
HWCDC USBSerial;

void requestRender();
void renderTask(void *arg);
void performRender();
void encoderTask(void *arg);
void drawMainScreen(Adafruit_GFX &gfx);
void drawAreaListScreen(Adafruit_GFX &gfx);
void drawColorPickerScreen(Adafruit_GFX &gfx);
void drawIconButtonCircle(Adafruit_GFX &gfx, int cx, int cy, int radius, bool enabled, bool filled = false);
void drawHouseIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawCandleIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawPowerLightIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawColorWheelButton(Adafruit_GFX &gfx, int cx, int cy, int radius, bool enabled);
bool pointInCircle(uint16_t x, uint16_t y, int cx, int cy, int radius);
void drawCenteredText(Adafruit_GFX &gfx, const String &text, int centerX, int baselineY, uint8_t textSize, uint16_t color);
uint16_t temperatureTextColor(float temperatureC);
uint8_t areaTitleTextSize(Adafruit_GFX &gfx, const String &text);
uint16_t hueToRgb565(float hueDegrees);
uint16_t rgb888To565(uint8_t red, uint8_t green, uint8_t blue);
void pickerColorFromPoint(int x, int y, uint8_t *red, uint8_t *green, uint8_t *blue);
bool clampPointToColorWheel(uint16_t *x, uint16_t *y);
void enterColorPicker();
void handleTouch();
void loadSelectedAreaFromEeprom();
void saveSelectedAreaToEeprom();
void applySelectedAreaIfAvailable();
int currentAreaBrightnessStep();
int stepToBrightnessPercent(int step);

// Returns the active light count, preferring Home Assistant state over local fallback data.
size_t activeLightCount()
{
  const size_t haCount = ha_client_light_count();
  return haCount > 0 ? haCount : kFallbackLightCount;
}

// Returns the active light's display name from HA or the local demo list.
String activeLightName(size_t index)
{
  if (ha_client_light_count() > 0) {
    return ha_client_light(index).name;
  }
  return gFallbackLights[index].name;
}

// Returns the active light brightness from HA or the local demo list.
int activeLightBrightness(size_t index)
{
  if (ha_client_light_count() > 0) {
    return ha_client_light(index).brightnessPercent;
  }
  return gFallbackLights[index].brightness;
}

// Returns whether the active light is on based on HA state or fallback brightness.
bool activeLightIsOn(size_t index)
{
  if (ha_client_light_count() > 0) {
    return ha_client_light(index).isOn;
  }
  return activeLightBrightness(index) > 0;
}

// Returns the selected area name or a disconnected placeholder before HA is ready.
String currentAreaName()
{
  if (ha_client_area_count() > 0) {
    return ha_client_selected_area_name();
  }
  return String("Not Connected");
}

// Returns the selected area's aggregate brightness percentage.
int currentAreaBrightnessPercent()
{
  if (ha_client_light_count() > 0) {
    return ha_client_area_brightness_percent();
  }
  return gFallbackLights[gSelectedLight].brightness;
}

// Returns whether any light in the selected area is currently on.
bool currentAreaIsOn()
{
  if (ha_client_light_count() > 0) {
    return ha_client_area_is_on();
  }
  return currentAreaBrightnessPercent() > 0;
}

// Returns whether a temperature sensor is currently tracked for the selected area.
bool currentAreaHasTemperature()
{
  return ha_client_has_temperature();
}

// Returns the last known area temperature in Celsius.
float currentAreaTemperature()
{
  return ha_client_temperature_c();
}

// Returns the current rotary position clamped to the physical detent range.
int currentAreaBrightnessStep()
{
  return constrain(gCurrentBrightnessStep, 0, kDialSteps - 1);
}

// Maps a physical encoder step onto Home Assistant's 0-100 brightness scale.
int stepToBrightnessPercent(int step)
{
  const int clampedStep = constrain(step, 0, kDialSteps - 1);
  return (clampedStep * 100 + ((kDialSteps - 1) / 2)) / (kDialSteps - 1);
}

// Maps a Home Assistant brightness percentage back onto the physical detent range.
int brightnessPercentToStep(int percent)
{
  const int clampedPercent = constrain(percent, 0, 100);
  // Snap HA percentages back onto the physical detent count so UI and knob stay aligned.
  return (clampedPercent * (kDialSteps - 1) + 50) / 100;
}

// Chooses the display backlight level based on day/night state and room brightness.
int targetBacklightPercent()
{
  if (!knob_display_ready()) {
    return 100;
  }
  if (ha_client_has_sun_state() && ha_client_sun_is_down()) {
    // Night mode follows room brightness, but never lets the panel become unreadable.
    return constrain(currentAreaBrightnessPercent(), 5, 100);
  }
  return 100;
}

// Restores the last selected area index from EEPROM if a valid marker is present.
void loadSelectedAreaFromEeprom()
{
  if (EEPROM.read(kAreaIndexAddr) == kAreaIndexMarker) {
    gSelectedAreaIndex = static_cast<size_t>(EEPROM.read(kAreaIndexValueAddr));
  }
}

// Persists the currently selected area index so boot resumes in the same room.
void saveSelectedAreaToEeprom()
{
  EEPROM.write(kAreaIndexAddr, kAreaIndexMarker);
  EEPROM.write(kAreaIndexValueAddr, static_cast<uint8_t>(gSelectedAreaIndex));
  EEPROM.commit();
}

// Applies the saved area selection once HA area data has been loaded.
void applySelectedAreaIfAvailable()
{
  const size_t areaCount = ha_client_area_count();
  if (areaCount == 0) {
    return;
  }
  if (gSelectedAreaIndex >= areaCount) {
    gSelectedAreaIndex = 0;
  }
  if (gSelectedAreaIndex < gAreaListOffset) {
    gAreaListOffset = gSelectedAreaIndex;
  } else if (gSelectedAreaIndex >= (gAreaListOffset + kVisibleAreaRows)) {
    gAreaListOffset = gSelectedAreaIndex - kVisibleAreaRows + 1;
  }
  ha_client_set_selected_area_index(gSelectedAreaIndex);
}

// Queues one detent step in the counter-clockwise direction.
void onKnobLeft(void *, void *) {
  xEventGroupSetBits(gKnobEvents, kEventLeft);
}

// Queues one detent step in the clockwise direction.
void onKnobRight(void *, void *) {
  xEventGroupSetBits(gKnobEvents, kEventRight);
}

// Wakes the dedicated render task to redraw the current screen state.
void requestRender()
{
  if (gRenderTaskHandle != nullptr) {
    // Repeated state changes can coalesce into one redraw on the render core.
    xTaskNotifyGive(gRenderTaskHandle);
  }
}

// Captures current state, draws the active screen, and flushes it to the panel.
void performRender()
{
  gCurrentBrightnessStep = brightnessPercentToStep(currentAreaBrightnessPercent());
  if (gCurrentBrightnessStep > 0) {
    gLastNonZeroBrightnessStep = gCurrentBrightnessStep;
  }
  USBSerial.printf("[area] selected=%u name=%s brightness=%d%%\n",
                   static_cast<unsigned>(gSelectedAreaIndex), currentAreaName().c_str(), currentAreaBrightnessPercent());
  USBSerial.printf("[ha] %s\n", ha_client_status());
  gLastReportedBrightness = currentAreaBrightnessPercent();
  gLastRenderedAreaOn = currentAreaIsOn();
  gLastRenderedHasTemperature = currentAreaHasTemperature();
  gLastRenderedTemperature = currentAreaTemperature();
  gLastRenderedArcColor = ha_client_area_arc_color();

  if (!knob_display_ready()) {
    return;
  }

  Adafruit_GFX &gfx = knob_display_canvas();
  gfx.fillScreen(KNOB_DISPLAY_COLOR_BLACK);
  if (gScreenMode == ScreenMode::Main) {
    drawMainScreen(gfx);
  } else if (gScreenMode == ScreenMode::AreaList) {
    drawAreaListScreen(gfx);
  } else {
    drawColorPickerScreen(gfx);
  }

  knob_display_flush();
}

// Dedicated UI task that serializes all display drawing and flushes.
void renderTask(void *arg)
{
  (void)arg;
  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    performRender();
  }
}

// Draws a rounded rectangular text button used by list and picker actions.
void drawButton(Adafruit_GFX &gfx, int x, int y, int w, int h, const char *label, bool enabled = true)
{
  const uint16_t outline = enabled ? KNOB_DISPLAY_COLOR_CYAN : KNOB_DISPLAY_COLOR_GREY;
  const uint16_t text = enabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY;
  gfx.fillRoundRect(x, y, w, h, 10, KNOB_DISPLAY_COLOR_BLACK);
  gfx.drawRoundRect(x, y, w, h, 10, outline);
  gfx.setTextColor(text);
  gfx.setTextSize(2);
  gfx.setCursor(x + 16, y + 15);
  gfx.print(label);
}

// Draws the outer brightness ring as a filled annular sector.
void drawOuterArc(Adafruit_GFX &gfx, int step)
{
  const int cx = 180;
  const int cy = 180;
  const int outerR = 179;
  const int innerR = 149;
  const int litDegrees = (step * 360 + ((kDialSteps - 1) / 2)) / (kDialSteps - 1);
  const uint16_t arcColor = ha_client_area_arc_color();
  const int outerR2 = outerR * outerR;
  const int innerR2 = innerR * innerR;

  if (litDegrees <= 0) {
    return;
  }

  // Fill the ring as an annular sector so the arc reads as a solid band on the round display.
  for (int y = cy - outerR; y <= cy + outerR; ++y) {
    const int dy = y - cy;
    for (int x = cx - outerR; x <= cx + outerR; ++x) {
      const int dx = x - cx;
      const int radiusSquared = (dx * dx) + (dy * dy);
      if (radiusSquared < innerR2 || radiusSquared > outerR2) {
        continue;
      }

      float angleDegrees = atan2f(static_cast<float>(dy), static_cast<float>(dx)) * 180.0f / PI;
      angleDegrees += 90.0f;
      if (angleDegrees < 0.0f) {
        angleDegrees += 360.0f;
      }

      if (angleDegrees <= static_cast<float>(litDegrees)) {
        gfx.drawPixel(x, y, arcColor);
      }
    }
  }
}

// Draws a circular icon button shell with optional filled active state.
void drawIconButtonCircle(Adafruit_GFX &gfx, int cx, int cy, int radius, bool enabled, bool filled)
{
  const uint16_t outline = enabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY;
  const uint16_t fill = filled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_BLACK;
  constexpr int kBorderThickness = 4;
  gfx.fillCircle(cx, cy, radius, outline);
  gfx.fillCircle(cx, cy, radius - kBorderThickness, fill);
}

// Draws the house icon used for the area selector button.
void drawHouseIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color)
{
  gfx.drawTriangle(cx - 12, cy - 2, cx, cy - 14, cx + 12, cy - 2, color);
  gfx.drawTriangle(cx - 12, cy - 1, cx, cy - 13, cx + 12, cy - 1, color);
  gfx.drawRect(cx - 9, cy - 2, 18, 14, color);
  gfx.drawRect(cx - 8, cy - 1, 16, 12, color);
  gfx.drawRect(cx - 2, cy + 3, 4, 9, color);
  gfx.drawRect(cx - 1, cy + 3, 2, 9, color);
}

// Draws the candle icon used for warm-color mode.
void drawCandleIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color)
{
  const uint16_t flameColor = 0xFCA0;
  gfx.drawRect(cx - 4, cy - 4, 8, 16, color);
  gfx.drawRect(cx - 3, cy - 3, 6, 14, color);
  gfx.drawLine(cx - 1, cy - 6, cx + 1, cy - 6, color);
  gfx.drawLine(cx - 1, cy - 7, cx + 1, cy - 7, color);
  gfx.drawLine(cx, cy - 11, cx + 4, cy - 16, flameColor);
  gfx.drawLine(cx + 4, cy - 16, cx + 2, cy - 9, flameColor);
  gfx.drawLine(cx + 2, cy - 9, cx, cy - 11, flameColor);
  gfx.drawLine(cx + 1, cy - 11, cx + 4, cy - 15, flameColor);
  gfx.drawLine(cx + 4, cy - 15, cx + 2, cy - 9, flameColor);
}

// Draws the top light toggle icon.
void drawPowerLightIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color)
{
  gfx.drawCircle(cx, cy - 2, 9, color);
  gfx.drawCircle(cx, cy - 2, 8, color);
  gfx.drawRect(cx - 4, cy + 6, 8, 7, color);
  gfx.drawRect(cx - 3, cy + 6, 6, 6, color);
}

// Draws the color button as a compact hue wheel inside the circular button frame.
void drawColorWheelButton(Adafruit_GFX &gfx, int cx, int cy, int radius, bool enabled)
{
  drawIconButtonCircle(gfx, cx, cy, radius, enabled, false);
  if (!enabled) {
    return;
  }

  const int fillRadius = radius - 5;
  const int fillRadiusSquared = fillRadius * fillRadius;
  for (int dy = -fillRadius; dy <= fillRadius; ++dy) {
    for (int dx = -fillRadius; dx <= fillRadius; ++dx) {
      const int distanceSquared = (dx * dx) + (dy * dy);
      if (distanceSquared > fillRadiusSquared) {
        continue;
      }

      float hue = atan2f(static_cast<float>(dy), static_cast<float>(dx)) * 180.0f / PI;
      if (hue < 0.0f) {
        hue += 360.0f;
      }
      gfx.drawPixel(cx + dx, cy + dy, hueToRgb565(hue));
    }
  }
}

// Draws the main dashboard screen with arc, area name, temperature, and controls.
void drawMainScreen(Adafruit_GFX &gfx)
{
  gfx.setTextWrap(false);
  const bool controlsEnabled = ha_client_area_count() > 0;
  drawOuterArc(gfx, currentAreaBrightnessStep());

  const bool areaOn = controlsEnabled && currentAreaIsOn() && currentAreaBrightnessPercent() > 0;
  drawIconButtonCircle(gfx, 180, 76, 25, controlsEnabled, areaOn);
  drawPowerLightIcon(gfx, 180, 76, areaOn ? KNOB_DISPLAY_COLOR_BLACK : (controlsEnabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY));

  const String areaLabel = currentAreaName().substring(0, 18);
  drawCenteredText(gfx, areaLabel, 180, 136, areaTitleTextSize(gfx, areaLabel), controlsEnabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY);

  if (controlsEnabled && currentAreaHasTemperature()) {
    drawCenteredText(gfx, String(currentAreaTemperature(), 1) + " C", 180, 198, 3, temperatureTextColor(currentAreaTemperature()));
  } else {
    drawCenteredText(gfx, controlsEnabled ? String(currentAreaBrightnessPercent()) + "%" : String("Waiting..."), 180, 194, controlsEnabled ? 3 : 2, controlsEnabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY);
  }

  drawIconButtonCircle(gfx, 112, 266, 25, controlsEnabled, false);
  drawHouseIcon(gfx, 112, 266, controlsEnabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY);

  drawColorWheelButton(gfx, 180, 266, 25, ha_client_area_supports_color());

  drawIconButtonCircle(gfx, 248, 266, 25, ha_client_area_supports_color_temp(), false);
  drawCandleIcon(gfx, 248, 266, ha_client_area_supports_color_temp() ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY);
}

// Draws the full-screen RGB picker and its transient action buttons.
void drawColorPickerScreen(Adafruit_GFX &gfx)
{
  constexpr int kCenterX = 180;
  constexpr int kCenterY = 176;
  constexpr int kRadius = 144;
  const int radiusSquared = kRadius * kRadius;

  for (int y = kCenterY - kRadius; y <= kCenterY + kRadius; ++y) {
    for (int x = kCenterX - kRadius; x <= kCenterX + kRadius; ++x) {
      const int dx = x - kCenterX;
      const int dy = y - kCenterY;
      const int distanceSquared = (dx * dx) + (dy * dy);
      if (distanceSquared > radiusSquared) {
        continue;
      }

      uint8_t red = 255;
      uint8_t green = 255;
      uint8_t blue = 255;
      pickerColorFromPoint(x, y, &red, &green, &blue);
      gfx.drawPixel(x, y, rgb888To565(red, green, blue));
    }
  }

  gfx.fillCircle(gColorPickerX, gColorPickerY, 8, rgb888To565(gPickerRed, gPickerGreen, gPickerBlue));
  gfx.drawCircle(gColorPickerX, gColorPickerY, 8, KNOB_DISPLAY_COLOR_WHITE);
  gfx.drawCircle(gColorPickerX, gColorPickerY, 9, KNOB_DISPLAY_COLOR_BLACK);

  drawButton(gfx, 286, 18, 40, 32, "X", true);

  if (gColorConfirmVisible) {
    drawButton(gfx, 108, 304, 144, 40, "Confirm", true);
  }
}

// Draws the paged area-selection list.
void drawAreaListScreen(Adafruit_GFX &gfx)
{
  gfx.setTextWrap(false);
  gfx.setTextColor(KNOB_DISPLAY_COLOR_CYAN);
  gfx.setTextSize(3);
  drawCenteredText(gfx, "AREAS", 180, 28, 3, KNOB_DISPLAY_COLOR_CYAN);

  const size_t areaCount = ha_client_area_count();
  const bool canScrollUp = gAreaListOffset > 0;
  const bool canScrollDown = (gAreaListOffset + kVisibleAreaRows) < areaCount;

  drawButton(gfx, 44, 56, 56, 36, "^", canScrollUp);
  drawButton(gfx, 260, 56, 56, 36, "v", canScrollDown);

  for (size_t row = 0; row < kVisibleAreaRows; ++row) {
    const size_t areaIndex = gAreaListOffset + row;
    if (areaIndex >= areaCount) {
      break;
    }

    const int y = 104 + static_cast<int>(row) * 42;
    const bool selected = areaIndex == gSelectedAreaIndex;
    gfx.drawRoundRect(38, y, 284, 32, 10, selected ? KNOB_DISPLAY_COLOR_GREEN : KNOB_DISPLAY_COLOR_GREY);
    if (selected) {
      gfx.fillRoundRect(40, y + 2, 280, 28, 8, KNOB_DISPLAY_COLOR_GREEN);
      gfx.setTextColor(KNOB_DISPLAY_COLOR_BLACK);
    } else {
      gfx.setTextColor(KNOB_DISPLAY_COLOR_WHITE);
    }
    gfx.setTextSize(2);
    gfx.setCursor(58, y + 9);
    gfx.print(ha_client_area(areaIndex).name.substring(0, 18));
  }

  drawButton(gfx, 108, 270, 144, 40, "Back", true);
}

// Returns true when a touch point falls within a rectangle.
bool pointInRect(uint16_t x, uint16_t y, int rx, int ry, int rw, int rh)
{
  return x >= rx && x < (rx + rw) && y >= ry && y < (ry + rh);
}

// Returns true when a touch point falls within a circle.
bool pointInCircle(uint16_t x, uint16_t y, int cx, int cy, int radius)
{
  const int dx = static_cast<int>(x) - cx;
  const int dy = static_cast<int>(y) - cy;
  return (dx * dx) + (dy * dy) <= (radius * radius);
}

// Draws text centered from its actual rendered bounds.
void drawCenteredText(Adafruit_GFX &gfx, const String &text, int centerX, int baselineY, uint8_t textSize, uint16_t color)
{
  int16_t x1 = 0;
  int16_t y1 = 0;
  uint16_t w = 0;
  uint16_t h = 0;
  gfx.setTextSize(textSize);
  gfx.getTextBounds(text, 0, baselineY, &x1, &y1, &w, &h);
  gfx.setTextColor(color);
  gfx.setCursor(centerX - static_cast<int>(w) / 2 - x1, baselineY);
  gfx.print(text);
}

// Chooses the temperature text color based on the configured comfort bands.
uint16_t temperatureTextColor(float temperatureC)
{
  if (temperatureC < 25.0f) {
    return 0x867F;
  }
  if (temperatureC < 33.0f) {
    return 0xF4C0;
  }
  return 0xF980;
}

// Chooses the largest title text size that still fits the circular layout.
uint8_t areaTitleTextSize(Adafruit_GFX &gfx, const String &text)
{
  constexpr int kMaxTitleWidth = 270;
  for (int textSize = 3; textSize >= 1; --textSize) {
    int16_t x1 = 0;
    int16_t y1 = 0;
    uint16_t w = 0;
    uint16_t h = 0;
    gfx.setTextSize(textSize);
    gfx.getTextBounds(text, 0, 136, &x1, &y1, &w, &h);
    if (w < kMaxTitleWidth) {
      return static_cast<uint8_t>(textSize);
    }
  }
  return 1;
}

// Converts a hue angle into an RGB565 color for wheel rendering.
uint16_t hueToRgb565(float hueDegrees)
{
  const float hue = fmodf(hueDegrees, 360.0f) / 60.0f;
  const int sector = static_cast<int>(floorf(hue)) % 6;
  const float fraction = hue - floorf(hue);
  const uint8_t q = static_cast<uint8_t>((1.0f - fraction) * 255.0f);
  const uint8_t t = static_cast<uint8_t>(fraction * 255.0f);

  uint8_t red = 0;
  uint8_t green = 0;
  uint8_t blue = 0;
  switch (sector) {
    case 0: red = 255; green = t; blue = 0; break;
    case 1: red = q; green = 255; blue = 0; break;
    case 2: red = 0; green = 255; blue = t; break;
    case 3: red = 0; green = q; blue = 255; break;
    case 4: red = t; green = 0; blue = 255; break;
    default: red = 255; green = 0; blue = q; break;
  }

  return static_cast<uint16_t>(((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3));
}

// Packs 8-bit RGB into the panel's RGB565 format.
uint16_t rgb888To565(uint8_t red, uint8_t green, uint8_t blue)
{
  return static_cast<uint16_t>(((red & 0xF8) << 8) | ((green & 0xFC) << 3) | (blue >> 3));
}

// Converts a picker point into a saturated RGB color on the wheel.
void pickerColorFromPoint(int x, int y, uint8_t *red, uint8_t *green, uint8_t *blue)
{
  constexpr float kCenterX = 180.0f;
  constexpr float kCenterY = 176.0f;
  constexpr float kRadius = 150.0f;
  const float dx = static_cast<float>(x) - kCenterX;
  const float dy = static_cast<float>(y) - kCenterY;
  const float distance = sqrtf((dx * dx) + (dy * dy));
  const float saturation = constrain(distance / kRadius, 0.0f, 1.0f);
  float hue = atan2f(dy, dx) * 180.0f / PI;
  if (hue < 0.0f) {
    hue += 360.0f;
  }

  const float scaledHue = hue / 60.0f;
  const int sector = static_cast<int>(floorf(scaledHue)) % 6;
  const float fraction = scaledHue - floorf(scaledHue);
  const float p = 1.0f - saturation;
  const float q = 1.0f - (saturation * fraction);
  const float t = 1.0f - (saturation * (1.0f - fraction));

  float r = 1.0f;
  float g = 1.0f;
  float b = 1.0f;
  switch (sector) {
    case 0: r = 1.0f; g = t; b = p; break;
    case 1: r = q; g = 1.0f; b = p; break;
    case 2: r = p; g = 1.0f; b = t; break;
    case 3: r = p; g = q; b = 1.0f; break;
    case 4: r = t; g = p; b = 1.0f; break;
    default: r = 1.0f; g = p; b = q; break;
  }

  *red = static_cast<uint8_t>(r * 255.0f);
  *green = static_cast<uint8_t>(g * 255.0f);
  *blue = static_cast<uint8_t>(b * 255.0f);
}

// Constrains a touch point to the nearest valid point within the color wheel.
bool clampPointToColorWheel(uint16_t *x, uint16_t *y)
{
  constexpr float kCenterX = 180.0f;
  constexpr float kCenterY = 176.0f;
  constexpr float kRadius = 150.0f;
  float dx = static_cast<float>(*x) - kCenterX;
  float dy = static_cast<float>(*y) - kCenterY;
  const float distance = sqrtf((dx * dx) + (dy * dy));
  if (distance <= kRadius) {
    return true;
  }
  if (distance <= 0.0f) {
    return false;
  }
  dx = (dx / distance) * kRadius;
  dy = (dy / distance) * kRadius;
  *x = static_cast<uint16_t>(kCenterX + dx);
  *y = static_cast<uint16_t>(kCenterY + dy);
  return true;
}

// Enters color-picker mode seeded from the room's current HA color.
void enterColorPicker()
{
  // Start from the room's current color so the picker feels like editing, not resetting.
  HARgbColor currentColor = ha_client_area_rgb_color();
  gPickerRed = currentColor.red;
  gPickerGreen = currentColor.green;
  gPickerBlue = currentColor.blue;
  gColorPickerX = 180;
  gColorPickerY = 176;
  gColorSelectionValid = true;
  gColorConfirmVisible = false;
  gLastColorTouchMs = millis();
  gScreenMode = ScreenMode::ColorPicker;
}

// Handles all touch interactions for the main UI, area list, and color picker.
void handleTouch()
{
  uint16_t x = 0;
  uint16_t y = 0;
  const bool down = touch_get(&x, &y);

  if (gScreenMode == ScreenMode::ColorPicker) {
    // Keep the bottom action strip from being interpreted as a wheel drag.
    if (!down) {
      gTouchWasDown = false;
      return;
    }

    if (pointInRect(x, y, 286, 18, 40, 32)) {
        if (!gTouchWasDown) {
          knob_haptics_tick();
          gScreenMode = ScreenMode::Main;
          gColorConfirmVisible = false;
          requestRender();
        }
      gTouchWasDown = true;
      return;
    }

    if (gColorConfirmVisible && pointInRect(x, y, 108, 304, 144, 40)) {
      if (!gTouchWasDown) {
        knob_haptics_tick();
        if (ha_client_set_area_rgb_color(gPickerRed, gPickerGreen, gPickerBlue, currentAreaBrightnessPercent())) {
            USBSerial.printf("[ha] rgb confirm area=%s rgb=(%u,%u,%u)\n",
                             ha_client_selected_area_id().c_str(), gPickerRed, gPickerGreen, gPickerBlue);
        }
        gScreenMode = ScreenMode::Main;
        gColorConfirmVisible = false;
        requestRender();
      }
      gTouchWasDown = true;
      return;
    }

    if (gColorConfirmVisible && y >= 296) {
      gTouchWasDown = true;
      return;
    }

    if (clampPointToColorWheel(&x, &y)) {
      const bool moved = x != gColorPickerX || y != gColorPickerY;
      gColorPickerX = x;
      gColorPickerY = y;
      pickerColorFromPoint(gColorPickerX, gColorPickerY, &gPickerRed, &gPickerGreen, &gPickerBlue);
      gColorSelectionValid = true;
      gColorConfirmVisible = false;
      gLastColorTouchMs = millis();
      if (moved || !gTouchWasDown) {
        requestRender();
      }
    }

    gTouchWasDown = true;
    return;
  }

  if (!down) {
    gTouchWasDown = false;
    return;
  }
  if (gTouchWasDown) {
    return;
  }
  gTouchWasDown = true;

  if (gScreenMode == ScreenMode::Main) {
    if (pointInCircle(x, y, 112, 266, 30)) {
      if (ha_client_area_count() == 0) {
        return;
      }
      knob_haptics_tick();
      gScreenMode = ScreenMode::AreaList;
      if (gSelectedAreaIndex < gAreaListOffset) {
        gAreaListOffset = gSelectedAreaIndex;
      } else if (gSelectedAreaIndex >= (gAreaListOffset + kVisibleAreaRows)) {
        gAreaListOffset = gSelectedAreaIndex - kVisibleAreaRows + 1;
      }
      requestRender();
      return;
    }
    if (pointInCircle(x, y, 180, 266, 30)) {
      if (ha_client_area_supports_color()) {
        knob_haptics_tick();
        enterColorPicker();
        requestRender();
      }
      return;
    }
    if (pointInCircle(x, y, 248, 266, 30)) {
      if (ha_client_area_supports_color_temp()) {
        knob_haptics_tick();
        const int candleBrightness = max(20, currentAreaBrightnessPercent());
        if (ha_client_set_area_candle_mode(candleBrightness)) {
          gCurrentBrightnessStep = brightnessPercentToStep(candleBrightness);
          gLastNonZeroBrightnessStep = max(1, gCurrentBrightnessStep);
          USBSerial.printf("[ha] candle mode area=%s brightness_pct=%d\n",
                           ha_client_selected_area_id().c_str(), candleBrightness);
        }
        requestRender();
      }
      return;
    }
    if (pointInCircle(x, y, 180, 76, 30)) {
      if (ha_client_area_count() == 0) {
        return;
      }
      knob_haptics_tick();
      if (ha_client_light_count() > 0) {
        if (currentAreaIsOn() && currentAreaBrightnessPercent() > 0) {
          if (ha_client_turn_area_off()) {
            gCurrentBrightnessStep = 0;
            USBSerial.printf("[ha] light.turn_off area=%s\n", ha_client_selected_area_id().c_str());
          }
        } else {
          const int restoreStep = max(1, gLastNonZeroBrightnessStep);
          const int brightness = stepToBrightnessPercent(restoreStep);
          if (ha_client_turn_area_on(brightness)) {
            gCurrentBrightnessStep = restoreStep;
            USBSerial.printf("[ha] light.turn_on area=%s brightness_pct=%d restored\n",
                             ha_client_selected_area_id().c_str(), brightness);
          }
        }
      } else {
        if (currentAreaBrightnessPercent() > 0) {
          gFallbackLights[gSelectedLight].brightness = 0;
          gCurrentBrightnessStep = 0;
        } else {
          gCurrentBrightnessStep = max(1, gLastNonZeroBrightnessStep);
          gFallbackLights[gSelectedLight].brightness = stepToBrightnessPercent(gCurrentBrightnessStep);
        }
      }
      requestRender();
      return;
    }
  } else if (gScreenMode == ScreenMode::AreaList) {
    const size_t areaCount = ha_client_area_count();
    if (pointInRect(x, y, 44, 56, 56, 36) && gAreaListOffset > 0) {
      knob_haptics_tick();
      --gAreaListOffset;
      requestRender();
      return;
    }
    if (pointInRect(x, y, 260, 56, 56, 36) && (gAreaListOffset + kVisibleAreaRows) < areaCount) {
      knob_haptics_tick();
      ++gAreaListOffset;
      requestRender();
      return;
    }

    for (size_t row = 0; row < kVisibleAreaRows; ++row) {
      const size_t areaIndex = gAreaListOffset + row;
      if (areaIndex >= areaCount) {
        break;
      }
      const int rowY = 104 + static_cast<int>(row) * 42;
      if (pointInRect(x, y, 38, rowY, 284, 32)) {
        knob_haptics_tick();
        gSelectedAreaIndex = areaIndex;
        ha_client_set_selected_area_index(areaIndex);
        saveSelectedAreaToEeprom();
        gScreenMode = ScreenMode::Main;
        requestRender();
        return;
      }
    }
    if (pointInRect(x, y, 108, 270, 144, 40)) {
      knob_haptics_tick();
      gScreenMode = ScreenMode::Main;
      requestRender();
      return;
    }
  }
}

// Consumes encoder events and translates them into grouped room brightness updates.
void encoderTask(void *arg) {
  while (true) {
    EventBits_t bits = xEventGroupWaitBits(
        gKnobEvents, kEventLeft | kEventRight, pdTRUE, pdFALSE, portMAX_DELAY);

    bool changed = false;
    int step = gCurrentBrightnessStep;

    if (bits & kEventLeft) {
      step = max(0, step - 1);
      knob_haptics_tick();
      changed = true;
    }

    if (bits & kEventRight) {
      step = min(kDialSteps - 1, step + 1);
      knob_haptics_tick();
      changed = true;
    }

    if (changed) {
      gCurrentBrightnessStep = step;
      if (step > 0) {
        gLastNonZeroBrightnessStep = step;
      }
      const int brightness = stepToBrightnessPercent(step);
      if (ha_client_light_count() > 0) {
        // Brightness is applied to the selected area as a grouped HA command.
        if (ha_client_set_area_brightness_percent(brightness)) {
          USBSerial.printf("[ha] light.turn_on area=%s brightness_pct=%d step=%d/%d\n",
                           ha_client_selected_area_id().c_str(), brightness, step, kDialSteps - 1);
        } else {
          USBSerial.printf("[ha] brightness send failed area=%s brightness_pct=%d\n",
                           ha_client_selected_area_id().c_str(), brightness);
        }
      } else {
        gFallbackLights[gSelectedLight].brightness = brightness;
      }
      if (brightness != gLastReportedBrightness) {
        requestRender();
      }
    }
  }
}

}  // namespace

// Initializes USB serial, input devices, HA client, tasks, and persisted area selection.
void setup() {
  USBSerial.begin(115200);
  delay(200);
  EEPROM.begin(kEepromSize);
  loadSelectedAreaFromEeprom();

  USBSerial.println();
  USBSerial.println("ESP32 Home Assistant Knob");
  USBSerial.println("USB encoder bring-up starting...");

  gKnobEvents = xEventGroupCreate();
  if (gKnobEvents == nullptr) {
    USBSerial.println("Failed to create knob event group");
    return;
  }

  xTaskCreatePinnedToCore(renderTask, "renderTask", 8192, nullptr, 1, &gRenderTaskHandle, 1);
  if (gRenderTaskHandle == nullptr) {
    USBSerial.println("Failed to create render task");
    return;
  }

  knob_config_t config = {
      .gpio_encoder_a = kEncoderPinA,
      .gpio_encoder_b = kEncoderPinB,
  };

  gKnob = iot_knob_create(&config);
  if (gKnob == nullptr) {
    USBSerial.println("Failed to create knob driver");
    return;
  }

  if (iot_knob_register_cb(gKnob, KNOB_LEFT, onKnobLeft, nullptr) != ESP_OK ||
      iot_knob_register_cb(gKnob, KNOB_RIGHT, onKnobRight, nullptr) != ESP_OK) {
    USBSerial.println("Failed to register knob callbacks");
    return;
  }

  if (!knob_haptics_begin()) {
    USBSerial.println("Haptics init failed");
    USBSerial.println(knob_haptics_last_error());
  } else {
    USBSerial.println("Haptics ready");
  }

  ha_client_begin();
  touch_init();

  xTaskCreate(encoderTask, "encoderTask", 4096, nullptr, 2, nullptr);
  requestRender();
}

// Runs HA/network updates, deferred display init, touch handling, and render invalidation.
void loop() {
  ha_client_loop();
  if (!gDisplayInitAttempted && WiFi.status() == WL_CONNECTED) {
    gDisplayInitAttempted = true;
    if (!knob_display_begin()) {
      USBSerial.println("Display init failed");
    } else {
      USBSerial.println("Display ready");
      requestRender();
    }
  }
  handleTouch();
  const String status = ha_client_status();
  const size_t currentHaLightCount = ha_client_light_count();
  const size_t currentHaAreaCount = ha_client_area_count();
  const int currentBrightness = currentAreaBrightnessPercent();
  const bool currentAreaOn = currentAreaIsOn();
  const bool currentHasTemperature = currentAreaHasTemperature();
  const float currentTemperature = currentAreaTemperature();
  const uint16_t currentArcColor = ha_client_area_arc_color();
  bool needsRender = false;
  if (gScreenMode == ScreenMode::ColorPicker && gColorSelectionValid && !gColorConfirmVisible &&
      !touch_get(nullptr, nullptr) && (millis() - gLastColorTouchMs) >= 500) {
    gColorConfirmVisible = true;
    needsRender = true;
  }
  if (currentHaAreaCount != gLastHaAreaCount) {
    gLastHaAreaCount = currentHaAreaCount;
    applySelectedAreaIfAvailable();
    needsRender = true;
  }
  if (status != gLastHaStatus || currentHaLightCount != gLastHaLightCount) {
    gLastHaStatus = status;
    gLastHaLightCount = currentHaLightCount;
    needsRender = true;
  }
  if (currentBrightness != gLastReportedBrightness ||
      currentAreaOn != gLastRenderedAreaOn ||
      currentHasTemperature != gLastRenderedHasTemperature ||
      (currentHasTemperature && fabsf(currentTemperature - gLastRenderedTemperature) >= 0.05f) ||
      currentArcColor != gLastRenderedArcColor) {
    needsRender = true;
  }
  if (needsRender) {
    requestRender();
  }

  const int backlightPercent = targetBacklightPercent();
  if (backlightPercent != gLastBacklightPercent) {
    gLastBacklightPercent = backlightPercent;
    knob_display_set_backlight_percent(static_cast<uint8_t>(backlightPercent));
  }
  delay(100);
}
