#include <Arduino.h>
#include <Adafruit_GFX.h>
#include <EEPROM.h>
#include <math.h>
#include <WiFi.h>
#include "esp_heap_caps.h"
#include "HWCDC.h"
#include "bidi_switch_knob.h"
#include "cst816.h"
#include "ha_config.h"
#include "ha_client.h"
#include "knob_haptics.h"
#include "knob_display.h"

namespace {

constexpr uint8_t kEncoderPinA = 8;
constexpr uint8_t kEncoderPinB = 7;
constexpr uint8_t kBatterySensePin = 1;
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

enum class ColorPickerMode {
  RgbWheel,
  WhiteTemperature,
};

enum class CachedIconButton {
  PowerOn,
  PowerOff,
  PowerDisabled,
  HouseEnabled,
  HouseDisabled,
  ColorEnabled,
  ColorDisabled,
  CandleEnabled,
  CandleDisabled,
  Count,
};

enum class CachedTextButton {
  Close,
  Confirm,
  Back,
  UpEnabled,
  UpDisabled,
  DownEnabled,
  DownDisabled,
  ColorExit,
  ColorApply,
  Count,
};

struct LightState {
  const char *name;
  int brightness;
};

struct ArcSpanRow {
  int16_t x1;
  uint16_t len1;
  int16_t x2;
  uint16_t len2;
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
int gLastRenderedBatteryPercent = -1;
bool gLastRenderedBatteryCharging = false;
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
ColorPickerMode gColorPickerMode = ColorPickerMode::RgbWheel;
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
uint16_t gWhitePickerKelvin = 4000;
uint16_t gWhitePickerMinKelvin = 2200;
uint16_t gWhitePickerMaxKelvin = 6500;
HARgbColor gOriginalPickerColor = {255, 192, 0, false};
HAWhiteTemperature gOriginalWhiteTemperature = {0, 2200, 6500, false};
bool gPickerRgbPreviewChanged = false;
bool gPickerWhitePreviewChanged = false;
unsigned long gLastColorTouchMs = 0;
unsigned long gLastBatterySampleMs = 0;
float gBatteryVoltage = 0.0f;
int gBatteryPercent = -1;

constexpr EventBits_t kEventLeft = 1 << 0;
constexpr EventBits_t kEventRight = 1 << 1;
constexpr int kArcCenterX = 180;
constexpr int kArcCenterY = 180;
constexpr int kArcOuterRadius = 179;
constexpr int kArcInnerRadius = 149;
constexpr int kArcCacheRowCount = (kArcOuterRadius * 2) + 1;
constexpr int kMainButtonRadius = 25;
constexpr int kMainButtonBitmapSize = (kMainButtonRadius * 2) + 1;
constexpr int kPowerButtonRadius = 35;
constexpr int kPowerButtonTopY = 51;
constexpr int kPowerButtonCenterX = 180;
constexpr int kPowerButtonCenterY = kPowerButtonTopY + kPowerButtonRadius;
constexpr int kColorPickerCenterX = 180;
constexpr int kColorPickerCenterY = 176;
constexpr int kColorPickerRadius = 144;
constexpr int kColorPickerBitmapSize = (kColorPickerRadius * 2) + 1;
constexpr int kColorPickerBitmapX = kColorPickerCenterX - kColorPickerRadius;
constexpr int kColorPickerBitmapY = kColorPickerCenterY - kColorPickerRadius;
constexpr int kColorPickerActionButtonWidth = 84;
constexpr int kColorPickerActionButtonHeight = 40;
constexpr int kColorPickerExitButtonX = 88;
constexpr int kColorPickerConfirmButtonX = 188;
constexpr int kColorPickerActionButtonsY = 288;
constexpr int kColorModeToggleY = 18;
constexpr int kColorModeToggleWidth = 96;
constexpr int kColorModeToggleHeight = 30;
constexpr int kColorModeToggleColorX = 72;
constexpr int kColorModeToggleWhiteX = 192;
constexpr int kColorModeToggleTouchPadding = 10;
constexpr int kWhiteSliderX = 68;
constexpr int kWhiteSliderY = 174;
constexpr int kWhiteSliderWidth = 224;
constexpr int kWhiteSliderHeight = 20;
constexpr int kWhiteSliderTouchPadding = 18;
constexpr int kColorPickerActionButtonTouchPadding = 16;
constexpr int kMainScreenButtonTouchPadding = 8;
constexpr unsigned long kBatterySampleIntervalMs = 5000;
constexpr float kBatteryMinVoltage = 3.20f;
constexpr float kBatteryMaxVoltage = 4.20f;
constexpr float kBatteryChargingThresholdVoltage = 4.20f;

ArcSpanRow *gCachedArcRows[kDialSteps] = {};
uint16_t *gCachedColorPickerBitmap = nullptr;
GFXcanvas16 *gCachedIconButtons[static_cast<size_t>(CachedIconButton::Count)] = {};
GFXcanvas16 *gCachedTextButtons[static_cast<size_t>(CachedTextButton::Count)] = {};

#if HA_ENABLE_USB_SERIAL_DEBUG
HWCDC USBSerial;

inline void debugSerialBegin(unsigned long baudRate)
{
  USBSerial.begin(baudRate);
}

inline void debugPrintln()
{
  USBSerial.println();
}

template <typename T>
inline void debugPrintln(const T &value)
{
  USBSerial.println(value);
}

template <typename... Args>
inline void debugPrintf(const char *format, Args... args)
{
  USBSerial.printf(format, args...);
}
#else
inline void debugSerialBegin(unsigned long)
{
}

inline void debugPrintln()
{
}

template <typename T>
inline void debugPrintln(const T &)
{
}

template <typename... Args>
inline void debugPrintf(const char *, Args...)
{
}
#endif

void requestRender();
void renderTask(void *arg);
void performRender();
void encoderTask(void *arg);
void drawOuterArc(Adafruit_GFX &gfx, int step);
void drawMainScreen(Adafruit_GFX &gfx);
void drawAreaListScreen(Adafruit_GFX &gfx);
void drawColorPickerScreen(Adafruit_GFX &gfx);
void drawBatteryIndicator(Adafruit_GFX &gfx, int centerX, int topY, int percent);
void drawChargingBolt(Adafruit_GFX &gfx, int x, int y, uint16_t color);
void drawIconButtonCircle(Adafruit_GFX &gfx, int cx, int cy, int radius, bool enabled, bool filled = false);
void drawHouseIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawCandleIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawPowerLightIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawLargePowerLightIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color);
void drawColorWheelButton(Adafruit_GFX &gfx, int cx, int cy, int radius, bool enabled);
void drawColorPickerModeButton(Adafruit_GFX &gfx, int x, int y, int width, int height, const char *label, bool selected);
void drawWhiteTemperatureSlider(Adafruit_GFX &gfx);
GFXcanvas16 *createButtonCacheCanvas(uint16_t width, uint16_t height);
bool ensureOuterArcCached(int step);
bool ensureColorPickerCached();
bool ensureIconButtonCached(CachedIconButton button);
bool ensureTextButtonCached(CachedTextButton button);
void drawCachedIconButton(Adafruit_GFX &gfx, int centerX, int centerY, CachedIconButton button);
void drawCachedTextButton(Adafruit_GFX &gfx, int x, int y, CachedTextButton button);
bool pointInCircle(uint16_t x, uint16_t y, int cx, int cy, int radius);
bool pointInExpandedRect(uint16_t x, uint16_t y, int rx, int ry, int rw, int rh, int padding);
void drawCenteredText(Adafruit_GFX &gfx, const String &text, int centerX, int baselineY, uint8_t textSize, uint16_t color);
uint16_t temperatureTextColor(float temperatureC);
uint8_t areaTitleTextSize(Adafruit_GFX &gfx, const String &text);
uint16_t hueToRgb565(float hueDegrees);
uint16_t rgb888To565(uint8_t red, uint8_t green, uint8_t blue);
void pickerColorFromPoint(int x, int y, uint8_t *red, uint8_t *green, uint8_t *blue);
uint16_t whiteTemperatureColor565(uint16_t kelvin, uint16_t minKelvin, uint16_t maxKelvin);
uint16_t whiteTemperatureKelvinFromSliderX(int x);
int whiteTemperatureSliderXFromKelvin(uint16_t kelvin);
bool clampPointToColorWheel(uint16_t *x, uint16_t *y);
bool previewCurrentColorPickerSelection();
void restoreOriginalColorPickerSelection();
void enterColorPicker();
void handleTouch();
void initBatteryMonitor();
void updateBatteryState();
void loadSelectedAreaFromEeprom();
void saveSelectedAreaToEeprom();
void applySelectedAreaIfAvailable();
int currentAreaBrightnessStep();
int stepToBrightnessPercent(int step);

// Converts the measured battery voltage into a simple Li-ion percentage estimate.
int batteryPercentFromVoltage(float voltage)
{
  const float normalized = constrain((voltage - kBatteryMinVoltage) / (kBatteryMaxVoltage - kBatteryMinVoltage), 0.0f, 1.0f);
  return static_cast<int>((normalized * 100.0f) + 0.5f);
}

// Configures the battery-sense ADC path using the same assumptions as the board ADC example.
void initBatteryMonitor()
{
  analogReadResolution(12);
  analogSetPinAttenuation(kBatterySensePin, ADC_11db);
  updateBatteryState();
}

// Samples the battery divider on GPIO1 and caches both voltage and percentage.
void updateBatteryState()
{
  const unsigned long now = millis();
  if (gBatteryPercent >= 0 && (now - gLastBatterySampleMs) < kBatterySampleIntervalMs) {
    return;
  }

  long millivoltsSum = 0;
  constexpr int kBatterySampleCount = 8;
  for (int i = 0; i < kBatterySampleCount; ++i) {
    millivoltsSum += analogReadMilliVolts(kBatterySensePin);
  }

  const float sensedMillivolts = static_cast<float>(millivoltsSum) / static_cast<float>(kBatterySampleCount);
  gBatteryVoltage = (sensedMillivolts * 2.0f) / 1000.0f;
  gBatteryPercent = batteryPercentFromVoltage(gBatteryVoltage);
  gLastBatterySampleMs = now;
}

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
  debugPrintf("[area] selected=%u name=%s brightness=%d%%\n",
              static_cast<unsigned>(gSelectedAreaIndex), currentAreaName().c_str(), currentAreaBrightnessPercent());
  debugPrintf("[ha] %s\n", ha_client_status());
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
  int16_t textX1 = 0;
  int16_t textY1 = 0;
  uint16_t textW = 0;
  uint16_t textH = 0;
  gfx.getTextBounds(label, 0, 0, &textX1, &textY1, &textW, &textH);
  const int cursorX = x + (w - static_cast<int>(textW)) / 2 - textX1;
  const int cursorY = y + (h - static_cast<int>(textH)) / 2 - textY1;
  gfx.setCursor(cursorX, cursorY);
  gfx.print(label);
}

// Allocates a small off-screen canvas used to cache static button artwork.
GFXcanvas16 *createButtonCacheCanvas(uint16_t width, uint16_t height)
{
  GFXcanvas16 *canvas = new GFXcanvas16(width, height);
  if (canvas == nullptr || canvas->getBuffer() == nullptr) {
    delete canvas;
    return nullptr;
  }

  canvas->fillScreen(KNOB_DISPLAY_COLOR_BLACK);
  return canvas;
}

// Builds scanline spans for a brightness step so later renders can use fast horizontal lines.
bool ensureOuterArcCached(int step)
{
  const int clampedStep = constrain(step, 0, kDialSteps - 1);
  if (clampedStep <= 0) {
    return true;
  }

  ArcSpanRow *&rows = gCachedArcRows[clampedStep];
  if (rows != nullptr) {
    return true;
  }

  rows = static_cast<ArcSpanRow *>(heap_caps_calloc(
      static_cast<size_t>(kArcCacheRowCount), sizeof(ArcSpanRow), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (rows == nullptr) {
    return false;
  }

  const int litDegrees = (clampedStep * 360 + ((kDialSteps - 1) / 2)) / (kDialSteps - 1);
  const int outerR2 = kArcOuterRadius * kArcOuterRadius;
  const int innerR2 = kArcInnerRadius * kArcInnerRadius;

  for (int row = 0; row < kArcCacheRowCount; ++row) {
    const int y = (kArcCenterY - kArcOuterRadius) + row;
    const int dy = y - kArcCenterY;
    bool inRun = false;
    int runStart = 0;
    int runCount = 0;

    for (int x = kArcCenterX - kArcOuterRadius; x <= kArcCenterX + kArcOuterRadius; ++x) {
      const int dx = x - kArcCenterX;
      const int radiusSquared = (dx * dx) + (dy * dy);
      bool lit = false;
      if (radiusSquared >= innerR2 && radiusSquared <= outerR2) {
        float angleDegrees = atan2f(static_cast<float>(dy), static_cast<float>(dx)) * 180.0f / PI;
        angleDegrees += 90.0f;
        if (angleDegrees < 0.0f) {
          angleDegrees += 360.0f;
        }
        lit = angleDegrees <= static_cast<float>(litDegrees);
      }

      if (lit && !inRun) {
        inRun = true;
        runStart = x;
      } else if (!lit && inRun) {
        const uint16_t runLength = static_cast<uint16_t>(x - runStart);
        if (runCount == 0) {
          rows[row].x1 = static_cast<int16_t>(runStart);
          rows[row].len1 = runLength;
        } else if (runCount == 1) {
          rows[row].x2 = static_cast<int16_t>(runStart);
          rows[row].len2 = runLength;
        }
        ++runCount;
        inRun = false;
      }
    }

    if (inRun) {
      const uint16_t runLength = static_cast<uint16_t>((kArcCenterX + kArcOuterRadius + 1) - runStart);
      if (runCount == 0) {
        rows[row].x1 = static_cast<int16_t>(runStart);
        rows[row].len1 = runLength;
      } else if (runCount == 1) {
        rows[row].x2 = static_cast<int16_t>(runStart);
        rows[row].len2 = runLength;
      }
    }
  }

  return true;
}

// Builds the static RGB picker wheel once so later renders can blit it directly.
bool ensureColorPickerCached()
{
  if (gCachedColorPickerBitmap != nullptr) {
    return true;
  }

  const size_t pixelCount = static_cast<size_t>(kColorPickerBitmapSize) * static_cast<size_t>(kColorPickerBitmapSize);
  gCachedColorPickerBitmap = static_cast<uint16_t *>(heap_caps_malloc(pixelCount * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (gCachedColorPickerBitmap == nullptr) {
    return false;
  }

  for (size_t index = 0; index < pixelCount; ++index) {
    gCachedColorPickerBitmap[index] = KNOB_DISPLAY_COLOR_BLACK;
  }

  const int radiusSquared = kColorPickerRadius * kColorPickerRadius;
  for (int y = 0; y < kColorPickerBitmapSize; ++y) {
    const int screenY = kColorPickerBitmapY + y;
    const int dy = screenY - kColorPickerCenterY;
    for (int x = 0; x < kColorPickerBitmapSize; ++x) {
      const int screenX = kColorPickerBitmapX + x;
      const int dx = screenX - kColorPickerCenterX;
      const int distanceSquared = (dx * dx) + (dy * dy);
      if (distanceSquared > radiusSquared) {
        continue;
      }

      uint8_t red = 255;
      uint8_t green = 255;
      uint8_t blue = 255;
      pickerColorFromPoint(screenX, screenY, &red, &green, &blue);
      gCachedColorPickerBitmap[static_cast<size_t>(y) * kColorPickerBitmapSize + x] = rgb888To565(red, green, blue);
    }
  }

  return true;
}

// Creates and stores a cached bitmap for one of the fixed circular dashboard buttons.
bool ensureIconButtonCached(CachedIconButton button)
{
  GFXcanvas16 *&canvas = gCachedIconButtons[static_cast<size_t>(button)];
  if (canvas != nullptr) {
    return true;
  }

  canvas = createButtonCacheCanvas(kMainButtonBitmapSize, kMainButtonBitmapSize);
  if (canvas == nullptr) {
    return false;
  }

  constexpr int kCenter = kMainButtonRadius;
  switch (button) {
    case CachedIconButton::PowerOn:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, true, true);
      drawPowerLightIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_BLACK);
      break;
    case CachedIconButton::PowerOff:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, true, false);
      drawPowerLightIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_WHITE);
      break;
    case CachedIconButton::PowerDisabled:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, false, false);
      drawPowerLightIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_GREY);
      break;
    case CachedIconButton::HouseEnabled:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, true, false);
      drawHouseIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_WHITE);
      break;
    case CachedIconButton::HouseDisabled:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, false, false);
      drawHouseIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_GREY);
      break;
    case CachedIconButton::ColorEnabled:
      drawColorWheelButton(*canvas, kCenter, kCenter, kMainButtonRadius, true);
      break;
    case CachedIconButton::ColorDisabled:
      drawColorWheelButton(*canvas, kCenter, kCenter, kMainButtonRadius, false);
      break;
    case CachedIconButton::CandleEnabled:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, true, false);
      drawCandleIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_WHITE);
      break;
    case CachedIconButton::CandleDisabled:
      drawIconButtonCircle(*canvas, kCenter, kCenter, kMainButtonRadius, false, false);
      drawCandleIcon(*canvas, kCenter, kCenter, KNOB_DISPLAY_COLOR_GREY);
      break;
    default:
      return false;
  }

  return true;
}

// Creates and stores a cached bitmap for one of the fixed rectangular action buttons.
bool ensureTextButtonCached(CachedTextButton button)
{
  GFXcanvas16 *&canvas = gCachedTextButtons[static_cast<size_t>(button)];
  if (canvas != nullptr) {
    return true;
  }

  int width = 0;
  int height = 0;
  switch (button) {
    case CachedTextButton::Close:
      width = 40;
      height = 32;
      break;
    case CachedTextButton::Confirm:
    case CachedTextButton::Back:
      width = 144;
      height = 40;
      break;
    case CachedTextButton::UpEnabled:
    case CachedTextButton::UpDisabled:
    case CachedTextButton::DownEnabled:
    case CachedTextButton::DownDisabled:
      width = 56;
      height = 36;
      break;
    case CachedTextButton::ColorExit:
    case CachedTextButton::ColorApply:
      width = kColorPickerActionButtonWidth;
      height = kColorPickerActionButtonHeight;
      break;
    default:
      return false;
  }

  canvas = createButtonCacheCanvas(static_cast<uint16_t>(width), static_cast<uint16_t>(height));
  if (canvas == nullptr) {
    return false;
  }

  switch (button) {
    case CachedTextButton::Close:
      drawButton(*canvas, 0, 0, width, height, "X", true);
      break;
    case CachedTextButton::Confirm:
      drawButton(*canvas, 0, 0, width, height, "Confirm", true);
      break;
    case CachedTextButton::Back:
      drawButton(*canvas, 0, 0, width, height, "Back", true);
      break;
    case CachedTextButton::UpEnabled:
      drawButton(*canvas, 0, 0, width, height, "^", true);
      break;
    case CachedTextButton::UpDisabled:
      drawButton(*canvas, 0, 0, width, height, "^", false);
      break;
    case CachedTextButton::DownEnabled:
      drawButton(*canvas, 0, 0, width, height, "v", true);
      break;
    case CachedTextButton::DownDisabled:
      drawButton(*canvas, 0, 0, width, height, "v", false);
      break;
    case CachedTextButton::ColorExit:
      drawButton(*canvas, 0, 0, width, height, "Back", true);
      break;
    case CachedTextButton::ColorApply:
      drawButton(*canvas, 0, 0, width, height, "Apply", true);
      break;
    default:
      return false;
  }

  return true;
}

// Draws a previously cached circular button, falling back to live drawing if allocation failed.
void drawCachedIconButton(Adafruit_GFX &gfx, int centerX, int centerY, CachedIconButton button)
{
  (void)gfx;
  if (ensureIconButtonCached(button)) {
    knob_display_blit_rgb565(centerX - kMainButtonRadius, centerY - kMainButtonRadius,
                             kMainButtonBitmapSize, kMainButtonBitmapSize,
                             gCachedIconButtons[static_cast<size_t>(button)]->getBuffer());
    return;
  }

  switch (button) {
    case CachedIconButton::PowerOn:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, true, true);
      drawPowerLightIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_BLACK);
      break;
    case CachedIconButton::PowerOff:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, true, false);
      drawPowerLightIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_WHITE);
      break;
    case CachedIconButton::PowerDisabled:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, false, false);
      drawPowerLightIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_GREY);
      break;
    case CachedIconButton::HouseEnabled:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, true, false);
      drawHouseIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_WHITE);
      break;
    case CachedIconButton::HouseDisabled:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, false, false);
      drawHouseIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_GREY);
      break;
    case CachedIconButton::ColorEnabled:
      drawColorWheelButton(gfx, centerX, centerY, kMainButtonRadius, true);
      break;
    case CachedIconButton::ColorDisabled:
      drawColorWheelButton(gfx, centerX, centerY, kMainButtonRadius, false);
      break;
    case CachedIconButton::CandleEnabled:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, true, false);
      drawCandleIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_WHITE);
      break;
    case CachedIconButton::CandleDisabled:
      drawIconButtonCircle(gfx, centerX, centerY, kMainButtonRadius, false, false);
      drawCandleIcon(gfx, centerX, centerY, KNOB_DISPLAY_COLOR_GREY);
      break;
    default:
      break;
  }
}

// Draws a previously cached rectangular action button.
void drawCachedTextButton(Adafruit_GFX &gfx, int x, int y, CachedTextButton button)
{
  (void)gfx;
  if (ensureTextButtonCached(button)) {
    GFXcanvas16 *canvas = gCachedTextButtons[static_cast<size_t>(button)];
    knob_display_blit_rgb565(x, y, static_cast<uint16_t>(canvas->width()), static_cast<uint16_t>(canvas->height()),
                             canvas->getBuffer());
    return;
  }

  switch (button) {
    case CachedTextButton::Close:
      drawButton(gfx, x, y, 40, 32, "X", true);
      break;
    case CachedTextButton::Confirm:
      drawButton(gfx, x, y, 144, 40, "Confirm", true);
      break;
    case CachedTextButton::Back:
      drawButton(gfx, x, y, 144, 40, "Back", true);
      break;
    case CachedTextButton::UpEnabled:
      drawButton(gfx, x, y, 56, 36, "^", true);
      break;
    case CachedTextButton::UpDisabled:
      drawButton(gfx, x, y, 56, 36, "^", false);
      break;
    case CachedTextButton::DownEnabled:
      drawButton(gfx, x, y, 56, 36, "v", true);
      break;
    case CachedTextButton::DownDisabled:
      drawButton(gfx, x, y, 56, 36, "v", false);
      break;
    case CachedTextButton::ColorExit:
      drawButton(gfx, x, y, kColorPickerActionButtonWidth, kColorPickerActionButtonHeight, "Back", true);
      break;
    case CachedTextButton::ColorApply:
      drawButton(gfx, x, y, kColorPickerActionButtonWidth, kColorPickerActionButtonHeight, "Apply", true);
      break;
    default:
      break;
  }
}

// Draws the outer brightness ring as a filled annular sector.
void drawOuterArc(Adafruit_GFX &gfx, int step)
{
  const int clampedStep = constrain(step, 0, kDialSteps - 1);
  const int litDegrees = (clampedStep * 360 + ((kDialSteps - 1) / 2)) / (kDialSteps - 1);
  const uint16_t arcColor = ha_client_area_arc_color();

  if (litDegrees <= 0) {
    return;
  }

  if (ensureOuterArcCached(clampedStep)) {
    const ArcSpanRow *rows = gCachedArcRows[clampedStep];
    if (rows != nullptr) {
      for (int row = 0; row < kArcCacheRowCount; ++row) {
        const int y = (kArcCenterY - kArcOuterRadius) + row;
        if (rows[row].len1 > 0) {
          gfx.drawFastHLine(rows[row].x1, y, rows[row].len1, arcColor);
        }
        if (rows[row].len2 > 0) {
          gfx.drawFastHLine(rows[row].x2, y, rows[row].len2, arcColor);
        }
      }
      return;
    }
  }

  const int outerR2 = kArcOuterRadius * kArcOuterRadius;
  const int innerR2 = kArcInnerRadius * kArcInnerRadius;

  // Fill the ring as an annular sector so the arc reads as a solid band on the round display.
  for (int y = kArcCenterY - kArcOuterRadius; y <= kArcCenterY + kArcOuterRadius; ++y) {
    const int dy = y - kArcCenterY;
    for (int x = kArcCenterX - kArcOuterRadius; x <= kArcCenterX + kArcOuterRadius; ++x) {
      const int dx = x - kArcCenterX;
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

// Draws a scaled-up power icon for the larger main on/off button.
void drawLargePowerLightIcon(Adafruit_GFX &gfx, int cx, int cy, uint16_t color)
{
  gfx.drawCircle(cx, cy - 3, 13, color);
  gfx.drawCircle(cx, cy - 3, 12, color);
  gfx.drawRect(cx - 6, cy + 8, 12, 10, color);
  gfx.drawRect(cx - 5, cy + 8, 10, 9, color);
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
  drawIconButtonCircle(gfx, kPowerButtonCenterX, kPowerButtonCenterY, kPowerButtonRadius,
                       controlsEnabled, areaOn && controlsEnabled);
  drawLargePowerLightIcon(gfx, kPowerButtonCenterX, kPowerButtonCenterY,
                          !controlsEnabled ? KNOB_DISPLAY_COLOR_GREY :
                          (areaOn ? KNOB_DISPLAY_COLOR_BLACK : KNOB_DISPLAY_COLOR_WHITE));

  const String areaLabel = currentAreaName().substring(0, 18);
  drawCenteredText(gfx, areaLabel, 180, 136, areaTitleTextSize(gfx, areaLabel), controlsEnabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY);

  if (controlsEnabled && currentAreaHasTemperature()) {
    drawCenteredText(gfx, String(currentAreaTemperature(), 1) + " C", 180, 198, 3, temperatureTextColor(currentAreaTemperature()));
  } else {
    drawCenteredText(gfx, controlsEnabled ? String(currentAreaBrightnessPercent()) + "%" : String("Waiting..."), 180, 194, controlsEnabled ? 3 : 2, controlsEnabled ? KNOB_DISPLAY_COLOR_WHITE : KNOB_DISPLAY_COLOR_GREY);
  }

  drawCachedIconButton(gfx, 112, 266,
                       controlsEnabled ? CachedIconButton::HouseEnabled : CachedIconButton::HouseDisabled);

  drawCachedIconButton(gfx, 180, 266,
                       ha_client_area_supports_color() ? CachedIconButton::ColorEnabled : CachedIconButton::ColorDisabled);
  drawBatteryIndicator(gfx, 180, 298, gBatteryPercent);

  drawCachedIconButton(gfx, 248, 266,
                       ha_client_area_supports_color_temp() ? CachedIconButton::CandleEnabled : CachedIconButton::CandleDisabled);
}

// Draws a compact battery icon and percentage label under the RGB button.
void drawBatteryIndicator(Adafruit_GFX &gfx, int centerX, int topY, int percent)
{
  if (percent < 0) {
    return;
  }

  const int clampedPercent = constrain(percent, 0, 100);
  const int bodyWidth = 24;
  const int bodyHeight = 10;
  const int tipWidth = 3;
  const int x = centerX - (bodyWidth / 2);
  const int fillWidth = map(clampedPercent, 0, 100, 0, bodyWidth - 4);
  const bool charging = gBatteryVoltage > kBatteryChargingThresholdVoltage;
  const uint16_t outlineColor = clampedPercent > 20 ? KNOB_DISPLAY_COLOR_WHITE : 0xF980;
  const uint16_t fillColor = clampedPercent > 50 ? 0x3666 : (clampedPercent > 20 ? 0xFD20 : 0xF980);
  const uint16_t textColor = charging ? 0x3666 : KNOB_DISPLAY_COLOR_WHITE;

  gfx.drawRoundRect(x, topY, bodyWidth, bodyHeight, 3, outlineColor);
  gfx.fillRect(x + bodyWidth, topY + 3, tipWidth, bodyHeight - 6, outlineColor);
  if (fillWidth > 0) {
    gfx.fillRoundRect(x + 2, topY + 2, fillWidth, bodyHeight - 4, 2, fillColor);
  }

  const String batteryText = String(gBatteryVoltage, 1) + "V";
  if (charging) {
    int16_t textX1 = 0;
    int16_t textY1 = 0;
    uint16_t textW = 0;
    uint16_t textH = 0;
    gfx.setTextSize(1);
    gfx.getTextBounds(batteryText, 0, 0, &textX1, &textY1, &textW, &textH);
    const int groupWidth = 8 + 3 + static_cast<int>(textW);
    const int groupStartX = centerX - (groupWidth / 2);
    drawChargingBolt(gfx, groupStartX, topY + 14, textColor);
    gfx.setTextColor(textColor);
    const int textCursorX = groupStartX + 11 - textX1;
    const int textCursorY = topY + 21 - textY1;
    gfx.setCursor(textCursorX, textCursorY);
    gfx.print(batteryText);
    return;
  }

  drawCenteredText(gfx, batteryText, centerX, topY + 21, 1, textColor);
}

// Draws a compact lightning bolt used to indicate active charging.
void drawChargingBolt(Adafruit_GFX &gfx, int x, int y, uint16_t color)
{
  gfx.drawLine(x + 4, y, x + 1, y + 5, color);
  gfx.drawLine(x + 1, y + 5, x + 4, y + 5, color);
  gfx.drawLine(x + 4, y + 5, x + 2, y + 10, color);
  gfx.drawLine(x + 2, y + 10, x + 7, y + 4, color);
  gfx.drawLine(x + 7, y + 4, x + 4, y + 4, color);
  gfx.drawLine(x + 4, y + 4, x + 6, y, color);
}

// Draws the full-screen RGB picker and its transient action buttons.
void drawColorPickerScreen(Adafruit_GFX &gfx)
{
  const bool supportsWhiteMode = ha_client_area_supports_color_temp();
  if (!supportsWhiteMode && gColorPickerMode == ColorPickerMode::WhiteTemperature) {
    gColorPickerMode = ColorPickerMode::RgbWheel;
  }

  if (gColorPickerMode == ColorPickerMode::RgbWheel) {
    if (ensureColorPickerCached()) {
      knob_display_blit_rgb565(kColorPickerBitmapX, kColorPickerBitmapY,
                               kColorPickerBitmapSize, kColorPickerBitmapSize,
                               gCachedColorPickerBitmap);
    } else {
      const int radiusSquared = kColorPickerRadius * kColorPickerRadius;
      for (int y = kColorPickerBitmapY; y <= (kColorPickerBitmapY + (kColorPickerBitmapSize - 1)); ++y) {
        for (int x = kColorPickerBitmapX; x <= (kColorPickerBitmapX + (kColorPickerBitmapSize - 1)); ++x) {
          const int dx = x - kColorPickerCenterX;
          const int dy = y - kColorPickerCenterY;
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
    }

    gfx.fillCircle(gColorPickerX, gColorPickerY, 8, rgb888To565(gPickerRed, gPickerGreen, gPickerBlue));
    gfx.drawCircle(gColorPickerX, gColorPickerY, 8, KNOB_DISPLAY_COLOR_WHITE);
    gfx.drawCircle(gColorPickerX, gColorPickerY, 9, KNOB_DISPLAY_COLOR_BLACK);
  } else {
    drawWhiteTemperatureSlider(gfx);
  }

  if (supportsWhiteMode) {
    drawColorPickerModeButton(gfx, kColorModeToggleColorX, kColorModeToggleY,
                              kColorModeToggleWidth, kColorModeToggleHeight,
                              "Color", gColorPickerMode == ColorPickerMode::RgbWheel);
    drawColorPickerModeButton(gfx, kColorModeToggleWhiteX, kColorModeToggleY,
                              kColorModeToggleWidth, kColorModeToggleHeight,
                              "White", gColorPickerMode == ColorPickerMode::WhiteTemperature);
  }

  if (gColorConfirmVisible) {
    drawCachedTextButton(gfx, kColorPickerExitButtonX, kColorPickerActionButtonsY, CachedTextButton::ColorExit);
    drawCachedTextButton(gfx, kColorPickerConfirmButtonX, kColorPickerActionButtonsY, CachedTextButton::ColorApply);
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

  drawCachedTextButton(gfx, 44, 56, canScrollUp ? CachedTextButton::UpEnabled : CachedTextButton::UpDisabled);
  drawCachedTextButton(gfx, 260, 56, canScrollDown ? CachedTextButton::DownEnabled : CachedTextButton::DownDisabled);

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

  drawCachedTextButton(gfx, 108, 270, CachedTextButton::Back);
}

// Returns true when a touch point falls within a rectangle.
bool pointInRect(uint16_t x, uint16_t y, int rx, int ry, int rw, int rh)
{
  return x >= rx && x < (rx + rw) && y >= ry && y < (ry + rh);
}

// Returns true when a touch point falls within a rectangle expanded by a padding margin.
bool pointInExpandedRect(uint16_t x, uint16_t y, int rx, int ry, int rw, int rh, int padding)
{
  return pointInRect(x, y, rx - padding, ry - padding, rw + (padding * 2), rh + (padding * 2));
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

// Draws the in-picker mode toggle used to swap between RGB and white controls.
void drawColorPickerModeButton(Adafruit_GFX &gfx, int x, int y, int width, int height, const char *label, bool selected)
{
  drawButton(gfx, x, y, width, height, label, true);
  if (selected) {
    gfx.fillRoundRect(x + 2, y + 2, width - 4, height - 4, 8, KNOB_DISPLAY_COLOR_CYAN);
    gfx.drawRoundRect(x, y, width, height, 10, KNOB_DISPLAY_COLOR_CYAN);
    gfx.setTextColor(KNOB_DISPLAY_COLOR_BLACK);
    gfx.setTextSize(2);
    int16_t textX1 = 0;
    int16_t textY1 = 0;
    uint16_t textW = 0;
    uint16_t textH = 0;
    gfx.getTextBounds(label, 0, 0, &textX1, &textY1, &textW, &textH);
    const int cursorX = x + (width - static_cast<int>(textW)) / 2 - textX1;
    const int cursorY = y + (height - static_cast<int>(textH)) / 2 - textY1;
    gfx.setCursor(cursorX, cursorY);
    gfx.print(label);
  }
}

// Approximates warm-to-cool white as a simple gradient for the slider preview.
uint16_t whiteTemperatureColor565(uint16_t kelvin, uint16_t minKelvin, uint16_t maxKelvin)
{
  const uint16_t safeMinKelvin = minKelvin > 0 ? minKelvin : 2200;
  const uint16_t safeMaxKelvin = maxKelvin > safeMinKelvin ? maxKelvin : 6500;
  const float range = static_cast<float>(safeMaxKelvin - safeMinKelvin);
  const float position = range > 0.0f
      ? constrain((static_cast<float>(kelvin) - safeMinKelvin) / range, 0.0f, 1.0f)
      : 0.5f;

  const uint8_t red = static_cast<uint8_t>(255.0f - (35.0f * position));
  const uint8_t green = static_cast<uint8_t>(170.0f + (70.0f * position));
  const uint8_t blue = static_cast<uint8_t>(72.0f + (183.0f * position));
  return rgb888To565(red, green, blue);
}

// Converts the current kelvin selection into the slider thumb position.
int whiteTemperatureSliderXFromKelvin(uint16_t kelvin)
{
  const uint16_t safeMinKelvin = gWhitePickerMinKelvin > 0 ? gWhitePickerMinKelvin : 2200;
  const uint16_t safeMaxKelvin = gWhitePickerMaxKelvin > safeMinKelvin ? gWhitePickerMaxKelvin : 6500;
  const float range = static_cast<float>(safeMaxKelvin - safeMinKelvin);
  const int sliderTravel = max(1, kWhiteSliderWidth - 1);
  const float position = range > 0.0f
      ? constrain((static_cast<float>(kelvin) - safeMinKelvin) / range, 0.0f, 1.0f)
      : 0.5f;
  return kWhiteSliderX + static_cast<int>(position * sliderTravel);
}

// Converts a slider x coordinate into a kelvin value within the selected light range.
uint16_t whiteTemperatureKelvinFromSliderX(int x)
{
  const int sliderTravel = max(1, kWhiteSliderWidth - 1);
  const int clampedX = constrain(x, kWhiteSliderX, kWhiteSliderX + sliderTravel);
  const uint16_t safeMinKelvin = gWhitePickerMinKelvin > 0 ? gWhitePickerMinKelvin : 2200;
  const uint16_t safeMaxKelvin = gWhitePickerMaxKelvin > safeMinKelvin ? gWhitePickerMaxKelvin : 6500;
  if (safeMaxKelvin <= safeMinKelvin) {
    return safeMinKelvin;
  }
  const float position = static_cast<float>(clampedX - kWhiteSliderX) / static_cast<float>(sliderTravel);
  return static_cast<uint16_t>(safeMinKelvin + (position * static_cast<float>(safeMaxKelvin - safeMinKelvin)) + 0.5f);
}

// Draws the warm-to-cool white slider, labels, and current preview swatch.
void drawWhiteTemperatureSlider(Adafruit_GFX &gfx)
{
  const uint16_t previewColor = whiteTemperatureColor565(gWhitePickerKelvin, gWhitePickerMinKelvin, gWhitePickerMaxKelvin);
  gfx.fillCircle(180, 104, 34, previewColor);
  gfx.drawCircle(180, 104, 34, KNOB_DISPLAY_COLOR_WHITE);
  drawCenteredText(gfx, String(gWhitePickerKelvin) + "K", 180, 146, 3, KNOB_DISPLAY_COLOR_WHITE);

  for (int i = 0; i < kWhiteSliderWidth; ++i) {
    const uint16_t kelvin = whiteTemperatureKelvinFromSliderX(kWhiteSliderX + i);
    gfx.drawFastVLine(kWhiteSliderX + i, kWhiteSliderY, kWhiteSliderHeight,
                      whiteTemperatureColor565(kelvin, gWhitePickerMinKelvin, gWhitePickerMaxKelvin));
  }

  gfx.drawRoundRect(kWhiteSliderX - 2, kWhiteSliderY - 2,
                    kWhiteSliderWidth + 4, kWhiteSliderHeight + 4,
                    12, KNOB_DISPLAY_COLOR_WHITE);
  const int thumbX = whiteTemperatureSliderXFromKelvin(gWhitePickerKelvin);
  gfx.fillCircle(thumbX, kWhiteSliderY + (kWhiteSliderHeight / 2), 12, previewColor);
  gfx.drawCircle(thumbX, kWhiteSliderY + (kWhiteSliderHeight / 2), 12, KNOB_DISPLAY_COLOR_WHITE);
  gfx.drawCircle(thumbX, kWhiteSliderY + (kWhiteSliderHeight / 2), 13, KNOB_DISPLAY_COLOR_BLACK);

  drawCenteredText(gfx, "Warm", 92, 234, 2, 0xFD20);
  drawCenteredText(gfx, "Cool", 268, 234, 2, 0xAEDF);
  drawCenteredText(gfx, String(gWhitePickerMinKelvin) + "K", 92, 260, 1, KNOB_DISPLAY_COLOR_GREY);
  drawCenteredText(gfx, String(gWhitePickerMaxKelvin) + "K", 268, 260, 1, KNOB_DISPLAY_COLOR_GREY);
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

// Sends the current picker selection immediately so the light previews live while dragging.
bool previewCurrentColorPickerSelection()
{
  if (gColorPickerMode == ColorPickerMode::RgbWheel) {
    if (!ha_client_set_area_rgb_color(gPickerRed, gPickerGreen, gPickerBlue, -1)) {
      return false;
    }
    gPickerRgbPreviewChanged = true;
    debugPrintf("[ha] rgb preview area=%s rgb=(%u,%u,%u)\n",
                ha_client_selected_area_id().c_str(), gPickerRed, gPickerGreen, gPickerBlue);
    return true;
  }

  if (!ha_client_set_area_color_temp_kelvin(gWhitePickerKelvin, -1)) {
    return false;
  }
  gPickerWhitePreviewChanged = true;
  debugPrintf("[ha] white preview area=%s kelvin=%u\n",
              ha_client_selected_area_id().c_str(), gWhitePickerKelvin);
  return true;
}

// Restores the original light state when the picker is cancelled after live previewing.
void restoreOriginalColorPickerSelection()
{
  if (gPickerRgbPreviewChanged && gOriginalPickerColor.valid) {
    if (ha_client_set_area_rgb_color(gOriginalPickerColor.red, gOriginalPickerColor.green, gOriginalPickerColor.blue, -1)) {
      debugPrintf("[ha] rgb restore area=%s rgb=(%u,%u,%u)\n",
                  ha_client_selected_area_id().c_str(),
                  gOriginalPickerColor.red, gOriginalPickerColor.green, gOriginalPickerColor.blue);
    }
  }

  if (gPickerWhitePreviewChanged && gOriginalWhiteTemperature.valid) {
    if (ha_client_set_area_color_temp_kelvin(gOriginalWhiteTemperature.kelvin, -1)) {
      debugPrintf("[ha] white restore area=%s kelvin=%u\n",
                  ha_client_selected_area_id().c_str(), gOriginalWhiteTemperature.kelvin);
    }
  }

  gPickerRgbPreviewChanged = false;
  gPickerWhitePreviewChanged = false;
}

// Enters color-picker mode seeded from the room's current HA color.
void enterColorPicker()
{
  // Start from the room's current color so the picker feels like editing, not resetting.
  HARgbColor currentColor = ha_client_area_rgb_color();
  const HAWhiteTemperature whiteTemperature = ha_client_area_white_temperature();
  gOriginalPickerColor = currentColor;
  gOriginalWhiteTemperature = whiteTemperature;
  gPickerRgbPreviewChanged = false;
  gPickerWhitePreviewChanged = false;
  gPickerRed = currentColor.red;
  gPickerGreen = currentColor.green;
  gPickerBlue = currentColor.blue;
  gColorPickerX = 180;
  gColorPickerY = 176;
  gWhitePickerMinKelvin = whiteTemperature.minKelvin;
  gWhitePickerMaxKelvin = whiteTemperature.maxKelvin;
  if (gWhitePickerMaxKelvin <= gWhitePickerMinKelvin) {
    gWhitePickerMinKelvin = 2200;
    gWhitePickerMaxKelvin = 6500;
  }
  gWhitePickerKelvin = whiteTemperature.valid
      ? whiteTemperature.kelvin
      : static_cast<uint16_t>((gWhitePickerMinKelvin + gWhitePickerMaxKelvin) / 2);
  gColorPickerMode = ColorPickerMode::RgbWheel;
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

    const bool supportsWhiteMode = ha_client_area_supports_color_temp();
    if (supportsWhiteMode && pointInExpandedRect(x, y, kColorModeToggleColorX, kColorModeToggleY,
                                                 kColorModeToggleWidth, kColorModeToggleHeight,
                                                 kColorModeToggleTouchPadding)) {
      if (!gTouchWasDown && gColorPickerMode != ColorPickerMode::RgbWheel) {
        knob_haptics_tick();
        gColorPickerMode = ColorPickerMode::RgbWheel;
        gColorConfirmVisible = false;
        gColorSelectionValid = true;
        gLastColorTouchMs = millis();
        requestRender();
      }
      gTouchWasDown = true;
      return;
    }
    if (supportsWhiteMode && pointInExpandedRect(x, y, kColorModeToggleWhiteX, kColorModeToggleY,
                                                 kColorModeToggleWidth, kColorModeToggleHeight,
                                                 kColorModeToggleTouchPadding)) {
      if (!gTouchWasDown && gColorPickerMode != ColorPickerMode::WhiteTemperature) {
        knob_haptics_tick();
        gColorPickerMode = ColorPickerMode::WhiteTemperature;
        gColorConfirmVisible = false;
        gColorSelectionValid = true;
        gLastColorTouchMs = millis();
        requestRender();
      }
      gTouchWasDown = true;
      return;
    }

    if (gColorConfirmVisible && pointInExpandedRect(x, y, kColorPickerExitButtonX, kColorPickerActionButtonsY,
                                                    kColorPickerActionButtonWidth, kColorPickerActionButtonHeight,
                                                    kColorPickerActionButtonTouchPadding)) {
      if (!gTouchWasDown) {
        knob_haptics_tick();
        restoreOriginalColorPickerSelection();
        gScreenMode = ScreenMode::Main;
        gColorConfirmVisible = false;
        requestRender();
      }
      gTouchWasDown = true;
      return;
    }

    if (gColorConfirmVisible && pointInExpandedRect(x, y, kColorPickerConfirmButtonX, kColorPickerActionButtonsY,
                                                    kColorPickerActionButtonWidth, kColorPickerActionButtonHeight,
                                                    kColorPickerActionButtonTouchPadding)) {
      if (!gTouchWasDown) {
        knob_haptics_tick();
        gPickerRgbPreviewChanged = false;
        gPickerWhitePreviewChanged = false;
        gScreenMode = ScreenMode::Main;
        gColorConfirmVisible = false;
        requestRender();
      }
      gTouchWasDown = true;
      return;
    }

    if (gColorConfirmVisible && y >= (kColorPickerActionButtonsY - kColorPickerActionButtonTouchPadding)) {
      gTouchWasDown = true;
      return;
    }

    if (gColorPickerMode == ColorPickerMode::WhiteTemperature) {
      if (pointInRect(x, y,
                      kWhiteSliderX - kWhiteSliderTouchPadding,
                      kWhiteSliderY - kWhiteSliderTouchPadding,
                      kWhiteSliderWidth + (kWhiteSliderTouchPadding * 2),
                      kWhiteSliderHeight + (kWhiteSliderTouchPadding * 2))) {
        const uint16_t nextKelvin = whiteTemperatureKelvinFromSliderX(x);
        const bool moved = nextKelvin != gWhitePickerKelvin;
        gWhitePickerKelvin = nextKelvin;
        gColorSelectionValid = true;
        gColorConfirmVisible = false;
        gLastColorTouchMs = millis();
        if (moved) {
          (void)previewCurrentColorPickerSelection();
        }
        if (moved || !gTouchWasDown) {
          requestRender();
        }
      }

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
      if (moved) {
        (void)previewCurrentColorPickerSelection();
      }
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
    if (pointInCircle(x, y, 112, 266, 30 + kMainScreenButtonTouchPadding)) {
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
    if (pointInCircle(x, y, 180, 266, 30 + kMainScreenButtonTouchPadding)) {
      if (ha_client_area_supports_color()) {
        knob_haptics_tick();
        enterColorPicker();
        requestRender();
      }
      return;
    }
    if (pointInCircle(x, y, 248, 266, 30 + kMainScreenButtonTouchPadding)) {
      if (ha_client_area_supports_color_temp()) {
        knob_haptics_tick();
        const int candleBrightness = max(20, currentAreaBrightnessPercent());
        if (ha_client_set_area_candle_mode(candleBrightness)) {
          gCurrentBrightnessStep = brightnessPercentToStep(candleBrightness);
          gLastNonZeroBrightnessStep = max(1, gCurrentBrightnessStep);
          debugPrintf("[ha] candle mode area=%s brightness_pct=%d\n",
                      ha_client_selected_area_id().c_str(), candleBrightness);
        }
        requestRender();
      }
      return;
    }
    if (pointInCircle(x, y, kPowerButtonCenterX, kPowerButtonCenterY,
                      kPowerButtonRadius + kMainScreenButtonTouchPadding)) {
      if (ha_client_area_count() == 0) {
        return;
      }
      knob_haptics_tick();
      if (ha_client_light_count() > 0) {
        if (currentAreaIsOn() && currentAreaBrightnessPercent() > 0) {
          if (ha_client_turn_area_off()) {
            gCurrentBrightnessStep = 0;
            debugPrintf("[ha] light.turn_off area=%s\n", ha_client_selected_area_id().c_str());
          }
        } else {
          const int restoreStep = max(1, gLastNonZeroBrightnessStep);
          const int brightness = stepToBrightnessPercent(restoreStep);
          if (ha_client_turn_area_on(brightness)) {
            gCurrentBrightnessStep = restoreStep;
            debugPrintf("[ha] light.turn_on area=%s brightness_pct=%d restored\n",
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
          debugPrintf("[ha] light.turn_on area=%s brightness_pct=%d step=%d/%d\n",
                      ha_client_selected_area_id().c_str(), brightness, step, kDialSteps - 1);
        } else {
          debugPrintf("[ha] brightness send failed area=%s brightness_pct=%d\n",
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
  debugSerialBegin(115200);
  delay(0);
  EEPROM.begin(kEepromSize);
  loadSelectedAreaFromEeprom();

  debugPrintln();
  debugPrintln("ESP32 Home Assistant Knob");
  debugPrintln("USB encoder bring-up starting...");

  gKnobEvents = xEventGroupCreate();
  if (gKnobEvents == nullptr) {
    debugPrintln("Failed to create knob event group");
    return;
  }

  xTaskCreatePinnedToCore(renderTask, "renderTask", 8192, nullptr, 1, &gRenderTaskHandle, 1);
  if (gRenderTaskHandle == nullptr) {
    debugPrintln("Failed to create render task");
    return;
  }

  knob_config_t config = {
      .gpio_encoder_a = kEncoderPinA,
      .gpio_encoder_b = kEncoderPinB,
  };

  gKnob = iot_knob_create(&config);
  if (gKnob == nullptr) {
    debugPrintln("Failed to create knob driver");
    return;
  }

  if (iot_knob_register_cb(gKnob, KNOB_LEFT, onKnobLeft, nullptr) != ESP_OK ||
      iot_knob_register_cb(gKnob, KNOB_RIGHT, onKnobRight, nullptr) != ESP_OK) {
    debugPrintln("Failed to register knob callbacks");
    return;
  }

  touch_init();

  if (!knob_haptics_begin()) {
    debugPrintln("Haptics init failed");
    debugPrintln(knob_haptics_last_error());
  } else {
    debugPrintln("Haptics ready");
  }

  initBatteryMonitor();
  ha_client_begin();

  xTaskCreate(encoderTask, "encoderTask", 4096, nullptr, 2, nullptr);
  requestRender();
}

// Runs HA/network updates, deferred display init, touch handling, and render invalidation.
void loop() {
  ha_client_loop();
  updateBatteryState();
  if (!gDisplayInitAttempted && WiFi.status() == WL_CONNECTED) {
    gDisplayInitAttempted = true;
    if (!knob_display_begin()) {
      debugPrintln("Display init failed");
    } else {
      debugPrintln("Display ready");
      requestRender();
    }
  }
  handleTouch();
  const String status = ha_client_status();
  const size_t currentHaLightCount = ha_client_light_count();
  const size_t currentHaAreaCount = ha_client_area_count();
  const int currentBrightness = currentAreaBrightnessPercent();
  const int currentBatteryPercent = gBatteryPercent;
  const bool currentBatteryCharging = gBatteryVoltage > kBatteryChargingThresholdVoltage;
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
  if (currentBatteryPercent != gLastRenderedBatteryPercent) {
    gLastRenderedBatteryPercent = currentBatteryPercent;
    needsRender = true;
  }
  if (currentBatteryCharging != gLastRenderedBatteryCharging) {
    gLastRenderedBatteryCharging = currentBatteryCharging;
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
  delay(0);
}
