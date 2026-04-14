# ESP32 Home Assistant Lighting Controller

Custom Arduino firmware for the Waveshare `ESP32-S3-Knob-Touch-LCD-1.8`, built as a dedicated Home Assistant lighting controller.

![Waveshare ESP32-S3-Knob-Touch-LCD-1.8](https://www.waveshare.com/media/catalog/product/cache/1/image/800x800/9df78eab33525d08d6e5fb8d27136e95/e/s/esp32-s3-knob-touch-lcd-1.8-1.jpg)

This project turns the round Waveshare knob display into a tactile Home Assistant area lighting controller.

Its main job is simple:

- select a Home Assistant area
- read the lights assigned to that area
- use the rotary knob to set the brightness for all Home Assistant lights in that area together

On top of that, it adds:

- rotary brightness control for all lights in a selected Home Assistant area
- a circular touch UI designed for the `360x360` round display
- haptic feedback on knob detents and touch actions
- area selection with EEPROM persistence
- room temperature display when an area has a temperature sensor
- RGB color picking for color-capable rooms
- candle mode for warm lighting
- automatic screen dimming at night based on Home Assistant sun state

## Hardware

Target board:

- Waveshare `ESP32-S3-Knob-Touch-LCD-1.8`

Main peripherals used by this firmware:

- `ESP32-S3` for UI, Wi-Fi, touch, encoder, and Home Assistant integration
- `360x360` round LCD using the SH8601-based vendor init path
- capacitive touch controller on I2C
- rotary encoder around the display edge
- DRV2605 haptic driver
- PWM-controlled backlight on GPIO `47`

## Why This Project Exists

The goal is to make a physical Home Assistant lighting controller that feels better than using a phone app for routine area lighting changes.

The intended interaction model is:

- rotate the outer knob to adjust room brightness
- tap the house button to choose a room
- tap the RGB button to choose a shared room color
- tap the candle button to switch the room to a warm candle-like setting
- tap the top light button to toggle the room on or off

The whole UI is intentionally lightweight and Arduino-first rather than LVGL-based.

## Current Features

### Lighting Control

- grouped brightness control for all `light.*` entities in the selected Home Assistant area at the same time
- `30` encoder detents mapped onto `0-100%` brightness
- top light button for room on/off
- automatic restore to the last non-zero brightness when turning lights back on

### UI

- full-screen circular UI for the round panel
- smooth outer arc showing brightness around the display edge
- area name auto-sized to fit the layout
- temperature display with color-coded temperature text
- compact battery indicator under the RGB button, based on the board ADC example's GPIO1 battery divider
- paged area list with touch selection
- full-screen RGB picker with confirm flow
- candle mode button

### Feedback

- haptic click on encoder detents
- haptic feedback on touch button presses
- USB serial logging for bring-up and debugging

### Home Assistant Integration

- Wi-Fi connection using credentials from `secrets.h`
- Home Assistant websocket auth with a long-lived access token
- area discovery from Home Assistant
- light and sensor extraction for the selected area
- grouped service calls using Home Assistant `area_id`, so one knob move updates every light in the selected area
- realtime state subscription with fallback behavior
- polling of `sun.sun` for display backlight dimming at night

### Persistence

- selected area index saved to EEPROM
- restored automatically on boot

## UI Overview

### Main Screen

- outer ring: room brightness
- top button: room on/off
- center text: area name
- lower center text: temperature or waiting/brightness state
- bottom left: area selector
- bottom center: RGB color picker
- bottom right: candle mode

### Area List

- touch-selectable paged list of Home Assistant areas
- current area highlighted
- up/down controls when there are more areas than fit on screen

### RGB Picker

- full-screen color wheel
- draggable selection marker
- confirm button appears after finger release delay
- applies shared RGB color to the selected area

## Project Structure

- `esp32-home-assistant-knob.ino`
  Main application, UI, touch handling, render task, and encoder logic.

- `ha_client.cpp` / `ha_client.h`
  Home Assistant transport, area discovery, state tracking, grouped service calls, and sun polling.

- `knob_display.cpp` / `knob_display.h`
  Display bring-up, framebuffer ownership, panel flush logic, and backlight control.

- `knob_haptics.cpp` / `knob_haptics.h`
  DRV2605 haptic control.

- `cst816.cpp` / `cst816.h`
  Touch controller helper.

- `bidi_switch_knob.cpp` / `bidi_switch_knob.h`
  Encoder support adapted from vendor examples.

- `esp_lcd_sh8601.*`, `sh8601_init.*`, `lcd_bl_pwm_bsp.*`, `lcd_config.h`
  Vendor-derived display support used to make the round LCD work reliably without LVGL.

- `ha_config.h`
  Thin config wrapper over local secrets.

- `secrets.h`
  Local credentials and Home Assistant token. Keep this private.

## Configuration

The project expects local credentials in `secrets.h`.

Minimum expected values:

```cpp
#define WIFI_SSID     "your_wifi_name"
#define WIFI_PASSWORD "your_wifi_password"

#define MQTT_SERVER   "192.168.1.xxx"
#define MQTT_PORT     1883

#define HA_ACCESS_TOKEN "your_home_assistant_long_lived_token"
```

Optional overrides:

```cpp
#define HA_HOST    "192.168.1.xxx"
#define HA_PORT    8123
#define HA_USE_SSL 0
```

Notes:

- if `HA_HOST` is not defined, it defaults to `MQTT_SERVER`
- the Home Assistant token must be a long-lived access token, not your password
- this repository keeps `secrets.h` local for convenience, but it should not be committed publicly

## Home Assistant Expectations

This firmware works best when:

- your lights are assigned to Home Assistant areas
- color-capable rooms use `light` entities that expose RGB-style color modes
- color temperature rooms expose `color_temp`
- room temperature sensors are also assigned to the same area

For each selected area, the firmware looks for:

- `light.*` entities for brightness/color control
- `sensor.*` entities with temperature state for room temperature display

## Build Notes

This is an Arduino project targeting the ESP32 board package.

Important implementation notes:

- uses `HWCDC` / `USBSerial` for USB serial logging
- uses vendor SH8601 display init rather than a generic panel preset
- uses a PSRAM-backed `GFXcanvas16`
- uses a dedicated render task so panel flushes do not overlap
- avoids LVGL in favor of direct `Adafruit_GFX` drawing

Recommended Arduino setup:

- ESP32 Arduino core with ESP32-S3 support
- PSRAM enabled for the board
- required libraries installed for the current sketch dependencies

## Runtime Notes

### Backlight Behavior

- daytime: display backlight stays at `100%`
- nighttime: display backlight follows room brightness
- minimum nighttime backlight is clamped to `5%`

### Brightness Behavior

- encoder step count is modeled as `30` detents
- brightness changes are sent as grouped area updates
- the outer arc is a smooth visual fill, but control still snaps to detents

### Color Behavior

- the main screen arc color follows the current room RGB color when available
- otherwise it falls back to warm amber
- the color picker now includes a `White` toggle for color-temperature-capable lights, with the same delayed `Apply` / `Back` flow as the RGB wheel

## Serial Logging

Useful serial output includes:

- current selected area and brightness
- Home Assistant status
- outgoing brightness calls
- candle mode / RGB apply actions
- connection and subscription status

This is useful when bringing up:

- Wi-Fi
- Home Assistant auth
- area discovery
- realtime state updates
- display behavior

## Known Design Choices

- The UI is custom-drawn rather than framework-driven.
- Area control is grouped by `area_id`, not per-light.
- The board's vendor display path is reused because generic panel bring-up was not reliable enough.
- The project prioritizes a tactile, room-level controller rather than a general-purpose dashboard.

## Next Ideas

- configurable daytime backlight percentage
- scene support
- knob press action if needed
- more polished subscription diagnostics
- better fallback if Home Assistant realtime events are unavailable
- optional per-room presets

## Credits

- Waveshare for the original board support examples and display bring-up reference
- Home Assistant for the websocket and REST APIs used by the device

## License

This project is licensed under the MIT License. See [LICENSE](/d:/Home%20Projects/ESP32-Knob-Home-Assistant/LICENSE).
