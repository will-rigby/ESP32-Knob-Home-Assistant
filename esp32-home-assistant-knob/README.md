# ESP32 Home Assistant Knob

Arduino sketch scaffold for the Waveshare `ESP32-S3-Knob-Touch-LCD-1.8`.

Current goal:

- bring up the rotary encoder on the `ESP32-S3`
- keep the app simple and Arduino-first
- avoid LVGL for the first milestone
- use explicit USB serial like your watch firmware
- persist the selected Home Assistant area locally

What is in here:

- `esp32-home-assistant-knob.ino`: encoder-first app scaffold with USB serial logging and a simple screen
- `ha_client.*`: Wi-Fi + Home Assistant WebSocket polling for lights in one configured area
- `secrets.h`: your local Wi-Fi and device credentials file, now also the place to add HA token/area settings
- `bidi_switch_knob.*`: local copy of the working encoder driver from the vendor examples, cleaned up for sketch-local use
- `cst816.*`: touch helper for the onboard touch controller
- `knob_haptics.*`: DRV2605 helper for short haptic ticks on encoder detents
- `knob_display.*`: non-LVGL display wrapper that reuses the vendor SH8601 init sequence and flushes an Adafruit_GFX canvas
- `esp_lcd_sh8601.*`, `lcd_bl_pwm_bsp.*`, `lcd_config.h`: vendor display support files brought into the sketch
- `ha_config.h`: thin wrapper that reuses values from `secrets.h`

Notes:

- The sketch now uses `HWCDC` with a `USBSerial` object, matching your watch firmware style more closely.
- Home Assistant polling uses the official WebSocket API with `extract_from_target` and `get_states`.
- The display path now follows the Waveshare example more closely: vendor SH8601 init plus backlight PWM on GPIO `47`.
- Haptics uses the same DRV2605 pattern as the repo example on I2C pins `11` and `12`.
- Touch uses the onboard controller on I2C pins `11` and `12`.
- The selected area index is saved to EEPROM and re-applied on boot.
- UI drawing is still lightweight and non-LVGL: it renders into an Adafruit_GFX `GFXcanvas16` and flushes that framebuffer to the panel.
- Encoder changes are also reported over USB serial immediately.
- Before it can talk to HA, add `HA_ACCESS_TOKEN` and `HA_AREA_ID` to `secrets.h`.

Add to `secrets.h`:

```cpp
#define HA_ACCESS_TOKEN "your_long_lived_access_token"
#define HA_AREA_ID      "living_room"
```

Optional if HA is not on the same host as MQTT:

```cpp
#define HA_HOST "192.168.1.xxx"
#define HA_PORT 8123
```

Current UI flow:

- Main screen: full 360-degree 32-step brightness ring, selected area name, brightness, and temperature when available
- Tap `Area`: open area list
- Tap an area: select it, save to EEPROM, return to main screen

Recommended next step:

1. Confirm encoder direction and stability on-device.
2. Add knob press handling for light select / toggle.
3. Bring the display back once input behavior feels right.
