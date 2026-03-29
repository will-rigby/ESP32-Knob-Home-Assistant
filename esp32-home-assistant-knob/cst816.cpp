#include "cst816.h"

#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr uint8_t kTouchAddr = 0x15;
constexpr int kTouchSda = 11;
constexpr int kTouchScl = 12;

// Writes one configuration byte to the CST816 touch controller.
bool writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(kTouchAddr);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

// Reads a contiguous register block from the CST816 touch controller.
bool readRegisters(uint8_t reg, uint8_t *data, size_t len)
{
    Wire.beginTransmission(kTouchAddr);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    const int readCount = Wire.requestFrom((int)kTouchAddr, (int)len);
    if (readCount != static_cast<int>(len)) {
        return false;
    }

    for (size_t i = 0; i < len; ++i) {
        data[i] = Wire.read();
    }
    return true;
}

}  // namespace

// Initializes the CST816 touch controller on its dedicated I2C pins.
void touch_init()
{
    Wire.begin(kTouchSda, kTouchScl);
    delay(20);
    writeRegister(0x00, 0x00);
}

// Returns the current touch point when a finger is present on the panel.
bool touch_get(uint16_t *x, uint16_t *y)
{
    uint8_t data[7] = {0};
    if (!readRegisters(0x00, data, sizeof(data))) {
        return false;
    }

    const uint8_t touches = data[2];
    if (!touches) {
        return false;
    }

    if (x != nullptr) {
        *x = ((uint16_t)(data[3] & 0x0F) << 8) | data[4];
    }
    if (y != nullptr) {
        *y = ((uint16_t)(data[5] & 0x0F) << 8) | data[6];
    }
    return true;
}
