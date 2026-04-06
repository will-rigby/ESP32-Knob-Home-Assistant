#include "knob_haptics.h"

#include <Arduino.h>
#include <Wire.h>

namespace {

constexpr int kHapticSda = 11;
constexpr int kHapticScl = 12;
constexpr uint8_t kDrv2605Address = 0x5A;
constexpr uint8_t kDetentEffect = 1;  // Strong Click - 100%

constexpr uint8_t REG_STATUS = 0x00;
constexpr uint8_t REG_MODE = 0x01;
constexpr uint8_t REG_RTPIN = 0x02;
constexpr uint8_t REG_LIBRARY = 0x03;
constexpr uint8_t REG_WAVESEQ1 = 0x04;
constexpr uint8_t REG_WAVESEQ2 = 0x05;
constexpr uint8_t REG_GO = 0x0C;
constexpr uint8_t REG_OVERDRIVE = 0x0D;
constexpr uint8_t REG_SUSTAINPOS = 0x0E;
constexpr uint8_t REG_SUSTAINNEG = 0x0F;
constexpr uint8_t REG_BREAK = 0x10;
constexpr uint8_t REG_AUDIOMAX = 0x13;
constexpr uint8_t REG_FEEDBACK = 0x1A;
constexpr uint8_t REG_CONTROL3 = 0x1D;

bool gReady = false;
unsigned long gLastTickAtMs = 0;
const char *gLastError = "Not initialized";

bool writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(kDrv2605Address);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

int readRegister(uint8_t reg)
{
    Wire.beginTransmission(kDrv2605Address);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) {
        return -1;
    }

    if (Wire.requestFrom((int)kDrv2605Address, 1) != 1) {
        return -1;
    }

    return Wire.read();
}

bool busHasDevice()
{
    Wire.beginTransmission(kDrv2605Address);
    return Wire.endTransmission() == 0;
}

bool triggerEffect()
{
    return writeRegister(REG_WAVESEQ1, kDetentEffect) &&
           writeRegister(REG_WAVESEQ2, 0x00) &&
           writeRegister(REG_GO, 0x01);
}

bool initDrv2605()
{
    const int status = readRegister(REG_STATUS);
    if (status < 0) {
        gLastError = "DRV2605 status read failed";
        return false;
    }

    if (!writeRegister(REG_MODE, 0x00)) {
        gLastError = "Failed to set DRV2605 mode";
        return false;
    }
    if (!writeRegister(REG_RTPIN, 0x00)) {
        gLastError = "Failed to clear RTP";
        return false;
    }
    if (!writeRegister(REG_LIBRARY, 0x01)) {
        gLastError = "Failed to select DRV2605 library";
        return false;
    }
    if (!writeRegister(REG_WAVESEQ1, kDetentEffect) || !writeRegister(REG_WAVESEQ2, 0x00)) {
        gLastError = "Failed to prime waveform";
        return false;
    }
    if (!writeRegister(REG_OVERDRIVE, 0x00) ||
        !writeRegister(REG_SUSTAINPOS, 0x00) ||
        !writeRegister(REG_SUSTAINNEG, 0x00) ||
        !writeRegister(REG_BREAK, 0x00)) {
        gLastError = "Failed to configure envelope";
        return false;
    }
    if (!writeRegister(REG_AUDIOMAX, 0x64)) {
        gLastError = "Failed to set audio max";
        return false;
    }

    const int feedback = readRegister(REG_FEEDBACK);
    const int control3 = readRegister(REG_CONTROL3);
    if (feedback < 0 || control3 < 0) {
        gLastError = "Failed to read DRV2605 config registers";
        return false;
    }

    if (!writeRegister(REG_FEEDBACK, static_cast<uint8_t>(feedback & 0x7F))) {
        gLastError = "Failed to configure ERM mode";
        return false;
    }
    if (!writeRegister(REG_CONTROL3, static_cast<uint8_t>(control3 | 0x20))) {
        gLastError = "Failed to configure open loop mode";
        return false;
    }

    gLastError = "OK";
    return true;
}

}  // namespace

bool knob_haptics_begin()
{
    if (gReady) {
        return true;
    }

    Wire.begin(kHapticSda, kHapticScl);
    delay(20);

    if (!busHasDevice()) {
        gLastError = "DRV2605 not found at 0x5A on I2C pins 11/12";
        return false;
    }

    if (!initDrv2605()) {
        return false;
    }

    gReady = true;
    return true;
}

void knob_haptics_tick()
{
    if (!gReady) {
        if (!knob_haptics_begin()) {
            return;
        }
    }

    const unsigned long now = millis();
    if ((now - gLastTickAtMs) < 12) {
        return;
    }
    gLastTickAtMs = now;

    if (triggerEffect()) {
        return;
    }

    gReady = false;
    gLastError = "DRV2605 write failed";
    if (knob_haptics_begin()) {
        (void)triggerEffect();
    }
}

const char *knob_haptics_last_error()
{
    return gLastError;
}
