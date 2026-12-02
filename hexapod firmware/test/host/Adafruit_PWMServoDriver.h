// Pretend PCA9685: it prints every command instead of sending it. See Arduino.h in this folder.
#pragma once
#include "Arduino.h"
#include "Wire.h"
extern bool fakeI2cBroken;
struct Adafruit_PWMServoDriver {
  Adafruit_PWMServoDriver(uint8_t, FakeWire&) {}
  bool begin() { return true; }
  void setOscillatorFrequency(uint32_t) {}
  void setPWMFreq(float) {}
  uint8_t readPrescale() { return 121; }
  uint8_t setPWM(uint8_t ch, uint16_t, uint16_t off) {
    ::printf("@ %u %u %u%s\n", (unsigned)fakeMs, ch, off, fakeI2cBroken ? " FAILED" : "");
    return fakeI2cBroken ? 4 : 0;
  }
};
