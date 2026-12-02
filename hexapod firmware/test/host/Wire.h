// Pretend I2C bus. See Arduino.h in this folder.
#pragma once
struct FakeWire {
  void begin(int, int, int) {}
  void beginTransmission(int) {}
  int endTransmission() { return 0; }
};
extern FakeWire Wire;
