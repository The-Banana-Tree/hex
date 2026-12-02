// Runs the REAL src/main.cpp on a PC with the REAL clock: what --simulate of the keyboard controller talks to.
// stdin = what the PC types, stdout = what the ESP32 prints. There's no hardware, so no motor can move.
#include <chrono>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include "Arduino.h"
#include "Wire.h"
#include "Adafruit_PWMServoDriver.h"
uint32_t fakeMs = 0;
bool fakeButton = false, fakeI2cBroken = false;
std::deque<std::pair<uint32_t, char>> fakeInput;
FakeSerial Serial;
FakeWire Wire;
void setup();
void loop();
static std::mutex lock;
static std::string typed;
static bool closed = false;
int main() {
  setup();
  fflush(stdout);
  std::thread([] {                          // waits for input next to loop()
    int c;
    while ((c = getchar()) != EOF) { std::lock_guard<std::mutex> g(lock); typed += (char)c; }
    std::lock_guard<std::mutex> g(lock);
    closed = true;
  }).detach();
  auto begin = std::chrono::steady_clock::now();
  uint32_t offset = fakeMs;
  while (true) {
    uint32_t real = offset + (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin).count();
    {
      std::lock_guard<std::mutex> g(lock);
      for (char c : typed) fakeInput.push_back({0, c});
      typed.clear();
      if (closed) { fflush(stdout); _Exit(0); }
    }
    // Windows only wakes us every 15 ms or so: run loop() once for every ms that has passed, like the ESP32 would.
    while (real > fakeMs) { fakeMs++; loop(); }
    fflush(stdout);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}
