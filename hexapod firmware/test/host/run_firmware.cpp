// Runs the REAL src/main.cpp on a PC with a pretend clock. The test script steers it through stdin:
//   T text     type this text + Enter now          C ms text   the same, but it arrives ms later
//   R ms       let loop() run for this long        B 0/1       BOOT button up/down
//   J ms       time jumps without loop() running   I 0/1       I2C broken
//   H ms       half a line: raw text without Enter (H text)
#include <algorithm>
#include <iostream>
#include "Arduino.h"
#include "Wire.h"
#include "Adafruit_PWMServoDriver.h"
uint32_t fakeMs = 0;               // START_MS (environment variable) sets another starting time
bool fakeButton = false, fakeI2cBroken = false;
std::deque<std::pair<uint32_t, char>> fakeInput;
FakeSerial Serial;
FakeWire Wire;
void setup();
void loop();
int main() {
  fakeMs = getenv("START_MS") ? (uint32_t)strtoul(getenv("START_MS"), nullptr, 10) : 0;
  setup();
  std::string line;
  while (std::getline(std::cin, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    char what = line[0];
    std::string rest = line.size() > 2 ? line.substr(2) : "";
    if (what == 'T' || what == 'H') {
      for (char c : rest) fakeInput.push_back({fakeMs, c});
      if (what == 'T') fakeInput.push_back({fakeMs, '\n'});
      // characters that arrive later (C) come after these
      std::stable_sort(fakeInput.begin(), fakeInput.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
      loop();
    } else if (what == 'C') {
      size_t sp = rest.find(' ');
      uint32_t at = fakeMs + atoi(rest.substr(0, sp).c_str());
      for (char c : rest.substr(sp + 1)) fakeInput.push_back({at, c});
      fakeInput.push_back({at, '\n'});
    } else if (what == 'R') {
      for (int n = atoi(rest.c_str()); n > 0; n--) { fakeMs++; loop(); }
    } else if (what == 'B') { fakeButton = rest == "1"; }
    else if (what == 'J') { fakeMs += atoi(rest.c_str()); }
    else if (what == 'I') { fakeI2cBroken = rest == "1"; }
    printf("# %s at %u\n", line.c_str(), (unsigned)fakeMs);
    fflush(stdout);
  }
}
