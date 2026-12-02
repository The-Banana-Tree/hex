// A pretend Arduino, just big enough to run src/main.cpp on a PC. No hardware is involved.
// Time only passes when the test says so (or in delay()), and every setPWM is printed as "@ ms ch off".
#pragma once
#include <math.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <deque>
#include <string>

extern uint32_t fakeMs;
extern bool fakeButton;
extern std::deque<std::pair<uint32_t, char>> fakeInput;   // (arrival time, character)

inline uint32_t millis() { return fakeMs; }
inline uint32_t micros() { static uint32_t us = 0; return us += 7; }   // every call is 7 us later
inline void delay(uint32_t ms) { fakeMs += ms; }
const int INPUT_PULLUP = 2, OUTPUT = 1, HIGH = 1, LOW = 0;
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return fakeButton ? LOW : HIGH; }
template <class T, class A, class B> T constrain(T v, A lo, B hi) { return v < lo ? lo : (v > hi ? hi : v); }
template <class T> T max(T a, T b) { return a > b ? a : b; }
template <class T> T min(T a, T b) { return a < b ? a : b; }

class String {
 public:
  std::string s;
  String(const char* t = "") : s(t) {}
  String(std::string t) : s(t) {}
  explicit String(int v) : s(std::to_string(v)) {}
  void trim() {
    size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    s = a == std::string::npos ? "" : s.substr(a, b - a + 1);
  }
  void toLowerCase() { for (char& c : s) if (c >= 'A' && c <= 'Z') c += 32; }
  unsigned length() const { return s.size(); }
  bool operator==(const String& o) const { return s == o.s; }
  bool operator==(const char* o) const { return s == o; }
  char operator[](int i) const { return i < (int)s.size() ? s[i] : 0; }
  String& operator+=(char c) { s += c; return *this; }
  String substring(unsigned a) const { return a > s.size() ? String() : String(s.substr(a)); }
  String substring(unsigned a, unsigned b) const { return a > s.size() ? String() : String(s.substr(a, b - a)); }
  int indexOf(char c, int from = 0) const { size_t p = s.find(c, from); return p == std::string::npos ? -1 : (int)p; }
  long toInt() const { return atol(s.c_str()); }
  bool startsWith(const char* t) const { return s.rfind(t, 0) == 0; }
  const char* c_str() const { return s.c_str(); }
};

struct FakeSerial {
  void begin(int) {}
  int available() { return !fakeInput.empty() && fakeInput.front().first <= fakeMs; }
  int read() { char c = fakeInput.front().second; fakeInput.pop_front(); return (unsigned char)c; }
  void println(const char* t = "") { ::printf("%s\n", t); }
  void printf(const char* f, ...) { va_list a; va_start(a, f); vprintf(f, a); va_end(a); }
};
extern FakeSerial Serial;
