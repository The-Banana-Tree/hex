// jog_controller.h - moves the foot for as long as a key is held (real-time keyboard control).
//
// "foot" plans a whole line and then runs it. With keys nobody knows how long the line will be, so this one
// works one sample (40 ms) at a time. Its one important rule:
//
//     a sample is only sent if the way to STOP after it has been calculated and checked as well.
//
// Every candidate is therefore a little path: the next sample, and the braking samples after it. Passes everything
// -> it's used. Anything wrong, too late, or the key was released -> the leg follows the old braking path.
// Nothing is ever clamped. It never touches a servo: update() hands out PWM values, like MotionController.
//
// "Accepted" means the maths works. It does NOT mean mechanically safe.

#pragma once
#include <stdint.h>
#include "kinematics.h"
#include "safety.h"

const uint32_t JOG_MS = 40;               // one sample: two servo frames
const uint32_t JOG_STOP_MS = 200;         // no valid message for this long while moving: brake
const uint32_t JOG_FAULT_MS = 1000;       // still none: fault, needs "clear"
const uint32_t JOG_LATE_MS = 100;         // loop() held up longer than this while moving: fault
const double JOG_MAX_SPEED = 100;         // mm/s  (choices, not measured limits)
const double JOG_MIN_ACCEL = 150, JOG_MAX_ACCEL = 1000;  // mm/s^2
const double JOG_STOP_S = 0.2;            // a speed is only accepted if it can stop in this time: at most 5 braking samples
const double JOG_MIN_SCALE = 0.03;        // slowed down to 3 % and still too fast for a joint? Then it's refused
const int JOG_PATH = 8;                   // room for the next sample and its braking samples

struct JogMessage { uint16_t seq; Vec3 velocity; double accel; bool home; };

uint16_t crc16(const char* text, int length);           // CRC-16/CCITT: changes if a character is damaged
// "jog <seq> <vx> <vy> <vz> <accel> <crc>" (velocity in 0.1 mm/s) or "home <seq> <crc>". false = damaged or wrong.
bool parseJog(const char* line, JogMessage& m);

// "trim <crank in 0.1 deg> <shaft in 0.1 mm> <crc>". false = damaged or out of range.
bool parseTrim(const char* line, double& crankDeg, double& shaftMm);
const int MAX_TRIM_CRANK = 100, MAX_TRIM_SHAFT = 150;   // 10 deg, 15 mm: a bigger error should be found, not trimmed away

enum class JogEvent { NONE, SEND, STOPPED, FAULT };

class JogController {
 public:
  LegModel leg;

  void feed(uint32_t nowMs, uint16_t seq) { lastFeedMs = nowMs; lastSeq = seq; linked = true; }
  bool isNew(uint32_t nowMs, uint16_t seq) const;        // false = an old or repeated message
  // Ask for a velocity. pose and limits are only used when starting from standstill.
  void ask(Vec3 velocity, double accel, const int pose[3], const SafetyLimits& limits, uint32_t nowMs);
  JogEvent update(uint32_t nowMs, int us[3]);            // every loop(): at most one IK
  void release() { wanted = {0, 0, 0}; needRelease = true; planReady = planning = false; }   // brake, and wait for a released key
  void stopNow(const char* why) { moving = false; fault = why; mustHear = false; release(); }   // forget everything. Stays until clear()
  void clear() { fault = nullptr; mustHear = false; }

  bool busy() const { return moving; }
  bool faulted() const { return fault != nullptr; }
  bool linkAlive(uint32_t nowMs) const { return linked && nowMs - lastFeedMs <= JOG_STOP_MS; }
  // True once if the PC went silent: while it was still needed, so after a move, or with a key down.
  bool isLost(uint32_t nowMs) const { return linked && !fault && mustHear && nowMs - lastFeedMs > JOG_FAULT_MS; }
  const char* faultText() const { return fault; }
  const char* code() const { return why; }               // why the last candidate was refused, "OK" if it wasn't
  unsigned late() const { return lateCount; }            // samples whose calculation wasn't ready in time

 private:
  struct State { Vec3 p, v; double exact[3], speed[3]; int us[3]; };   // place, velocity, PWM, joint speeds, whole us

  bool mustHear = false;                    // the PC is needed: a key was down, and hasn't been reported as up
  bool moving = false, needRelease = false, linked = false, planning = false, planReady = false;
  const char* fault = nullptr;
  const char* why = "OK";
  uint32_t lastFeedMs = 0, dueMs = 0;
  uint16_t lastSeq = 0;
  unsigned lateCount = 0;
  Vec3 wanted = {0, 0, 0};
  double accel = JOG_MIN_ACCEL;
  double scale = 1;                         // part of the wanted speed that the joints can follow here
  SafetyLimits limits;
  int legFlip = 0, crankFlip = 0;
  State now;                                // where we are (the last sample sent)
  State safe[JOG_PATH]; int safeCount = 0, safeNext = 0;   // the checked way to a standstill
  State plan[JOG_PATH]; int planCount = 0;  // the candidate being calculated
  IkResult ik;                              // not on the stack: the ESP32's stack is small

  bool start(const int pose[3], uint32_t nowMs);
  bool tooFast = false;                     // was the last refusal only about speed? Then slower may work
  const char* planStep();                   // one sample of the candidate; nullptr = fine
  const char* finalCheck(const State& s);
};
