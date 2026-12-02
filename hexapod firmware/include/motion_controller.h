// motion_controller.h - moves the foot of ONE leg along a straight line.
//
// It plans the WHOLE line first (IK + safety at every sample) and only then starts to move.
// One bad sample rejects everything. It never touches a servo: update() hands out PWM values, and
// the caller decides whether they go to the motors or only to the screen (dry-run).
//
// States:   IDLE --startFoot()--> PLANNING --all samples fine--> MOVING --last sample--> IDLE
//                                    |                              |
//                                    +--bad sample--> IDLE          +--e-stop, timeout, ...--> FAULT --clear()--> IDLE
//
// It never waits. update() does a tiny piece of work and returns, so loop() can keep checking the e-stop.

#pragma once
#include <stdint.h>
#include "kinematics.h"
#include "safety.h"

const uint32_t SAMPLE_MS = 20;            // one sample per servo frame (50 Hz)
const uint32_t MIN_DURATION_MS = 100, MAX_DURATION_MS = 20000;
const int MAX_SAMPLES = MAX_DURATION_MS / SAMPLE_MS;
const uint32_t MAX_LATE_MS = 100;         // loop() held up longer than this while moving = fault

enum class MotionState { IDLE, PLANNING, MOVING, FAULT };
enum class Fault { NONE, EMERGENCY_STOP, COMM_TIMEOUT, TIMING, OUTPUT_FAILED, SAFETY };

// What update() wants to tell the caller.
enum class MotionEvent { NONE, REJECTED, STARTED, SEND, DONE, FAULT };

class MotionController {
 public:
  LegModel leg;

  // Begin planning a straight line from the pose `startUs` to `target`. Returns false (with a code) if refused at once.
  // timeoutMs: the fault COMM_TIMEOUT follows if feed() isn't called for this long. 0 = no timeout.
  bool startFoot(Vec3 target, uint32_t durationMs, const int startUs[3], const SafetyLimits& limits,
                 uint32_t nowMs, uint32_t timeoutMs);

  // Call this every loop(). With SEND and DONE, `command` holds the PWM values to send.
  MotionEvent update(uint32_t nowMs, int command[3]);

  void feed(uint32_t nowMs) { lastFeedMs = nowMs; }         // "the other side is still there"
  void emergencyStop() { stopWith(Fault::EMERGENCY_STOP); } // stops at once and stays stopped until clear()
  void outputFailed() { stopWith(Fault::OUTPUT_FAILED); }
  bool clear();                                             // leave FAULT; the old trajectory is gone

  bool busy() const { return state == MotionState::PLANNING || state == MotionState::MOVING; }
  MotionState currentState() const { return state; }
  Fault currentFault() const { return fault; }
  const char* code() const { return lastCode; }             // why the last request was refused, e.g. "SINGULAR"
  int badSample() const { return index; }
  int sampleCount() const { return samples; }
  uint32_t duration() const { return durationMs; }

 private:
  MotionState state = MotionState::IDLE;
  Fault fault = Fault::NONE;
  const char* lastCode = "";

  SafetyLimits limits;
  Vec3 from, to;
  uint32_t durationMs = 0, startedMs = 0, lastFeedMs = 0, timeoutMs = 0;
  int samples = 0, index = 0;               // index = the sample being planned or sent next
  int legFlip = 0, crankFlip = 0;           // the configuration to keep
  double dt = 0;                            // seconds between two samples
  double exact[3], speed[3];                // the previous sample while planning: exact PWM, and speeds
  int16_t plan[MAX_SAMPLES + 1][3];         // the finished plan in whole us (about 6 kB)
  int lastSent[3];
  IkResult ik;                              // kept here and not on the stack: the ESP32's stack is small

  const char* planSample();                 // plans sample `index`. Returns nullptr if fine, else the reason code
  void stopWith(Fault f);
  bool reject(const char* code) { lastCode = code; return false; }
};

const char* faultName(Fault f);
const char* stateName(MotionState s);
double smoothRamp(double s);                // 10 s^3 - 15 s^4 + 6 s^5, the same ramp as walking_trajectory.py
