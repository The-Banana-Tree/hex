// motion_controller.cpp - see motion_controller.h.

#include "motion_controller.h"
#include <math.h>

// From 0 to 1. Speed and acceleration are zero at both ends, so the foot starts and stops gently.
double smoothRamp(double s) { return s * s * s * (10 + s * (-15 + s * 6)); }

static int roundUs(double v) { return (int)floor(v + 0.5); }

bool MotionController::startFoot(Vec3 target, uint32_t duration, const int startUs[3], const SafetyLimits& safetyLimits,
                                 uint32_t nowMs, uint32_t commTimeoutMs) {
  // Step 1: are we allowed to start at all?
  if (state == MotionState::FAULT) return reject("FAULT");
  if (busy()) return reject("BUSY");
  if (!isfinite(target.x) || !isfinite(target.y) || !isfinite(target.z)) return reject("BAD_TARGET");
  if (duration < MIN_DURATION_MS || duration > MAX_DURATION_MS) return reject("BAD_DURATION");

  // Step 2: the pose we start from must itself be fine.
  for (int m = 0; m < 3; m++) { exact[m] = startUs[m]; speed[m] = 0; }
  Safety s = checkPose(leg, safetyLimits, exact);
  if (s != Safety::OK) { lastCode = safetyName(s); index = 0; return false; }
  FkResult fk = forwardKinematics(leg, exact, leg.branch);
  configurationOf(leg, fk, legFlip, crankFlip);

  // Step 3: remember the job. The planning itself happens in update(), one sample at a time.
  limits = safetyLimits;
  from = fk.foot;                                           // the ESTIMATED foot: from the commanded PWM, not measured
  to = target;
  durationMs = duration;
  samples = (duration + SAMPLE_MS - 1) / SAMPLE_MS;         // round up
  dt = duration / 1000.0 / samples;
  for (int m = 0; m < 3; m++) { plan[0][m] = startUs[m]; lastSent[m] = startUs[m]; }
  index = 1;                                                // sample 0 is the start itself
  timeoutMs = commTimeoutMs;
  lastFeedMs = nowMs;
  lastCode = "";
  state = MotionState::PLANNING;
  return true;
}

const char* MotionController::planSample() {
  // Step 0: if the END can't be reached at all, say so at once instead of finding some problem on the way.
  if (index == 1 && allSolutions(leg, to, 0, ik.all) == 0) return ikStatusName(IkStatus::UNREACHABLE);
  // Step 1: where should the foot be? A straight line, with the smooth ramp in time.
  double r = smoothRamp((double)index / samples);
  Vec3 target = {from.x + r * (to.x - from.x), from.y + r * (to.y - from.y), from.z + r * (to.z - from.z)};
  // Step 2: IK, starting from the previous sample. Never with permission to switch configuration.
  solveIk(leg, target, exact, false, ik);
  if (ik.status != IkStatus::SOLVED) return ikStatusName(ik.status);
  const double* pwm = ik.chosen.pwm;
  // Step 3: the pose, both exact and rounded to the whole us that will really be sent.
  double whole[3];
  for (int m = 0; m < 3; m++) whole[m] = roundUs(pwm[m]);
  Safety s = checkPose(leg, limits, pwm);
  if (s == Safety::OK) s = checkPose(leg, limits, whole);
  // Step 4: still the same configuration?
  if (s == Safety::OK) s = checkConfiguration(leg, pwm, legFlip, crankFlip);
  // Step 5: speed, jumps and acceleration. At the very end the leg has to stop: speed 0 comes after the last sample.
  double newSpeed[3], rest[3] = {0, 0, 0};
  if (s == Safety::OK) s = checkStep(leg, limits, exact, pwm, dt, newSpeed);
  if (s == Safety::OK) s = checkAcceleration(limits, speed, newSpeed, dt);
  if (s == Safety::OK && index == samples) s = checkAcceleration(limits, newSpeed, rest, dt);
  // Rounding may make a step slightly bigger. That one may not be a jump either.
  for (int m = 0; m < 3; m++)
    if (s == Safety::OK && fabs(whole[m] - plan[index - 1][m]) > limits.maxStepUs) s = Safety::JUMP;
  if (s != Safety::OK) return safetyName(s);
  // Step 6: fine. Store it.
  for (int m = 0; m < 3; m++) { plan[index][m] = (int16_t)whole[m]; exact[m] = pwm[m]; speed[m] = newSpeed[m]; }
  return nullptr;
}

MotionEvent MotionController::update(uint32_t nowMs, int command[3]) {
  if (!busy()) return MotionEvent::NONE;
  // Is the other side still there? (nowMs - lastFeedMs also works when millis() starts again at 0 after 49 days.)
  if (timeoutMs != 0 && nowMs - lastFeedMs > timeoutMs) { stopWith(Fault::COMM_TIMEOUT); return MotionEvent::FAULT; }

  if (state == MotionState::PLANNING) {
    const char* problem = planSample();
    if (problem) {                                          // one bad sample: the whole plan is thrown away
      lastCode = problem;
      state = MotionState::IDLE;
      return MotionEvent::REJECTED;
    }
    if (++index <= samples) return MotionEvent::NONE;       // ++ adds 1 first. More samples to plan: next time
    index = 1;
    startedMs = nowMs;
    state = MotionState::MOVING;
    return MotionEvent::STARTED;
  }

  // MOVING: is the next sample due yet?
  uint32_t dueMs = (uint32_t)((uint64_t)index * durationMs / samples);    // ms after the start (64 bits: can't overflow)
  uint32_t elapsed = nowMs - startedMs;
  if (elapsed < dueMs) return MotionEvent::NONE;
  uint32_t late = elapsed - dueMs;
  if (late > MAX_LATE_MS) { stopWith(Fault::TIMING); return MotionEvent::FAULT; }
  // A bit late? Then do everything that follows later too. Catching up would mean moving too fast.
  startedMs += late;

  // Last check, just before the values leave this module.
  double next[3], before[3], ignored[3];
  for (int m = 0; m < 3; m++) { next[m] = plan[index][m]; before[m] = lastSent[m]; }
  SafetyLimits now = limits;
  now.maxSpeedDegS = limits.maxSpeedDegS + 2 / leg.usPerDeg / dt;         // rounding to whole us may add up to 1 us at each end
  Safety s = checkPose(leg, limits, next);
  if (s == Safety::OK) s = checkStep(leg, now, before, next, dt, ignored);
  if (s != Safety::OK) { lastCode = safetyName(s); stopWith(Fault::SAFETY); return MotionEvent::FAULT; }

  for (int m = 0; m < 3; m++) command[m] = lastSent[m] = plan[index][m];
  if (++index <= samples) return MotionEvent::SEND;
  state = MotionState::IDLE;
  return MotionEvent::DONE;
}

void MotionController::stopWith(Fault f) {
  if (f != Fault::SAFETY) lastCode = faultName(f);
  if (fault != Fault::EMERGENCY_STOP) fault = f;            // an emergency stop is never replaced by a smaller fault
  state = MotionState::FAULT;
}

bool MotionController::clear() {
  if (busy()) return false;
  fault = Fault::NONE;
  state = MotionState::IDLE;
  samples = index = 0;
  return true;
}

const char* faultName(Fault f) {
  switch (f) {
    case Fault::NONE: return "NONE";
    case Fault::EMERGENCY_STOP: return "EMERGENCY_STOP";
    case Fault::COMM_TIMEOUT: return "COMM_TIMEOUT";
    case Fault::TIMING: return "TIMING";
    case Fault::OUTPUT_FAILED: return "OUTPUT_FAILED";
    case Fault::SAFETY: return "SAFETY";
  }
  return "?";
}

const char* stateName(MotionState s) {
  switch (s) {
    case MotionState::IDLE: return "IDLE";
    case MotionState::PLANNING: return "PLANNING";
    case MotionState::MOVING: return "MOVING";
    case MotionState::FAULT: return "FAULT";
  }
  return "?";
}
