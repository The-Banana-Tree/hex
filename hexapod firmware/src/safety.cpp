// safety.cpp - see safety.h.

#include "safety.h"
#include <math.h>

Safety checkPose(const LegModel& leg, const SafetyLimits& limits, const double pwm[3]) {
  // 1) Is it a number at all, and inside the motor's limits? Both the fixed range and the active one.
  for (int m = 0; m < 3; m++) {
    if (!isfinite(pwm[m])) return Safety::BAD_PWM;
    if (pwm[m] < leg.pwmMin[m] || pwm[m] > leg.pwmMax[m]) return Safety::PWM_LIMIT;
    if (pwm[m] < limits.lo[m] || pwm[m] > limits.hi[m]) return Safety::PWM_LIMIT;
  }
  // 2) The firmware's femur-knee rule.
  double offset = (pwm[KNEE_M] - leg.neutralUs) - limits.kneeFollow * (pwm[FEMUR_M] - leg.neutralUs);
  if (offset < limits.coupleMin || offset > limits.coupleMax) return Safety::COUPLING;
  // 3) Can the linkage close, and is it away from every singularity?
  FkResult fk = forwardKinematics(leg, pwm, leg.branch);
  if (!fk.ok) return Safety::IMPOSSIBLE;
  if (fk.warnings != 0) return Safety::SINGULAR;
  // 4) Independent branch check: P0 must be on the assembled side of the line A -> P1 (cross product).
  double side = (fk.P1.x - fk.A.x) * (fk.P0.y - fk.A.y) - (fk.P1.y - fk.A.y) * (fk.P0.x - fk.A.x);
  if (side * leg.branch <= 0) return Safety::WRONG_BRANCH;
  return Safety::OK;
}

Safety checkConfiguration(const LegModel& leg, const double pwm[3], int legFlip, int crankFlip) {
  FkResult fk = forwardKinematics(leg, pwm, leg.branch);
  if (!fk.ok) return Safety::IMPOSSIBLE;
  int l, c;
  configurationOf(leg, fk, l, c);
  if (l == 0 || c == 0 || l != legFlip || c != crankFlip) return Safety::CONFIGURATION;
  return Safety::OK;
}

Safety checkStep(const LegModel& leg, const SafetyLimits& limits, const double from[3], const double to[3], double dt, double speed[3]) {
  for (int m = 0; m < 3; m++) {
    double change = to[m] - from[m];
    speed[m] = change / leg.usPerDeg / dt;                  // us -> degrees -> degrees per second
    if (!(fabs(change) <= limits.maxStepUs)) return Safety::JUMP;             // "not <=" also refuses nan
    if (!(fabs(speed[m]) <= limits.maxSpeedDegS + 1e-9)) return Safety::TOO_FAST;
  }
  return Safety::OK;
}

Safety checkAcceleration(const SafetyLimits& limits, const double before[3], const double after[3], double dt) {
  for (int m = 0; m < 3; m++)
    if (!(fabs(after[m] - before[m]) / dt <= limits.maxAccelDegS2)) return Safety::ACCELERATION;
  return Safety::OK;
}

const char* safetyName(Safety s) {
  switch (s) {
    case Safety::OK: return "OK";
    case Safety::BAD_PWM: return "BAD_PWM";
    case Safety::PWM_LIMIT: return "PWM_LIMIT";
    case Safety::COUPLING: return "COUPLING";
    case Safety::IMPOSSIBLE: return "IMPOSSIBLE";
    case Safety::SINGULAR: return "SINGULAR";
    case Safety::WRONG_BRANCH: return "WRONG_BRANCH";
    case Safety::CONFIGURATION: return "CONFIGURATION";
    case Safety::TOO_FAST: return "TOO_FAST";
    case Safety::JUMP: return "JUMP";
    case Safety::ACCELERATION: return "ACCELERATION";
  }
  return "?";
}
