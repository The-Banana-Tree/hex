// jog_controller.cpp - see jog_controller.h.

#include "jog_controller.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static double size(Vec3 v) { return sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
static bool same(Vec3 a, Vec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

// ---- messages

uint16_t crc16(const char* text, int length) {
  uint16_t crc = 0xFFFF;
  for (int i = 0; i < length; i++) {
    crc ^= (uint16_t)((uint8_t)text[i] << 8);
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

bool parseJog(const char* line, JogMessage& m) {
  // Step 1: the checksum. The last word must be the CRC of everything before it.
  const char* space = strrchr(line, ' ');
  if (!space || strlen(space + 1) != 4) return false;
  char crc[5];
  snprintf(crc, sizeof crc, "%04x", crc16(line, (int)(space - line)));
  if (strcmp(crc, space + 1) != 0) return false;
  // Step 2: the numbers. Write them back as text: only exactly the same text is accepted ("1x" or " 1" isn't).
  unsigned seq; int vx, vy, vz, a;
  char again[80];
  if (sscanf(line, "home %5u ", &seq) == 1) {
    snprintf(again, sizeof again, "home %u %s", seq, crc);
    if (strcmp(again, line) != 0 || seq > 65535) return false;
    m = {(uint16_t)seq, {0, 0, 0}, JOG_MIN_ACCEL, true};
    return true;
  }
  if (sscanf(line, "jog %5u %5d %5d %5d %5d ", &seq, &vx, &vy, &vz, &a) != 5) return false;
  snprintf(again, sizeof again, "jog %u %d %d %d %d %s", seq, vx, vy, vz, a, crc);
  if (strcmp(again, line) != 0 || seq > 65535) return false;
  // Step 3: the limits. Too fast is refused, not reduced.
  m = {(uint16_t)seq, {vx / 10.0, vy / 10.0, vz / 10.0}, (double)a, false};
  return size(m.velocity) <= JOG_MAX_SPEED + 0.1 && size(m.velocity) <= a * JOG_STOP_S + 0.1 && a >= JOG_MIN_ACCEL && a <= JOG_MAX_ACCEL;
}

bool parseTrim(const char* line, double& crankDeg, double& shaftMm) {
  int crank, shaft;
  char body[40], again[48];
  if (sscanf(line, "trim %4d %4d ", &crank, &shaft) != 2) return false;
  int n = snprintf(body, sizeof body, "trim %d %d", crank, shaft);
  snprintf(again, sizeof again, "%s %04x", body, crc16(body, n));
  if (strcmp(again, line) != 0 || abs(crank) > MAX_TRIM_CRANK || abs(shaft) > MAX_TRIM_SHAFT) return false;   // never clamped
  crankDeg = crank / 10.0;
  shaftMm = shaft / 10.0;
  return true;
}

bool JogController::isNew(uint32_t nowMs, uint16_t seq) const {
  if (!linked || nowMs - lastFeedMs > JOG_FAULT_MS) return true;      // a new connection may start anywhere
  uint16_t ahead = (uint16_t)(seq - lastSeq);                         // also right when seq goes from 65535 to 0
  return ahead != 0 && ahead < 32768;
}

// ---- moving

bool JogController::start(const int pose[3], uint32_t nowMs) {
  for (int m = 0; m < 3; m++) { now.exact[m] = now.us[m] = pose[m]; now.speed[m] = 0; }
  Safety s = checkPose(leg, limits, now.exact);
  if (s != Safety::OK) { why = safetyName(s); return false; }
  FkResult fk = forwardKinematics(leg, now.exact, leg.branch);
  configurationOf(leg, fk, legFlip, crankFlip);
  now.p = fk.foot;                          // ESTIMATED from the commanded PWM, not measured
  now.v = {0, 0, 0};
  safeCount = safeNext = 0;                 // standing still: nothing to brake
  dueMs = nowMs + JOG_MS;
  moving = true;
  return true;
}

void JogController::ask(Vec3 velocity, double acceleration, const int pose[3], const SafetyLimits& newLimits, uint32_t nowMs) {
  if (fault) return;
  bool zero = size(velocity) == 0;
  mustHear = !zero;
  if (zero) needRelease = false;            // all keys are up: the next key counts again
  else if (needRelease) return;
  bool changed = !same(velocity, wanted) || acceleration != accel;
  wanted = velocity;
  accel = acceleration;
  if (zero) { planning = planReady = false; return; }
  if (!moving) {
    limits = newLimits;
    if (!start(pose, nowMs)) { release(); return; }
    changed = true;
  }
  if (changed) scale = 1;
  if (changed) { planning = true; planReady = false; planCount = 0; }   // the old candidate went the wrong way
}

// Calculates one sample of the candidate: sample 0 goes towards the wanted velocity, the others brake.
const char* JogController::planStep() {
  tooFast = false;
  const State& before = planCount ? plan[planCount - 1] : now;
  if (planCount >= JOG_PATH) return "TOO_LONG";
  State& s = plan[planCount];
  double dt = JOG_MS / 1000.0, change = accel * dt;
  // Step 1: the new velocity. Never changes by more than accel * dt.
  Vec3 goal = planCount ? Vec3{0, 0, 0} : Vec3{wanted.x * scale, wanted.y * scale, wanted.z * scale};
  Vec3 d = {goal.x - before.v.x, goal.y - before.v.y, goal.z - before.v.z};
  double part = size(d) > change ? change / size(d) : 1;
  s.v = {before.v.x + part * d.x, before.v.y + part * d.y, before.v.z + part * d.z};
  if (part == 1) s.v = goal;
  // Step 2: the new place, and its motor commands. Never with permission to switch configuration.
  s.p = {before.p.x + s.v.x * dt, before.p.y + s.v.y * dt, before.p.z + s.v.z * dt};
  solveIk(leg, s.p, before.exact, false, ik);
  if (ik.status != IkStatus::SOLVED) return ikStatusName(ik.status);
  // Step 3: safety, exact and rounded to the whole us that will be sent.
  double whole[3], old[3], ignored[3];
  for (int m = 0; m < 3; m++) {
    s.exact[m] = ik.chosen.pwm[m];
    s.us[m] = (int)floor(s.exact[m] + 0.5);
    whole[m] = s.us[m];
    old[m] = before.us[m];
  }
  Safety c = checkPose(leg, limits, s.exact);
  if (c == Safety::OK) c = checkPose(leg, limits, whole);
  if (c == Safety::OK) c = checkConfiguration(leg, s.exact, legFlip, crankFlip);
  if (c == Safety::OK) c = checkStep(leg, limits, before.exact, s.exact, dt, s.speed);
  if (c == Safety::OK) c = checkAcceleration(limits, before.speed, s.speed, dt);
  SafetyLimits rounded = limits;
  rounded.maxSpeedDegS += 2 / leg.usPerDeg / dt;                      // rounding may add up to 1 us at each end
  if (c == Safety::OK) c = checkStep(leg, rounded, old, whole, dt, ignored);
  tooFast = c == Safety::TOO_FAST || c == Safety::JUMP || c == Safety::ACCELERATION;
  if (c != Safety::OK) return safetyName(c);
  planCount++;
  // Step 4: standing still at the end? Then the whole little path is fine.
  if (size(s.v) == 0) { planReady = true; planning = false; }
  return nullptr;
}

const char* JogController::finalCheck(const State& s) {
  double from[3], to[3], ignored[3], dt = JOG_MS / 1000.0;
  for (int m = 0; m < 3; m++) { from[m] = now.us[m]; to[m] = s.us[m]; }
  SafetyLimits rounded = limits;
  rounded.maxSpeedDegS += 2 / leg.usPerDeg / dt;
  Safety c = checkPose(leg, limits, to);
  if (c == Safety::OK) c = checkStep(leg, rounded, from, to, dt, ignored);
  return c == Safety::OK ? nullptr : safetyName(c);
}

JogEvent JogController::update(uint32_t nowMs, int us[3]) {
  if (!moving) return JogEvent::NONE;
  // Step 1: the watchdog. First brake; if the PC stays silent, fault.
  uint32_t silent = nowMs - lastFeedMs;
  if (silent > JOG_STOP_MS && size(wanted) > 0) { why = "LINK_SILENT"; release(); }

  if (nowMs - dueMs >= 0x80000000u) {       // not due yet (also right when millis() starts again at 0)
    // Step 2: there's time left: calculate one sample of the candidate.
    if (planning) {
      const char* problem = planStep();
      if (problem && tooFast && scale > JOG_MIN_SCALE) {              // too fast for a joint: try again, slower
        scale /= 2;
        planCount = 0;
      } else if (problem) { why = problem; release(); }               // brake, and wait until the key is released
    }
    return JogEvent::NONE;
  }
  // Step 3: a sample is due.
  uint32_t late = nowMs - dueMs;
  if (late > JOG_LATE_MS) { why = "TIMING"; stopNow("TIMING"); return JogEvent::FAULT; }
  dueMs = nowMs + JOG_MS;                   // late is late: no catching up
  if (planReady) {                          // the candidate, with its own way to stop, replaces the old one
    for (int i = 0; i < planCount; i++) safe[i] = plan[i];
    safeCount = planCount;
    safeNext = 0;
    scale = scale * 1.1 < 1 ? scale * 1.1 : 1;                        // it worked: try a little faster next time
    why = "OK";
  } else if (size(wanted) > 0) lateCount++;
  planReady = planning = false;
  if (safeNext >= safeCount) {              // the braking path is finished: standing still
    if (size(wanted) > 0) { planning = true; planCount = 0; return JogEvent::NONE; }
    moving = false;
    return JogEvent::STOPPED;
  }
  const char* problem = finalCheck(safe[safeNext]);
  if (problem) { why = problem; stopNow("SAFETY"); return JogEvent::FAULT; }
  now = safe[safeNext++];
  for (int m = 0; m < 3; m++) us[m] = now.us[m];
  if (size(wanted) > 0) { planning = true; planCount = 0; }           // start on the next candidate
  return JogEvent::SEND;
}
