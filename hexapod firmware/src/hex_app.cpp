// hex_app.cpp - see hex_app.h.

#include <Arduino.h>
#include "hex_app.h"
#include "command_parser.h"
#include "motion_controller.h"
#include "jog_controller.h"

static const int LEG_ID = 1;                  // the only leg for now
static const uint32_t JSON_TIMEOUT_MS = 1000; // a move sent as JSON needs a message (e.g. ping) at least this often

static MotionController motion;               // static: lives in fixed memory, not on the small stack
static JogController jog;                     // the keyboard (real-time) moves
static IkResult ikResult;
static bool dryRun = true;                    // ALWAYS on after a reset
static bool armed = false;                    // permission for ONE foot move on the motors
static bool jogMode = false;                  // was the current move started by the keyboard (H)?
static unsigned jogDropped = 0;               // damaged or repeated keyboard lines
static uint32_t lastTelMs = 0;
static bool jsonMove = false;                 // was the current move sent as JSON? Then report as JSON
static int simUs[3] = {1500, 1500, 1500};     // the imaginary motors of the dry-run

// Where are the motors now? In dry-run the imaginary ones, otherwise the last commanded ones. Never measured!
static void currentPose(int us[3]) {
  if (dryRun) for (int m = 0; m < 3; m++) us[m] = simUs[m];
  else hwGetPose(us);
}

// The limits for foot and keyboard moves. The unverified build is faster: the owner's choice, NOT measured servo limits.
// The PWM range is the firmware's full range in both, and the coupling window always counts.
static void footLimits(SafetyLimits& limits) {
  hwGetLimits(limits);
#if ASSUME_UNVERIFIED
  limits.maxSpeedDegS = 100;                  // the same as "fast"
  limits.maxStepUs = 40;                      // 100 deg/s during one 40 ms keyboard sample
  limits.maxAccelDegS2 = 1000;
#endif
}

// Every answer goes through here: "ok CODE text" or "error CODE text", or the same as JSON.
static void report(bool json, bool ok, const char* code, const char* text) {
  if (json) Serial.printf("{\"ok\":%s,\"code\":\"%s\",\"message\":\"%s\"}\n", ok ? "true" : "false", code, text);
  else Serial.printf("%s %s: %s\n", ok ? "ok" : "error", code, text);
}

static const char* warningText(int w) {       // the most important warning of a pose
  if (w & WARN_REACH) return "NEAR_REACH_LIMIT";
  if (w & WARN_CRANK) return "CRANK_SINGULARITY";
  if (w & WARN_LEG) return "LEG_SINGULARITY";
  if (w & WARN_COXA) return "COXA_SINGULARITY";
  if (w & WARN_TRANSMISSION) return "POOR_TRANSMISSION";
  return "none";
}

static void doFk(bool json) {
  int us[3];
  char text[160];
  currentPose(us);
  double pwm[3] = {(double)us[0], (double)us[1], (double)us[2]};
  FkResult fk = forwardKinematics(motion.leg, pwm, motion.leg.branch);
  if (!fk.ok) { report(json, false, "IMPOSSIBLE", "the commanded pose is impossible in this model"); return; }
  snprintf(text, sizeof text, "foot %.3f %.3f %.3f mm, pwm %d %d %d, warning %s, %s, estimated not measured",   // snprintf can't write past the end
           fk.foot.x, fk.foot.y, fk.foot.z, us[0], us[1], us[2], warningText(fk.warnings), dryRun ? "dry-run" : "commanded");
  report(json, true, "FK", text);
}

static void doIk(const Command& c) {
  int us[3];
  char text[200];
  currentPose(us);
  double pwm[3] = {(double)us[0], (double)us[1], (double)us[2]};
  solveIk(motion.leg, {c.x, c.y, c.z}, pwm, false, ikResult);
  if (ikResult.status != IkStatus::SOLVED) { report(c.json, false, ikStatusName(ikResult.status), "no motor command for this point"); return; }
  const IkSolution& s = ikResult.chosen;
  SafetyLimits limits;
  footLimits(limits);
  FkResult fk = forwardKinematics(motion.leg, s.pwm, motion.leg.branch);
  snprintf(text, sizeof text, "pwm %.3f %.3f %.3f, angle %.3f %.3f %.3f, error %.6f mm, warning %s, safety %s, not moved",
           s.pwm[0], s.pwm[1], s.pwm[2], fk.angle[0], fk.angle[1], fk.angle[2], s.error, warningText(fk.warnings),
           safetyName(checkPose(motion.leg, limits, s.pwm)));
  report(c.json, true, "IK", text);
}

static void doFoot(const Command& c, uint32_t now) {
  if (motion.currentState() != MotionState::IDLE) {           // the most important reason first
    if (motion.busy()) report(c.json, false, "BUSY", "a foot move is in progress (x = stop)");
    else report(c.json, false, "FAULT", "stopped by a fault or emergency stop. Type clear first");
    return;
  }
  if (jog.busy()) { report(c.json, false, "BUSY", "the keyboard is moving the foot"); return; }
  if (jog.faulted()) { report(c.json, false, "FAULT", "keyboard control stopped by a fault. Type clear first"); return; }
  if (hwMoving()) { report(c.json, false, "BUSY", "a manual move is still in progress"); return; }
  if (!dryRun && !(hwEnergised() && armed)) {
    report(c.json, false, "NOT_ARMED", "the motors may not move: use dryrun, or 'on' and then 'arm'");
    return;
  }
  int us[3];
  SafetyLimits limits;
  currentPose(us);
  footLimits(limits);
  if (!motion.startFoot({c.x, c.y, c.z}, c.durationMs, us, limits, now, c.json ? JSON_TIMEOUT_MS : 0)) {
    report(c.json, false, motion.code(), "foot command refused");
    return;
  }
  jogMode = false;
  jsonMove = c.json;
  report(c.json, true, "PLANNING", dryRun ? "dry-run" : "HARDWARE");
}

static void doStatus(bool json) {
  int us[3];
  char text[200];
  currentPose(us);
  snprintf(text, sizeof text, "state %s, fault %s, %s, outputs %s, armed %s, pwm %d %d %d, foot hardware %s, sample %d/%d",
           stateName(motion.currentState()), faultName(motion.currentFault()), dryRun ? "DRY-RUN" : "LIVE",
           hwEnergised() ? "ON" : "OFF", armed ? "yes" : "no", us[0], us[1], us[2],
           ALLOW_FOOT_HARDWARE ? "allowed" : "compiled out", motion.busy() ? motion.badSample() : 0, motion.busy() ? motion.sampleCount() : 0);
  report(json, true, "STATUS", text);
}

static void doHelp() {
  Serial.println("--------------------- foot control (dry-run is ON after a reset) ---------------------");
  Serial.println(" fk                          estimated foot position (from commanded PWM, not measured)");
  Serial.println(" ik <x> <y> <z>              motor commands for a point; nothing moves");
  Serial.println(" foot <x> <y> <z> <ms>       plan a straight foot move, check ALL of it, then run it");
  Serial.println(" status                      state, faults, commanded pulses");
  Serial.println(" dryrun [on|off]             on: simulate only, motors can't be switched on");
  Serial.println(" arm / disarm                permission for ONE foot move on the motors (if compiled in)");
  Serial.println(" clear                       leave a fault or emergency stop");
  Serial.println(" fast / slow                 manual moves at about 100 or 33 deg/s (slow after a reset)");
  Serial.println(" timing                      slowest calculation step so far, then starts again at 0");
  Serial.println(" x                           EMERGENCY STOP (or the BOOT button)");
  Serial.println(" ping                        answers pong       h  manual motor commands");
  Serial.println(" JSON works too: {\"command\":\"move_foot\",\"leg\":1,\"x\":30,\"y\":10,\"z\":-90,\"duration_ms\":2000}");
  Serial.println(" Accepted means the maths works. It does NOT mean mechanically safe.");
}

static void doArm() {
  if (!ALLOW_FOOT_HARDWARE) { report(false, false, "COMPILED_OUT", "this firmware can't move the motors with foot commands"); return; }
  if (dryRun) { report(false, false, "DRY_RUN", "type 'dryrun off' first"); return; }
  if (!hwEnergised()) { report(false, false, "OUTPUTS_OFF", "type 'on' first"); return; }
  if (jog.busy() || jog.faulted() || motion.currentState() != MotionState::IDLE) { report(false, false, "NOT_IDLE", "busy, or in a fault"); return; }
  armed = true;
  report(false, true, "ARMED", "the NEXT foot command moves the motors");
}

static void setDryRun(bool on) {
  if (motion.busy() || jog.busy()) { report(false, false, "BUSY", "a foot move is in progress"); return; }
  if (on && hwEnergised()) { report(false, false, "OUTPUTS_ON", "the motors are on: type x first"); return; }
  dryRun = on;
  armed = false;
  report(false, true, on ? "DRY_RUN" : "LIVE", on ? "nothing can move" : "manual motor commands work; 'on' will move the servos");
}

void hexBegin() {
  Serial.println("Hex controller: DRY-RUN is ON, foot control is simulated. Type 'help'.");
#if ASSUME_UNVERIFIED
  Serial.println("UNVERIFIED BUILD: foot and keyboard moves CAN move the motors. Channels, directions and calibration are only ASSUMED.");
#endif
}

bool hexMaySwitchOn() {
  if (dryRun) report(false, false, "DRY_RUN", "type 'dryrun off' before switching the motors on");
  return !dryRun;
}

void hexOnAllOff() {
  motion.emergencyStop();
  jog.stopNow("EMERGENCY_STOP");
  armed = false;
}

void hexLineTooLong() { report(false, false, "MALFORMED", "line too long, ignored"); }

// ---- keyboard control

// Where the keyboard goes with H: femur 1380, knee 1180. Neutral is right beside a flip point of the crank.
static const double HOME_PWM[3] = {1500, 1380, 1180};
static const uint32_t HOME_MS = ASSUME_UNVERIFIED ? 8000 : 4000;   // slower if nothing is verified
static const char* jogNote = "";              // why the keyboard can't move right now, "" if it can

static const char* jogBlocked() {
  if (motion.currentState() == MotionState::FAULT || jog.faulted()) return "FAULT";
  if (motion.busy()) return "HOMING";
  if (hwMoving()) return "MANUAL_MOVE";
  if (!dryRun && !ALLOW_FOOT_HARDWARE) return "COMPILED_OUT";
  if (!dryRun && !(hwEnergised() && armed)) return "NOT_ARMED";
  return "";
}

static void doHome(uint32_t now) {
  int us[3];
  SafetyLimits limits;
  if (*jogBlocked() || jog.busy()) { jogNote = jog.busy() ? "RELEASE_KEYS_FIRST" : jogBlocked(); return; }
  currentPose(us);
  footLimits(limits);
  Vec3 foot = forwardKinematics(motion.leg, HOME_PWM, motion.leg.branch).foot;
  if (!motion.startFoot(foot, HOME_MS, us, limits, now, JSON_TIMEOUT_MS)) { jogNote = motion.code(); return; }
  jogMode = true;
  jsonMove = false;
}

// Returns false if it isn't a keyboard line at all. A damaged one is dropped silently, and doesn't count for the watchdog.
static bool handleJog(const char* line, uint32_t now) {
  if (strncmp(line, "jog ", 4) && strncmp(line, "home ", 5)) return false;
  JogMessage m;
  if (!parseJog(line, m) || !jog.isNew(now, m.seq)) { jogDropped++; return true; }
  jog.feed(now, m.seq);
  motion.feed(now);                           // a home move needs the same watchdog
  if (m.home) { doHome(now); return true; }
  jogNote = jogBlocked();
  if (*jogNote) { jog.release(); return true; }
  int us[3];
  SafetyLimits limits;
  currentPose(us);
  footLimits(limits);
  jog.ask(m.velocity, m.accel, us, limits, now);
  return true;
}

// tel <state> <note> <x> <y> <z> <3 angles> <3 pwm> <outputs> <late> <dropped> <crc>. Short: it has to fit in the 128 byte send buffer.
static void sendTelemetry(uint32_t now) {
  int us[3];
  char text[150];
  currentPose(us);
  double pwm[3] = {(double)us[0], (double)us[1], (double)us[2]};
  FkResult fk = forwardKinematics(motion.leg, pwm, motion.leg.branch);
  const char* state = motion.currentState() == MotionState::FAULT ? faultName(motion.currentFault()) : jog.faulted() ? jog.faultText()
                    : motion.busy() ? "HOMING" : jog.busy() ? "MOVING" : "STOPPED";
  int n = snprintf(text, sizeof text, "tel %s %s %.1f %.1f %.1f %.1f %.1f %.1f %d %d %d %s%s %u %u", state, *jogNote ? jogNote : jog.code(),
                   fk.ok ? fk.foot.x : 0, fk.ok ? fk.foot.y : 0, fk.ok ? fk.foot.z : 0, fk.angle[0], fk.angle[1], fk.angle[2],
                   us[0], us[1], us[2], dryRun ? "DRY" : "LIVE", hwEnergised() ? "+ON" : "", jog.late(), jogDropped);
  if (n > 0 && n < (int)sizeof text) Serial.printf("%s %04x\n", text, crc16(text, n));
  lastTelMs = now;
}

static void jogUpdate(uint32_t now) {
  int us[3];
  if (jog.isLost(now)) { jog.stopNow("COMM_TIMEOUT"); armed = false; report(false, false, "COMM_TIMEOUT", "keyboard link lost, holding. Type clear to continue"); }
  JogEvent e = jog.update(now, us);
  if (e == JogEvent::SEND) {
    if (dryRun) {
      for (int m = 0; m < 3; m++) simUs[m] = us[m];
    } else if (!ALLOW_FOOT_HARDWARE || !armed || !hwEnergised() || !hwSend(us)) {
      if (!jog.faulted()) jog.stopNow("OUTPUT_FAILED");     // hwSend may have done an emergency stop already
      armed = false;
      report(false, false, "OUTPUT_FAILED", "the PWM could not be sent, keyboard move stopped");
    }
  } else if (e == JogEvent::FAULT) {
    armed = false;
    report(false, false, jog.faultText(), "keyboard move stopped, holding. Type clear to continue");
  }
  // Telemetry 10x per second while a keyboard is connected.
  if (jog.linkAlive(now) && now - lastTelMs >= 100) sendTelemetry(now);
}

// The two level adjustments. They change the MODEL, not the motors: nothing moves until the next key. 0 again after a reset.
static bool handleTrim(const char* line) {
  if (strncmp(line, "trim ", 5)) return false;
  double crank, shaft;
  char text[80];
  if (!parseTrim(line, crank, shaft)) { report(false, false, "MALFORMED", "trim refused, nothing changed"); return true; }
  if (motion.busy() || jog.busy()) { report(false, false, "BUSY", "trim only while standing still"); return true; }
  jog.release();                              // a key that's down now belongs to the old model
  motion.leg.crankTrimDeg = jog.leg.crankTrimDeg = crank;
  motion.leg.M1.x = jog.leg.M1.x = shaft;
  snprintf(text, sizeof text, "crank %+.1f deg, knee shaft %+.1f mm", crank, shaft);
  report(false, true, "TRIM", text);
  return true;
}

bool hexHandle(const char* line) {
  uint32_t now = millis();
  if (handleTrim(line)) return true;
  if (handleJog(line, now)) return true;
  Command c = parseCommand(line);
  switch (c.type) {                           // these don't count as "still there", or don't need it
    case CommandType::STOP: hwEmergencyStop("JSON stop"); report(true, true, "STOPPED", "all outputs off"); return true;
    case CommandType::BAD: report(c.json, false, "MALFORMED", c.error); return true;
    case CommandType::NOT_MINE:
      // A manual command. Reading is always allowed. Anything else isn't, while a foot move is in progress.
      if (manualCommandMalformed(line)) { report(false, false, "MALFORMED", "manual command with a bad number, ignored"); return true; }
      if ((motion.busy() || jog.busy()) && strcmp(line, "s") && strcmp(line, "h") && strcmp(line, "?") && strcmp(line, "rec")) {
        report(false, false, "BUSY", "a foot move is in progress (x = stop)");
        return true;
      }
      return false;                           // main.cpp handles it
    default: break;
  }
  if (!jogMode) motion.feed(now);             // a valid command: the other side is still there
  if (c.leg != LEG_ID) { report(c.json, false, "NO_SUCH_LEG", "only leg 1 exists"); return true; }
  switch (c.type) {
    case CommandType::FK: doFk(c.json); break;
    case CommandType::IK: doIk(c); break;
    case CommandType::FOOT: doFoot(c, now); break;
    case CommandType::STATUS: doStatus(c.json); break;
    case CommandType::DRYRUN_ON: setDryRun(true); break;
    case CommandType::DRYRUN_OFF: setDryRun(false); break;
    case CommandType::ARM: doArm(); break;
    case CommandType::DISARM: armed = false; report(false, true, "DISARMED", "foot commands can't move the motors"); break;
    case CommandType::CLEAR:
      if (!jog.busy() && motion.clear()) jog.clear(), report(false, true, "CLEARED", "ready");
      else report(false, false, "BUSY", "a foot move is in progress (x = stop)");
      break;
    case CommandType::PING: report(c.json, true, "PONG", "alive"); break;
    case CommandType::HELP: doHelp(); break;
    default: break;
  }
  return true;
}

void hexUpdate(uint32_t now) {
  int us[3];
  char text[120];
  jogUpdate(now);
  MotionEvent e = motion.update(now, us);
  if (e == MotionEvent::SEND || e == MotionEvent::DONE) {
    if (dryRun) {
      for (int m = 0; m < 3; m++) simUs[m] = us[m];         // only the imaginary motors move
    } else if (!ALLOW_FOOT_HARDWARE || !armed || !hwEnergised() || !hwSend(us)) {   // the last lock on the door
      motion.outputFailed();
      armed = false;
      report(jsonMove, false, "OUTPUT_FAILED", "the PWM could not be sent, move stopped");
      return;
    }
  }
  switch (e) {
    case MotionEvent::REJECTED:
      armed = false;
      snprintf(text, sizeof text, "trajectory rejected at sample %d of %d, nothing moved", motion.badSample(), motion.sampleCount());
      report(jsonMove, false, motion.code(), text);
      break;
    case MotionEvent::STARTED:
      snprintf(text, sizeof text, "%d samples checked, %lu ms, %s", motion.sampleCount(), (unsigned long)motion.duration(), dryRun ? "dry-run" : "HARDWARE");
      report(jsonMove, true, "STARTED", text);
      break;
    case MotionEvent::DONE:
      armed = false;                                        // one arm = one move
      jogMode = false;
      report(jsonMove, true, "DONE", dryRun ? "dry-run move finished, no motor moved" : "move finished");
      doFk(jsonMove);
      break;
    case MotionEvent::FAULT:
      // The motors keep holding their last position: switching them off could drop the leg.
      armed = false;
      report(jsonMove, false, motion.code(), "move stopped, holding. Type clear to continue");
      break;
    default: break;
  }
}
