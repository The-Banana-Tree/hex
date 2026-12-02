// Hexapod leg - joint limit explorer (ESP32 DevKit V1 + PCA9685 + 3x MG996R)
//
// Purpose: find the SAFE WORKSPACE of the assembled leg by hand, before writing kinematics.
//
//   ch0 coxa   600-2400 us  (~0-180 deg, full range)
//   ch1 knee   900-2400 us  (~30-180 deg)   "bottom joint"
//   ch2 femur  600-2100 us  (~0-150 deg)    "top joint"
//
// How it keeps things safe:
//   - At power-up ALL OUTPUTS ARE OFF (servos limp). "on" energises them at 1500 us.
//   - Every move is done in 10 us steps (~1 deg), one step every 30 ms (~33 deg/s).
//   - Pulses can never leave the limits above (the "hard" limits), or the tighter limits
//     you record during the session with "lo" / "hi".
//   - Femur/knee coupling check (see COUPLING below): moves that would bend the knee too far
//     relative to the femur are refused, and a move that drifts out of bounds is halted.
//   - EMERGENCY STOP: type "x" + Enter, or press the BOOT button. All PWM outputs switch
//     off immediately (servos go limp).
//   - Nothing ever sweeps on its own. Joints only move when you command them.
//
// Angles shown are ESTIMATES from the 600-2400 us = 0-180 deg scale (10 us per degree).
// The MG996R has no feedback: the program knows what it COMMANDED, not where the joint is.
//
// Type "h" in the serial monitor for commands.
//
// ---- C++ quick notes for Python people ----
//   //  starts a comment (like # in Python).
//   ;   ends every statement.  { } mark a block (instead of Python's indentation).
//   Every variable has a fixed TYPE, written before its name:
//     int = whole number, float = decimal number, bool = true/false,
//     uint8_t / uint16_t / uint32_t = unsigned (never negative) ints of 8 / 16 / 32 bits.
//   const = this value can never change (a constant).
//   An Arduino program has no "main": the board calls setup() once, then loop() forever.

#include <Arduino.h>                   // like "import": core Arduino functions (Serial, delay, millis...)
#include <Wire.h>                      // I2C library (the 2-wire bus that talks to the PCA9685)
#include <Adafruit_PWMServoDriver.h>   // Adafruit's library for the PCA9685 servo board

// Everything between "#ifdef HEX_CONTROLLER" and "#endif" only exists in the hex_controller build.
// In the leg_limits build the compiler skips it, and this program is exactly what it always was.
#ifdef HEX_CONTROLLER
#include "hex_app.h"                   // foot control, see README.md
#endif

// ================= HARDWARE =================
const int      SDA_PIN    = 21;         // ESP32 pin used for I2C data
const int      SCL_PIN    = 22;         // ESP32 pin used for I2C clock
const uint8_t  PCA_ADDR   = 0x40;       // I2C address of the PCA9685 (0x.. = hexadecimal, 0x40 = 64)
const uint32_t PCA_OSC_HZ = 25000000;   // same as the other programs (PCA9685 internal clock: 25 MHz)
const float    SERVO_HZ   = 50;         // servos expect a pulse 50 times per second (every 20 ms)
const int      BUTTON_PIN = 0;          // BOOT button = emergency stop
const int      LED_PIN    = 2;          // on = outputs energised

// ================= JOINTS =================
const int NEUTRAL_US = 1500;            // 1500 microsecond pulse = servo middle position
const int STEP_US    = 10;              // size of one movement step
const uint32_t STEP_MS = 30;            // time between steps -> 10 us / 30 ms ~ 33 deg/s

// A "struct" groups related variables into one type - like a simple Python class
// with only attributes (no methods), or a dataclass.
struct Joint {
  const char* name;       // text name, e.g. "coxa" (const char* = a C-style string)
  uint8_t ch;             // which PCA9685 channel (0-15) this servo is plugged into
  int hardMin, hardMax;   // absolute limits from the spec - can never be exceeded
  int lo, hi;             // active limits: start = hard limits, tightened with lo / hi
  int us;                 // pulse we are commanding now
  int target;             // pulse we are moving towards
};                        // (structs end with "};")

// An array of 3 Joints - like a Python list, but fixed size and every item the same type.
// Each { } fills the struct fields in order; fields not listed (lo, hi, us, target) start at 0.
// The order here (coxa, femur, knee) is the order used everywhere in the code, e.g. "set <c> <f> <k>".
// The "ch" number is what actually decides which servo moves, so it doesn't have to match the order.
Joint J[] = {
  // name     ch  hardMin hardMax
  { "coxa",  0,   600,   2400 },        // J[0] = hip joint (swings leg forward/back), plugged into ch0
  { "femur", 2,   600,   2100 },        // J[1] = upper leg (lifts leg up/down), plugged into ch2
  { "knee",  1,   900,   2400 },        // J[2] = lower leg, plugged into ch1
};
const int NJ = 3;                        // number of joints (C++ arrays don't know their own length easily)
const int COXA = 0, FEMUR = 1, KNEE = 2; // readable names for the indexes: J[FEMUR] instead of J[1]

// ================= COUPLING (femur <-> knee) =================
// On many hexapod legs the knee servo's horn angle and the actual knee angle are linked
// through the femur: tilting the femur also changes the knee's real angle, or pushes the
// knee linkage towards a bind. So a knee pulse that's safe with the femur at 1500 might
// not be safe with the femur at 2200.
//
// We track the knee pulse RELATIVE to the femur:
//     offset = (knee - 1500) - KNEE_FOLLOW * (femur - 1500)
// and keep that offset inside [coupleMin, coupleMax].
//
//   KNEE_FOLLOW = +1 : the knee must turn the SAME way as the femur to keep the lower leg's
//                      angle to the femur constant.
//   KNEE_FOLLOW = -1 : it must turn the OPPOSITE way (e.g. mirrored servo mounting).
//
// How to tell: type "link" and move the femur. With link on, the knee follows the femur by
// KNEE_FOLLOW. If the lower leg now keeps the same angle to the upper leg, the sign is right.
// If the knee bends twice as much instead, flip the sign below and re-upload.
const int KNEE_FOLLOW = +1;  // +1 or -1, see above
int coupleMin = -300;   // start conservative (+-300 us ~ +-30 deg). Widen with
int coupleMax = +300;   // "couple <min> <max>" as you confirm more of the workspace.
bool linkMode = false;  // when on, moving the femur moves the knee along with it

// A function: "int" before the name is the type it returns (Python: def coupleOffset(femurUs, kneeUs) -> int)
int coupleOffset(int femurUs, int kneeUs) {
  return (kneeUs - NEUTRAL_US) - KNEE_FOLLOW * (femurUs - NEUTRAL_US);  // the formula from above
}

// ================= RECORDED POINTS =================
struct Mark { int c, f, k; };   // one saved pose: coxa, femur, knee pulses
const int MAX_MARKS = 40;       // room for at most 40 saved poses
Mark marks[MAX_MARKS];          // fixed-size array of 40 Marks (C++ arrays can't grow like Python lists)
int nMarks = 0;                 // how many of those 40 slots are actually used

// ================= STATE =================
// These are "global" variables: declared outside any function, so every function can use them.
Adafruit_PWMServoDriver pca(PCA_ADDR, Wire);  // create the PCA9685 object (Python: pca = Adafruit_PWMServoDriver(PCA_ADDR, Wire))
bool  pcaReady   = false;   // true once the PCA9685 was found at start-up
bool  energised  = false;   // false = all outputs off (limp)
bool  everOn     = false;   // first "on" starts at neutral; later ones resume last position
int   selected   = FEMUR;   // index of the joint that +, -, p, lo, hi act on
float usPerTick  = 4.88f;   // microseconds per PCA9685 tick (the "f" means float literal); recalculated in setup()
uint32_t lastStepMs = 0, lastPrintMs = 0, lastPressMs = 0;  // timestamps (in ms) of the last step / print / button press
bool  lastDown   = false, wasMoving = false;  // button state last loop; were we moving last step?
String lineBuf;             // collects typed characters until Enter is pressed (Arduino String, like a Python str)

#ifdef HEX_CONTROLLER
bool fastMode = false;       // "fast" / "slow": speed of the MANUAL moves. Always slow after a reset
uint32_t worstUpdateUs = 0;  // longest foot control step so far, in microseconds ("timing" prints it)
#endif

// Convert a pulse width to an approximate angle. Short functions can be written on one line.
float estDeg(int us) { return (us - 600) / 10.0f; }  // 10.0f (not 10) so the division keeps decimals

// ---------------------------------------------------------------------------
// "void" = this function returns nothing (like a Python function with no return).
// Prints one status line showing all three joints.
void printPose(const char* tag) {
  Serial.printf("%-8s", tag);          // printf = formatted print, like Python's "%-8s" % tag (left-aligned, 8 wide)
  for (int i = 0; i < NJ; i++)          // C++ for loop: start i=0; keep going while i<NJ; add 1 each time (Python: for i in range(NJ))
    // "cond ? a : b" means "a if cond else b". Prints ">" in front of the selected joint.
    Serial.printf(" %s%s %4dus ~%5.1fdeg |", i == selected ? ">" : " ", J[i].name, J[i].us,
                  estDeg(J[i].us));     // (one statement can continue across several lines until the ;)
  Serial.printf(" offset %+d (%d..%d)%s\n", coupleOffset(J[FEMUR].us, J[KNEE].us),  // %+d always shows the sign; \n = newline
                coupleMin, coupleMax, linkMode ? " LINK" : "");
}

// Switch every output off immediately. Used for emergency stop and any I2C failure.
void allOff(const char* reason) {
  for (Joint& j : J) {                   // loop over every joint (Python: for j in J). The & means j IS the real item, not a copy, so changes stick
    j.target = j.us;                     // forget any move in progress
#ifdef HEX_CONTROLLER
    if (pcaReady && pca.setPWM(j.ch, 0, 4096) != 0)   // the same, but check that the PCA9685 heard it
      Serial.printf("!!! %s (ch%u): switching OFF FAILED (I2C). CUT THE SERVO POWER BY HAND.\n", j.name, j.ch);
#else
    if (pcaReady) pca.setPWM(j.ch, 0, 4096);   // 4096 = fully off, no pulses
#endif
  }
  energised = false;                     // remember that we are now off
  digitalWrite(LED_PIN, LOW);            // turn the on-board LED off
  Serial.printf("\n!!! EMERGENCY STOP (%s): all PWM outputs OFF - servos are limp.\n", reason);
  Serial.println("    Type 'on' to re-energise at the last commanded positions.");  // println = print + newline
#ifdef HEX_CONTROLLER
  hexOnAllOff();                         // stop the foot move as well
#endif
}

// Send one joint's current pulse (j.us) to the PCA9685. Returns true if it worked.
// "Joint& j" = pass by reference: the function gets the real joint, not a copy.
bool writeJoint(Joint& j) {
  // constrain(x, lo, hi) clamps x into lo..hi. Divide by usPerTick to convert microseconds
  // into PCA9685 ticks, round it (lroundf), then convert to a 16-bit unsigned int with (uint16_t).
  uint16_t ticks = (uint16_t)lroundf(constrain(j.us, j.hardMin, j.hardMax) / usPerTick);
  if (pca.setPWM(j.ch, 0, ticks) != 0) {   // pulse goes high at tick 0, low at "ticks". Non-zero result = I2C error
    allOff("I2C write failed - check SDA/SCL/GND wiring");  // on error, shut everything off
    return false;                           // tell the caller it failed
  }
  return true;                              // success
}

// ---------------------------------------------------------------------------
// Ask for new target(s). Clamps each joint to its active limits, applies link mode, and
// refuses the whole request if the end position breaks the coupling rule.
// Pass -1 for a joint you don't want to change.
void requestTargets(int c, int f, int k) {
  if (!energised) { Serial.println("Outputs are OFF - type 'on' first."); return; }  // ! means "not"
  int want[NJ] = { c, f, k };            // array of the 3 requested pulses
  int cur[NJ];                           // array for the 3 current targets (not filled yet)
  for (int i = 0; i < NJ; i++) cur[i] = J[i].target;  // copy current targets in

  for (int i = 0; i < NJ; i++) {
    if (want[i] < 0) { want[i] = cur[i]; continue; }  // -1 = "leave alone": keep current target, skip to next i
    int clamped = constrain(want[i], J[i].lo, J[i].hi);  // force the request inside this joint's limits
    if (clamped != want[i])                             // != means "not equal"
      Serial.printf("  %s: %d us is outside its limit %d..%d -> using %d\n",
                    J[i].name, want[i], J[i].lo, J[i].hi, clamped);
    want[i] = clamped;                                  // use the safe value
  }

  // link mode: the knee follows the femur so their relative angle stays the same
  if (linkMode && f >= 0 && k < 0) {     // && = Python "and". Only if femur was requested and knee was not
    want[KNEE] = cur[KNEE] + KNEE_FOLLOW * (want[FEMUR] - cur[FEMUR]);  // move knee by the same amount as femur
    if (want[KNEE] < J[KNEE].lo || want[KNEE] > J[KNEE].hi) {          // || = Python "or"
      Serial.printf("  REFUSED: with link on, the knee would need %d us, outside %d..%d.\n",
                    want[KNEE], J[KNEE].lo, J[KNEE].hi);
      return;                            // give up, nothing changes
    }
  }

  int off = coupleOffset(want[FEMUR], want[KNEE]);  // check the femur/knee combination
  if (off < coupleMin || off > coupleMax) {         // outside the allowed window?
    Serial.printf("  REFUSED: femur %d / knee %d gives coupling offset %+d, outside %d..%d.\n",
                  want[FEMUR], want[KNEE], off, coupleMin, coupleMax);
    Serial.println("  (move the other joint first, turn on 'link', or widen with 'couple').");
    return;                              // refuse the whole request
  }
  for (int i = 0; i < NJ; i++) J[i].target = want[i];  // all checks passed: set the new targets (stepMotion does the moving)
}

// Every STEP_MS, move each joint one 10 us step towards its target (all at once).
void stepMotion() {
  int next[NJ];                          // where each joint will be after this step
  bool moving = false;                   // will become true if any joint still has distance to go
  for (int i = 0; i < NJ; i++) {
    int d = J[i].target - J[i].us;       // distance left to travel (can be negative)
#ifdef HEX_CONTROLLER
    int step = fastMode ? 2 * STEP_US : STEP_US;          // fast: 20 us per step, slow: 10 us
    next[i] = J[i].us + constrain(d, -step, step);        // move at most one step in that direction
#else
    next[i] = J[i].us + constrain(d, -STEP_US, STEP_US);  // move at most 10 us in that direction
#endif
    if (d != 0) moving = true;           // this joint isn't there yet
  }
  if (!moving) {                         // every joint has reached its target
    if (wasMoving) printPose("arrived"); // print once, only right after a move finishes
    wasMoving = false;
    return;                              // nothing to do
  }
  // safety net: if two joints move at different rates the offset can drift mid-move
  int off = coupleOffset(next[FEMUR], next[KNEE]);
  if (off < coupleMin || off > coupleMax) {
    for (Joint& j : J) j.target = j.us;  // cancel the move: target = where we are now
    Serial.printf("  HALTED: next step would put the coupling offset at %+d (limit %d..%d).\n",
                  off, coupleMin, coupleMax);
    printPose("halted");
    wasMoving = false;
    return;
  }
  for (int i = 0; i < NJ; i++) {
    if (next[i] == J[i].us) continue;    // this joint isn't moving: skip it
    J[i].us = next[i];                   // update the commanded pulse
    if (!writeJoint(J[i])) return;       // send it; stop if the I2C write failed
  }
  wasMoving = true;
  uint32_t now = millis();               // millis() = milliseconds since the board started
  if (now - lastPrintMs >= 250) { lastPrintMs = now; printPose("moving"); }   // 4x per second
}

#ifdef HEX_CONTROLLER
// Like delay(), but it keeps watching for an emergency stop. Returns false if there was one.
// Other characters that arrive during the wait are ignored.
bool waitWatchingStop(uint32_t ms) {
  uint32_t start = millis();
  while (millis() - start < ms) {
    if (digitalRead(BUTTON_PIN) == LOW) { allOff("BOOT button"); return false; }
    while (Serial.available()) {
      char ch = Serial.read();
      if (ch == 'x' || ch == 'X') { allOff("serial command"); return false; }
    }
    delay(1);
  }
  return true;
}
#endif

// ---------------------------------------------------------------------------
// Turn the servos on (the "on" command).
void energise() {
#ifdef HEX_CONTROLLER
  if (!hexMaySwitchOn()) return;         // dry-run is on
#endif
  if (energised) { Serial.println("Already on."); return; }
  if (!pcaReady)  { Serial.println("PCA9685 not ready - check wiring and reset."); return; }
  if (!everOn) for (Joint& j : J) j.us = NEUTRAL_US;   // very first time: start every joint at 1500 us
  for (Joint& j : J) j.target = j.us;                  // no move pending: target = current
  Serial.println(everOn ? "Re-energising at the last commanded positions:"
                        : "Energising at neutral (1500 us). First pulse = servo snaps there.");
  energised = true;
  digitalWrite(LED_PIN, HIGH);           // LED on = servos powered
  for (Joint& j : J) {                   // one at a time, so start-up current spikes don't add up
    if (!writeJoint(j)) return;          // send the pulse; quit if it failed
    Serial.printf("  %s -> %d us\n", j.name, j.us);
#ifdef HEX_CONTROLLER
    if (!waitWatchingStop(300)) return;  // wait 300 ms, but an emergency stop still works
#else
    delay(300);                          // wait 300 ms (the program pauses here)
#endif
  }
  everOn = true;                         // next "on" will resume instead of snapping to 1500
  printPose("on");
}

// Print everything recorded this session (the "rec" command).
void printRecords() {
  Serial.println("\n===== recorded limits =====");
  for (Joint& j : J)                     // one line per joint
    Serial.printf("  %-6s hard %4d..%4d   active/recorded %4d..%4d  (~%.0f..%.0f deg)\n",
                  j.name, j.hardMin, j.hardMax, j.lo, j.hi, estDeg(j.lo), estDeg(j.hi));
  Serial.printf("  coupling offset window: %d..%d (KNEE_FOLLOW %+d)\n", coupleMin, coupleMax,
                KNEE_FOLLOW);
  Serial.printf("  marked safe poses (%d):\n", nMarks);
  for (int i = 0; i < nMarks; i++)       // one line per saved pose
    Serial.printf("   #%-2d coxa %4d  femur %4d  knee %4d   offset %+d\n", i + 1, marks[i].c,
                  marks[i].f, marks[i].k, coupleOffset(marks[i].f, marks[i].k));
  Serial.println("  --- copy into your code later ---");
  Serial.println("  // name, ch, minUs, maxUs");
  // \" puts a literal quote character inside a string. %u = unsigned int
  for (Joint& j : J) Serial.printf("  { \"%s\", %u, %d, %d },\n", j.name, j.ch, j.lo, j.hi);
  Serial.printf("  // coupling offset %d..%d\n", coupleMin, coupleMax);
  Serial.println("  (records are lost on reset - copy them somewhere safe)");
}

// Print the command list (the "h" command).
void printHelp() {
  Serial.println();                      // empty line
  Serial.println("------------------------- commands (press Enter) -------------------------");
  Serial.println(" x  (or BOOT btn)  EMERGENCY STOP - all outputs off, servos limp");
  Serial.println(" on                energise all joints (1st time at 1500 us)");
  Serial.println(" 0 1 2             select coxa / femur / knee (or type the name)");
  Serial.println(" +  -              move selected joint 10 us      +5 / -5 = 5 steps (50 us)");
  Serial.println(" p <us>            move selected joint to a pulse, e.g.  p 1700");
  Serial.println(" set <c> <f> <k>   move all three together, e.g.  set 1500 1600 1400");
  Serial.println("                   (use - to leave one alone:  set - 1600 -)");
  Serial.println(" n                 all joints back to neutral 1500 us");
  Serial.println(" link              toggle: knee follows femur (keeps their relative angle)");
  Serial.println(" couple <min> <max> set the femur/knee coupling window in us");
  Serial.println(" lo  /  hi         record selected joint's CURRENT pulse as its safe min/max");
  Serial.println("                   (the limit takes effect immediately; it can only tighten)");
  Serial.println(" mark              save the current pose as a known-safe point");
  Serial.println(" rec               print recorded limits, marks and copy-paste code");
  Serial.println(" reset             restore limits to the hard limits");
  Serial.println(" s                 show current pose          h  this help");
  Serial.println("--------------------------------------------------------------------------");
}

// ---------------------------------------------------------------------------
// Turn text into a number; "-" becomes -1 (meaning "leave this joint alone").
// "const String& s" = pass the string by reference without copying, and promise not to change it.
int parseUs(const String& s) { return (s == "-") ? -1 : s.toInt(); }  // toInt() is like Python int(s)

// Decide what to do with one typed line.
void handleCommand(String cmd) {
  cmd.trim();                            // remove spaces at both ends (Python: cmd.strip())
  cmd.toLowerCase();                     // make it lowercase (Python: cmd.lower(), but changes cmd in place)
  if (cmd.length() == 0) return;         // empty line: ignore (Python: len(cmd) == 0)
  Joint& sel = J[selected];              // "sel" is a nickname for the selected joint (changes to sel change J[selected])

  if (cmd == "x" || cmd == "stop" || cmd == "e") { allOff("serial command"); return; }  // emergency stop
#ifdef HEX_CONTROLLER
  if (cmd == "timing") {                 // how long did the slowest foot control step take? Then start again at 0
    Serial.printf("ok TIMING: slowest foot control step %lu us\n", (unsigned long)worstUpdateUs);
    worstUpdateUs = 0;
    return;
  }
  if (cmd == "fast" || cmd == "slow") {  // speed of manual moves. Limits and coupling are checked exactly as before
    fastMode = (cmd == "fast");
    Serial.printf("ok SPEED: manual moves at about %d deg/s\n", fastMode ? 100 : 33);
    return;
  }
  if (hexHandle(cmd.c_str())) return;    // one of the new commands, or refused
#endif
  if (cmd == "h" || cmd == "?")  { printHelp(); return; }
  if (cmd == "s")                { printPose(energised ? "pose" : "OFF"); return; }
  if (cmd == "rec")              { printRecords(); return; }
  if (cmd == "on")               { energise(); return; }

  // Is the command a joint number ("0","1","2") or name ("coxa"...)? Then select that joint.
  for (int i = 0; i < NJ; i++)
    if (cmd == String(i) || cmd == J[i].name) {   // String(i) turns the number into text (Python: str(i))
      selected = i;
      Serial.printf("Selected %s (ch%u), limits %d..%d us\n", J[i].name, J[i].ch, J[i].lo, J[i].hi);
      return;
    }

  // cmd[0] is the first character. Single quotes '+' = one character; double quotes "+" = a string.
  if (cmd[0] == '+' || cmd[0] == '-') {
    int n = (cmd.length() > 1) ? cmd.substring(1).toInt() : 1;  // "+5" -> 5, plain "+" -> 1. substring(1) = Python cmd[1:]
    n = constrain(n, 1, 20);             // at most 200 us per command
    int dir = (cmd[0] == '+') ? 1 : -1;  // direction: +1 or -1
    int t[NJ] = { -1, -1, -1 };          // start with "leave all joints alone"
    t[selected] = sel.target + dir * n * STEP_US;  // new target only for the selected joint
    requestTargets(t[0], t[1], t[2]);    // ask for the move (safety checks happen in there)
  } else if (cmd.startsWith("p ")) {     // "p 1700" = go to an exact pulse
    int t[NJ] = { -1, -1, -1 };
    t[selected] = cmd.substring(2).toInt();  // text after "p " as a number
    requestTargets(t[0], t[1], t[2]);
  } else if (cmd.startsWith("set ")) {   // "set 1500 1600 1400" = all three joints
    String a = cmd.substring(4); a.trim();          // the part after "set "
    int s1 = a.indexOf(' '), s2 = a.indexOf(' ', s1 + 1);  // positions of the 1st and 2nd space (-1 if not found, like Python str.find)
    if (s1 < 0 || s2 < 0) { Serial.println("Usage: set <coxa> <femur> <knee>"); return; }
    int c = parseUs(a.substring(0, s1)), f = parseUs(a.substring(s1 + 1, s2)),  // substring(a, b) = Python a[a:b]
        k = parseUs(a.substring(s2 + 1));
    bool savedLink = linkMode; linkMode = false;   // explicit values: don't auto-adjust knee
    requestTargets(c, f, k);
    linkMode = savedLink;                // put link mode back how it was
  } else if (cmd == "n") {               // "n" = all joints to neutral
    bool savedLink = linkMode; linkMode = false;
    requestTargets(NEUTRAL_US, NEUTRAL_US, NEUTRAL_US);
    linkMode = savedLink;
  } else if (cmd == "link") {            // toggle link mode
    linkMode = !linkMode;                // flip true <-> false
    Serial.printf("Link mode %s%s\n", linkMode ? "ON - knee follows femur" : "OFF",
                  linkMode ? (KNEE_FOLLOW > 0 ? " (same direction)" : " (opposite direction)") : "");
  } else if (cmd.startsWith("couple ")) {  // "couple -400 300" = new coupling window
    String a = cmd.substring(7); a.trim();
    int sp = a.indexOf(' ');             // the space between the two numbers
    if (sp < 0) { Serial.println("Usage: couple <min> <max>   e.g. couple -400 300"); return; }
    int mn = a.substring(0, sp).toInt(), mx = a.substring(sp + 1).toInt();
    int cur = coupleOffset(J[FEMUR].us, J[KNEE].us);  // current offset
    if (mn > mx || cur < mn || cur > mx) {            // the window must make sense and contain where we are now
      Serial.printf("Refused: window must include the current offset %+d.\n", cur);
      return;
    }
    coupleMin = mn; coupleMax = mx;      // accept the new window
    Serial.printf("Coupling window = %d..%d us\n", coupleMin, coupleMax);
  } else if (cmd == "lo" || cmd == "hi") {  // record the current pulse as a limit
    if (!energised) { Serial.println("Energise and move to the limit first."); return; }
    if (cmd == "lo") { sel.lo = max(sel.us, sel.hardMin); }   // new min (never below the hard min)
    else             { sel.hi = min(sel.us, sel.hardMax); }   // new max (never above the hard max)
    // %.1f = decimal number with 1 digit after the point
    Serial.printf("%s safe %s recorded: %d us (~%.1f deg). Active limits now %d..%d\n",
                  sel.name, cmd == "lo" ? "MIN" : "MAX", sel.us, estDeg(sel.us), sel.lo, sel.hi);
  } else if (cmd == "mark") {            // save the current pose
    if (nMarks >= MAX_MARKS) { Serial.println("Mark list full - type rec and copy it."); return; }
    marks[nMarks++] = { J[COXA].us, J[FEMUR].us, J[KNEE].us };  // store in slot nMarks, THEN add 1 to nMarks (that's what ++ after does)
    Serial.printf("Marked safe pose #%d: coxa %d  femur %d  knee %d\n", nMarks, J[COXA].us,
                  J[FEMUR].us, J[KNEE].us);
  } else if (cmd == "reset") {           // undo all recorded lo/hi limits
    for (Joint& j : J) { j.lo = j.hardMin; j.hi = j.hardMax; }
    Serial.println("Limits restored to hard limits.");
  } else {                               // nothing matched
    // c_str() turns an Arduino String into the plain C string that printf's %s expects
    Serial.printf("Unknown command '%s' - type h for help.\n", cmd.c_str());
  }
}

#ifdef HEX_CONTROLLER
// The only door from the foot controller to the hardware (declared in hex_app.h).
bool hwEnergised() { return energised; }

bool hwMoving() {
  for (Joint& j : J) if (j.us != j.target) return true;
  return false;
}

void hwGetPose(int us[3]) { for (int i = 0; i < NJ; i++) us[i] = J[i].us; }

void hwGetLimits(SafetyLimits& limits) {
  for (int i = 0; i < NJ; i++) { limits.lo[i] = J[i].lo; limits.hi[i] = J[i].hi; }
  limits.coupleMin = coupleMin;
  limits.coupleMax = coupleMax;
  limits.kneeFollow = KNEE_FOLLOW;
}

bool hwSend(const int us[3]) {
  for (int i = 0; i < NJ; i++) {
    J[i].us = J[i].target = us[i];       // target too, so stepMotion() has nothing left to do
    if (!writeJoint(J[i])) return false; // writeJoint has already switched everything off
  }
  return true;
}

void hwEmergencyStop(const char* reason) { allOff(reason); }
#endif

// ---------------------------------------------------------------------------
// setup() runs ONCE when the board powers on or resets.
void setup() {
  Serial.begin(115200);                  // start the USB serial link at 115200 baud (must match the monitor)
  delay(300);                            // give the serial link a moment to start
  pinMode(BUTTON_PIN, INPUT_PULLUP);     // button pin = input; pull-up makes it read HIGH until pressed (then LOW)
  pinMode(LED_PIN, OUTPUT);              // LED pin = output
  Serial.println("\n===== Hexapod leg - joint limit explorer =====");

  for (Joint& j : J) { j.lo = j.hardMin; j.hi = j.hardMax; j.us = j.target = NEUTRAL_US; }  // initial limits and positions

  Wire.begin(SDA_PIN, SCL_PIN, 100000);  // start I2C on our pins at 100 kHz
  Wire.beginTransmission(PCA_ADDR);      // "knock" on the PCA9685's address...
  if (Wire.endTransmission() != 0 || !pca.begin()) {   // ...0 means it answered. Either check failing = not found
    Serial.printf("!! No PCA9685 at 0x%02X. Check VCC->3.3V, GND, SDA->GPIO%d, SCL->GPIO%d, then reset.\n",
                  PCA_ADDR, SDA_PIN, SCL_PIN);
  } else {                               // found it: configure it
    pca.setOscillatorFrequency(PCA_OSC_HZ);  // tell the library the chip's clock speed
    pca.setPWMFreq(SERVO_HZ);            // 50 Hz pulses for servos
    delay(10);                           // short wait for the chip to settle
    uint8_t pre = pca.readPrescale();    // read back the clock divider the chip actually uses
    usPerTick = 1e6f * (pre + 1) / PCA_OSC_HZ;   // work out the real microseconds per tick (1e6f = 1,000,000.0)
    for (Joint& j : J) pca.setPWM(j.ch, 0, 4096);     // make sure everything starts OFF
    pcaReady = true;                     // PCA9685 is good to use
    Serial.printf("PCA9685 OK: %.2f Hz, %.2f us per step. All outputs OFF.\n",
                  1e6f / (usPerTick * 4096), usPerTick);
  }
  for (Joint& j : J)                     // print each joint's limits
    Serial.printf("  ch%u %-6s limits %4d..%4d us (~%.0f..%.0f deg)\n", j.ch, j.name, j.hardMin,
                  j.hardMax, estDeg(j.hardMin), estDeg(j.hardMax));
  Serial.printf("  coupling offset window %d..%d us, KNEE_FOLLOW %+d\n", coupleMin, coupleMax,
                KNEE_FOLLOW);
  printHelp();                           // show the command list
#ifdef HEX_CONTROLLER
  hexBegin();                            // dry-run is on here, so this build doesn't ask you to type 'on'
#else
  Serial.println("Put the leg near its neutral pose, then type 'on'.");
#endif
}

// loop() runs over and over forever after setup() (like "while True:" in Python).
// It must never block for long, so it quickly checks the button, the serial input and the motion each pass.
void loop() {
  uint32_t now = millis();               // current time in ms

  // BOOT button = emergency stop (50 ms debounce)
  bool down = (digitalRead(BUTTON_PIN) == LOW);   // LOW = pressed (because of the pull-up)
  if (down && !lastDown && now - lastPressMs > 50) {  // just pressed (wasn't last time) and not a bounce within 50 ms
    lastPressMs = now;
#ifdef HEX_CONTROLLER
    allOff("BOOT button");               // also stops a dry-run, when nothing is energised
#else
    if (energised) allOff("BOOT button");
#endif
  }
  lastDown = down;                       // remember for next pass

  // serial input, one line at a time
  while (Serial.available()) {           // while there are typed characters waiting
    char ch = Serial.read();             // read one character (char = a single character)
#ifdef HEX_CONTROLLER
    // Room for JSON, and a line that's too long is refused as a whole: half a command could mean something else.
    static bool tooLong = false;         // static = keeps its value between calls
    static uint32_t lastCharMs = 0;
    if (now - lastCharMs > 5000 && lineBuf.length() > 0) { lineBuf = ""; tooLong = false; }   // half a line from long ago: forget it
    lastCharMs = now;
    if (ch == '\n' || ch == '\r') {
      if (tooLong) hexLineTooLong(); else handleCommand(lineBuf);
      lineBuf = "";
      tooLong = false;
    } else if (lineBuf.length() < 160) lineBuf += ch;
    else tooLong = true;
#else
    if (ch == '\n' || ch == '\r') { handleCommand(lineBuf); lineBuf = ""; }  // Enter pressed: run the line, then clear it
    else if (lineBuf.length() < 48) lineBuf += ch;   // otherwise add the character (max 48 so memory can't fill up)
#endif
  }

#ifdef HEX_CONTROLLER
  uint32_t stepMs = fastMode ? 20 : STEP_MS;         // fast: every 20 ms (one servo pulse), so 20 us / 20 ms ~ 100 deg/s
#else
  const uint32_t stepMs = STEP_MS;
#endif
  if (energised && now - lastStepMs >= stepMs) {     // every 30 ms while energised...
    lastStepMs = now;
    stepMotion();                        // ...move each joint one small step
  }
#ifdef HEX_CONTROLLER
  uint32_t startUs = micros();           // micros() = millis(), but in microseconds
  hexUpdate(millis());                   // foot control: one tiny piece of work, never waits
  uint32_t tookUs = micros() - startUs;  // how long that piece took. An emergency stop can be this late
  if (tookUs > worstUpdateUs) worstUpdateUs = tookUs;   // keep only the slowest one
#endif
}
