// PCA9685 servo hardware test - ESP32 DevKit V1 + PCA9685 + 3x MG996R (one leg)
//
// What it does:
//   1. Checks the I2C wires (SDA/SCL) and scans the I2C bus for devices.
//   2. Sets up the PCA9685 at 50 Hz (the frame rate hobby servos expect).
//   3. Waits for commands from the serial monitor. NOTHING MOVES on its own:
//      every servo starts switched OFF (no signal, limp) until you type "on".
//   4. Moves one servo at a time, slowly, and never outside its safe range.
//
// Wiring (change the constants below if yours differs):
//   PCA9685 SDA -> GPIO21     PCA9685 SCL -> GPIO22
//   PCA9685 VCC -> ESP32 3.3V (logic power only)
//   PCA9685 V+  -> external 6 V supply (servo power), all grounds connected together
//   Channel 0 = coxa, channel 1 = femur, channel 2 = knee
//
// Type "h" in the serial monitor (115200 baud) for the list of commands.
//
// REMEMBER: the MG996R has no position feedback. The ESP32 can confirm that the PCA9685
// received a command, but NOT that the servo actually moved. Watch and listen to the servo.

#include <Arduino.h>
#include <Wire.h>
#include <esp_system.h>
#include <Adafruit_PWMServoDriver.h>

// ================= HARDWARE SETTINGS =================
const int     SDA_PIN      = 21;
const int     SCL_PIN      = 22;
const uint8_t PCA_ADDR     = 0x40;      // default address (all A0-A5 solder pads open)
const uint32_t I2C_HZ      = 100000;    // 100 kHz "standard mode": slow but tolerant of long wires
const float   SERVO_HZ     = 50;        // 50 pulses per second = one every 20 ms
// The PCA9685's internal clock is "about" 25 MHz, but real chips are often 23-27 MHz.
// If servo angles look consistently off, measure the pulse with a scope / logic analyser
// and adjust this number (higher number = shorter pulses).
const uint32_t PCA_OSC_HZ  = 25000000;

// Pulse width for 0 and 180 degrees - the same values as the GPIO leg test (gpio_leg_test.cpp).
const int US_MIN = 600, US_MAX = 2400;

// ================= SERVO SETTINGS =================
struct Servo {
  // ---- tune these ----
  const char* name;
  uint8_t channel;     // PCA9685 output number (0-15)
  float lo, hi;        // SAFE RANGE in degrees. Commands outside it are clamped.
                       // Start narrow; widen only after you've checked the linkage by hand.
  float startAngle;    // angle sent when you switch the servo "on"
  // ---- runtime state (don't edit) ----
  bool  on      = false;   // false = no pulses = servo is limp
  float angle   = 0;       // angle we are currently commanding
  float target  = 0;       // angle we are moving towards
};

Servo servos[] = {
  //  name     ch   lo    hi   start
  { "coxa",  0,  60,  120,  90 },
  { "femur", 1,  60,  120,  90 },
  { "knee",  2,  60,  120,  90 },
};
const int NUM_SERVOS = sizeof(servos) / sizeof(servos[0]);

// ================= MOTION SETTINGS =================
float    stepDeg     = 5;     // how far one "+" or "-" moves      (change with: step N)
float    speedDegS   = 30;    // how fast a move happens, deg/s     (change with: speed N)
const float MAX_STEP  = 10;   // upper limits for the two settings above
const float MAX_SPEED = 90;   // (MG996R no-load max is ~430 deg/s - we stay far below)
const uint32_t TICK_MS = 20;  // recalculate the position every 20 ms (= once per servo frame)

// ================= GLOBALS =================
Adafruit_PWMServoDriver pca(PCA_ADDR, Wire);
bool     pcaReady   = false;   // true once the PCA9685 was found and configured
uint8_t  prescale   = 0;       // read back from the chip; sets the real PWM frequency
int      selected   = 0;       // index into servos[] that commands apply to
uint32_t lastTickMs = 0;
uint32_t i2cErrors  = 0;
String   lineBuf;

// ---------------------------------------------------------------------------
const char* resetReasonText(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_PANIC:    return "CRASH (panic / Guru Meditation)";
    case ESP_RST_INT_WDT:  return "CRASH (interrupt watchdog)";
    case ESP_RST_TASK_WDT: return "CRASH (task watchdog)";
    case ESP_RST_WDT:      return "CRASH (other watchdog)";
    case ESP_RST_BROWNOUT: return "BROWNOUT (supply voltage dropped too low)";
    case ESP_RST_EXT:      return "reset pin (EN button)";
    case ESP_RST_DEEPSLEEP:return "wake from deep sleep";
    default:               return "unknown";
  }
}

// ---------------------------------------------------------------------------
// Step 1: are SDA and SCL being pulled up to 3.3 V?
// I2C lines idle HIGH thanks to pull-up resistors (the PCA9685 breakout has 10k ones).
// We weakly pull each pin DOWN inside the ESP32: a real pull-up on the board wins and the
// pin reads HIGH. If it reads LOW, the board is unpowered, the wire is loose, or the line
// is shorted to ground.
void checkI2CLines() {
  pinMode(SDA_PIN, INPUT_PULLDOWN);
  pinMode(SCL_PIN, INPUT_PULLDOWN);
  delay(5);
  bool sda = digitalRead(SDA_PIN), scl = digitalRead(SCL_PIN);
  Serial.printf("I2C line check: SDA(GPIO%d)=%s  SCL(GPIO%d)=%s\n",
                SDA_PIN, sda ? "HIGH ok" : "LOW !!", SCL_PIN, scl ? "HIGH ok" : "LOW !!");
  if (!sda || !scl) {
    Serial.println("  !! A LOW line means no pull-up is reaching the pin. Check:");
    Serial.println("     - PCA9685 VCC is connected to ESP32 3.3V, and GND to ESP32 GND");
    Serial.println("     - the SDA/SCL wires go to the right GPIOs and aren't swapped or loose");
    Serial.println("     - nothing is shorting SDA or SCL to ground");
  }
  pinMode(SDA_PIN, INPUT);
  pinMode(SCL_PIN, INPUT);
}

// ---------------------------------------------------------------------------
// Step 2: knock on every I2C address (1..126) and list who answers.
// Returns true if something answered at PCA_ADDR.
bool scanI2C() {
  Serial.printf("Scanning I2C bus (SDA=GPIO%d, SCL=GPIO%d, %lu Hz)...\n", SDA_PIN, SCL_PIN, I2C_HZ);
  int found = 0, otherErrors = 0;
  bool pcaFound = false;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    uint8_t err = Wire.endTransmission();
    // 0 = device answered, 2 = nobody at this address (normal), anything else = bus trouble
    if (err == 0) {
      found++;
      Serial.printf("  0x%02X  found", addr);
      if (addr == PCA_ADDR)  { Serial.print("  <- PCA9685 (expected address)"); pcaFound = true; }
      else if (addr == 0x70) Serial.print("  <- PCA9685 'All Call' address (normal, same chip)");
      else if (addr >= 0x40 && addr <= 0x7F)
                             Serial.print("  <- maybe a PCA9685 with address pads soldered?");
      Serial.println();
    } else if (err != 2) {
      otherErrors++;
    }
  }
  Serial.printf("Scan done: %d device(s) found.\n", found);
  if (otherErrors)
    Serial.printf("  !! %d address(es) gave bus errors (not just 'no answer'). This usually means a\n"
                  "     missing pull-up, a loose wire, or a line stuck LOW.\n", otherErrors);
  if (!pcaFound) {
    Serial.printf("  !! No PCA9685 at 0x%02X. Checklist:\n", PCA_ADDR);
    Serial.println("     1. VCC pin -> ESP32 3.3V, GND pin -> ESP32 GND (VCC powers the chip itself;");
    Serial.println("        the V+ / screw terminal only powers the servos)");
    Serial.println("     2. SDA -> GPIO21, SCL -> GPIO22 (try swapping them if unsure)");
    Serial.println("     3. Address pads A0-A5 on the board all unsoldered (gives 0x40)");
    Serial.println("     4. Short, solid jumper wires; reseat breadboard connections");
    Serial.println("   Type 'scan' to try again after fixing.");
  }
  return pcaFound;
}

// ---------------------------------------------------------------------------
// Step 3: configure the PCA9685. After this, all 16 outputs are OFF (no pulses).
bool setupPCA() {
  if (!pca.begin()) {                    // resets the chip; all outputs go fully off
    Serial.println("!! pca.begin() failed - PCA9685 did not respond.");
    return false;
  }
  pca.setOscillatorFrequency(PCA_OSC_HZ);
  pca.setPWMFreq(SERVO_HZ);
  delay(10);

  // Read the setting back from the chip: proves we can both write AND read over I2C.
  prescale = pca.readPrescale();
  uint8_t expected = (uint8_t)(PCA_OSC_HZ / (4096.0f * SERVO_HZ) - 1 + 0.5f);
  float realHz = PCA_OSC_HZ / (4096.0f * (prescale + 1));
  Serial.printf("PCA9685 prescale register = %u (expected %u) -> %.2f Hz, %.2f us per step\n",
                prescale, expected, realHz, 1e6f / (realHz * 4096));
  if (prescale != expected) {
    Serial.println("!! Prescale read-back mismatch: I2C writes may be failing. Check wiring.");
    return false;
  }
  for (Servo& s : servos) pca.setPWM(s.channel, 0, 4096);   // 4096 = "fully off" (limp)
  return true;
}

// ---------------------------------------------------------------------------
// Convert an angle to a PCA9685 pulse and send it.
// The PCA9685 splits each 20 ms frame into 4096 steps; the pulse goes HIGH at step 0 and
// LOW at step "ticks". So ticks = pulse width / length of one step.
bool sendAngle(Servo& s, float deg) {
  deg = constrain(deg, s.lo, s.hi);                              // never leave the safe range
  float us = US_MIN + deg * (US_MAX - US_MIN) / 180.0f;
  float usPerTick = 1e6f * (prescale + 1) / PCA_OSC_HZ;
  uint16_t ticks = (uint16_t)lroundf(us / usPerTick);
  if (pca.setPWM(s.channel, 0, ticks) != 0) {                    // 0 = I2C write acknowledged
    i2cErrors++;
    Serial.printf("!! I2C write to channel %u FAILED (%lu errors total). Stopping all motion.\n",
                  s.channel, i2cErrors);
    Serial.println("   Check the SDA/SCL/GND wires. A servo stalling or a weak supply can also");
    Serial.println("   cause electrical noise that disrupts I2C.");
    for (Servo& t : servos) t.target = t.angle;                  // freeze
    return false;
  }
  return true;
}

void servoOff(Servo& s) {
  s.on = false;
  s.target = s.angle;
  if (pca.setPWM(s.channel, 0, 4096) != 0) {
    i2cErrors++;
    Serial.printf("!! I2C write FAILED while switching %s off.\n", s.name);
    return;
  }
  Serial.printf("%s (ch%u) OFF - no pulses, servo is limp.\n", s.name, s.channel);
}

// ---------------------------------------------------------------------------
void printHelp() {
  Serial.println();
  Serial.println("---------------- commands (press Enter after each) ----------------");
  Serial.println("  0 / 1 / 2      select coxa / femur / knee (or type its name)");
  Serial.println("  on             start sending pulses to the selected servo (goes to its");
  Serial.println("                 start angle - this FIRST move is a jump, see note below)");
  Serial.println("  off            stop pulses to the selected servo (goes limp)");
  Serial.println("  alloff         stop pulses to all servos");
  Serial.println("  +  /  -        move selected servo by one step");
  Serial.println("  g <deg>        glide selected servo to an angle, e.g.  g 100");
  Serial.println("  c              glide selected servo back to its start angle");
  Serial.println("  x              STOP all motion right where it is");
  Serial.println("  step <deg>     size of + / - moves (1-10)");
  Serial.println("  speed <deg/s>  glide speed (5-90)");
  Serial.println("  s              status of all servos");
  Serial.println("  scan           re-scan the I2C bus (and set up the PCA9685 if found)");
  Serial.println("  h              this help");
  Serial.println("NOTE: a servo doesn't know where it is until it gets its first pulse, so");
  Serial.println("'on' makes it snap to its start angle. Position the joint near there by hand");
  Serial.println("(with servo power OFF) before you switch it on.");
  Serial.println("-------------------------------------------------------------------");
}

void printStatus() {
  Serial.printf("PCA9685: %s | step %.0f deg | speed %.0f deg/s | I2C errors %lu\n",
                pcaReady ? "ready" : "NOT READY", stepDeg, speedDegS, i2cErrors);
  for (int i = 0; i < NUM_SERVOS; i++) {
    Servo& s = servos[i];
    Serial.printf(" %c %d %-6s ch%-2u %-3s", i == selected ? '>' : ' ', i, s.name, s.channel,
                  s.on ? "ON" : "off");
    if (s.on) Serial.printf("  angle %6.1f  target %6.1f", s.angle, s.target);
    Serial.printf("  (safe %.0f..%.0f)\n", s.lo, s.hi);
  }
}

// Ask the selected servo to glide to an angle (clamped to its safe range).
void moveTo(float deg) {
  Servo& s = servos[selected];
  if (!s.on) {
    Serial.printf("%s is OFF - type 'on' first.\n", s.name);
    return;
  }
  float clamped = constrain(deg, s.lo, s.hi);
  if (clamped != deg)
    Serial.printf("  (%.1f is outside %s's safe range %.0f..%.0f -> using %.1f)\n",
                  deg, s.name, s.lo, s.hi, clamped);
  s.target = clamped;
  Serial.printf("%s: %.1f -> %.1f deg at %.0f deg/s\n", s.name, s.angle, s.target, speedDegS);
}

// ---------------------------------------------------------------------------
void handleCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  // "scan" and "h" work even without a PCA9685
  if (cmd == "h" || cmd == "?" || cmd == "help") { printHelp(); return; }
  if (cmd == "scan") {
    if (scanI2C() && !pcaReady) {
      pcaReady = setupPCA();
      Serial.println(pcaReady ? "PCA9685 ready." : "PCA9685 setup failed.");
    }
    return;
  }
  if (cmd == "s" || cmd == "status") { printStatus(); return; }

  if (!pcaReady) {
    Serial.println("PCA9685 not ready - fix the wiring and type 'scan'.");
    return;
  }

  // --- select a servo by number or name ---
  for (int i = 0; i < NUM_SERVOS; i++) {
    if (cmd == String(i) || cmd == servos[i].name) {
      selected = i;
      Servo& s = servos[i];
      Serial.printf("Selected %d: %s (channel %u), %s\n", i, s.name, s.channel,
                    s.on ? "ON" : "off - type 'on' to energise");
      return;
    }
  }

  Servo& s = servos[selected];
  if (cmd == "on") {
    if (s.on) { Serial.printf("%s is already on.\n", s.name); return; }
    Serial.printf("%s (ch%u) ON -> %.0f deg (first pulse: servo snaps to this angle)\n",
                  s.name, s.channel, s.startAngle);
    s.angle = s.target = constrain(s.startAngle, s.lo, s.hi);
    s.on = sendAngle(s, s.angle);
  } else if (cmd == "off") {
    servoOff(s);
  } else if (cmd == "alloff") {
    for (Servo& t : servos) servoOff(t);
  } else if (cmd == "+") {
    moveTo(s.target + stepDeg);
  } else if (cmd == "-") {
    moveTo(s.target - stepDeg);
  } else if (cmd == "c") {
    moveTo(s.startAngle);
  } else if (cmd == "x" || cmd == "stop") {
    for (Servo& t : servos) t.target = t.angle;
    Serial.println("STOP - all servos holding their current angle.");
  } else if (cmd.startsWith("g ")) {
    moveTo(cmd.substring(2).toFloat());
  } else if (cmd.startsWith("step ")) {
    stepDeg = constrain(cmd.substring(5).toFloat(), 1.0f, MAX_STEP);
    Serial.printf("Step = %.0f deg\n", stepDeg);
  } else if (cmd.startsWith("speed ")) {
    speedDegS = constrain(cmd.substring(6).toFloat(), 5.0f, MAX_SPEED);
    Serial.printf("Speed = %.0f deg/s\n", speedDegS);
  } else {
    Serial.printf("Unknown command '%s' - type h for help.\n", cmd.c_str());
  }
}

// ---------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("===== PCA9685 servo hardware test =====");
  esp_reset_reason_t why = esp_reset_reason();
  Serial.printf("Last reset reason: %s (%d)\n", resetReasonText(why), (int)why);
  if (why == ESP_RST_BROWNOUT)
    Serial.println("  !! Brownout = the ESP32's supply sagged. Check the USB cable, and that servo\n"
                   "     power comes from the 6 V supply, not the ESP32.");

  checkI2CLines();
  Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);

  if (scanI2C()) {
    pcaReady = setupPCA();
    Serial.println(pcaReady ? "PCA9685 ready. All servos are OFF (limp) - nothing will move "
                              "until you type 'on'."
                            : "PCA9685 setup failed - see messages above, then type 'scan'.");
  }
  printHelp();
  printStatus();
  lastTickMs = millis();
}

void loop() {
  // --- read serial input one character at a time; act on Enter ---
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (lineBuf.length()) handleCommand(lineBuf);
      lineBuf = "";
    } else if (lineBuf.length() < 40) {
      lineBuf += ch;
    }
  }

  // --- every 20 ms, move each "on" servo a little closer to its target ---
  uint32_t now = millis();
  if (now - lastTickMs < TICK_MS) return;
  float dt = (now - lastTickMs) / 1000.0f;
  lastTickMs = now;

  for (Servo& s : servos) {
    if (!s.on || s.angle == s.target) continue;
    float maxMove = speedDegS * dt;                 // e.g. 30 deg/s * 0.02 s = 0.6 deg
    float diff = s.target - s.angle;
    s.angle = (fabsf(diff) <= maxMove) ? s.target : s.angle + (diff > 0 ? maxMove : -maxMove);
    if (!sendAngle(s, s.angle)) break;
    if (s.angle == s.target)
      Serial.printf("%s reached %.1f deg (command sent - confirm by eye, there's no feedback)\n",
                    s.name, s.angle);
  }
}
