// MG996R leg test - ESP32 DevKit V1 (Arduino core 3.x / ESP-IDF 5)
//
// On boot, every servo goes to CENTER (one at a time) and holds.
// Press the button: all servos glide to their start angle, then oscillate together, in sync:
//   D18: 0 <-> 75     D23: 130 <-> 70
// Press again: all glide back to center and stop.
// Every move is cosine-eased (no slamming into the ends).
//   Buttons: onboard BOOT (GPIO0), or external button on GPIO4 -> GND.
//   (The onboard EN button can't be used - it resets the ESP32.)
//
// PWM: servos are driven by the ESP32's MCPWM (motor-control PWM) peripheral at 50 Hz with
// 1 us resolution (~0.1 deg). A new pulse width is stored in a shadow register and takes
// effect at the start of the next 20 ms frame - writes never block and are never dropped.
// (History: ESP32Servo's setTimerWidth() re-attach hung the LEDC driver at boot -> interrupt
// watchdog; plain LEDC writes then busy-waited up to a frame each, so updates were skipped.)

#include <Arduino.h>
#include <esp_system.h>
#include "driver/mcpwm_prelude.h"

const float CENTER = 90;   // where every servo sits at boot / when stopped

struct Joint {
  // ============ TUNE THESE ============
  const char* name;
  int   pin;
  float a, b;        // oscillates a <-> b, starting at a
  float cycleMs;     // one full a -> b -> a cycle; smaller = faster
  // ====================================
  // Safety limits: every command is clamped to [lo, hi] = the oscillation range plus CENTER,
  // i.e. only angles this joint has already been run at. Set in setup().
  float lo = 0, hi = 0;
  bool  ok = false;                  // PWM set up successfully
  mcpwm_cmpr_handle_t cmpr = nullptr;
  mcpwm_gen_handle_t  gen  = nullptr;
  enum { IDLE, GLIDE_TO_START, OSCILLATE, GLIDE_TO_CENTER } state = IDLE;
  float angle = CENTER;
  float glideFrom = CENTER, glideTo = CENTER, glideMs = 0, glideT = 0;
  float phase = 0;
};

// To add the third servo of the leg: add one line here (PWM-safe pins: 19, 21, 22, 25, 26,
// 27, 32, 33), with a range you've confirmed doesn't bind the linkage. Keep the same cycleMs
// as the others if they should stay in sync. Up to 12 servos are supported (2 MCPWM units).
Joint joints[] = {
  // 800 ms cycle: peak speed D18 ~295 deg/s, D23 ~236 deg/s, i.e. ~70% / ~55% of the
  // MG996R's ~430 deg/s no-load max at 6 V. Watch heat; 1000 ms is the conservative setting.
  { "D18", 18,   0, 75, 800 },
  { "D23", 23, 130, 70, 800 },
};
const int NUM_JOINTS = sizeof(joints) / sizeof(joints[0]);

const int BUTTON_PINS[] = { 0, 4 };   // BOOT, external
const int LED_PIN       = 2;          // onboard LED: on = oscillating

// --- PWM settings ---
const uint32_t PWM_RES_HZ   = 1000000;  // 1 tick = 1 us
const uint32_t PWM_PERIOD   = 20000;    // 20 ms = 50 Hz
const int US_MIN = 600, US_MAX = 2400;  // pulse width at 0 and 180 deg (unchanged)
const uint32_t TICK_US   = 10000;       // compute a new position every 10 ms (2x per frame)
const uint32_t STATUS_MS = 1000;        // how often to print a status line while moving

mcpwm_timer_handle_t pwmTimer[2] = { nullptr, nullptr };   // one 50 Hz timer per MCPWM unit

bool running = false;      // button toggles this
uint32_t lastTickUs   = 0;
uint32_t lastPressMs  = 0;
uint32_t lastStatusMs = 0;
uint32_t maxUpdateUs  = 0;
bool lastDown = false;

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

const char* stateText(const Joint& j) {
  switch (j.state) {
    case Joint::IDLE:            return "idle";
    case Joint::GLIDE_TO_START:  return "glide->start";
    case Joint::OSCILLATE:       return "oscillate";
    case Joint::GLIDE_TO_CENTER: return "glide->center";
  }
  return "?";
}

#define CHECK(call) do { esp_err_t e_ = (call); if (e_ != ESP_OK) { \
  Serial.printf("FAILED: %s -> %s\n", #call, esp_err_to_name(e_)); return false; } } while (0)

// Servo i uses MCPWM unit i/6, operator (i%6)/2, comparator+generator i%2.
// Operators are created in pairs, so keep the last one around for the second servo.
bool setupPwm(Joint& j, int index) {
  int unit = index / 6;
  static mcpwm_oper_handle_t oper = nullptr;

  if (!pwmTimer[unit]) {
    mcpwm_timer_config_t tc = {};
    tc.group_id      = unit;
    tc.clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT;
    tc.resolution_hz = PWM_RES_HZ;
    tc.count_mode    = MCPWM_TIMER_COUNT_MODE_UP;
    tc.period_ticks  = PWM_PERIOD;
    CHECK(mcpwm_new_timer(&tc, &pwmTimer[unit]));
  }
  if (index % 2 == 0) {
    mcpwm_operator_config_t oc = {};
    oc.group_id = unit;
    CHECK(mcpwm_new_operator(&oc, &oper));
    CHECK(mcpwm_operator_connect_timer(oper, pwmTimer[unit]));
  }

  mcpwm_comparator_config_t cc = {};
  cc.flags.update_cmp_on_tez = true;      // latch new pulse width at the start of each frame
  CHECK(mcpwm_new_comparator(oper, &cc, &j.cmpr));

  mcpwm_generator_config_t gc = {};
  gc.gen_gpio_num = j.pin;
  CHECK(mcpwm_new_generator(oper, &gc, &j.gen));
  mcpwm_gen_handle_t gen = j.gen;
  CHECK(mcpwm_generator_set_force_level(gen, 0, true));   // hold LOW (no pulses) until released

  // pulse = HIGH at the start of the frame, LOW when the counter reaches the compare value
  CHECK(mcpwm_generator_set_action_on_timer_event(gen,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
  CHECK(mcpwm_generator_set_action_on_compare_event(gen,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, j.cmpr, MCPWM_GEN_ACTION_LOW)));
  return true;
}

void writeAngle(Joint& j) {
  if (!j.ok) return;
  float deg = constrain(j.angle, j.lo, j.hi);          // never leave the safe range
  uint32_t us = (uint32_t)lroundf(US_MIN + deg * (US_MAX - US_MIN) / 180.0f);
  mcpwm_comparator_set_compare_value(j.cmpr, us);      // non-blocking, applied next frame
}

// cosine-eased glide from the joint's current angle, at about its oscillation speed
void glide(Joint& j, float to, bool thenOscillate) {
  j.glideFrom = j.angle;
  j.glideTo   = to;
  j.glideT    = 0;
  float range = fabsf(j.b - j.a);
  j.glideMs = (range > 0) ? fabsf(to - j.angle) / range * (j.cycleMs / 2) : 0;
  if (j.glideMs < 300) j.glideMs = 300;
  j.state = thenOscillate ? Joint::GLIDE_TO_START : Joint::GLIDE_TO_CENTER;
}

void update(Joint& j, float dtMs) {
  switch (j.state) {
    case Joint::IDLE:
      return;
    case Joint::GLIDE_TO_START:
    case Joint::GLIDE_TO_CENTER: {
      j.glideT += dtMs;
      float t = (j.glideT >= j.glideMs) ? 1 : j.glideT / j.glideMs;
      j.angle = j.glideFrom + (j.glideTo - j.glideFrom) * (1 - cosf(PI * t)) * 0.5f;
      if (t >= 1) {
        if (j.state == Joint::GLIDE_TO_START) { j.state = Joint::OSCILLATE; j.phase = 0; }
        else                                  { j.state = Joint::IDLE; }
        Serial.printf("[%7lu] %s reached %.1f deg -> %s\n", millis(), j.name, j.angle, stateText(j));
      }
      break;
    }
    case Joint::OSCILLATE:
      j.phase += 2 * PI * dtMs / j.cycleMs;
      if (j.phase >= 2 * PI) j.phase -= 2 * PI;
      j.angle = j.a + (j.b - j.a) * (1 - cosf(j.phase)) * 0.5f;
      break;
  }
  writeAngle(j);
}

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("===== hexapod leg test =====");
  esp_reset_reason_t why = esp_reset_reason();
  Serial.printf("Last reset reason: %s (%d)\n", resetReasonText(why), (int)why);
  if (why == ESP_RST_BROWNOUT)
    Serial.println("  !! Brownout = power problem: the 3.3V rail sagged. Check USB cable / servo supply / common ground.");

  pinMode(LED_PIN, OUTPUT);
  for (int pin : BUTTON_PINS) pinMode(pin, INPUT_PULLUP);

  if (NUM_JOINTS > 12) Serial.println("!! More than 12 servos: extras are disabled.");

  // set up all PWM outputs (each starts at CENTER), then start the timers
  for (int i = 0; i < NUM_JOINTS && i < 12; i++) {
    Joint& j = joints[i];
    j.lo = min(min(j.a, j.b), CENTER);
    j.hi = max(max(j.a, j.b), CENTER);
    j.angle = CENTER;
    Serial.printf("Setting up %s on GPIO%d (MCPWM unit %d, 50 Hz, 1 us steps), safe range %.0f..%.0f deg ... ",
                  j.name, j.pin, i / 6, j.lo, j.hi);
    j.ok = setupPwm(j, i);
    if (j.ok) {
      Serial.println("OK");
      writeAngle(j);                    // pulse width = CENTER, but output not running yet
    }
  }
  for (int u = 0; u < 2; u++) {
    if (!pwmTimer[u]) continue;
    mcpwm_timer_enable(pwmTimer[u]);
    mcpwm_timer_start_stop(pwmTimer[u], MCPWM_TIMER_START_NO_STOP);
  }
  // Release the outputs one at a time, 500 ms apart, so the servos' start-up current spikes
  // don't add up. NOTE: a servo has no idea where it is until it gets its first pulse, so this
  // first move to CENTER can't be eased. Keep linkages near center when powering up.
  for (Joint& j : joints) {
    if (!j.ok) continue;
    mcpwm_generator_set_force_level(j.gen, -1, true);   // stop forcing -> pulses start
    Serial.printf("  %s -> center %.0f deg\n", j.name, CENTER);
    delay(500);
  }

  Serial.printf("Ready. Press button (BOOT or GPIO4) to start/stop. Update every %lu ms.\n", TICK_US / 1000);
  for (Joint& j : joints)
    Serial.printf("  %s: %.0f <-> %.0f deg, %.0f ms per cycle\n", j.name, j.a, j.b, j.cycleMs);
  lastTickUs = micros();
  lastStatusMs = millis();
}

void loop() {
  uint32_t nowMs = millis();

  // --- button: start/stop all together, 50ms debounce ---
  bool down = false;
  for (int pin : BUTTON_PINS) down |= (digitalRead(pin) == LOW);
  if (down && !lastDown && nowMs - lastPressMs > 50) {
    lastPressMs = nowMs;
    running = !running;
    float longest = 0;
    for (Joint& j : joints) {
      glide(j, running ? j.a : CENTER, running);
      if (j.glideMs > longest) longest = j.glideMs;
    }
    // same glide time for all -> they arrive together and oscillate in sync
    for (Joint& j : joints) j.glideMs = longest;
    digitalWrite(LED_PIN, running ? HIGH : LOW);
    Serial.printf("[%7lu] Button: %s (glide %.0f ms)\n", nowMs,
                  running ? "START - gliding to start angles" : "STOP - gliding back to center", longest);
  }
  lastDown = down;

  // --- advance all joints, using the exact elapsed time (micros) ---
  uint32_t nowUs = micros();
  if (nowUs - lastTickUs < TICK_US) return;
  float dtMs = (nowUs - lastTickUs) / 1000.0f;
  lastTickUs = nowUs;
  for (Joint& j : joints) update(j, dtMs);
  uint32_t busyUs = micros() - nowUs;
  if (busyUs > maxUpdateUs) maxUpdateUs = busyUs;

  // --- status line once a second while anything is moving ---
  bool anyMoving = false;
  for (Joint& j : joints) anyMoving |= (j.state != Joint::IDLE);
  if (anyMoving && nowMs - lastStatusMs >= STATUS_MS) {
    lastStatusMs = nowMs;
    Serial.printf("[%7lu]", nowMs);
    for (Joint& j : joints) Serial.printf("  %s %6.1f deg (%s)", j.name, j.angle, stateText(j));
    Serial.printf("  | update %lu us (max %lu)\n", busyUs, maxUpdateUs);
  }
}
