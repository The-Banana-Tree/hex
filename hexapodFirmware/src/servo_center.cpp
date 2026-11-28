// Servo centering tool + button sweep test - ESP32 DevKit V1 + PCA9685
//
// Normally: sends a steady 1500 us pulse (servo neutral) at 50 Hz on PCA9685 channel 0 and
// holds it. Plug one servo at a time into channel 0, let it settle at neutral, then fit/align
// the servo horn.
//
// Sweep test: press the BOOT button on the ESP32 board. The servo goes, at FULL SPEED,
//   1500 -> 2400 -> 900 -> 1500 us   (about 90 -> 180 -> 30 -> 90 deg)
// once, pausing briefly at each end, then holds neutral again. Each step is sent as one
// jump, so the servo moves as fast as it physically can. Press BOOT during a sweep to
// cancel it: the servo goes straight back to neutral. The blue LED is lit during a sweep.
//
// !! Full range + full speed: only run this with the servo free (not in the leg), or with a
// linkage you've confirmed can rotate 30-180 deg without hitting anything.
//
//   - Only channel 0 is ever driven. Channels 1-15 stay fully OFF (no pulses).
//   - Nothing moves unless you press the button.
//   - While holding, it reads channel 0's setting back from the PCA9685 every 2 s, and
//     re-sends it if the chip lost it (e.g. after a power glitch).
//
// Wiring: SDA -> GPIO21, SCL -> GPIO22, PCA9685 VCC -> ESP32 3.3V,
//         servo power (V+) from the external 6 V supply, all grounds common.
//
// Tip: plug/unplug servos with the 6 V supply OFF. When you switch it on, the servo moves
// straight to neutral (it can't be eased - the servo doesn't know where it was), so keep
// the horn off or clear of anything it could hit.
//
// (Don't hold BOOT while resetting/powering the ESP32 - that puts it into upload mode.)

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

const int      SDA_PIN    = 21;
const int      SCL_PIN    = 22;
const uint8_t  PCA_ADDR   = 0x40;
const uint32_t I2C_HZ     = 100000;
const float    SERVO_HZ   = 50;
const uint32_t PCA_OSC_HZ = 25000000;   // same value as pca9685_servo_test.cpp
const uint8_t  CHANNEL    = 0;
const float    CENTER_US  = 1500;        // neutral
const uint32_t CHECK_MS   = 2000;        // how often to verify the chip still has our setting

// ---- sweep test settings ----
const int BUTTON_PIN = 0;                // onboard BOOT button (reads LOW when pressed)
const int LED_PIN    = 2;                // onboard blue LED
// The sweep jumps to these pulse widths in order. Same scale as the other test programs:
// 600..2400 us = 0..180 deg, so 10 us is about 1 deg and 30 deg = 600 + 300 = 900 us.
// Don't go past 600/2400: beyond its end stops an MG996R stalls, draws ~2.5 A, buzzes and
// heats up.
const float SWEEP_POINTS_US[] = { 2400, 900, CENTER_US };   // 180 deg, 30 deg, back to 90
const int   NUM_POINTS        = sizeof(SWEEP_POINTS_US) / sizeof(SWEEP_POINTS_US[0]);
const float SWEEP_MIN_US      = 900;     // hard limits: never command outside these
const float SWEEP_MAX_US      = 2400;
// Time to wait after each jump before the next one. The MG996R does roughly 60 deg in
// 0.14-0.2 s at 6 V, so a full 180 deg swing needs ~0.5 s; 700 ms gives it time to arrive
// and pause briefly. Shorter than ~500 ms and it turns around before reaching the end.
const uint32_t DWELL_MS       = 700;

Adafruit_PWMServoDriver pca(PCA_ADDR, Wire);
bool     ready       = false;
float    usPerTick   = 0;               // length of one of the PCA9685's 4096 steps
float    posUs       = CENTER_US;       // pulse width we are commanding right now
uint16_t sentTicks   = 0;               // what we last wrote to the chip
bool     sweeping    = false;
int      pointIndex  = 0;               // which SWEEP_POINTS_US entry we just jumped to
uint32_t stepStartMs = 0;               // when we sent the current jump
uint32_t lastCheckMs = 0, lastPressMs = 0;
bool     lastDown    = false;

// Send a pulse width (in microseconds) to channel 0. Returns false if the I2C write failed.
bool sendPulse(float us) {
  us = constrain(us, SWEEP_MIN_US, SWEEP_MAX_US);
  uint16_t ticks = (uint16_t)lroundf(us / usPerTick);
  if (ticks == sentTicks) return true;   // unchanged - nothing to send
  if (pca.setPWM(CHANNEL, 0, ticks) != 0) {
    Serial.println("!! I2C write to channel 0 failed. Stopping and re-initialising...");
    return false;
  }
  sentTicks = ticks;
  return true;
}

// Set up the chip and start the 1500 us pulse on channel 0. Returns true on success.
bool startCentering() {
  sweeping = false;
  digitalWrite(LED_PIN, LOW);
  Wire.beginTransmission(PCA_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.printf("!! No PCA9685 at 0x%02X. Check VCC/GND/SDA/SCL wiring. Retrying...\n", PCA_ADDR);
    return false;
  }
  if (!pca.begin()) {                    // resets the chip: all 16 outputs fully OFF
    Serial.println("!! pca.begin() failed. Retrying...");
    return false;
  }
  pca.setOscillatorFrequency(PCA_OSC_HZ);
  pca.setPWMFreq(SERVO_HZ);
  delay(10);

  uint8_t prescale = pca.readPrescale();
  usPerTick = 1e6f * (prescale + 1) / PCA_OSC_HZ;
  Serial.printf("PCA9685 found. Prescale %u -> %.2f Hz, %.2f us per step.\n",
                prescale, 1e6f / (usPerTick * 4096), usPerTick);

  posUs = CENTER_US;
  sentTicks = 0;                         // force a write
  if (!sendPulse(posUs)) return false;
  Serial.printf("Channel %u: holding %.0f us (%u steps = %.1f us actual). Other channels OFF.\n",
                CHANNEL, CENTER_US, sentTicks, sentTicks * usPerTick);
  Serial.println("The servo should now sit at neutral. Align the horn, then swap in the next servo");
  Serial.println("(switch the 6 V supply off while you swap).");
  Serial.println("Press BOOT for a FULL-SPEED, 30-180 deg sweep (1500 -> 2400 -> 900 -> 1500 us).");
  return true;
}

// Jump straight to one sweep point. Returns false if the I2C write failed.
bool jumpTo(int index) {
  pointIndex  = index;
  posUs       = SWEEP_POINTS_US[index];
  stepStartMs = millis();
  Serial.printf("  -> %.0f us (~%.0f deg)\n", posUs, (posUs - 600) / 10);
  return sendPulse(posUs);
}

// Called when BOOT is pressed: start a sweep, or cancel the one that's running.
void onButton() {
  if (!ready) { Serial.println("Button ignored - PCA9685 not ready."); return; }
  if (!sweeping) {
    sweeping = true;
    digitalWrite(LED_PIN, HIGH);
    Serial.printf("[%lu] SWEEP START - full speed, %lu ms per step. Press BOOT again to cancel.\n",
                  millis(), DWELL_MS);
    if (!jumpTo(0)) ready = false;
  } else {
    Serial.printf("[%lu] SWEEP CANCELLED - back to neutral\n", millis());
    if (!jumpTo(NUM_POINTS - 1)) ready = false;   // last point is neutral
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("===== Servo centering: channel 0 @ 1500 us (BOOT = sweep test) =====");
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_PIN, OUTPUT);
  Wire.begin(SDA_PIN, SCL_PIN, I2C_HZ);
  ready = startCentering();
  lastCheckMs = millis();
}

void loop() {
  uint32_t now = millis();

  // --- button, with 50 ms debounce (ignore the contact "bounce" right after a press) ---
  bool down = (digitalRead(BUTTON_PIN) == LOW);
  if (down && !lastDown && now - lastPressMs > 50) {
    lastPressMs = now;
    onButton();
  }
  lastDown = down;

  // --- sweep: after each jump, wait DWELL_MS for the servo to get there, then jump again ---
  if (sweeping) {
    if (!ready) { sweeping = false; digitalWrite(LED_PIN, LOW); return; }
    if (now - stepStartMs < DWELL_MS) return;
    if (pointIndex + 1 < NUM_POINTS) {
      if (!jumpTo(pointIndex + 1)) ready = false;
    } else {
      sweeping = false;
      digitalWrite(LED_PIN, LOW);
      lastCheckMs = now;
      Serial.printf("[%lu] SWEEP DONE - holding %.0f us. Press BOOT to sweep again.\n",
                    now, CENTER_US);
    }
    return;
  }

  // --- while holding: every 2 s, confirm the chip still has our setting ---
  if (now - lastCheckMs < CHECK_MS) return;
  lastCheckMs = now;

  if (!ready) {                          // not set up yet: keep trying
    ready = startCentering();
    return;
  }
  // Read channel 0's "pulse ends at step N" register and the frequency setting back.
  // If either is wrong (chip reset or brown-out), set everything up again.
  uint16_t off = pca.getPWM(CHANNEL, true);
  uint8_t  pre = pca.readPrescale();
  Wire.beginTransmission(PCA_ADDR);
  bool answered = (Wire.endTransmission() == 0);
  if (!answered || off != sentTicks || pre == 0) {
    Serial.printf("!! PCA9685 check failed (answered=%d, ch0=%u, expected %u). Re-sending...\n",
                  answered, off, sentTicks);
    ready = startCentering();
  }
}
