// hex_app.h - connects the modules: parser -> controller -> (dry-run or motors), and prints the answers.
//
// Only used when the firmware is built with HEX_CONTROLLER (environment "hex_controller").

#pragma once
#include "safety.h"

// ---- called by main.cpp
void hexBegin();
bool hexHandle(const char* line);             // true = handled here, false = let the manual commands have it
void hexUpdate(uint32_t nowMs);               // every loop()
void hexOnAllOff();                           // all outputs were switched off (e-stop, BOOT button, I2C failure)
void hexLineTooLong();
bool hexMaySwitchOn();                        // false while dry-run is on

// ---- provided by main.cpp: the only door to the hardware
bool hwEnergised();
bool hwMoving();                              // is a manual move still in progress?
void hwGetPose(int us[3]);                    // commanded PWM: coxa, femur, knee
void hwGetLimits(SafetyLimits& limits);       // the ACTIVE limits
bool hwSend(const int us[3]);                 // false = it didn't work
void hwEmergencyStop(const char* reason);

// ---- what YOU have physically verified. 0 = not verified. Set in platformio.ini.
#ifndef CHANNELS_VERIFIED
#define CHANNELS_VERIFIED 0                   // which PCA9685 channel is femur and which is knee?
#endif
#ifndef DIRECTIONS_VERIFIED
#define DIRECTIONS_VERIFIED 0                 // which way does each motor turn?
#endif
#ifndef CALIBRATION_VERIFIED
#define CALIBRATION_VERIFIED 0                // is 1500 us really horizontal, and 10 us really 1 degree?
#endif
#ifndef ALLOW_FOOT_HARDWARE
#define ALLOW_FOOT_HARDWARE 0                 // may "foot" move real motors at all?
#endif

// Build "hex_unverified" only: the owner ASSUMES channels, directions and calibration are right, without having verified
// them. Foot and keyboard moves are also faster there (see footLimits() in hex_app.cpp).
#ifndef ASSUME_UNVERIFIED
#define ASSUME_UNVERIFIED 0
#endif

#if ALLOW_FOOT_HARDWARE && !ASSUME_UNVERIFIED && !(CHANNELS_VERIFIED && DIRECTIONS_VERIFIED && CALIBRATION_VERIFIED)
#error "Foot motion on hardware needs CHANNELS_VERIFIED, DIRECTIONS_VERIFIED and CALIBRATION_VERIFIED. Verify them on the real leg first."
#endif
