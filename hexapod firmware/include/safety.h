// safety.h - the gatekeeper between kinematics and motors.
//
// Every sample of every trajectory has to pass here, once while planning and again just before it's sent.
// The gatekeeper only says yes or no. It NEVER changes a command: clamping one motor would
// silently send the foot somewhere else.
//
// What it can't know: collisions, load, end stops, and where the servo really is. A "yes" is not "mechanically safe".

#pragma once
#include "kinematics.h"

struct SafetyLimits {
  int lo[3], hi[3];                 // the firmware's ACTIVE limits (tightened with "lo" / "hi")
  int coupleMin, coupleMax;         // the firmware's coupling window ("couple")
  int kneeFollow;                   // the firmware's KNEE_FOLLOW
  double maxSpeedDegS = 1000.0 / 30.0;   // the firmware's manual rate: 10 us (1 deg) per 30 ms. Not a servo limit.
  double maxStepUs = 10;                 // biggest PWM change between two samples (the firmware's STEP_US)
  double maxAccelDegS2 = 200;            // sudden change of speed (the same choice as walking_trajectory.py)
};

enum class Safety { OK, BAD_PWM, PWM_LIMIT, COUPLING, IMPOSSIBLE, SINGULAR, WRONG_BRANCH, CONFIGURATION, TOO_FAST, JUMP, ACCELERATION };

// One pose on its own: numbers, limits, coupling, geometry, singularities, branch.
Safety checkPose(const LegModel& leg, const SafetyLimits& limits, const double pwm[3]);

// Does the pose have this configuration? (0 = near a flip point, which is never accepted.)
Safety checkConfiguration(const LegModel& leg, const double pwm[3], int legFlip, int crankFlip);

// From one sample to the next: speed and jump. `speed` receives the new speeds in deg/s.
Safety checkStep(const LegModel& leg, const SafetyLimits& limits, const double from[3], const double to[3], double dt, double speed[3]);

// Two speeds after each other: sudden changes.
Safety checkAcceleration(const SafetyLimits& limits, const double before[3], const double after[3], double dt);

const char* safetyName(Safety s);
