// kinematics.h - the maths of ONE leg: forward and inverse kinematics.
//
// A port of run_fk_simulator.py (FK) and inverse_kinematics.py (IK). The README of the simulator
// explains every formula. Names are kept the same, so you can read both side by side.
//
// This file knows nothing about Arduino, servos or serial ports: numbers in, numbers out.
// That's why exactly the same code can be tested on a PC.
//
// "Solved" or "ok" means the geometry works. It does NOT mean the pose is mechanically safe.
//
// Why double and not float? float has about 7 digits. Near a singularity small rounding errors grow,
// and the Python (which uses double) couldn't be matched to 0.001 mm. The ESP32 calculates double in
// software, which is slower: that's why the motion controller plans only one sample per loop().

#pragma once                        // "only include this file once"

enum Motor { COXA_M = 0, FEMUR_M = 1, KNEE_M = 2 };   // the order used everywhere, like "set <coxa> <femur> <knee>"

struct Vec2 { double x, y; };       // a point of the flat 2D leg (x outward, y up, from M2)
struct Vec3 { double x, y, z; };    // a point in 3D (from the coxa axis)

// Everything that belongs to one particular leg. Later, every leg gets its own LegModel.
struct LegModel {
  // dimensions in mm (the same as the simulator)
  Vec2 M2 = {0, 0}, M1 = {0, 25};                     // femur servo shaft, knee servo shaft
  double crank = 61.958, link = 55.744, femur = 100, lever = 25, tibia = 115;
  Vec3 coxaOffset = {0, 0, 0};                        // M2 relative to the coxa axis: confirmed zero
  // nominal servo calibration: angle = direction * (pwm - 1500) / 10. NOT measured on the real leg.
  double neutralUs = 1500, usPerDeg = 10;
  double crankTrimDeg = 0;                            // the "trim" command: added to the crank's angle. 0 = the simulator's model
  int direction[3] = {+1, -1, -1};                    // coxa, femur, knee: UNVERIFIED, the simulator's settings
  int branch = +1;                                    // how the push-rod is assembled
  // PWM ranges the firmware accepts. NOT proven safe.
  double pwmMin[3] = {600, 600, 900}, pwmMax[3] = {2400, 2100, 2400};
  // warning thresholds (display choices of the simulator, not mechanical limits)
  double transmissionWarnDeg = 25, reachWarnMm = 2, inLineWarnDeg = 5, coxaAxisWarnMm = 5;
};

// Warnings are bits, so one number can hold several: (warnings & WARN_LEG) tests one of them.
enum Warning { WARN_REACH = 1, WARN_TRANSMISSION = 2, WARN_CRANK = 4, WARN_LEG = 8, WARN_COXA = 16 };

// Result of forward kinematics.
struct FkResult {
  bool ok;                          // false = the linkage can't close: P0, foot and warnings mean nothing
  double angle[3];                  // link angles in degrees: coxa, femur, crank
  Vec2 A, P1, P0, flatFoot;         // joints in the flat leg
  Vec3 A3, P13, P03, M13, M23, foot;   // the same joints in 3D
  double dAP1;                      // distance A-P1
  int warnings;                     // sum of Warning bits, 0 = none
};

// One mathematical answer of the IK.
struct IkSolution {
  double pwm[3];
  double error;                     // distance between FK of this answer and the target (mm)
  double out;                       // signed distance from the coxa axis (+ in front, - behind)
  double coxaDeg;
  signed char branch;               // +1 or -1
  signed char legFlip, crankFlip;   // configuration: +1, -1, or 0 = near a flip point
  unsigned char outside;            // bit per motor that would be outside its PWM range
};

const int MAX_SOLUTIONS = 16;

enum class IkStatus { SOLVED, BAD_TARGET, START_IMPOSSIBLE, UNREACHABLE, OTHER_BRANCH, PWM_LIMIT, NEEDS_SWITCH, PATH_BLOCKED };

struct IkResult {
  IkStatus status;
  IkSolution chosen;                // only valid if status is SOLVED
  bool switched;                    // the answer flips the leg's configuration
  int count;                        // how many answers are in all[]
  IkSolution all[MAX_SOLUTIONS];    // every mathematical answer, also the ones not chosen
};

// ---- PWM <-> angle
double pwmToAngle(const LegModel& leg, int motor, double pwm);
double angleToPwm(const LegModel& leg, int motor, double angle);

// ---- forward kinematics
// Where two circles cross: the point r0 from c0 and r1 from c1, left (+1) or right (-1) of c0 -> c1.
bool circleIntersection(Vec2 c0, double r0, Vec2 c1, double r1, int branch, Vec2& result);
Vec3 planarTo3d(const LegModel& leg, Vec2 local, double coxaDeg);
FkResult forwardKinematics(const LegModel& leg, const double pwm[3], int branch);

// ---- inverse kinematics
double distance3(Vec3 a, Vec3 b);
double wrapDeg(double angle);                                    // the same angle between -180 and +180
bool corner(double a, double b, double c, double& degrees);      // cosine rule; false = no such triangle
void configurationOf(const LegModel& leg, const FkResult& fk, int& legFlip, int& crankFlip);
int allSolutions(const LegModel& leg, Vec3 target, double coxaNowDeg, IkSolution out[MAX_SOLUTIONS]);
bool needsSwitch(const LegModel& leg, const IkSolution& s, const FkResult& now);
bool pathIsClear(const LegModel& leg, const double start[3], const double goal[3], int branch);
void solveIk(const LegModel& leg, Vec3 target, const double current[3], bool allowSwitch, IkResult& result);
const char* ikStatusName(IkStatus status);
