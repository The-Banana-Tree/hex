// kinematics.cpp - see kinematics.h. Every function has the same steps as its Python original.

#include "kinematics.h"
#include <math.h>

namespace {                                   // "anonymous namespace": only visible inside this file
const double DEG = 3.14159265358979323846 / 180.0;   // degrees * DEG = radians
const double ROUNDING = 1e-6;                 // differences this small (mm or us) count as zero
const double POSITION_TOLERANCE = 0.001;      // mm: FK must put the foot this close to the target
const double NEAR_FLIP_DEG = 5.0;             // this close to straight/folded, both flips are nearly the same
const double COXA_JUMP_DEG = 90.0;            // front <-> behind with a coxa turn this big is a jump
const double PATH_STEP_US = 10;               // the firmware moves 10 us per step

double dist(Vec2 a, Vec2 b) { return hypot(b.x - a.x, b.y - a.y); }              // Pythagoras
double direction(Vec2 a, Vec2 b) { return atan2(b.y - a.y, b.x - a.x) / DEG; }   // direction of a -> b, in degrees
double cross(Vec2 u, Vec2 v) { return u.x * v.y - u.y * v.x; }                   // + if v is to the left of u
Vec2 minus(Vec2 a, Vec2 b) { return {a.x - b.x, a.y - b.y}; }

double clamp1(double v) { return v > 1 ? 1 : (v < -1 ? -1 : v); }   // rounding can give 1.0000001, acos rejects that

Vec2 pointOnCircle(Vec2 centre, double radius, double deg) {
  return {centre.x + radius * cos(deg * DEG), centre.y + radius * sin(deg * DEG)};
}

// Angle (0..180) at `vertex` between the lines to p and q, from the dot product.
double angleAt(Vec2 vertex, Vec2 p, Vec2 q) {
  Vec2 u = minus(p, vertex), v = minus(q, vertex);
  return acos(clamp1((u.x * v.x + u.y * v.y) / (hypot(u.x, u.y) * hypot(v.x, v.y)))) / DEG;
}

// How much the path p -> q -> r bends at q: 0 = straight on, + = left, - = right.
double bend(Vec2 p, Vec2 q, Vec2 r) { return wrapDeg(direction(q, r) - direction(p, q)); }

int flipSide(double angle) {
  if (fabs(angle) < NEAR_FLIP_DEG || fabs(angle) > 180 - NEAR_FLIP_DEG) return 0;
  return angle > 0 ? 1 : -1;
}

bool inLine(const LegModel& leg, Vec2 a, Vec2 b, Vec2 c) {
  double angle = angleAt(b, a, c);
  return angle < leg.inLineWarnDeg || angle > 180 - leg.inLineWarnDeg;
}

int warningsOf(const LegModel& leg, const FkResult& r) {
  int w = 0;
  const double dMin = fabs(leg.link - leg.lever), dMax = leg.link + leg.lever;
  if (dMax - r.dAP1 < leg.reachWarnMm || r.dAP1 - dMin < leg.reachWarnMm) w |= WARN_REACH;   // |= adds a bit
  double t = angleAt(r.P0, r.A, r.P1);
  if (t < leg.transmissionWarnDeg || t > 180 - leg.transmissionWarnDeg) w |= WARN_TRANSMISSION;
  if (inLine(leg, leg.M1, r.A, r.P0)) w |= WARN_CRANK;
  if (inLine(leg, leg.M2, r.P1, r.flatFoot)) w |= WARN_LEG;
  // Coxa singularity: the foot is on, or level with, the coxa axis.
  // "on the axis" implies "level with it", so one test covers both of the simulator's cases.
  if (fabs(leg.coxaOffset.x + r.flatFoot.x) < leg.coxaAxisWarnMm) w |= WARN_COXA;
  return w;
}
}  // namespace

// ============================== PWM <-> angle ==============================

double pwmToAngle(const LegModel& leg, int motor, double pwm) {
  double trim = motor == KNEE_M ? leg.crankTrimDeg : 0;
  return leg.direction[motor] * (pwm - leg.neutralUs) / leg.usPerDeg + trim;
}

// The line above solved for pwm (direction * direction = 1).
double angleToPwm(const LegModel& leg, int motor, double angle) {
  if (motor == KNEE_M) angle -= leg.crankTrimDeg;
  return leg.neutralUs + leg.usPerDeg * leg.direction[motor] * angle;
}

// ============================== forward kinematics ==============================

bool circleIntersection(Vec2 c0, double r0, Vec2 c1, double r1, int branch, Vec2& result) {
  // Step 1: can the circles cross at all?
  double d = dist(c0, c1);
  if (d > r0 + r1 || d < fabs(r0 - r1) || d == 0) return false;
  // Step 2: a = how far along c0 -> c1, h = how far to the side (Pythagoras, twice).
  double a = (r0 * r0 - r1 * r1 + d * d) / (2 * d);
  double h2 = r0 * r0 - a * a;
  double h = sqrt(h2 > 0 ? h2 : 0);
  // Step 3: an arrow of 1 mm along the centre line, and the same arrow turned 90 degrees left.
  Vec2 u = {(c1.x - c0.x) / d, (c1.y - c0.y) / d};
  Vec2 left = {-u.y, u.x};
  // Step 4: walk along both arrows.
  result = {c0.x + a * u.x + branch * h * left.x, c0.y + a * u.y + branch * h * left.y};
  return true;
}

Vec3 planarTo3d(const LegModel& leg, Vec2 p, double coxaDeg) {
  double t = coxaDeg * DEG, out = leg.coxaOffset.x + p.x, side = leg.coxaOffset.y;
  return {out * cos(t) - side * sin(t), out * sin(t) + side * cos(t), leg.coxaOffset.z + p.y};
}

FkResult forwardKinematics(const LegModel& leg, const double pwm[3], int branch) {
  FkResult r = {};                                       // {} = start with zeros everywhere
  for (int m = 0; m < 3; m++) r.angle[m] = pwmToAngle(leg, m, pwm[m]);
  r.P1 = pointOnCircle(leg.M2, leg.femur, r.angle[FEMUR_M]);
  r.A = pointOnCircle(leg.M1, leg.crank, r.angle[KNEE_M]);
  r.dAP1 = dist(r.A, r.P1);
  r.ok = circleIntersection(r.A, leg.link, r.P1, leg.lever, branch, r.P0);
  if (r.ok) {
    // The tibia is one straight piece: continue the line P0 -> P1.
    double d = dist(r.P0, r.P1);
    r.flatFoot = {r.P1.x + leg.tibia * (r.P1.x - r.P0.x) / d, r.P1.y + leg.tibia * (r.P1.y - r.P0.y) / d};
    r.warnings = warningsOf(leg, r);
    r.P03 = planarTo3d(leg, r.P0, r.angle[COXA_M]);
    r.foot = planarTo3d(leg, r.flatFoot, r.angle[COXA_M]);
  }
  r.M23 = planarTo3d(leg, leg.M2, r.angle[COXA_M]);      // swing every joint into 3D
  r.M13 = planarTo3d(leg, leg.M1, r.angle[COXA_M]);
  r.A3 = planarTo3d(leg, r.A, r.angle[COXA_M]);
  r.P13 = planarTo3d(leg, r.P1, r.angle[COXA_M]);
  return r;
}

// ============================== inverse kinematics ==============================

double distance3(Vec3 a, Vec3 b) {
  return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

double wrapDeg(double angle) {
  double r = fmod(angle + 180, 360);                     // remainder after dividing by 360
  if (r < 0) r += 360;                                   // C++ gives a negative remainder for negative numbers
  return r - 180;
}

bool corner(double a, double b, double c, double& degrees) {
  if (c > a + b + ROUNDING || c < fabs(a - b) - ROUNDING) return false;
  degrees = acos(clamp1((a * a + b * b - c * c) / (2 * a * b))) / DEG;
  return true;
}

void configurationOf(const LegModel& leg, const FkResult& fk, int& legFlip, int& crankFlip) {
  legFlip = flipSide(bend(leg.M2, fk.P1, fk.flatFoot));
  crankFlip = flipSide(bend(leg.M1, fk.A, fk.P0));
}

// Step 5 of the IK: PWM limits, FK check, remove duplicates, store. Returns the new number of answers.
static int addSolution(const LegModel& leg, Vec3 target, const double angle[3], int branch, IkSolution out[], int count) {
  if (count >= MAX_SOLUTIONS) return count;
  IkSolution s = {};
  for (int m = 0; m < 3; m++) {
    double v = angleToPwm(leg, m, angle[m]);
    if (v < leg.pwmMin[m] - ROUNDING || v > leg.pwmMax[m] + ROUNDING) s.outside |= 1 << m;   // remember, don't change it
    else v = fmin(fmax(v, leg.pwmMin[m]), leg.pwmMax[m]);   // only removes a rounding error of at most 0.000001 us
    s.pwm[m] = v;
  }
  FkResult fk = forwardKinematics(leg, s.pwm, branch);
  if (!fk.ok) return count;
  s.error = distance3(fk.foot, target);
  if (!(s.error <= POSITION_TOLERANCE)) return count;       // "not <=" also catches nan
  for (int i = 0; i < count; i++) {
    bool same = out[i].branch == branch;
    for (int m = 0; m < 3; m++) same = same && fabs(out[i].pwm[m] - s.pwm[m]) <= ROUNDING;
    if (same) return count;                                 // at a flip point two answers are the same pose
  }
  int legFlip, crankFlip;
  configurationOf(leg, fk, legFlip, crankFlip);
  s.legFlip = legFlip;
  s.crankFlip = crankFlip;
  s.branch = branch;
  s.coxaDeg = fk.angle[COXA_M];
  s.out = leg.coxaOffset.x + fk.flatFoot.x;
  out[count] = s;
  return count + 1;
}

// Steps 2, 3 and 4: the flat leg, for one coxa angle.
static int solveFlatLeg(const LegModel& leg, Vec3 target, double coxaDeg, Vec2 foot, IkSolution out[], int count) {
  // Step 2: femur. Triangle M2 - P1 - foot.
  double D = dist(leg.M2, foot), femurCorner;
  if (D < ROUNDING || !corner(leg.femur, D, leg.tibia, femurCorner)) return count;
  double toFoot = direction(leg.M2, foot);
  for (int legSide = +1; legSide >= -1; legSide -= 2) {     // +1, then -1
    double femurDeg = wrapDeg(toFoot + legSide * femurCorner);
    Vec2 p1 = pointOnCircle(leg.M2, leg.femur, femurDeg);
    double d = dist(foot, p1);
    Vec2 p0 = {p1.x + leg.lever * (p1.x - foot.x) / d, p1.y + leg.lever * (p1.y - foot.y) / d};
    // Step 3: crank. Triangle M1 - A - P0.
    double E = dist(leg.M1, p0), crankCorner;
    if (E < ROUNDING || !corner(leg.crank, E, leg.link, crankCorner)) continue;
    double toP0 = direction(leg.M1, p0);
    for (int crankSide = +1; crankSide >= -1; crankSide -= 2) {
      double crankDeg = wrapDeg(toP0 + crankSide * crankCorner);
      Vec2 a = pointOnCircle(leg.M1, leg.crank, crankDeg);
      // Step 4: branch. P0 left of A -> P1 is +1. Exactly on the line: both.
      double length = dist(a, p1);
      if (length < ROUNDING) continue;
      double left = cross(minus(p1, a), minus(p0, a)) / length;
      const double angle[3] = {coxaDeg, femurDeg, crankDeg};
      if (fabs(left) < ROUNDING || left > 0) count = addSolution(leg, target, angle, +1, out, count);
      if (fabs(left) < ROUNDING || left <= 0) count = addSolution(leg, target, angle, -1, out, count);
    }
  }
  return count;
}

int allSolutions(const LegModel& leg, Vec3 target, double coxaNowDeg, IkSolution out[MAX_SOLUTIONS]) {
  // Step 1: undo the coxa. Turning never changes the distance to the axis.
  double side = leg.coxaOffset.y, y = target.z - leg.coxaOffset.z;
  double radius = hypot(target.x, target.y);
  if (radius < ROUNDING && fabs(side) < ROUNDING)           // ON the axis: any coxa angle works, keep the current one
    return solveFlatLeg(leg, target, coxaNowDeg, {-leg.coxaOffset.x, y}, out, 0);
  if (radius < fabs(side) - ROUNDING) return 0;
  double size2 = radius * radius - side * side;
  double size = sqrt(size2 > 0 ? size2 : 0);
  int count = 0;
  for (int sign = +1; sign >= -1; sign -= 2) {              // in front of the axis, behind the axis
    double o = sign * size;
    double turn = wrapDeg((atan2(target.y, target.x) - atan2(side, o)) / DEG);
    count = solveFlatLeg(leg, target, turn, {o - leg.coxaOffset.x, y}, out, count);
  }
  return count;
}

bool needsSwitch(const LegModel& leg, const IkSolution& s, const FkResult& now) {
  int legFlip, crankFlip;
  configurationOf(leg, now, legFlip, crankFlip);
  if (legFlip * s.legFlip == -1 || crankFlip * s.crankFlip == -1) return true;   // +1 against -1 (0 = could be either)
  double outBefore = leg.coxaOffset.x + now.flatFoot.x;     // front <-> behind with a big coxa turn is a jump too
  return outBefore * s.out < 0 && fabs(s.coxaDeg - now.angle[COXA_M]) >= COXA_JUMP_DEG;
}

// One motor, one step of at most 10 us towards the goal.
static double stepTo(double from, double goal) {
  double d = goal - from;
  double next = from + fmax(-PATH_STEP_US, fmin(PATH_STEP_US, d));
  return fabs(goal - next) < ROUNDING ? goal : next;
}

bool pathIsClear(const LegModel& leg, const double start[3], const double goal[3], int branch) {
  double p[3] = {start[0], start[1], start[2]};             // the coxa can't change whether the linkage closes
  while (p[FEMUR_M] != goal[FEMUR_M] || p[KNEE_M] != goal[KNEE_M]) {
    p[FEMUR_M] = stepTo(p[FEMUR_M], goal[FEMUR_M]);
    p[KNEE_M] = stepTo(p[KNEE_M], goal[KNEE_M]);
    if (!forwardKinematics(leg, p, branch).ok) return false;
  }
  return true;
}

void solveIk(const LegModel& leg, Vec3 target, const double current[3], bool allowSwitch, IkResult& result) {
  result.count = 0;
  result.switched = false;
  if (!isfinite(target.x) || !isfinite(target.y) || !isfinite(target.z)) { result.status = IkStatus::BAD_TARGET; return; }
  FkResult now = forwardKinematics(leg, current, leg.branch);
  if (!now.ok) { result.status = IkStatus::START_IMPOSSIBLE; return; }

  result.count = allSolutions(leg, target, now.angle[COXA_M], result.all);
  if (result.count == 0) { result.status = IkStatus::UNREACHABLE; return; }

  // Throw out what isn't allowed: first the branch and the PWM ranges.
  bool sameBranch = false, inLimits = false, otherFits = false;
  for (int i = 0; i < result.count; i++) {
    const IkSolution& s = result.all[i];                    // & = a nickname, not a copy
    if (s.branch == leg.branch) { sameBranch = true; if (!s.outside) inLimits = true; }
    else if (!s.outside) otherFits = true;
  }
  if (!inLimits) {
    result.status = (!sameBranch || otherFits) ? IkStatus::OTHER_BRANCH : IkStatus::PWM_LIMIT;
    return;
  }

  // Then choose: smooth answers before switching ones, and the closest first.
  // If the path to the best one is blocked, cross it off and try the next best.
  bool used[MAX_SOLUTIONS] = {};
  bool anyAllowed = false;
  while (true) {
    int best = -1;
    bool bestSwitch = false;
    double bestDistance = 0;
    for (int i = 0; i < result.count; i++) {
      const IkSolution& s = result.all[i];
      if (used[i] || s.branch != leg.branch || s.outside) continue;
      bool sw = needsSwitch(leg, s, now);
      if (sw && !allowSwitch) continue;
      anyAllowed = true;
      double d = sqrt(pow(s.pwm[0] - current[0], 2) + pow(s.pwm[1] - current[1], 2) + pow(s.pwm[2] - current[2], 2));
      if (best < 0 || (bestSwitch && !sw) || (sw == bestSwitch && d < bestDistance)) { best = i; bestSwitch = sw; bestDistance = d; }
    }
    if (best < 0) { result.status = anyAllowed ? IkStatus::PATH_BLOCKED : IkStatus::NEEDS_SWITCH; return; }
    used[best] = true;
    if (pathIsClear(leg, current, result.all[best].pwm, leg.branch)) {
      result.chosen = result.all[best];
      result.switched = bestSwitch;
      result.status = IkStatus::SOLVED;
      return;
    }
  }
}

const char* ikStatusName(IkStatus status) {
  switch (status) {
    case IkStatus::SOLVED: return "SOLVED";
    case IkStatus::BAD_TARGET: return "BAD_TARGET";
    case IkStatus::START_IMPOSSIBLE: return "START_IMPOSSIBLE";
    case IkStatus::UNREACHABLE: return "UNREACHABLE";
    case IkStatus::OTHER_BRANCH: return "OTHER_BRANCH";
    case IkStatus::PWM_LIMIT: return "PWM_LIMIT";
    case IkStatus::NEEDS_SWITCH: return "NEEDS_SWITCH";
    case IkStatus::PATH_BLOCKED: return "PATH_BLOCKED";
  }
  return "?";
}
