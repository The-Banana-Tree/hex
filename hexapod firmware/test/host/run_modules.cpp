// Lets the test script call the C++ modules directly: one request per line in, one answer per line out.
#include <iostream>
#include <sstream>
#include <stdio.h>
#include <string>
#include "kinematics.h"
#include "safety.h"
#include "motion_controller.h"
#include "command_parser.h"
#include "jog_controller.h"

static LegModel leg;
static SafetyLimits wide() {                 // the model's own ranges, with the firmware's default coupling
  SafetyLimits l;
  for (int m = 0; m < 3; m++) { l.lo[m] = (int)leg.pwmMin[m]; l.hi[m] = (int)leg.pwmMax[m]; }
  l.coupleMin = -300; l.coupleMax = 300; l.kneeFollow = 1;
  return l;
}
static void print(Vec2 p) { printf(" %.17g %.17g", p.x, p.y); }
static void print(Vec3 p) { printf(" %.17g %.17g %.17g", p.x, p.y, p.z); }

int main() {
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    std::string what;
    in >> what;
    if (what == "config") {                  // directions, offsets, branch
      leg = LegModel();
      in >> leg.direction[0] >> leg.direction[1] >> leg.direction[2] >> leg.coxaOffset.x >> leg.coxaOffset.y >> leg.coxaOffset.z >> leg.branch;
      printf("done\n");
    } else if (what == "fk") {
      double p[3]; int b;
      in >> p[0] >> p[1] >> p[2] >> b;
      FkResult r = forwardKinematics(leg, p, b);
      printf("%d %d %.17g %.17g %.17g %.17g", r.ok, r.warnings, r.angle[0], r.angle[1], r.angle[2], r.dAP1);
      print(r.A); print(r.P1); print(r.P0); print(r.flatFoot);
      print(r.M23); print(r.M13); print(r.A3); print(r.P03); print(r.P13); print(r.foot);
      printf("\n");
    } else if (what == "ik") {               // target, current, allow switch
      Vec3 t; double p[3]; int sw;
      in >> t.x >> t.y >> t.z >> p[0] >> p[1] >> p[2] >> sw;
      static IkResult r;
      solveIk(leg, t, p, sw != 0, r);
      printf("%s %d %d", ikStatusName(r.status), r.switched, r.count);
      if (r.status == IkStatus::SOLVED) printf(" %.17g %.17g %.17g %.17g", r.chosen.pwm[0], r.chosen.pwm[1], r.chosen.pwm[2], r.chosen.error);
      else printf(" 0 0 0 0");
      for (int i = 0; i < r.count; i++)
        printf(" %.17g %.17g %.17g %d %d", r.all[i].pwm[0], r.all[i].pwm[1], r.all[i].pwm[2], r.all[i].branch, r.all[i].outside);
      printf("\n");
    } else if (what == "badik") {            // nan / infinity can't be typed into cin
      static IkResult r;
      double p[3] = {1500, 1500, 1500}, zero = 0;
      solveIk(leg, {zero / zero, 0, 0}, p, true, r);
      printf("%s", ikStatusName(r.status));
      solveIk(leg, {0, 1 / zero, 0}, p, true, r);
      printf(" %s\n", ikStatusName(r.status));
    } else if (what == "circle") {
      Vec2 a, b, r = {0, 0}; double r0, r1; int branch;
      in >> a.x >> a.y >> r0 >> b.x >> b.y >> r1 >> branch;
      bool ok = circleIntersection(a, r0, b, r1, branch, r);
      printf("%d %.17g %.17g\n", ok, r.x, r.y);
    } else if (what == "corner") {
      double a, b, c, d = -1;
      in >> a >> b >> c;
      bool ok = corner(a, b, c, d);
      printf("%d %.17g\n", ok, d);
    } else if (what == "wrap") {
      double a;
      in >> a;
      printf("%.17g\n", wrapDeg(a));
    } else if (what == "pwm") {
      int m; double v;
      in >> m >> v;
      printf("%.17g %.17g\n", pwmToAngle(leg, m, v), angleToPwm(leg, m, v));
    } else if (what == "pose") {             // safety of one pose, with lo/hi/coupling
      double p[3]; SafetyLimits l = wide();
      in >> p[0] >> p[1] >> p[2];
      for (int m = 0; m < 3; m++) in >> l.lo[m] >> l.hi[m];
      in >> l.coupleMin >> l.coupleMax >> l.kneeFollow;
      printf("%s\n", safetyName(checkPose(leg, l, p)));
    } else if (what == "badpose") {
      double zero = 0, p[3] = {1500, zero / zero, 1500}, q[3] = {1500, 1 / zero, 1500}, good[3] = {1500, 1500, 1500}, s[3];
      printf("%s %s %s\n", safetyName(checkPose(leg, wide(), p)), safetyName(checkPose(leg, wide(), q)),
             safetyName(checkStep(leg, wide(), good, p, 0.02, s)));
    } else if (what == "step") {             // from, to, dt
      double a[3], b[3], dt, s[3];
      in >> a[0] >> a[1] >> a[2] >> b[0] >> b[1] >> b[2] >> dt;
      printf("%s\n", safetyName(checkStep(leg, wide(), a, b, dt, s)));
    } else if (what == "accel") {
      double a[3], b[3], dt;
      in >> a[0] >> a[1] >> a[2] >> b[0] >> b[1] >> b[2] >> dt;
      printf("%s\n", safetyName(checkAcceleration(wide(), a, b, dt)));
    } else if (what == "configuration") {
      double p[3]; int l, c;
      in >> p[0] >> p[1] >> p[2] >> l >> c;
      printf("%s\n", safetyName(checkConfiguration(leg, p, l, c)));
    } else if (what == "flip") {             // the configuration of a pose
      double p[3]; int l, c;
      in >> p[0] >> p[1] >> p[2];
      configurationOf(leg, forwardKinematics(leg, p, leg.branch), l, c);
      printf("%d %d\n", l, c);
    } else if (what == "branch") {           // a pose of the OTHER branch must not pass as this one: how far is P0 from the line?
      double p[3];
      in >> p[0] >> p[1] >> p[2];
      FkResult f = forwardKinematics(leg, p, leg.branch);
      printf("%.17g\n", (f.P1.x - f.A.x) * (f.P0.y - f.A.y) - (f.P1.y - f.A.y) * (f.P0.x - f.A.x));
    } else if (what == "move") {             // target, duration, start, late: prints every sent sample with its time
      Vec3 t; uint32_t ms; int s[3], lateAt, lateMs;
      in >> t.x >> t.y >> t.z >> ms >> s[0] >> s[1] >> s[2] >> lateAt >> lateMs;
      static MotionController c;
      c = MotionController();
      c.leg = leg;
      uint32_t now = 4294967000u;            // millis() rolls over during this move
      if (!c.startFoot(t, ms, s, wide(), now, 0)) { printf("refused %s\n", c.code()); continue; }
      uint32_t begin = now;
      int us[3], sent = 0, guard = 0;
      while (c.busy() && guard++ < 200000) {
        MotionEvent e = c.update(now, us);
        if (e == MotionEvent::REJECTED) printf("rejected %s %d %d", c.code(), c.badSample(), c.sampleCount());
        if (e == MotionEvent::STARTED) { printf("started %d", c.sampleCount()); begin = now; }
        if (e == MotionEvent::FAULT) printf(" fault %s", c.code());
        if (e == MotionEvent::SEND || e == MotionEvent::DONE) {
          printf(" %u %d %d %d", (unsigned)(now - begin), us[0], us[1], us[2]);
          if (++sent == lateAt) now += lateMs;
        }
        now++;
      }
      printf(" end %s\n", stateName(c.currentState()));
    } else if (what == "faultstart") {       // the controller itself must refuse to start after an emergency stop
      static MotionController c;
      c = MotionController();
      int s[3] = {1500, 1500, 1500};
      c.emergencyStop();
      bool a = c.startFoot({30, 10, -90}, 2000, s, wide(), 0, 0);
      printf("%d %s", a, c.code());
      c.clear();
      printf(" %d\n", c.startFoot({30, 10, -90}, 2000, s, wide(), 0, 0));
    } else if (what == "jogrun" || what == "jogfast") {           // start pose, then (vx vy vz accel ms)...: prints the pose of every 40 ms sample
      static JogController j;
      j = JogController();
      j.leg = leg;
      int s[3], us[3];
      Vec3 v; double a; uint32_t ms, now = 1000;
      uint16_t seq = 0;
      uint32_t slow;                         // loop() comes round once every `slow` ms
      in >> slow >> s[0] >> s[1] >> s[2];
      for (int m = 0; m < 3; m++) us[m] = s[m];
      SafetyLimits l = wide();
      if (what == "jogfast") { l.maxSpeedDegS = 100; l.maxStepUs = 40; l.maxAccelDegS2 = 1000; }
      printf("%d %d %d", us[0], us[1], us[2]);
      while (in >> v.x >> v.y >> v.z >> a >> ms)
        for (uint32_t t = 0; t < ms; t++, now++) {
          if (t % 20 == 0) { j.feed(now, ++seq); j.ask(v, a, us, l, now); }
          if (now % slow) continue;
          JogEvent e = j.update(now, us);
          if (e == JogEvent::FAULT) printf(" fault 0 0");
          // While moving every 40 ms tick counts, also one without a sample: standing still suddenly is a jump in speed.
          if (e == JogEvent::SEND || e == JogEvent::STOPPED) printf(" %d %d %d", us[0], us[1], us[2]);
        }
      printf(" %s\n", j.code());
    } else if (what == "jogfault") {         // the controller itself must refuse to move after a fault
      static JogController j;
      j = JogController();
      int s[3] = {1500, 1380, 1180};
      j.stopNow("EMERGENCY_STOP");
      j.ask({0, 0, 0}, 150, s, wide(), 0);
      j.ask({10, 0, 0}, 150, s, wide(), 0);
      printf("%d", j.busy());
      j.clear();
      j.ask({0, 0, 0}, 150, s, wide(), 0);
      j.ask({10, 0, 0}, 150, s, wide(), 0);
      printf(" %d\n", j.busy());
    } else if (what == "parse") {
      std::string rest = line.size() > 6 ? line.substr(6) : "";
      Command c = parseCommand(rest.c_str());
      printf("%d %d %d %.17g %.17g %.17g %u\n", (int)c.type, c.json, c.leg, c.x, c.y, c.z, (unsigned)c.durationMs);
    } else if (what == "manual") {
      std::string rest = line.size() > 7 ? line.substr(7) : "";
      printf("%d\n", manualCommandMalformed(rest.c_str()));
    } else printf("?\n");
    fflush(stdout);
  }
}
