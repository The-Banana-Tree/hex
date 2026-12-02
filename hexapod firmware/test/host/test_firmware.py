"""
Tests the firmware's C++ on a PC. No ESP32, no servos: nothing is uploaded and nothing can move.

1. The C++ modules are compared with the validated Python simulator (../../../hexapod simulations).
2. The REAL src/main.cpp runs with a pretend clock, serial port and PCA9685 (the .h files in this folder).

It needs a C++ compiler for the PC. Any of these will do: g++ or clang++ on the PATH, or  pip install ziglang
Run (in this folder):   python -m pytest -q test_firmware.py      (needs numpy, matplotlib, pytest)
"""

import math
import os
import random
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
FIRMWARE = Path(os.environ.get("HEX_FIRMWARE", HERE.parent.parent))        # can be pointed at a copy
sys.path.insert(0, os.environ.get("HEX_SIM", str(HERE.parents[2] / "hexapod simulations")))
import matplotlib
matplotlib.use("Agg")
import inverse_kinematics as ik
import run_fk_simulator as sim
import walking_trajectory as wt

MODULES = ["kinematics.cpp", "safety.cpp", "motion_controller.cpp", "command_parser.cpp", "jog_controller.cpp"]
NEUTRAL = (1500, 1500, 1500)
USUAL_LIMITS = "600 2400 600 2100 900 2400 -300 300 1"
VERIFIED = ["-DALLOW_FOOT_HARDWARE=1", "-DCHANNELS_VERIFIED=1", "-DDIRECTIONS_VERIFIED=1", "-DCALIBRATION_VERIFIED=1"]


def compiler():
    for name in ("g++", "clang++"):
        if shutil.which(name):
            return [name]
    try:
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang", "c++"]
    except ImportError:
        pytest.exit("No C++ compiler for the PC found. Install one, for example:  pip install ziglang", 2)


def compile_cpp(sources, output, flags=()):
    return subprocess.run([*compiler(), "-std=c++17", "-O1", *flags, "-I", str(HERE), "-I", str(FIRMWARE / "include"),
                           *map(str, sources), "-o", str(output)], capture_output=True, text=True)


@pytest.fixture(scope="session")
def programs(tmp_path_factory):
    """Compile everything once: the modules, and main.cpp in three variants."""
    folder = tmp_path_factory.mktemp("build")
    src = FIRMWARE / "src"
    full = [src / "main.cpp", *[src / m for m in MODULES], src / "hex_app.cpp", HERE / "run_firmware.cpp"]
    jobs = {"modules": ([*[src / m for m in MODULES], HERE / "run_modules.cpp"], []),
            "manual": ([src / "main.cpp", HERE / "run_firmware.cpp"], []),                      # = leg_limits
            "hex": (full, ["-DHEX_CONTROLLER"]),                                               # = hex_controller
            "unverified": (full, ["-DHEX_CONTROLLER", "-DASSUME_UNVERIFIED=1", "-DALLOW_FOOT_HARDWARE=1"]),
            "live": (full, ["-DHEX_CONTROLLER", *VERIFIED])}                                   # only for the pretend hardware
    result = {}
    for name, (sources, flags) in jobs.items():
        result[name] = folder / (name + ".exe")
        done = compile_cpp(sources, result[name], flags)
        assert done.returncode == 0, done.stderr
    return result


@pytest.fixture(scope="session")
def modules(programs):
    """Ask the C++ modules something: modules(["fk 1500 ...", ...]) gives a list of answers (each a list of words)."""
    def ask(lines):
        out = subprocess.run([str(programs["modules"])], input="\n".join(lines) + "\n", capture_output=True, text=True)
        assert out.returncode == 0
        answers = out.stdout.splitlines()
        assert len(answers) == len(lines)
        return [a.split() for a in answers]
    return ask


def random_pwm(rng):
    return tuple(rng.uniform(low, high) for low, high in ik.pwm_ranges())


def text(values):
    return " ".join(repr(float(v)) for v in values)


def config(directions=(1, -1, -1), offsets=(0, 0, 0), branch=1):
    return "config " + " ".join(map(str, (*directions, *offsets, branch)))


def set_python(monkeypatch, directions, offsets):
    for name, v in zip(("COXA_DIRECTION", "FEMUR_DIRECTION", "KNEE_DIRECTION"), directions):
        monkeypatch.setattr(sim, name, v)
    for name, v in zip("XYZ", offsets):
        monkeypatch.setattr(sim, "COXA_OFFSET_" + name, v)


SETTINGS = [((1, -1, -1), (0, 0, 0)), ((-1, 1, 1), (0, 0, 0)), ((1, -1, -1), (40, -15, 30))]


# ============================================================================= C++ against Python

def python_warnings(r):
    words = " ".join(r["warnings"])
    return sum(bit for bit, word in [(1, "NEAR SINGULARITY"), (2, "POOR"), (4, "CRANK"), (8, "LEG"), (16, "COXA")] if word in words)


@pytest.mark.parametrize("directions, offsets", SETTINGS)
def test_fk_matches_python(modules, monkeypatch, directions, offsets):
    """4000 poses on both branches, possible and impossible: every joint, angle and warning."""
    set_python(monkeypatch, directions, offsets)
    rng = random.Random(1)
    poses = [(random_pwm(rng), rng.choice((1, -1))) for _ in range(4000)]
    answers = modules([config(directions, offsets)] + [f"fk {text(p)} {b}" for p, b in poses])[1:]
    possible = 0
    for (pwm, branch), a in zip(poses, answers):
        r = sim.forward_kinematics_3d(*pwm, branch)
        assert (a[0] == "1") == r["ok"], pwm
        v = [float(x) for x in a[2:]]
        assert v[:4] == pytest.approx([r["coxa_deg"], r["planar"]["femur_deg"], r["planar"]["crank_deg"], r["planar"]["d_ap1"]], abs=1e-9)
        if not r["ok"]:
            continue
        possible += 1
        assert int(a[1]) == python_warnings(r), pwm
        flat, p3 = r["planar"]["points"], r["points"]
        expected = [c for name in ("A", "P1", "P0", "foot") for c in flat[name]]
        expected += [c for name in ("M2", "M1", "A", "P0", "P1", "foot") for c in p3[name]]
        assert v[4:] == pytest.approx(expected, abs=1e-6), pwm
    assert possible > 1000


@pytest.mark.parametrize("branch", [1, -1])
@pytest.mark.parametrize("directions, offsets", SETTINGS)
def test_ik_matches_python(modules, monkeypatch, directions, offsets, branch):
    """Reachable and random targets, random starts, with and without permission to switch: the same status,
    the same choice, and the same complete set of answers."""
    set_python(monkeypatch, directions, offsets)
    rng = random.Random(2)
    jobs = []
    while len(jobs) < 500:
        start = random_pwm(rng)
        if rng.random() < 0.7:
            foot = sim.forward_kinematics_3d(*random_pwm(rng), rng.choice((1, -1)))["points"]["foot"]
            if foot is None:
                continue
            target = tuple(float(v) for v in foot)
        else:
            target = tuple(rng.uniform(-230, 230) for _ in range(3))
        jobs.append((target, start if rng.random() < 0.8 else NEUTRAL, rng.random() < 0.5))
    answers = modules([config(directions, offsets, branch)] + [f"ik {text(t)} {text(s)} {int(sw)}" for t, s, sw in jobs])[1:]
    seen = set()
    for (target, start, switch), a in zip(jobs, answers):
        r = ik.solve(target, start, branch, switch)
        assert a[0] == r["status"].replace(" ", "_"), (target, start)
        seen.add(a[0])
        if r["ok"]:
            assert [float(v) for v in a[3:6]] == pytest.approx(list(r["pwm"]), abs=1e-4)
            assert (a[1] == "1") == r["switched"]
        mine = sorted((int(a[i + 3]), *[float(x) for x in a[i:i + 3]], int(a[i + 4])) for i in range(7, len(a), 5))
        yours = sorted((s["branch"], *s["pwm"], sum(1 << ik.MOTORS.index(m) for m in s["outside"])) for s in r["solutions"])
        assert len(mine) == int(a[2]) == len(yours)
        for m, y in zip(mine, yours):
            assert m == pytest.approx(y, abs=1e-4)
    assert len(seen) >= 4, seen


@pytest.mark.parametrize("branch", [1, -1])
def test_thousands_of_round_trips_in_cpp(modules, branch):
    """Motors -> C++ FK -> C++ IK -> C++ FK. The last FK is also done by Python, as an independent referee."""
    poses = [(600 + (f * 7 + k * 3) % 181 * 10, f, k) for f in range(600, 2101, 25) for k in range(900, 2401, 25)]
    feet = modules([config(branch=branch)] + [f"fk {text(p)} {branch}" for p in poses])[1:]
    jobs = [(p, [float(v) for v in a[-3:]]) for p, a in zip(poses, feet) if a[0] == "1"]
    answers = modules([config(branch=branch)] + [f"ik {text(t)} {text(p)} 0" for p, t in jobs])[1:]
    worst = 0
    for (pwm, target), a in zip(jobs, answers):
        assert a[0] == "SOLVED", pwm
        found = [float(v) for v in a[3:6]]
        for v, (low, high) in zip(found, ik.pwm_ranges()):
            assert low <= v <= high
        worst = max(worst, math.dist(sim.forward_kinematics_3d(*found, branch)["points"]["foot"], target))
    print(f"\nbranch {branch:+d}: {len(jobs)} round trips, worst error {worst:.1e} mm")
    assert len(jobs) > 1500 and worst < 0.001


def test_ik_special_cases(modules):
    ask = lambda t, p=NEUTRAL, sw=0: modules([f"ik {text(t)} {text(p)} {sw}"])[0]
    for target in [(300, 0, 0), (0, 0, -216), (0, 0, 0), (5, 0, 5)]:
        a = ask(target, sw=1)
        assert a[0] == "UNREACHABLE" and a[3:6] == ["0", "0", "0"]             # no command with a refusal
    assert ask((30, 10, -90), (1500, 1700, 2300))[0] == "START_IMPOSSIBLE"     # the unresolved 1700/2300 pose
    assert ask((95, 0, -83), (1500, 1500, 1500))[0] == ik.solve((95, 0, -83))["status"].replace(" ", "_")
    assert modules(["badik"])[0] == ["BAD_TARGET", "BAD_TARGET"]


def test_foot_on_the_coxa_axis_keeps_the_coxa(modules):
    low, high = 1900.0, 1950.0                                                 # find the femur PWM with the foot on the axis
    f = lambda femur: sim.forward_kinematics(femur, 1800, 1)["points"]["foot"][0]
    for _ in range(100):
        mid = (low + high) / 2
        low, high = (mid, high) if f(mid) * f(low) > 0 else (low, mid)
    z = float(sim.forward_kinematics(low, 1800, 1)["points"]["foot"][1])
    a = modules([f"ik 0 0 {z!r} 1234 {low!r} 1800 0"])[0]
    assert a[0] == "SOLVED" and float(a[3]) == pytest.approx(1234)
    assert int(modules([f"fk 1234 {low!r} 1800 1"])[0][1]) & 16


def test_small_tools_match_python(modules):
    rng = random.Random(3)
    for _ in range(300):
        c = (rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(5, 60), rng.uniform(-50, 50), rng.uniform(-50, 50), rng.uniform(5, 60))
        b = rng.choice((1, -1))
        a = modules([f"circle {text(c)} {b}"])[0] if _ < 60 else None
        if a:
            p = sim.circle_intersection(c[:2], c[2], c[3:5], c[5], b)
            assert (a[0] == "1") == (p is not None)
            if p is not None:
                assert [float(v) for v in a[1:]] == pytest.approx(list(p), abs=1e-9)
    cases = [(3, 4, 5), (1, 1, 1), (1, 2, 3), (2, 1, 1), (1, 1, 2.1), (5, 1, 3), (1, 1, 2 + 5e-7)]
    for c, a in zip(cases, modules([f"corner {text(c)}" for c in cases])):
        p = ik.corner(*c)
        assert (a[0] == "1") == (p is not None) and (p is None or float(a[1]) == pytest.approx(p, abs=1e-6))
    angles = [0, 180, -180, 190, -190, 360, 725, -1000.5]
    for angle, a in zip(angles, modules([f"wrap {v}" for v in angles])):
        assert float(a[0]) == pytest.approx(ik.wrap(angle))
    for m in range(3):
        for pwm in (600, 1234.5, 1500, 2400):
            d = ik.directions()[m]
            assert float(modules([f"pwm {m} {pwm}"])[0][0]) == pytest.approx(sim.link_angle(pwm, d))
            assert float(modules([f"pwm {m} 12.5"])[0][1]) == pytest.approx(ik.angle_to_pwm(12.5, d))


def test_dimensions_are_the_simulators(modules):
    header = (FIRMWARE / "include" / "kinematics.h").read_text("utf8")
    for name, value in [("crank", sim.L_CRANK), ("link", sim.L_LINK), ("femur", sim.L_FEMUR), ("lever", sim.L_TIBIA_LEVER), ("tibia", sim.L_TIBIA_FOOT)]:
        assert float(re.search(rf"\b{name} = ([\d.]+)", header).group(1)) == value
    assert "direction[3] = {+1, -1, -1}" in header and ik.directions() == (1, -1, -1)
    assert "coxaOffset = {0, 0, 0}" in header
    assert [(600, 2400), (600, 2100), (900, 2400)] == list(ik.pwm_ranges())
    assert "pwmMin[3] = {600, 600, 900}, pwmMax[3] = {2400, 2100, 2400}" in header


# ============================================================================= safety layer

def pose(modules, pwm, limits=USUAL_LIMITS):
    return modules([f"pose {text(pwm)} {limits}"])[0][0]


@pytest.mark.parametrize("pwm, expected", [
    (NEUTRAL, "OK"), ((599, 1500, 1500), "PWM_LIMIT"), ((2401, 1500, 1500), "PWM_LIMIT"), ((1500, 2101, 2200), "PWM_LIMIT"),
    ((1500, 599, 890), "PWM_LIMIT"), ((1500, 1100, 899), "PWM_LIMIT"), ((1500, 1500, 1801), "COUPLING"), ((1500, 1500, 1199), "COUPLING"),
    ((1500, 1270, 1370), "SINGULAR"),
])
def test_pose_rules(modules, pwm, expected):
    assert pose(modules, pwm) == expected


def test_pose_rules_use_the_active_limits(modules):
    assert pose(modules, NEUTRAL, "600 1499 600 2100 900 2400 -300 300 1") == "PWM_LIMIT"
    assert pose(modules, NEUTRAL, "600 2400 1501 2100 900 2400 -300 300 1") == "PWM_LIMIT"
    assert pose(modules, (1500, 1480, 1400), "600 2400 600 2100 900 2400 -79 300 1") == "COUPLING"
    assert pose(modules, (1500, 1480, 1400), "600 2400 600 2100 900 2400 -300 300 -1") == "OK"
    assert pose(modules, (1500, 1300, 1300), USUAL_LIMITS[:-1] + "-1") == "COUPLING"       # KNEE_FOLLOW counts
    assert pose(modules, (1500, 1700, 2300), "600 2400 600 2100 900 2400 -900 900 1") == "IMPOSSIBLE"
    assert pose(modules, (590, 1500, 1500), "0 3000 0 3000 0 3000 -900 900 1") == "PWM_LIMIT"   # wide active limits can't widen the fixed ones
    assert modules(["badpose"])[0] == ["BAD_PWM", "BAD_PWM", "JUMP"]


def test_every_accepted_pose_is_fine_according_to_python(modules):
    rng = random.Random(4)
    poses = []
    while len(poses) < 3000:
        p = random_pwm(rng)
        poses.append((p[0], p[1], min(2400, max(900, p[1] + rng.uniform(-330, 330)))))
    count = {"OK": 0, "SINGULAR": 0, "IMPOSSIBLE": 0, "COUPLING": 0}
    for p, a in zip(poses, modules([f"pose {text(p)} {USUAL_LIMITS}" for p in poses])):
        r = sim.forward_kinematics_3d(*p, 1)
        expected = "COUPLING" if abs(p[2] - p[1]) > 300 else "IMPOSSIBLE" if not r["ok"] else "SINGULAR" if r["warnings"] else "OK"
        assert a[0] == expected, p
        count[expected] += 1
    assert min(count.values()) > 50, count


def test_step_rules(modules):
    step = lambda change, dt: modules([f"step 1500 1500 1500 {' '.join(str(1500 + c) for c in change)} {dt}"])[0][0]
    assert step((0, 0, 0), 0.02) == "OK"
    assert step((6.6, -6.6, 6.6), 0.02) == "OK"                  # 33 deg/s
    for m in range(3):
        for sign in (1, -1):
            assert step([sign * 6.8 * (i == m) for i in range(3)], 0.02) == "TOO_FAST"
            assert step([sign * 10.1 * (i == m) for i in range(3)], 10) == "JUMP"
            assert modules([f"accel {' '.join(str(4.1 * sign * (i == m)) for i in range(3))} 0 0 0 0.02"])[0][0] == "ACCELERATION"
    assert modules(["accel 3.9 -3.9 3.9 0 0 0 0.02"])[0][0] == "OK"


def test_configuration_rule(modules):
    check = lambda pwm, l, c: modules([f"configuration {text(pwm)} {l} {c}"])[0][0]
    assert check(NEUTRAL, -1, -1) == "OK"
    for l, c in [(1, -1), (-1, 1), (1, 1), (0, 0), (-1, 0)]:
        assert check(NEUTRAL, l, c) == "CONFIGURATION"
    assert check((1500, 1700, 2300), -1, -1) == "IMPOSSIBLE"
    flip = next((1500, 1500, k) for k in range(1500, 1800, 5) if ik.configuration(sim.forward_kinematics(1500, k, 1)["points"])[1] == 0)
    for c in (-1, 0, 1):                                          # near a flip point nothing is accepted
        assert check(flip, -1, c) == "CONFIGURATION"


# ============================================================================= trajectories

def move(modules, target, ms, start=NEUTRAL, late_at=0, late_ms=0):
    """Run one move in the controller. Returns (words, [(time, pwm), ...])."""
    a = modules([config(), f"move {text(target)} {ms} {' '.join(map(str, start))} {late_at} {late_ms}"])[1]
    if a[0] != "started":
        return a, []
    numbers = []
    for word in a[2:]:
        if not word.lstrip("-").isdigit():
            break
        numbers.append(int(word))
    return a, [(numbers[i], tuple(numbers[i + 1:i + 4])) for i in range(0, len(numbers), 4)]


GOOD_MOVES = [((30, 10, -90), 2000), ((80, 20, -100), 4000), ((45, 0, -100), 1990), ((20.6, 0, -83.1), 100), ((45, -25, -110), 20000)]


@pytest.mark.parametrize("target, ms", GOOD_MOVES)
def test_accepted_move_is_smooth_and_on_the_line(modules, target, ms):
    words, samples = move(modules, target, ms)
    assert words[0] == "started", words
    n = math.ceil(ms / 20)
    assert int(words[1]) == len(samples) == n and words[-1] == "IDLE"
    start = sim.forward_kinematics_3d(*NEUTRAL, 1)["points"]["foot"]
    before, configuration = NEUTRAL, ik.configuration(sim.forward_kinematics(1500, 1500, 1)["points"])
    for i, (t, pwm) in enumerate(samples, start=1):
        assert t == pytest.approx(i * ms / n, abs=2)              # evenly in time
        r = sim.forward_kinematics_3d(*pwm, 1)
        s = wt.smooth(i / n)
        wish = [a + s * (b - a) for a, b in zip(start, target)]
        assert math.dist(r["points"]["foot"], wish) < 0.6         # only the rounding to whole us
        exact = ik.solve(wish, before, 1)["pwm"]                  # Python's IK, rounded, gives the same command
        assert all(abs(p - e) <= 0.5001 for p, e in zip(pwm, exact))
        assert max(abs(a - b) for a, b in zip(pwm, before)) <= 10
        assert r["warnings"] == [] and abs(pwm[2] - pwm[1]) <= 300
        assert ik.configuration(r["planar"]["points"]) == configuration
        before = pwm
    assert math.dist(r["points"]["foot"], target) < 0.6


@pytest.mark.parametrize("target, ms, code", [
    ((300, 0, 0), 5000, "UNREACHABLE"), ((80, 20, -100), 500, "ACCELERATION"), ((120, 0, -90), 8000, "COUPLING"),
    ((3, 0, -90), 8000, None), ((20.5, 0, 60), 20000, None), ((-60, 0, -100), 20000, None)])
def test_bad_move_is_rejected_completely(modules, target, ms, code):
    words, samples = move(modules, target, ms)
    assert words[0] == "rejected" and samples == [] and words[-1] == "IDLE"
    if code:
        assert words[1] == code


@pytest.mark.parametrize("ms, code", [(99, "BAD_DURATION"), (20001, "BAD_DURATION"), (0, "BAD_DURATION")])
def test_bad_duration(modules, ms, code):
    assert move(modules, (30, 10, -90), ms)[0] == ["refused", code]


@pytest.mark.parametrize("start, code", [((1500, 1270, 1370), "SINGULAR"), ((1500, 1500, 1900), "COUPLING"), ((500, 1500, 1500), "PWM_LIMIT")])
def test_bad_start(modules, start, code):
    assert move(modules, (30, 10, -90), 2000, start)[0] == ["refused", code]


def test_random_moves_are_either_perfect_or_nothing(modules):
    rng = random.Random(5)
    accepted = rejected = 0
    for _ in range(80):
        target = (rng.uniform(10, 110), rng.uniform(-50, 50), rng.uniform(-150, -50))
        words, samples = move(modules, target, rng.choice((1500, 4000, 9000)))
        if not samples:
            assert words[0] == "rejected"
            rejected += 1
            continue
        accepted += 1
        assert math.dist(sim.forward_kinematics_3d(*samples[-1][1], 1)["points"]["foot"], target) < 0.6
        for (_, a), (_, b) in zip(samples, samples[1:]):
            assert max(abs(x - y) for x, y in zip(a, b)) <= 8     # 33.3 deg/s = 6.7 us, plus rounding
    assert accepted > 10 and rejected > 10


def test_a_jump_in_acceleration_is_rejected(modules):
    """A short move whose speed is fine, but that starts and stops too hard."""
    codes = {move(modules, (20.556 + d, 0, -83.149 - d), ms)[0][1] for d in (0.5, 1, 1.5, 2, 3) for ms in (100, 120, 160, 200)}
    assert "ACCELERATION" in codes


def test_held_up_loop_never_catches_up(modules):
    """60 ms late: the rest of the move shifts. Two samples are never closer together than planned."""
    _, normal = move(modules, (30, 10, -90), 2000)
    _, late = move(modules, (30, 10, -90), 2000, late_at=30, late_ms=60)
    assert [p for _, p in late] == [p for _, p in normal]
    gaps = [b - a for (a, _), (b, _) in zip(late, late[1:])]
    assert min(gaps) >= 19 and max(gaps) >= 60


def test_held_up_too_long_is_a_fault(modules):
    words, samples = move(modules, (30, 10, -90), 2000, late_at=30, late_ms=200)
    assert len(samples) == 30 and words[-4:] == ["fault", "TIMING", "end", "FAULT"]


# ============================================================================= parser

TYPES = ["NOT_MINE", "BAD", "FK", "IK", "FOOT", "STATUS", "DRYRUN_ON", "DRYRUN_OFF", "ARM", "DISARM", "CLEAR", "PING", "HELP", "STOP"]


def parse(modules, line):
    a = modules(["parse " + line])[0]
    return TYPES[int(a[0])], a[1] == "1", int(a[2]), tuple(float(v) for v in a[3:6]), int(a[6])


@pytest.mark.parametrize("line, expected", [
    ("foot 80 20 -100 2000", ("FOOT", False, 1, (80, 20, -100), 2000)), ("  foot\t80.5  -2e1 +3 100 ", ("FOOT", False, 1, (80.5, -20, 3), 100)),
    ("ik 30 10 -90", ("IK", False, 1, (30, 10, -90), 0)),
    ('{"command":"move_foot","leg":1,"x":80,"y":20,"z":-100,"duration_ms":2000}', ("FOOT", True, 1, (80, 20, -100), 2000)),
    ('{ "z" : -100 , "command" : "move_foot", "duration_ms":2000,"leg":7,"y":20,"x":80 } ', ("FOOT", True, 7, (80, 20, -100), 2000)),
    ('{"command":"ik","leg":1,"x":1,"y":2,"z":3}', ("IK", True, 1, (1, 2, 3), 0)),
])
def test_parse_values(modules, line, expected):
    assert parse(modules, line) == expected


@pytest.mark.parametrize("line, kind", [
    ("fk", "FK"), ("status", "STATUS"), ("dryrun", "DRYRUN_ON"), ("dryrun on", "DRYRUN_ON"), ("dryrun off", "DRYRUN_OFF"), ("arm", "ARM"),
    ("disarm", "DISARM"), ("clear", "CLEAR"), ("ping", "PING"), ("help", "HELP"), ('{"command":"stop"}', "STOP"),
    ('{"command":"stop","leg":3}', "STOP"), ('{"command":"ping"}', "PING"), ('{"command":"status"}', "STATUS"), ('{"command":"fk","leg":1}', "FK"),
    ("", "NOT_MINE"), ("p 1700", "NOT_MINE"), ("set 1500 1600 1400", "NOT_MINE"), ("n", "NOT_MINE"), ("footer", "NOT_MINE"),
])
def test_parse_kind(modules, line, kind):
    assert parse(modules, line)[0] == kind


@pytest.mark.parametrize("line", [
    "foot", "foot 80 20 -100", "foot 80 20 -100 2000 5", "foot a 20 -100 2000", "foot 80 20 -100 2000ms", "foot nan 0 0 2000", "foot inf 0 0 2000",
    "foot 0x10 0 0 2000", "foot 80,5 0 0 2000", "foot 1e3000 0 0 100", "foot 1001 0 0 2000", "foot 0 -1000.1 0 2000", "foot 0 0 0 -5", "foot 0 0 0 1.5",
    "foot 0 0 0 99999999999", "foot 1-2 0 0 100", "foot - 0 0 100", "foot . 0 0 100", "ik 1 2", "ik 1 2 3 4", "ik x 2 3", "dryrun maybe", "dryrun on off",
    "fk 1", "arm now", "foot " + "1" * 170,
    "{", "{}", '{"command":"move_foot"}', '{"command":"fly"}', '{"command":move_foot}', '{"command":"stop"', '{"command":"stop"} x', '{"command":"stop",}',
    '{"command":"move_foot","leg":1,"x":80,"y":20,"z":-100}', '{"command":"move_foot","x":80,"y":20,"z":-100,"duration_ms":2000}',
    '{"command":"move_foot","leg":1,"x":80,"x":81,"y":20,"z":-100,"duration_ms":2000}', '{"command":"move_foot","leg":1,"x":"80","y":20,"z":-100,"duration_ms":2000}',
    '{"command":"move_foot","leg":-1,"x":80,"y":20,"z":-100,"duration_ms":2000}', '{"command":"move_foot","leg":1,"x":null,"y":20,"z":-100,"duration_ms":2000}',
    '{"command":"move_foot","leg":1,"x":80,"y":20,"z":-100,"duration_ms":2000,"speed":3}', '{"command":"ik","leg":1,"x":1,"y":2,"z":[3]}',
    '{"command":"ping","leg":1}', '{"command":"pi\\u006eg"}', '{"a_very_long_key_that_does_not_fit":1}', '{"command":"' + "a" * 60 + '"}',
])
def test_parse_refuses(modules, line):
    assert parse(modules, line)[0] == "BAD"


def test_parser_survives_rubbish(modules):
    """10000 random lines. Nothing may crash, and only complete, sensible commands may come out."""
    rng = random.Random(6)
    parts = ["foot", "ik", "{", "}", '"command"', ":", ",", '"move_foot"', '"x"', "80", "-", "1e9", "nan", " ", '"', "\\", "leg", '"leg"', "\t", "é"]
    lines = ["".join(rng.choice(parts) + rng.choice(("", " ")) for _ in range(rng.randrange(0, 40))) for _ in range(10000)]
    for line, a in zip(lines, modules(["parse " + x for x in lines])):
        if TYPES[int(a[0])] in ("FOOT", "IK"):
            assert all(abs(float(v)) <= 1000 for v in a[3:6]), line


@pytest.mark.parametrize("line, bad", [
    ("p 1700", 0), ("p abc", 1), ("p", 1), ("p 17x", 1), ("p -5", 1), ("set 1500 1600 1400", 0), ("set - 1600 -", 0), ("set 1 2", 1), ("set a 1 2", 1),
    ("set 1 2 3 4", 1), ("couple -400 300", 0), ("couple a 3", 1), ("couple 3", 1), ("+", 0), ("-", 0), ("+5", 0), ("-12", 0), ("+x", 1), ("+ 5", 1),
    ("on", 0), ("n", 0), ("coxa", 0), ("lo", 0), ("", 0)])
def test_malformed_manual_commands(modules, line, bad):
    assert modules(["manual " + line])[0] == [str(bad)]


# ============================================================================= the real main.cpp, with pretend hardware

class Session:
    """Runs a list of steps (see run_firmware.cpp) and keeps everything that was printed."""

    def __init__(self, program, steps, start_ms=0):
        out = subprocess.run([str(program)], input="\n".join(steps) + "\n", capture_output=True, text=True,
                             env={**os.environ, "START_MS": str(start_ms)})
        assert out.returncode == 0
        self.lines = out.stdout.splitlines()
        self.text = out.stdout

    def writes(self):
        """Every command to the PCA9685: (ms, channel, ticks). ticks 4096 = off."""
        return [tuple(int(v) for v in line.split()[1:4]) for line in self.lines if line.startswith("@")]

    def after(self, step, nth=1):
        """What was printed by the nth time this step ran (nth=0: the last time)."""
        ends = [i for i, line in enumerate(self.lines) if line.startswith("# ")]
        hits = [k for k, i in enumerate(ends) if re.fullmatch(re.escape("# " + step) + r" at \d+", self.lines[i])]
        k = hits[nth - 1]
        return "\n".join(self.lines[ends[k - 1] + 1 if k else 0:ends[k]])


def moved(session):
    """Commands that really switch a servo on or move it (not the 'off' commands)."""
    return [w for w in session.writes() if w[2] != 4096]


LIVE = ["T dryrun off", "T on"]                                  # 'on' needs about 900 ms of pretend time
MANUAL_SCRIPT = ["T on", "R 50", "T 1", "T +", "R 100", "T -5", "R 300", "T p 1700", "R 900", "T coxa", "T p 600", "R 3000", "T set 1500 1600 1500",
                 "R 4000", "T set - 1450 -", "R 1000", "T lo", "T 2", "T hi", "T p 2000", "R 2000", "T mark", "T rec", "T n", "R 3000", "T reset",
                 "T link", "T 1", "T p 1600", "R 1000", "T link", "T couple -100 100", "T p 1800", "R 900", "T couple -400 400", "T p 9999", "R 5000",
                 "T s", "T bogus", "T x", "T p 1500", "T on", "R 100", "T n", "R 3000", "T e", "T on", "T stop"]


def test_manual_control_is_the_same_in_both_builds(programs):
    """The same manual session in leg_limits and in hex_controller: identical PWM commands at identical times,
    and the same texts. (After 'dryrun off', which is new.)"""
    a = Session(programs["manual"], ["T s"] + MANUAL_SCRIPT)
    b = Session(programs["hex"], ["T dryrun off"] + MANUAL_SCRIPT)
    assert a.writes() == b.writes() and len(moved(a)) > 250
    strip = lambda s: [line for line in s.lines if line.startswith("# ") is False]
    tail = lambda s: strip(s)[strip(s).index(next(x for x in strip(s) if "Energising at neutral" in x)):]
    assert tail(a) == tail(b)


def test_nothing_is_switched_on_by_itself(programs):
    for name in ("manual", "hex", "live"):
        s = Session(programs[name], ["R 5000"])
        assert moved(s) == []


def test_dry_run_never_touches_a_motor(programs):
    for name in ("hex", "live"):
        s = Session(programs[name], ["T foot 30 10 -90 2000", "R 3000", "T foot 80 20 -100 4000", "R 5000", "T on", "R 1000", "T arm",
                                     "T p 1600", "T n", "T set 1500 1600 1500", "T fk", "R 1000"])
        assert moved(s) == []
        assert s.text.count("ok DONE") == 2 and "error DRY_RUN" in s.after("T on")
        foot = [float(v) for v in re.search(r"foot (\S+) (\S+) (\S+) mm", s.after("T fk")).groups()]
        assert math.dist(foot, (80, 20, -100)) < 0.6


def test_milestone_command(programs):
    """The example from the task, in dry-run. (Accepted by the maths. NOT verified as mechanically safe.)"""
    s = Session(programs["hex"], ["T foot 80 20 -100 4000", "R 5000", "T status"])
    assert "ok STARTED: 200 samples checked, 4000 ms, dry-run" in s.text and "ok DONE: dry-run" in s.text
    assert "state IDLE, fault NONE, DRY-RUN, outputs OFF" in s.after("T status")


def test_diagnostics(programs):
    s = Session(programs["hex"], ["T fk", "T ik 30 10 -90", "T ik 300 0 0", "T status", "T help", "T h", "T ping", "T foot 1 2", "T ik 120 0 -90"])
    assert "foot 20.557 0.000 -83.149 mm" in s.after("T fk") and "not measured" in s.after("T fk")
    assert "pwm 1684.349 1485.751 1392.284" in s.after("T ik 30 10 -90") and "not moved" in s.after("T ik 30 10 -90")
    assert "error UNREACHABLE" in s.after("T ik 300 0 0")
    assert "foot hardware compiled out" in s.after("T status")
    assert "foot <x> <y> <z> <ms>" in s.after("T help") and "EMERGENCY STOP" in s.after("T h")
    assert "ok PONG" in s.after("T ping") and "error MALFORMED" in s.after("T foot 1 2")
    assert moved(s) == []


def test_default_build_can_never_move_by_foot(programs):
    s = Session(programs["hex"], LIVE + ["T arm", "T foot 30 10 -90 2000", "R 3000"])
    assert "COMPILED_OUT" in s.after("T arm") and "error NOT_ARMED" in s.after("T foot 30 10 -90 2000")
    assert all(ticks == 307 for _, _, ticks in moved(s))         # only the 1500 us of 'on'


@pytest.mark.parametrize("missing", range(1, 4))
def test_hardware_foot_motion_does_not_compile_unverified(tmp_path, missing):
    flags = [f for i, f in enumerate(VERIFIED) if i != missing]
    done = compile_cpp([FIRMWARE / "src" / "hex_app.cpp"], tmp_path / "x.o", ["-c", "-DHEX_CONTROLLER", *flags])
    assert done.returncode != 0 and "Verify them on the real leg first" in done.stderr


def test_platformio_flags_are_all_off():
    ini = (FIRMWARE / "platformio.ini").read_text("utf8")
    ini = ini.split("[env:hex_unverified]")[0]                          # that build is unlocked on purpose, this one never
    for flag in ("ALLOW_FOOT_HARDWARE", "CHANNELS_VERIFIED", "DIRECTIONS_VERIFIED", "CALIBRATION_VERIFIED"):
        assert re.findall(rf"-D{flag}=(\d)", ini) == ["0"]
    assert "default_envs = leg_limits" in ini


# ---- foot motion on the pretend hardware ("live" build, only exists in this test)

def test_live_move_sends_what_was_planned(programs, modules):
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 2000", "R 3000", "T fk"])
    _, samples = move(modules, (30, 10, -90), 2000)
    sent = moved(s)[3:]                                          # without the three of 'on'
    assert len(sent) == 300
    for i, (_, pwm) in enumerate(samples):
        for (ms, ch, ticks), us, channel in zip(sent[3 * i:3 * i + 3], pwm, (0, 2, 1)):       # main.cpp's channels
            assert ch == channel and ticks == math.floor(us / 4.88 + 0.5)
    times = [ms for ms, ch, _ in sent if ch == 0]
    assert all(19 <= b - a <= 21 for a, b in zip(times, times[1:]))
    assert "commanded" in s.after("T fk")


def test_one_arm_is_one_move(programs):
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 2000", "R 3000", "T foot 35 10 -90 2000", "R 3000"])
    assert "NOT_ARMED" in s.after("T foot 35 10 -90 2000")
    s = Session(programs["live"], LIVE + ["T foot 30 10 -90 2000", "R 3000"])
    assert "NOT_ARMED" in s.text
    s = Session(programs["live"], LIVE + ["T arm", "T disarm", "T foot 30 10 -90 2000"])
    assert "NOT_ARMED" in s.text
    s = Session(programs["live"], LIVE + ["T arm", "T foot 300 0 0 2000", "R 100", "T foot 30 10 -90 2000"])       # rejected: disarmed too
    assert "error UNREACHABLE" in s.text and "NOT_ARMED" in s.text
    assert len(moved(s)) == 3


def test_arm_needs_everything(programs):
    assert "DRY_RUN" in Session(programs["live"], ["T arm"]).after("T arm")
    assert "OUTPUTS_OFF" in Session(programs["live"], ["T dryrun off", "T arm"]).after("T arm")
    assert "NOT_IDLE" in Session(programs["live"], LIVE + ["T x", "T on", "T arm"]).after("T arm")          # e-stop not cleared
    s = Session(programs["live"], LIVE + ["T arm", "T dryrun"])
    assert "OUTPUTS_ON" in s.after("T dryrun")


def test_live_start_is_the_manually_commanded_pose(programs):
    s = Session(programs["live"], LIVE + ["T set 1600 1520 1450", "R 1000", "T arm", "T fk", "T foot 40 10 -100 4000", "R 5000"])
    r = sim.forward_kinematics_3d(1600, 1520, 1450, 1)["points"]["foot"]
    assert [float(v) for v in re.search(r"foot (\S+) (\S+) (\S+) mm", s.after("T fk")).groups()] == pytest.approx(list(r), abs=1e-3)
    per_channel = {ch: [t for _, c, t in moved(s) if c == ch] for ch in (0, 1, 2)}
    assert "ok DONE" in s.text
    assert all(abs(a - b) <= 3 for t in per_channel.values() for a, b in zip(t, t[1:]))      # ticks: no jump anywhere


def test_foot_waits_for_a_manual_move(programs):
    s = Session(programs["live"], LIVE + ["T arm", "T set 1700 1500 1500", "R 60", "T foot 30 10 -90 2000"])
    assert "error BUSY" in s.after("T foot 30 10 -90 2000")


def test_recorded_limits_and_coupling_apply_to_foot_moves(programs):
    s = Session(programs["live"], LIVE + ["T 0", "T hi", "T arm", "T foot 30 10 -90 2000", "R 500"])        # coxa may not go above 1500
    assert "error PWM_LIMIT" in s.text and len(moved(s)) == 3
    s = Session(programs["hex"], ["T couple -50 50", "T foot 30 10 -90 2000", "R 500"])
    assert "error COUPLING" in s.text


@pytest.mark.parametrize("command", ["p 1600", "set 1500 1600 1500", "n", "+", "on", "link", "couple -400 400", "reset", "lo", "1", "dryrun", "dryrun off",
                                     "foot 40 0 -100 2000", "clear"])
def test_other_commands_wait_during_a_foot_move(programs, command):
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 2000", "R 800", "T " + command, "R 2500"])
    assert "BUSY" in s.after("T " + command, 0) and "ok DONE" in s.text and len(moved(s)) == 303


@pytest.mark.parametrize("command", ["s", "h", "rec", "status", "fk", "ik 30 0 -90", "ping", "help", "nonsense"])
def test_looking_is_allowed_during_a_foot_move(programs, command):
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 2000", "R 800", "T " + command, "R 2500"])
    assert "ok DONE" in s.text and len(moved(s)) == 303


# ---- emergency stop

STOPS = [["T x"], ["T stop"], ["T e"], ["T X"], ['T {"command":"stop"}'], ["B 1", "R 1", "B 0"]]


@pytest.mark.parametrize("stop", STOPS, ids=lambda s: s[0])
@pytest.mark.parametrize("wait", [1, 40, 99, 101, 130, 1000, 2050])
def test_emergency_stop_at_any_moment(programs, stop, wait):
    """While planning, just started, in the middle, almost done: off within 1 ms, and it stays off."""
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 2000", f"R {wait}", *stop, "R 3000", "T foot 30 10 -90 2000", "T arm", "R 500", "T status"])
    w = s.writes()
    off = [i for i, x in enumerate(w) if x[2] == 4096 and i >= 6]        # 3 'off' at start-up and 3 of 'on' come first
    assert {w[i][1] for i in off[:3]} == {0, 1, 2}
    assert w[off[0]:] == w[off[0]:off[0] + 3]                             # nothing at all after the three offs
    began = int(re.search(r"# T foot 30 10 -90 2000 at (\d+)", s.text).group(1))
    assert w[off[0]][0] - (began + wait) <= 1
    assert "FAULT" in s.after("T foot 30 10 -90 2000", 2)
    assert "state FAULT, fault EMERGENCY_STOP, LIVE, outputs OFF, armed no" in s.after("T status")


def test_emergency_stop_in_dry_run(programs):
    for stop in STOPS:
        s = Session(programs["hex"], ["T foot 30 10 -90 2000", "R 500", *stop, "R 3000", "T foot 30 10 -90 2000", "T clear", "T foot 30 10 -90 2000", "R 3000"])
        assert "error FAULT" in s.after("T foot 30 10 -90 2000", 2)
        assert s.text.count("ok DONE") == 1 and moved(s) == []


def test_stop_and_restart(programs):
    """After stop, clear, on and arm, the next move starts from where the motors were, without a jump."""
    s = Session(programs["live"], LIVE + ["T arm", "T foot 60 15 -100 4000", "R 2500", "T x", "T clear", "T on", "T arm", "T foot 30 10 -90 4000", "R 6000"])
    assert "ok DONE" in s.text
    for ch in range(3):
        t = [x for _, c, x in moved(s) if c == ch]
        assert all(abs(a - b) <= 2 for a, b in zip(t, t[1:]))


@pytest.mark.parametrize("how", ["serial", "button"])
def test_emergency_stop_works_while_switching_on(programs, how):
    """'on' takes 900 ms. In hex_controller the stop must work during that time."""
    if how == "serial":
        s = Session(programs["hex"], ["T dryrun off", "C 450 x", "T on", "R 500"])
    else:
        s = Session(programs["hex"], ["T dryrun off", "B 1", "T on", "B 0", "R 500"])
        # the button was already down: pressed before 'on' arrived, so loop() stopped first and 'on' stops again
    on = [w for w in moved(s)]
    last_off = [w for w in s.writes() if w[2] == 4096][-1]
    assert 1 <= len(on) <= 2 and s.writes()[-1] == last_off
    assert last_off[0] - on[0][0] <= 452


def test_i2c_failure_stops_and_is_reported(programs):
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 2000", "R 1500", "I 1", "R 100", "I 0", "R 2000", "T status"])
    assert "CUT THE SERVO POWER BY HAND" in s.text and "error OUTPUT_FAILED" in s.text
    broken = next(i for i, line in enumerate(s.lines) if "FAILED" in line and line.startswith("@"))
    assert all(line.split()[3] == "4096" for line in s.lines[broken + 1:] if line.startswith("@"))      # nothing but 'off'
    assert "fault EMERGENCY_STOP" in s.after("T status") and "outputs OFF" in s.after("T status")


# ---- communication

MOVE_JSON = 'T {"command":"move_foot","leg":1,"x":30,"y":10,"z":-90,"duration_ms":4000}'


def test_json_move_without_pings_times_out_and_holds(programs):
    s = Session(programs["live"], LIVE + ["T arm", MOVE_JSON, "R 6000", "T status", MOVE_JSON])
    assert '{"ok":false,"code":"COMM_TIMEOUT"' in s.text and '"code":"DONE"' not in s.text
    began = int(re.search(r"duration_ms\":4000} at (\d+)", s.text).group(1))
    assert began + 900 <= moved(s)[-1][0] <= began + 1001
    assert s.writes()[-1][2] != 4096                              # holding, not limp: limp could drop the leg
    assert "outputs ON, armed no" in s.after("T status")
    assert '"code":"FAULT"' in s.after(MOVE_JSON, 2)


@pytest.mark.parametrize("message", ['T {"command":"ping"}', "T ping", "T status"])
def test_json_move_with_pings_finishes(programs, message):
    s = Session(programs["live"], LIVE + ["T arm", MOVE_JSON] + ["R 800", message] * 7)
    assert '"code":"DONE"' in s.text and "TIMEOUT" not in s.text


@pytest.mark.parametrize("message", ["T foot 1", 'T {"command":"pin', "T nonsense", "T s"])
def test_rubbish_does_not_count_as_a_ping(programs, message):
    s = Session(programs["hex"], [MOVE_JSON] + ["R 800", message] * 7)
    assert "COMM_TIMEOUT" in s.text


def test_json_answers_are_json(programs):
    import json
    s = Session(programs["hex"], [MOVE_JSON] + ["R 800", 'T {"command":"ping"}'] * 7 + [
        'T {"command":"fk","leg":1}', 'T {"command":"ik","leg":1,"x":300,"y":0,"z":0}', 'T {"command":"status"}', 'T {"command":"move_foot","leg":2,"x":30,"y":10,"z":-90,"duration_ms":4000}',
        'T {"command":"oops"}', 'T {"command":"stop"}'])
    codes = [json.loads(line)["code"] for line in s.lines if line.startswith("{")]
    for code in ("PLANNING", "STARTED", "DONE", "PONG", "FK", "UNREACHABLE", "STATUS", "NO_SUCH_LEG", "MALFORMED", "STOPPED"):
        assert code in codes


def test_a_line_that_is_too_long_is_ignored_completely(programs):
    long = "T p 1600" + " " * 200 + "9"
    s = Session(programs["hex"], LIVE + [long, "R 1000", "T p 1510", "R 200"])
    assert "line too long" in s.text and {t for _, _, t in moved(s)} <= {307, 309}


def test_half_a_line_is_forgotten(programs):
    s = Session(programs["hex"], ["H foot 30 10", "R 6000", "T fk"])
    assert "ok FK" in s.after("T fk")
    s = Session(programs["hex"], ["H f", "R 1000", "T k"])           # a slow typist is fine
    assert "ok FK" in s.text


@pytest.mark.parametrize("line", ["p abc", "p", "set 1500 x 1500", "set 1 2", "+x", "couple a b", "p 1600 1700"])
def test_malformed_manual_commands_do_not_move(programs, line):
    s = Session(programs["hex"], LIVE + ["T " + line, "R 3000"])
    assert len(moved(s)) == 3 and "error MALFORMED" in s.after("T " + line)


def test_works_across_the_millis_rollover(programs):
    """millis() starts again at 0 after 49 days. Start just before that."""
    steps = LIVE + ["T arm", "T foot 30 10 -90 4000", "R 6000"]
    a, b = Session(programs["live"], steps), Session(programs["live"], steps, start_ms=2**32 - 3000)
    assert [w[1:] for w in a.writes()] == [w[1:] for w in b.writes()] and "ok DONE" in b.text


def test_jumping_clock_stops_the_move(programs):
    s = Session(programs["live"], LIVE + ["T arm", "T foot 30 10 -90 4000", "R 2000", "J 500", "R 3000"])
    assert "error TIMING" in s.text and "ok DONE" not in s.text


# ============================================================================= gaps found by breaking the code on purpose

def test_the_same_answer_is_not_listed_twice(modules):
    """Crank and push-rod exactly in one line: both crank answers are the same pose. Python lists it once, so must C++."""
    checked = 0
    for degrees in range(-40, 41, 5):
        p0 = sim.point_on_circle(sim.M1, sim.L_CRANK + sim.L_LINK, degrees)
        p1 = sim.circle_intersection(sim.M2, sim.L_FEMUR, p0, sim.L_TIBIA_LEVER, 1)
        if p1 is None:
            continue
        foot = p1 + sim.L_TIBIA_FOOT * (p1 - p0) / sim.L_TIBIA_LEVER
        # Pull the stretch in by a hair's breadth less than the rounding, so both libraries see a triangle.
        target = (float(foot[0]), 0.0, float(foot[1]))
        a = modules([f"ik {text(target)} 1500 1500 1500 1"])[0]
        answers = [tuple(float(x) for x in a[i:i + 4]) for i in range(7, len(a), 5)]
        for i, s in enumerate(answers):
            for other in answers[i + 1:]:
                assert s[3] != other[3] or max(abs(x - y) for x, y in zip(s[:3], other[:3])) > 1e-6
        checked += len(answers) > 0
    assert checked > 0


def test_the_controller_itself_refuses_after_an_emergency_stop(modules):
    assert modules(["faultstart"])[0] == ["0", "FAULT", "1"]


def test_a_move_that_needs_a_switch_says_so(modules):
    """IK is never given permission to switch. (safety would catch it as well, as CONFIGURATION.)"""
    codes = set()
    for x in range(20, 100, 4):
        for z in range(-140, -50, 6):
            words, samples = move(modules, (x, 0, z), 20000)
            if words[0] == "rejected":
                codes.add(words[1])
    assert "NEEDS_SWITCH" in codes and "CONFIGURATION" not in codes, codes


def test_after_a_reset_nothing_is_armed(programs):
    for name in ("hex", "live"):
        s = Session(programs[name], ["T status"])
        assert "state IDLE, fault NONE, DRY-RUN, outputs OFF, armed no, pwm 1500 1500 1500" in s.after("T status")


def test_timing_reports_the_slowest_step_and_starts_again(programs):
    """The pretend micros() advances 7 us per call, so every step takes 7 us. It moves nothing and works during a foot move."""
    s = Session(programs["hex"], ["T timing", "T timing", "T foot 30 10 -90 2000", "T timing", "R 8000"])
    # setup() has no foot step before the first command
    assert "ok TIMING: slowest foot control step 0 us" in s.after("T timing")
    assert "ok TIMING: slowest foot control step 7 us" in s.after("T timing", 2)
    assert "ok TIMING: slowest foot control step 7 us" in s.after("T timing", 3)
    assert "DONE" in s.after("R 8000") and not moved(s)


def test_startup_does_not_ask_to_type_on_while_that_is_locked(programs):
    question = "Put the leg near its neutral pose, then type 'on'."
    assert question not in Session(programs["hex"], ["T s"]).text
    assert question in Session(programs["manual"], ["T s"]).text


def test_fast_and_slow(programs):
    """Slow after a reset. Fast: at most 20 us per 20 ms, slow: 10 us per 30 ms. Both stop at the limits and the coupling."""
    def steps(mode):
        s = Session(programs["hex"], LIVE + mode + ["T coxa", "T p 1800", "R 2000", "T p 9999", "R 4000", "T femur", "T p 1900", "R 100"])
        w = [x for x in s.writes() if x[1] == 0 and 0 < x[2] < 4096][1:]
        assert "REFUSED" in s.after("T p 1900") and max(x[2] for x in w) <= 2400 / 4.88 + 1
        return min(b[0] - a[0] for a, b in zip(w, w[1:])), max(b[2] - a[2] for a, b in zip(w, w[1:]))
    assert steps([])[0] == steps(["T fast", "T slow"])[0] == 30
    assert steps(["T fast"])[0] == 20
    assert steps([])[1] <= 3 and 4 <= steps(["T fast"])[1] <= 5


def test_fast_does_not_unlock_anything_and_estop_still_works(programs):
    s = Session(programs["hex"], ["T fast", "T on", "R 500", "T p 1800", "R 500"])
    assert not moved(s)
    s = Session(programs["hex"], LIVE + ["T fast", "T coxa", "T p 2000", "R 100", "T x", "R 2000"])
    off = [i for i, w in enumerate(s.writes()) if w[2] == 4096][-1]
    assert off == len(s.writes()) - 1 and "EMERGENCY STOP" in s.after("T x")


# ============================================================================= keyboard control (jog)

def crc16(t):
    crc = 0xFFFF
    for byte in t.encode():
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class Keys:
    """Builds the steps of a Session: a key held down is a jog line every 50 ms."""

    def __init__(self, start=()):
        self.steps, self.seq = list(start), 0

    def line(self, v=(0, 0, 0), accel=150):
        self.seq += 1
        t = "jog %d %d %d %d %d" % (self.seq, *(round(c * 10) for c in v), accel)
        return f"{t} {crc16(t):04x}"

    def hold(self, ms, v=(0, 0, 0), accel=150):
        for _ in range(ms // 50):
            self.steps += ["T " + self.line(v, accel), "R 50"]
        return self

    def home(self):
        self.hold(100)
        self.seq += 1
        t = f"home {self.seq}"
        self.steps.append(f"T {t} {crc16(t):04x}")
        return self.hold(6000)

    def add(self, *steps):
        self.steps += steps
        return self

    def run(self, program, start_ms=0):
        return Session(program, self.steps, start_ms)


def telemetry(session):
    result = []
    for line in session.lines:
        if line.startswith("tel "):
            body, _, crc = line.rpartition(" ")
            assert crc == f"{crc16(body):04x}" and len(line) < 127       # it has to fit in the ESP32's send buffer
            result.append(body.split())
    return result


def foot_of(t):
    return tuple(float(x) for x in t[3:6])


JOG_LIVE = LIVE + ["T set 1500 1380 1180", "R 4000", "T arm"]


def live_poses(session):
    """Every complete pose that was sent to the pretend motors: (ms, [coxa, femur, knee] in us)."""
    w = [x for x in moved(session)]
    ticks = {0: 0, 2: 1, 1: 2}                                           # main.cpp: ch0 coxa, ch2 femur, ch1 knee
    pose, result = [None] * 3, []
    for ms, ch, t in w:
        pose[ticks[ch]] = t * 4.88
        if ch == 1 and None not in pose:
            result.append((ms, list(pose)))
    return result


def test_jog_home_and_every_direction(programs):
    for axis in range(3):
        for sign in (1, -1):
            v = [0, 0, 0]
            v[axis] = 10 * sign
            k = Keys().home()
            a = telemetry(k.run(programs["hex"]))[-1]
            assert foot_of(a) == pytest.approx((57.4, 0, -86.9), abs=0.3)
            b = telemetry(k.hold(500, v).hold(500).run(programs["hex"]))[-1]
            change = [q - p for p, q in zip(foot_of(a), foot_of(b))]
            assert 3 < sign * change[axis] < 6 and all(abs(c) < 0.3 for i, c in enumerate(change) if i != axis)
            assert b[1] == "STOPPED"


def test_jog_diagonal_is_a_straight_line(programs):
    s = Keys().home().hold(600, (7, 7, 7)).hold(400).run(programs["hex"])
    t = [foot_of(x) for x in telemetry(s)]
    x, y, z = (b - a for a, b in zip(t[-14], t[-1]))
    assert min(x, y, z) > 2 and max(x, y, z) - min(x, y, z) < 0.4


def test_jog_stops_soon_after_release(programs):
    for speed, accel in ((10, 150), (30, 150), (30, 400)):
        s = Keys(JOG_LIVE).hold(100).hold(500, (0, 0, speed), accel).add("T ping").hold(1000).run(programs["live"])
        end = int(next(line for line in s.lines if line.startswith("# T ping")).split()[-1])
        last = live_poses(s)[-1][0]
        assert last <= end + 50 + 40 + 1000 * speed / accel + 45


@pytest.mark.parametrize("seed", range(6))
def test_jog_random_keys_never_break_a_rule(programs, modules, seed):
    """The main test: random keys, speeds and accelerations, and everything that reaches the motors is checked."""
    rng = random.Random(seed)
    k = Keys(JOG_LIVE).hold(100)
    for _ in range(60):
        v = [rng.choice((-1, 0, 0, 1)) for _ in range(3)]
        n = math.sqrt(sum(c * c for c in v)) or 1
        speed = rng.uniform(2, 30)
        k.hold(rng.choice((50, 100, 300, 700)), [c / n * speed for c in v], rng.choice((150, 250, 400)))
        if rng.random() < 0.4:
            k.hold(200)
    s = k.hold(1000).run(programs["live"])
    assert "fault" not in s.text.lower().split("energising")[1].replace("fault none", "")
    poses = [p for p in live_poses(s)]
    start = next(i for i, (_, p) in enumerate(poses) if abs(p[2] - 1180) < 6 and abs(p[1] - 1380) < 6)
    poses = poses[start:]
    assert len(poses) > 60
    for (ta, a), (tb, b) in zip(poses, poses[1:]):
        assert tb - ta >= 40
        assert max(abs(p - q) for p, q in zip(a, b)) <= 10 + 2 * 4.88                   # at most 10 us, and the PCA9685's rounding
    rows = [[float(x) for x in t[9:12]] for t in telemetry(s) if t[9:12] != ["1500", "1500", "1500"]]
    answers = modules([f"pose {text(p)} {USUAL_LIMITS}" for p in rows])
    assert {a[0] for a in answers} == {"OK"}                                           # never outside a limit


def test_jog_matches_python_kinematics(programs):
    s = Keys().home().hold(800, (6, 6, 5)).hold(400).run(programs["hex"])
    for t in telemetry(s)[2:]:
        pwm = [int(x) for x in t[9:12]]
        foot = sim.forward_kinematics_3d(*pwm, 1)["points"]["foot"]
        assert foot_of(t) == pytest.approx([float(c) for c in foot], abs=0.051)


def test_jog_follows_the_velocity_profile(programs):
    """0.6 s at 10 mm/s with 150 mm/s^2. A ramp of 40 ms samples: 6, 10, 10 ... mm/s, and 4, 0 at the end."""
    s = Keys(JOG_LIVE).hold(100).hold(800, (10, 0, 0)).hold(600).run(programs["live"])
    xs = [float(sim.forward_kinematics_3d(*[int(x) for x in t[9:12]], 1)["points"]["foot"][0]) for t in telemetry(s)]
    speeds = [(b - a) / 0.1 for a, b in zip(xs, xs[1:])]
    assert max(speeds) < 14 and 6 < xs[-1] - xs[0] < 9.5 and all(v > -1 for v in speeds[-22:])


@pytest.mark.parametrize("v", [(20, 0, 0), (-20, 0, 0), (0, 20, 0), (0, -20, 0), (0, 0, 20), (0, 0, -20), (14, 0, 14), (-14, 0, -14)])
def test_jog_at_the_edge_it_stops_and_can_come_back(programs, v):
    k = Keys().home().hold(9000, v)
    edge = telemetry(k.run(programs["hex"]))[-1]
    assert edge[1] == "STOPPED" and edge[2] != "OK"
    after = telemetry(k.hold(200).hold(600, [-c / 2 for c in v]).hold(400).run(programs["hex"]))[-1]
    assert math.dist(foot_of(edge), foot_of(after)) > 1


def test_jog_does_not_shiver_at_the_edge(programs):
    s = Keys().home().hold(12000, (20, 0, 0)).run(programs["hex"])
    assert len({tuple(t[9:12]) for t in telemetry(s)[-30:]}) == 1


def test_jog_watchdog_brakes_then_faults(programs):
    k = Keys(JOG_LIVE).hold(100).hold(500, (0, 0, 10)).add("R 190", "T s", "R 400", "T s", "R 1000")
    s = k.run(programs["live"])
    begin = int(next(line for line in s.lines if line.startswith("# R 190")).split()[-1]) - 190
    last = live_poses(s)[-1][0]
    assert begin + 100 < last < begin + 200 + 40 + 70 + 60
    assert "error COMM_TIMEOUT" in s.text and "!!! EMERGENCY" not in s.text     # it holds, it doesn't go limp
    again = k.hold(300).hold(500, (0, 0, 10)).run(programs["live"])
    assert len(live_poses(again)) == len(live_poses(s))                     # nothing moves until clear
    assert telemetry(again)[-1][1] == "COMM_TIMEOUT"
    cleared = k.add("T clear", "T arm").hold(200).hold(500, (0, 0, 10)).run(programs["live"])
    assert len(live_poses(cleared)) > len(live_poses(s)) + 5


def test_jog_after_a_short_silence_the_key_must_be_released(programs):
    k = Keys().home().hold(400, (10, 0, 0)).add("R 500").hold(500, (10, 0, 0))
    a = telemetry(k.run(programs["hex"]))
    assert a[-1][1] == "STOPPED" and len({tuple(t[9:12]) for t in a[-3:]}) == 1
    assert telemetry(k.hold(100).hold(400, (10, 0, 0)).run(programs["hex"]))[-1][1] == "MOVING"


def test_jog_silence_without_a_key_is_no_fault(programs):
    s = Keys().home().hold(300).add("R 5000").hold(200).run(programs["hex"])
    assert telemetry(s)[-1][1] == "STOPPED" and "COMM_TIMEOUT" not in s.text


def test_jog_home_has_a_watchdog(programs):
    k = Keys().hold(100)
    k.seq += 1
    t = f"home {k.seq}"
    s = k.add(f"T {t} {crc16(t):04x}", *["R 500", "T ping", "T status"] * 12).run(programs["hex"])
    assert "COMM_TIMEOUT" in s.text and "DONE" not in s.text                # ping isn't the keyboard


@pytest.mark.parametrize("how", ["T x", "T stop", "B 1", 'T {"command":"stop"}', "I 1"])
@pytest.mark.parametrize("moment", [50, 100, 150, 300, 301, 317, 333, 600])
def test_jog_emergency_stop_at_every_moment(programs, how, moment):
    k = Keys(JOG_LIVE).hold(100).hold(300, (0, 0, 10)).add(f"R {moment % 50}").hold(moment // 50 * 50 - 50, (0, 0, 10))
    k.add(how, "R 3").hold(2000, (0, 0, 10))
    s = k.run(programs["live"])
    at = [i for i, line in enumerate(s.lines) if line.startswith("# " + how)][-1]
    after = [line for line in s.lines[at + 1:] if line.startswith("@")]
    on = [line for line in after if line.split()[3] != "4096"]
    stamp = int(s.lines[at].split()[-1])
    assert all(int(line.split()[1]) <= stamp + (200 if how == "I 1" else 2) for line in on)
    assert "EMERGENCY STOP" in s.text and telemetry(s)[-1][1] == "EMERGENCY_STOP"


def test_jog_damaged_lines_never_move_and_do_not_feed(programs):
    rng = random.Random(5)
    k = Keys().home()
    before = telemetry(k.run(programs["hex"]))[-1]
    for _ in range(400):
        line = k.line((20, 0, 0))
        i = rng.randrange(4, len(line))
        c = rng.choice([x for x in "0123456789 -abcdef" if x != line[i]])
        k.add("T " + line[:i] + c + line[i + 1:], "R 5")
    k.hold(50)
    after = telemetry(k.run(programs["hex"]))[-1]
    assert after[9:12] == before[9:12] and int(after[14]) >= 400


def test_jog_damaged_lines_do_not_keep_it_moving(programs):
    k = Keys(JOG_LIVE).hold(100).hold(400, (0, 0, 10))
    for _ in range(40):
        line = k.line((0, 0, 10))
        k.add("T " + line[:-1] + ("0" if line[-1] != "0" else "1"), "R 50")
    s = k.run(programs["live"])
    assert "COMM_TIMEOUT" in s.text


def jog_text(body):
    return f"T {body} {crc16(body):04x}"


@pytest.mark.parametrize("body", ["jog 900 400 0 0 150", "jog 900 250 250 0 150", "jog 900 100 0 0 149", "jog 900 100 0 0 1001", "jog 900 310 0 0 150", "jog 900 1010 0 0 1000", "jog 900 100 0 0",
                                  "jog 900 100 0 0 150 1", "jog 900 1x 0 0 150", "jog 900  100 0 0 150", "jog 70000 100 0 0 150", "jog 900 +100 0 0 150",
                                  "jog -1 100 0 0 150", "jog 900 nan 0 0 150", "home", "home 900 1", "home 70000", "home -1", "jog"])
def test_jog_bad_messages_with_a_good_checksum(programs, body):
    k = Keys().home()
    n = len(k.steps)
    s = k.add(*[jog_text(body), "R 50"] * 3).run(programs["hex"])
    assert "tel HOMING" not in s.text.split("DONE")[-1] and "tel MOVING" not in s.text and n


def test_jog_repeated_and_old_messages_are_dropped(programs):
    k = Keys().home()
    old = k.line((10, 0, 0))
    k.hold(200)
    s = k.add(*["T " + old, "R 50"] * 20).run(programs["hex"])
    assert "tel MOVING" not in s.text


def test_jog_sequence_rolls_over(programs):
    k = Keys()
    k.seq = 65535 - 150
    k.home()                                                                # 120 messages, then past 65535
    for _ in range(60):
        k.seq = (k.seq + 1) % 65536
        t = f"jog {k.seq} 100 0 0 150"
        k.add(f"T {t} {crc16(t):04x}", "R 50")
    assert telemetry(k.run(programs["hex"]))[-1][1] in ("MOVING", "STOPPED")
    assert telemetry(k.run(programs["hex"]))[-1][14] == "0"


def test_jog_works_across_the_millis_rollover(programs):
    for start in (4294967295 - 300, 4294967295 - 6300, 4294967295 - 6600):
        s = Keys().home().hold(800, (10, 0, 0)).hold(500).run(programs["hex"], start)
        assert foot_of(telemetry(s)[-1])[0] > 63 and "error" not in s.text


def test_jog_in_dry_run_or_unarmed_never_moves_a_motor(programs):
    for name, start in (("hex", []), ("live", []), ("live", LIVE), ("hex", LIVE)):
        s = Keys(start).home().hold(1000, (10, 0, 0)).hold(300).run(programs[name])
        assert len(moved(s)) == (3 if start else 0), name
    s = Keys(LIVE).hold(100).hold(300, (10, 0, 0)).run(programs["live"])
    assert telemetry(s)[-1][2] == "NOT_ARMED"
    s = Keys(LIVE).hold(100).hold(300, (10, 0, 0)).run(programs["hex"])
    assert telemetry(s)[-1][2] == "COMPILED_OUT"


def test_jog_and_the_other_moves_do_not_mix(programs):
    moving = Keys(JOG_LIVE).hold(100).hold(400, (0, 0, 10))
    for command in ("p 1600", "n", "set 1500 1400 1400", "+", "foot 60 0 -90 2000", "dryrun on", "dryrun off", "couple -1 1", "clear"):
        s = Keys(moving.steps).add("T " + command).run(programs["live"])
        assert "BUSY" in s.after("T " + command, 0), command
    s = Keys(moving.steps).add("T arm").run(programs["live"])
    assert "NOT_IDLE" in s.after("T arm", 2)
    for command in ("s", "fk", "status", "ping", "rec", "h", "help"):
        s = Keys(moving.steps).add("T " + command).run(programs["live"])
        assert "BUSY" not in s.after("T " + command), command
    k = Keys().home().add("T foot 60 0 -90 3000", "R 100")
    assert telemetry(k.hold(500, (10, 0, 0)).run(programs["hex"]))[-1][1:3] == ["HOMING", "HOMING"]
    k = Keys(LIVE + ["T set 1500 1380 1180", "T arm"]).hold(400, (0, 0, 10))
    assert telemetry(k.run(programs["live"]))[-1][2] == "MANUAL_MOVE"


def test_jog_respects_recorded_limits_and_coupling(programs):
    s = Keys(JOG_LIVE + ["T knee", "T lo", "T hi"]).hold(100).hold(1000, (10, 0, 0)).hold(300).run(programs["live"])
    assert telemetry(s)[-1][9:12] == ["1500", "1380", "1180"]
    s = Keys(JOG_LIVE + ["T couple -210 300"]).hold(100).hold(3000, (20, 0, 0)).hold(300).run(programs["live"])
    assert all((int(t[11]) - 1500) - (int(t[10]) - 1500) >= -210 for t in telemetry(s))


def test_jog_a_held_up_loop_is_a_fault(programs):
    s = Keys(JOG_LIVE).hold(100).hold(400, (0, 0, 10)).add("J 170").hold(300, (0, 0, 10)).run(programs["live"])
    assert "error TIMING" in s.text and telemetry(s)[-1][1] == "TIMING"


def test_jog_a_late_loop_shifts_and_does_not_catch_up(programs):
    k = Keys(JOG_LIVE).hold(100)
    for _ in range(10):
        k.hold(50, (0, 0, 10)).add("J 60")
    poses = live_poses(k.run(programs["live"]))
    late = [b[0] - a[0] for a, b in zip(poses, poses[1:])][-10:]
    assert min(late) >= 40


def test_jog_i2c_failure_stops(programs):
    s = Keys(JOG_LIVE).hold(100).hold(400, (0, 0, 10)).add("I 1").hold(500, (0, 0, 10)).add("I 0").hold(500).hold(500, (0, 0, 10)).run(programs["live"])
    at = next(i for i, line in enumerate(s.lines) if line.startswith("# I 0"))
    assert not [line for line in s.lines[at:] if line.startswith("@") and line.split()[3] != "4096"]


def test_jog_disarm_stops_it(programs):
    s = Keys(JOG_LIVE).hold(100).hold(400, (0, 0, 10)).add("T disarm").hold(500, (0, 0, 10)).run(programs["live"])
    end = int(next(line for line in s.lines if line.startswith("# T disarm")).split()[-1])
    assert live_poses(s)[-1][0] <= end


def test_jog_is_not_in_leg_limits(programs):
    s = Session(programs["manual"], ["T on", "R 100"] + Keys().hold(300, (10, 0, 0)).steps)
    assert len(moved(s)) == 3


@pytest.mark.parametrize("slow", [1, 4, 7, 10, 20])
@pytest.mark.parametrize("seed", range(40))
def test_jog_every_sample_obeys_speed_and_acceleration(modules, seed, slow):
    """Random keys from several poses, also right up to the edges. Every change of joint speed is measured, INCLUDING every stop."""
    rng = random.Random(100 + seed)
    words = list(rng.choice([(1500, 1380, 1180), (1500, 1500, 1500), (1500, 1760, 1570), (1700, 1340, 1080), (1300, 1500, 1400)]))
    for _ in range(40):
        v = [rng.choice((-1, 0, 1)) for _ in range(3)]
        n = math.sqrt(sum(c * c for c in v)) or 1
        speed = rng.choice((2, 5, 10, 20, 30))
        words += [*(c / n * speed for c in v), rng.choice((150, 250, 400)), rng.choice((60, 200, 800, 3000))]
        if rng.random() < 0.5:
            words += [0, 0, 0, 150, 400]
    words += [0, 0, 0, 150, 1000]
    answer = modules([f"jogrun {slow} " + " ".join(map(str, words))])[0][:-1]
    assert "fault" not in answer
    poses = [tuple(int(x) for x in answer[i:i + 3]) for i in range(0, len(answer), 3)]
    assert {a[0] for a in modules([f"pose {text(p)} {USUAL_LIMITS}" for p in poses])} == {"OK"}
    speeds = [(0, 0, 0)] + [tuple((q - p) / 10 / 0.04 for p, q in zip(a, b)) for a, b in zip(poses, poses[1:])] + [(0, 0, 0)]
    for a, b in zip(speeds, speeds[1:]):
        for p, q in zip(a, b):
            assert abs(q) <= 33.34 + 5 and abs(q) <= 25.1                    # 10 us per sample is 25 deg/s
            assert abs(q - p) <= 200 * 0.04 + 5.01                           # whole us: each speed may be 2.5 deg/s off


def test_jog_slows_down_by_itself_where_the_joints_cannot_follow(programs):
    """At neutral 10 mm/s sideways is 28 deg/s at once. It must move, slower, instead of refusing."""
    s = Keys().hold(100).hold(1500, (0, 10, 0)).hold(300).run(programs["hex"])
    y = foot_of(telemetry(s)[-1])[1]
    assert 2 < y < 14 and telemetry(s)[-1][1] == "STOPPED"


def test_jog_controller_itself_refuses_after_a_fault(modules):
    assert modules(["jogfault"])[0] == ["0", "1"]


@pytest.mark.parametrize("ms", range(400, 520, 10))
def test_jog_emergency_stop_also_freezes_a_dry_run(programs, ms):
    k = Keys().home().hold(400, (10, 0, 0)).add(f"R {ms - 400}", "T x", "T fk", "R 800", "T fk")
    s = k.run(programs["hex"])
    assert re.search(r"pwm (.*?),", s.after("T fk", 1)).group(1) == re.search(r"pwm (.*?),", s.after("T fk", 2)).group(1)


def test_jog_no_home_after_a_fault(programs):
    k = Keys().home().hold(400, (10, 0, 0)).add("R 1500").home()
    s = k.run(programs["hex"])
    assert "COMM_TIMEOUT" in s.text and telemetry(s)[-1][1] == "COMM_TIMEOUT"
    assert len({tuple(t[9:12]) for t in telemetry(s)[-60:]}) == 1           # and it really stays where it is
    assert "FAULT" in telemetry(s)[-1]


# ---- the unverified build: real keyboard moves, small and slow

LIMITED = ((1350, 1650), (1280, 1520), (1080, 1520))


def test_jog_unverified_build_still_has_the_other_locks(programs):
    for start in ([], ["T dryrun off"], LIVE):
        s = Keys(start).home().hold(500, (10, 0, 0)).run(programs["unverified"])
        assert len(moved(s)) == (3 if start == LIVE else 0)
    assert "UNVERIFIED BUILD" in Session(programs["unverified"], ["T s"]).text
    assert "UNVERIFIED BUILD" not in Session(programs["hex"], ["T s"]).text


def test_jog_unverified_home_is_slow_and_needs_arm_again(programs):
    k = Keys(LIVE + ["T arm"]).hold(100).home().hold(6000)
    s = k.run(programs["unverified"])
    assert "8000 ms, HARDWARE" in s.text and "DONE" in s.text and telemetry(s)[-1][9:12] == ["1500", "1380", "1180"]
    n = len(moved(s))
    assert len(moved(k.hold(500, (10, 0, 0)).run(programs["unverified"]))) == n
    assert len(moved(Keys(k.steps).add("T arm").run(programs["unverified"]))) == n
    held = k.hold(200).add("T arm").hold(500, (10, 0, 0))                    # a key already down when arming: doesn't count
    assert len(moved(held.run(programs["unverified"]))) == n
    assert len(moved(held.hold(100).hold(500, (10, 0, 0)).run(programs["unverified"]))) > n + 10


NEUTRAL_ARMED = LIVE + ["T arm"]


@pytest.mark.parametrize("v, least", [((1, 0, 0), 8), ((-1, 0, 0), 0.2), ((0, 1, 0), 8), ((0, -1, 0), 8), ((0, 0, 1), 8), ((0, 0, -1), 0.8)])
@pytest.mark.parametrize("speed", [10, 30])
def test_jog_unverified_every_key_moves_the_motors_from_neutral(programs, v, least, speed):
    s = Keys(NEUTRAL_ARMED).hold(200).hold(1500, [c * speed for c in v]).hold(500).run(programs["unverified"])
    a, b = foot_of(telemetry(s)[0]), foot_of(telemetry(s)[-1])
    assert sum((q - p) * c for p, q, c in zip(a, b, v)) > least
    assert len(live_poses(s)) > 1


def test_jog_unverified_fast_speed(programs):
    s = Keys(JOG_LIVE).hold(100).hold(600, (0, 0, -80), 800).hold(500).run(programs["unverified"])
    a, b = foot_of(telemetry(s)[0]), foot_of(telemetry(s)[-1])
    assert a[2] - b[2] > 25


@pytest.mark.parametrize("slow", [1, 4, 5, 10, 20])
@pytest.mark.parametrize("seed", range(40))
def test_jog_fast_every_sample_obeys_its_limits(modules, seed, slow):
    rng = random.Random(500 + seed)
    words = list(rng.choice([(1500, 1380, 1180), (1500, 1500, 1500), (1500, 1760, 1570), (1700, 1340, 1080), (1300, 1500, 1400)]))
    for _ in range(40):
        v = [rng.choice((-1, 0, 1)) for _ in range(3)]
        n = math.sqrt(sum(c * c for c in v)) or 1
        accel = rng.choice((150, 300, 500, 1000))
        speed = min(rng.choice((2, 10, 30, 60, 100)), accel * 0.2)
        words += [*(c / n * speed for c in v), accel, rng.choice((60, 200, 800, 3000))]
        if rng.random() < 0.5:
            words += [0, 0, 0, 150, 400]
    words += [0, 0, 0, 150, 1000]
    answer = modules([f"jogfast {slow} " + " ".join(map(str, words))])[0][:-1]
    assert "fault" not in answer
    poses = [tuple(int(x) for x in answer[i:i + 3]) for i in range(0, len(answer), 3)]
    assert {a[0] for a in modules([f"pose {text(p)} {USUAL_LIMITS}" for p in poses])} == {"OK"}
    speeds = [(0, 0, 0)] + [tuple((q - p) / 10 / 0.04 for p, q in zip(a, b)) for a, b in zip(poses, poses[1:])] + [(0, 0, 0)]
    for a, b in zip(speeds, speeds[1:]):
        for p, q in zip(a, b):
            assert abs(q) <= 100.1 and abs(q - p) <= 1000 * 0.04 + 5.01


@pytest.mark.parametrize("how", ["T x", "B 1", "I 1"])
def test_jog_unverified_emergency_stop(programs, how):
    s = Keys(JOG_LIVE).hold(100).hold(300, (10, 0, 0)).add(how, "R 300").hold(1000, (10, 0, 0)).run(programs["unverified"])
    at = next(i for i, line in enumerate(s.lines) if line.startswith("# R 300"))
    assert not [x for x in s.lines[at:] if x.startswith("@") and x.split()[3] != "4096"]


# ---- level trim: make the model match the real leg, so W/A/S/D stay in one plane

def trim_line(crank, shaft):
    body = f"trim {crank} {shaft}"
    return f"T {body} {crc16(body):04x}"


def real_foot(pwm, crank_deg, shaft_mm):
    """Where the foot of a leg with these two errors really is (Python model). KNEE_DIRECTION is -1, so + degrees = - us."""
    old, sim.M1 = sim.M1, type(sim.M1)((shaft_mm, sim.M1[1])) if isinstance(sim.M1, (tuple, list)) else sim.np.array([shaft_mm, sim.M1[1]])
    try:
        r = sim.forward_kinematics_3d(pwm[0], pwm[1], pwm[2] - 10 * crank_deg, 1)
        return [float(c) for c in r["points"]["foot"]] if r["ok"] else None
    finally:
        sim.M1 = old


ERRORS = [(0, 0), (-40, 0), (40, 0), (0, -100), (0, 60), (-20, -50), (30, -70)]
JOG_HOME = LIVE + ["T set 1500 1380 1180", "R 4000", "T arm"]


@pytest.mark.parametrize("crank, shaft", ERRORS)
@pytest.mark.parametrize("v", [(1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0.7, 0.7, 0), (-0.7, 0.7, 0)])
def test_trim_wasd_stay_in_one_plane_on_the_real_leg(programs, crank, shaft, v):
    """THE goal. A real leg with an error, trimmed with the same numbers: its foot must stay at one height."""
    s = Keys(JOG_HOME + [trim_line(crank, shaft)]).hold(200).hold(800, [c * 20 for c in v]).hold(400).run(programs["unverified"])
    feet = [real_foot([int(x) for x in t[9:12]], crank / 10, shaft / 10) for t in telemetry(s)]
    assert math.dist(feet[0][:2], feet[-1][:2]) > 5
    assert max(f[2] for f in feet) - min(f[2] for f in feet) < 0.6
    for f, t in zip(feet, telemetry(s)):
        assert foot_of(t) == pytest.approx(f, abs=0.06)


@pytest.mark.parametrize("crank, shaft", ERRORS)
@pytest.mark.parametrize("sign", [1, -1])
def test_trim_q_and_e_only_change_the_height(programs, crank, shaft, sign):
    s = Keys(JOG_HOME + [trim_line(crank, shaft)]).hold(200).hold(600, (0, 0, 20 * sign)).hold(400).run(programs["unverified"])
    feet = [real_foot([int(x) for x in t[9:12]], crank / 10, shaft / 10) for t in telemetry(s)]
    assert (feet[-1][2] - feet[0][2]) * sign > 5
    assert all(max(f[i] for f in feet) - min(f[i] for f in feet) < 0.8 for i in (0, 1))


@pytest.mark.parametrize("crank, shaft", [(-40, 0), (0, -100)])
def test_trim_without_it_w_makes_the_leg_rise(programs, crank, shaft):
    """The complaint itself, so the tests above can't pass for nothing."""
    s = Keys(LIVE + ["T arm"]).hold(200).hold(700, (30, 0, 0)).hold(400).run(programs["unverified"])
    feet = [real_foot([int(x) for x in t[9:12]], crank / 10, shaft / 10) for t in telemetry(s)]
    assert feet[-1][2] - feet[0][2] > 2.5


def test_trim_moves_nothing_and_is_off_after_a_reset(programs):
    s = Keys(JOG_HOME).hold(200).run(programs["unverified"])
    t = Keys(JOG_HOME + [trim_line(-40, -100)]).hold(200).run(programs["unverified"])
    assert len(moved(s)) == len(moved(t)) and "ok TRIM: crank -4.0 deg, knee shaft -10.0 mm" in t.text
    assert foot_of(telemetry(s)[-1]) == pytest.approx((57.4, 0, -86.9), abs=0.1)


@pytest.mark.parametrize("line", ["trim 101 0", "trim -101 0", "trim 0 151", "trim 0 -151", "trim 1x 0", "trim 10", "trim 1 2 3", "trim +1 0", "trim 1.5 0"])
def test_trim_bad_values_are_refused(programs, line):
    s = Keys([f"T {line} {crc16(line):04x}"]).hold(200).run(programs["hex"])
    assert "error MALFORMED" in s.text and "ok TRIM" not in s.text and foot_of(telemetry(s)[-1]) == (20.6, 0, -83.1)


def test_trim_damaged_is_refused(programs):
    good = trim_line(-40, -100)[2:]
    for i in range(5, len(good)):
        for c in "0179- ":
            if c != good[i]:
                s = Session(programs["hex"], ["T " + good[:i] + c + good[i + 1:]])
                assert "ok TRIM" not in s.text


def test_trim_not_while_moving_and_a_held_key_must_be_released(programs):
    s = Keys(JOG_HOME).hold(200).hold(400, (10, 0, 0)).add(trim_line(-10, 0)).run(programs["unverified"])
    assert "BUSY: trim only" in s.text and "ok TRIM" not in s.text
    k = Keys(JOG_HOME).hold(200).add(trim_line(-10, 0)).hold(500, (10, 0, 0))
    assert telemetry(k.run(programs["unverified"]))[-1][9:12] == ["1500", "1380", "1180"]
