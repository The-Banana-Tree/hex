"""
Automated checks for inverse_kinematics.py and the simulator's IK mode.   Run:
    .venv\\Scripts\\python -m pytest -v

The main idea is the ROUND TRIP: motors -> FK -> foot -> IK -> motors -> FK -> the same foot?
The motors may come out different (several answers can be right). The FOOT may not.
None of this proves the model matches the real leg, or that a pose is mechanically safe.
"""

import math
import random

import matplotlib
matplotlib.use("Agg")                # draw into memory instead of opening a window
import matplotlib.pyplot as plt
import numpy as np
import pytest
from matplotlib.backend_bases import KeyEvent, MouseEvent

import inverse_kinematics as ik
import run_fk_simulator as sim

LIMIT = 0.001                        # mm: the biggest position error that's allowed
NEUTRAL = (1500, 1500, 1500)
BRANCHES = (+1, -1)


def foot_of(pwm, branch=+1):
    """Where FK puts the foot."""
    return sim.forward_kinematics_3d(*pwm, branch)["points"]["foot"]


def random_poses(count, branch, seed=1):
    """Random possible poses inside the PWM ranges. The same "random" ones every time, thanks to the seed."""
    rng = random.Random(seed)
    while count > 0:
        pwm = tuple(rng.uniform(low, high) for low, high in ik.pwm_ranges())
        r = sim.forward_kinematics_3d(*pwm, branch)
        if r["ok"]:
            count -= 1
            yield pwm, r


def assert_solved(result, target, branch):
    """Everything that must be true about an accepted answer, checked with a fresh FK calculation."""
    assert result["ok"], (target, result["status"])
    assert result["branch"] == branch
    again = sim.forward_kinematics_3d(*result["pwm"], branch)
    assert math.dist(again["points"]["foot"], target) < LIMIT
    assert result["error"] < LIMIT
    for value, (low, high) in zip(result["pwm"], ik.pwm_ranges()):
        assert low <= value <= high


# ----------------------------------------------------------------------------- small tools

def test_cosine_rule():
    assert ik.corner(3, 4, 5) == pytest.approx(90)            # the famous right-angled triangle
    assert ik.corner(1, 1, 1) == pytest.approx(60)            # all sides equal
    assert ik.corner(1, 2, 3) == pytest.approx(180)           # stretched out flat
    assert ik.corner(2, 1, 1) == pytest.approx(0, abs=1e-5)   # folded flat
    assert ik.corner(1, 1, 2.1) is None                       # too long
    assert ik.corner(5, 1, 3) is None                         # can't fold back far enough


def test_wrap():
    assert [ik.wrap(a) for a in (0, 190, -190, 360, 350)] == [0, -170, 170, 0, -10]


@pytest.mark.parametrize("direction", [+1, -1])
@pytest.mark.parametrize("pwm", [600, 1234.5, 1500, 2400])
def test_angle_to_pwm_undoes_link_angle(pwm, direction):
    assert ik.angle_to_pwm(sim.link_angle(pwm, direction), direction) == pytest.approx(pwm)


def test_coxa_offsets_are_the_confirmed_zero():
    assert (sim.COXA_OFFSET_X, sim.COXA_OFFSET_Y, sim.COXA_OFFSET_Z) == (0, 0, 0)


# ----------------------------------------------------------------------------- round trips

@pytest.mark.parametrize("branch", BRANCHES)
def test_round_trip_grid(branch):
    """Every possible pose on a 30 us grid with several coxa positions. Starts next to the pose."""
    count = 0
    coxas = [600, 1000, 1337, 1500, 1800, 2400]
    for femur in range(600, 2101, 30):
        for knee in range(900, 2401, 30):
            pwm = (coxas[count % len(coxas)], femur, knee)
            r = sim.forward_kinematics_3d(*pwm, branch)
            if not r["ok"]:
                continue
            count += 1
            target = r["points"]["foot"]
            assert_solved(ik.solve(target, pwm, branch), target, branch)
    assert count > 1000


@pytest.mark.parametrize("branch", BRANCHES)
def test_round_trip_original_is_always_among_the_answers(branch):
    """IK must find ALL answers, so the pose we started from has to be one of them. Values between the grid lines."""
    for pwm, r in random_poses(800, branch):
        if r["planar"]["warnings"]:                           # close to a limit, rounding makes the motors less exact
            continue
        answers = ik.all_solutions(r["points"]["foot"], r["coxa_deg"])
        mine = [s for s in answers if s["branch"] == branch and not s["outside"]]
        assert min(math.dist(s["pwm"], pwm) for s in mine) < 0.01, pwm
        for s in answers:                                     # and every answer really puts the foot there
            assert math.dist(foot_of(s["pwm"], s["branch"]), r["points"]["foot"]) < LIMIT


@pytest.mark.parametrize("branch", BRANCHES)
def test_round_trip_from_a_different_start(branch):
    """Start somewhere ELSE. The target may be refused (e.g. the move is blocked), but an accepted answer must be right."""
    poses = list(random_poses(400, branch, seed=2))
    solved = 0
    for (start, _), (_, r) in zip(poses, poses[1:]):
        target = r["points"]["foot"]
        result = ik.solve(target, start, branch, allow_switch=True)
        if result["ok"]:
            assert_solved(result, target, branch)
            solved += 1
        else:                                                 # the target IS reachable, so only the move can be refused
            assert result["status"] == "PATH BLOCKED"
    assert solved > 150


@pytest.mark.parametrize("coxa_dir, femur_dir, knee_dir", [(-1, -1, -1), (1, 1, 1), (-1, 1, -1), (1, -1, 1)])
def test_round_trip_with_other_motor_directions(monkeypatch, coxa_dir, femur_dir, knee_dir):
    """If a direction setting turns out to be wrong, IK must follow the corrected one."""
    monkeypatch.setattr(sim, "COXA_DIRECTION", coxa_dir)
    monkeypatch.setattr(sim, "FEMUR_DIRECTION", femur_dir)
    monkeypatch.setattr(sim, "KNEE_DIRECTION", knee_dir)
    for pwm, r in random_poses(100, +1):
        assert_solved(ik.solve(r["points"]["foot"], pwm, +1), r["points"]["foot"], +1)


@pytest.mark.parametrize("offsets", [(40, 0, 0), (0, 15, 0), (0, 0, 30), (40, -15, 30)])
def test_round_trip_with_offsets(monkeypatch, offsets):
    """Your offsets are zero, but the formulas shouldn't quietly depend on that."""
    for name, value in zip(("COXA_OFFSET_X", "COXA_OFFSET_Y", "COXA_OFFSET_Z"), offsets):
        monkeypatch.setattr(sim, name, value)
    for pwm, r in random_poses(150, +1):
        assert_solved(ik.solve(r["points"]["foot"], pwm, +1), r["points"]["foot"], +1)


def test_worked_example_by_hand():
    """The README example, worked out here with the cosine rule and nothing from the IK code."""
    out = math.sqrt(30**2 + 10**2)
    D = math.hypot(out, 90)
    femur = math.atan2(-90, out) + math.acos((100**2 + D**2 - 115**2) / (200 * D))
    p1 = (100 * math.cos(femur), 100 * math.sin(femur))
    p0 = tuple(b + 25 * (b - f) / 115 for b, f in zip(p1, (out, -90)))
    E = math.hypot(p0[0], p0[1] - 25)
    crank = math.atan2(p0[1] - 25, p0[0]) + math.acos((61.958**2 + E**2 - 55.744**2) / (2 * 61.958 * E))
    by_hand = (math.degrees(math.atan2(10, 30)), math.degrees(femur), math.degrees(crank))
    result = ik.solve((30, 10, -90))
    assert result["angles"] == pytest.approx(by_hand, abs=1e-9)
    assert result["pwm"] == pytest.approx((1500 + 10 * by_hand[0], 1500 - 10 * by_hand[1], 1500 - 10 * by_hand[2]))


# ----------------------------------------------------------------------------- targets that must be refused

def assert_rejected(result, status):
    assert not result["ok"] and result["status"] == status and result["reason"]
    assert result["pwm"] is None and result["command_pwm"] is None     # a refused target must never come with a command


@pytest.mark.parametrize("target", [(300, 0, 0), (0, 0, -216), (0, 0, 0), (5, 0, 5), (1e9, 0, 0)])
def test_unreachable_targets(target):
    assert_rejected(ik.solve(target), "UNREACHABLE")


@pytest.mark.parametrize("target", [(math.nan, 0, 0), (0, math.inf, 0), (1, 2), (1, 2, 3, 4), "abc", None, ("a", 1, 2)])
def test_bad_targets(target):
    assert_rejected(ik.solve(target), "BAD TARGET")


def test_start_impossible():
    assert_rejected(ik.solve((30, 10, -90), (1500, 1700, 2300)), "START IMPOSSIBLE")    # the known 1700/2300 mismatch


def test_unreachable_agrees_with_a_brute_force_search():
    """Does IK say "unreachable" ONLY where FK really can't go? Uses no IK formulas: just tries lots of angles."""
    for branch in BRANCHES:
        feet = []
        for femur in range(-180, 180, 4):
            for crank in range(-180, 180, 4):
                foot = sim.forward_kinematics_from_angles(femur, crank, branch)["points"]["foot"]
                if foot is not None:
                    feet.append(foot)
        feet = np.array(feet)
        for x in range(-240, 241, 15):
            for y in range(-240, 241, 15):
                answers = [s for s in ik.solve_flat_leg(x, y) if s[2] == branch]
                nearest = np.min(np.hypot(feet[:, 0] - x, feet[:, 1] - y))
                if answers:                                   # possible: FK must agree exactly, for every answer
                    for femur, crank, _ in answers:
                        foot = sim.forward_kinematics_from_angles(femur, crank, branch)["points"]["foot"]
                        assert foot is not None and math.dist(foot, (x, y)) < LIMIT, (x, y, branch)
                else:
                    # A foot very near an impossible point is only all right at the edge of the workspace:
                    # then some point a little further on must be possible.
                    if nearest < 1:
                        assert any(any(s[2] == branch for s in ik.solve_flat_leg(x + dx, y + dy))
                                   for dx in (-3, 0, 3) for dy in (-3, 0, 3)), (x, y, branch)


# ----------------------------------------------------------------------------- PWM boundaries

@pytest.mark.parametrize("pwm", [
    (600, 1500, 1500), (2400, 1500, 1500),                    # coxa at both ends
    (1500, 600, 1100), (1500, 2100, 2000),                    # femur at both ends
    (1500, 1200, 900), (1500, 2100, 2400),                    # knee at both ends
    (600, 600, 900), (2400, 2100, 2400)])                     # all three at once
def test_exactly_on_a_pwm_boundary(pwm):
    """A pose exactly on the limit is allowed, and the answer may not stick out by a rounding error."""
    target = foot_of(pwm)
    assert target is not None, "the test needs a possible pose"
    result = ik.solve(target, pwm)
    assert_solved(result, target, +1)
    assert result["pwm"] == pytest.approx(pwm, abs=1e-3)


def test_the_highest_knee_pwm_is_reachable():
    checked = 0
    for femur in range(1500, 2101, 50):
        target = foot_of((1500, femur, 2400))
        if target is not None:
            assert_solved(ik.solve(target, (1500, femur, 2400)), target, +1)
            checked += 1
    assert checked > 0


@pytest.mark.parametrize("pwm, motor", [((590, 1500, 1500), "coxa"), ((2410, 1500, 1500), "coxa")])
def test_just_outside_the_coxa_range(pwm, motor):
    result = ik.solve(foot_of(pwm))                           # FK doesn't check the range, so it gives us the target
    assert_rejected(result, "PWM LIMIT")
    assert motor in result["reason"]


def test_just_outside_the_femur_and_knee_ranges(monkeypatch):
    """Make a range end just before the pose: the answer that needs more must not be used."""
    pwm = (1500, 1500, 1500)
    target = foot_of(pwm)
    monkeypatch.setattr(sim, "FEMUR_PWM_RANGE", (600, 1499))
    assert_rejected(ik.solve(target, pwm), "PWM LIMIT")
    monkeypatch.setattr(sim, "FEMUR_PWM_RANGE", (600, 2100))
    monkeypatch.setattr(sim, "KNEE_PWM_RANGE", (1501, 2400))
    result = ik.solve(target, pwm, allow_switch=True)
    assert not result["ok"] or result["pwm"][2] >= 1501


def test_rounded_command():
    """The whole-number command is the nearest one, and its error is reported honestly."""
    result = ik.solve((30, 10, -90))
    assert result["command_pwm"] == (1684, 1486, 1392)
    assert all(isinstance(v, int) for v in result["command_pwm"])
    assert result["command_error"] == pytest.approx(math.dist(foot_of(result["command_pwm"]), (30, 10, -90)))
    assert result["command_error"] > LIMIT                    # rounding costs far more than the maths does


def test_firmware_coupling_warning():
    for knee, expected in [(1500, False), (1800, False), (1810, True), (1190, True)]:
        target = foot_of((1500, 1500, knee))
        result = ik.solve(target, (1500, 1500, knee))
        assert result["pwm"] == pytest.approx((1500, 1500, knee), abs=1e-4)
        assert any("COUPLING" in w for w in result["warnings"]) == expected


# ----------------------------------------------------------------------------- singularities

def test_fk_warnings_are_passed_on():
    seen = set()
    for branch in BRANCHES:
        for pwm, r in random_poses(300, branch, seed=3):
            result = ik.solve(r["points"]["foot"], pwm, branch)
            assert_solved(result, r["points"]["foot"], branch)
            fresh = sim.forward_kinematics_3d(*result["pwm"], branch)["warnings"]
            assert result["warnings"][:len(fresh)] == fresh
            seen.update(w.split(":")[0] for w in fresh)
    assert {"NEAR SINGULARITY", "POOR TRANSMISSION", "CRANK SINGULARITY", "LEG SINGULARITY", "COXA SINGULARITY"} <= seen


AXIS_KNEE = 1800                     # with this knee PWM, the foot crosses the coxa axis somewhere near femur 1900


def find_pose_with_foot_on_axis():
    """A femur/knee pair whose foot is (almost) exactly above/below M2: halve the interval until it's tiny."""
    low, high = 1900.0, 1950.0                                # the foot's x has a different sign at these two femur PWMs
    f = lambda femur: sim.forward_kinematics(femur, AXIS_KNEE, +1)["points"]["foot"][0]   # lambda = a tiny function without a name
    assert f(low) * f(high) < 0
    for _ in range(200):
        middle = (low + high) / 2
        low, high = (middle, high) if f(middle) * f(low) > 0 else (low, middle)
    return low


def test_foot_on_the_coxa_axis_keeps_the_current_coxa():
    femur = find_pose_with_foot_on_axis()
    height = foot_of((1500, femur, AXIS_KNEE))[2]
    for coxa in (600, 1234, 1500, 2400):
        result = ik.solve((0, 0, height), (coxa, femur, AXIS_KNEE))
        assert_solved(result, (0, 0, height), +1)
        assert result["pwm"][0] == pytest.approx(coxa, abs=1e-6)        # any coxa would do, so it shouldn't move
        assert any("COXA SINGULARITY" in w for w in result["warnings"])


def test_target_through_the_coxa_axis_is_smooth():
    """Slide the target straight through the axis: out changes sign, and the coxa must NOT swing round."""
    femur = find_pose_with_foot_on_axis()
    height = foot_of((1500, femur, AXIS_KNEE))[2]
    pwm = (1500, femur, AXIS_KNEE)
    for x in np.linspace(3, -3, 25):                          # includes x = 0 exactly
        result = ik.solve((x, 0, height), pwm)
        assert_solved(result, (x, 0, height), +1)
        assert result["pwm"][0] == pytest.approx(1500, abs=1e-6)
        assert not result["switched"]
        pwm = result["pwm"]


@pytest.mark.parametrize("x, y", [(215 * math.cos(a), 215 * math.sin(a)) for a in (0.3, 0.8, 1.2)])
def test_stretched_leg_is_the_edge(x, y):
    """Femur and tibia in one line: 215 mm is the far edge. Just outside it there's nothing."""
    for femur, _, _ in ik.solve_flat_leg(x, y):
        assert femur == pytest.approx(math.degrees(math.atan2(y, x)), abs=1e-2)
    assert ik.solve_flat_leg(x * 1.0001, y * 1.0001) == []


# ----------------------------------------------------------------------------- branches, several answers, continuity

@pytest.mark.parametrize("branch", BRANCHES)
def test_never_leaves_the_branch(branch):
    for pwm, _ in random_poses(150, branch, seed=4):
        target = foot_of(pwm, branch) + np.array([2.0, 1.0, -1.0])
        result = ik.solve(target, pwm, branch, allow_switch=True)
        if result["ok"]:
            assert result["branch"] == branch
            # An independent check of the branch: which side of the line A -> P1 is P0 on?
            p = sim.forward_kinematics(*result["pwm"][1:], branch)["points"]
            u, v = p["P1"] - p["A"], p["P0"] - p["A"]
            assert (u[0] * v[1] - u[1] * v[0]) * branch > -1e-3


def test_other_branch_is_reported_not_used():
    checked = 0
    for pwm, r in random_poses(300, -1, seed=9):              # feet the mirror-image leg can reach
        result = ik.solve(r["points"]["foot"], NEUTRAL, +1, allow_switch=True)
        mine = [s for s in result["solutions"] if s["branch"] == +1 and not s["outside"]]
        if not mine:                                          # this leg can't, inside its PWM limits
            assert_rejected(result, "OTHER BRANCH")
            checked += 1
    assert checked > 20


@pytest.mark.parametrize("branch", BRANCHES)
def test_a_pose_only_the_other_branch_can_reach_is_never_solved(branch):
    """Feet of the OTHER branch, inside its PWM limits: whatever happens, the answer may not use that branch."""
    for pwm, r in random_poses(150, -branch, seed=8):
        result = ik.solve(r["points"]["foot"], NEUTRAL, branch, allow_switch=True)
        if result["ok"]:
            assert_solved(result, r["points"]["foot"], branch)


def test_there_are_several_answers_and_the_closest_is_chosen():
    result = ik.solve((30, 10, -90))
    usable = [s for s in result["solutions"] if s["branch"] == +1 and not s["outside"]]
    assert len(usable) == 2
    assert usable[0]["pwm"] != pytest.approx(usable[1]["pwm"])
    for s in usable:                                          # start from each answer: it must stay the answer
        again = ik.solve((30, 10, -90), s["pwm"])
        assert again["pwm"] == pytest.approx(s["pwm"], abs=1e-6)


def test_choice_follows_the_rules_at_many_poses():
    """The chosen answer is the closest of the allowed ones, unless a closer one is blocked."""
    for pwm, r in random_poses(150, +1, seed=5):
        start = tuple(np.clip(np.array(pwm) + (30, -20, 25), [a for a, _ in ik.pwm_ranges()], [b for _, b in ik.pwm_ranges()]))
        now = sim.forward_kinematics_3d(*start, +1)
        result = ik.solve(r["points"]["foot"], start)
        if not now["ok"] or not result["ok"]:
            continue
        chosen = ik.motor_distance(result["pwm"], start)
        for s in result["solutions"]:
            if s["branch"] == +1 and not s["outside"] and not ik.needs_switch(s, now):
                assert ik.motor_distance(s["pwm"], start) >= chosen - 1e-6 or not ik.path_is_clear(start, s["pwm"], +1)


def switch_example():
    """A start and a target where every answer needs the crank flipped. Found by searching."""
    for femur in range(1000, 2000, 40):
        for knee in range(900, 2200, 40):
            target = foot_of((1500, femur, knee))
            if target is not None and ik.solve(target, NEUTRAL)["status"] == "NEEDS SWITCH":
                if ik.solve(target, NEUTRAL, allow_switch=True)["ok"]:
                    return NEUTRAL, target
    pytest.fail("no example found")


def test_switching_configuration_needs_permission():
    start, target = switch_example()
    assert_rejected(ik.solve(target, start), "NEEDS SWITCH")
    result = ik.solve(target, start, allow_switch=True)
    assert_solved(result, target, +1)
    assert result["switched"]                                 # and it says so


def test_half_turn_of_the_coxa_counts_as_a_switch():
    """Foot behind the axis at coxa -80 deg, or in front at +100 deg (outside the range): no sneaky half turns."""
    pwm = next(p for p, r in random_poses(2000, +1, seed=6) if r["planar"]["points"]["foot"][0] < -30)
    pwm = (700, pwm[1], pwm[2])
    target = foot_of(pwm)
    now = sim.forward_kinematics_3d(*pwm, +1)
    turned = [s for s in ik.all_solutions(target, now["coxa_deg"]) if abs(s["fk"]["coxa_deg"] - now["coxa_deg"]) > 170]
    assert all(ik.needs_switch(s, now) for s in turned)
    assert ik.solve(target, pwm)["pwm"][0] == pytest.approx(700, abs=1e-6)


def test_path_check_finds_impossible_poses_on_the_way():
    assert ik.path_is_clear(NEUTRAL, (2400, 1400, 1400), +1)
    assert not ik.path_is_clear(NEUTRAL, (1500, 1700, 2300), +1)      # impossible at the end
    blocked = 0
    poses = list(random_poses(200, +1, seed=7))
    for (a, _), (b, _) in zip(poses, poses[1:]):              # both ends possible; compare with a very fine check
        fine = True
        f, k = a[1], a[2]
        while (f, k) != (b[1], b[2]):
            f += max(-1, min(1, b[1] - f))
            k += max(-1, min(1, b[2] - k))
            f = b[1] if abs(b[1] - f) < 1e-6 else f
            k = b[2] if abs(b[2] - k) < 1e-6 else k
            fine = fine and sim.forward_kinematics(f, k, +1)["ok"]
        blocked += not fine
        if fine:                                              # 1 us steps all fine -> 10 us steps must be fine too
            assert ik.path_is_clear(a, b, +1)
    assert blocked > 0, "some of these moves should be blocked"


@pytest.mark.parametrize("path", [
    lambda s: (20.56 + 60 * s, 0, -83.15 - 60 * s),           # straight line, outward and down
    lambda s: (70 * math.cos(1.2 * s), 70 * math.sin(1.2 * s), -120),                        # round the coxa
    lambda s: (70 + 10 * math.cos(6.28 * s), 10 * math.sin(6.28 * s), -120 + 8 * math.sin(6.28 * s)),   # a loop
])
def test_small_target_steps_give_small_motor_steps(path):
    """Continuity: follow a path in 400 small steps. No motor may jump, and nothing may switch."""
    first = path(0)
    start = ik.solve(first, NEUTRAL, allow_switch=True)
    assert_solved(start, first, +1)
    pwm = start["pwm"]
    for s in np.linspace(0, 1, 401):
        result = ik.solve(path(s), pwm)
        assert_solved(result, path(s), +1)
        assert not result["switched"]
        assert max(abs(a - b) for a, b in zip(result["pwm"], pwm)) < 20          # under 2 degrees per step
        pwm = result["pwm"]


def test_closed_loop_comes_back_to_the_same_motors():
    """After going round a loop, the motors must be where they began: proof that nothing flipped on the way."""
    loop = [(70 + 10 * math.cos(a), 10 * math.sin(a), -120) for a in np.linspace(0, 2 * math.pi, 200)]
    pwm = first = ik.solve(loop[0], NEUTRAL, allow_switch=True)["pwm"]
    for target in loop:
        pwm = ik.solve(target, pwm)["pwm"]
    assert pwm == pytest.approx(first, abs=1e-6)


def test_dragging_random_paths_never_jumps():
    """Random walks in small steps from neutral. Refused targets leave the leg where it is; accepted ones move it a little.

    Near a flip point the motors must turn fast (that's what a singularity means), so the limit there is wider.
    """
    for seed in range(6):
        rng = random.Random(seed)
        pwm, target = NEUTRAL, foot_of(NEUTRAL)
        for _ in range(300):
            wish = target + np.array([rng.uniform(-1, 1) for _ in range(3)])
            result = ik.solve(wish, pwm)
            if not result["ok"]:
                continue
            near_flip = 0 in ik.configuration(sim.forward_kinematics(*pwm[1:], +1)["points"])
            radius = min(math.hypot(wish[0], wish[1]), math.hypot(target[0], target[1]))
            assert max(abs(a - b) for a, b in zip(result["pwm"][1:], pwm[1:])) < (200 if near_flip else 100)
            if radius > 5:                                    # near the coxa axis the coxa itself has to turn fast
                assert abs(result["pwm"][0] - pwm[0]) < 300
            pwm, target = result["pwm"], wish


def test_solving_does_not_change_anything():
    before = {k: v for k, v in vars(sim).items() if k.isupper()}
    start = [1500, 1500, 1500]
    ik.solve((30, 10, -90), start)
    assert start == [1500, 1500, 1500]
    assert all(vars(sim)[k] is v for k, v in before.items())


# ----------------------------------------------------------------------------- the window

@pytest.fixture
def window():
    """A drawn window for one test, closed again afterwards."""
    fig, parts = sim.build_window()
    fig.canvas.draw()
    yield parts["window"]
    plt.close(fig)


def mouse(window, name, axes, x, y):
    px, py = axes.transData.transform((x, y))                 # mm in the drawing -> pixels in the window
    window.fig.canvas.callbacks.process(name, MouseEvent(name, window.fig.canvas, px, py, 1))


def keys(window, *names):
    for name in names:
        window.fig.canvas.callbacks.process("key_press_event", KeyEvent("key_press_event", window.fig.canvas, name))


def click_text(window, words):
    """Click on a piece of text, like a user would."""
    box = next(t for a in window.fig.axes for t in a.texts if words in t.get_text()).get_window_extent()
    for name in ("button_press_event", "button_release_event"):
        window.fig.canvas.callbacks.process(
            name, MouseEvent(name, window.fig.canvas, (box.x0 + box.x1) / 2, (box.y0 + box.y1) / 2, 1))


def start_ik(window):
    click_text(window, "IK mode")
    window.fig.canvas.draw()


def panel(window, label):
    """The number texts of one panel row."""
    labels = [row for row, _ in sim.panel_rows(sim.forward_kinematics_3d(*NEUTRAL, +1))]
    return [column[labels.index(label)].get_text() for column in window.cells]


def test_switching_modes_does_not_move_the_leg(window):
    window.sliders["femur"].set_val(1400)
    before = window.pwms()
    start_ik(window)
    assert window.mode == "IK" and window.pwms() == before
    assert window.target == pytest.approx(tuple(foot_of(before)))
    assert not any(s.active for s in window.sliders.values())         # the program moves them now
    window.go_to(np.array(window.target) + (0.5, 0.3, 0))
    moved = window.pwms()
    assert moved != before
    click_text(window, "FK mode")
    assert window.mode == "FK" and window.pwms() == moved and window.target is None
    assert all(s.active for s in window.sliders.values())


def test_type_a_target(window):
    start_ik(window)
    mouse(window, "button_press_event", window.box_axes["X"], 0.5, 0.5)
    keys(window, "3", "1", "backspace", "0", "tab", "1", "0", "tab", "-", "9", "0", "enter")
    assert window.target == (30, 10, -90)
    assert window.pwms() == pytest.approx(ik.solve((30, 10, -90))["pwm"])
    assert panel(window, "IK target (mm)")[2:] == panel(window, "foot")[2:] == ["30.00", "10.00", "-90.00"]
    assert panel(window, "IK target to foot (mm)")[0] == "0.0000"
    assert panel(window, "IK error, whole us (mm)")[0] == "0.156"
    assert panel(window, "coxa (ch 0)")[2:4] == ["1684.35", "1684"]


def test_typing_rubbish_and_escape(window):
    start_ik(window)
    before = window.pwms()
    mouse(window, "button_press_event", window.box_axes["Y"], 0.5, 0.5)
    keys(window, "1", "-", ".", "q", "shift", "enter")
    assert "BAD TARGET" in window.status.get_text() and window.pwms() == before
    mouse(window, "button_press_event", window.box_axes["Y"], 0.5, 0.5)
    keys(window, "9", "escape")
    assert window.typed == {} and window.pwms() == before


def test_rejected_target_leaves_the_leg_and_shows_both_points(window):
    start_ik(window)
    before = window.pwms()
    window.go_to((300, 0, 0))
    assert window.pwms() == before
    assert "REJECTED (UNREACHABLE)" in window.status.get_text()
    for view, expected in [("side", (300, 0)), ("top", (300, 0)), ("3d", (300, 0, 0))]:
        mark = window.target_marks[view]
        data = mark.get_data_3d() if view == "3d" else mark.get_data()
        assert [float(v[0]) for v in data] == pytest.approx(expected)
    star = window.legs["3d"]["foot"].get_data_3d()
    assert [float(v[0]) for v in star] == pytest.approx(list(foot_of(before)))
    gap = math.dist(foot_of(before), (300, 0, 0))
    assert float(panel(window, "IK target to foot (mm)")[0]) == pytest.approx(gap, abs=1e-4)
    assert panel(window, "IK error, whole us (mm)")[0] == "---"


@pytest.mark.parametrize("view", ["side", "top"])
def test_dragging_a_target(window, view):
    start_ik(window)
    window.go_to((30, 10, -90))
    old_coxa, axes = window.pwms()[0], window.axes_of[view]
    full_redraws = []
    window.fig.canvas.mpl_connect("draw_event", full_redraws.append)
    a, b = ((31, -90), (36, -96)) if view == "side" else ((30, 10), (33, 15))
    mouse(window, "button_press_event", axes, *a)
    mouse(window, "motion_notify_event", axes, *b)
    assert window.target[2] == pytest.approx(b[1] if view == "side" else -90, abs=0.5)
    assert panel(window, "A")[0] == ""                        # blank while dragging ...
    mouse(window, "button_release_event", axes, *b)
    assert panel(window, "A")[0] != ""                        # ... and back afterwards
    assert math.dist(foot_of(window.pwms()), window.target) < LIMIT
    if view == "side":
        assert window.pwms()[0] == pytest.approx(old_coxa, abs=1e-6)     # the side view doesn't turn the coxa
    else:
        assert window.target[:2] == pytest.approx(b, abs=0.5)
    target = window.target
    mouse(window, "motion_notify_event", axes, *a)            # button is up: moving the mouse does nothing
    assert window.target == target
    assert full_redraws == [], "dragging must not redraw the whole window"


def test_mouse_and_keyboard_do_nothing_in_fk_mode(window):
    before = window.pwms()
    mouse(window, "button_press_event", window.ax_side, 31, -90)
    mouse(window, "button_press_event", window.box_axes["X"], 0.5, 0.5)
    keys(window, "5", "enter")
    assert window.pwms() == before and window.target is None


def test_switch_box_controls_switching(window):
    start, target = switch_example()
    for slider, pwm in zip(window.sliders.values(), start):
        slider.set_val(pwm)
    start_ik(window)
    window.go_to(target)
    assert "NEEDS SWITCH" in window.status.get_text() and window.pwms() == start
    click_text(window, "IK may")
    window.go_to(target)
    assert "switched configuration" in window.status.get_text()
    assert math.dist(foot_of(window.pwms()), target) < LIMIT


def test_reset_and_branch_in_ik_mode(window):
    start_ik(window)
    window.go_to((30, 10, -90))
    click_text(window, "Reset all")
    assert window.pwms() == NEUTRAL and window.target == pytest.approx(tuple(foot_of(NEUTRAL)))
    click_text(window, "branch -1")
    assert window.pwms() == NEUTRAL                           # changing the branch doesn't move the motors
    assert window.target == pytest.approx(tuple(foot_of(NEUTRAL, -1)))


def test_ik_mode_from_an_impossible_pose(window):
    window.sliders["femur"].set_val(1700)
    window.sliders["knee"].set_val(2300)
    start_ik(window)
    assert "impossible" in window.status.get_text() and window.target is None
    mouse(window, "button_press_event", window.ax_side, 31, -90)      # nothing to drag, and no crash
    mouse(window, "button_press_event", window.box_axes["X"], 0.5, 0.5)
    keys(window, "3", "0", "enter")
    assert window.pwms() == (1500, 1700, 2300)
    click_text(window, "Reset all")
    assert window.pwms() == NEUTRAL and window.target is not None


@pytest.mark.parametrize("size", [(15, 8.5), (12, 7)])
def test_fast_drawing_in_ik_mode_matches_a_full_redraw(window, size):
    window.fig.set_size_inches(*size)
    start_ik(window)

    def check():
        fast = np.array(window.fig.canvas.buffer_rgba())
        window.fig.canvas.draw()
        assert np.array_equal(fast, np.array(window.fig.canvas.buffer_rgba()))

    for target in [(30, 10, -90), (300, 0, 0), (40, -20, -100)]:
        window.go_to(target)
        check()
    mouse(window, "button_press_event", window.ax_side, 45, -100)
    mouse(window, "motion_notify_event", window.ax_side, 48, -104)
    check()
    mouse(window, "button_release_event", window.ax_side, 48, -104)
    check()
    mouse(window, "button_press_event", window.box_axes["Z"], 0.5, 0.5)
    keys(window, "-", "1", "2")
    check()


def test_whole_program_uses_one_copy_of_the_simulator(monkeypatch):
    """Start the real program. The window and the IK maths must share the same settings, not two copies."""
    import runpy
    built = []
    monkeypatch.setattr(sim, "build_window", lambda: built.append(1))
    monkeypatch.setattr(plt, "show", lambda: None)
    runpy.run_path(sim.__file__, run_name="__main__")
    assert built == [1] and ik.sim is sim


# ----------------------------------------------------------------------------- gaps found by breaking the code on purpose

def test_answers_that_fk_does_not_confirm_are_thrown_away(monkeypatch):
    """Let FK put the foot 0.01 mm elsewhere: then IK may not return anything."""
    real = sim.forward_kinematics_3d

    def shifted(*pwm_and_branch):
        r = real(*pwm_and_branch)
        if r["ok"]:
            r["points"]["foot"] = r["points"]["foot"] + (0.01, 0, 0)
        return r

    monkeypatch.setattr(sim, "forward_kinematics_3d", shifted)
    assert ik.all_solutions((30, 10, -90)) == []


def test_blocked_moves_are_refused():
    """solve() must really USE the path check: an accepted move is clear, and blocked ones do occur."""
    poses = list(random_poses(150, +1, seed=2))
    blocked = 0
    for (start, _), (_, r) in zip(poses, poses[1:]):
        result = ik.solve(r["points"]["foot"], start, allow_switch=True)
        if result["ok"]:
            assert ik.path_is_clear(start, result["pwm"], +1)
        else:
            assert_rejected(result, "PATH BLOCKED")
            blocked += 1
    assert blocked > 0


@pytest.mark.parametrize("pwm, expected", [((1500, 1700, 1800), False), ((1500, 1700, 1900), False), ((1500, 1300, 1620), True)])
def test_coupling_warning_away_from_neutral_femur(pwm, expected):
    """The rule is knee MINUS femur. With the femur at 1500 you can't tell plus from minus."""
    result = ik.solve(foot_of(pwm), pwm)
    assert result["pwm"] == pytest.approx(pwm, abs=1e-4)
    assert any("COUPLING" in w for w in result["warnings"]) == expected


def test_side_view_target_mark_is_on_the_foot_when_the_coxa_is_turned(window):
    start_ik(window)
    window.go_to((30, 10, -90))                               # coxa at 18 degrees
    mark = [float(v[0]) for v in window.target_marks["side"].get_data()]
    assert mark == pytest.approx([math.hypot(30, 10), -90])
