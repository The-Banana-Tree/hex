"""
Automated checks for run_fk_simulator.py.   Run (in the "hexapod simulations" folder):
    .venv\\Scripts\\python -m pytest -v

Each test checks one thing that MUST be true if the maths is right.
None of them prove the model matches the REAL leg. Only measuring the real leg can do that.
"""

import itertools                     # itertools.product = "every combination of these lists"

import matplotlib
matplotlib.use("Agg")                # draw into memory instead of opening a window (must come before pyplot)
import matplotlib.pyplot as plt
import numpy as np
import pytest

import run_fk_simulator as sim       # the simulator file, imported like a library

TOL = 1e-9                           # mm. Two floating-point numbers this close count as "equal".


def all_reachable_poses():
    """Every PWM pair on a 20 us grid over the slider ranges, both branches, reachable ones only."""
    femur = range(sim.FEMUR_PWM_RANGE[0], sim.FEMUR_PWM_RANGE[1] + 1, 20)
    knee = range(sim.KNEE_PWM_RANGE[0], sim.KNEE_PWM_RANGE[1] + 1, 20)
    for f, k, branch in itertools.product(femur, knee, (+1, -1)):
        r = sim.forward_kinematics(f, k, branch)
        if r["ok"]:
            yield r                  # "yield" hands out one pose at a time to the for-loop that uses it


# ----------------------------------------------------------------------------- angle conversion

def test_servo_angle_matches_firmware():
    """(PWM - 600) / 10, exactly like the firmware's estDeg()."""
    assert sim.servo_angle(600) == 0
    assert sim.servo_angle(1500) == 90
    assert sim.servo_angle(2400) == 180
    assert sim.servo_angle(1510) == pytest.approx(91)        # 10 us = 1 degree


def test_link_angle_is_zero_at_neutral_and_follows_direction():
    assert sim.link_angle(1500, -1) == 0                      # neutral = horizontal
    assert sim.link_angle(1500, +1) == 0
    assert sim.link_angle(1700, -1) == pytest.approx(-20)     # 200 us = 20 deg past neutral, turned DOWN
    assert sim.link_angle(1700, +1) == pytest.approx(+20)     # opposite mounting, turned UP
    assert sim.link_angle(1300, -1) == pytest.approx(+20)     # below neutral -> the other way


def test_direction_convention_bigger_pwm_moves_links_down():
    """With the chosen directions (-1), raising either PWM must move that link's end DOWN.
    This checks the code obeys the setting, NOT that the real servos turn that way."""
    base = sim.forward_kinematics(1500, 1500, +1)["points"]
    femur_up = sim.forward_kinematics(1600, 1500, +1)["points"]
    knee_up = sim.forward_kinematics(1500, 1600, +1)["points"]
    assert femur_up["P1"][1] < base["P1"][1]                  # femur end (P1) went down
    assert knee_up["A"][1] < base["A"][1]                     # crank end (A) went down


# ----------------------------------------------------------------------------- neutral geometry

def test_neutral_geometry():
    """At 1500/1500 both driven links are horizontal, the leg closes, no warnings, foot below the body."""
    r = sim.forward_kinematics(1500, 1500, +1)
    p = r["points"]
    assert r["femur_deg"] == 0 and r["crank_deg"] == 0
    assert p["P1"] == pytest.approx([sim.L_FEMUR, 0.0])      # femur straight out along +x
    assert p["A"] == pytest.approx([sim.L_CRANK, 25.0])      # crank straight out, 25 mm higher
    assert r["ok"] and r["warnings"] == []
    assert p["foot"][1] < 0


# ----------------------------------------------------------------------------- geometry is unchanged

# P0 and foot positions computed by the PREVIOUS version of the simulator (the old
# hexapod_simulation package) for the same link angles. If the circle-intersection or foot
# maths ever changes by accident, these stop matching.
# (femur_deg, crank_deg, branch, P0, foot)
GOLDEN = [
    (0, 0, +1, (117.270294339, 18.075866050), (20.556646041, -83.148983829)),
    (0, 0, -1, (90.260285087, -23.024724828), (144.802688598, 105.913734210)),
    (-20, -40, +1, (103.069372581, -10.917083823), (52.108753769, -141.312694678)),
    (-45, -60, +1, (82.919728196, -48.894649694), (14.549047764, -171.064408871)),
    (90, 20, +1, (12.823660585, 78.539484415), (-58.988838693, 198.718371693)),
    (-10, -70, +1, (73.658228103, -14.391410529), (212.664492412, -31.042491058)),
]


@pytest.mark.parametrize("femur, crank, branch, p0, foot", GOLDEN)   # runs this test once per GOLDEN row
def test_geometry_matches_previous_version(femur, crank, branch, p0, foot):
    r = sim.forward_kinematics_from_angles(femur, crank, branch)
    assert r["points"]["P0"] == pytest.approx(p0, abs=1e-6)
    assert r["points"]["foot"] == pytest.approx(foot, abs=1e-6)


def test_previous_version_impossible_poses_still_impossible():
    assert not sim.forward_kinematics_from_angles(30, 10, +1)["ok"]
    assert not sim.forward_kinematics_from_angles(-60, 20, -1)["ok"]


# ----------------------------------------------------------------------------- link lengths

def test_link_lengths_constant_everywhere():
    """Rigid links must keep their exact length in every reachable pose."""
    expected = {("M2", "M1"): 25.0, ("M1", "A"): sim.L_CRANK, ("A", "P0"): sim.L_LINK,
                ("M2", "P1"): sim.L_FEMUR, ("P0", "P1"): sim.L_TIBIA_LEVER,
                ("P1", "foot"): sim.L_TIBIA_FOOT, ("P0", "foot"): sim.L_TIBIA_LEVER + sim.L_TIBIA_FOOT}
    count = 0
    for r in all_reachable_poses():
        p = r["points"]
        for (a, b), length in expected.items():
            assert sim.distance(p[a], p[b]) == pytest.approx(length, abs=TOL), (a, b, r["pwm"])
        count += 1
    assert count > 1000, "the grid should contain plenty of reachable poses"


def test_p0_p1_foot_on_one_straight_line_with_p1_between():
    for r in all_reachable_poses():
        p = r["points"]
        u, v = p["P1"] - p["P0"], p["foot"] - p["P1"]
        assert abs(u[0] * v[1] - u[1] * v[0]) < 1e-7          # 2D cross product = 0 -> parallel
        assert np.dot(u, v) > 0                               # same direction -> P1 is between


# ----------------------------------------------------------------------------- circle intersection

def test_circle_intersection_3_4_5_triangle():
    """Radius-5 circles with centres 6 apart cross at (3, +4) and (3, -4)."""
    assert sim.circle_intersection((0, 0), 5, (6, 0), 5, +1) == pytest.approx([3, 4])    # +1 = left of c0 -> c1
    assert sim.circle_intersection((0, 0), 5, (6, 0), 5, -1) == pytest.approx([3, -4])


def test_circle_intersection_no_solution():
    assert sim.circle_intersection((0, 0), 1, (10, 0), 1, +1) is None     # too far apart
    assert sim.circle_intersection((0, 0), 10, (1, 0), 1, +1) is None     # one inside the other


def test_branches_are_mirror_images_about_a_p1():
    r1 = sim.forward_kinematics(1500, 1500, +1)["points"]
    r2 = sim.forward_kinematics(1500, 1500, -1)["points"]
    a, p1 = r1["A"], r1["P1"]
    mid = (r1["P0"] + r2["P0"]) / 2                           # halfway between the two P0s ...
    u = (p1 - a) / np.linalg.norm(p1 - a)
    off_line = (mid - a) - np.dot(mid - a, u) * u             # ... must lie ON the line A-P1
    assert np.linalg.norm(off_line) < 1e-9


# ----------------------------------------------------------------------------- warnings

def test_impossible_pose_detected():
    r = sim.forward_kinematics_from_angles(-90, 90, +1)       # femur straight down, crank straight up
    assert not r["ok"]
    assert r["points"]["P0"] is None and r["points"]["foot"] is None
    assert any("IMPOSSIBLE" in w for w in r["warnings"])


def test_singularity_warning_near_full_stretch():
    for crank in np.arange(0, -120, -0.01):                   # sweep the crank downwards
        r = sim.forward_kinematics_from_angles(-20.0, crank, +1)
        if r["ok"] and sim.D_MAX - r["d_ap1"] < 0.5:
            assert any("SINGULARITY" in w for w in r["warnings"])
            return
    pytest.fail("the sweep never got near full stretch")


# ----------------------------------------------------------------------------- the window

def test_window_builds_and_controls_work():
    """Build the window off-screen, move the sliders, switch branch: nothing may crash."""
    fig, parts = sim.build_window()
    fig.canvas.draw()                                         # a full draw also takes the background snapshot
    numbers_x, numbers_y = parts["numbers"]

    parts["femur_slider"].set_val(1700)
    assert numbers_x[1].get_text() == "110.0"                 # femur servo angle cell updated in place
    assert numbers_y[1].get_text() == "-20.0"                 # femur link angle cell
    parts["knee_slider"].set_val(2300)                        # 1700/2300 is impossible in this model
    assert "IMPOSSIBLE" in parts["status"].get_text()
    parts["branch_buttons"].set_active(1)                     # switch to branch -1
    parts["femur_slider"].set_val(600)                        # extremes must not crash
    parts["knee_slider"].set_val(2400)
    parts["femur_slider"].set_val(1500)
    parts["knee_slider"].set_val(1500)
    assert "reachable" in parts["status"].get_text()
    assert "NOT verified mechanically safe" in parts["status"].get_text()
    fig.canvas.draw()
    plt.close(fig)


# ----------------------------------------------------------------------------- full 10 us validation

def test_full_validation_sweep():
    """Run every check in validate_fk.py on the full 10 us grid (takes several seconds)."""
    import validate_fk
    checks, _status, _results = validate_fk.run_all_checks()
    for name, passed, text in checks:
        assert passed, (name, text)


# ============================================================================= 3D: coxa rotation

COXA_PWMS = [600, 900, 1270, 1500, 1830, 2100, 2400]          # a spread over the whole coxa range, both ends included
OFFSETS = [(0, 0, 0), (40, 0, 0), (0, 15, 0), (0, 0, 30), (40, -15, 30)]   # made-up values, only for testing the maths


def set_offsets(monkeypatch, offsets):
    """Change the coxa offsets for ONE test. pytest's monkeypatch puts them back afterwards."""
    for name, value in zip(("COXA_OFFSET_X", "COXA_OFFSET_Y", "COXA_OFFSET_Z"), offsets):
        monkeypatch.setattr(sim, name, value)


def some_poses(step=100):
    """Femur/knee/branch combinations on a coarse grid, impossible ones INCLUDED."""
    return itertools.product(range(600, 2101, step), range(900, 2401, step), (+1, -1))


def test_coxa_angle_and_direction(monkeypatch):
    """Coxa angle = direction * (PWM - 1500) / 10, checked against hand-worked numbers."""
    for direction in (+1, -1):
        monkeypatch.setattr(sim, "COXA_DIRECTION", direction)
        for pwm, degrees in [(600, -90), (1500, 0), (1510, 1), (2400, 90)]:
            assert sim.forward_kinematics_3d(pwm, 1500, 1500, +1)["coxa_deg"] == pytest.approx(direction * degrees)


def test_3d_rotates_in_the_configured_direction(monkeypatch):
    monkeypatch.setattr(sim, "COXA_DIRECTION", +1)
    assert sim.forward_kinematics_3d(1600, 1500, 1500, +1)["points"]["P1"][1] > 0    # +1: towards +Y
    monkeypatch.setattr(sim, "COXA_DIRECTION", -1)
    assert sim.forward_kinematics_3d(1600, 1500, 1500, +1)["points"]["P1"][1] < 0    # -1: towards -Y


@pytest.mark.parametrize("offsets", OFFSETS)
def test_3d_link_lengths_height_and_axis_distance(monkeypatch, offsets):
    """The three things a rotating door can't change: link lengths, heights, distances from the hinge."""
    set_offsets(monkeypatch, offsets)
    links = {("M2", "M1"): 25.0, ("M1", "A"): 61.958, ("A", "P0"): 55.744, ("M2", "P1"): 100.0,
             ("P0", "P1"): 25.0, ("P1", "foot"): 115.0, ("P0", "foot"): 140.0}
    count = 0
    for femur, knee, branch in some_poses():
        flat = sim.forward_kinematics(femur, knee, branch)["points"]
        for coxa in COXA_PWMS:
            r = sim.forward_kinematics_3d(coxa, femur, knee, branch)
            if not r["ok"]:
                continue
            p = r["points"]
            for (a, b), length in links.items():
                assert sim.distance(p[a], p[b]) == pytest.approx(length, abs=TOL)
            for name, (x, y) in flat.items():                 # every joint, not just the foot
                assert p[name][2] == pytest.approx(offsets[2] + y, abs=TOL)                        # height
                radius = np.hypot(offsets[0] + x, offsets[1])   # distance from the axis, from the 2D leg
                assert np.hypot(p[name][0], p[name][1]) == pytest.approx(radius, abs=TOL)
            assert r["foot_radius"] == pytest.approx(np.hypot(offsets[0] + flat["foot"][0], offsets[1]), abs=TOL)
            count += 1
    assert count > 500


def test_zero_coxa_and_zero_offsets_reproduce_2d(monkeypatch):
    set_offsets(monkeypatch, (0, 0, 0))
    for femur, knee, branch in some_poses():
        r = sim.forward_kinematics_3d(1500, femur, knee, branch)
        for name, flat in sim.forward_kinematics(femur, knee, branch)["points"].items():
            p = r["points"][name]
            if flat is None:
                assert p is None
            else:
                assert list(p) == [flat[0], 0.0, flat[1]]     # exactly equal: x -> X, 0 -> Y, y -> Z


@pytest.mark.parametrize("offsets", OFFSETS)
def test_plus_and_minus_90_degrees(monkeypatch, offsets):
    """A quarter turn sends (out, side) to (-side, out); a backwards quarter turn to (side, -out)."""
    set_offsets(monkeypatch, offsets)
    ox, oy, oz = offsets
    flat = sim.forward_kinematics(1500, 1500, +1)["points"]
    for name, (x, y) in flat.items():
        assert sim.planar_to_3d((x, y), +90) == pytest.approx([-oy, ox + x, oz + y], abs=TOL)
        assert sim.planar_to_3d((x, y), -90) == pytest.approx([oy, -(ox + x), oz + y], abs=TOL)


def test_neutral_foot_at_90_degrees_by_number(monkeypatch):
    """The whole chain against fixed numbers: the known neutral foot, turned a quarter turn."""
    set_offsets(monkeypatch, (0, 0, 0))
    monkeypatch.setattr(sim, "COXA_DIRECTION", +1)
    assert sim.forward_kinematics_3d(2400, 1500, 1500, +1)["points"]["foot"] == pytest.approx(
        [0, 20.556646041, -83.148983829], abs=1e-6)
    assert sim.forward_kinematics_3d(600, 1500, 1500, +1)["points"]["foot"] == pytest.approx(
        [0, -20.556646041, -83.148983829], abs=1e-6)


def test_mounting_offsets_by_hand(monkeypatch):
    set_offsets(monkeypatch, (40, 15, 30))
    assert sim.planar_to_3d((100, 0), 0) == pytest.approx([140, 15, 30])     # at neutral the offsets just add
    # 30 degrees: cos = sqrt(3)/2, sin = 1/2
    c, s = np.sqrt(3) / 2, 0.5
    assert sim.planar_to_3d((100, -20), 30) == pytest.approx([140 * c - 15 * s, 140 * s + 15 * c, 10])


@pytest.mark.parametrize("offsets", OFFSETS)
def test_coxa_never_changes_reachability_or_warnings(monkeypatch, offsets):
    set_offsets(monkeypatch, offsets)
    for femur, knee, branch in some_poses():
        flat = sim.forward_kinematics(femur, knee, branch)
        at_neutral = sim.forward_kinematics_3d(1500, femur, knee, branch)
        for coxa in COXA_PWMS:
            r = sim.forward_kinematics_3d(coxa, femur, knee, branch)
            assert r["ok"] == flat["ok"]
            assert r["planar"]["warnings"] == flat["warnings"]              # the 2D result is passed on untouched
            assert r["warnings"][:len(flat["warnings"])] == flat["warnings"]   # and the old warnings are all kept
            assert r["warnings"] == at_neutral["warnings"]
            assert (r["points"]["foot"] is None) == (not flat["ok"])


def test_in_line_warnings_match_the_validator():
    """The simulator's two new in-line warnings must agree with validate_fk.py's own rule at every pose."""
    import validate_fk
    assert sim.IN_LINE_WARN_DEG == validate_fk.IN_LINE_DEG
    limit = np.sin(np.radians(validate_fk.IN_LINE_DEG))
    seen = {"CRANK": 0, "LEG": 0}
    for flat in all_reachable_poses():
        text = " ".join(sim.extra_singularity_warnings(flat))
        for word, joints in [("CRANK", ("M1", "A", "P0")), ("LEG", ("M2", "P1", "foot"))]:
            expected = abs(validate_fk.bend(flat["points"], *joints)) < limit
            assert (word + " SINGULARITY" in text) == expected, flat["pwm"]
            seen[word] += expected
    assert min(seen.values()) > 10, "the grid should contain both kinds"


@pytest.mark.parametrize("foot_x, offsets, expected", [
    (0.0, (0, 0, 0), "on the coxa axis"),
    (4.9, (0, 0, 0), "on the coxa axis"),
    (-4.9, (0, 0, 0), "on the coxa axis"),
    (5.1, (0, 0, 0), None),
    (-40.0, (40, 0, 0), "on the coxa axis"),          # the offset moves the place where it happens
    (0.0, (40, 0, 0), None),
    (0.0, (0, 15, 0), "level with the coxa axis"),    # with a sideways offset the foot can't reach the axis,
    (5.1, (0, 15, 0), None),                          # but the singularity is still there
])
def test_coxa_axis_singularity_rule(monkeypatch, foot_x, offsets, expected):
    """Place the foot by hand. The other joints are a normal pose, so no other warning appears."""
    set_offsets(monkeypatch, offsets)
    flat = sim.forward_kinematics(1500, 1500, +1)
    flat["points"]["foot"] = np.array([foot_x, -83.0])
    warnings = sim.extra_singularity_warnings(flat)
    assert len(warnings) == (expected is not None)
    if expected:
        assert expected in warnings[0]


def test_foot_on_coxa_axis_is_not_moved_by_the_coxa(monkeypatch):
    """Put the coxa axis exactly through the foot: turning the coxa must leave the foot where it is."""
    foot_x, foot_y = sim.forward_kinematics(1500, 1500, +1)["points"]["foot"]
    set_offsets(monkeypatch, (-foot_x, 0, 0))
    for coxa in COXA_PWMS:
        r = sim.forward_kinematics_3d(coxa, 1500, 1500, +1)
        assert r["points"]["foot"] == pytest.approx([0, 0, foot_y], abs=TOL)
        assert any("on the coxa axis" in w for w in r["warnings"])


@pytest.mark.parametrize("offsets", OFFSETS)
def test_3d_determinant_formula_by_nudging_the_servos(monkeypatch, offsets):
    """Check  det(3D) = -(COXA_OFFSET_X + foot_x) * det(2D)  without using any of the formulas.

    Nudge each of the three servo angles a tiny bit and see how the foot moves. That gives three
    arrows. The volume of the box they span is det(3D): zero = all arrows in one plane = singular.
    """
    set_offsets(monkeypatch, offsets)
    tiny = 1e-3                                               # degrees
    tested = 0
    for femur, knee, branch in some_poses(step=150):
        flat = sim.forward_kinematics(femur, knee, branch)
        if not flat["ok"] or flat["warnings"]:
            continue

        def foot2(df, dk):                                    # 2D foot after a nudge of the femur and crank angles
            return sim.forward_kinematics_from_angles(
                flat["femur_deg"] + df, flat["crank_deg"] + dk, branch)["points"]["foot"]

        for coxa in (-70, 0, 35):
            move_coxa = sim.planar_to_3d(foot2(0, 0), coxa + tiny) - sim.planar_to_3d(foot2(0, 0), coxa - tiny)
            move_femur = sim.planar_to_3d(foot2(tiny, 0), coxa) - sim.planar_to_3d(foot2(-tiny, 0), coxa)
            move_knee = sim.planar_to_3d(foot2(0, tiny), coxa) - sim.planar_to_3d(foot2(0, -tiny), coxa)
            per_rad = 2 * np.radians(tiny)                    # movement -> movement per radian
            det3 = np.linalg.det(np.array([move_coxa, move_femur, move_knee]) / per_rad)
            u, v = (foot2(tiny, 0) - foot2(-tiny, 0)) / per_rad, (foot2(0, tiny) - foot2(0, -tiny)) / per_rad
            det2 = u[0] * v[1] - u[1] * v[0]
            expected = -(offsets[0] + flat["points"]["foot"][0]) * det2
            assert det3 == pytest.approx(expected, rel=1e-5, abs=1e-2)
            tested += 1
    assert tested > 100


# ----------------------------------------------------------------------------- the 3D window

@pytest.fixture
def window():
    """A drawn window for one test, closed again afterwards."""
    fig, parts = sim.build_window()
    fig.canvas.draw()
    yield fig, parts
    plt.close(fig)


def test_every_slider_updates_all_views_and_numbers(window):
    """Each view must show exactly what the FK says after moving any slider."""
    fig, parts = window
    full_draws = []
    fig.canvas.mpl_connect("draw_event", full_draws.append)   # counts full-window redraws
    for slider, pwm in [("coxa_slider", 1800), ("femur_slider", 1400), ("knee_slider", 1600), ("coxa_slider", 600)]:
        parts[slider].set_val(pwm)
        r = sim.forward_kinematics_3d(parts["coxa_slider"].val, parts["femur_slider"].val, parts["knee_slider"].val, +1)
        for name, (start, end, _, _) in sim.LINKS.items():
            p, q = r["points"][start], r["points"][end]
            a, b = r["planar"]["points"][start], r["planar"]["points"][end]
            assert np.allclose(parts["views"]["3d"]["lines"][name].get_data_3d(), np.column_stack([p, q]))
            assert np.allclose(parts["views"]["top"]["lines"][name].get_data(), np.column_stack([p[:2], q[:2]]))
            assert np.allclose(parts["views"]["side"]["lines"][name].get_data(), np.column_stack([a, b]))
        for row, joint in enumerate(sim.JOINT_NAMES, start=6):
            shown = [float(column[row].get_text()) for column in parts["numbers_3d"]]
            assert shown == pytest.approx(list(r["points"][joint]), abs=0.00501)     # rounded to 2 decimals
    assert full_draws == [], "moving a slider must not redraw the whole window"


def test_reset_puts_all_three_motors_at_neutral(window):
    _fig, parts = window
    names = ["coxa_slider", "femur_slider", "knee_slider"]
    for name in names:
        parts[name].set_val(1800)
    parts["on_reset"](None)
    assert [parts[name].val for name in names] == [1500, 1500, 1500]
    assert parts["numbers"][1][3].get_text() == "+0.0"        # the panel was updated too


@pytest.mark.parametrize("size", [(15, 8.5), (12, 7)])        # normal window, and a shrunken one
def test_fast_drawing_gives_the_same_picture_as_a_full_redraw(window, size):
    """Repainting only the changed tiles must leave no old scraps behind. Covers green, orange, red, both branches."""
    fig, parts = window
    fig.set_size_inches(*size)
    fig.canvas.draw()
    for coxa, femur, knee, branch in [(1800, 1400, 1500, 0), (1800, 1270, 1370, 0), (600, 1700, 2300, 0), (2400, 1500, 1500, 1)]:
        parts["branch_buttons"].set_active(branch)
        fig.canvas.draw()
        for name, pwm in [("coxa_slider", coxa), ("femur_slider", femur), ("knee_slider", knee)]:
            parts[name].set_val(pwm)
        fast = np.array(fig.canvas.buffer_rgba())             # np.array makes a copy of the picture
        fig.canvas.draw()
        assert np.array_equal(fast, np.array(fig.canvas.buffer_rgba())), (coxa, femur, knee, branch)


def test_controls_work_when_nobody_keeps_the_window_parts():
    """Regression test. The program calls build_window() and ignores what it returns.

    The buttons used to be deleted by Python then: visible, but dead. So do the same here, force
    Python to clean up, and click with a (simulated) real mouse instead of calling the functions.
    """
    import gc
    from matplotlib.backend_bases import MouseEvent

    sim.build_window()                                        # exactly like the program: keep nothing
    gc.collect()                                              # delete everything nobody holds on to, right now
    fig = plt.gcf()
    fig.canvas.draw()

    def find_text(words):
        """The text object on the screen that contains these words."""
        return next(t for axes in fig.axes for t in axes.texts if words in t.get_text())

    def click(x, y):
        for name in ("button_press_event", "button_release_event"):
            fig.canvas.callbacks.process(name, MouseEvent(name, fig.canvas, x, y, 1))

    def middle(box):
        return (box.x0 + box.x1) / 2, (box.y0 + box.y1) / 2

    def pwms():
        """The three values the sliders show."""
        return [t.get_text() for axes in fig.axes for t in axes.texts if t.get_text().endswith(" us")]

    labels = ["Coxa PWM", "Femur PWM", "Knee PWM"]
    for label in labels:                                      # click at 3/4 of every slider
        box = find_text(label).axes.bbox
        click(box.x0 + 0.75 * box.width, (box.y0 + box.y1) / 2)
    assert "1500 us" not in pwms() and len(pwms()) == 3       # all three sliders moved

    click(*middle(find_text("Reset all").axes.bbox))          # the reset button
    assert pwms() == ["1500 us"] * 3

    tibia = next(line for axes in fig.axes if axes.get_title().startswith("Side")
                 for line in axes.lines if line.get_label().startswith("tibia P1"))
    before = np.array(tibia.get_data())
    click(*middle(find_text("branch -1").get_window_extent()))   # the branch selector
    assert not np.allclose(before, np.array(tibia.get_data()))
    plt.close(fig)
