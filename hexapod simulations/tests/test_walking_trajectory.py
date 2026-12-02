"""
Automated checks for walking_trajectory.py.   Run:  .venv\\Scripts\\python -m pytest -v

They prove that the planned walk is consistent with the FK and IK maths. They do NOT prove it's
mechanically safe or that the real leg would follow it.
"""

import csv
import gc
import math
from dataclasses import replace

import matplotlib
matplotlib.use("Agg")                # draw into memory instead of opening a window
import matplotlib.pyplot as plt
import numpy as np
import pytest
from matplotlib.backend_bases import MouseEvent

import inverse_kinematics as ik
import run_fk_simulator as sim
import walking_trajectory as wt

WALK = wt.Walk()
GOOD = [WALK, wt.Walk(direction_deg=0), wt.Walk(direction_deg=45), wt.Walk(direction_deg=-90), wt.Walk(ground_z=-130),
        wt.Walk(stance_to_swing=3, cycle_time=14), wt.Walk(step_length=10, step_height=10, cycle_time=4),
        wt.Walk(branch=-1), wt.Walk(nominal_xy=(50, 5))]
SHAPES = [WALK, wt.Walk(stance_to_swing=0.5), wt.Walk(stance_to_swing=4, cycle_time=3), wt.Walk(direction_deg=200)]


@pytest.fixture(scope="module")      # scope="module": plan once, use the result in many tests
def result():
    r = wt.plan(WALK)
    assert r["ok"], r["problems"]
    return r


def position(walk, t):
    return wt.foot_path(walk, (45, 0), t)[0]


def velocity(walk, t):
    return wt.foot_path(walk, (45, 0), t)[1]


# ----------------------------------------------------------------------------- the path

def test_smooth_ramp():
    assert [wt.smooth(s) for s in (0, 0.5, 1)] == [0, 0.5, 1]
    assert wt.smooth_slope(0) == wt.smooth_slope(1) == 0


def test_worked_example_from_the_readme():
    assert wt.phase_times(WALK) == (4, 4)
    assert wt.along_and_up(WALK, 0)[:4] == (15, 0, -7.5, 0)             # front of the step, moving with the ground
    assert wt.along_and_up(WALK, 2)[:2] == (0, 0)
    assert wt.along_and_up(WALK, 6)[:2] == pytest.approx((0, 20))       # halfway the swing: in the middle, 20 mm up


@pytest.mark.parametrize("ratio", [0.5, 1, 3])
def test_phase_times_have_the_chosen_ratio(ratio):
    stance, swing = wt.phase_times(wt.Walk(stance_to_swing=ratio))
    assert stance / swing == pytest.approx(ratio) and stance + swing == pytest.approx(8)


@pytest.mark.parametrize("walk", SHAPES)
def test_position_and_velocity_are_continuous_at_the_transitions(walk):
    """Compare just before and just after lift-off and landing. Landing is also where the cycle repeats."""
    stance, _ = wt.phase_times(walk)
    tiny = 1e-7
    for moment in (stance, walk.cycle_time, 2 * walk.cycle_time, walk.cycle_time + stance):
        assert position(walk, moment - tiny) == pytest.approx(position(walk, moment + tiny), abs=1e-4)
        assert velocity(walk, moment - tiny) == pytest.approx(velocity(walk, moment + tiny), abs=1e-3)
    assert wt.foot_path(walk, (45, 0), stance - tiny)[2] == "stance"
    assert wt.foot_path(walk, (45, 0), stance + tiny)[2] == "swing"


@pytest.mark.parametrize("walk", SHAPES)
def test_acceleration_is_continuous_at_the_transitions(walk):
    stance, _ = wt.phase_times(walk)
    h = 1e-7                          # tiny, because in a fast swing the acceleration itself changes fast
    for moment in (stance, walk.cycle_time):
        before = (velocity(walk, moment - h) - velocity(walk, moment - 2 * h)) / h
        after = (velocity(walk, moment + 2 * h) - velocity(walk, moment + h)) / h
        assert before == pytest.approx(after, abs=0.1)


@pytest.mark.parametrize("walk", SHAPES)
def test_velocity_formula_matches_the_movement(walk):
    """Speed = change of position / time, checked by nudging the time. Uses none of the speed formulas."""
    h = 1e-6
    for t in np.linspace(0.013, walk.cycle_time * 0.997, 97):
        nudged = (position(walk, t + h) - position(walk, t - h)) / (2 * h)
        assert velocity(walk, t) == pytest.approx(nudged, abs=1e-4)


@pytest.mark.parametrize("walk", SHAPES)
def test_shape_of_the_cycle(walk):
    """Stance: on the ground, constant backward speed. Swing: above the ground, up to exactly the step height."""
    stance, _ = wt.phase_times(walk)
    d = math.radians(walk.direction_deg)
    forward = np.array([math.cos(d), math.sin(d), 0])
    heights = []
    for t in np.linspace(0, walk.cycle_time, 401)[:-1]:
        p, v, phase = wt.foot_path(walk, (45, 0), t)
        if phase == "stance":
            assert p[2] == walk.ground_z
            assert v == pytest.approx(-walk.step_length / stance * forward)
        else:
            assert p[2] >= walk.ground_z
            heights.append(p[2] - walk.ground_z)
        sideways = (p[0] - 45) * -math.sin(d) + p[1] * math.cos(d)
        assert sideways == pytest.approx(0, abs=1e-9)                    # never off the walking line
    assert max(heights) <= walk.step_height + 1e-9
    assert wt.along_and_up(walk, stance + (walk.cycle_time - stance) / 2)[1] == pytest.approx(walk.step_height)
    front, back = position(walk, 0), position(walk, stance)
    assert front - back == pytest.approx(walk.step_length * forward)


# ----------------------------------------------------------------------------- accepted plans

@pytest.mark.parametrize("walk", GOOD)
def test_accepted_plan_is_right_at_every_sample(walk):
    """Everything is recalculated here with a fresh FK, from nothing but the PWM values."""
    r = wt.plan(walk)
    assert r["ok"], r["problems"]
    assert len(r["samples"]) == wt.sample_count(walk)
    for i, s in enumerate(r["samples"]):
        assert s["t"] == pytest.approx(i * walk.cycle_time / len(r["samples"]))
        assert s["target"] == pytest.approx(wt.foot_path(walk, r["middle"], s["t"])[0])
        for pwm, limit in [(s["pwm"], 0.001), (s["command"], 2.0)]:      # exact, and rounded to whole us
            fk = sim.forward_kinematics_3d(*pwm, walk.branch)
            assert math.dist(fk["points"]["foot"], s["target"]) < limit
            for value, (low, high) in zip(pwm, ik.pwm_ranges()):
                assert low <= value <= high
            assert -300 <= pwm[2] - pwm[1] <= 300                        # the firmware's coupling window
        fk = sim.forward_kinematics_3d(*s["pwm"], walk.branch)
        assert fk["warnings"] == []                                      # no singularity anywhere
        assert ik.configuration(fk["planar"]["points"]) == r["configuration"]
        assert 0 not in r["configuration"]
        assert all(isinstance(v, int) for v in s["command"])


@pytest.mark.parametrize("walk", GOOD)
def test_motors_are_smooth_and_the_cycle_closes(walk):
    r = wt.plan(walk)
    pwms = np.array([s["pwm"] for s in r["samples"]])
    steps = np.diff(np.vstack([pwms, pwms[:1]]), axis=0)                 # includes the step from the last to the first
    assert np.max(np.abs(steps)) <= wt.MAX_PWM_STEP_US
    speed = steps / 10 / r["dt"]
    assert np.max(np.abs(speed)) <= wt.MAX_SPEED_DEG_S
    assert np.max(np.abs(np.diff(np.vstack([speed, speed[:1]]), axis=0))) / r["dt"] <= wt.MAX_ACCEL_DEG_S2
    assert r["speed"] == pytest.approx(speed)
    assert r["max_speed"] == pytest.approx(np.max(np.abs(speed), axis=0))


def test_between_samples(result):
    """The foot also stays near the path BETWEEN the samples, where the motors simply move evenly."""
    worst = 0
    for t in np.linspace(0, 8, 1500):
        pwm, points = wt.pose_at(result, t)
        worst = max(worst, math.dist(points["foot"], wt.foot_path(WALK, result["middle"], t)[0]))
    assert worst < 0.05
    assert result["max_halfway_error"] <= worst + 1e-3


def test_pose_at_repeats_and_hits_the_samples(result):
    for i in (0, 1, 77, len(result["samples"]) - 1):
        s = result["samples"][i]
        assert wt.pose_at(result, s["t"] + 1e-9)[0] == pytest.approx(s["pwm"], abs=1e-3)
        assert wt.pose_at(result, s["t"] + 8 * 5)[0] == pytest.approx(s["pwm"], abs=1e-3)      # five cycles later


def test_nominal_place_is_comfortable(result):
    (x, y), answer = wt.choose_middle(WALK)
    assert (x, y) == result["middle"] == (45, 0)
    assert answer["fk"]["warnings"] == [] and not answer["outside"]
    best = wt.comfort(answer["fk"], answer["pwm"])
    assert best > 10 and result["min_comfort"] > 5
    for other in range(10, 216, 5):                                      # nowhere on the line is more comfortable
        for s in wt.usable_answers((other, 0, -100), +1):
            assert wt.comfort(s["fk"], s["pwm"]) <= best


def test_comfort_drops_to_zero_at_trouble():
    """Poses with a warning must never look comfortable."""
    for femur in range(600, 2101, 50):
        for knee in range(900, 2401, 50):
            fk = sim.forward_kinematics_3d(1500, femur, knee, +1)
            if fk["ok"]:
                score = wt.comfort(fk, (1500, femur, knee))
                if abs(knee - femur) > 300 or any("POOR" in w for w in fk["warnings"]):
                    assert score <= 0.01
                elif fk["warnings"]:
                    assert score <= 5.01                                 # inside the 5 deg / 5 mm / 2 mm margins


def test_planning_changes_nothing_in_fk_and_ik():
    before = [{k: v for k, v in vars(m).items() if k.isupper()} for m in (sim, ik)]
    wt.plan(WALK)
    for module, old in zip((sim, ik), before):
        assert all(getattr(module, k) == v for k, v in old.items())


# ----------------------------------------------------------------------------- rejected plans

def assert_rejected(walk, words):
    r = wt.plan(walk)
    assert not r["ok"] and r["samples"] == []                            # never a partial trajectory
    assert words in " ".join(r["problems"]), r["problems"]


@pytest.mark.parametrize("walk, words", [
    (wt.Walk(ground_z=-250), "no usable nominal"),
    (wt.Walk(nominal_xy=(300, 0)), "no usable nominal"),
    (wt.Walk(nominal_xy=(2, 0)), "no usable nominal"),                   # on the coxa axis
    (wt.Walk(cycle_time=2), "speed"),
    (wt.Walk(samples=40), "PWM jumps"),
])
def test_rejected(walk, words):
    assert_rejected(walk, words)


def test_a_step_that_leaves_the_workspace():
    r = wt.plan(wt.Walk(step_length=150, cycle_time=60))                 # slow enough, but much too long
    assert not r["ok"] and r["samples"] == [] and "speed" not in " ".join(r["problems"])


def test_one_bad_moment_rejects_everything():
    """Lift the foot so high that only the top of the swing is a problem: nothing at all may be left."""
    low = wt.Walk(step_height=10, cycle_time=20)
    assert wt.plan(low)["ok"]
    assert_rejected(replace(low, step_height=100), "(swing)")


@pytest.mark.parametrize("field", ["step_length", "step_height", "cycle_time", "stance_to_swing"])
@pytest.mark.parametrize("value", [0, -1, math.nan, math.inf])
def test_bad_numbers(field, value):
    assert_rejected(replace(WALK, **{field: value}), field)


@pytest.mark.parametrize("change", [dict(direction_deg=math.nan), dict(ground_z=math.inf), dict(samples=10), dict(samples=50.5),
                                    dict(branch=0), dict(nominal_xy=(1, 2, 3)), dict(nominal_xy=(math.nan, 0))])
def test_bad_settings(change):
    assert_rejected(replace(WALK, **change), next(iter(change)))


def fake_result(**changes):
    """A correct IK result, with some entries changed on purpose."""
    pwm = (1500, 1480, 1400)
    fk = sim.forward_kinematics_3d(*pwm, +1)
    target = fk["points"]["foot"]
    good = {"ok": True, "warnings": [], "pwm": pwm, "command_pwm": pwm, "branch": +1, "fk": fk, "status": "", "reason": ""}
    return target, {**good, **changes}, ik.configuration(fk["planar"]["points"])


def test_sample_check_accepts_a_good_result():
    assert wt.sample_problem(*fake_result()) is None


@pytest.mark.parametrize("changes", [
    dict(ok=False, status="UNREACHABLE"),
    dict(warnings=["LEG SINGULARITY: x"]),
    dict(pwm=(1500, 1480, 1410)),                                        # FK puts the foot somewhere else
    dict(command_pwm=(1500, 1480, 1800)),                                # coupling
    dict(command_pwm=(1500, 2101, 2101)),                                # out of range
    dict(command_pwm=(2401, 1480, 1400)),
    dict(command_pwm=(1500, 1700, 2300)),                                # impossible pose
])
def test_sample_check_refuses(changes):
    assert wt.sample_problem(*fake_result(**changes)) is not None


def test_sample_check_refuses_another_configuration():
    target, r, (leg, crank) = fake_result()
    assert "configuration" in wt.sample_problem(target, r, (leg, -crank))


def test_coupling_rule_can_be_switched_off(monkeypatch):
    far = wt.Walk(nominal_xy=(120, 0), step_length=10, step_height=10)
    assert not wt.plan(far)["ok"]
    monkeypatch.setattr(wt, "CHECK_COUPLING", False)
    assert wt.plan(far)["ok"]


def test_motion_check_finds_a_jump_anywhere():
    """A smooth ring of PWM values is fine. One value out of place must be found, also at the seam."""
    ring = [(1500 + 50 * math.sin(a), 1500.0, 1500.0) for a in np.linspace(0, 2 * math.pi, 100, endpoint=False)]
    assert wt.check_motion(ring, 0.05) == []
    for place in (0, 50, 99):
        bad = [list(p) for p in ring]
        bad[place][2] += 25
        problems = " ".join(wt.check_motion(bad, 0.05))
        assert "knee: speed" in problems and "knee: PWM jumps" in problems and "coxa" not in problems
    zigzag = [(1500.0 + 9 * (i % 2), 1500.0, 1500.0) for i in range(100)]          # small steps, but shaking
    assert wt.check_motion(zigzag, 0.03)[0].startswith("coxa: acceleration")


@pytest.mark.parametrize("which", ["pwm", "not closing"])
def test_plan_uses_its_own_checks(monkeypatch, which):
    """Sabotage the IK: plan() must notice it instead of trusting it."""
    real, calls = ik.solve, []

    def sabotaged(target, current_pwm=(1500, 1500, 1500), branch=+1, allow_switch=False):
        assert not allow_switch                                          # the plan may never ask for a switch
        calls.append(1)
        r = real(target, current_pwm, branch)
        if which == "pwm" and len(calls) == 100:
            r["pwm"] = (r["pwm"][0] + 1, *r["pwm"][1:])
        if which == "not closing" and len(calls) == 20 + wt.sample_count(WALK) + 1:
            r["pwm"] = (r["pwm"][0] + 0.01, *r["pwm"][1:])               # 0.0008 mm: small enough for FK not to mind
        return r

    monkeypatch.setattr(ik, "solve", sabotaged)
    assert_rejected(WALK, "FK doesn't" if which == "pwm" else "don't return")


# ----------------------------------------------------------------------------- CSV

def test_csv(result, tmp_path):
    path = wt.export_csv(result, wt.new_csv_path(tmp_path))
    assert path.name == "walk_SIMULATION_ONLY_1.csv"
    with open(path, newline="", encoding="utf8") as file:
        rows = list(csv.DictReader(file))
    assert len(rows) == len(result["samples"])
    for row, s in zip(rows, result["samples"]):
        pwm = [float(row[f"{m}_pwm_us"]) for m in ik.MOTORS]
        target = [float(row[f"target_{c}_mm"]) for c in "XYZ"]
        assert math.dist(sim.forward_kinematics_3d(*pwm, +1)["points"]["foot"], target) < 0.001    # from the file alone
        assert [int(row[f"{m}_whole_us"]) for m in ik.MOTORS] == list(s["command"])
        assert float(row["time_s"]) == pytest.approx(s["t"], abs=1e-6) and row["phase"] == s["phase"]
        assert [float(row[f"fk_{c}_mm"]) for c in "XYZ"] == pytest.approx(list(s["foot"]), abs=1e-5)


def test_csv_never_overwrites(result, tmp_path):
    first = wt.export_csv(result, wt.new_csv_path(tmp_path))
    assert wt.new_csv_path(tmp_path).name.endswith("_2.csv")
    with pytest.raises(FileExistsError):
        wt.export_csv(result, first)


def test_csv_refuses_a_rejected_plan(tmp_path):
    with pytest.raises(ValueError):
        wt.export_csv(wt.plan(wt.Walk(ground_z=-250)), tmp_path / "x.csv")
    assert list(tmp_path.iterdir()) == []


# ----------------------------------------------------------------------------- the window

@pytest.fixture
def window(tmp_path):
    w = wt.TrajectoryWindow(folder=tmp_path)
    w.fig.canvas.draw()
    yield w
    plt.close(w.fig)


def click(fig, text):
    """Click the button with this text, like a user would."""
    axes = next(t.axes for a in fig.axes for t in a.texts if t.get_text() == text)
    x, y = (axes.bbox.x0 + axes.bbox.x1) / 2, (axes.bbox.y0 + axes.bbox.y1) / 2
    for name in ("button_press_event", "button_release_event"):
        fig.canvas.callbacks.process(name, MouseEvent(name, fig.canvas, x, y, 1))


def test_play_pause_reset_and_speed(window, monkeypatch):
    clock = [100.0]
    monkeypatch.setattr(wt.time, "perf_counter", lambda: clock[0])       # a clock we control
    window.on_tick()
    assert window.now == 0                                               # not playing yet
    click(window.fig, "Play")
    clock[0] += 0.5
    window.on_tick()
    assert window.now == pytest.approx(0.5)
    window.speed_slider.set_val(2)
    clock[0] += 0.5
    window.on_tick()
    assert window.now == pytest.approx(1.5)                              # twice as fast
    click(window.fig, "Pause")
    clock[0] += 10
    window.on_tick()
    assert window.now == pytest.approx(1.5)
    click(window.fig, "Play")
    clock[0] += 1
    window.on_tick()
    assert window.now == pytest.approx(3.5)                              # the pause itself doesn't count
    clock[0] += 3
    window.on_tick()
    assert window.now == pytest.approx(1.5)                              # 9.5 s: a new cycle has begun
    click(window.fig, "Reset")
    assert window.now == 0 and not window.playing


def test_animation_shows_desired_and_calculated(window):
    for seconds in (0.3, 2.1, 3.3, 1.7):
        window.advance(seconds)
        _, points = wt.pose_at(window.result, window.now)
        target, _, _ = wt.foot_path(window.walk, window.result["middle"], window.now)
        assert np.ravel(window.foot_3d.get_data_3d()) == pytest.approx(points["foot"])
        assert np.ravel(window.target_3d.get_data_3d()) == pytest.approx(target)
        assert window.cursor.get_xdata()[0] == pytest.approx(window.now)
        for name, (a, b, _c, _w) in sim.LINKS.items():
            assert np.array(window.links[name].get_data_3d()) == pytest.approx(np.column_stack([points[a], points[b]]))


def test_plots_show_the_plan(window):
    samples = window.result["samples"]
    for m, line in enumerate(window.pwm_lines):
        assert line.get_ydata()[:-1] == pytest.approx([s["pwm"][m] for s in samples])
        assert line.get_ydata()[-1] == line.get_ydata()[0]               # the loop is closed
    for line, key in [(window.desired_3d, "target"), (window.actual_3d, "foot")]:
        assert np.array(line.get_data_3d())[:, :-1].T == pytest.approx(np.array([s[key] for s in samples]))
    assert "NOT verified mechanically safe" in window.message.get_text()


def test_rejected_plan_shows_and_does_nothing(window, tmp_path):
    window.on_play()
    window.sliders["cycle_time"].set_val(1)
    click(window.fig, "Plan with these settings")
    assert not window.playing and "REJECTED" in window.message.get_text()
    assert len(window.actual_step.get_xdata()) == 0 and not window.foot_3d.get_visible()
    click(window.fig, "Play")
    click(window.fig, "Export CSV")
    assert not window.playing and list(tmp_path.iterdir()) == []
    window.sliders["cycle_time"].set_val(8)
    click(window.fig, "Plan with these settings")                        # and back again
    assert "ACCEPTED" in window.message.get_text() and window.foot_3d.get_visible()


def test_sliders_set_the_walk(window):
    values = {"step_length": 20, "step_height": 15, "direction_deg": 45, "ground_z": -110, "cycle_time": 10, "stance_to_swing": 2}
    for name, value in values.items():
        window.sliders[name].set_val(value)
    click(window.fig, "Plan with these settings")
    assert window.result["ok"] and window.result["walk"] == replace(WALK, **values)


def test_export_button(window, tmp_path):
    click(window.fig, "Export CSV")
    click(window.fig, "Export CSV")
    assert sorted(p.name for p in tmp_path.iterdir()) == [f"walk_SIMULATION_ONLY_{i}.csv" for i in (1, 2)]
    assert window.message.get_text().count("Saved") == 1


def test_fast_drawing_is_the_same_as_a_full_redraw(window):
    for seconds in (0.7, 2.9, 2.2):
        window.advance(seconds)
    fast = np.array(window.fig.canvas.buffer_rgba())
    window.fig.canvas.draw()
    assert np.array_equal(fast, np.array(window.fig.canvas.buffer_rgba()))


def test_buttons_stay_alive_when_nobody_keeps_the_window(tmp_path):
    """The bug the simulator once had: build it like the program does, and let Python clean up."""
    wt.TrajectoryWindow(folder=tmp_path)
    gc.collect()
    fig = plt.gcf()
    fig.canvas.draw()
    click(fig, "Export CSV")
    assert len(list(tmp_path.iterdir())) == 1
    click(fig, "Play")
    assert fig.trajectory_window.playing
    plt.close(fig)
