"""
HEXAPOD LEG - WALKING TRAJECTORY OF ONE LEG

SIMULATION ONLY. Nothing here talks to the ESP32 or moves a motor.
"Accepted" means the maths works at every sample. It does NOT mean the walk is mechanically safe:
collisions, load, grip, end stops and the real servo angles are not modelled.

How to run (in the "hexapod simulations" folder):
    .venv\\Scripts\\python walking_trajectory.py

THE IDEA: one walking cycle has two phases.

    STANCE   the foot is on the ground and slides BACKWARD under the body in a straight line.
             (On a real robot the foot stays put, and that pushes the body forward.)
    SWING    the foot is in the air and goes FORWARD again, ready for the next step.

         swing:      . - ~ - .
                   /           \\
           back  *---------------*  front          walking direction  --->
         stance:   <--- <--- <---

    settings --> foot_path()            where should the foot be at time t?
             --> plan()                 IK at every sample, FK check, all safety-of-the-maths checks
             --> TrajectoryWindow       animation, plots, buttons
             --> export_csv()           a table you can open in Excel

The file has four parts:  1 settings   2 foot path   3 plan and checks   4 window
The kinematics are NOT repeated here: FK comes from run_fk_simulator, IK from inverse_kinematics.
"""

import csv                                              # writes tables that Excel can open
import math
import time
from dataclasses import dataclass, replace              # dataclass: a labelled box of settings
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider

import inverse_kinematics as ik                         # IK (unchanged)
import run_fk_simulator as sim                          # FK (unchanged)


# =============================================================================
# PART 1 - SETTINGS
# =============================================================================

@dataclass(frozen=True)                                 # frozen = a plan's settings can't be changed afterwards
class Walk:
    """Everything you can choose. Lengths in mm, times in seconds."""
    step_length: float = 30.0       # how far the foot moves along the ground
    step_height: float = 20.0       # how high the foot is lifted in the middle of the swing
    direction_deg: float = 90.0     # walking direction seen from above: 0 = +X (outward), 90 = +Y (sideways)
    ground_z: float = -100.0        # height of the ground (Z of the foot during stance)
    cycle_time: float = 8.0         # one whole cycle: stance + swing
    stance_to_swing: float = 1.0    # 1 = equally long, 3 = stance takes three times as long as swing
    samples: int | None = None      # how many moments of the cycle are calculated; None = one per 30 ms
    branch: int = +1                # how the leg is assembled (never changes)
    nominal_xy: tuple | None = None # middle of the step on the ground; None = choose a good place automatically


# Limits. The speed is the FIRMWARE'S own rate (10 us = 1 deg every 30 ms), not a measured servo limit.
FIRMWARE_STEP_S = 0.030
MAX_SPEED_DEG_S = 10 / 10 / FIRMWARE_STEP_S             # = 33.3 deg/s
MAX_PWM_STEP_US = 20.0                                  # a bigger change between two samples counts as "sudden"
MAX_ACCEL_DEG_S2 = 200.0                                # a faster change of speed counts as "sudden" (display choice)
CHECK_COUPLING = True                                   # refuse poses outside the firmware's default +-300 us window
CLOSED_US = 1e-3                                        # after a cycle the motors must be back this exactly


# =============================================================================
# PART 2 - THE FOOT PATH
# =============================================================================

def smooth(s):
    """A smooth ramp from 0 to 1:  S(s) = 10 s^3 - 15 s^4 + 6 s^5.

    At both ends its slope AND its bending are zero, so it starts and stops without any jerk.
    (Check: slope = 30 s^2 (1 - s)^2, which is 0 at s = 0 and at s = 1.)
    """
    return 10 * s**3 - 15 * s**4 + 6 * s**5


def smooth_slope(s):
    """The slope of smooth(s): how fast it's rising at s."""
    return 30 * s**2 * (1 - s)**2


def phase_times(walk):
    """(stance time, swing time). They share the cycle time in the chosen ratio r:

        stance + swing = cycle   and   stance = r * swing
        so  swing = cycle / (1 + r)   and   stance = cycle - swing
    """
    swing = walk.cycle_time / (1 + walk.stance_to_swing)
    return walk.cycle_time - swing, swing


def along_and_up(walk, t):
    """(position along the walking direction, height above ground, speed along, speed up, phase name) at time t.

    STANCE: constant speed v = -L / stance, from +L/2 (front) to -L/2 (back). Height 0.

    SWING: s runs from 0 to 1 during the swing.
        along = -L/2 + v*swing*s + (L - v*swing) * S(s)
      The first two terms carry on with the stance speed v. The last term smoothly adds whatever is
      missing to arrive at +L/2. S has zero slope at both ends, so there the speed is exactly v:
      the foot lifts off and lands moving WITH the ground. (It therefore swings a little past both ends.)
        up = H * 64 * s^3 * (1 - s)^3
      This is 0 at both ends (with zero speed) and highest in the middle: 64 * (1/2)^3 * (1/2)^3 = 1.
    """
    L, H = walk.step_length, walk.step_height
    stance, swing = phase_times(walk)
    v = -L / stance                                     # speed on the ground (negative = backward)
    t = t % walk.cycle_time                             # cycles repeat: % gives the time within this cycle
    if t < stance:
        return L / 2 + v * t, 0.0, v, 0.0, "stance"
    s = (t - stance) / swing                            # how far into the swing: 0 to 1
    missing = L - v * swing                             # distance the smooth ramp has to add
    along = -L / 2 + v * swing * s + missing * smooth(s)
    up = H * 64 * s**3 * (1 - s)**3
    along_speed = v + missing * smooth_slope(s) / swing                # chain rule: slope per s, divided by swing
    up_speed = H * 64 * 3 * s**2 * (1 - s)**2 * (1 - 2 * s) / swing    # product rule on s^3 (1-s)^3
    return along, up, along_speed, up_speed, "swing"


def foot_path(walk, middle, t):
    """(foot position, foot velocity, phase) in 3D at time t. `middle` = (X, Y) of the middle of the step.

    The walking direction is an arrow 1 mm long on the ground: (cos d, sin d). Walk `along` mm along it.
    """
    along, up, along_speed, up_speed, phase = along_and_up(walk, t)
    d = math.radians(walk.direction_deg)
    cx, cy = math.cos(d), math.sin(d)
    position = np.array([middle[0] + along * cx, middle[1] + along * cy, walk.ground_z + up])
    velocity = np.array([along_speed * cx, along_speed * cy, up_speed])
    return position, velocity, phase


# =============================================================================
# PART 3 - PLAN AND CHECK
# =============================================================================

def coupling(pwm):
    """The firmware's femur/knee coupling value: (knee - 1500) - (femur - 1500) = knee - femur."""
    return pwm[2] - pwm[1]


def coupling_ok(pwm):
    low, high = ik.COUPLING_WINDOW_US
    return not CHECK_COUPLING or low <= coupling(pwm) <= high


def comfort(fk, pwm):
    """How far a pose is from trouble: 0 or less = in trouble, higher = more room on every side.

    Each distance is scaled to roughly the same size. The SMALLEST counts: one bad thing makes a pose bad.
    """
    flat = fk["planar"]
    p, trans = flat["points"], flat["transmission_deg"]
    leg = abs(ik.bend(p["M2"], p["P1"], p["foot"]))
    crank = abs(ik.bend(p["M1"], p["A"], p["P0"]))
    room = [
        min(leg, 180 - leg),                                                # degrees from femur + tibia in line
        min(crank, 180 - crank),                                            # degrees from crank + push-rod in line
        min(trans, 180 - trans) - sim.TRANSMISSION_WARN_DEG,                # degrees from poor transmission
        2 * min(sim.D_MAX - flat["d_ap1"], flat["d_ap1"] - sim.D_MIN),      # mm from the reach limit
        abs(sim.COXA_OFFSET_X + p["foot"][0]) / 3,                                           # mm from the coxa axis
    ]
    for value, (low, high) in zip(pwm, ik.pwm_ranges()):
        room.append(min(value - low, high - value) / 10)                        # degrees from a PWM limit
    if CHECK_COUPLING:
        room.append((ik.COUPLING_WINDOW_US[1] - abs(coupling(pwm))) / 10)
    return min(room)


def usable_answers(target, branch):
    """The IK answers on this branch, inside the PWM ranges and coupling window, without any warning."""
    return [s for s in ik.all_solutions(tuple(target))
            if s["branch"] == branch and not s["outside"] and not s["fk"]["warnings"] and coupling_ok(s["pwm"])]


def choose_middle(walk):
    """The (X, Y) to walk around, and the IK answer there. (None, None) if there's no good place at this height.

    If you gave nominal_xy, that's used. Otherwise try X = 10, 15, ... 215 straight out from the coxa (Y = 0)
    and take the place with the most comfort.
    """
    places = [walk.nominal_xy] if walk.nominal_xy is not None else [(float(x), 0.0) for x in range(10, 216, 5)]
    best = None
    for x, y in places:
        for answer in usable_answers((x, y, walk.ground_z), walk.branch):
            score = comfort(answer["fk"], answer["pwm"])
            if best is None or score > best_score:
                best, best_score = ((float(x), float(y)), answer), score
    return best if best is not None else (None, None)


def check_settings(walk):
    """A list of complaints about the settings themselves (empty = fine)."""
    problems = []
    for name in ("step_length", "step_height", "cycle_time", "stance_to_swing", "direction_deg", "ground_z"):
        value = getattr(walk, name)                     # getattr(walk, "step_length") is walk.step_length
        if not math.isfinite(value):
            problems.append(f"{name} must be an ordinary number")
        elif name not in ("direction_deg", "ground_z") and value <= 0:
            problems.append(f"{name} must be bigger than 0")
    if walk.samples is not None and (not isinstance(walk.samples, int) or not 40 <= walk.samples <= 5000):
        problems.append("samples must be a whole number from 40 to 5000")
    if walk.branch not in (+1, -1):
        problems.append("branch must be +1 or -1")
    if walk.nominal_xy is not None and (len(walk.nominal_xy) != 2 or not all(math.isfinite(v) for v in walk.nominal_xy)):
        problems.append("nominal_xy must be two ordinary numbers")
    return problems


def sample_count(walk):
    """How many samples one cycle gets: your choice, or one per firmware step (30 ms), and at least 40."""
    if walk.samples is not None:
        return walk.samples
    return max(40, math.ceil(walk.cycle_time / FIRMWARE_STEP_S))    # ceil = round up


def rejected(walk, problems):
    """A refused plan. It deliberately contains NO samples: half a trajectory must never be used."""
    return {"ok": False, "walk": walk, "problems": problems, "samples": [], "middle": None}


def sample_problem(target, result, configuration):
    """Why this one IK result can't be used, or None if it's fine."""
    if not result["ok"]:
        return f"{result['status']}: {result['reason']}"
    if result["warnings"] and (CHECK_COUPLING or any("COUPLING" not in w for w in result["warnings"])):
        return result["warnings"][0]                    # singularities, and the coupling rule
    if ik.configuration(result["fk"]["planar"]["points"]) != configuration:
        return "the leg's configuration would change"
    # Check with FK once more, from the PWM alone, as if we knew nothing about the IK.
    for pwm, limit in [(result["pwm"], ik.POSITION_TOLERANCE_MM), (result["command_pwm"], None)]:
        fk = sim.forward_kinematics_3d(*pwm, result["branch"])
        if not fk["ok"] or not coupling_ok(pwm):
            return "the whole-us command is not a valid pose"
        if limit is not None and sim.distance(fk["points"]["foot"], target) > limit:
            return "FK doesn't put the foot on the target"
        if any(not low <= value <= high for value, (low, high) in zip(pwm, ik.pwm_ranges())):
            return "a PWM command is outside its range"
    return None


def motor_motion(pwms, dt):
    """Speeds and accelerations (deg/s and deg/s^2) of the three motors, from the list of PWM values.

    speed = change of angle / time. 10 us is 1 degree. np.roll shifts the list by one, so "the next
    sample" of the last sample is the first one: the cycle is a ring. It gives one value per GAP.
    """
    angles = np.asarray(pwms) / sim.US_PER_DEG
    speed = (np.roll(angles, -1, axis=0) - angles) / dt
    accel = (np.roll(speed, -1, axis=0) - speed) / dt
    return speed, accel


def check_motion(pwms, dt):
    """Complaints about motors that would go too fast or jump (empty = fine)."""
    speed, accel = motor_motion(pwms, dt)
    problems = []
    for m, name in enumerate(ik.MOTORS):
        top_speed, top_accel = np.max(np.abs(speed[:, m])), np.max(np.abs(accel[:, m]))
        top_step = top_speed * dt * sim.US_PER_DEG      # the biggest PWM change between two samples
        if top_speed > MAX_SPEED_DEG_S + 1e-9:
            problems.append(f"{name}: speed {top_speed:.1f} deg/s, limit {MAX_SPEED_DEG_S:.1f}. Use a longer cycle")
        if top_step > MAX_PWM_STEP_US + 1e-9:
            problems.append(f"{name}: PWM jumps {top_step:.1f} us, limit {MAX_PWM_STEP_US:.0f}. Use more samples")
        if top_accel > MAX_ACCEL_DEG_S2 + 1e-9:
            problems.append(f"{name}: acceleration {top_accel:.0f} deg/s2, limit {MAX_ACCEL_DEG_S2:.0f}")
    return problems


def plan(walk):
    """Plan one whole walking cycle. ONE bad sample rejects everything.

    Returns a dictionary: ok, walk, problems (texts), middle, samples, and some summary numbers.
    """
    # Step 1: do the settings make sense?
    problems = check_settings(walk)
    if problems:
        return rejected(walk, problems)

    # Step 2: where to walk, and the leg configuration to keep during the whole cycle.
    middle, middle_answer = choose_middle(walk)
    if middle is None:
        return rejected(walk, ["no usable nominal foot position at this ground height"])
    configuration = middle_answer["configuration"]

    # Step 3: go from the middle to the first sample in small pieces, so IK stays in the same configuration.
    start, _, _ = foot_path(walk, middle, 0.0)
    centre = np.array([*middle, walk.ground_z])
    pwm = middle_answer["pwm"]
    for part in np.linspace(0, 1, 21)[1:]:
        result = ik.solve(centre + part * (start - centre), pwm, walk.branch)
        problem = sample_problem(centre + part * (start - centre), result, configuration)
        if problem:
            return rejected(walk, [f"between the middle and the front of the step: {problem}"])
        pwm = result["pwm"]

    # Step 4: IK at every sample, each starting from the one before (that keeps the motors continuous).
    count = sample_count(walk)
    dt = walk.cycle_time / count                        # time between two samples
    samples = []
    for i in range(count + 1):                   # one extra: the start of the NEXT cycle, to check it closes
        target, velocity, phase = foot_path(walk, middle, (i % count) * dt)
        result = ik.solve(target, pwm, walk.branch)     # no permission to switch configuration
        problem = sample_problem(target, result, configuration)
        if problem:
            return rejected(walk, [f"at {i * dt:.2f} s ({phase}): {problem}"])
        pwm = result["pwm"]
        fk = sim.forward_kinematics_3d(*pwm, walk.branch)               # the calculated foot, from the PWM alone
        samples.append({"t": i * dt, "phase": phase, "target": target, "velocity": velocity, "pwm": pwm,
                        "foot": fk["points"]["foot"], "points": fk["points"],
                        "error": sim.distance(fk["points"]["foot"], target), "comfort": comfort(fk, pwm),
                        "command": result["command_pwm"], "command_error": result["command_error"]})

    # Step 5: the extra sample must be the first one again, or repeating would give a jump.
    extra = samples.pop()
    if max(abs(a - b) for a, b in zip(extra["pwm"], samples[0]["pwm"])) > CLOSED_US:
        return rejected(walk, ["the motors don't return to the start: the cycle can't be repeated"])

    # Step 6: speeds and jumps.
    pwms = [s["pwm"] for s in samples]
    problems = check_motion(pwms, dt)
    if problems:
        return rejected(walk, problems)
    speed, accel = motor_motion(pwms, dt)

    # Step 7: between two samples the motors move evenly. How far is the foot off the path halfway?
    halfway = 0.0
    for i, s in enumerate(samples):
        following = samples[(i + 1) % len(samples)]     # % len: after the last comes the first
        fk = sim.forward_kinematics_3d(*[(a + b) / 2 for a, b in zip(s["pwm"], following["pwm"])], walk.branch)
        if not fk["ok"] or fk["warnings"] or sim.extra_singularity_warnings(fk["planar"]):
            return rejected(walk, [f"between the samples near {s['t']:.2f} s: impossible or singular"])
        target, _, _ = foot_path(walk, middle, s["t"] + dt / 2)
        halfway = max(halfway, sim.distance(fk["points"]["foot"], target))

    # Getting from neutral to the first sample is NOT part of the walk. Only report what IK says about it.
    entry = ik.solve(samples[0]["target"], branch=walk.branch)
    return {"ok": True, "walk": walk, "problems": [], "middle": middle, "samples": samples, "dt": dt, "speed": speed,
            "max_error": max(s["error"] for s in samples), "max_command_error": max(s["command_error"] for s in samples),
            "max_halfway_error": halfway, "max_speed": np.max(np.abs(speed), axis=0),
            "max_accel": np.max(np.abs(accel), axis=0), "min_comfort": min(s["comfort"] for s in samples),
            "entry_from_neutral": entry["status"], "configuration": configuration}


def export_csv(result, path):
    """Write the cycle as a table. Refuses a rejected plan, and never overwrites a file that's already there."""
    if not result["ok"]:
        raise ValueError("a rejected trajectory can't be exported")
    header = ["time_s", "phase", "target_X_mm", "target_Y_mm", "target_Z_mm", "fk_X_mm", "fk_Y_mm", "fk_Z_mm", "error_mm",
              "coxa_pwm_us", "femur_pwm_us", "knee_pwm_us", "coxa_whole_us", "femur_whole_us", "knee_whole_us",
              "whole_us_error_mm", "coxa_deg_s", "femur_deg_s", "knee_deg_s"]
    with open(path, "x", newline="", encoding="utf8") as file:      # "x" = create a NEW file, fail if it exists
        table = csv.writer(file)
        table.writerow(header)
        for s, speed in zip(result["samples"], result["speed"]):
            numbers = [*s["target"], *s["foot"]]
            table.writerow([f"{s['t']:.6f}", s["phase"], *[f"{v:.6f}" for v in numbers], f"{s['error']:.3e}",
                            *[f"{v:.4f}" for v in s["pwm"]], *s["command"], f"{s['command_error']:.4f}",
                            *[f"{v:.3f}" for v in speed]])
    return path


def new_csv_path(folder):
    """The first free name: walk_SIMULATION_ONLY_1.csv, ..._2.csv, ..."""
    number = 1
    while (Path(folder) / f"walk_SIMULATION_ONLY_{number}.csv").exists():
        number += 1
    return Path(folder) / f"walk_SIMULATION_ONLY_{number}.csv"


def pose_at(result, t):
    """PWM values and FK points at ANY time, for the animation: a straight line between the two nearest samples."""
    samples = result["samples"]
    place = (t % result["walk"].cycle_time) / result["dt"]          # e.g. 12.25 = a quarter of the way from 12 to 13
    i = int(place) % len(samples)
    part = place - int(place)
    a, b = samples[i]["pwm"], samples[(i + 1) % len(samples)]["pwm"]
    pwm = tuple(p + part * (q - p) for p, q in zip(a, b))
    return pwm, sim.forward_kinematics_3d(*pwm, result["walk"].branch)["points"]


# =============================================================================
# PART 4 - THE WINDOW
#
# Fast drawing works as in run_fk_simulator.py: the window is divided into tiles, and only the moving
# parts of a tile are redrawn. A timer calls on_tick() about 25 times a second. The position in the
# cycle comes from the real clock, so a slow computer shows fewer pictures, not a slower walk.
# =============================================================================

# setting -> (label, lowest, highest, step of the slider)
CONTROLS = {
    "step_length": ("step length [mm]", 5, 80, 1),
    "step_height": ("step height [mm]", 5, 60, 1),
    "direction_deg": ("direction [deg]", -180, 180, 5),
    "ground_z": ("ground Z [mm]", -190, -30, 1),
    "cycle_time": ("cycle time [s]", 1, 20, 0.5),
    "stance_to_swing": ("stance : swing", 0.5, 5, 0.1),
}
COLOURS = ("tab:orange", "tab:blue", "tab:green")       # coxa, femur, knee
TICK_MS = 40                                            # time between two pictures


class TrajectoryWindow:
    """Animation, plots and buttons."""

    def __init__(self, walk=Walk(), folder=None):
        # Step 1: what the window remembers.
        self.walk = walk
        self.folder = Path(folder) if folder else Path(__file__).parent     # where the CSV goes
        self.result = None
        self.now = 0.0                                  # time in the walk, in seconds
        self.playing = False
        self.last_clock = None                          # what the real clock said at the previous tick
        self.tiles = {}                                 # name -> [axes, moving parts, picture without moving parts]
        # Step 2: build it.
        self.fig = plt.figure(figsize=(15, 8.5))
        self.fig.canvas.manager.set_window_title("Walking trajectory of one leg (simulation only)")
        self.make_views()
        self.make_controls()
        # Step 3: connect it. The figure keeps this object (and so its buttons) alive.
        self.fig.canvas.mpl_connect("draw_event", self.after_full_redraw)
        self.fig.canvas.mpl_connect("close_event", lambda _event: self.timer.stop())
        self.fig.trajectory_window = self
        self.timer = self.fig.canvas.new_timer(interval=TICK_MS)
        self.timer.add_callback(self.on_tick)
        # Step 4: the first plan.
        self.make_plan()

    def make_views(self):
        """The 3D leg, the step seen from the side, and the PWM plot."""
        add = self.fig.add_axes
        self.ax_3d = add([0.0, 0.42, 0.36, 0.54], projection="3d")
        self.ax_step = add([0.43, 0.54, 0.25, 0.38])
        self.ax_pwm = add([0.43, 0.08, 0.55, 0.36])
        # Lines that only change with a new plan. "desired" is drawn wide and pale, "calculated" thin on top of it,
        # so you can see both even though they're on the same place.
        self.desired_3d, = self.ax_3d.plot([], [], [], color="magenta", lw=5, alpha=0.3, label="desired foot path")
        self.actual_3d, = self.ax_3d.plot([], [], [], color="k", lw=1, label="calculated (FK)")
        self.desired_step, = self.ax_step.plot([], [], color="magenta", lw=6, alpha=0.3, label="desired (planned)")
        self.actual_step, = self.ax_step.plot([], [], color="k", lw=1.2, label="calculated (FK of exact PWM)")
        self.whole_step, = self.ax_step.plot([], [], ".", color="tab:red", ms=3, label="calculated (FK of whole-us PWM)")
        self.pwm_lines = [self.ax_pwm.plot([], [], color=c, label=n)[0] for n, c in zip(ik.MOTORS, COLOURS)]
        self.swing_band = self.ax_pwm.axvspan(0, 1, color="0.92", label="swing")        # axvspan = a grey vertical band
        # Parts that move during the animation.
        self.links = {n: self.ax_3d.plot([], [], [], color=c, lw=w * 0.8, animated=True)[0]
                      for n, (_a, _b, c, w) in sim.LINKS.items()}
        self.foot_3d, = self.ax_3d.plot([], [], [], "*", color="crimson", ms=13, animated=True)
        self.target_3d, = self.ax_3d.plot([], [], [], "x", color="magenta", ms=9, mew=2, animated=True)
        self.foot_step, = self.ax_step.plot([], [], "*", color="crimson", ms=13, animated=True)
        self.target_step, = self.ax_step.plot([], [], "x", color="magenta", ms=9, mew=2, animated=True)
        self.cursor = self.ax_pwm.axvline(0, color="crimson", animated=True)
        # Titles and scales.
        self.ax_3d.set(xlabel="X outward [mm]", ylabel="Y sideways [mm]", zlabel="Z up [mm]")
        self.ax_3d.set_title("Leg (drag to turn)", fontsize=10)
        self.ax_3d.tick_params(labelsize=7)
        self.ax_step.set_title("The step from the side (star = calculated, cross = desired)", fontsize=9)
        self.ax_step.set_xlabel("along the walking direction [mm]", fontsize=8)
        self.ax_step.set_ylabel("Z [mm]", fontsize=8)
        self.ax_pwm.set_title("Motor commands", fontsize=10)
        self.ax_pwm.set(xlabel="time in the cycle [s]", ylabel="PWM [us]")
        self.ax_step.legend(fontsize=7, loc="center")
        self.ax_pwm.legend(fontsize=8, loc="upper right", ncol=4)
        for axes in (self.ax_step, self.ax_pwm):
            axes.grid(True, alpha=0.3)
        # Tiles.
        self.tiles["3d"] = [self.ax_3d, [*self.links.values(), self.foot_3d, self.target_3d], None]
        self.tiles["step"] = [self.ax_step, [self.foot_step, self.target_step], None]
        self.tiles["pwm"] = [self.ax_pwm, [self.cursor], None]

    def make_controls(self):
        """Sliders, buttons and the message."""
        add = self.fig.add_axes
        self.sliders = {}
        for row, (name, (label, low, high, step)) in enumerate(CONTROLS.items()):
            axes = add([0.13, 0.365 - row * 0.036, 0.18, 0.025])
            self.sliders[name] = Slider(axes, label, low, high, valinit=getattr(self.walk, name), valstep=step)
        self.speed_slider = Slider(add([0.13, 0.135, 0.18, 0.025]), "playback speed", 0.1, 4, valinit=1, valstep=0.1)
        # (A slider redraws the window while you drag it. That's fine here: it only happens on your own drag.)
        self.buttons = {}
        for name, x, y, text, action in [
                ("plan", 0.02, 0.07, "Plan with these settings", self.on_plan),
                ("export", 0.20, 0.07, "Export CSV", self.on_export),
                ("play", 0.02, 0.015, "Play", self.on_play), ("pause", 0.14, 0.015, "Pause", self.on_pause),
                ("reset", 0.26, 0.015, "Reset", self.on_reset)]:
            width = 0.17 if name == "plan" else 0.16 if name == "export" else 0.10
            self.buttons[name] = Button(add([x, y, width, 0.045]), text)
            self.buttons[name].on_clicked(action)
        self.message = self.fig.text(0.70, 0.95, "", fontsize=9, va="top", bbox=dict(boxstyle="round", fc="white"))

    # ---------------- planning ----------------

    def settings_from_sliders(self):
        """The walk the sliders are showing. replace() copies the old settings with some values changed."""
        return replace(self.walk, **{name: float(s.val) for name, s in self.sliders.items()})

    def make_plan(self):
        """Plan, and show the result (or why it was rejected). Always stops the animation first."""
        self.on_pause()
        self.now = 0.0
        self.result = plan(self.walk)
        self.show_plan()

    def along(self, points):
        """3D points -> distance along the walking direction, measured from the middle of the step."""
        d = math.radians(self.walk.direction_deg)
        points = np.atleast_2d(points)
        middle = self.result["middle"]
        return (points[:, 0] - middle[0]) * math.cos(d) + (points[:, 1] - middle[1]) * math.sin(d)

    def show_plan(self):
        """Fill in the lines of a new plan. A rejected plan shows NOTHING, so the old one can't be mistaken for it."""
        r = self.result
        if not r["ok"]:
            empty = np.empty((0, 3))
            for line in (self.desired_3d, self.actual_3d):
                line.set_data_3d(*empty.T)
            for line in (self.desired_step, self.actual_step, self.whole_step, *self.pwm_lines):
                line.set_data([], [])
            self.say("TRAJECTORY REJECTED. Nothing to play or export.\n- " + "\n- ".join(self.short(p) for p in r["problems"]), "#ffb3b3")
        else:
            ring = r["samples"] + r["samples"][:1]      # the first sample again at the end, to close the loop
            desired = np.array([s["target"] for s in ring])
            actual = np.array([s["foot"] for s in ring])
            whole = np.array([sim.forward_kinematics_3d(*s["command"], self.walk.branch)["points"]["foot"] for s in ring])
            self.desired_3d.set_data_3d(*desired.T)     # .T turns the table: all X, all Y, all Z
            self.actual_3d.set_data_3d(*actual.T)
            for line, points in [(self.desired_step, desired), (self.actual_step, actual), (self.whole_step, whole)]:
                line.set_data(self.along(points), points[:, 2])
            times = np.arange(len(ring)) * r["dt"]
            for m, line in enumerate(self.pwm_lines):
                line.set_data(times, [s["pwm"][m] for s in ring])
            self.set_scales(desired, times)
            speeds = " / ".join(f"{v:.1f}" for v in r["max_speed"])
            self.say("ACCEPTED: theoretically reachable.\nNOT verified mechanically safe.\n\n"
                     f"middle of the step: X {r['middle'][0]:.0f}, Y {r['middle'][1]:.0f} mm\n"
                     f"samples: {len(r['samples'])}, every {r['dt'] * 1000:.0f} ms\n"
                     f"max error, exact PWM: {r['max_error']:.1e} mm\n"
                     f"max error, whole us: {r['max_command_error']:.2f} mm\n"
                     f"max error halfway between samples: {r['max_halfway_error']:.3f} mm\n"
                     f"max speed c/f/k: {speeds} deg/s\n   (limit {MAX_SPEED_DEG_S:.1f}, the firmware's rate)\n"
                     f"neutral -> start of walk: {r['entry_from_neutral']}", "#c8f0c8")
        self.move_parts()
        self.fig.canvas.draw_idle()                     # a new plan changes the background: one full redraw

    @staticmethod
    def short(text):
        """Break a long problem text over two lines. (staticmethod = a function that doesn't need `self`)"""
        if len(text) <= 50:
            return text
        cut = text.rfind(" ", 0, 50)                    # the last space before letter 50
        return text[:cut] + "\n  " + text[cut + 1:]

    def say(self, text, colour):
        self.message.set_text(text)
        self.message.get_bbox_patch().set_facecolor(colour)

    def set_scales(self, desired, times):
        """Make everything fit in the views."""
        all_points = np.array([p for s in self.result["samples"] for p in s["points"].values()] + [np.zeros(3)])
        centre = (all_points.min(axis=0) + all_points.max(axis=0)) / 2
        half = max(np.ptp(all_points, axis=0)) / 2 + 10             # ptp = biggest minus smallest. Same on all axes.
        self.ax_3d.set(xlim=(centre[0] - half, centre[0] + half), ylim=(centre[1] - half, centre[1] + half),
                       zlim=(centre[2] - half, centre[2] + half))
        self.ax_3d.set_box_aspect((1, 1, 1))
        a = self.along(desired)
        self.ax_step.set(xlim=(a.min() - 8, a.max() + 8),
                         ylim=(desired[:, 2].min() - 6, desired[:, 2].max() + 8))
        values = np.array([s["pwm"] for s in self.result["samples"]])
        self.ax_pwm.set(xlim=(0, times[-1]), ylim=(values.min() - 40, values.max() + 120))
        stance, swing = phase_times(self.walk)
        self.swing_band.set_x(stance)
        self.swing_band.set_width(swing)

    # ---------------- animation ----------------

    def move_parts(self):
        """Move the leg, marks and time line to self.now. Nothing is drawn yet."""
        ok = self.result["ok"]
        for part in (*self.links.values(), self.foot_3d, self.target_3d, self.foot_step, self.target_step, self.cursor):
            part.set_visible(ok)
        if not ok:
            return
        _, points = pose_at(self.result, self.now)
        for name, (a, b, _c, _w) in sim.LINKS.items():
            self.links[name].set_data_3d(*zip(points[a], points[b]))
        target, _, _ = foot_path(self.walk, self.result["middle"], self.now)
        for p, mark_3d, mark_step in [(points["foot"], self.foot_3d, self.foot_step), (target, self.target_3d, self.target_step)]:
            mark_3d.set_data_3d([p[0]], [p[1]], [p[2]])
            mark_step.set_data(self.along(p), [p[2]])
        t = self.now % self.walk.cycle_time
        self.cursor.set_xdata([t, t])

    def after_full_redraw(self, _event):
        """Keep a picture of every tile without its moving parts, then draw the moving parts."""
        for tile in self.tiles.values():
            tile[2] = self.fig.canvas.copy_from_bbox(tile[0].bbox.padded(2))
        for _axes, parts, _picture in self.tiles.values():
            for part in parts:
                self.fig.draw_artist(part)
        self.fig.canvas.blit(self.fig.bbox)

    def redraw_moving(self):
        """The fast redraw: paste the saved pictures, draw the moving parts on top."""
        for _axes, parts, picture in self.tiles.values():
            if picture is None:                         # nothing drawn yet: the first full redraw will do it
                return
            self.fig.canvas.restore_region(picture)
            for part in parts:
                self.fig.draw_artist(part)
        self.fig.canvas.blit(self.fig.bbox)

    def advance(self, seconds):
        """Let some real time pass: move on by that much, times the playback speed."""
        self.now = (self.now + seconds * self.speed_slider.val) % self.walk.cycle_time
        self.move_parts()
        self.redraw_moving()

    def on_tick(self):
        """The timer calls this again and again while playing."""
        if self.playing:
            clock = time.perf_counter()
            self.advance(clock - self.last_clock)
            self.last_clock = clock

    # ---------------- buttons ----------------

    def on_plan(self, _click=None):
        self.walk = self.settings_from_sliders()
        self.make_plan()

    def on_play(self, _click=None):
        if self.result["ok"] and not self.playing:      # a rejected plan can't be played
            self.playing = True
            self.last_clock = time.perf_counter()
            self.timer.start()

    def on_pause(self, _click=None):
        self.playing = False
        self.timer.stop()

    def on_reset(self, _click=None):
        """Stop, and back to the beginning of the cycle."""
        self.on_pause()
        self.now = 0.0
        self.move_parts()
        self.redraw_moving()

    def on_export(self, _click=None):
        if not self.result["ok"]:
            return
        try:
            path = export_csv(self.result, new_csv_path(self.folder))
            note = f"Saved: {path.name}"
        except OSError as error:                        # e.g. the disk is full or write-protected
            note = f"Could not save: {error}"
        text = self.message.get_text().split("\n\nSaved")[0].split("\n\nCould not")[0]     # drop the previous note
        self.say(text + "\n\n" + note, "#c8f0c8")
        self.fig.canvas.draw_idle()


if __name__ == "__main__":
    print("Walking trajectory of one leg - simulation only, no hardware is contacted.")
    print("ACCEPTED means theoretically reachable. It does NOT mean mechanically safe.")
    TrajectoryWindow()
    plt.show()
