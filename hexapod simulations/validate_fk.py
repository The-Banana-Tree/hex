"""
VALIDATE THE FORWARD KINEMATICS  (a separate checker, the simulator itself is unchanged)

What it does:
    1. Tries EVERY slider combination in 10 us steps (151 femur x 151 knee = 22,801 poses)
       on both branches, using the simulator's own maths.
    2. Runs 5 checks and prints a plain-language report (PASS / FAIL for each).
    3. Draws a workspace plot: every foot position the maths can reach, plus a map of
       which PWM combinations are reachable, near a singularity, or impossible.

How to run (in a terminal opened in the "hexapod simulations" folder):
    .venv\\Scripts\\python validate_fk.py

"Reachable" here ONLY means the rigid links can be connected. It does NOT mean safe:
collisions, servo end stops and load are not modelled.
"""

from pathlib import Path                            # Path: build file paths that work on any computer

import numpy as np                                  # numpy: maths on many numbers at once
import matplotlib.pyplot as plt                     # matplotlib: drawing the plot
from matplotlib.colors import ListedColormap        # a colour map made from our own list of colours
from matplotlib.patches import Patch                # coloured squares for the legend

import run_fk_simulator as sim                      # reuse the simulator's numbers and maths (nothing is copied)

# Every PWM value the sliders can take, in 10 us steps. np.arange(start, stop, step) stops BEFORE stop, so +1.
FEMUR_PWMS = np.arange(sim.FEMUR_PWM_RANGE[0], sim.FEMUR_PWM_RANGE[1] + 1, 10)    # 600, 610, ..., 2100
KNEE_PWMS = np.arange(sim.KNEE_PWM_RANGE[0], sim.KNEE_PWM_RANGE[1] + 1, 10)       # 900, 910, ..., 2400

# Each pose gets one of these labels (stored as a number so it fits in a grid).
# The 2D FK checked here only warns about POOR_TRANSMISSION and NEAR_SINGULARITY. This script
# finds the two IN_LINE singularities itself: the links connect fine there, but the foot
# temporarily can't move in one direction. (The simulator's 3D FK shows them as warnings too.)
REACHABLE = 0            # links connect, no warnings
POOR_TRANSMISSION = 1    # links connect, but the push-rod is nearly in line with the tibia lever
NEAR_SINGULARITY = 2     # links connect, but only just (|A-P1| within 2 mm of its limit)
CRANK_IN_LINE = 3        # crank and push-rod almost in one line: the knee servo barely moves the foot
LEG_IN_LINE = 4          # femur and tibia almost in one line (straight or folded)
IMPOSSIBLE = 5           # links cannot connect at all
IN_LINE_DEG = 5.0        # "almost" = within 5 deg (a display choice, NOT a mechanical limit)
STATUS_NAMES = ["reachable, no warnings", "poor transmission", "near singularity (reach limit)",
                "crank + push-rod in line", "femur + tibia in line", "geometrically impossible"]
STATUS_COLOURS = ["tab:blue", "gold", "darkorange", "magenta", "black", "#d62728"]   # blue (not green) on purpose: "reachable" is NOT "safe"


# =============================================================================
# 1. THE SWEEP
# =============================================================================

def bend(points, start, middle, end):
    """Sine of the bend at `middle`: 0 = the two links are in one line, + or - = bent left or right.

    It's the 2D cross product of the two links, divided by both lengths.
    """
    u, v = points[middle] - points[start], points[end] - points[middle]
    return (u[0] * v[1] - u[1] * v[0]) / (np.linalg.norm(u) * np.linalg.norm(v))


def classify(r):
    """Turn one FK result into one label. If several apply, the first match below wins."""
    if not r["ok"]:
        return IMPOSSIBLE
    all_warnings = " ".join(r["warnings"])            # glue the warning texts together so we can search them
    if "SINGULARITY" in all_warnings:
        return NEAR_SINGULARITY
    limit = np.sin(np.radians(IN_LINE_DEG))
    if abs(bend(r["points"], "M1", "A", "P0")) < limit:
        return CRANK_IN_LINE
    if abs(bend(r["points"], "M2", "P1", "foot")) < limit:
        return LEG_IN_LINE
    if "TRANSMISSION" in all_warnings:
        return POOR_TRANSMISSION
    return REACHABLE


def sweep(branch):
    """Run the FK for every femur/knee combination. Returns (status grid, results).

    status[i, j] is the label for knee KNEE_PWMS[i] and femur FEMUR_PWMS[j]
    (rows = knee, columns = femur, so the grid can be drawn as a picture later).
    results[(femur, knee)] is the full FK result for that pose.
    """
    status = np.zeros((len(KNEE_PWMS), len(FEMUR_PWMS)), dtype=int)   # a grid of zeros to fill in
    results = {}
    for i, knee in enumerate(KNEE_PWMS):                                # enumerate gives the row number AND the value
        for j, femur in enumerate(FEMUR_PWMS):
            r = sim.forward_kinematics(int(femur), int(knee), branch)
            status[i, j] = classify(r)
            results[(int(femur), int(knee))] = r
    return status, results


# =============================================================================
# 2. THE CHECKS   (each returns (passed, text) so the report can print them)
# =============================================================================

def check_link_lengths(all_results):
    """Every rigid link must keep its exact length in every reachable pose, on both branches."""
    expected = {("M2", "M1"): 25.0, ("M1", "A"): sim.L_CRANK, ("A", "P0"): sim.L_LINK,
                ("M2", "P1"): sim.L_FEMUR, ("P0", "P1"): sim.L_TIBIA_LEVER,
                ("P1", "foot"): sim.L_TIBIA_FOOT, ("P0", "foot"): sim.L_TIBIA_LEVER + sim.L_TIBIA_FOOT}
    worst_error, worst_where, poses_checked = 0.0, None, 0
    for r in all_results:
        if not r["ok"]:                                   # impossible poses have no P0/foot to measure
            continue
        poses_checked += 1
        p = r["points"]
        for (a, b), length in expected.items():
            error = abs(sim.distance(p[a], p[b]) - length)     # how far off the measured length is
            if error > worst_error:
                worst_error, worst_where = error, (a, b, r["pwm"])
        # P0, P1 and foot must also lie on one straight line (the tibia is one rigid piece).
        u, v = p["P1"] - p["P0"], p["foot"] - p["P1"]
        bend = abs(u[0] * v[1] - u[1] * v[0]) / (np.linalg.norm(u) * np.linalg.norm(v))   # sin of the bend angle
        if bend > worst_error:
            worst_error, worst_where = bend, ("tibia straightness", r["pwm"])
    passed = worst_error < 1e-9
    text = (f"Checked all 7 lengths (plus the tibia being straight) in {poses_checked:,} reachable poses.\n"
            f"Biggest error anywhere: {worst_error:.1e} mm (that's rounding noise; the limit is 1e-9 mm).")
    if not passed:
        text += f"\nWorst at: {worst_where}"
    return passed, text


def check_neutral():
    """At 1500/1500 the femur and crank must be horizontal and the leg must close without warnings.

    Expected values worked out by hand:
        femur horizontal -> P1 = (100, 0)
        crank horizontal -> A  = (61.958, 25)
        |A-P1| = sqrt((100 - 61.958)^2 + 25^2) = sqrt(38.042^2 + 25^2) = 45.52 mm  (allowed 30.74 to 80.74)
    """
    r = sim.forward_kinematics(1500, 1500, +1)
    p = r["points"]
    d_by_hand = np.sqrt((100 - 61.958) ** 2 + 25 ** 2)
    problems = []                                                    # collect anything that's wrong
    if sim.servo_angle(1500) != 90:
        problems.append("1500 us is not 90 deg")
    if r["femur_deg"] != 0 or r["crank_deg"] != 0:
        problems.append("links are not horizontal")
    if not np.allclose(p["P1"], [100, 0]) or not np.allclose(p["A"], [61.958, 25]):
        problems.append("P1 or A is not where it should be")
    if abs(r["d_ap1"] - d_by_hand) > 1e-9:
        problems.append("|A-P1| differs from the hand calculation")
    if not r["ok"] or r["warnings"]:
        problems.append(f"not cleanly reachable: {r['warnings']}")
    text = (f"1500 us -> servo {sim.servo_angle(1500):.0f} deg -> femur {r['femur_deg']:.0f} deg, crank {r['crank_deg']:.0f} deg (horizontal).\n"
            f"P1 = ({p['P1'][0]:.2f}, {p['P1'][1]:.2f}), A = ({p['A'][0]:.3f}, {p['A'][1]:.2f}), "
            f"|A-P1| = {r['d_ap1']:.2f} mm (by hand: {d_by_hand:.2f}).\n"
            f"P0 = ({p['P0'][0]:.2f}, {p['P0'][1]:.2f}), foot = ({p['foot'][0]:.2f}, {p['foot'][1]:.2f}), "
            f"no warnings.")
    if problems:
        text += "\nProblems: " + "; ".join(problems)
    return not problems, text


def brute_force_p0(a, p1):
    """Find P0 a completely DIFFERENT way, to cross-check circle_intersection().

    Walk all the way round the circle of radius 25 around P1 in 200,000 tiny steps.
    At each step measure how far the point is from A. P0 is where that distance passes
    through exactly 55.744 mm, i.e. where (distance - 55.744) changes sign.
    No Pythagoras trick, no formulas: just "try every point and see".
    """
    phi = np.linspace(0, 2 * np.pi, 200_001)                                   # angles all the way round
    ring = p1 + sim.L_TIBIA_LEVER * np.column_stack([np.cos(phi), np.sin(phi)])   # every point 25 mm from P1
    error = np.linalg.norm(ring - a, axis=1) - sim.L_LINK                      # distance to A minus 55.744
    sign_changes = np.where(np.sign(error[:-1]) != np.sign(error[1:]))[0]       # indexes where the sign flips
    roots = []
    for k in sign_changes:
        t = error[k] / (error[k] - error[k + 1])                 # how far between sample k and k+1 the zero is
        roots.append(ring[k] + t * (ring[k + 1] - ring[k]))      # straight-line interpolation between the samples
    return roots


def check_against_brute_force():
    """Compare circle_intersection() with brute_force_p0() on a 100 us grid, both branches."""
    worst, poses, disagreements = 0.0, 0, []
    for femur in range(sim.FEMUR_PWM_RANGE[0], sim.FEMUR_PWM_RANGE[1] + 1, 100):
        for knee in range(sim.KNEE_PWM_RANGE[0], sim.KNEE_PWM_RANGE[1] + 1, 100):
            plus = sim.forward_kinematics(femur, knee, +1)
            minus = sim.forward_kinematics(femur, knee, -1)
            roots = brute_force_p0(plus["points"]["A"], plus["points"]["P1"])
            poses += 1
            if not plus["ok"]:                                   # FK says impossible -> brute force must find nothing
                if roots:
                    disagreements.append((femur, knee, "FK says impossible, brute force found P0"))
                continue
            if len(roots) != 2:
                disagreements.append((femur, knee, f"brute force found {len(roots)} solutions"))
                continue
            for r in (plus, minus):                              # each branch must match one brute-force root
                gap = min(np.linalg.norm(r["points"]["P0"] - root) for root in roots)
                worst = max(worst, gap)
    passed = not disagreements and worst < 1e-3
    text = (f"Found P0 a second, independent way (walking round a circle) at {poses} poses.\n"
            f"Disagreements about what is possible: {len(disagreements)}. The positions differ by at most "
            f"{worst:.1e} mm.")
    if disagreements:
        text += f"\nDisagreements: {disagreements[:5]}"
    return passed, text


def check_branch(results_plus, results_minus):
    """Follow the leg step by step from neutral and check that branch +1 is the shape it keeps.

    A real linkage can't teleport. So start at neutral with branch +1 and move one 10 us step
    at a time. At each step there are two possible P0s: keep the one NEAREST to where P0 just
    was. Then compare with what branch +1 says. We stay inside the no-warning area, because at
    a warning the two P0s almost touch and "nearest" stops meaning anything.

    What this can NOT prove: that the real leg was put together as branch +1. The only evidence
    here is that branch +1 has the foot pointing down at neutral and branch -1 has it up.
    """
    neutral = results_plus[(1500, 1500)]["points"]
    neutral_minus = results_minus[(1500, 1500)]["points"]
    foot_down = neutral["foot"][1] < 0 < neutral_minus["foot"][1]

    tracked = {(1500, 1500): neutral["P0"]}                 # poses visited so far -> the P0 we followed there
    to_visit = [(1500, 1500)]                                # poses whose neighbours we still have to look at
    mismatches = 0
    while to_visit:
        femur, knee = to_visit.pop()
        for nxt in ((femur + 10, knee), (femur - 10, knee), (femur, knee + 10), (femur, knee - 10)):
            r = results_plus.get(nxt)                        # .get gives None if we walked off the grid
            if nxt in tracked or r is None or not r["ok"] or r["warnings"]:
                continue
            plus, minus = r["points"]["P0"], results_minus[nxt]["points"]["P0"]
            here = tracked[(femur, knee)]                    # where P0 was one step ago
            if sim.distance(minus, here) < sim.distance(plus, here):
                mismatches += 1                              # the leg would really have gone to the other branch
                tracked[nxt] = minus
            else:
                tracked[nxt] = plus
            to_visit.append(nxt)

    no_warning = sum(r["ok"] and not r["warnings"] for r in results_plus.values())
    passed = bool(foot_down and mismatches == 0 and len(tracked) == no_warning)
    text = (f"At neutral, branch +1 has the foot down (y = {neutral['foot'][1]:.1f}); "
            f"branch -1 has it at y = {neutral_minus['foot'][1]:.1f}.\n"
            f"Followed the leg from neutral through {len(tracked):,} of {no_warning:,} no-warning poses: "
            f"{mismatches} flips to the other branch.\n"
            "NOT proved: that your real leg is assembled as branch +1. Compare it by eye.")
    return passed, text


def check_singularities(results_plus):
    """Cross-check the alignment rules against a numerical test that knows nothing about them.

    Nudge each servo a tiny bit and see which way the foot moves. Two servos give two arrows.
    If the arrows are parallel, the foot can only move along one line: a singularity. The area
    between the arrows (a 2D cross product) is 0 there, and changes sign when crossing it.
    Geometry says that happens when the crank lines up with the push-rod OR the femur lines
    up with the tibia. So the area's sign must follow the sign of
    (crank/push-rod bend) x (femur/tibia bend).
    """
    tiny = 1e-4                                              # nudge size in degrees
    tested, same = 0, 0
    for r in results_plus.values():
        if not r["ok"] or r["warnings"]:
            continue
        bends = bend(r["points"], "M1", "A", "P0") * bend(r["points"], "M2", "P1", "foot")
        if abs(bends) < 1e-6:                                # practically on a singularity: no sign to compare
            continue

        def foot(d_femur, d_crank):                          # foot position after a nudge
            return sim.forward_kinematics_from_angles(
                r["femur_deg"] + d_femur, r["crank_deg"] + d_crank, +1)["points"]["foot"]

        u = foot(tiny, 0) - foot(-tiny, 0)                   # foot movement when only the femur is nudged
        v = foot(0, tiny) - foot(0, -tiny)                   # foot movement when only the crank is nudged
        tested += 1
        same += int((u[0] * v[1] - u[1] * v[0]) * bends > 0)
    agree = max(same, tested - same)                         # all the same or all opposite are both fine
    return tested > 0 and agree == tested, (
        f"Nudged both servos at {tested:,} poses: the foot's movement agrees with the geometry rules at {agree:,}.")


# =============================================================================
# 3. THE WORKSPACE PLOT
# =============================================================================

def plot_workspace(status, results, save_path):
    """Left: every reachable foot position. Right: a map of all PWM combinations."""
    fig, (ax_foot, ax_map) = plt.subplots(1, 2, figsize=(15, 9))     # one window, two plots side by side
    fig.suptitle("Hexapod leg FK validation (branch +1, 10 us steps): "
                 "reachable means the maths works, NOT that it's mechanically safe", fontsize=11)

    # ---- Left: foot positions, one dot per reachable pose, coloured by warning ----
    for code in range(IMPOSSIBLE):                                     # 0 to 4; impossible poses have no foot
        feet = [r["points"]["foot"] for r in results.values() if r["ok"] and classify(r) == code]
        if feet:
            feet = np.array(feet)                                      # list of points -> table with columns x, y
            ax_foot.scatter(feet[:, 0], feet[:, 1], s=2, color=STATUS_COLOURS[code],
                            label=f"{STATUS_NAMES[code]} ({len(feet):,})")
    # The neutral leg drawn in black for reference
    n = sim.forward_kinematics(1500, 1500, +1)["points"]
    for start, end in [("M2", "M1"), ("M2", "P1"), ("M1", "A"), ("A", "P0"), ("P0", "foot")]:
        ax_foot.plot([n[start][0], n[end][0]], [n[start][1], n[end][1]], color="k", lw=2)
    ax_foot.plot([], [], color="k", lw=2, label="leg at 1500 / 1500")   # empty line, just for the legend
    ax_foot.set_aspect("equal")
    ax_foot.grid(True, alpha=0.3)
    ax_foot.set_xlabel("x [mm]  (+ = away from body)")
    ax_foot.set_ylabel("y [mm]  (+ = up)")
    ax_foot.set_title("Where the foot can be (every reachable slider combination)")
    ax_foot.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2, fontsize=8, markerscale=4)

    # ---- Right: the PWM map, one coloured square per femur/knee combination ----
    step = 5                                                           # half a 10 us step, so squares are centred
    ax_map.imshow(status, origin="lower", cmap=ListedColormap(STATUS_COLOURS), vmin=0, vmax=IMPOSSIBLE,
                  extent=[FEMUR_PWMS[0] - step, FEMUR_PWMS[-1] + step, KNEE_PWMS[0] - step, KNEE_PWMS[-1] + step],
                  aspect="auto", interpolation="nearest")
    # imshow draws a grid of numbers as a picture: status 0 -> first colour, 5 -> last colour.
    # origin="lower" puts row 0 (knee 900) at the bottom; extent says which PWM values the edges are.
    ax_map.plot(1500, 1500, "k*", ms=14)
    ax_map.annotate("neutral 1500/1500", (1500, 1500), xytext=(8, 8), textcoords="offset points")
    ax_map.plot(1700, 2300, "kX", ms=10)
    ax_map.annotate("1700/2300: your photo pose,\nimpossible in this model", (1700, 2300), xytext=(-185, -6), textcoords="offset points")
    ax_map.set_xlabel("femur PWM (M2) [us]")
    ax_map.set_ylabel("knee PWM (M1) [us]")
    ax_map.set_title("Every slider combination")
    counts = [int((status == code).sum()) for code in range(IMPOSSIBLE + 1)]   # how many squares of each colour
    ax_map.legend(handles=[Patch(color=STATUS_COLOURS[c], label=f"{STATUS_NAMES[c]} ({counts[c]:,})")
                           for c in range(IMPOSSIBLE + 1)],
                  loc="upper center", bbox_to_anchor=(0.5, -0.1), ncol=2, fontsize=8)

    fig.text(0.5, 0.01, "Not modelled: collisions between parts, servo end stops, load, the gap between "
             "commanded and real servo angle.", ha="center", fontsize=9, color="dimgray")
    fig.tight_layout(rect=[0, 0.03, 1, 0.95])                          # tidy spacing, leaving room for the titles
    fig.savefig(save_path, dpi=120)
    return fig


# =============================================================================
# 4. RUN EVERYTHING AND REPORT
# =============================================================================

def run_all_checks():
    """Sweep both branches and run every check. Returns (list of (name, passed, text), status, results_plus)."""
    status_plus, results_plus = sweep(+1)
    _status_minus, results_minus = sweep(-1)
    checks = [
        ("Link lengths never change", *check_link_lengths(list(results_plus.values()) + list(results_minus.values()))),
        ("Neutral pose (1500 / 1500)", *check_neutral()),
        ("Circle intersection agrees with a brute-force search", *check_against_brute_force()),
        ("Branch +1 is kept from neutral, with no flips", *check_branch(results_plus, results_minus)),
        ("Singularity rules agree with nudging the servos", *check_singularities(results_plus)),
    ]
    # The * "unpacks" the (passed, text) pair into the tuple, giving (name, passed, text).
    return checks, status_plus, results_plus


if __name__ == "__main__":
    print("Sweeping every slider combination in 10 us steps, both branches... (a few seconds)\n")
    checks, status, results = run_all_checks()

    for name, passed, text in checks:
        print(f"[{'PASS' if passed else 'FAIL'}] {name}")
        for line in text.split("\n"):
            print("       " + line)
        print()

    total = status.size                                                # number of squares in the grid
    print(f"Workspace summary, branch +1 ({total:,} slider combinations):")
    for code in range(IMPOSSIBLE + 1):
        count = int((status == code).sum())
        print(f"   {STATUS_NAMES[code]:32s} {count:6,}  ({100 * count / total:4.1f} %)")
    print("\nReminder: 'reachable' only means the links can connect on paper. It is NOT a safety rating.")

    path = Path(__file__).parent / "fk_workspace.png"                  # save next to this script
    plot_workspace(status, results, path)
    print(f"\nWorkspace plot saved to: {path}")
    plt.show()                                                         # open the window (close it to finish)
