"""
HEXAPOD LEG - INVERSE KINEMATICS (IK)

Forward kinematics (run_fk_simulator.py):  motor angles IN  ->  foot position OUT
Inverse kinematics (this file):            foot position IN ->  motor angles OUT

SIMULATION ONLY. Nothing here talks to the ESP32 or moves a motor.
"Solved" means the geometry works. It does NOT mean the pose is mechanically safe.

How to run the worked example (in the "hexapod simulations" folder):
    .venv\\Scripts\\python inverse_kinematics.py

THE IDEA: undo the forward kinematics, one motor at a time.

    target (X, Y, Z)
       |  Step 1  undo the coxa       turn the target back into the flat 2D leg
       v
    flat target (x, y)
       |  Step 2  femur               triangle M2 - P1 - foot, cosine rule
       v
    P1, and then P0                   (P0, P1 and the foot are on one straight line)
       |  Step 3  crank               triangle M1 - A - P0, cosine rule
       v
    A, so all three motor angles
       |  Step 4  which branch?       is P0 left (+1) or right (-1) of the line A -> P1
       v
    Step 5  check the PWM limits, and check every answer with the existing FK
    Step 6  choose the answer closest to where the motors are now

THE COSINE RULE (used in steps 2 and 3)
    Pythagoras only works in a triangle with a 90 degree corner. The cosine rule works in EVERY
    triangle. If the sides next to a corner are a and b, and the side opposite it is c:

        c^2 = a^2 + b^2 - 2*a*b*cos(corner)

    (At 90 degrees cos = 0, and it turns into Pythagoras.) We know all three sides and want the corner:

        cos(corner) = (a^2 + b^2 - c^2) / (2*a*b)

    If the right-hand side is above 1 or below -1, the three sides can't make a triangle:
    the target is too far away or too close.

WHY THERE ARE SEVERAL ANSWERS
    Every triangle can be flipped to the other side, like your elbow pointing up or down:
        2 (foot in front of / behind the coxa axis) x 2 (femur up/down) x 2 (crank up/down) = up to 8.
    Most of them fall away, because of the PWM limits or because they're the other assembly branch.

Words used below:
    out             SIGNED distance of the foot from the coxa axis, along the leg: + in front, - behind
    configuration   which way the leg triangle and the crank triangle are flipped
    branch          which of the two ways the push-rod is assembled (see run_fk_simulator.py)
"""

import math                         # sqrt, atan2, acos, ... for single numbers

import numpy as np                  # points as arrays

import run_fk_simulator as sim      # the existing numbers and FK. Nothing is copied, so they can't disagree.


# =============================================================================
# THE NUMBERS
# =============================================================================

MOTORS = ("coxa", "femur", "knee")  # the order used everywhere: (coxa, femur, knee), like the firmware's "set" command

POSITION_TOLERANCE_MM = 0.001       # an answer is only accepted if FK puts the foot this close to the target
ROUNDING = 1e-6                     # computers round numbers: differences this small (mm or us) count as zero
NEAR_FLIP_DEG = 5.0                 # within this angle of a flip point, both flips are nearly the same pose
COXA_JUMP_DEG = 90.0                # front <-> behind with a coxa turn this big is a jump, not a smooth move

# The firmware (main.cpp) also refuses poses where (knee - 1500) - (femur - 1500) is outside this window.
# It's the firmware's cautious START value, changeable with its "couple" command, so here it's a WARNING only.
COUPLING_WINDOW_US = (-300, 300)
PATH_STEP_US = 10                   # the firmware moves every motor 10 us per step, all at the same time


def pwm_ranges():
    """The PWM range of each motor (the existing ones). They are NOT proven mechanically safe."""
    return (sim.COXA_PWM_RANGE, sim.FEMUR_PWM_RANGE, sim.KNEE_PWM_RANGE)


def directions():
    """The direction (+1 or -1) of each motor (the existing settings)."""
    return (sim.COXA_DIRECTION, sim.FEMUR_DIRECTION, sim.KNEE_DIRECTION)


# =============================================================================
# SMALL TOOLS
# =============================================================================

def wrap(angle):
    """The same angle written between -180 and +180 (350 degrees is the same direction as -10)."""
    return (angle + 180) % 360 - 180                            # % = remainder after dividing by 360


def angle_to_pwm(angle, direction):
    """Link angle -> PWM: the existing  angle = direction * (PWM - 1500) / 10  solved for PWM.

    Multiply both sides by 10 * direction (direction * direction = 1) and add 1500:
        PWM = 1500 + 10 * direction * angle
    """
    return sim.NEUTRAL_PWM + sim.US_PER_DEG * direction * angle


def corner(a, b, c):
    """Cosine rule: the corner (in degrees) between sides a and b, opposite side c. None = no such triangle."""
    if c > a + b + ROUNDING or c < abs(a - b) - ROUNDING:       # too long to reach, or too short to fold back to
        return None
    cos_corner = (a**2 + b**2 - c**2) / (2 * a * b)
    cos_corner = max(-1.0, min(1.0, cos_corner))                # rounding can give 1.0000001, which acos rejects
    return math.degrees(math.acos(cos_corner))


def bend(p, q, r):
    """How much the path p -> q -> r bends at q, in degrees: 0 = straight on, + = left, - = right, 180 = folded back."""
    first = sim.angle_of(p, q)                                  # direction of the first part
    second = sim.angle_of(q, r)                                 # direction of the second part
    return wrap(second - first)


def flip_side(angle):
    """Which way a triangle is flipped: +1 or -1. Near a flip point (straight or folded) it's 0 = "could be either"."""
    if abs(angle) < NEAR_FLIP_DEG or abs(angle) > 180 - NEAR_FLIP_DEG:
        return 0
    return 1 if angle > 0 else -1


def configuration(points):
    """(leg flip, crank flip) of a flat 2D pose."""
    return (flip_side(bend(points["M2"], points["P1"], points["foot"])),
            flip_side(bend(points["M1"], points["A"], points["P0"])))


# =============================================================================
# STEP 1 - UNDO THE COXA
# =============================================================================

def undo_coxa(target, coxa_now_deg):
    """3D target -> list of (coxa angle, x, y): the ways to lay the target into the flat 2D leg.

    FK said:  X = out*cos(t) - side*sin(t)     Y = out*sin(t) + side*cos(t)     Z = COXA_OFFSET_Z + y
    (t = coxa angle, out = COXA_OFFSET_X + x, side = COXA_OFFSET_Y)

    Turning never changes the distance to the axis, so  X^2 + Y^2 = out^2 + side^2,  and therefore
        out = + sqrt(X^2 + Y^2 - side^2)     foot in front of the axis
        out = - sqrt(X^2 + Y^2 - side^2)     foot behind the axis (the coxa points the opposite way)
    atan2(Y, X) is the direction of the target, seen from above. atan2(side, out) is the direction the
    foot has before the coxa turns. The coxa has to turn by the difference:
        t = atan2(Y, X) - atan2(side, out)
    With your offsets (all zero) this is just: out = +-sqrt(X^2 + Y^2), t = atan2(Y, X), or the opposite.
    """
    X, Y, Z = target
    side = sim.COXA_OFFSET_Y
    y = Z - sim.COXA_OFFSET_Z                                   # the height only has its offset
    radius = math.hypot(X, Y)                                   # sqrt(X^2 + Y^2) = distance from the coxa axis
    if radius < ROUNDING and abs(side) < ROUNDING:
        # The target is ON the coxa axis: every coxa angle works (singularity). Keep the current one.
        return [(coxa_now_deg, -sim.COXA_OFFSET_X, y)]
    if radius < abs(side) - ROUNDING:                           # closer to the axis than the sideways offset allows
        return []
    size = math.sqrt(max(radius**2 - side**2, 0.0))             # max(..., 0) stops -0.0000001 breaking sqrt
    answers = []
    for out in (size, -size):                                   # in front, behind
        turn = wrap(math.degrees(math.atan2(Y, X) - math.atan2(side, out)))
        answers.append((turn, out - sim.COXA_OFFSET_X, y))      # x is measured from M2, so take the offset off again
    return answers


# =============================================================================
# STEPS 2, 3, 4 - THE FLAT LEG
# =============================================================================

def solve_flat_leg(x, y):
    """Flat target (x, y) -> list of (femur angle, crank angle, branch). An empty list = out of reach."""
    foot = np.array([x, y])
    m1 = np.array(sim.M1)
    answers = []

    # ---- Step 2: the femur. Triangle M2 - P1 - foot with sides 100 (femur), 115 (tibia) and D.
    D = sim.distance(sim.M2, foot)                              # how far the foot is from M2
    if D < ROUNDING:                                            # foot on M2: 100 and 115 can't fold back exactly
        return []
    femur_corner = corner(sim.L_FEMUR, D, sim.L_TIBIA_FOOT)     # the corner at M2
    if femur_corner is None:                                    # D must be between 15 and 215 mm
        return []
    to_foot = sim.angle_of(sim.M2, foot)                        # direction from M2 to the foot
    for leg_flip in (+1, -1):                                   # femur above or below the line M2 -> foot
        femur_deg = wrap(to_foot + leg_flip * femur_corner)
        p1 = sim.point_on_circle(sim.M2, sim.L_FEMUR, femur_deg)
        # P0 is on the same straight line, 25 mm past P1 when you come from the foot.
        arrow = (p1 - foot) / sim.distance(foot, p1)            # an arrow 1 mm long, pointing from the foot to P1
        p0 = p1 + sim.L_TIBIA_LEVER * arrow

        # ---- Step 3: the crank. Triangle M1 - A - P0 with sides 61.958 (crank), 55.744 (push-rod) and E.
        E = sim.distance(m1, p0)                                # how far P0 is from M1
        if E < ROUNDING:
            continue                                            # "continue" = try the next flip
        crank_corner = corner(sim.L_CRANK, E, sim.L_LINK)       # the corner at M1
        if crank_corner is None:                                # the push-rod can't reach: no answer with this flip
            continue
        to_p0 = sim.angle_of(m1, p0)                            # direction from M1 to P0
        for crank_flip in (+1, -1):                             # crank above or below the line M1 -> P0
            crank_deg = wrap(to_p0 + crank_flip * crank_corner)
            a = sim.point_on_circle(sim.M1, sim.L_CRANK, crank_deg)

            # ---- Step 4: which assembly branch is this? FK's rule: +1 = P0 is LEFT of the line A -> P1.
            # The 2D cross product of (A -> P1) and (A -> P0) is positive when P0 is on the left.
            # Dividing by the length of A -> P1 gives the distance in mm of P0 to the line.
            u, v = p1 - a, p0 - a
            length = float(np.hypot(*u))
            if length < ROUNDING:                               # A on top of P1: FK can't use this
                continue
            left = (u[0] * v[1] - u[1] * v[0]) / length
            # P0 exactly ON the line: the two branches meet there, so it belongs to both.
            branches = (+1, -1) if abs(left) < ROUNDING else ((+1,) if left > 0 else (-1,))
            for branch in branches:
                answers.append((femur_deg, crank_deg, branch))
    return answers


# =============================================================================
# STEP 5 - ALL ANSWERS, CHECKED
# =============================================================================

def apply_limit(pwm, low, high):
    """Is this PWM allowed? Returns (allowed, pwm). A value that's only a rounding error outside is moved to the edge."""
    if pwm < low - ROUNDING or pwm > high + ROUNDING:
        return False, pwm
    return True, float(min(max(pwm, low), high))


def position_error(result, target):
    """Distance in mm between an FK result's foot and the target. Infinity if there's no foot."""
    foot = result["points"]["foot"]
    return math.inf if foot is None else sim.distance(foot, target)


def all_solutions(target, coxa_now_deg=0.0):
    """EVERY mathematical answer for a 3D target: both branches, all flips, inside and outside the PWM limits.

    Returns a list of dictionaries. Every one has been checked with the existing FK.
    """
    answers = []
    for coxa_deg, x, y in undo_coxa(target, coxa_now_deg):                  # step 1: front / behind
        for femur_deg, crank_deg, branch in solve_flat_leg(x, y):           # steps 2 to 4
            # Step 5a: angles -> PWM, and the PWM limits.
            angles = (coxa_deg, femur_deg, crank_deg)
            pwm, broken = [], []
            for name, angle, direction, (low, high) in zip(MOTORS, angles, directions(), pwm_ranges()):
                allowed, value = apply_limit(angle_to_pwm(angle, direction), low, high)
                pwm.append(value)
                if not allowed:
                    broken.append(name)                                     # remember which motor can't do it
            # Step 5b: check it with the existing FK. An answer FK doesn't agree with is never returned.
            fk = sim.forward_kinematics_3d(*pwm, branch)
            error = position_error(fk, target)
            if error > POSITION_TOLERANCE_MM:
                continue
            # Step 5c: at a flip point two answers are the same pose. Keep only one.
            if any(s["branch"] == branch and np.allclose(s["pwm"], pwm, atol=ROUNDING, rtol=0) for s in answers):
                continue
            answers.append({"pwm": tuple(pwm), "branch": branch, "outside": broken, "fk": fk, "error": error,
                            "out": sim.COXA_OFFSET_X + fk["planar"]["points"]["foot"][0],
                            "configuration": configuration(fk["planar"]["points"])})
    return answers


# =============================================================================
# STEP 6 - CHOOSE
# =============================================================================

def motor_distance(pwm_a, pwm_b):
    """How far apart two motor positions are (us): Pythagoras with three motors instead of two directions."""
    return math.dist(pwm_a, pwm_b)                              # sqrt(dcoxa^2 + dfemur^2 + dknee^2)


def needs_switch(solution, now):
    """True if going from the FK pose `now` to this solution would flip the leg to another configuration."""
    before, after = configuration(now["planar"]["points"]), solution["configuration"]
    for side_before, side_after in zip(before, after):          # compare the leg flip, then the crank flip
        if side_before * side_after == -1:                      # +1 against -1. (0 = near a flip point: allowed)
            return True
    # Front <-> behind the axis. Sliding THROUGH the axis is smooth, because the coxa hardly turns.
    # Swinging the coxa half a turn round and reaching backwards instead is a jump.
    out_before = sim.COXA_OFFSET_X + now["planar"]["points"]["foot"][0]
    coxa_turn = abs(solution["fk"]["coxa_deg"] - now["coxa_deg"])
    return out_before * solution["out"] < 0 and coxa_turn >= COXA_JUMP_DEG


def path_is_clear(start, goal, branch):
    """Move the motors like the firmware does and check that the linkage closes at EVERY step on the way.

    Each motor goes 10 us per step until it arrives. If the linkage can close the whole way, the push-rod
    never reaches the place where the two branches meet, so it can't change branch.
    Only the geometry is checked: NOT collisions or load.
    """
    _, femur, knee = start                                      # the coxa can't change whether the linkage closes
    while femur != goal[1] or knee != goal[2]:
        femur += max(-PATH_STEP_US, min(PATH_STEP_US, goal[1] - femur))     # at most 10 us towards the goal
        knee += max(-PATH_STEP_US, min(PATH_STEP_US, goal[2] - knee))
        if abs(goal[1] - femur) < ROUNDING:                     # arrived (apart from a rounding error)
            femur = goal[1]
        if abs(goal[2] - knee) < ROUNDING:
            knee = goal[2]
        if not sim.forward_kinematics(femur, knee, branch)["ok"]:
            return False
    return True


def rejected(target, status, reason, solutions=()):
    """The result of a target that wasn't accepted. There's deliberately no PWM in it."""
    return {"ok": False, "status": status, "reason": reason, "target": target, "pwm": None, "angles": None,
            "foot": None, "error": None, "command_pwm": None, "command_error": None, "branch": None,
            "switched": False, "warnings": [], "solutions": list(solutions), "fk": None}


def solve(target, current_pwm=(1500, 1500, 1500), branch=+1, allow_switch=False):
    """Foot target (X, Y, Z) in mm -> motor commands.

    current_pwm    where the motors are now (coxa, femur, knee)
    branch         how the leg is assembled. An answer on the other branch is NEVER chosen.
    allow_switch   may the leg flip to another configuration if there's no other way?

    Returns a dictionary:
        ok             True = solved. If False: status and reason say why, and pwm is None
        angles, pwm    the exact answer, in the order (coxa, femur, knee). angles are LINK angles
                       (0 = neutral), like the panel's "link" column. "knee" is the crank on M1.
        foot, error    where the existing FK puts the foot, and the distance to the target (mm)
        command_pwm    the same rounded to whole us, because the firmware only accepts whole numbers
        command_error  position error of the rounded command (None if it isn't a possible pose)
        warnings       singularity and coupling warnings
        solutions      every mathematical answer that was found (also the ones not chosen)
    """
    # ---- Check the question.
    try:
        target = tuple(float(v) for v in target)
        sensible = len(target) == 3 and all(math.isfinite(v) for v in target)   # isfinite: not infinity, not "nan"
    except (TypeError, ValueError):                             # not numbers at all
        sensible = False
    if not sensible:
        return rejected(None, "BAD TARGET", "The target must be three ordinary numbers.")

    # ---- Where is the leg now?
    now = sim.forward_kinematics_3d(*current_pwm, branch)
    if not now["ok"]:
        return rejected(target, "START IMPOSSIBLE", "The current pose is impossible. Press reset first.")

    # ---- Steps 1 to 5: all answers. Then throw out what isn't allowed, one rule at a time.
    # If a rule leaves nothing over, that rule is the reason the target is rejected.
    found = all_solutions(target, now["coxa_deg"])
    if not found:
        return rejected(target, "UNREACHABLE", "The links can't reach this point.")

    same_branch = [s for s in found if s["branch"] == branch]
    in_limits = [s for s in same_branch if not s["outside"]]
    if not in_limits:
        # Would the mirror-image leg manage it? Then say so. (It's never USED: a real leg can't change branch.)
        if not same_branch or any(not s["outside"] for s in found if s["branch"] != branch):
            return rejected(target, "OTHER BRANCH", "Only the other assembly branch can reach this.", found)
        names = sorted({name for s in same_branch for name in s["outside"]}, key=MOTORS.index)
        return rejected(target, "PWM LIMIT", "Outside the PWM range of: " + ", ".join(names) + ".", found)

    # ---- Step 6: closest to the current motors first; smooth answers always before switching ones.
    in_limits.sort(key=lambda s: (needs_switch(s, now), motor_distance(s["pwm"], current_pwm)))
    # (sort by a pair: first by False/True, where False comes first, and then by distance)
    allowed = [s for s in in_limits if allow_switch or not needs_switch(s, now)]
    if not allowed:
        return rejected(target, "NEEDS SWITCH", "Only reachable by switching the leg's configuration.", found)

    for chosen in allowed:
        if path_is_clear(current_pwm, chosen["pwm"], branch):
            break                                               # the first one with a clear path wins
    else:                                                       # (for ... else: runs if the loop never hit "break")
        return rejected(target, "PATH BLOCKED", "The move would pass through an impossible pose.", found)

    # ---- The rounded command. +0.5 and floor = round half up, the ordinary way.
    command = tuple(int(math.floor(p + 0.5)) for p in chosen["pwm"])
    command_error = position_error(sim.forward_kinematics_3d(*command, branch), target)

    # ---- Warnings: the ones FK gives for this pose, plus the firmware's coupling rule.
    warnings = list(chosen["fk"]["warnings"])
    coupling = (chosen["pwm"][2] - sim.NEUTRAL_PWM) - (chosen["pwm"][1] - sim.NEUTRAL_PWM)
    if not COUPLING_WINDOW_US[0] <= coupling <= COUPLING_WINDOW_US[1]:
        warnings.append("FIRMWARE COUPLING: its default +-300 us window refuses this")

    fk = chosen["fk"]
    return {"ok": True, "status": "SOLVED", "reason": "", "target": target,
            "pwm": chosen["pwm"], "angles": (fk["coxa_deg"], fk["planar"]["femur_deg"], fk["planar"]["crank_deg"]),
            "foot": tuple(float(v) for v in fk["points"]["foot"]), "error": chosen["error"],
            "command_pwm": command, "command_error": None if math.isinf(command_error) else command_error,
            "branch": branch, "switched": needs_switch(chosen, now), "warnings": warnings,
            "solutions": found, "fk": fk}


# =============================================================================
# WORKED EXAMPLE   (only runs when you start this file directly)
# =============================================================================

def worked_example(target=(30.0, 10.0, -90.0)):
    """Print every step for one target, with the numbers filled in."""
    X, Y, Z = target
    print(f"TARGET  X = {X}, Y = {Y}, Z = {Z} mm.  Motors now: 1500 / 1500 / 1500, branch +1\n")

    result = solve(target)
    if not result["ok"]:                                        # e.g. if you changed the target to one that's out of reach
        print("REJECTED:", result["status"], "-", result["reason"])
        return
    p = result["fk"]["planar"]["points"]                        # the joints of the chosen answer, to show the numbers
    coxa, femur, crank = result["angles"]
    out = sim.COXA_OFFSET_X + p["foot"][0]
    print("STEP 1  undo the coxa")
    print(f"   distance from the axis = sqrt({X}^2 + {Y}^2) = {math.hypot(X, Y):.3f} mm  -> out = {out:.3f}")
    print(f"   coxa angle = atan2({Y}, {X}) = {coxa:.3f} deg")
    print(f"   flat target: x = {p['foot'][0]:.3f}, y = {p['foot'][1]:.3f}\n")

    D, to_foot = sim.distance(sim.M2, p["foot"]), sim.angle_of(sim.M2, p["foot"])
    c = corner(sim.L_FEMUR, D, sim.L_TIBIA_FOOT)
    print("STEP 2  femur: triangle M2 - P1 - foot, sides 100, 115 and D")
    print(f"   D = sqrt(x^2 + y^2) = {D:.3f} mm      direction M2 -> foot = {to_foot:.3f} deg")
    print(f"   cos(corner) = (100^2 + D^2 - 115^2) / (2 * 100 * D) = {math.cos(math.radians(c)):.5f}  -> corner = {c:.3f} deg")
    print(f"   femur = {to_foot:.3f} + {c:.3f} = {wrap(to_foot + c):.3f}   or   {to_foot:.3f} - {c:.3f} = {wrap(to_foot - c):.3f}")
    print(f"   chosen: {femur:.3f} deg  -> P1 = ({p['P1'][0]:.3f}, {p['P1'][1]:.3f}), P0 = ({p['P0'][0]:.3f}, {p['P0'][1]:.3f})\n")

    E, to_p0 = sim.distance(sim.M1, p["P0"]), sim.angle_of(sim.M1, p["P0"])
    c = corner(sim.L_CRANK, E, sim.L_LINK)
    print("STEP 3  crank: triangle M1 - A - P0, sides 61.958, 55.744 and E")
    print(f"   E = distance M1 to P0 = {E:.3f} mm      direction M1 -> P0 = {to_p0:.3f} deg")
    print(f"   cos(corner) = (61.958^2 + E^2 - 55.744^2) / (2 * 61.958 * E) = {math.cos(math.radians(c)):.5f}  -> corner = {c:.3f} deg")
    print(f"   crank = {wrap(to_p0 + c):.3f}   or   {wrap(to_p0 - c):.3f}      chosen: {crank:.3f} deg\n")

    print("STEP 4 + 5  all mathematical answers (coxa, femur, knee PWM)")
    for s in result["solutions"]:
        note = "outside PWM range of " + ", ".join(s["outside"]) if s["outside"] else "inside the PWM ranges"
        print(f"   {s['pwm'][0]:8.1f} {s['pwm'][1]:8.1f} {s['pwm'][2]:8.1f}   branch {s['branch']:+d}   {note}")

    print("\nSTEP 6  chosen: PWM = 1500 + 10 * direction * angle")
    for name, angle, direction, pwm in zip(MOTORS, result["angles"], directions(), result["pwm"]):
        print(f"   {name:5s} 1500 + 10 * ({direction:+d}) * ({angle:.3f}) = {pwm:.3f} us")
    print("   FK check: foot = ({:.4f}, {:.4f}, {:.4f})".format(*result["foot"]), f" error {result['error']:.1e} mm")
    rounded = "impossible pose" if result["command_error"] is None else f"error {result['command_error']:.3f} mm"
    print(f"   rounded for the firmware: {result['command_pwm']}  {rounded}")
    print("   warnings:", result["warnings"] or "none", "\n   (solved does NOT mean mechanically safe)")


if __name__ == "__main__":
    worked_example()
