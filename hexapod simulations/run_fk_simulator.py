"""
HEXAPOD LEG - FORWARD KINEMATICS SIMULATOR  (everything in one file)

What it does:
    You move three sliders (the PWM pulses for the coxa, femur and knee servos).
    The program works out where every joint of the leg ends up, and draws it.
    "Forward kinematics" = servo positions IN, joint positions OUT.

Two modes:
    FK mode - you move the motors, the program calculates the foot (this file)
    IK mode - you choose where the foot should go, the program calculates the motors
              (the maths is in inverse_kinematics.py, this file only has the controls)

This is a SIMULATION ONLY. It never talks to the ESP32 and never moves a motor.

How to run (in a terminal opened in the "hexapod simulations" folder):
    .venv\\Scripts\\python run_fk_simulator.py

The file is split into 5 parts. Read them top to bottom:
    PART 1 - the numbers           (leg sizes, motor directions, slider ranges)
    PART 2 - the maths             (PWM -> angles -> 2D positions -> 3D positions)
    PART 3 - what the window says  (turning results into text)
    PART 4 - the window            (sliders, buttons, drawing)
    PART 5 - start-up              (what happens when you run the file)

The whole program in one picture:

    sliders (PWM)
       |  link_angle()                      PWM -> angle of each motor
       v
    femur angle, crank angle, coxa angle
       |  forward_kinematics()              femur + crank -> flat 2D leg (x, y)
       v
    2D joint positions
       |  forward_kinematics_3d()           swing the flat leg round the coxa axis
       v
    3D joint positions (X, Y, Z)
       |  LegWindow.update()                move the drawings, change the numbers
       v
    the screen

Python words you'll meet below:
    def name(...)       a function: a named recipe. `return` hands back its answer.
    { "key": value }    a dictionary: a box of values with labels. d["key"] takes one out.
    [a, b, c]           a list. (a, b, c) is a tuple: a list that can't change.
    None                "nothing": used here for a joint that couldn't be calculated.
    f"...{x}..."        a text with the value of x filled in.
    [f(x) for x in xs]  a list made by doing f(x) for every x in xs.

Coordinate system (looking at the leg from the side):
    - (0, 0) is M2, the femur servo shaft (the LOWER motor)
    - +x points away from the body, +y points up
    - angles are measured from the +x axis, counter-clockwise = positive,
      so -10 degrees means "10 degrees below horizontal"
    - all lengths are in millimetres

Second coordinate system, for the whole leg in 3D (see "FROM 2D TO 3D" in PART 2):
    - the coxa rotation axis is the vertical line X = 0, Y = 0
    - X = the leg's outward direction at neutral coxa, Y = sideways, Z = up
    - to keep them apart: small x, y = the flat 2D drawing, capital X, Y, Z = 3D
"""

import numpy as np                                            # numpy: maths on (x, y) points
import matplotlib.pyplot as plt                               # matplotlib: draws the window
from matplotlib.transforms import Bbox                        # Bbox: a rectangle, used by the fast drawing
from matplotlib.widgets import Button, CheckButtons, RadioButtons, Slider   # ready-made sliders and buttons


# =============================================================================
# PART 1 - THE NUMBERS
# If you re-measure something, change it here. Nothing else needs to change.
# =============================================================================

# --- Where the two servo shafts are (x, y) in mm ---
M2 = (0.0, 0.0)      # femur servo (lower motor), the origin of the drawing
M1 = (0.0, 25.0)     # knee servo (upper motor), 25 mm straight above M2

# --- Length of every rigid part, in mm ---
L_CRANK = 61.958        # M1 -> A    : knee servo horn (the "crank")
L_LINK = 55.744         # A  -> P0   : push-rod from the horn to the top of the tibia
L_FEMUR = 100.0         # M2 -> P1   : femur (P1 is the knee pivot)
L_TIBIA_LEVER = 25.0    # P0 -> P1   : short part of the tibia ABOVE the knee pivot
L_TIBIA_FOOT = 115.0    # P1 -> foot : the part of the tibia BELOW the knee pivot

# --- Where M2 is, measured from the coxa rotation axis, when the coxa is at neutral (mm) ---
# You confirmed on 2026-11-29 that all three are zero: M2 sits exactly on the coxa axis.
COXA_OFFSET_X = 0.0     # how far M2 is OUTWARD from the axis
COXA_OFFSET_Y = 0.0     # how far M2 is SIDEWAYS from the axis
COXA_OFFSET_Z = 0.0     # how far M2 is ABOVE the height you choose to call Z = 0

# --- Slider ranges, copied from the firmware's software limits ---
# These only say what PWM the firmware ACCEPTS. They are NOT proven safe for the hardware.
FEMUR_PWM_RANGE = (600, 2100)   # firmware: femur on channel 2
KNEE_PWM_RANGE = (900, 2400)    # firmware: knee on channel 1
COXA_PWM_RANGE = (600, 2400)    # MG996R on channel 0: the range that was OBSERVED, NOT a validated safety limit
NEUTRAL_PWM = 1500              # neutral pulse = servo angle 90 deg

# --- PWM -> servo angle, exactly like the firmware ---
# The firmware prints  servo_angle = (PWM - 600) / 10.
# So 600 us = 0 deg, 1500 us = 90 deg, 2400 us = 180 deg (10 us per degree).
PWM_AT_0_DEG = 600
US_PER_DEG = 10
NEUTRAL_SERVO_DEG = (NEUTRAL_PWM - PWM_AT_0_DEG) / US_PER_DEG    # = 90 deg

# --- Motor directions ---
# At neutral (1500 us = 90 deg) we ASSUME the femur and the crank are both horizontal.
# Moving away from 90 deg turns the link up or down. Which way depends on how the servo is
# mounted, so it is set here:
#   -1 = a bigger PWM turns the link CLOCKWISE in this view (the far end goes DOWN)
#   +1 = a bigger PWM turns the link COUNTER-CLOCKWISE (the far end goes UP)
# UNVERIFIED: -1 comes from ASSUMING the old photo angles were measured BELOW horizontal.
# Check on the real leg: does raising each PWM slightly move that link's end down?
FEMUR_DIRECTION = -1
KNEE_DIRECTION = -1
# The coxa turns the whole leg sideways. Seen from above, a bigger PWM turns it:
#   +1 = counter-clockwise (towards +Y),  -1 = clockwise (towards -Y)
# UNVERIFIED on the real leg: +1 is a placeholder.
COXA_DIRECTION = +1

# --- When to show warnings (these are display choices, NOT mechanical limits) ---
TRANSMISSION_WARN_DEG = 25.0   # warn if the push-rod is within 25 deg of being in line with the tibia lever
REACH_MARGIN_WARN_MM = 2.0     # warn if the linkage is within 2 mm of not being able to close
IN_LINE_WARN_DEG = 5.0         # warn if two links are within 5 deg of one straight line (same as validate_fk.py)
COXA_AXIS_WARN_MM = 5.0        # warn if the foot is within 5 mm of the place where the coxa loses control

# How far apart A and P1 are ALLOWED to be. P0 has to sit L_LINK from A and L_TIBIA_LEVER from P1:
D_MIN = abs(L_LINK - L_TIBIA_LEVER)   # push-rod folded fully back over the lever (30.744 mm)
D_MAX = L_LINK + L_TIBIA_LEVER        # push-rod and lever stretched in one straight line (80.744 mm)


# =============================================================================
# PART 2 - THE MATHS
#   2A: PWM -> angle
#   2B: small geometry tools
#   2C: 2D forward kinematics (the flat leg)
#   2D: from 2D to 3D (the coxa)
# =============================================================================

# ----------------------------------------------------------------------------- 2A: PWM -> angle

def servo_angle(pwm):
    """PWM in microseconds -> servo angle in degrees, the same formula as the ESP32 firmware.

    This is the angle the servo was TOLD to go to. The MG996R can't report where it
    really is, so we take the command as the truth (a simplifying assumption).
    """
    return (pwm - PWM_AT_0_DEG) / US_PER_DEG          # e.g. (1500 - 600) / 10 = 90


def link_angle(pwm, direction):
    """PWM -> angle of the driven link in the drawing (0 = horizontal, + = counter-clockwise).

        link angle = direction * (servo angle - 90)

    (servo angle - 90) is how far the servo has turned away from neutral.
    Multiplying by the direction (+1 or -1) says which way that turns the link.
    Example: femur PWM 1700 -> servo 110 deg -> 20 deg past neutral -> -1 * 20 = -20 deg (20 deg below horizontal)
    """
    angle = direction * (servo_angle(pwm) - NEUTRAL_SERVO_DEG)
    return angle + 0.0      # + 0.0 turns the computer quirk "-0.0" (from -1 * 0) into a plain 0.0


# ----------------------------------------------------------------------------- 2B: small geometry tools

def point_on_circle(center, radius, angle_deg):
    """Far end of a bar of length `radius` that rotates around `center`.

        x = center_x + radius * cos(angle)    cos = how much of the bar points sideways
        y = center_y + radius * sin(angle)    sin = how much of the bar points up
    """
    a = np.radians(angle_deg)                                       # numpy's cos/sin need radians, not degrees
    return np.array(center) + radius * np.array([np.cos(a), np.sin(a)])


def distance(p, q):
    """Straight-line distance between two points: sqrt(dx^2 + dy^2), i.e. Pythagoras."""
    return float(np.linalg.norm(np.array(q) - np.array(p)))        # norm = length of the vector q - p


def angle_of(p, q):
    """Direction of the line p -> q in degrees (0 = pointing right, 90 = pointing up).

    atan2(dy, dx) works in all four directions, unlike plain atan(dy / dx),
    which can't tell "up-right" from "down-left".
    """
    return float(np.degrees(np.arctan2(q[1] - p[1], q[0] - p[0])))


def angle_at(vertex, p, q):
    """Angle (0 to 180 deg) at `vertex` between the lines vertex->p and vertex->q.

    Uses the dot product:  cos(angle) = (u . v) / (|u| * |v|)
    The dot product is big when two arrows point the same way and 0 when they are at
    90 deg. Dividing by both lengths leaves only cos(angle).
    """
    u = np.array(p) - vertex                                        # arrow from the vertex to p
    v = np.array(q) - vertex                                        # arrow from the vertex to q
    c = np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v))      # cos(angle)
    return float(np.degrees(np.arccos(np.clip(c, -1, 1))))         # clip: rounding can give 1.0000001, which arccos rejects


def circle_intersection(c0, r0, c1, r1, branch):
    """Find a point that is r0 away from c0 AND r1 away from c1.

    Picture two circles on paper. They usually cross in 2 places.
    `branch` (+1 or -1) picks which one: +1 = left of the line c0 -> c1, -1 = right.
    Returns None if the circles don't touch (the leg can't be put together like that).

    The two crossing points sit on a line at 90 deg to the line c0 -> c1. Call the spot
    where those two lines meet M. That gives two right-angled triangles, so by Pythagoras:
        r0^2 = a^2 + h^2              (triangle c0, M, crossing point)
        r1^2 = (d - a)^2 + h^2        (triangle c1, M, crossing point)
    Subtract the second from the first and solve:
        a = (r0^2 - r1^2 + d^2) / (2d)    how far along c0 -> c1 the point M is
        h = sqrt(r0^2 - a^2)              how far the crossing points are to the side of M
    """
    # Step 1: how far apart are the centres, and can the circles cross at all?
    c0, c1 = np.array(c0), np.array(c1)                 # turn (x, y) tuples into numpy arrays so we can add/subtract them
    d = distance(c0, c1)                                # distance between the two centres
    if d > r0 + r1 or d < abs(r0 - r1) or d == 0:       # too far apart, or one circle inside the other -> they never cross
        return None
    # Step 2: the two distances from the formulas above.
    a = (r0**2 - r1**2 + d**2) / (2 * d)                # along the centre line, from c0 to M
    h = np.sqrt(max(r0**2 - a**2, 0))                   # sideways from M; max(..., 0) stops -0.0000001 rounding breaking sqrt
    # Step 3: two arrows of 1 mm: one along the centre line, one at 90 deg to it.
    u = (c1 - c0) / d                                   # an arrow 1 mm long, pointing from c0 to c1
    left = np.array([-u[1], u[0]])                      # the same arrow turned 90 deg to the left: (x, y) -> (-y, x)
    # Step 4: start at c0 and walk along both arrows to the crossing point.
    return c0 + a * u + branch * h * left               # walk a along the line, then h to the left (+1) or right (-1)


# ----------------------------------------------------------------------------- 2C: 2D forward kinematics

def planar_warnings(d_ap1, transmission_deg):
    """The two warnings of the 2D leg, as a list of texts (empty = no problems found)."""
    warnings = []
    # 1) Reach: if |A-P1| is nearly D_MIN or D_MAX, the two circles only just touch. P0 then
    #    jumps a lot for a tiny servo movement, and the leg can jam or flip.
    if D_MAX - d_ap1 < REACH_MARGIN_WARN_MM or d_ap1 - D_MIN < REACH_MARGIN_WARN_MM:
        warnings.append("NEAR SINGULARITY: the linkage can only just close")
    # 2) Transmission angle: near 0 or 180 deg the push-rod pushes straight along the lever
    #    instead of turning it, so the knee servo has almost no leverage.
    if transmission_deg < TRANSMISSION_WARN_DEG or transmission_deg > 180 - TRANSMISSION_WARN_DEG:
        warnings.append("POOR TRANSMISSION: the knee servo has little leverage")
    return warnings


def forward_kinematics_from_angles(femur_deg, crank_deg, branch):
    """Link angles -> position of every joint. This is the geometry, with no PWM involved.

    Step 1: femur angle -> P1    (end of the femur, on a circle around M2)
    Step 2: crank angle -> A     (end of the knee horn, on a circle around M1)
    Step 3: P0 has to be L_LINK from A AND L_TIBIA_LEVER from P1, so it's a circle intersection
    Step 4: collect what we know so far (and stop here if the leg can't close)
    Step 5: foot = carry on along the straight line P0 -> P1 for another L_TIBIA_FOOT mm
    Step 6: extra angles for the info panel
    Step 7: warnings

    Returns a dictionary (a labelled box of results) that the window and the tests read.
    """
    p1 = point_on_circle(M2, L_FEMUR, femur_deg)                      # Step 1
    a = point_on_circle(M1, L_CRANK, crank_deg)                       # Step 2
    p0 = circle_intersection(a, L_LINK, p1, L_TIBIA_LEVER, branch)    # Step 3 (None if it can't close)

    # Step 4: collect the results in a dictionary.
    result = {
        "ok": p0 is not None,                       # True = the links can physically connect (maths only!)
        "femur_deg": femur_deg,
        "crank_deg": crank_deg,
        "points": {"M2": np.array(M2), "M1": np.array(M1), "A": a, "P1": p1, "P0": p0, "foot": None},
        "d_ap1": distance(a, p1),                   # A-P1 distance, used for the reach check
        "warnings": [],                             # list of text warnings, empty = no problems found
    }
    # (The warning texts deliberately contain no changing numbers: the window then only
    #  has to redraw them when a warning appears or disappears. The numbers are in the panel.)

    if p0 is None:                                  # the circles didn't cross, so stop here
        side = "too far apart" if result["d_ap1"] > D_MAX else "too close together"
        result["warnings"].append(f"IMPOSSIBLE: A and P1 are {side} for the push-rod + lever")
        return result

    # Step 5: the tibia is one straight piece, so the foot continues the P0 -> P1 direction.
    tibia_dir = (p1 - p0) / distance(p0, p1)        # an arrow 1 mm long, pointing from P0 down to P1
    foot = p1 + L_TIBIA_FOOT * tibia_dir            # go 115 mm further along that arrow
    result["points"]["foot"] = foot

    # Step 6: extra angles shown in the info panel
    result["tibia_deg"] = angle_of(p0, foot)                    # which way the tibia points
    result["knee_deg"] = angle_at(p1, M2, foot)                 # angle between femur and tibia at the knee
    result["transmission_deg"] = angle_at(p0, a, p1)            # angle between push-rod and tibia lever

    # Step 7: is this pose close to trouble?
    result["warnings"] = planar_warnings(result["d_ap1"], result["transmission_deg"])
    return result


def forward_kinematics(femur_pwm, knee_pwm, branch):
    """The two PWM values (what the firmware sends) -> position of every joint."""
    # Step 1: PWM -> angles.
    femur_deg = link_angle(femur_pwm, FEMUR_DIRECTION)        # femur servo -> femur angle
    crank_deg = link_angle(knee_pwm, KNEE_DIRECTION)          # knee servo  -> crank angle
    # Step 2: angles -> positions.
    result = forward_kinematics_from_angles(femur_deg, crank_deg, branch)
    result["pwm"] = (femur_pwm, knee_pwm)                     # remember the inputs for the info panel
    return result


# -----------------------------------------------------------------------------
# 2D: FROM 2D TO 3D
#
# Everything above works on a flat sheet of paper: x = outward, y = up.
# Now imagine that sheet is a door, and the coxa axis is its vertical hinge:
#   - swinging the door moves every point on it sideways, but never up or down
#   - every point stays the same distance from the hinge, so it travels on a circle
#   - the drawing ON the door doesn't change, so every link keeps its length
# So 3D FK = the 2D FK we already have, followed by one rotation about a vertical axis.
# -----------------------------------------------------------------------------

def planar_to_3d(local_point, coxa_deg):
    """Put one 2D point (x, y) into 3D (X, Y, Z) for a given coxa angle.

    First slide the point so it's measured from the coxa axis instead of from M2:
        out  = COXA_OFFSET_X + local_x      distance outward
        side = COXA_OFFSET_Y                distance sideways (the same for the whole flat mechanism)
    Then rotate. Turning by theta sends
        a step of 1 mm outward   to  ( cos(theta), sin(theta))
        a step of 1 mm sideways  to  (-sin(theta), cos(theta))     (the same arrow, turned 90 deg left)
    Take `out` steps of the first kind and `side` steps of the second kind, and add them:
        X = out * cos(theta) - side * sin(theta)
        Y = out * sin(theta) + side * cos(theta)
    Height isn't affected by a vertical hinge, so it only gets its offset:
        Z = COXA_OFFSET_Z + local_y
    """
    # Step 1: measure the point from the coxa axis.
    local_x, local_y = local_point                              # unpack the 2D point
    out = COXA_OFFSET_X + local_x                               # outward distance from the coxa axis
    side = COXA_OFFSET_Y                                        # sideways distance from the coxa axis
    # Step 2: rotate it.
    theta = np.radians(coxa_deg)                                # degrees -> radians, because numpy needs radians
    return np.array([out * np.cos(theta) - side * np.sin(theta),    # X
                     out * np.sin(theta) + side * np.cos(theta),    # Y
                     COXA_OFFSET_Z + local_y])                      # Z


def is_in_line(start, middle, end):
    """True if the links start->middle and middle->end are nearly in one line (straight OR folded back)."""
    angle = angle_at(middle, start, end)                        # 180 deg = straight, 0 deg = folded back
    return angle < IN_LINE_WARN_DEG or angle > 180 - IN_LINE_WARN_DEG


def extra_singularity_warnings(planar):
    """Warnings the 2D FK doesn't give. They're kept separate so the validated 2D results don't change.

    At a singularity the leg is still connected, but the foot temporarily can't move in
    some direction, however you turn the servos.
    The coxa rule comes from asking how much 3D movement the three servos give together
    (the "Jacobian determinant"; zero means a direction has been lost):
        det(3D) = -(COXA_OFFSET_X + foot_x) * det(2D)
    So it is zero when the 2D leg is singular, OR when COXA_OFFSET_X + foot_x = 0.
    The coxa angle isn't in the formula, so turning the coxa never causes or cures a singularity.
    """
    if not planar["ok"]:                                        # impossible pose: there's no P0 or foot to check
        return []
    p = planar["points"]
    warnings = []
    # Step 1: the two singularities found by validate_fk.py:
    if is_in_line(p["M1"], p["A"], p["P0"]):                    # crank and push-rod in one line
        warnings.append("CRANK SINGULARITY: crank + push-rod are nearly in line")
    if is_in_line(p["M2"], p["P1"], p["foot"]):                 # femur and tibia in one line
        warnings.append("LEG SINGULARITY: femur + tibia are nearly in line")
    # Step 2: the 3D one:
    out = COXA_OFFSET_X + p["foot"][0]                          # how far OUTWARD the foot is from the coxa axis
    if np.hypot(out, COXA_OFFSET_Y) < COXA_AXIS_WARN_MM:        # hypot = sqrt(a^2 + b^2) = distance from the axis
        # A foot ON the hinge just spins on the spot: turning the coxa doesn't move it at all.
        warnings.append("COXA SINGULARITY: the foot is nearly on the coxa axis")
    elif abs(out) < COXA_AXIS_WARN_MM:
        # Only possible with a sideways offset. The coxa still moves the foot, but in/out,
        # which the femur and knee already do. Nothing is left that moves it sideways.
        warnings.append("COXA SINGULARITY: the foot is level with the coxa axis")
    return warnings


def forward_kinematics_3d(coxa_pwm, femur_pwm, knee_pwm, branch):
    """The three PWM values -> 3D position of every joint.

    The 2D FK does all the linkage maths. This only swings its answer round the coxa axis.
    """
    # Step 1: the flat leg.
    planar = forward_kinematics(femur_pwm, knee_pwm, branch)
    # Step 2: how far the coxa is turned: direction * (PWM - 1500) / 10.
    coxa_deg = link_angle(coxa_pwm, COXA_DIRECTION)
    # Step 3: swing EVERY joint into 3D, not just the foot.
    points = {}
    for name, local_point in planar["points"].items():          # .items() gives each name together with its point
        points[name] = None if local_point is None else planar_to_3d(local_point, coxa_deg)
    # Step 4: collect the results in a dictionary.
    foot = points["foot"]
    return {
        "ok": planar["ok"],                                     # the coxa can't change whether the linkage closes
        "planar": planar,                                       # the complete 2D result, untouched
        "coxa_deg": coxa_deg,
        "points": points,                                       # name -> (X, Y, Z), or None if impossible
        "foot_radius": None if foot is None else float(np.hypot(foot[0], foot[1])),   # foot to coxa axis, seen from above
        "warnings": planar["warnings"] + extra_singularity_warnings(planar),          # + makes a NEW, longer list
        "pwm": (coxa_pwm, femur_pwm, knee_pwm),                 # remember the inputs
    }


# =============================================================================
# PART 3 - WHAT THE WINDOW SAYS   (turning a result into text, no drawing yet)
# =============================================================================

# How each link is drawn: name -> (start joint, end joint, colour, line thickness)
LINKS = {
    "ground M2-M1 (25)":        ("M2", "M1", "dimgray", 6),
    "femur M2-P1 (100)":        ("M2", "P1", "tab:blue", 5),
    "crank M1-A (61.958)":      ("M1", "A", "tab:orange", 4),
    "push-rod A-P0 (55.744)":   ("A", "P0", "tab:purple", 3),
    "tibia lever P0-P1 (25)":   ("P0", "P1", "tab:red", 5),
    "tibia P1-foot (115)":      ("P1", "foot", "tab:green", 5),
}
JOINT_NAMES = ["M2", "M1", "A", "P0", "P1", "foot"]

# While you drag an IK target only these rows are kept up to date, because drawing digits is slow.
# The other rows are blank until you let go, so they can never show old numbers.
LIVE_ROWS = ["foot", "IK target (mm)", "IK target to foot (mm)", "IK error, whole us (mm)"]
HEADING_ROWS = ["SERVO (deg, us)", "JOINT (mm)"]        # these never change

PANEL_COLUMNS = 5       # the info panel has five columns: x, y, X, Y, Z


def show(value, decimals=2):
    """Number -> text with a fixed number of decimals. None (couldn't be calculated) becomes "---"."""
    if value is None:
        return "---"
    rounded = round(float(value), decimals) + 0.0               # + 0.0 turns a confusing "-0.00" into "0.00"
    return f"{rounded:.{decimals}f}"                            # .2f means "2 digits after the point"


def panel_rows(r, ik=None):
    """The whole info panel as a list of rows. Each row is (label, list of number texts).

    `r` is a result of forward_kinematics_3d. `ik` is None in FK mode. In IK mode it's a dictionary
    with the "target" (X, Y, Z) and the "command_error" (both can be None).
    """
    planar = r["planar"]                                        # the 2D result inside the 3D result
    coxa_pwm, femur_pwm, knee_pwm = r["pwm"]                    # unpack the three slider values

    # Step 1: one row per servo. {:+.1f} means 1 decimal, and always show the + or - sign.
    # "PWM" is the exact value, "whole us" is rounded, because the firmware only accepts whole numbers.
    rows = [("SERVO (deg, us)", ["servo", "link", "PWM", "whole us"])]
    for label, pwm, angle in [("femur (M2, ch 2)", femur_pwm, planar["femur_deg"]),
                              ("knee/crank (M1, ch 1)", knee_pwm, planar["crank_deg"]),
                              ("coxa (ch 0)", coxa_pwm, r["coxa_deg"])]:
        rows.append((label, [show(servo_angle(pwm), 1), f"{round(float(angle), 1) + 0.0:+.1f}",
                             show(pwm), show(np.floor(pwm + 0.5), 0)]))   # floor(x + 0.5) = round to a whole number
    rows += [
        ("", []),
        ("JOINT (mm)", ["x", "y", "X", "Y", "Z"]),
    ]

    # Step 2: one row per joint: 2D x, y and then 3D X, Y, Z.
    for name in JOINT_NAMES:
        flat, p3 = planar["points"][name], r["points"][name]
        if flat is None:                                        # impossible pose: this joint has no position
            cells = ["---"] * PANEL_COLUMNS
        else:
            cells = [show(flat[0]), show(flat[1]), show(p3[0]), show(p3[1]), show(p3[2])]
        rows.append((name, cells))

    # Step 3: the extra values. planar.get("...") gives None when the leg couldn't close.
    rows += [
        ("", []),
        ("tibia direction (deg)", [show(planar.get("tibia_deg"), 1)]),
        ("knee femur/tibia (deg)", [show(planar.get("knee_deg"), 1)]),
        ("transmission P0 (deg)", [show(planar.get("transmission_deg"), 1)]),
        ("|A-P1| (mm)", [show(planar["d_ap1"])]),
        ("foot to coxa axis (mm)", [show(r["foot_radius"])]),
    ]

    # Step 4: the IK target next to the calculated foot (the "foot" row above). Empty in FK mode.
    if ik is None:
        rows += [("IK target (mm)", []), ("IK target to foot (mm)", []), ("IK error, whole us (mm)", [])]
    else:
        target, foot = ik["target"], r["points"]["foot"]
        gap = None if target is None or foot is None else distance(foot, target)
        rows += [
            ("IK target (mm)", ["", ""] + (["---"] * 3 if target is None else [show(v) for v in target])),
            ("IK target to foot (mm)", [show(gap, 4)]),
            ("IK error, whole us (mm)", [show(ik["command_error"], 3)]),
        ]

    # Step 5: footnotes, which have no numbers.
    rows += [
        ("", []),
        ("x, y = flat 2D leg from M2.   X, Y, Z = 3D from the coxa axis.", []),
        ("servo = (PWM - 600) / 10: COMMANDED, not measured.", []),
        ("femur/crank: 0 = horizontal, + = up.  coxa: 0 = neutral.", []),
        (f"|A-P1| must stay between {D_MIN:.2f} and {D_MAX:.2f} mm.", []),
    ]

    # Step 6: fill up short rows with empty texts, so every row has exactly five cells.
    return [(label, cells + [""] * (PANEL_COLUMNS - len(cells))) for label, cells in rows]


def status_message(r):
    """Text and colour for the status box. Even green ONLY means the maths works."""
    # Step 1: choose the headline.
    if not r["ok"]:                                             # red: the links can't connect
        text = "GEOMETRICALLY IMPOSSIBLE: the linkage cannot close here."
        colour = "#ffb3b3"
    elif r["warnings"]:                                         # orange (a list counts as True if it isn't empty)
        text = "Mathematically reachable, but NEAR A SINGULARITY.\nNOT verified mechanically safe."
        colour = "#ffe0a0"
    else:                                                       # green
        text = "Mathematically reachable.\nNOT verified mechanically safe (collisions, end stops, load)."
        colour = "#c8f0c8"
    # Step 2: add each warning on its own line ("\n" starts a new line).
    for warning in r["warnings"]:
        text += "\n- " + warning
    return text, colour


# =============================================================================
# PART 4 - THE WINDOW
#
# WHAT IS A CLASS?
#   A class bundles things that belong together. LegWindow holds the sliders, the drawings and the
#   functions that work on them. `self` means "this window": self.sliders is this window's sliders.
#   A function inside a class is called a method. __init__ is the method that runs when you create
#   the window, so start reading there.
#
# WHAT HAPPENS WHEN YOU DRAG A SLIDER?
#   you drag -> matplotlib calls update()
#                 1. forward_kinematics_3d()   calculate the pose
#                 2. move_...()                move the lines and labels (nothing is drawn yet)
#                 3. fill_panel_and_status()   change the texts
#                 4. redraw_changed()          show it on the screen, the fast way
#
# AND IN IK MODE?
#   you type or drag a target -> go_to(target)
#                 1. inverse_kinematics.solve()   which motor angles put the foot there?
#                 2. solved: move the sliders there.  Rejected: leave the leg where it is and say why.
#                 3. update()                     exactly the same as in FK mode, see above
#
# WHY THE FAST WAY? ("blitting")
#   Redrawing the WHOLE window takes about 300 ms: far too slow while dragging. So:
#     1. Everything that moves is marked animated=True. A full redraw then leaves it OUT.
#     2. The window is divided into TILES: one per view, slider and number, and one for the
#        status box. After a full redraw we keep a small picture of every EMPTY tile.
#     3. When something changes, only the changed tiles are repainted: paste the empty picture
#        back (this erases the old drawing) and draw the moving parts on top.
#     4. The finished picture is sent to the screen once ("blit").
# =============================================================================

# Positions are [left, bottom, width, height] as FRACTIONS of the window: 0 = left/bottom edge, 1 = right/top edge.
WINDOW_INCHES = (15, 8.5)
SMALL_WINDOW = (14.0, 7.9)                      # below this size (inches) the fast drawing repaints everything
VIEW_3D_BOX = [0.005, 0.335, 0.36, 0.62]
VIEW_SIDE_BOX = [0.405, 0.565, 0.235, 0.395]
VIEW_TOP_BOX = [0.405, 0.065, 0.235, 0.395]
STATUS_BOX = [0.652, 0.807, 0.348, 0.193]
MODE_BOX = [0.01, 0.255, 0.165, 0.07]
SWITCH_BOX = [0.185, 0.255, 0.18, 0.07]
TARGET_BOXES = {"X": [0.035, 0.057, 0.08, 0.035], "Y": [0.150, 0.057, 0.08, 0.035], "Z": [0.265, 0.057, 0.08, 0.035]}
RESET_BOX = [0.11, 0.008, 0.19, 0.04]
BRANCH_BOX = [0.655, 0.01, 0.335, 0.10]
PANEL_LEFT = 0.655                              # left edge of the panel labels
PANEL_TOP = 0.80                                # height of the first panel row
PANEL_ROW_HEIGHT = 0.0215                       # distance between two rows
PANEL_COLUMN_X = [0.818, 0.862, 0.906, 0.950, 0.994]   # right edge of each number column


def set_line(line, coords):
    """Move a line to new coordinates: [xs, ys] for a flat view, [xs, ys, zs] for the 3D view."""
    if len(coords) == 3:
        line.set_data_3d(*coords)               # * hands the lists over one by one: set_data_3d(xs, ys, zs)
    else:
        line.set_data(*coords)


class LegWindow:
    """The simulator window: three views, info panel, sliders and buttons."""

    # ------------------------------------------------------------------ 4A: building the window

    def __init__(self):
        """Build the window, one step at a time."""
        # Step 1: the things the window has to remember.
        self.branch = +1                        # which of the two linkage solutions is drawn solid
        self.tiles = {}                         # tile name -> its rectangle, moving parts and empty picture
        self.shown = {}                         # tile name -> what it shows on the screen right now
        self.empty_window = None                # picture of the whole window without moving parts (None = not taken yet)

        self.mode = "FK"
        self.target = None                      # IK mode: where the foot should go, (X, Y, Z) or None
        self.ik_text = ""                       # IK mode: the message for the status box
        self.ik_rejected = False                # IK mode: was the last target rejected?
        self.ik_warnings = []                   # IK mode: warnings that FK doesn't know about
        self.command_error = None               # IK mode: position error after rounding the PWM to whole us
        self.typed = {}                         # IK mode: what you've typed so far, e.g. {"X": "30"}
        self.typing_in = None                   # IK mode: which box you're typing in ("X", "Y", "Z" or None)
        self.dragging = None                    # IK mode: the view you're dragging the target in
        self.workspaces = {}                    # branch -> the dots of the workspace (calculated once)

        # Step 2: an empty window.
        self.fig = plt.figure(figsize=WINDOW_INCHES)
        self.fig.canvas.manager.set_window_title("Hexapod leg - 3D forward kinematics (simulation only)")

        # Step 3: fill it. Every make_... method below builds one piece.
        self.make_views()
        self.make_moving_parts()
        self.make_status_and_panel()
        self.make_legend()
        self.make_sliders()
        self.make_buttons()
        self.make_ik_controls()

        # Step 4: "whenever you finish a full redraw, call self.after_full_redraw".
        # The same for the mouse and the keyboard.
        connect = self.fig.canvas.mpl_connect
        connect("draw_event", self.after_full_redraw)
        connect("button_press_event", self.on_mouse_press)
        connect("motion_notify_event", self.on_mouse_move)
        connect("button_release_event", self.on_mouse_release)
        connect("key_press_event", self.on_key)

        # Step 5: IMPORTANT - keep this object alive as long as the window is open.
        # Python deletes objects that nobody holds on to, and matplotlib does NOT hold on to its own
        # buttons and sliders. Without this line the buttons are still VISIBLE, but clicking does nothing.
        # Now the figure holds this object, and this object holds the buttons and sliders.
        self.fig.leg_window = self

        # Step 6: calculate the first pose. The first full redraw will show it.
        self.update()

    def add_tile(self, name, box, artists):
        """Remember one tile: where it is and which moving parts are in it ("artist" = anything drawn)."""
        self.tiles[name] = {"box": box, "artists": artists, "empty": None}

    def make_views(self):
        """The three drawing areas, and everything in them that never moves."""
        # Step 1: how far the leg can ever reach, so the views never have to jump while you drag.
        # From M2 that's 100 + 115 mm. M2 itself is hypot(offsets) from the coxa axis. 15 mm spare.
        reach = L_FEMUR + L_TIBIA_FOOT + np.hypot(COXA_OFFSET_X, COXA_OFFSET_Y) + 15
        bottom, top = COXA_OFFSET_Z - reach, COXA_OFFSET_Z + reach

        # Step 2: the 3D view.
        self.ax_3d = self.fig.add_axes(VIEW_3D_BOX, projection="3d")
        self.ax_3d.set_title("3D view (drag to turn it)", fontsize=10)
        self.ax_3d.set(xlim=(-reach, reach), ylim=(-reach, reach), zlim=(bottom, top),
                       xlabel="X outward [mm]", ylabel="Y sideways [mm]", zlabel="Z up [mm]")
        self.ax_3d.set_box_aspect((1, 1, 1))                    # a cube, so nothing looks stretched
        self.ax_3d.view_init(elev=22, azim=-60)                 # where the camera starts
        self.ax_3d.tick_params(labelsize=7)
        self.ax_3d.plot([0, 0], [0, 0], [bottom, top], "k-.", lw=1)   # the coxa axis (the door's hinge)

        # Step 3: the side profile (the flat 2D leg).
        self.ax_side = self.fig.add_axes(VIEW_SIDE_BOX)
        self.ax_side.set_title("Side profile (swings with the leg)", fontsize=10)
        self.ax_side.set(xlim=(-200, 260), ylim=(-250, 250))
        self.ax_side.set_xlabel("local x [mm]  (+ = away from body)", fontsize=8)
        self.ax_side.set_ylabel("local y [mm]  (+ = up)", fontsize=8)
        self.ax_side.plot([M2[0], M1[0]], [M2[1], M1[1]], "s", color="gold", mec="k", ms=8, zorder=6)   # the servo shafts

        # Step 4: the top view.
        self.ax_top = self.fig.add_axes(VIEW_TOP_BOX)
        self.ax_top.set_title("Top view (looking straight down)", fontsize=10)
        self.ax_top.set(xlim=(-reach, reach), ylim=(-reach, reach))
        self.ax_top.set_xlabel("X [mm]  (+ = outward at neutral coxa)", fontsize=8)
        self.ax_top.set_ylabel("Y [mm]  (+ = sideways)", fontsize=8)
        self.ax_top.axhline(COXA_OFFSET_Y, color="gray", lw=1, ls="--")             # the leg's line at neutral coxa
        self.ax_top.plot([0], [0], "P", color="gold", mec="k", ms=10, zorder=4)    # the coxa axis, seen from above

        # The workspace: a light dot for every foot position of the FK. Hidden in FK mode.
        self.workspace_dots, = self.ax_side.plot([], [], ".", color="tab:cyan", ms=1.5, alpha=0.5, zorder=0, visible=False)

        # Step 5: settings that both flat views share.
        for axes in (self.ax_side, self.ax_top):
            axes.set_aspect("equal")                            # 1 mm across = 1 mm up, so nothing looks stretched
            axes.grid(True, alpha=0.3)
            axes.tick_params(labelsize=7)

        # Step 6: every view is a tile. Its list of moving parts is empty now; add_line and add_label fill it.
        self.add_tile("3d", VIEW_3D_BOX, [])
        self.add_tile("side", VIEW_SIDE_BOX, [])
        self.add_tile("top", VIEW_TOP_BOX, [])
        self.axes_of = {"3d": self.ax_3d, "side": self.ax_side, "top": self.ax_top}   # view name -> drawing area

    def add_line(self, view, **style):
        """Make one moving line in a view. It starts empty; update() gives it its position.

        **style collects all the extra settings (color=..., lw=...) and passes them on to plot().
        """
        empty = [[]] * (3 if view == "3d" else 2)               # no points yet: [[], [], []] in 3D, [[], []] in 2D
        line, = self.axes_of[view].plot(*empty, animated=True, **style)   # plot gives a LIST; the comma takes the one line out
        self.tiles[view]["artists"].append(line)
        return line

    def add_label(self, view, text, **style):
        """Make one moving text in a view."""
        position = (0, 0, 0) if view == "3d" else (0, 0)
        label = self.axes_of[view].text(*position, text, animated=True, clip_on=True, **style)   # clip_on: stay inside the view
        self.tiles[view]["artists"].append(label)
        return label

    def add_leg(self, view):
        """Make one complete leg in a view: a line per link, dots on the joints and a star on the foot."""
        thinner = 1 if view == "side" else 0.7                  # slightly thinner lines in the 3D and top views
        lines = {}
        for name, (_start, _end, colour, width) in LINKS.items():
            lines[name] = self.add_line(view, color=colour, lw=width * thinner, solid_capstyle="round", label=name)
        dots = self.add_line(view, linestyle="none", marker="o", color="k", ms=4, zorder=5)
        star = self.add_line(view, linestyle="none", marker="*", color="crimson", ms=13, zorder=7, label="foot")
        return {"axes": self.axes_of[view], "lines": lines, "dots": dots, "foot": star}

    def make_moving_parts(self):
        """Everything in the three views that moves."""
        # Step 1: a faint dashed copy of the leg in the OTHER branch (side profile only).
        self.ghost_lines = {}
        for name, (_start, _end, colour, _width) in LINKS.items():
            self.ghost_lines[name] = self.add_line("side", color=colour, lw=1, ls="--", alpha=0.35)

        # Step 2: guide lines.
        self.foot_circle = self.add_line("top", color="crimson", lw=1, ls=":")   # the foot's path if only the coxa turns
        self.offset_top = self.add_line("top", color="gray", lw=2)               # coxa axis -> M2 (no length at zero offsets)
        self.offset_3d = self.add_line("3d", color="gray", lw=2)                 # the same in the 3D view
        self.drop_line = self.add_line("3d", color="crimson", lw=1, ls=":")      # foot straight up/down to Z = COXA_OFFSET_Z

        # The IK target, in every view (magenta cross; the calculated foot is the red star).
        self.target_marks = {view: self.add_line(view, linestyle="none", marker="x", color="magenta", ms=11, mew=2.5,
                                                 zorder=9, label="IK target") for view in ("side", "top", "3d")}

        # Step 3: the same leg in every view.
        self.legs = {view: self.add_leg(view) for view in ("side", "top", "3d")}

        # Step 4: joint names. From above the joints lie on top of each other, so there only the foot gets a name.
        self.labels_side = {n: self.add_label("side", n, fontsize=9, fontweight="bold", zorder=8) for n in JOINT_NAMES}
        self.labels_3d = {n: self.add_label("3d", n, fontsize=8) for n in JOINT_NAMES}
        self.label_top = self.add_label("top", "foot", fontsize=9, fontweight="bold")

    def make_status_and_panel(self):
        """The coloured status box and the table of numbers."""
        # Step 1: the status box.
        self.status = self.fig.text(0.66, 0.985, "", fontsize=9, va="top", animated=True,
                                    bbox=dict(boxstyle="round", fc="white"))
        self.add_tile("status", STATUS_BOX, [self.status])

        # Step 2: an empty table: self.cells[column][row] will hold one number each.
        font = dict(family="monospace", fontsize=8, va="top")   # monospace = every letter equally wide
        self.cells = [[] for _ in range(PANEL_COLUMNS)]

        # Step 3: fill it row by row. We only need the labels now, so any pose will do.
        rows = panel_rows(forward_kinematics_3d(NEUTRAL_PWM, NEUTRAL_PWM, NEUTRAL_PWM, +1))
        for row, (label, _numbers) in enumerate(rows):          # enumerate counts along: (0, first), (1, second), ...
            y = PANEL_TOP - row * PANEL_ROW_HEIGHT              # each row sits a bit lower than the one before
            self.fig.text(PANEL_LEFT, y, label, **font)         # the label never changes, so it isn't animated
            for column, x in enumerate(PANEL_COLUMN_X):
                cell = self.fig.text(x, y, "", ha="right", animated=True, **font)   # ha="right": line up the right edges
                self.cells[column].append(cell)
                self.add_tile(("cell", column, row), [x - 0.042, y - 0.0185, 0.044, 0.0205], [cell])

    def make_legend(self):
        """The list of link colours. It sits in the right column, so it never covers the leg."""
        leg = self.legs["side"]
        self.fig.legend(handles=list(leg["lines"].values()) + [leg["foot"], self.target_marks["side"]], loc="lower left",
                        bbox_to_anchor=(0.655, 0.125), ncol=2, fontsize=8,
                        title="links (length in mm)", title_fontsize=8)

    def make_sliders(self):
        """The three PWM sliders."""
        self.sliders = {}
        # Step 1: one line per slider: name, height in the window, label, (lowest, highest) PWM.
        for name, bottom, label, (low, high) in [
                ("coxa", 0.205, "Coxa PWM (ch 0)", COXA_PWM_RANGE),
                ("femur", 0.159, "Femur PWM (M2)", FEMUR_PWM_RANGE),
                ("knee", 0.113, "Knee PWM (M1)", KNEE_PWM_RANGE)]:
            # Step 2: create it. valstep=10: move in 10 us steps, like the firmware.
            slider = Slider(self.fig.add_axes([0.11, bottom, 0.19, 0.03]), label, low, high,
                            valinit=NEUTRAL_PWM, valstep=10, valfmt="%d us")
            # Step 3: stop it redrawing the whole window by itself. We draw it the fast way, as a tile.
            slider.drawon = False
            slider.ax.set_animated(True)
            self.add_tile(name, [0.005, bottom - 0.005, 0.36, 0.039], [slider.ax])   # wide enough for label and value
            # Step 4: "when you move, call self.update".
            slider.on_changed(self.update)
            self.sliders[name] = slider

    def make_buttons(self):
        """The reset button and the branch selector."""
        self.reset_button = Button(self.fig.add_axes(RESET_BOX), "Reset all three to 1500")
        self.reset_button.on_clicked(self.on_reset)             # "when you're clicked, call self.on_reset"
        self.branch_buttons = RadioButtons(self.fig.add_axes(BRANCH_BOX),
                                           ["branch +1  (P0 left of A->P1, assumed assembled)",
                                            "branch -1  (P0 right of A->P1, mirror image)"])
        self.branch_buttons.on_clicked(self.on_branch)

    def make_ik_controls(self):
        """The FK/IK mode selector, the switch tick box and the three boxes for X, Y and Z."""
        # Step 1: which mode?
        self.mode_buttons = RadioButtons(self.fig.add_axes(MODE_BOX), ["FK mode: motors", "IK mode: foot"])
        self.mode_buttons.on_clicked(self.on_mode)
        # Step 2: may IK flip the leg to another configuration? Off at first.
        self.switch_box = CheckButtons(self.fig.add_axes(SWITCH_BOX), ["IK may switch\nleg configuration"], [False])
        # Step 3: the boxes. (matplotlib has a ready-made TextBox, but it redraws the WHOLE window for every key
        # you press, about 300 ms. So this is just a white rectangle with a moving text in it, drawn as a tile.)
        self.box_axes, self.box_texts = {}, {}
        for name, box in TARGET_BOXES.items():
            axes = self.fig.add_axes(box)
            axes.set(xticks=[], yticks=[], xlim=(0, 1), ylim=(0, 1))        # an empty rectangle, 0 to 1 both ways
            self.fig.text(box[0] - 0.006, box[1] + box[3] / 2, name, ha="right", va="center")
            self.box_axes[name] = axes
            self.box_texts[name] = axes.text(0.06, 0.5, "", va="center", animated=True, clip_on=True)
            self.add_tile("box " + name, box, [self.box_texts[name]])
        self.fig.text(0.02, 0.098, "IK target (mm): type + Enter (Tab = next box), or click/drag in the side or top view",
                      fontsize=7, va="center")
        # Step 4: switch off matplotlib's own keyboard shortcuts (e.g. backspace = previous zoom), they'd get in the way.
        handler = getattr(self.fig.canvas.manager, "key_press_handler_id", None)   # None if there are no shortcuts
        if handler is not None:
            self.fig.canvas.mpl_disconnect(handler)

    # ------------------------------------------------------------------ 4B: reacting to the user

    def on_reset(self, _click=None):
        """Reset button: put all three sliders back to neutral."""
        self.set_sliders((NEUTRAL_PWM,) * 3)    # (1500, 1500, 1500)
        self.restart_ik()                       # IK mode: the target becomes the new foot position
        self.update()

    def on_branch(self, label):
        """Branch selector: `label` is the text of the option that was clicked."""
        self.branch = +1 if "+1" in label else -1
        self.restart_ik()
        self.show_workspace()
        self.update()

    def set_sliders(self, pwms):
        """Move the three sliders from the program, instead of with the mouse."""
        for slider, pwm in zip(self.sliders.values(), pwms):
            slider.eventson = False             # "don't call update() for this one", or it would run three times
            slider.set_val(pwm)
            slider.eventson = True              # react to the user again
            if pwm != int(pwm):                 # IK gives values like 1684.349: show one decimal of it
                slider.valtext.set_text(f"{pwm:.1f} us")

    def update(self, _value=None):
        """Recalculate the leg and show it. Runs whenever a slider or button changes."""
        # Step 1: read the sliders.
        coxa, femur, knee = (self.sliders[name].val for name in ("coxa", "femur", "knee"))
        # Step 2: the maths (PART 2).
        r = forward_kinematics_3d(coxa, femur, knee, self.branch)
        other = forward_kinematics(femur, knee, -self.branch)   # the other branch, for the ghost
        # Step 3: move the drawings and change the texts. Nothing appears on the screen yet.
        self.move_legs(r, other)
        self.move_guides(r)
        self.move_labels(r)
        self.move_target(r)
        content = self.fill_panel_and_status(r)
        # Step 4: say what the views and sliders show now, so redraw_changed knows which ones changed.
        content["3d"] = content["top"] = (coxa, femur, knee, self.branch, self.target)
        content["side"] = (femur, knee, self.branch, self.target)   # without the coxa: it doesn't change this view ...
        if self.target is not None:
            content["side"] += (coxa,)                          # ... except for the IK target mark
        for name, value in [("coxa", coxa), ("femur", femur), ("knee", knee)]:
            content[name] = (value, self.mode)                  # the sliders turn grey in IK mode
        # Step 5: show it on the screen.
        self.redraw_changed(content)

    # ------------------------------------------------------------------ 4B-IK: inverse kinematics mode

    def pwms(self):
        """Where the three motors are now: (coxa, femur, knee)."""
        return tuple(float(slider.val) for slider in self.sliders.values())

    def on_mode(self, label):
        """Mode selector: change between FK and IK. The leg itself doesn't move."""
        self.mode = "IK" if label.startswith("IK") else "FK"
        for slider in self.sliders.values():
            slider.set_active(self.mode == "FK")                # in IK mode the program moves the sliders, not you
            slider.poly.set_alpha(1 if self.mode == "FK" else 0.4)   # paler = "you can't drag this"
        self.restart_ik()
        self.show_workspace()
        self.update()

    def restart_ik(self):
        """Forget the old target: the target becomes the place where the foot already is."""
        self.typed, self.typing_in, self.dragging = {}, None, None
        self.ik_rejected, self.ik_warnings, self.command_error, self.target = False, [], None, None
        self.ik_text = ""
        if self.mode == "FK":                                   # FK mode has no target
            return
        foot = forward_kinematics_3d(*self.pwms(), self.branch)["points"]["foot"]
        if foot is None:
            self.ik_rejected = True
            self.ik_text = "IK: the current pose is impossible. Press reset first."
        else:
            self.target = tuple(float(v) for v in foot)
            self.ik_text = "IK: choose a target."

    def show_workspace(self):
        """Show the workspace dots in IK mode, hide them in FK mode. (They belong to the still background.)"""
        if self.mode == "IK" and self.branch not in self.workspaces:
            feet = []                                           # try every femur/knee combination, in 20 us steps
            for femur in range(FEMUR_PWM_RANGE[0], FEMUR_PWM_RANGE[1] + 1, 20):
                for knee in range(KNEE_PWM_RANGE[0], KNEE_PWM_RANGE[1] + 1, 20):
                    foot = forward_kinematics(femur, knee, self.branch)["points"]["foot"]
                    if foot is not None:
                        feet.append(foot)
            self.workspaces[self.branch] = np.array(feet).T     # .T turns the table: one row of x's, one row of y's
        if self.mode == "IK":
            self.workspace_dots.set_data(*self.workspaces[self.branch])
        self.workspace_dots.set_visible(self.mode == "IK")
        self.fig.canvas.draw_idle()                             # the background changed, so one full redraw is needed

    def go_to(self, target):
        """Ask IK for the motor positions of this target, and move there if it's possible."""
        import inverse_kinematics as ik                         # here and not at the top: that file imports this one
        self.typed, self.typing_in = {}, None                   # typing is finished
        result = ik.solve(target, self.pwms(), self.branch, allow_switch=self.switch_box.get_status()[0])
        if result["target"] is not None:                        # None = it wasn't even three numbers
            self.target = result["target"]
        self.ik_rejected = not result["ok"]
        self.ik_warnings = result["warnings"]
        self.command_error = result["command_error"]
        if result["ok"]:
            self.set_sliders(result["pwm"])
            self.ik_text = "IK: solved." + (" (switched configuration)" if result["switched"] else "")
        else:                                                   # rejected: the leg stays where it is
            self.ik_text = f"IK REJECTED ({result['status']}): leg not moved.\n{result['reason']}"
        self.update()

    def target_from_mouse(self, axes, x, y):
        """Mouse position in the side or top view -> 3D target. A flat view sets two coordinates and keeps the third."""
        if axes is self.ax_side:                                # side: keep the coxa angle
            coxa_deg = link_angle(self.pwms()[0], COXA_DIRECTION)
            return planar_to_3d((x, y), coxa_deg)
        return (x, y, self.target[2])                           # top: keep the height

    def on_mouse_press(self, event):
        """A mouse button went down: start typing in a box, or put the target here."""
        if self.mode != "IK" or event.button != 1:              # 1 = left button
            return
        for name, axes in self.box_axes.items():
            if event.inaxes is axes:
                self.typing_in = name
                self.typed[name] = ""                           # start with an empty box
                self.update()
                return
        toolbar = self.fig.canvas.toolbar
        busy = toolbar is not None and str(toolbar.mode) != ""  # you're using the zoom or move tool: leave it alone
        if event.inaxes in (self.ax_side, self.ax_top) and self.target is not None and not busy:
            self.dragging = event.inaxes
            self.go_to(self.target_from_mouse(event.inaxes, event.xdata, event.ydata))

    def on_mouse_move(self, event):
        """The mouse moved: if you're dragging the target, take it along."""
        if self.dragging is not None and event.inaxes is self.dragging:
            self.go_to(self.target_from_mouse(event.inaxes, event.xdata, event.ydata))

    def on_mouse_release(self, _event):
        """The mouse button went up: stop dragging and show all the numbers again."""
        if self.dragging is not None:
            self.dragging = None
            self.update()

    def on_key(self, event):
        """A key was pressed while typing in one of the boxes."""
        if self.mode != "IK" or self.typing_in is None or event.key is None:
            return
        name = self.typing_in
        if event.key in list("0123456789.-"):                   # part of a number: add it
            self.typed[name] += event.key
        elif event.key == ",":                                  # decimal comma -> decimal point
            self.typed[name] += "."
        elif event.key == "backspace":                          # [:-1] = everything except the last letter
            self.typed[name] = self.typed[name][:-1]
        elif event.key == "tab":                                # on to the next box: X -> Y -> Z -> X
            if self.typed[name] == "":
                del self.typed[name]                            # nothing typed: keep the old value
            self.typing_in = {"X": "Y", "Y": "Z", "Z": "X"}[name]
            self.typed.setdefault(self.typing_in, "")           # start empty, unless something was typed there before
        elif event.key == "escape":                             # never mind
            self.typed, self.typing_in = {}, None
        elif event.key == "enter":
            self.use_typed_target()
            return                                              # go_to() has already updated the window
        self.update()

    def use_typed_target(self):
        """Enter was pressed: combine what you typed with the old target, and go there."""
        wanted = []
        for index, name in enumerate("XYZ"):
            text = self.typed.get(name, "")
            if text != "":
                try:
                    wanted.append(float(text))                  # text -> number
                except ValueError:                              # e.g. "1.2.3" or "-"
                    wanted.append(float("nan"))                 # nan = "not a number"; solve() rejects it
            else:                                               # nothing typed: keep the old value
                wanted.append(float("nan") if self.target is None else self.target[index])
        self.go_to(wanted)

    def move_target(self, r):
        """Put the target mark in the three views and the numbers in the three boxes."""
        if self.target is None:
            for view, mark in self.target_marks.items():
                set_line(mark, [[]] * (3 if view == "3d" else 2))   # no target = no mark
        else:
            X, Y, Z = self.target
            # For the side view, turn the target back by the coxa angle (FK's rotation backwards).
            theta = np.radians(r["coxa_deg"])
            local_x = X * np.cos(theta) + Y * np.sin(theta) - COXA_OFFSET_X
            set_line(self.target_marks["side"], [[local_x], [Z - COXA_OFFSET_Z]])
            set_line(self.target_marks["top"], [[X], [Y]])
            set_line(self.target_marks["3d"], [[X], [Y], [Z]])
        for index, name in enumerate("XYZ"):
            if name in self.typed:                              # you're typing: show that, with a | as the cursor
                text = self.typed[name] + ("|" if name == self.typing_in else "")
            else:
                text = "" if self.target is None else show(self.target[index])
            self.box_texts[name].set_text(text)

    # ------------------------------------------------------------------ 4C: moving the drawings

    def move_link_lines(self, lines, points):
        """Move every link line to its two joints, or hide it if a joint is missing."""
        dimensions = len(points["M2"])                          # 2 numbers per point in a flat view, 3 in the 3D view
        for name, (start, end, _colour, _width) in LINKS.items():
            p, q = points[start], points[end]
            if p is None or q is None:
                set_line(lines[name], [[]] * dimensions)        # no points = nothing drawn
            else:
                set_line(lines[name], list(zip(p, q)))          # zip pairs them up: (x1, x2), (y1, y2), and in 3D (z1, z2)

    def move_leg(self, view, points):
        """Move one view's links, joint dots and foot star."""
        leg = self.legs[view]
        self.move_link_lines(leg["lines"], points)              # the links
        known = [p for p in points.values() if p is not None]   # only the joints that could be calculated
        set_line(leg["dots"], list(zip(*known)))                # zip(*known): all the x's, all the y's (and all the z's)
        foot = points["foot"]
        if foot is None:
            set_line(leg["foot"], [[]] * len(points["M2"]))     # no foot = no star
        else:
            set_line(leg["foot"], [[value] for value in foot])  # a "line" of just one point

    def move_legs(self, r, other):
        """Move the leg in all three views, and the ghost."""
        flat, points = r["planar"]["points"], r["points"]       # 2D positions, 3D positions
        # Seen from straight above you can't see height, so the top view is (X, Y) without Z.
        from_above = {name: None if p is None else p[:2] for name, p in points.items()}   # p[:2] = the first two numbers
        self.move_leg("side", flat)
        self.move_leg("3d", points)
        self.move_leg("top", from_above)
        self.move_link_lines(self.ghost_lines, other["points"])

    def move_guides(self, r):
        """Move the thin guide lines."""
        # Step 1: from the coxa axis to M2.
        x, y, z = r["points"]["M2"]
        set_line(self.offset_top, [[0, x], [0, y]])
        set_line(self.offset_3d, [[0, x], [0, y], [z, z]])
        # Step 2: without a foot there's no circle and no drop line.
        foot = r["points"]["foot"]
        if foot is None:
            set_line(self.foot_circle, [[], []])
            set_line(self.drop_line, [[], [], []])
            return
        # Step 3: the circle the foot follows, as 73 points all the way round (one every 5 degrees).
        t = np.linspace(0, 2 * np.pi, 73)
        set_line(self.foot_circle, [r["foot_radius"] * np.cos(t), r["foot_radius"] * np.sin(t)])
        # Step 4: from the foot straight up or down to M2's height.
        x, y, z = foot
        set_line(self.drop_line, [[x, x], [y, y], [z, COXA_OFFSET_Z]])

    def move_labels(self, r):
        """Put every joint name next to its joint, or hide it if the joint is missing."""
        flat, points = r["planar"]["points"], r["points"]
        for name in JOINT_NAMES:
            exists = flat[name] is not None
            self.labels_side[name].set_visible(exists)
            self.labels_3d[name].set_visible(exists)
            if exists:
                x, y = flat[name]
                self.labels_side[name].set_position((x + 4, y + 4))        # 4 mm up and to the right of the joint
                self.labels_3d[name].set_position_3d(points[name] + 5)     # 5 mm along X, Y and Z
        foot = points["foot"]
        self.label_top.set_visible(foot is not None)
        if foot is not None:
            self.label_top.set_position((foot[0] + 8, foot[1] + 8))

    def fill_panel_and_status(self, r):
        """Change the texts. Returns {tile name: text}, so redraw_changed can see which texts are new."""
        content = {}
        # Step 1: the number table, cell by cell.
        ik = None if self.mode == "FK" else {"target": self.target, "command_error": self.command_error}
        for row, (label, numbers) in enumerate(panel_rows(r, ik)):
            if self.dragging is not None and label not in LIVE_ROWS + HEADING_ROWS:
                numbers = [""] * PANEL_COLUMNS                  # blank while dragging (see LIVE_ROWS)
            for column, text in enumerate(numbers):
                self.cells[column][row].set_text(text)
                content["cell", column, row] = text
        # Step 2: the status box.
        text, colour = status_message(r)
        for warning in self.ik_warnings:                        # add the IK warnings FK doesn't have already
            if warning not in r["warnings"]:
                text += "\n- " + warning
                colour = "#ffe0a0"                              # orange
        if self.ik_text:                                        # in IK mode, the IK message goes on top
            text = self.ik_text + "\n" + text
        if self.ik_rejected:
            colour = "#ffb3b3"                                  # red
        self.status.set_text(text)
        self.status.get_bbox_patch().set_facecolor(colour)
        content["status"] = (text, colour)
        # Step 3: the three target boxes.
        for name, box_text in self.box_texts.items():
            content["box " + name] = box_text.get_text()
        return content

    # ------------------------------------------------------------------ 4D: drawing it fast (see the top of PART 4)

    def draw_moving_parts(self, tile):
        """Draw the moving parts of one tile on top of what's already there."""
        for artist in tile["artists"]:
            self.fig.draw_artist(artist)

    def after_full_redraw(self, _event):
        """matplotlib calls this after every FULL redraw: first show, window resize, turning the 3D view."""
        canvas = self.fig.canvas                                # the canvas is the picture we draw on
        # Step 1: the moving parts aren't drawn yet, so this is the moment to take the empty pictures.
        self.empty_window = canvas.copy_from_bbox(self.fig.bbox)
        window_w, window_h = self.fig.bbox.size                 # window size in pixels
        for tile in self.tiles.values():
            left, bottom, width, height = tile["box"]
            # Fractions -> pixels, 2 pixels bigger on every side so the soft edges of lines fit too.
            area = Bbox.from_bounds(int(left * window_w) - 2, int(bottom * window_h) - 2,
                                    int(width * window_w) + 4, int(height * window_h) + 4)
            tile["empty"] = canvas.copy_from_bbox(area)
        # Step 2: now draw the moving parts on top.
        for tile in self.tiles.values():
            self.draw_moving_parts(tile)
        # Step 3: show the result on the screen.
        canvas.blit(self.fig.bbox)

    def redraw_changed(self, content):
        """Repaint only the tiles that changed.

        `content` says what every tile should show now (tile name -> a text or some numbers).
        If that differs from what the tile showed before, it has to be repainted.
        """
        canvas = self.fig.canvas
        # Step 1: which tiles changed? Then remember the new content for next time.
        changed = [name for name in content if self.shown.get(name) != content[name]]
        self.shown.update(content)
        # Step 2: before the first full redraw there's nothing to paint on. That redraw will draw everything.
        if self.empty_window is None:
            return
        # Step 3: text doesn't shrink with the window. In a small window it sticks out of its tile and
        # would leave scraps behind, so there we clean the whole window and repaint all tiles.
        width, height = self.fig.get_size_inches()
        if width < SMALL_WINDOW[0] or height < SMALL_WINDOW[1]:
            canvas.restore_region(self.empty_window)
            for tile in self.tiles.values():
                self.draw_moving_parts(tile)
        else:
            # Step 4: the normal case. Erase and repaint only the tiles that changed.
            for name in changed:
                tile = self.tiles[name]
                canvas.restore_region(tile["empty"])            # paste the empty picture (erases the old drawing)
                self.draw_moving_parts(tile)                    # draw the new one on top
        # Step 5: show the result on the screen, once.
        canvas.blit(self.fig.bbox)


def build_window():
    """Create the window. Returns (figure, dictionary of the parts the tests look at)."""
    window = LegWindow()
    parts = {"coxa_slider": window.sliders["coxa"], "femur_slider": window.sliders["femur"],
             "knee_slider": window.sliders["knee"],
             "reset": window.reset_button, "branch_buttons": window.branch_buttons, "status": window.status,
             "numbers": (window.cells[0], window.cells[1]),     # the first two columns (servo/link, x/y)
             "numbers_3d": window.cells[2:],                    # the X, Y and Z columns
             "views": window.legs, "update": window.update, "on_reset": window.on_reset, "window": window}
    return window.fig, parts


# =============================================================================
# PART 5 - START-UP
# =============================================================================

# This block only runs when you start THIS file directly (not when the tests import it).
if __name__ == "__main__":
    # Step 1: print the settings, so you can see which assumptions are in use.
    print("Hexapod leg 3D FK simulator - simulation only, no hardware is contacted.")
    print(f"PWM -> servo angle: (PWM - {PWM_AT_0_DEG}) / {US_PER_DEG};  neutral {NEUTRAL_PWM} us = "
          f"{NEUTRAL_SERVO_DEG:.0f} deg = links horizontal")
    print(f"Directions: femur {FEMUR_DIRECTION:+d}, knee {KNEE_DIRECTION:+d}  (-1 = bigger PWM turns the link down), "
          f"coxa {COXA_DIRECTION:+d}  (UNVERIFIED; +1 = towards +Y)")
    print(f"Coxa offsets X, Y, Z: {COXA_OFFSET_X}, {COXA_OFFSET_Y}, {COXA_OFFSET_Z} mm  (confirmed zero)")
    # Step 2: build the window. The file you START is called "__main__" by Python. inverse_kinematics.py knows it
    # as "run_fk_simulator". Building the window through that name makes both use the same copy of this file.
    import run_fk_simulator
    run_fk_simulator.build_window()
    # Step 3: show it. The program waits here until you close the window.
    plt.show()
