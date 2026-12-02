# Hexapod leg: forward kinematics simulator

An interactive 3D model of one hexapod leg (coxa rotation + femur/knee five-bar linkage). It has two
modes. **FK:** move three PWM sliders and see where the foot ends up. **IK:** choose where the foot
should be and see which PWM values put it there.

**Simulation only.** Nothing in this folder talks to the ESP32 or moves a motor. The ESP32
firmware lives in `../hexapod firmware/` (see its README for the C++ port of this maths).

## Folder layout

```
hexapod simulations/
├─ run_fk_simulator.py            THE SIMULATOR: numbers, FK maths, window
├─ inverse_kinematics.py          the IK maths (run it to see a worked example)
├─ walking_trajectory.py          one leg walking: path, checks, animation, CSV
├─ validate_fk.py                 10 µs sweep, checks, workspace plot
├─ fk_workspace.png               the plot validate_fk.py saves
├─ tests/test_leg_kinematics.py   automated checks of FK and the window
├─ tests/test_inverse_kinematics.py   automated checks of IK and IK mode
├─ tests/test_walking_trajectory.py   automated checks of the walk
├─ requirements.txt               numpy, matplotlib, pytest
└─ .venv/                         private Python environment holding those packages
```

`run_fk_simulator.py` has five parts, top to bottom:

| Part | What's in it |
|---|---|
| 1. The numbers | link lengths, servo positions, slider ranges, motor directions, coxa offsets, warning thresholds |
| 2. The maths | PWM → angle → 2D joint positions → 3D joint positions (forward kinematics) |
| 3. What the window says | turning a result into the panel's and status box's text |
| 4. The window | the `LegWindow` class: 4A builds it, 4B reacts to you, 4B-IK is the IK mode, 4C moves the drawings, 4D draws fast |
| 5. Start-up | what runs when you start the file |

**Reading the code for the first time:** start with the picture in the comment at the top of the
file, then PART 1 and PART 2 (the maths, the important bit). In PART 4 read `__init__` and then
`update`: those two show the order in which everything happens. You can skip 4D (fast drawing)
until you're curious: it's only about speed.

## How to run

Open a terminal in the `hexapod simulations` folder (in VS Code: File → Open Folder →
`hexapod simulations`, then Terminal → New Terminal):

```powershell
.venv\Scripts\python run_fk_simulator.py      # start the simulator
.venv\Scripts\python inverse_kinematics.py    # IK worked example, step by step
.venv\Scripts\python walking_trajectory.py    # walking cycle of one leg
.venv\Scripts\python validate_fk.py           # validate the maths and draw the workspace
.venv\Scripts\python -m pytest -v             # run the tests
```

If `.venv` is ever missing, recreate it:

```powershell
python -m venv .venv
.venv\Scripts\python -m pip install -r requirements.txt
```

### What's in the window

| Control / display | Meaning |
|---|---|
| FK / IK mode | who decides: you move the motors (FK), or you place the foot (IK). Changing mode doesn't move the leg |
| X, Y, Z boxes | IK target in mm: click, type, Tab to the next box, Enter to go, Esc to cancel |
| Drag in side / top view | IK mode: put the target there. Side keeps the coxa angle, top keeps the height |
| IK may switch | allows IK to flip the leg to another configuration (off at first) |
| Cyan dots | IK mode: the feet FK can reach inside the PWM ranges |
| Magenta cross / red star | the IK target / the calculated foot |
| Coxa PWM slider | swings the whole leg sideways (firmware channel 0) |
| Femur PWM slider | M2, the lower servo (firmware channel 2), in 10 µs steps |
| Knee PWM slider | M1, the upper servo (firmware channel 1) |
| Reset | puts all three sliders back to 1500 µs |
| 3D view | the complete leg. Drag with the mouse to look from another side. Dash-dot line: coxa axis |
| Side profile | the flat 2D leg, as before. It swings with the leg, so the coxa slider doesn't change it |
| Top view | the leg from above. Dotted circle: the path of the foot if only the coxa turns |
| Branch +1 / −1 | picks which of the two circle-intersection solutions is drawn solid (the other one is shown faint and dashed) |
| Status box | green: mathematically reachable · orange: near a singularity · red: geometrically impossible. Lists the active warnings. |
| Info panel | servo angles, link angles, every joint's 2D x/y and 3D X/Y/Z, tibia/knee/transmission angles, \|A−P1\|, foot distance from the coxa axis |

The slider ranges are the firmware's **software** limits (femur 600–2100 µs, knee
900–2400 µs) and the observed coxa range (600–2400 µs). They are **not** verified mechanical limits.

## How PWM becomes an angle

The same formula as the firmware:

    servo angle = (PWM − 600) / 10          600 µs = 0°, 1500 µs = 90°, 2400 µs = 180°

At neutral (1500 µs = 90°), the femur (M2→P1) and the knee crank (M1→A) are **assumed to
be horizontal**. Moving away from 90° turns the link:

    link angle = direction × (servo angle − 90)

`FEMUR_DIRECTION` and `KNEE_DIRECTION` (Part 1 of the file) are both **−1**, meaning that a
bigger PWM turns the link clockwise, so its far end goes down. **This is
unverified:** it assumes the old photo angles were measured below horizontal. Check it on the
real leg, and change a direction to +1 if that link moves up instead.

**Simplifying assumption:** the firmware angle is what the servo was *commanded* to do. The
MG996R has no position feedback, so the real angle can differ. We'll validate this separately.

## How the 2D forward kinematics works

**Frame:** origin at M2 (the femur servo shaft). +x points away from the body and +y points up.
Angles are measured from +x, counter-clockwise positive, so −10° means 10° below horizontal.

**Step 1: femur → P1** (`point_on_circle`)

    P1 = M2 + 100 × (cos θfemur, sin θfemur)

The end of a rotating bar always lies on a circle around its shaft. cos gives the
horizontal share of the length and sin gives the vertical share.

**Step 2: crank → A.** This works the same way, around M1 at (0, 25) with radius 61.958.

**Step 3: P0 by circle intersection** (`circle_intersection`). This is the only hard step.
P0 is 55.744 mm from A (the push-rod) *and* 25 mm from P1 (the tibia lever).
So it must lie on both circles, at a point where they cross:

    d = |P1 − A|                         distance between the centres
    a = (r0² − r1² + d²) / (2d)          how far along the line A→P1 the crossing chord sits
    h = √(r0² − a²)                      half the length of that chord
    P0 = A + a·u ± h·perp                u = unit vector A→P1, perp = u rotated +90°

The two formulas come from Pythagoras applied to the two right triangles on either side of
the chord. The **±** gives two answers, the two *branches*:
- `+1` puts P0 on the left of A→P1. This is assumed to be the assembled leg (P0 above the knee, foot pointing down).
- `−1` is the mirror-image linkage.

A real leg can't switch branch without passing through a singularity.

**No solution** happens when d > 80.744 mm (push-rod + lever too short to reach) or
d < 30.744 mm (they can't fold that tight). The simulator says **IMPOSSIBLE**.

**Step 4: foot.** P0, P1 and the foot are collinear, so continue the line for 115 mm:

    foot = P1 + 115 × (P1 − P0) / |P1 − P0|

At neutral this gives P1 = (100, 0), A = (61.96, 25), P0 = (117.27, 18.08) and
foot = (20.56, −83.15).

### Singularity warnings
- **Near singularity:** |A−P1| comes within 2 mm of 30.744 or 80.744. The two circles barely
  touch, the branches merge, and P0 swings wildly for tiny angle changes.
- **Poor transmission** (the angle at P0 between the push-rod and the tibia lever) is below 25° or
  above 155°. The push-rod then pushes almost along the lever, so the knee servo has little leverage.

- **Crank singularity:** crank and push-rod within 5° of one line.
- **Leg singularity:** femur and tibia within 5° of one line.
- **Coxa singularity:** the foot is on (or level with) the coxa axis. See the next section.

In the last three the links connect fine, but the foot temporarily can't move in one
direction. This will matter for IK. The first two warnings come from the 2D FK, which hasn't
changed. `forward_kinematics_3d` adds the other three (the crank and leg ones were found by
`validate_fk.py`).

All thresholds are display choices in Part 1, **not** mechanical limits.

## From 2D to 3D: adding the coxa

Picture the flat 2D leg drawn on a **door**. The coxa axis is the door's vertical **hinge**.
Swinging the door changes nothing about the drawing on it. So 3D FK is the 2D FK followed by
one rotation:

    forward_kinematics_3d:
        1. forward_kinematics(femur, knee)        the existing 2D FK -> local (x, y) of every joint
        2. coxa angle = COXA_DIRECTION × (PWM − 1500) / 10
        3. planar_to_3d on EVERY joint            local (x, y) -> (X, Y, Z)

**3D frame:** the coxa axis is the vertical line X = 0, Y = 0. X is the leg's outward direction
at neutral coxa, Y is sideways and Z is up. Seen from above, a positive angle turns X towards Y.

**Step A: measure from the hinge.** The 2D FK measures from M2, but the leg turns about the coxa axis:

    out  = COXA_OFFSET_X + local_x         how far outward from the hinge
    side = COXA_OFFSET_Y                   how far sideways from the hinge

**Step B: rotate.** At angle θ, 1 mm "outward" points along (cos θ, sin θ). 1 mm "sideways"
is that arrow turned 90° left: (−sin θ, cos θ). Take `out` of the first and `side` of the second:

    X = out × cos θ − side × sin θ
    Y = out × sin θ + side × cos θ
    Z = COXA_OFFSET_Z + local_y            a vertical hinge can't change height

`np.cos` and `np.sin` need radians, so θ is converted first.

**Worked example** (zero offsets, neutral femur/knee, coxa 1800 µs → θ = +30°):
the 2D foot is (20.56, −83.15), so

    X = 20.56 × cos 30° = 17.80      Y = 20.56 × sin 30° = 10.28      Z = −83.15

**Why link lengths and the axis distance stay the same:** X² + Y² = out² + side², because
cos² θ + sin² θ = 1 and the mixed terms cancel. θ disappears from the answer. The same thing
happens for the distance between any two joints.

### Settings you need to check or measure

| Setting (Part 1) | Now | Status |
|---|---|---|
| `COXA_DIRECTION` | +1 | **unverified placeholder.** +1: bigger PWM swings towards +Y (counter-clockwise from above). −1: the other way |
| `COXA_OFFSET_X`, `_Y`, `_Z` | 0 | **confirmed zero** on 2026-11-29. Position of M2 relative to the coxa axis at neutral |
| `COXA_PWM_RANGE` | 600–2400 | observed range, **not** a validated safety limit |

### The extra 3D singularity

If the foot is **on the coxa axis**, turning the coxa only spins it on the spot, like a
fingertip on a door hinge. The foot can't move sideways there.

How strongly the three servos together can move the foot is measured by a number called the
Jacobian determinant. A direction is lost when it's zero. For this leg:

    det(3D) = −(COXA_OFFSET_X + foot_x) × det(2D)

So the 3D leg is singular when the 2D leg is singular, **or** when COXA_OFFSET_X + foot_x = 0.
θ isn't in it: turning the coxa never causes or cures a singularity.

There's a catch when `COXA_OFFSET_Y` isn't zero. The foot then always stays at least that far
from the axis, so it can never be on it, but the singularity is **still there** when the foot
is level with the axis. The coxa then moves the foot in/out, which the femur and knee already
do, and nothing moves it sideways. The simulator warns in both cases (within
`COXA_AXIS_WARN_MM` = 5 mm).

**Note:** with zero offsets the neutral foot is only 20.56 mm from the axis, and 481 of the
11,574 reachable branch +1 slider poses (4.2 %) give this warning. The offsets are
confirmed zero, so this region is real: IK has to turn the coxa quickly for targets near the axis.

## Inverse kinematics (IK)

FK asks "motors are here, where's the foot?". IK asks the opposite: "the foot should be here, where
must the motors go?". It's done by undoing FK one motor at a time (`inverse_kinematics.py`).

**The cosine rule.** Pythagoras needs a 90° corner. The cosine rule works in every triangle. With sides
a and b next to a corner, and c opposite it:

    c² = a² + b² − 2ab·cos(corner)       so       cos(corner) = (a² + b² − c²) / (2ab)

If the right-hand side is above 1 or below −1, those sides can't make a triangle: out of reach.

**Step 1: undo the coxa.** Turning never changes the distance to the axis, so (with zero offsets)

    out = ±√(X² + Y²)        coxa = atan2(Y, X)        x = out,  y = Z

`out` is **signed**. + means the foot is in front of the axis. − means it's behind it, and the coxa then
points the opposite way (180° different).

**Step 2: femur.** Triangle M2–P1–foot has sides 100 and 115, and D = √(x² + y²):

    corner = acos((100² + D² − 115²) / (2·100·D))        femur = atan2(y, x) ± corner

Then P1 = 100 mm from M2 in that direction. P0 is on the line foot → P1, 25 mm past P1.

**Step 3: crank.** Triangle M1–A–P0 has sides 61.958 and 55.744, and E = distance M1 to P0:

    corner = acos((61.958² + E² − 55.744²) / (2·61.958·E))        crank = direction(M1→P0) ± corner

**Step 4: branch.** P0 left of the line A → P1 is branch +1, right is −1 (FK's own rule).

**Step 5: PWM and check.** `PWM = 1500 + 10 × direction × angle`. Outside a PWM range: not allowed. Every
answer is put through the existing FK, and thrown away if the foot isn't within 0.001 mm of the target.

**Step 6: choose.** The three ± signs give up to 2 × 2 × 2 = 8 answers. IK keeps only those that
1. are on the assembled branch (it **never** changes branch),
2. are inside all three PWM ranges,
3. don't flip the leg to another configuration (unless you allow it), and
4. can be reached through possible poses only. This imitates the firmware: 10 µs per step, all motors at once.

and takes the one closest to the current motors: √(Δcoxa² + Δfemur² + Δknee²), in µs.

### Worked example: target (30, 10, −90), starting at neutral

| Step | Calculation | Result |
|---|---|---|
| 1 | out = √(30² + 10²) | 31.623 mm |
|   | coxa = atan2(10, 30) | **18.435°** |
| 2 | D = √(31.623² + 90²) | 95.394 mm |
|   | direction M2→foot = atan2(−90, 31.623) | −70.640° |
|   | corner = acos((100² + 95.394² − 115²) / (2·100·95.394)) = acos(0.30793) | 72.065° |
|   | femur = −70.640 + 72.065 (the other, −142.706°, leads to no answer) | **1.425°** |
|   | P1 = (99.969, 2.487), P0 = (114.827, 22.592) | |
| 3 | E = distance (0, 25) to P0 | 114.852 mm |
|   | corner = acos((61.958² + 114.852² − 55.744²) / (2·61.958·114.852)) = acos(0.97825) | 11.973° |
|   | crank = −1.201 + 11.973 (or −1.201 − 11.973 = −13.174°, further from neutral) | **10.772°** |
| 5 | coxa 1500 + 10·(+1)·18.435 | **1684.349 µs** |
|   | femur 1500 + 10·(−1)·1.425 | **1485.751 µs** |
|   | knee 1500 + 10·(−1)·10.772 | **1392.284 µs** |
|   | FK of these three: the foot | (30.000, 10.000, −90.000) |
|   | rounded for the firmware: 1684 / 1486 / 1392 | 0.156 mm off |

### When IK says no

A refused target never comes with PWM values, and the leg in the window stays where it is.

| Message | Meaning |
|---|---|
| UNREACHABLE | no triangle: too far, too close, or the push-rod can't reach |
| PWM LIMIT | the links could, but a motor would have to go outside its range |
| OTHER BRANCH | inside the PWM ranges, only the mirror-image leg can reach it |
| NEEDS SWITCH | only by flipping the leg's configuration. Tick "IK may switch" to allow it |
| PATH BLOCKED | the target is fine, but on the way there the linkage couldn't close. Go via another point |
| START IMPOSSIBLE | the leg is in an impossible pose. Press reset |
| BAD TARGET | not three ordinary numbers |

**Configuration is not the same as branch.** A *branch* is how the push-rod is assembled: a real leg can't
change it. A *configuration* is which way the leg and crank triangles are flipped: the motors can
change that by moving through the in-line position, but the motors then move a lot for a target that
may be close by. Neutral is only about 7° from the crank's flip point, so from neutral you'll meet
NEEDS SWITCH quite often. Within 5° of a flip point both sides count as the same.

### What IK doesn't promise

- **Exact in maths, not on the bench.** The maths error is far below 0.001 mm, but the firmware takes whole
  µs, and at 50 Hz one PCA9685 tick is about 4.9 µs (about 0.5°). The panel's "whole us" error doesn't include the tick.
- **Coupling.** The firmware's default ±300 µs femur/knee window can be changed while it runs, so IK only warns about it.
- **The path check** looks only at whether the linkage closes: not at collisions or load, and not at the
  coupling window. Small excursions between two 10 µs steps aren't seen.
- The 1700/2300 mismatch (below) is **unresolved**. Until it is, IK answers may be wrong on the real leg.

## Walking with one leg (`walking_trajectory.py`)

Start it with `.venv\Scripts\python walking_trajectory.py`. Choose the settings with the sliders, press **Plan**,
then **Play**. Pause, Reset and the playback speed work as on a video player. **Export CSV** saves the cycle
next to the script as `walk_SIMULATION_ONLY_1.csv`, `_2`, ... (it never overwrites).

One cycle has two phases. In **stance** the foot slides backward on the ground at constant speed. In
**swing** it goes up, forward and down. With step length L, height H and ratio r = stance : swing:

    swing  = cycle / (1 + r)            stance = cycle − swing
    v      = −L / stance                speed of the foot on the ground

    stance:  along = L/2 + v·t                                              up = 0
    swing:   along = −L/2 + v·swing·s + (L − v·swing)·S(s)                  up = H·64·s³(1−s)³
             S(s)  = 10s³ − 15s⁴ + 6s⁵        (s runs from 0 to 1 during the swing)

**Why is this smooth?** The slope of S is 30s²(1−s)², which is 0 at both ends. So at lift-off and landing
only the v part of the speed is left: exactly the stance speed. The foot moves *with* the ground when it
touches it. The slope of `up` is also 0 at both ends, so it doesn't hit the ground. Acceleration is
continuous too. The price: the foot swings a little past both ends of the step.

**On the ground:** X = Xm + along·cos(d), Y = Ym + along·sin(d), Z = ground + up, where (Xm, Ym) is the middle
of the step and d the direction in the leg's OWN frame (0° = outward, 90° = sideways).

**Worked example** (L = 30, H = 20, cycle 8 s, r = 1): swing = stance = 4 s and v = −30/4 = −7.5 mm/s. Halfway
the swing s = 0.5 and S = 0.5, so along = −15 − 15 + (30 + 30)·0.5 = 0 and up = 20·64·0.125·0.125 = 20 mm.

**The middle of the step** is chosen automatically: at your ground height it tries X = 10, 15, ... 215 and takes the
place with the most room to singularities, PWM limits, the coupling window and the coxa axis. At Z = −100 that's
X = 45. Give `nominal_xy` in the code to choose it yourself.

**One bad sample rejects the whole plan** (nothing is shown, played or exported). Checked are, at every sample:
IK (unreachable, PWM range, branch, configuration, blocked move), every singularity warning, the firmware's ±300 µs
coupling window, FK within 0.001 mm, and the whole-µs command. Over the whole cycle: the motors end where they
began, speed at most 33.3°/s (the firmware's 10 µs per 30 ms, *not* a measured servo limit), at most 20 µs per sample
and 200°/s², and the point halfway between samples isn't singular.

**Limits of this plan:** one leg only, no body, balance, ground contact or grip. Moving from neutral to the first
sample isn't part of the walk: only IK's answer for it is shown. The firmware can't play the CSV: it has no
timed playback. **Accepted means theoretically reachable, not mechanically safe.**

## Reachable ≠ safe

"Mathematically reachable" only means the rigid links can close. The model does **not** know about:
- links or servo horns colliding with each other or the body
- servo end stops, torque, stall current or gear backlash
- the difference between commanded and real servo angles

A green status therefore never means a pose is safe to command on the real leg.

### Known mismatch with the real leg

The real leg physically reached femur 1700 / knee 2300, but in this simplified model that pose
is **IMPOSSIBLE**: |A−P1| = 83.2 mm, and the maximum is 80.7 mm. It comes out impossible for
every combination of motor directions. So at least one of these is not exactly true:
- the servos turn the full 10 µs per degree they're commanded (the earlier photos suggested less)
- both links are exactly horizontal at 1500 µs
- the measured link dimensions

That's what the physical validation below should find.

## Why the window is fast now

Measured: the FK maths takes about **0.05 ms** per pose, but redrawing the whole window took about
**160 ms**, so the sliders only updated about 6 times a second. The simulator now uses
*blitting*:

1. Everything that moves (leg lines, joint labels, number cells, sliders) is marked
   `animated=True`, so normal full redraws leave it out.
2. After a full redraw, snapshots of the still background are saved (one per tile, see below).
3. On each slider step: paste the snapshots back, draw only the moving parts, and show the result.
   The lines are moved with `set_data()` (`set_data_3d()` in the 3D view) and the text cells with `set_text()`. Nothing is cleared or rebuilt.

Text turned out to be the most expensive thing to draw (about 0.1 ms per character), so the
panel's labels are part of the still background and only the numbers are redrawn.

**Added with the 3D version:** three views and five number columns made a step take about 90 ms.
So the window is now divided into **tiles** (one per view, slider, number and the status box),
and only the tiles whose content changed are repainted. The status box is a tile too, so a new
warning no longer causes a full redraw (that used to give a ~200 ms hiccup).

Measured in the real window on the same PC (typical slider step): 2D version 50 ms; 3D version
about 40 ms for the coxa and 55 ms for femur/knee. A full redraw of the 3D version takes about
300 ms. Turning the 3D view with the mouse needs full redraws, so that is slower than the
sliders. Dragging an IK target moves all three motors, so most numbers change. Only the foot, target and error rows
are shown while dragging, the rest comes back when you let go. That makes it about 53 ms per step (110 ms without).
In a small window (under 14 × 7.9 inches) everything is repainted, also slower.

**Keeping the buttons alive:** Python deletes objects that nobody holds on to, and matplotlib doesn't
hold on to its own buttons and sliders. A button that's been deleted is still visible but does
nothing. That's why `LegWindow.__init__` contains `self.fig.leg_window = self`.

## How to validate against the real leg (when you get it out again)

Use the firmware's own joint-limit explorer to command poses. Do this **slowly and inside
limits you have already confirmed by hand**. The simulator does not choose safe poses for you.

1. **Static dimension check (servos off):** measure M1–M2, M2–P1 and P0–P1–foot with calipers.
   Confirm P0, P1 and the foot are really collinear.
2. **Neutral check:** at 1500/1500, are the femur and the knee crank really horizontal? If not,
   note the angle. This is the biggest assumption in the current model.
3. **Branch check:** at 1500/1500, compare the real leg with the solid drawing. It should
   match branch +1.
4. **Angle sweep:** for several PWMs per servo (e.g. 1300, 1500, 1700, 1900), photograph
   **square-on** with the camera level and far away (zoom in), so perspective error stays low.
   Put a protractor or printed grid in the frame. Compare with the "link angle" column.
5. **Foot check:** for 5–10 poses, measure the foot tip's x/y from M2 (graph paper behind the
   leg works well) and compare with the panel.

6. **Coxa check:** check which way a slightly larger
   coxa PWM swings the leg (seen from above) and set `COXA_DIRECTION`.

Only after these steps agree should the FK, and the IK built on it, be trusted on the real leg.

## Tests (`tests/test_leg_kinematics.py`)
- **Angle conversion:** `(PWM − 600)/10` gives 0°/90°/180° at 600/1500/2400. The link angle is 0 at neutral and follows the direction sign.
- **Direction convention:** raising either PWM moves that link's end down.
- **Neutral geometry:** both driven links are horizontal, P1 = (100, 0), A = (61.958, 25), reachable, no warnings, foot below the body.
- **Unchanged geometry:** P0 and foot match values recorded from the previous version of the
  simulator, to 1e-6 mm. The same poses are still reachable or impossible.
- **Link lengths:** every link keeps its exact length (to 1e-9 mm) across the full slider grid, on both branches.
- **Collinearity:** P0, P1 and the foot lie on one line, with P1 between them.
- **Circle intersection:** the 3-4-5 triangle check, "no solution" cases, and the two branches as mirror images.
- **Warnings:** impossible poses are detected, and near-full-stretch poses give a singularity warning.
- **Window:** builds off-screen, the number cells update in place, and the sliders and branch buttons don't crash it.
- **3D rotation:** coxa angle and direction; link lengths, joint heights and distances from the axis
  stay constant (with five sets of offsets); zero coxa reproduces the 2D FK exactly; ±90° and hand-worked offsets.
- **3D and 2D agree:** the coxa never changes reachability or warnings, and the 2D results are passed on untouched.
- **3D singularities:** the in-line warnings match `validate_fk.py`. A foot on the axis isn't moved by
  the coxa. The determinant formula is checked by nudging all three servos.
- **3D window:** all three views and the X/Y/Z numbers match the FK after every slider move, without a full
  redraw; reset covers all three motors; the fast drawing gives exactly the same picture as a full redraw.
- **Controls stay alive:** builds the window exactly like the program does, then clicks every slider, the reset
  button and the branch selector with a simulated mouse.

**IK** (`tests/test_inverse_kinematics.py`):
- **Round trip** motors → FK → IK → FK, on both branches: the foot comes back within 0.001 mm. Also with other
  motor directions and offsets. The original motors are always among the answers.
- **Refused targets:** unreachable (compared with a brute-force search), bad input, PWM limits, other branch, impossible start.
- **Boundaries and singularities:** exactly on every PWM limit, foot on the coxa axis, sliding through it, stretched leg.
- **Choosing:** closest answer, never another branch, no switch without permission, blocked paths.
- **Continuity:** small target steps give small motor steps, and a closed loop ends at the same motors.
- **IK mode:** typing, dragging, refused targets, reset, branch, mode changes, and fast drawing = full redraw.

**Walking** (`tests/test_walking_trajectory.py`): position, velocity and acceleration continuity, phases and settings,
FK–IK agreement, branch and configuration, rejection of bad plans, speed limits, CSV, and the window's controls.

These prove the **maths is self-consistent**. They don't prove the model matches the real leg.
