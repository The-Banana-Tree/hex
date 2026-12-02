# Hexapod firmware: one leg, Phase 1

An ESP32 (DevKit V1) with a PCA9685 and three MG996R servos. Phase 1 adds foot control: you give an XYZ
position, and the ESP32 calculates, checks and (for now only in **dry-run**) executes the move.

> **Accepted means the maths works. It does NOT mean mechanically safe.** Collisions, load, end stops and the
> real servo angles are unknown to this program. In the delivered build, foot commands can't move a motor.

## Which program?

| PlatformIO environment | What it is |
|---|---|
| `leg_limits` (default) | your existing manual leg controller. Its machine code hasn't changed |
| `hex_controller` | the same manual control **plus** foot control |
| `pca9685_test`, `servo_center`, `gpio_leg_test` | the older test programs, untouched |

Compile (this does not upload):

```powershell
pio run -e hex_controller
```

## How the data flows

```
 serial line                      "foot 80 20 -100 4000"   or JSON (later: the Raspberry Pi)
     |  command_parser            text -> Command. Anything that isn't exactly right is refused
     v
 hex_app                          what is allowed now? dry-run, armed, busy, fault
     |
     v
 motion_controller                straight line from the estimated foot to the target, one sample per 20 ms
     |      ^
     |      |  kinematics         IK: foot -> PWM        FK: PWM -> foot
     |      |  safety             may this sample? ONE no rejects the whole move
     v
 plan complete, all samples fine
     |  one sample every 20 ms, checked by safety once more
     v
 hex_app ---- dry-run ----> imaginary motors (numbers only)
     |
     +------- armed ------> hwSend() in main.cpp -> writeJoint() -> PCA9685
```

### The files

| File | Job | Knows about |
|---|---|---|
| `kinematics.h/.cpp` | FK and IK, ported from the Python simulator | numbers only |
| `safety.h/.cpp` | says yes or no to poses and steps. Never changes a command | numbers only |
| `motion_controller.h/.cpp` | plans and times one foot move, faults, e-stop state | time and numbers |
| `command_parser.h/.cpp` | text or JSON -> `Command` | text only |
| `hex_app.h/.cpp` | connects them and prints the answers | everything except the PCA9685 |
| `main.cpp` | your manual control, plus small hooks inside `#ifdef HEX_CONTROLLER` | the hardware |
| `test/host/` | tests that run the real C++ on a PC | |

The first four don't include `Arduino.h`. So exactly the code that goes on the ESP32 can be tested on a PC.

## Commands of `hex_controller`

| Command | What it does |
|---|---|
| `fk` | estimated foot position. Estimated from the commanded PWM: the servos can't report where they are |
| `ik 30 10 -90` | motor commands for a point. Nothing moves |
| `foot 80 20 -100 4000` | plan a straight move of 4000 ms (100 to 20000), check all of it, then run it |
| `status` | state, fault, dry-run, outputs, commanded PWM |
| `dryrun`, `dryrun on`, `dryrun off` | dry-run is **on** after every reset. While it's on, the motors can't be switched on |
| `arm`, `disarm` | permission for **one** foot move on the motors (only if compiled in) |
| `clear` | leave a fault or emergency stop |
| `x` / `stop` / `e` / BOOT button | **EMERGENCY STOP**: outputs off, foot move gone. Needs `clear` before the next foot move |
| `fast`, `slow` | manual moves at about 100°/s or 33°/s. Slow after every reset. Foot commands keep their own limits |
| `trim` | sent by the keyboard program, with a checksum: corrects the crank's angle and the knee shaft's sideways position in the model. Off after a reset |
| `jog`, `home` | sent by the keyboard program, with a checksum. See `hexapod keyboard/README.md` |
| `timing` | the slowest calculation step since the last `timing`, in microseconds. An emergency stop can be this late |
| `ping`, `help`, `h` | `pong`; foot commands; manual commands |

All manual commands (`on`, `p`, `set`, `n`, `+`, `-`, `link`, `couple`, `lo`, `hi`, `mark`, ...) still work. What's
different in `hex_controller`:
- `dryrun off` comes first.
- Rubbish is refused. In `leg_limits`, `p abc` becomes 0, is clamped to the minimum, **and the servo moves there**.
- They wait while a foot move is busy.
- The emergency stop also works during the 0.9 s of `on`.
- A failed I2C "off" is reported instead of being ignored.

### Example session (dry-run)

```
> fk
ok FK: foot 20.557 0.000 -83.149 mm, pwm 1500 1500 1500, warning none, dry-run, estimated not measured
> ik 30 10 -90
ok IK: pwm 1684.349 1485.751 1392.284, angle 18.435 1.425 10.772, error 0.000000 mm, warning none, safety OK, not moved
> foot 80 20 -100 4000
ok PLANNING: dry-run
ok STARTED: 200 samples checked, 4000 ms, dry-run
ok DONE: dry-run move finished, no motor moved
> foot 300 0 0 2000
error UNREACHABLE: trajectory rejected at sample 1 of 100, nothing moved
```

### JSON (for the Raspberry Pi, later)

One object per line. The answers are JSON too. All keys are required, unknown keys are refused, `leg` must be 1.

```json
{"command":"move_foot","leg":1,"x":80,"y":20,"z":-100,"duration_ms":4000}
{"command":"ik","leg":1,"x":30,"y":10,"z":-90}
{"command":"fk","leg":1}
{"command":"status"}
{"command":"ping"}
{"command":"stop"}
```

A move sent as JSON needs a valid message (for example `ping`) at least every second. Otherwise it stops with
COMM_TIMEOUT and **holds** its position: going limp could drop the robot. Typed moves have no timeout, because a
person can't type that fast. Start sending pings **right after** the move: planning counts too (about 0.85 s for 200 samples).

## The safety layer

Every sample has to pass all of this, both exact and rounded to whole µs. Nothing is ever clamped.

| Code | Rule |
|---|---|
| `BAD_PWM`, `PWM_LIMIT` | a real number, inside the fixed range **and** your recorded `lo`/`hi` |
| `COUPLING` | inside the active `couple` window (±300 µs after a reset) |
| `IMPOSSIBLE`, `SINGULAR` | the linkage closes, and no singularity warning of any kind |
| `WRONG_BRANCH`, `CONFIGURATION` | same assembly branch, same configuration as at the start |
| `TOO_FAST` | at most 33.3°/s (the existing manual rate, 10 µs per 30 ms; not a measured servo limit) |
| `JUMP`, `ACCELERATION` | at most 10 µs per sample and 200°/s² |
| `UNREACHABLE`, `PWM_LIMIT`, `OTHER_BRANCH`, `NEEDS_SWITCH`, `PATH_BLOCKED` | what the IK says |
| Faults while moving | `EMERGENCY_STOP`, `COMM_TIMEOUT`, `TIMING` (loop held up over 100 ms), `OUTPUT_FAILED`, `SAFETY` |

## Why it's built like this

- **Plan everything, then move.** If sample 80 is impossible, you want to know before sample 1.
- **One sample per loop().** Calculating 200 samples in one go would leave the e-stop deaf. Like this, `loop()`
  comes round between every two samples.
- **Late is late.** If `loop()` is held up, the rest of the move shifts. Catching up would mean moving too fast.
- **The same smooth ramp as the walking planner:** s³(10 − 15s + 6s²), so the foot starts and stops gently.
- **double instead of float:** to match Python near singularities. It's slower, see "Not measured" below.
- **A `LegModel` per leg:** dimensions, directions and limits are in one struct, so three legs per ESP32 later means
  three `LegModel`s and three `MotionController`s. For now there is one.
- **Four locks on the motors:** dry-run off, `on`, `arm`, and a build flag that doesn't even compile until you've
  declared the channels, directions and calibration verified.

## Conflicting channel numbers: NOT resolved

| | ch 0 | ch 1 | ch 2 |
|---|---|---|---|
| `main.cpp` (and the simulator's comments) | coxa | **knee** | **femur** |
| `pca9685_servo_test.cpp` | coxa | **femur** | **knee** |

Also, `main.cpp` calls the knee the "bottom joint" and the femur the "top joint", while the simulator has the femur
servo M2 *below* the knee servo M1. Only the real leg can decide. Nothing was changed.

## Before foot commands may ever move a motor

Do these by hand with the manual commands, leg off the ground, small steps, hand on the power switch:

1. **Cut-off:** make sure you can switch off the 6 V servo supply. Software can't stop a servo if I2C fails.
2. **Channels:** with one servo plugged in at a time, which joint is on channel 1 and which on 2?
3. **Directions:** a few µs up on each joint. Femur and crank ends should go **down** (−1). Which way does the coxa turn?
4. **Calibration:** at 1500 µs, are femur and crank horizontal? Does 100 µs really give 10°?
5. **Branch:** does the leg look like the solid drawing in the simulator at 1500/1500/1500?
6. **The 1700/2300 mismatch:** the real leg reached it, the model says impossible. Explain it first. It means the
   model is wrong somewhere.
7. **Limits:** record real ones with `lo`, `hi` and `couple`. They're lost at a reset, so write them into the code.
8. **Timing:** run dry-run moves on the ESP32, type `timing`, and watch for `TIMING` faults.

Only then set the four flags of `[env:hex_controller]` in `platformio.ini` to 1.

**Measured on the ESP32 (2026-11-29, dry-run, more than a dozen 4 s moves):** planning 200 samples takes about 0.85 s, and the slowest
single step took 12.5 ms. An emergency stop can be that late. With motors on, the I2C time comes on top: not measured yet.

## Tests

They run the real C++ on a PC, and compare it with the validated Python simulator. Nothing is uploaded.
Besides numpy, matplotlib and pytest they need a C++ compiler for the PC (g++, clang++ or the Python package `ziglang`).
In a separate environment, so your project's stays clean:

```powershell
python -m venv $env:LOCALAPPDATA\hex-test
& $env:LOCALAPPDATA\hex-test\Scripts\python -m pip install numpy matplotlib pytest ziglang
& $env:LOCALAPPDATA\hex-test\Scripts\python -m pytest -q "test\host\test_firmware.py"
```

- **Kinematics:** FK (12,000 poses), IK (3,000 targets) and 3,700 round trips against Python, also with other directions and offsets.
- **Safety, trajectories, parser:** every rule, smoothness, all-or-nothing, 10,000 lines of rubbish.
- **The real `main.cpp`** with a pretend clock, serial port and PCA9685: the same manual session gives identical PWM in
  both builds; dry-run never touches a motor; e-stop at every moment; timeouts; I2C failure.
