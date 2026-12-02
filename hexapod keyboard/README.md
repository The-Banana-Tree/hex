# HEX keyboard control

Moves the foot while a key is held. Python only says **which way**; the ESP32 does the IK, limits and stopping.

> Accepted means the maths works. It does NOT mean mechanically safe. In the delivered build, keyboard moves can't move a motor.

## Launch from VS Code (open the folder `hexapod`, then Terminal > New Terminal)

```powershell
py -m venv "$env:LOCALAPPDATA\hex-keyboard"                                                            # once
& "$env:LOCALAPPDATA\hex-keyboard\Scripts\python.exe" -m pip install pyserial ziglang pytest           # once

& "$env:LOCALAPPDATA\hex-keyboard\Scripts\python.exe" "hexapod keyboard\keyboard_control.py" --simulate      # no board
& "$env:LOCALAPPDATA\hex-keyboard\Scripts\python.exe" "hexapod keyboard\keyboard_control.py" --port COM7     # the board
```

`--port` needs the new `hex_controller` firmware on the board. Close the serial monitor first.

## Keys

| Key | Action |
|---|---|
| W / S, A / D, Q / E | X, Y, Z. Two keys together: diagonal |
| arrows | X and Y at 20 % speed |
| N | neutral: all joints to 1500 |
| + / - and [ / ] | speed (5 to 100 mm/s), acceleration (150 to 1000 mm/s²). At most 0.2 × acceleration counts as speed |
| Space or Esc | **EMERGENCY STOP**: outputs off, the leg goes limp. While typing a command: Esc |
| C | clear a fault |

Where the joints can't follow the speed, the ESP32 slows down by itself. Neutral is right beside a flip point: S and E
have little room there. The START button types `clear`, `dryrun off`, `on` and `arm` for you.
Every console command works in the command box. Click outside the box to use the movement keys again.

## How it stops

- Released key, other window in front: brakes.
- No valid message for 200 ms: brakes. 1 s with a key down: `COMM_TIMEOUT`, holds, needs C.
- Every message has a checksum. Damaged ones are ignored and don't count for the watchdog.
- At a limit: brakes along a path that was already checked, and shows why. Release the key, then go another way.

## Files

- `keyboard_control.py`: the window and the keys. `link.py`: serial, checksum, velocity. `test_keyboard.py`: tests.
- In the firmware: `jog_controller.h/.cpp` (ramp, braking, watchdog), connected in `hex_app.cpp`.
