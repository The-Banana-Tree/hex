# hexapodFirmware

PlatformIO firmware for testing one hexapod leg: an **ESP32 DevKit V1** drives three **MG996R** servos through a **PCA9685** 16-channel PWM board.

The goal at this stage is to find each joint's safe range of motion by hand, before writing any inverse kinematics.

## Hardware

| Part | Notes |
|---|---|
| ESP32 DevKit V1 | board `esp32doit-devkit-v1` |
| PCA9685 servo driver | I2C address `0x40` |
| 3x MG996R servos | coxa, femur and knee of one leg |

### Wiring

| PCA9685 | ESP32 |
|---|---|
| VCC | 3.3V |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |

The servos need their own power supply on the PCA9685's V+ terminal. The ESP32 can't power them. That supply's ground must also connect to the ESP32's GND.

### Servo channels

| PCA9685 channel | Joint | Pulse limits | Approx. angle |
|---|---|---|---|
| ch0 | coxa (hip) | 600–2400 us | 0–180° |
| ch1 | knee (lower leg) | 900–2400 us | 30–180° |
| ch2 | femur (upper leg) | 600–2100 us | 0–150° |

Angles are estimates based on 10 us per degree, where 600 us = 0°. The MG996R has no position feedback, so the code only knows what it commanded, not where the joint actually is.

## Programs

An Arduino program can only have one `setup()` and `loop()`. Because of that, each test program has its own PlatformIO environment in `platformio.ini`.

| Environment | File | What it does |
|---|---|---|
| `leg_limits` (default) | `src/main.cpp` | Joint limit explorer for the assembled leg: move joints in small steps, record safe limits, femur/knee coupling check, emergency stop |
| `pca9685_test` | `src/pca9685_servo_test.cpp` | Moves 3 servos on the PCA9685 one at a time from the serial monitor |
| `servo_center` | `src/servo_center.cpp` | Holds channel 0 at 1500 us (neutral) so you can line up servo horns. The BOOT button runs a 900–2400 us sweep test |
| `gpio_leg_test` | `src/gpio_leg_test.cpp` | The original test: 2 servos driven straight from GPIO18/GPIO23, with a button to start and stop |

`main.cpp` has line-by-line comments aimed at people who know some Python and are new to C++.

## Build, upload and monitor

Pick an environment from the `env:` selector in the VS Code status bar, then use the PlatformIO Build, Upload and Monitor buttons. From the command line:

```sh
pio run -e leg_limits                # build
pio run -e leg_limits -t upload      # upload to the ESP32
pio device monitor -e leg_limits     # serial monitor (115200 baud)
```

Close the serial monitor before uploading. Only one program can use the COM port at a time.

## Using the leg limit explorer (`leg_limits`)

### Safety

- At power-up **all outputs are off** and the servos are limp. Type `on` to power them, starting at 1500 us.
- Every move happens in 10 us steps, one every 30 ms (about 33°/s). Nothing moves unless you command it.
- Pulses can never leave the hard limits above, or the tighter limits you record with `lo` / `hi`.
- **Emergency stop:** type `x` and press Enter, or press the **BOOT** button. All PWM outputs switch off immediately.

### Commands

Type a command and press Enter.

| Command | Action |
|---|---|
| `x` (or BOOT button) | Emergency stop: all outputs off |
| `on` | Power all joints (first time at 1500 us) |
| `0` `1` `2` or `coxa` `femur` `knee` | Select a joint (the numbers mean coxa / femur / knee, not channel numbers) |
| `+` / `-` | Move the selected joint 10 us. `+5` / `-5` move 5 steps (50 us) |
| `p <us>` | Move the selected joint to a pulse, e.g. `p 1700` |
| `set <c> <f> <k>` | Move all three joints together. Use `-` to leave one alone: `set - 1600 -` |
| `n` | All joints back to neutral (1500 us) |
| `link` | Toggle: the knee follows the femur, keeping their relative angle |
| `couple <min> <max>` | Set the femur/knee coupling window in us |
| `lo` / `hi` | Record the selected joint's current pulse as its safe min / max |
| `mark` | Save the current pose as a known-safe point |
| `rec` | Print recorded limits, marked poses and copy-paste code |
| `reset` | Restore the hard limits |
| `s` | Show the current pose |
| `h` | Help |

Recorded limits and marks are lost when the board resets. Use `rec` and copy the output somewhere safe.

### Femur/knee coupling

On many hexapod legs, the knee's real angle depends on the femur's position too. The code keeps this value inside a window:

```
offset = (knee - 1500) - KNEE_FOLLOW * (femur - 1500)
```

The window starts at ±300 us and you can widen it with `couple`. To check the sign of `KNEE_FOLLOW` (at the top of `main.cpp`), turn on `link` and move the femur. If the lower leg keeps the same angle to the upper leg, the sign is right. If the knee bends twice as much instead, flip the sign and re-upload.

## Library

- [Adafruit PWM Servo Driver Library](https://github.com/adafruit/Adafruit-PWM-Servo-Driver-Library) `^3.0.2` (PlatformIO installs it automatically)
