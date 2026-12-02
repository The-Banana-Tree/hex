"""The connection to the ESP32: checksums, sending, receiving, and which keys mean which velocity.

No window in here, so all of it can be tested without a keyboard. It does no kinematics and no safety checks:
it only says which way you want to go. The ESP32 decides whether that's allowed.
"""

import math
import os
import queue
import shutil
import subprocess
import sys
import threading
from pathlib import Path

BAUD = 115200
MIN_SPEED, MAX_SPEED = 5, 100           # mm/s     (the ESP32 refuses more than 100)
MIN_ACCEL, MAX_ACCEL = 150, 1000        # mm/s^2   (the ESP32 refuses anything else)
STOP_S = 0.2                            # the ESP32 only accepts a speed that it can stop in this time
MAX_TRIM = {"crank": 100, "shaft": 150}  # tenths of a degree / of a mm: 10 degrees, 15 mm
PRECISION = 0.2                         # the arrow keys move at 20 % of the speed

# key -> direction (x, y, z). x = outward, y = sideways, z = up.
MOVE_KEYS = {"w": (1, 0, 0), "s": (-1, 0, 0), "a": (0, 1, 0), "d": (0, -1, 0), "q": (0, 0, 1), "e": (0, 0, -1)}
ARROW_KEYS = {"up": (1, 0, 0), "down": (-1, 0, 0), "left": (0, 1, 0), "right": (0, -1, 0)}


def crc16(text):
    """CRC-16/CCITT, the same as crc16() in jog_controller.cpp: if a character gets damaged, the number changes."""
    crc = 0xFFFF
    for byte in text.encode("ascii"):
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def with_crc(text):
    return f"{text} {crc16(text):04x}"


def velocity(keys, speed):
    """The velocity in mm/s for the keys that are down. Opposite keys cancel, diagonals aren't faster."""
    moving = [MOVE_KEYS[k] for k in keys if k in MOVE_KEYS]
    if not moving:                                       # arrows only count if no big movement key is down
        moving = [ARROW_KEYS[k] for k in keys if k in ARROW_KEYS]
        speed = speed * PRECISION
    total = [sum(axis) for axis in zip(*moving)] if moving else [0, 0, 0]
    length = math.sqrt(sum(v * v for v in total))
    return tuple(v / length * speed for v in total) if length else (0.0, 0.0, 0.0)


def parse_telemetry(line):
    """A 'tel' line -> dict. None if it isn't one, or if it's damaged."""
    body, _, crc = line.strip().rpartition(" ")
    if not body.startswith("tel ") or not body.isascii() or crc != f"{crc16(body):04x}":
        return None
    w = body.split()
    if len(w) != 15:
        return None
    return {"state": w[1], "note": w[2], "foot": tuple(map(float, w[3:6])), "angle": tuple(map(float, w[6:9])),
            "pwm": tuple(map(int, w[9:12])), "mode": w[12], "late": int(w[13]), "dropped": int(w[14])}


class SerialPort:
    """The real ESP32."""

    def __init__(self, port):
        import serial                                    # pyserial; only needed for the real board
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout, self.s.write_timeout = port, BAUD, 0.05, 0.2
        self.s.dtr = self.s.rts = False                  # opening the port must not reset the ESP32
        self.s.open()

    def write(self, data):
        self.s.write(data)

    def read(self):
        return self.s.read(self.s.in_waiting or 1)

    def close(self):
        self.s.close()


class Simulator:
    """The real firmware code, running on this PC. There's no hardware, so no motor can move."""

    def __init__(self, program):
        self.p = subprocess.Popen([str(program)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))

    def write(self, data):
        self.p.stdin.write(data)
        self.p.stdin.flush()

    def read(self):
        data = self.p.stdout.readline()
        if not data:
            raise OSError("the simulator has stopped")
        return data

    def close(self):
        self.p.kill()
        self.p.wait()


def build_simulator(folder):
    """Compile the firmware for this PC (if a compiler is there and the code has changed). Returns the program."""
    firmware = Path(__file__).resolve().parent.parent / "hexapod firmware"
    host, src = firmware / "test" / "host", firmware / "src"
    program = Path(folder) / "hex_sim.exe"
    names = ("main", "kinematics", "safety", "motion_controller", "command_parser", "jog_controller", "hex_app")
    sources = [src / f"{n}.cpp" for n in names] + [host / "run_live.cpp"]
    inputs = sources + list((firmware / "include").glob("*.h")) + list(host.glob("*.h"))
    if program.exists() and program.stat().st_mtime > max(f.stat().st_mtime for f in inputs):
        return program
    compiler = next(([n] for n in ("g++", "clang++") if shutil.which(n)), None)
    if compiler is None:
        try:
            import ziglang  # noqa: F401
            compiler = [sys.executable, "-m", "ziglang", "c++"]
        except ImportError:
            raise SystemExit("--simulate needs a C++ compiler:  pip install ziglang")
    Path(folder).mkdir(parents=True, exist_ok=True)
    done = subprocess.run([*compiler, "-std=c++17", "-O1", "-DHEX_CONTROLLER", "-I", str(host), "-I", str(firmware / "include"),
                           *map(str, sources), "-o", str(program)], capture_output=True, text=True)
    if done.returncode:
        raise SystemExit("The firmware doesn't compile for the PC:\n" + done.stderr)
    return program


def simulator_folder():
    return Path(os.environ.get("LOCALAPPDATA", Path.home())) / "hex-keyboard"


class Link:
    """Sends jog lines and collects what comes back. A thread reads; everything else happens in the caller."""

    def __init__(self, port):
        self.port = port
        self.seq = 0
        self.lines = queue.Queue()                       # complete lines, or an Exception if the connection broke
        self.open = True
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        buffer = b""
        while self.open:
            try:
                buffer += self.port.read()
            except Exception as error:                   # unplugged, or the simulator ended
                if self.open:
                    self.lines.put(error)
                return
            *complete, buffer = buffer.split(b"\n")
            for line in complete:
                self.lines.put(line.decode("ascii", "replace").strip())
            buffer = buffer[-1000:]                      # rubbish without line ends can't fill the memory

    def received(self):
        result = []
        while not self.lines.empty():
            result.append(self.lines.get())
        return result

    def text(self, line):
        self.port.write((line + "\n").encode("ascii", "replace"))

    def _numbered(self, word, rest=""):
        self.seq = (self.seq + 1) % 65536
        self.text(with_crc(f"{word} {self.seq}{rest}"))

    def jog(self, v, accel):
        self._numbered("jog", " %d %d %d %d" % (*(round(c * 10) for c in v), accel))

    def trim(self, crank, shaft):
        """The two level adjustments, in tenths of a degree and of a mm."""
        self.text(with_crc(f"trim {crank} {shaft}"))

    def home(self):
        self._numbered("home")

    def emergency_stop(self):
        self.text("\nx")                                 # the empty line first ends a half-sent line

    def close(self):
        self.open = False
        self.port.close()
