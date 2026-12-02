"""Move the foot with the keyboard, in real time.

    python keyboard_control.py --simulate       the firmware runs on this PC, no board needed
    python keyboard_control.py --port COM7      the real ESP32 (close the serial monitor first)

It starts in dry-run, and it never switches the motors on by itself.
"""

import argparse
import json
import time
import tkinter as tk
from pathlib import Path
from tkinter import scrolledtext

import link as L

TRIM_FILE = Path(__file__).with_name("trim.json")          # your level adjustments, kept for next time
SEND_MS = 50                                             # 20 messages per second


class App:
    def __init__(self, root, connection, title):
        self.root, self.link = root, connection
        self.keys = set()                                # the keys that are down right now
        self.speed, self.accel = 30, 300
        self.neutral = False                             # N was pressed, waiting until the foot stands still
        self.quiet_until = 0.0                           # no key messages until then (while 'on' is busy)
        self.stopping = False                            # Space was pressed, the board hasn't confirmed yet
        self.stopped_at = 0.0
        self.connected = True
        self.tel, self.tel_time = None, 0.0
        self.asked = 0.0                                 # when a movement key was last down
        self.trim = self.load_trim()
        self.trim_wanted = False                         # send the trim as soon as the foot stands still
        self.jobs = []                                   # the steps of START that are still to come
        self._window(title)
        # Step 1: every key press and release comes here, without Enter.
        root.bind("<KeyPress>", self.key_down)
        root.bind("<KeyRelease>", self.key_up)
        # Step 2: another window in front? Then releases wouldn't arrive: count every key as released.
        root.bind("<FocusOut>", lambda e: self.keys.clear())
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.link.text("status")
        self.tick()

    # ---- keys

    def typing(self):
        return self.root.focus_get() is self.entry

    def key_down(self, event):
        key = event.keysym.lower()
        if key == "escape" or (key == "space" and not self.typing()):
            self.emergency_stop()
        elif self.typing():
            return                                       # letters go into the command box
        elif key in L.MOVE_KEYS or key in L.ARROW_KEYS:
            self.keys.add(key)                           # Windows repeats a held key: a set doesn't mind
        elif key == "n":
            self.keys.clear()
            self.neutral = not self.stopping
        elif key in ("plus", "equal", "kp_add"):
            self.speed = min(L.MAX_SPEED, self.speed + 5)
        elif key in ("minus", "kp_subtract"):
            self.speed = max(L.MIN_SPEED, self.speed - 5)
        elif key == "bracketright":
            self.accel = min(L.MAX_ACCEL, self.accel + 50)
        elif key == "bracketleft":
            self.accel = max(L.MIN_ACCEL, self.accel - 50)
        elif key in ("comma", "period"):
            self.change_trim("shaft", -10 if key == "comma" else 10)
        elif key in ("semicolon", "apostrophe", "quoteright"):
            self.change_trim("crank", -5 if key == "semicolon" else 5)
        elif key == "c":
            self.command("clear")

    def key_up(self, event):
        self.keys.discard(event.keysym.lower())

    # ---- level adjustments

    @staticmethod
    def load_trim():
        try:
            t = json.loads(TRIM_FILE.read_text())
            if all(type(t[k]) is int and abs(t[k]) <= m for k, m in L.MAX_TRIM.items()):
                return {k: t[k] for k in L.MAX_TRIM}
        except (OSError, ValueError, KeyError, TypeError):
            pass                                         # no file, or rubbish in it: no adjustment
        return {"crank": 0, "shaft": 0}

    def change_trim(self, which, step):
        self.keys.clear()
        self.trim[which] = max(-L.MAX_TRIM[which], min(L.MAX_TRIM[which], self.trim[which] + step))
        self.trim_wanted = True
        try:
            TRIM_FILE.write_text(json.dumps(self.trim))
        except OSError as error:
            self.log(f"The adjustment couldn't be saved: {error}")

    # ---- talking to the board

    def send(self, what, *arguments):
        if not self.connected:
            return
        try:
            what(*arguments)
        except Exception as error:
            self.lost(error)

    def lost(self, error):
        self.connected = False
        self.keys.clear()
        self.log(f"CONNECTION LOST: {error}\nThe ESP32 brakes and holds by itself. Restart this program.")

    def emergency_stop(self):
        self.keys.clear()
        self.neutral, self.quiet_until = False, 0.0
        for job in self.jobs:                            # a START that isn't finished yet mustn't switch on again
            self.root.after_cancel(job)
        self.jobs = []
        self.stopping, self.stopped_at = True, 0.0
        self._stop_again()

    def _stop_again(self):
        if time.monotonic() - self.stopped_at > 0.2:     # repeat until the board has confirmed it
            self.stopped_at = time.monotonic()
            self.send(self.link.emergency_stop)

    def command(self, line):
        self.keys.clear()
        if line.strip().lower() == "on":                 # 'on' takes 0.9 s and throws away what arrives meanwhile
            self.quiet_until = time.monotonic() + 1.5
        self.log("> " + line)
        self.send(self.link.text, line)

    def enter(self, event=None):
        line = self.entry.get().strip()
        self.entry.delete(0, tk.END)
        if line:
            self.command(line)
        self.root.focus_set()                            # the keys move the foot again
        return "break"

    def start(self):
        """The START button: the four commands you'd otherwise type. The ESP32 still decides whether each one is allowed."""
        self.root.focus_set()
        if self.stopping or not self.connected or self.jobs:
            return
        for ms, line in ((0, "clear"), (200, "dryrun off"), (400, "on"), (2000, "arm")):
            self.jobs.append(self.root.after(ms, self.command, line))
        self.trim_wanted = True                          # the ESP32 forgets it at a reset
        self.jobs.append(self.root.after(2100, self.jobs.clear))

    def go_neutral(self):
        self.keys.clear()
        self.neutral = not self.stopping
        self.root.focus_set()

    def tick(self):
        """20 times per second. If this window hangs, the messages stop, and the ESP32 brakes: that's on purpose."""
        # Step 1: what did the board say?
        for line in self.link.received():
            if isinstance(line, Exception):
                self.lost(line)
                continue
            tel = L.parse_telemetry(line)
            if tel:
                self.tel, self.tel_time = tel, time.monotonic()
                if tel["state"] == "EMERGENCY_STOP":
                    self.stopping = False
            elif line and not line.startswith("@") and not line.startswith("tel "):
                if "EMERGENCY STOP" in line:
                    self.stopping = False
                self.log(line)
        # Step 2: stop, or say which way to go. Standing still is also said, so the board knows we're there.
        if self.stopping:
            self._stop_again()
        elif time.monotonic() > self.quiet_until:
            self.send(self.link.jog, L.velocity(self.keys, min(self.speed, self.accel * L.STOP_S)), self.accel)
        standing = self.tel and time.monotonic() - self.tel_time < 0.3 and self.tel["state"] == "STOPPED" and time.monotonic() - self.asked > 0.3
        if self.trim_wanted and standing and not self.stopping and time.monotonic() > self.quiet_until:
            self.trim_wanted = False
            self.send(self.link.trim, self.trim["crank"], self.trim["shaft"])
        if self.neutral and self.tel and time.monotonic() - self.tel_time < 0.3 and self.tel["state"] == "STOPPED" and time.monotonic() - self.asked > 0.3:
            self.neutral = False
            self.command("n")                            # the existing manual command: all joints to 1500
        if self.keys:
            self.asked = time.monotonic()
        self.show()
        self.root.after(SEND_MS, self.tick)

    def close(self):
        # Standing still is the last thing we say. The motors keep holding: going limp could drop the leg.
        self.send(self.link.jog, (0, 0, 0), self.accel)
        self.link.close()
        self.root.destroy()

    # ---- the window

    def _window(self, title):
        r = self.root
        r.title("HEX keyboard control - " + title)
        r.geometry("760x740")
        mono, big = ("Consolas", 12), ("Consolas", 18, "bold")
        self.state = tk.Label(r, font=big, fg="white", pady=8)
        self.state.pack(fill="x")
        self.values = tk.Label(r, font=mono, justify="left", anchor="w", padx=12, pady=8)
        self.values.pack(fill="x")
        tk.Label(r, font=("Consolas", 10), justify="left", anchor="w", padx=12, text=(
            "W/S  forward / backward (X)     A/D  left / right (Y)     Q/E  up / down (Z)\n"
            "arrows  precision (20 %)        N  neutral                C  clear a fault\n"
            "+ / -  speed                    [ / ]  acceleration       SPACE or Esc  EMERGENCY STOP\n"
            ", / .  level: knee shaft        ; / '  level: crank")).pack(fill="x")
        row = tk.Frame(r)
        row.pack(fill="x", padx=12, pady=6)
        tk.Button(row, text="EMERGENCY STOP", bg="#c62828", fg="white", font=mono, takefocus=0, command=self.emergency_stop).pack(side="right")
        tk.Label(row, text="Command:", font=mono).pack(side="left")
        self.entry = tk.Entry(row, font=mono)
        self.entry.pack(side="left", fill="x", expand=True, padx=8)
        self.entry.bind("<Return>", self.enter)
        self.entry.bind("<FocusIn>", lambda e: self.keys.clear())
        row = tk.Frame(r)
        row.pack(fill="x", padx=12, pady=(0, 6))
        tk.Button(row, text="START (motors on: servos SNAP to position)", bg="#2e7d32", fg="white", font=mono, takefocus=0, command=self.start).pack(side="left")
        tk.Button(row, text="NEUTRAL (N)", font=mono, takefocus=0, command=self.go_neutral).pack(side="left", padx=8)
        self.output = scrolledtext.ScrolledText(r, font=("Consolas", 10), state="disabled", takefocus=0)
        self.output.pack(fill="both", expand=True, padx=12, pady=(0, 12))
        for widget in (self.output, self.values, self.state):     # click outside the box = back to the movement keys
            widget.bind("<Button-1>", lambda e: r.focus_set())
        r.focus_force()

    def log(self, line):
        self.output.config(state="normal")
        self.output.insert("end", line + "\n")
        self.output.delete("1.0", "end-400l")
        self.output.see("end")
        self.output.config(state="disabled")

    def show(self):
        fresh = self.tel and time.monotonic() - self.tel_time < 0.5
        if self.stopping:
            text, colour = "STOPPING... (cut the 6 V if this stays)", "#c62828"
        elif not self.connected or not fresh:
            text, colour = "NO LINK", "#757575"
        else:
            t = self.tel
            mode = {"DRY": "dry-run: no motor moves", "LIVE": "live, motors off", "LIVE+ON": "LIVE, MOTORS ON"}.get(t["mode"], t["mode"])
            note = "" if t["note"] == "OK" else "   " + t["note"]
            text = f"{t['state']}{note}   ({mode})"
            colour = "#2e7d32" if t["state"] in ("STOPPED", "MOVING", "HOMING") else "#c62828"
            if t["note"] != "OK" and colour == "#2e7d32":
                colour = "#ef6c00"
        self.state.config(text=text, bg=colour)
        t = self.tel or {"foot": (0, 0, 0), "angle": (0, 0, 0), "pwm": (0, 0, 0), "late": 0, "dropped": 0}
        v = L.velocity(self.keys, self.speed)
        self.values.config(text=(
            "foot    X %8.1f   Y %8.1f   Z %8.1f  mm   (estimated, not measured)\n" % t["foot"] +
            "joints  coxa %6.1f  femur %6.1f  crank %6.1f  deg\n" % t["angle"] +
            "PWM     coxa %6d  femur %6d  knee  %6d  us\n" % t["pwm"] +
            "asked   X %8.1f   Y %8.1f   Z %8.1f  mm/s\n" % v +
            f"speed {self.speed} mm/s   acceleration {self.accel} mm/s2   keys: {' '.join(sorted(self.keys)) or '-'}\n"
            f"level adjustment: knee shaft {self.trim['shaft'] / 10:+.1f} mm   crank {self.trim['crank'] / 10:+.1f} deg{'  (not sent yet)' if self.trim_wanted else ''}\n"
            f"late samples {t['late']}   damaged messages {t['dropped']}" + ("" if fresh else "   (OLD VALUES)")))


def main():
    parser = argparse.ArgumentParser()
    which = parser.add_mutually_exclusive_group(required=True)
    which.add_argument("--port", help="the serial port of the ESP32, for example COM7")
    which.add_argument("--simulate", action="store_true", help="run the firmware on this PC instead")
    args = parser.parse_args()
    if args.simulate:
        port, title = L.Simulator(L.build_simulator(L.simulator_folder())), "SIMULATION"
    else:
        try:
            port, title = L.SerialPort(args.port), args.port
        except Exception as error:
            raise SystemExit(f"Can't open {args.port}: {error}\nIs the serial monitor still open? Only one program can use the port.")
    root = tk.Tk()
    App(root, L.Link(port), title)
    root.mainloop()


if __name__ == "__main__":
    main()
