"""Tests of the keyboard program, without a board. The last ones use the real firmware code, running on this PC.

Run (in this folder):   python -m pytest -q test_keyboard.py
"""

import math
import time
import tkinter as tk
from types import SimpleNamespace

import pytest

import keyboard_control as K
import link as L


def test_crc_is_the_standard_one():
    assert L.crc16("123456789") == 0x29B1


@pytest.mark.parametrize("keys, expected", [
    ("", (0, 0, 0)), ("w", (10, 0, 0)), ("s", (-10, 0, 0)), ("a", (0, 10, 0)), ("d", (0, -10, 0)), ("q", (0, 0, 10)), ("e", (0, 0, -10)),
    ("ws", (0, 0, 0)), ("ad", (0, 0, 0)), ("wsa", (0, 10, 0)), ("wad", (10, 0, 0))])
def test_directions(keys, expected):
    assert L.velocity(set(keys), 10) == pytest.approx(expected)


@pytest.mark.parametrize("keys", ["wa", "wq", "waq", "sde", "wasq"])
def test_diagonals_are_not_faster(keys):
    assert math.hypot(*L.velocity(set(keys), 30)) == pytest.approx(30)


def test_arrows_are_slower_and_wasd_wins():
    assert L.velocity({"up"}, 10) == pytest.approx((2, 0, 0))
    assert L.velocity({"left"}, 10) == pytest.approx((0, 2, 0))
    assert L.velocity({"up", "w"}, 10) == pytest.approx((10, 0, 0))


def test_damaged_telemetry_is_refused():
    good = L.with_crc("tel MOVING OK 57.4 0.0 -86.9 0.0 12.0 32.0 1500 1380 1180 DRY 0 0")
    assert L.parse_telemetry(good)["pwm"] == (1500, 1380, 1180)
    for i in range(len(good)):
        assert L.parse_telemetry(good[:i] + "\xff" + good[i + 1:]) is None
        if good[i] != "7":
            assert L.parse_telemetry(good[:i] + "7" + good[i + 1:]) is None
    assert L.parse_telemetry("") is None and L.parse_telemetry("ok PONG: alive") is None


class FakeLink:
    def __init__(self):
        self.sent, self.incoming = [], []

    def jog(self, v, a): self.sent.append(("jog", v, a))
    def home(self): self.sent.append(("home",))
    def emergency_stop(self): self.sent.append(("x",))
    def trim(self, c, s): self.sent.append(("trim", c, s))
    def text(self, line): self.sent.append(("text", line))
    def close(self): pass

    def received(self):
        r, self.incoming = self.incoming, []
        return r


@pytest.fixture(scope="module")
def root():
    r = tk.Tk()
    r.withdraw()
    yield r
    r.destroy()


@pytest.fixture
def app(root, monkeypatch, tmp_path):
    monkeypatch.setattr(K, "TRIM_FILE", tmp_path / "trim.json")
    monkeypatch.setattr(root, "after", lambda *a: None)              # tick() only runs when the test says so
    for child in root.winfo_children():
        child.destroy()
    a = K.App(root, FakeLink(), "test")
    monkeypatch.setattr(a, "typing", lambda: False)
    a.speed, a.accel = 10, 150
    return a


def down(app, *keys):
    for k in keys:
        app.key_down(SimpleNamespace(keysym=k))


def last(app):
    app.tick()
    return app.link.sent[-1]


def test_press_hold_release(app):
    down(app, "w", "w", "w")                                         # Windows repeats a held key
    assert last(app)[1] == pytest.approx((10, 0, 0)) and last(app)[1] == pytest.approx((10, 0, 0))
    app.key_up(SimpleNamespace(keysym="w"))
    assert last(app)[1] == (0, 0, 0)


def test_capital_letters_work(app):                                  # Caps Lock
    down(app, "W")
    assert last(app)[1] == pytest.approx((10, 0, 0))
    app.key_up(SimpleNamespace(keysym="w"))
    assert last(app)[1] == (0, 0, 0)


def test_two_keys_and_releasing_one(app):
    down(app, "w", "a")
    assert last(app)[1] == pytest.approx((10 / math.sqrt(2), 10 / math.sqrt(2), 0))
    app.key_up(SimpleNamespace(keysym="w"))
    assert last(app)[1] == pytest.approx((0, 10, 0))


def test_speed_and_acceleration_stay_inside(app):
    down(app, *["plus"] * 50, *["bracketright"] * 50)
    assert (app.speed, app.accel) == (100, 1000)
    down(app, *["minus"] * 50, *["bracketleft"] * 50)
    assert (app.speed, app.accel) == (5, 150)


def test_losing_the_window_releases_everything(app, root):
    down(app, "w")
    root.event_generate("<FocusOut>")
    root.update()
    assert last(app)[1] == (0, 0, 0)


@pytest.mark.parametrize("key", ["space", "Escape"])
def test_emergency_stop_repeats_until_confirmed(app, key):
    down(app, "w", key)
    assert app.link.sent[-1] == ("x",) and not app.keys
    count = len(app.link.sent)
    down(app, "w")
    app.tick()
    assert all(s == ("x",) for s in app.link.sent[count:])            # no movement is sent while stopping
    time.sleep(0.25)
    assert last(app) == ("x",)
    app.link.incoming = ["!!! EMERGENCY STOP (serial command): all PWM outputs OFF - servos are limp."]
    app.tick()
    assert not app.stopping


def test_damaged_text_does_not_confirm_a_stop(app):
    down(app, "space")
    app.link.incoming = ["�" * 64 + "STOP", "tel EMERGENCY_STOP damaged 1234"]
    app.tick()
    assert app.stopping


def stopped(app, state="STOPPED"):
    app.link.incoming = [L.with_crc(f"tel {state} OK 57.4 0.0 -86.9 0.0 12.0 32.0 1500 1380 1180 LIVE+ON 0 0")]


def test_neutral_waits_until_the_foot_stands_still(app):
    down(app, "w", "n")
    assert not app.keys
    stopped(app, "MOVING")
    app.tick()
    assert ("text", "n") not in app.link.sent
    stopped(app)
    app.tick()
    assert app.link.sent.count(("text", "n")) == 1
    stopped(app)
    app.tick()
    assert app.link.sent.count(("text", "n")) == 1                    # only once


def test_trim_is_sent_while_standing_still_and_saved(app):
    down(app, "w", "comma", "comma", "semicolon")
    assert app.trim == {"shaft": -20, "crank": -5} and not app.keys and app.load_trim() == app.trim
    stopped(app, "MOVING")
    app.tick()
    assert not [s for s in app.link.sent if s[0] == "trim"]
    stopped(app)
    app.tick()
    assert ("trim", -5, -20) in app.link.sent


def test_trim_stays_inside_and_a_bad_file_means_none(app):
    down(app, *["period"] * 50, *["quoteright"] * 50)
    assert app.trim == {"shaft": 150, "crank": 100}
    for rubbish in ("", "{", "[]", '{"crank": 999, "shaft": 0}', '{"crank": 1.5, "shaft": 0}', '{"crank": 1}'):
        K.TRIM_FILE.write_text(rubbish)
        assert app.load_trim() == {"crank": 0, "shaft": 0}


def test_stop_cancels_neutral(app):
    down(app, "n", "space")
    stopped(app)
    app.tick()
    assert ("text", "n") not in app.link.sent


def test_h_does_nothing_any_more(app):
    n = len(app.link.sent)
    down(app, "h")
    assert len(app.link.sent) == n


def test_start_sends_the_four_commands_in_order(app, root, monkeypatch):
    planned = []
    monkeypatch.setattr(root, "after", lambda ms, *what: planned.append((ms, what)) or len(planned))
    app.start()
    assert [w[1] for ms, w in planned if len(w) > 1] == ["clear", "dryrun off", "on", "arm"]
    cancelled = []
    monkeypatch.setattr(root, "after_cancel", cancelled.append)
    down(app, "space")
    assert len(cancelled) == len(planned) and not app.jobs            # a stop during START really stops it


def test_no_key_messages_while_on_is_busy(app):
    app.command("on")
    n = len(app.link.sent)
    down(app, "w")
    app.tick()
    assert len(app.link.sent) == n


def test_speed_never_exceeds_what_the_acceleration_can_stop(app):
    app.speed, app.accel = 100, 150
    down(app, "w")
    assert last(app)[1] == pytest.approx((30, 0, 0))


def test_it_never_switches_anything_on(app):
    down(app, "w", "h", "c", "plus", "space", "q")
    app.tick()
    texts = [s[1] for s in app.link.sent if s[0] == "text"]
    assert set(texts) <= {"status", "clear"}


def test_typing_does_not_move(app, monkeypatch):
    monkeypatch.setattr(app, "typing", lambda: True)
    down(app, "w", "h", "c")
    assert not app.keys and ("home",) not in app.link.sent
    down(app, "Escape")                                              # but Esc always stops
    assert app.link.sent[-1] == ("x",)


def test_unplugging(app):
    down(app, "w")
    app.link.incoming = [OSError("unplugged")]
    app.tick()
    assert not app.connected and not app.keys
    n = len(app.link.sent)
    app.tick()
    assert len(app.link.sent) == n


# ---- with the real firmware code, on the real clock

@pytest.fixture
def board(tmp_path_factory):
    link = L.Link(L.Simulator(L.build_simulator(tmp_path_factory.getbasetemp() / "sim")))
    time.sleep(0.8)
    link.received()
    yield link
    link.close()


def run(link, seconds, v=(0, 0, 0)):
    """Keep a key down for some time, the way the program does it. Returns the telemetry and the other lines."""
    tel, other, end = [], [], time.monotonic() + seconds
    while time.monotonic() < end:
        link.jog(v, 150)
        time.sleep(0.05)
        for line in link.received():
            t = L.parse_telemetry(line)
            tel.append(t) if t else other.append(line)
    return tel, other


def go_home(link):
    run(link, 0.3)
    link.home()
    tel, _ = run(link, 6)
    assert tel[-1]["state"] == "STOPPED" and tel[-1]["foot"] == pytest.approx((57.4, 0, -86.9), abs=0.3)
    assert "HOMING" in [t["state"] for t in tel]


def test_real_home_move_release_and_dry_run(board):
    go_home(board)
    tel, _ = run(board, 1.0, (10, 0, 0))
    assert tel[-1]["state"] == "MOVING" and tel[-1]["foot"][0] > 63
    run(board, 0.4)
    a, _ = run(board, 0.4)
    assert {t["state"] for t in a} == {"STOPPED"} and len({t["foot"] for t in a}) == 1
    tel, _ = run(board, 1.0, (0, 7, 7))
    assert tel[-1]["foot"][1] > 4 and tel[-1]["foot"][2] > -83
    assert all(t["mode"] == "DRY" for t in tel)


def test_real_silence_brakes_then_faults(board):
    go_home(board)
    run(board, 0.6, (10, 0, 0))
    time.sleep(1.5)                                                  # the PC hangs, with a key down
    lines = board.received()
    assert any("COMM_TIMEOUT" in str(line) for line in lines)
    tel, _ = run(board, 0.4, (10, 0, 0))
    assert tel[-1]["state"] == "COMM_TIMEOUT"
    board.text("clear")
    tel, _ = run(board, 0.5, (10, 0, 0))
    assert tel[-1]["state"] == "STOPPED"                             # the key has to be released first
    run(board, 0.2)
    tel, _ = run(board, 0.5, (10, 0, 0))
    assert tel[-1]["state"] == "MOVING"


def test_real_emergency_stop(board):
    go_home(board)
    run(board, 0.5, (10, 0, 0))
    board.emergency_stop()
    tel, other = run(board, 0.5, (10, 0, 0))
    assert tel[-1]["state"] == "EMERGENCY_STOP" and any("all PWM outputs OFF" in line for line in other)
    assert len({t["foot"] for t in tel}) == 1


def test_real_limit_stops_without_a_jump(board):
    go_home(board)
    tel, _ = run(board, 12, (20, 0, 0))                              # far outward, until it can't go any further
    assert tel[-1]["state"] == "STOPPED" and tel[-1]["note"] != "OK"
    assert all(abs(p - q) <= 40 for a, b in zip(tel, tel[1:]) for p, q in zip(a["pwm"], b["pwm"]))
    run(board, 0.2)
    tel2, _ = run(board, 1, (-10, 0, 0))                             # and it can come back
    assert tel2[-1]["foot"][0] < tel[-1]["foot"][0] - 4


def test_console_still_works(board):
    board.text("ping")
    board.text("s")
    _, other = run(board, 0.4)
    assert any("PONG" in line for line in other) and any(line.startswith("OFF ") for line in other)


def test_real_trim_reaches_the_firmware(board):
    run(board, 0.3)
    board.trim(-40, -100)
    tel, other = run(board, 0.4)
    assert any("ok TRIM: crank -4.0 deg, knee shaft -10.0 mm" in line for line in other)
