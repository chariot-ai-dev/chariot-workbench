"""signals: the chair's lamps and sounds in simulation. The rules are the chair's own (chariot-vehicle, signals/), compiled as they are; here is only what they are
asked, read off the rider (rider.py). Nothing waits for them, and the chair drives the same without.

  s = Signals(library()); s.step(t, rider, state, horn=…, light=…, dark=…) → State          one step, with the rider's last State

The way it is about to take is the DRIVE source's: a chosen fork, a swing round a person, a manoeuvre, a parking place. The stick, by hand, is the PERSON's."""
import ctypes as C
import hashlib
import math
import os
import subprocess
import tempfile
from pathlib import Path

NONE, LEFT, RIGHT = 0, 1, 2
SOUNDS = ("none", "chime", "horn", "back")
LIGHTS = ("auto", "off", "on")
PERSON, DRIVE = 1, 2
VALID = 500                            # ms a request counts: some steps may be late, a dead simulator leaves no blinker on
STICK = (0.4, 0.25, 0.3)               # of a full push to the side: on from here, off below; s it must be held
PATH = (0.45, 0.25, 0.3)               # m to the side of straight on where the way leads: on, off; s it must last. What goes round a pebble is less
SOON, LEAST = 2.0, 1.2                 # s ahead on the way; m, when it stands or is slow
FORK = 6.0                             # m before a chosen fork
PLACE = (0.3, 0.15, 0.0)               # m to the side of a parking place
LOST = ("no word from the joystick", "the picture is old")      # it stopped for a fault, not for a wish


class Request(C.Structure):
    _fields_ = [("ts_ms", C.c_uint64)] + [(n, C.c_int32) for n in ("source", "turn", "waits", "fault", "dark", "reverses", "light")] + [("horn_seq", C.c_uint32), ("valid_ms", C.c_uint32)]


class Motion(C.Structure):
    _fields_ = [("ts_ms", C.c_uint64), ("v", C.c_double), ("x", C.c_double), ("y", C.c_double), ("armed", C.c_int32), ("link_ok", C.c_int32)]


class State(C.Structure):
    _fields_ = [("ts_ms", C.c_uint64), ("seq", C.c_uint32)] + [(n, C.c_int32) for n in ("left", "right", "stop", "tail", "back", "sound")] \
        + [(n, C.c_uint32) for n in ("sound_seq", "period_ms", "on_ms", "phase_ms")] + [("why", C.c_char * 48)]

    def words(self):
        """For the page."""
        out = {n: bool(getattr(self, n)) for n in ("left", "right", "stop", "tail", "back")}
        return out | {n: getattr(self, n) for n in ("sound_seq", "period_ms", "on_ms", "phase_ms")} | {"sound": SOUNDS[self.sound], "why": self.why.decode(errors="replace")}


def source():
    return Path(os.environ.get("SIGNALS") or Path(__file__).resolve().parents[2] / "chariot-vehicle" / "signals").resolve()


def library(folder=None):
    """The compiled rules; where there are none, they are made in FOLDER (g++)."""
    src = source()
    files = [src / n for n in ("signals.hh", "signals_c.h", "signals_c.cc")]
    out = Path(folder or os.environ.get("MANOEUVRE_OUT") or tempfile.gettempdir()) / ("libsignals-%s.so" % hashlib.sha256(b"".join(f.read_bytes() for f in files)).hexdigest()[:12])
    if not out.exists():
        part = out.with_suffix(".%d" % os.getpid())
        subprocess.run(["g++", "-std=c++20", "-O2", "-fPIC", "-shared", "-I", str(src.parent), str(files[-1]), "-o", str(part)], check=True)
        part.replace(out)
    lib = C.CDLL(str(out))
    p, ms = C.c_void_p, C.c_uint64
    for name, args, back in (("sig_new", [], p), ("sig_free", [p], None), ("sig_set", [p, C.c_char_p, C.c_double], C.c_int), ("sig_request_in", [p, C.POINTER(Request), ms], None),
                             ("sig_motion_in", [p, C.POINTER(Motion)], None), ("sig_tick", [p, ms, C.POINTER(State)], C.c_int)):
        f = getattr(lib, name)
        f.argtypes, f.restype = args, back
    return lib


class Side:
    """Left, right or none of a number that is + to the left: on from ON when it has lasted for HELD s, off below OFF. Between them it stays as it was."""

    def __init__(self, on, off, held):
        self.on, self.off, self.held = on, off, held
        self.now, self.new, self.since = NONE, NONE, 0.0

    def step(self, t, value):
        side = NONE if value is None or abs(value) < self.off else LEFT if value > 0 else RIGHT
        if side != self.now:
            self.now = NONE
        if side == NONE or abs(value) < self.on:
            self.new = NONE
        elif side != self.new:
            self.new, self.since = side, t
        if self.new != NONE and t - self.since >= self.held - 1e-6:
            self.now = self.new
        return self.now


class Signals:
    def __init__(self, lib, **parameters):
        """PARAMETERS: of signals.hh, by their names."""
        self.lib, self.me = lib, lib.sig_new()
        for name, value in parameters.items():
            if not lib.sig_set(self.me, name.encode(), value):
                raise ValueError("signals: no parameter %s, or not %s" % (name, value))
        self.stick, self.path, self.place = Side(*STICK), Side(*PATH), Side(*PLACE)
        self.state = State()

    def __del__(self):
        if getattr(self, "me", None):
            self.lib.sig_free(self.me)
            self.me = None

    def step(self, t, rider, state, horn=0, light="auto", dark=False, fault=False):
        """T: s, a clock that only goes on. STATE: the rider's. HORN: how often a person has pressed it. LIGHT: one of LIGHTS. → State"""
        now, send, p = 1000 + round(1000 * t), self.lib.sig_request_in, rider.plant          # 0 would be "never"
        by_hand = rider.joy.mode == "manual"
        mine = self.stick.step(t, -rider.joy.command[1] if by_hand else None)
        send(self.me, Request(now, PERSON, turn=mine, light=LIGHTS.index(light), horn_seq=horn, valid_ms=VALID), now)
        send(self.me, Request(now, DRIVE, turn=self._way(t, rider, state), waits=bool(rider.waits), fault=bool(fault or rider.why in LOST), dark=bool(dark),
                              reverses=self._reverses(rider), valid_ms=VALID), now)
        self.lib.sig_motion_in(self.me, Motion(now, p.v, p.x, p.y, not rider.brake, True))
        self.lib.sig_tick(self.me, now, self.state)
        return self.state

    def _reverses(self, rider):
        drive = self._tracker(rider)
        return rider.v < 0 or bool(rider.back) or drive is not None and drive.k < len(drive.legs) and drive.legs[drive.k][0] < 0

    @staticmethod
    def _tracker(rider):
        """The manoeuvre it drives now, into a parking place or through a narrow one."""
        return None if not rider.automatic else rider.parking.tracker if rider.parks else rider.trick.drive if rider.trick else None

    def _way(self, t, rider, state):
        """Where automatic is about to go."""
        (x, y, h), fork, drive = rider.pose, state.fork, self._tracker(rider)
        aside = lambda q: (q[1] - y) * math.cos(h) - (q[0] - x) * math.sin(h)      # noqa: E731
        place = self.place.step(t, aside(rider.parking.goal) if rider.parks and rider.parking.goal else None)
        to = None
        if not rider.automatic or rider.parks or rider.back:
            pass
        elif drive:                                            # its own legs, over the next metre, back or ahead
            at, far = (x, y), 0.0
            for q in [q for k, (_, leg) in enumerate(drive.legs[drive.k:]) for q in (leg[drive.i + 1:] if k == 0 else leg)]:
                far, at = far + math.dist(at, q[:2]), q
                if far >= LEAST:
                    break
            to = aside(at)
        elif getattr(rider, "plan", None) and len(rider.plan[0]) > 1:
            c = rider.chair.centre
            at = rider.swept.ahead(rider.plan[0], x + c * math.cos(h), y + c * math.sin(h), max(LEAST, SOON * rider.plant.v))[0]
            to = aside(at)
        path = self.path.step(t, to)
        if rider.automatic and not rider.parks and fork and fork["in"] <= FORK and rider.joy.choice in fork["ways"]:
            return {"left": LEFT, "right": RIGHT}.get(rider.joy.choice, path)
        return place or path
