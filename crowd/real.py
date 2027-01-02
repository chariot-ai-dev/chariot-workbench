"""real: the whole chair of the cockpit in the hall (cockpit/rider.py): its planner, the words for near things (chariot-intent, world/margin.py), the guard
(world/guard.py), the waiting for a person, and the simulated drive of chairsim. Nothing of it is changed here; the hall only takes the place of cameras and map.

After some seconds of standing the chair gives itself back to its person. Here that person says "go on" a second later, and it is counted (HANDED)."""
import copy
import math
import os
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPOS = HERE.parents[1]
sys.path.insert(0, str(HERE.parent / "cockpit"))
import rider as riding  # noqa: E402
from signals import Signals, library  # noqa: E402
from drivers import MID, NOISE, SEES, along  # noqa: E402
from hall import GOAL, WIDE  # noqa: E402

CHAIR, PLANT = riding.load(Path(os.environ.get("INTENT", REPOS / "chariot-intent")) / "behaviour", os.environ.get("GEOMETRY", REPOS / "chariot" / "config" / "geometry"))
BACKS = riding.BACKS
from world import margin  # noqa: E402
from world.shapes import Shape, body  # noqa: E402

CHIME, CHIME1 = 1, dict(chime_after_ms=1000)            # the sound's number; the parameter of signals.hh that `chime1` changes


# what its caution costs, one part at a time: (m from a person: slow, creep, stop), (m/s slow, creep), s a way must be open before it goes on. ONLY for trying in the
# hall: the chair's own numbers are the first row, and stand in world/margin.py and rider.py; `far` is what they were before 2027-01-01. With `back`, alone or after another (real:back), it also backs up
# for a person who stays (rider.py, BACKS). With `chime` it has its lamps and sounds (cockpit/signals.py) and the hall hears the chime; `chime1`: after 1 s of standing, not 2
TRIES = {"": ((0.30, 0.20, 0.10), (0.5, 0.2), 0.5), ":far": ((0.50, 0.40, 0.20), (0.5, 0.2), 0.5), ":all": ((0.30, 0.20, 0.10), (1.0, 0.5), 0.1)}


class Ground:
    """A flat hall, known everywhere."""
    low, alone, cells, road = [], [], None, False

    def __init__(self, hall):
        self.room = hall.room
        self.shapes = [Shape("object", body(0.0, s * (WIDE / 2 + 0.1), 0.0, 1000.0, 0.2), 0.0, "a wall") for s in (-1, 1)] if hall.walls else []

    def field(self):
        return self.room


class Straight:
    """The way through the hall, in place of the pavement's middle line."""
    at, y = None, 0.0

    def begin(self, x, y, h):
        return None

    def line(self, x, y, choice):
        return [(x - 1.0 + i, self.y) for i in range(14)], None, False, None


class Real:
    def __init__(self, kind, wish):
        kind, _, name = kind.partition(":")
        more = name.split("+")
        riding.BACKS, name = BACKS * ("back" in more), "+".join(q for q in more if q not in ("back", "chime", "chime1"))
        far, pace, riding.CLEAR = TRIES[":" * bool(name) + name]
        margin.TABLE["person"] = far
        riding.PACE.update(close=pace[0], too_close=pace[1], critical=pace[1])
        self.wish, self.way, self.n = wish, Straight(), 0
        self.rider = riding.Rider(CHAIR, copy.copy(PLANT), (2.0, 0.0, 0.0), self.way)
        self.rider.plant.v_fwd = max(self.rider.plant.v_fwd, wish)
        self.streams, self.guarded, self.brakes, self.handed, self.waited, self.stands, self.ground, self.off = along(kind), 0, False, 0, 0, 0, None, None
        self.signals = Signals(library(), **(dict(CHIME1) if "chime1" in more else {})) if "chime" in more or "chime1" in more else None
        self.backed = self.chimes = self.made_room = self.heard = 0

    x = property(lambda s: s.rider.plant.x)
    y = property(lambda s: s.rider.plant.y)
    h = property(lambda s: s.rider.plant.yaw)
    v = property(lambda s: s.rider.plant.v)
    w = property(lambda s: s.rider.plant.w)
    pose = property(lambda s: (s.x, s.y, s.h, s.v))
    plan = property(lambda s: (None, s.rider.v))

    def step(self, hall, dt, g):
        r = self.rider
        if self.n % 5 == 0:                              # as for the others: measured four times a second, each time off by this
            self.off = g.normal(0, NOISE, hall.p.shape)
        self.ground = self.ground or Ground(hall)
        mid = np.array([self.x + MID * math.cos(self.h), self.y + MID * math.sin(self.h)])
        d = hall.near(hall.p - mid)
        see = np.flatnonzero(np.hypot(*d.T) < SEES)
        at, v = d[see] + mid + self.off[see], hall.v[see]
        if self.streams and self.n % 5 == 0:
            self.way.y = self.streams.line(see, at - mid, v, float(mid[1]), mid[0] > 2.0 + GOAL - 2.0, 5 * dt)
        self.n += 1
        movers = [Shape("person", body(p[0], p[1], math.atan2(u[1], u[0]), 0.4, 0.4), 0.0, "a person", (float(u[0]), float(u[1]))) for p, u in zip(at, v)]
        self.stands = self.stands + 1 if r.joy.mode == "standing" else 0
        if self.stands == 1 and self.n > 1:
            self.handed += 1
        if self.n == 1 or self.stands * dt > 1.0:
            r.ask("go_on")
        out = r.step(riding_wish, self.ground, movers, dt)
        if r.joy.mode == "automatic":
            r.joy.pace = min(self.wish, r.joy.fastest)
        self.brakes = bool(r.waits) or out.tone == "stop"
        self.guarded += out.tone != "go"
        self.waited += sum(s[1] == "stops and waits" for s in out.said)
        self.backed += sum(s[1].startswith("backs up") for s in out.said)
        if self.signals:
            s = self.signals.step(r.t, r, out)
            if s.sound_seq != self.heard and s.sound == CHIME:
                self.chimes, self.made_room = self.chimes + 1, self.made_room + hall.chime(self.x, self.y, self.h)
            self.heard = s.sound_seq


class riding_wish:
    forward = right = 0.0
    button, why = False, None
