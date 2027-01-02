"""manoeuvre: a way through a place where the simple plan (share.py) finds none, or into a parking place, as a car does it (Ackermann): it swings out,
and backs up a little. A search over where the chair stands and which way it looks (hybrid A*): from each pose some short moves, each
checked with the whole outline against the map of the ground (manoeuvre.cc). It takes some tenths of a second; the chair stands meanwhile.

  search(cells, start, line, chair, library()) → Plan or None         Tracker(plan).step(pose, dt) → (m/s, rad/s, whether it is done)

CELLS: ground.Truth.cells(): what stands there, and edges and steps, in cells of 0.10 m. LINE [(x, y)]: the way on, behind the narrow place too.
Poses are of the rear axle's middle, x, y, heading. Hidden ground counts as free here: the guard of rider.py stops before it, and by then more of it
is seen, for the next search."""
import ctypes as C
import hashlib
import math
import os
import subprocess
import tempfile
from collections import namedtuple
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

FINER = 4                              # cells of the map of distances to one of the ground: 2.5 cm
ROOMS = ((0.15, 0.10, 0.10), (0.12, 0.06, 0.06), (0.10, 0.03, 0.03), (0.10, 0.03, -0.05))     # m to an edge or step, to a thing, to a plant: the
                                       # first that has a way is taken. Never under 0.10 to an edge: that is "critical" in chariot-intent's margin.
                                       # In the last the tips of leaves give way. Whether the real chair may do that, nobody has decided
STEPS = ((0.10, math.radians(5)), (0.05, math.radians(3)))     # m and rad of one move: the coarse first, and where it has no way the fine
RADIUS = 0.5                           # m, of the rear axle's middle: as a car (Ackermann), for the motors may be too weak to turn it on the spot (owner,
                                       # 2027-01-01). A wheel at 50 degrees, 0.57 m ahead of the axle, makes 0.48: the rest is to steer with
PAST = 2.6                             # m along the line, at least, that it must come on
MOST = 500000                          # poses looked at, then it gives up
PACE, SPIN = 0.2, 0.5                  # m/s; rad/s
EXACT = 0.2                            # m/s where the room is the least
LAG = 0.25                             # s from a wish to the wheels: the bend of the place it will be at by then is asked for
Plan = namedtuple("Plan", "legs room leaves step")  # LEGS [(kind, [(x, y, heading)])], KIND 1 ahead, -1 back, 0 turns on the spot; ROOM: which of ROOMS; LEAVES: it brushes some


def library(folder=None):
    """The compiled search; where there is none, it is made in FOLDER (g++)."""
    here = Path(__file__).resolve().with_name("manoeuvre.cc")
    out = Path(folder or os.environ.get("MANOEUVRE_OUT") or tempfile.gettempdir()) / ("libmanoeuvre-%s.so" % hashlib.sha256(here.read_bytes() + here.with_name("reeds_shepp.h").read_bytes()).hexdigest()[:12])
    if not out.exists():
        part = out.with_suffix(".%d" % os.getpid())
        subprocess.run(["g++", "-std=c++20", "-O3", "-fPIC", "-shared", str(here), "-o", str(part)], check=True)
        part.replace(out)
    lib = C.CDLL(str(out))
    f, d, n = C.c_void_p, C.c_double, C.c_int
    lib.manoeuvre.argtypes, lib.manoeuvre.restype = [f, n, n, d, d, d, f, n, d, d, f, n, f, f, d, d, d, n, f, n, f, n, d, d], n
    return lib


def far_maps(cells):
    """(x0, y0, FINE, m to the nearest edge, thing and plant, for cells of FINE m)"""
    x0, y0, cell, thing, plant, edge = cells
    fine = cell / FINER

    def far(g):
        """m to the border of what stands in G."""
        if not g.any():
            return np.full((g.shape[0] * FINER, g.shape[1] * FINER), 9.0)
        g = np.kron(g, np.ones((FINER, FINER), bool))
        return (distance_transform_edt(~g) - distance_transform_edt(g) + np.where(g, 0.5, -0.5)) * fine
    return x0, y0, fine, np.ascontiguousarray(np.stack([far(g) for g in (edge, thing, plant)]), np.float32)


def outline(chair, apart=0.025):
    """Points round it, APART m: a corner of a bush fits between fewer."""
    corners = [(chair.front, chair.half), (-chair.rear, chair.half), (-chair.rear, -chair.half), (chair.front, -chair.half)]
    return np.concatenate([np.linspace(a, b, math.ceil(math.dist(a, b) / apart), endpoint=False) for a, b in zip(corners, corners[1:] + corners[:1])])


def ask(maps, start, chair, lib, line=None, goal=None, away=False, back=4.0, radius=RADIUS, rooms=None, steps=None, most=None):
    """A Plan along the LINE, or to the GOAL (x, y, heading), or None. RADIUS m: the tightest bend; 0: it also turns on the spot."""
    x0, y0, fine, maps = maps
    rim = outline(chair)
    if goal is not None:
        line = [start[:2], goal[:2]] if math.dist(start[:2], goal[:2]) > 0.2 else [(0.0, 0.0), (1.0, 0.0)]
    line = np.array(line, float)
    line = line[np.r_[True, np.hypot(*np.diff(line, axis=0).T) > 1e-6]]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))]
    m = np.arange(0.0, s[-1], 0.1)
    line = np.stack([np.interp(m, s, line[:, k]) for k in (0, 1)], 1)
    line = np.ascontiguousarray(np.column_stack([line, np.arctan2(*np.gradient(line, axis=0).T[::-1]), m]))
    a, b = (goal, start) if away else (start, goal)            # from A to B
    c, q = math.cos(a[2]), math.sin(a[2])
    i, j = ((a[0] + rim[:, 0] * c - rim[:, 1] * q - x0) / fine).astype(int), ((a[1] + rim[:, 0] * q + rim[:, 1] * c - y0) / fine).astype(int)
    now = maps[:, i, j].min(1) - fine
    a, b = np.array(a, float), None if b is None else np.array(b, float)

    def one(room, step):
        out = np.zeros((2000, 4))
        step = step[0], min(step[1], 0.5 * step[0] / max(radius, 0.01))      # a wide bend turns little in a step: finer, or it ends in the cell it came from
        need = np.array([min(a, b - 1e-3) for a, b in zip(room, now)])       # nearer already: it must not get nearer
        n = lib.manoeuvre(maps.ctypes.data, *maps.shape[1:], x0, y0, fine, rim.ctypes.data, len(rim), 0.025, chair.centre, line.ctypes.data, len(line),
                          a.ctypes.data, need.ctypes.data, PAST, *step, most or MOST, out.ctypes.data, len(out), None if b is None else b.ctypes.data, away, back, radius)
        if n > 1:
            way = [(*map(float, q[:3]), int(q[3])) for q in out[:n]]
            if away:                                           # the last first, and each move the other way
                way = [(*q[:3], 9 if k == 0 else -way[n - k][3]) for k, q in enumerate(way[::-1])]
            legs = []
            for a_, b_ in zip(way, way[1:]):
                if not legs or legs[-1][0] != b_[3]:
                    legs.append((b_[3], [a_[:3]]))
                legs[-1][1].append(b_[:3])
            return Plan(legs, room, bool(need[2] < 0.01), step[0])
        return None
    with ThreadPoolExecutor(len(rooms or ROOMS)) as pool:
        return next((p for step in steps or STEPS for p in pool.map(lambda room: one(room, step), rooms or ROOMS) if p), None)


def put_right(maps, start, goal, chair, lib, rooms=((0.10, 0.05, 0.10), (0.10, 0.03, 0.10))):
    """A Plan from a START some centimetres or degrees beside the GOAL: out of the place a little way, and straight in again. Shorter pieces are lost in
    the error of its own place; only where there is no room for that, the shortest way."""
    x, y, h = goal
    for room in rooms:
        for d in (0.6, -0.6, 0.45, -0.45, 0.3, -0.3, 0.2, -0.2):
            out = x + d * math.cos(h), y + d * math.sin(h), h
            legs = []
            for a, b in ((start, out), (out, goal)):
                p = ask(maps, a, chair, lib, goal=b, rooms=[room], most=1, radius=2 * RADIUS if b is out else RADIUS)
                if not p or len(p.legs) > (2 if b is out else 1):
                    break
                legs += p.legs
            else:
                return Plan(legs, room, False, 0.05)
    return next((p for most in (1, 100000) if (p := ask(maps, start, chair, lib, goal=goal, away=most > 1, back=1.5, rooms=rooms, most=most))), None)


def search(cells, start, line, chair, lib):
    """The way on along the LINE, through a narrow place."""
    return ask(far_maps(cells), start, chair, lib, line)


class Tracker:
    """Drives a Plan leg after leg, and holds to it to some centimetres."""

    def __init__(self, plan, ends=False):
        self.ends = ends                                       # it stands at the end: slowly there. Else it drives on
        self.legs, self.k, self.i = plan.legs, 0, 0
        self.leaves = plan.leaves
        self.hard = (20, 9) if ends else (40, 13)               # 1/m2, 1/m: how hard it steers back. Hard, an error of its own place by 1 cm turns it askew
        self.pace = EXACT if plan.room == ROOMS[-1] else PACE

    def step(self, pose, v):
        """V: m/s now. → (m/s, rad/s, done)"""
        while self.k < len(self.legs):
            kind, p = self.legs[self.k]
            x, y, h = pose
            if kind == 0:
                off = sum(math.remainder(b[2] - a[2], 2 * math.pi) for a, b in zip(p, p[1:]))      # which way round, and how far still
                left = math.remainder(p[-1][2] - h, 2 * math.pi)
                if left * off > 0 and abs(left) > 0.012:
                    return 0.0, math.copysign(min(SPIN, 0.08 + 2.0 * abs(left)), left), False
            else:
                while self.i + 2 < len(p) and self._past(p[self.i + 1], x, y, kind) >= 0.0:
                    self.i += 1
                a, b = p[self.i], p[self.i + 1]
                left = -self._past(b, x, y, kind) + sum(math.dist(q[:2], r[:2]) for q, r in zip(p[self.i + 1:], p[self.i + 2:]))
                if left > 0.012:
                    unit = max(1e-3, math.dist(a[:2], b[:2]))
                    part = max(0.0, min(1.0, 1 + self._past(b, x, y, kind) / unit))
                    turn = math.remainder(b[2] - a[2], 2 * math.pi)
                    then = min(len(p) - 2, self.i + int(part + self.pace * LAG / unit))
                    bend = math.remainder(p[then + 1][2] - p[then][2], 2 * math.pi) / max(1e-3, math.dist(p[then][:2], p[then + 1][:2]))
                    want = a[2] + part * turn
                    rx, ry = a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1])
                    beside = -(x - rx) * math.sin(want) + (y - ry) * math.cos(want)
                    off = math.remainder(h - want, 2 * math.pi)
                    pace = min(self.pace, 0.03 + math.sqrt(0.4 * left)) if self.ends or self.k + 1 < len(self.legs) else self.pace
                    return kind * pace, pace * (bend - kind * self.hard[0] * beside - self.hard[1] * off), False
            if abs(v) > 0.02:
                return 0.0, 0.0, False
            self.k, self.i = self.k + 1, 0
        return 0.0, 0.0, True

    @staticmethod
    def _past(q, x, y, kind):
        return kind * ((x - q[0]) * math.cos(q[2]) + (y - q[1]) * math.sin(q[2]))
