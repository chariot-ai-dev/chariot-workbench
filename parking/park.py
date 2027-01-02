#!/usr/bin/env python3
"""park.py: an experiment. Which way of parking fits into which place, for our chair (1.01 m x 0.64 m, two driven rear wheels)?

  park.py [table | noise | car | all]

Places: a BAY (1.15 m deep) at a corridor, nose first or back first, and a GAP along the corridor's wall, sideways. Ways to get there:
  direct     the shortest way of Reeds and Shepp that touches nothing
  car        beside the place first, then sideways by the Lie bracket, as a car's four arcs (radius R, angle a): 4 R (1 - cos a) aside, 0 ahead
  forward    a search (cockpit/manoeuvre.py) from the chair to the place, with `direct` tried from the poses it meets
  backward   the same from the place out to the chair, and driven the other way round
  spot       backward, for a chair that may also turn on the spot: to compare
All but the last as a car (Ackermann), RADIUS at least.
Each is checked with the whole outline, and driven by the chair's own motion."""
import copy
import math
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.ndimage import distance_transform_edt

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "cockpit"), str(HERE.parent / "cockpit" / "tests")]
import manoeuvre  # noqa: E402
from test_rider import CHAIR, PLANT  # noqa: E402

LIB, FINE = manoeuvre.library(), 0.025
SPARES = (0.10, 0.07, 0.05, 0.03)      # m to every thing, the first that has a way
DEEP, CORRIDOR, NEAR = 1.15, 1.5, 0.08                         # m; NEAR: from the place's end to the chair
RADIUS = manoeuvre.RADIUS


def maps(thing, x0=-4.0, y0=-2.0, nx=8.0, ny=5.0):
    """For manoeuvre.ask: THING(x, y) → bool for arrays."""
    x, y = np.meshgrid(x0 + (np.arange(round(nx / FINE)) + 0.5) * FINE, y0 + (np.arange(round(ny / FINE)) + 0.5) * FINE, indexing="ij")
    g = thing(x, y)
    far = (distance_transform_edt(~g) - distance_transform_edt(g) + np.where(g, 0.5, -0.5)) * FINE
    nothing = np.full_like(far, 9.0)
    return x0, y0, FINE, np.ascontiguousarray(np.stack([nothing, far, nothing]), np.float32)


def bay(width):
    return maps(lambda x, y: (y > CORRIDOR) | (y < -DEEP) | (y < 0) & (abs(x) > width / 2))


def gap(length, deep=0.85):
    return maps(lambda x, y: (y > CORRIDOR) | (y < -deep) | (y < 0) & (abs(x) > length / 2))


BACK = (0.0, -DEEP + NEAR + CHAIR.rear, math.pi / 2)           # looks out of the bay
NOSE = (0.0, -DEEP + NEAR + CHAIR.front, -math.pi / 2)
SIDE = (-CHAIR.centre, -0.375, 0.0)
START = (-2.2, 0.75, 0.0)


def room(world, poses):
    """The least room of the outline over POSES."""
    x0, y0, fine, m = world
    rim, p = manoeuvre.outline(CHAIR), np.array(poses)
    c, s = np.cos(p[:, 2:]), np.sin(p[:, 2:])
    i = ((p[:, :1] + rim[:, 0] * c - rim[:, 1] * s - x0) / fine).astype(int)
    j = ((p[:, 1:2] + rim[:, 0] * s + rim[:, 1] * c - y0) / fine).astype(int)
    return float(m[1][np.clip(i, 0, m.shape[1] - 1), np.clip(j, 0, m.shape[2] - 1)].min())


def leg(kind, start, ds, dh):
    """A piece of a plan: DS m along, DH rad about, as an arc. Small steps."""
    n = max(1, math.ceil(max(abs(ds) / 0.05, abs(dh) / math.radians(3))))
    out, (x, y, h) = [start], start
    for _ in range(n):
        x, y, h = x + ds / n * math.cos(h + dh / n / 2), y + ds / n * math.sin(h + dh / n / 2), h + dh / n
        out.append((x, y, h))
    return kind, out


def chain(start, moves):
    legs = []
    for kind, ds, dh in moves:
        if abs(ds) > 1e-9 or abs(dh) > 1e-9:
            legs.append(leg(kind, start, ds, dh))
            start = legs[-1][1][-1]
    return legs


def arcs(shift, n, r, first):
    """The Lie bracket of a car: N cycles of four arcs of the radius R, SHIFT m to the left in all. FIRST 1: forward left, forward right, back left, back right;
    -1: back first, as one parks beside a kerb: the nose stays out until the last."""
    c = 1 - abs(shift) / n / (4 * r)
    if c < 0.3:
        return None
    a, f = math.acos(c), first
    t = math.copysign(1.0, shift) * f
    return [(f, f * r * a, t * a), (f, f * r * a, -t * a), (-f, -f * r * a, -t * a), (-f, -f * r * a, t * a)] * n


def sideways(world, goal, way):
    """First straight to beside the GOAL, then WAY(shift, n, ·, first): the one with the most room, and of these the fewest cycles."""
    best = None
    for off, first in [(o * f, f) for f in (-1, 1) for o in (0.0, -0.1, -0.2, -0.3, -0.4)]:                    # where along the corridor it begins: the bracket needs room ahead
        beside = (goal[0] + off, 0.55, goal[2])
        up = manoeuvre.ask(world, START, CHAIR, LIB, goal=beside, rooms=[(0.1, 0.05, 0.1)], most=1).legs
        for n in range(1, 13):
            for p in (RADIUS, 0.7, 1.0, 1.5):
                moves = way(goal[1] - beside[1], n, p, first)
                if not moves:
                    continue
                legs = up + chain(beside, moves)
                if off:
                    legs += chain(legs[-1][1][-1], [(1 if off < 0 else -1, -off, 0.0)])
                r = room(world, [q for _, l in legs for q in l])
                spare = next((s for s in SPARES if r >= s), None)
                if spare and (best is None or (spare, -n) > best[0]):
                    best = (spare, -n), legs
    return best and manoeuvre.Plan(best[1], None, False, 0.05)


def find(how, world, goal):
    """→ (Plan or None, s it took)"""
    t = time.perf_counter()
    if how == "car":
        p = sideways(world, goal, arcs) if goal is SIDE else None
    else:
        p = manoeuvre.ask(world, START, CHAIR, LIB, goal=goal, away=how in ("backward", "spot"), back=1.5, rooms=[(0.1, s, 0.1) for s in SPARES], radius=0.0 if how == "spot" else RADIUS,
                          most={"direct": 1, "forward": 60000}.get(how, 200000), steps=manoeuvre.STEPS[:1] if how == "direct" else None)
    return p, time.perf_counter() - t


def drive(plan, world, goal, noise=0.0, seed=0, keep=None):
    """Drives it as the cockpit does. NOISE m (and as many rad / 0.5 m): how far its own place is off, slowly wandering. → (s, least room, m and degrees off the
    goal at the end, turns of direction)"""
    rng, c = np.random.default_rng(seed), copy.copy(PLANT)
    c.x, c.y, c.yaw = plan.legs[0][1][0]
    c.vl = c.vr = c.v = c.w = 0.0
    t, v0, w0, e, been = manoeuvre.Tracker(plan, True), 0.0, 0.0, np.zeros(3), []
    for k in range(8000):
        e = e * 0.95 + rng.normal(size=3) * noise * math.sqrt(1 - 0.95 ** 2) * (1, 1, 1)
        v, w, done = t.step((c.x + e[0], c.y + e[1], c.yaw + e[2]), c.v)
        if done:
            break
        v0 = v if abs(v) <= abs(v0) and v * v0 >= 0 else v0 + max(-0.03, min(0.03, v - (v0 if v * v0 >= 0 else 0.0)))
        w0 += max(-CHAIR.turn_accel * 0.05, min(CHAIR.turn_accel * 0.05, w - w0))
        c.step_vw(v0, w0, 0.05)
        been.append((c.x, c.y, c.yaw))
    if keep is not None:
        keep += been
    way = [q for q, _ in plan.legs if q]
    return k * 0.05, room(world, been), math.dist((c.x, c.y), goal[:2]), abs(math.degrees(math.remainder(c.yaw - goal[2], 2 * math.pi))), sum(a != b for a, b in zip(way, way[1:]))


CASES = [("bay, nose first", bay, NOSE, (0.75, 0.90, 1.10)), ("bay, back first", bay, BACK, (0.75, 0.90, 1.10)), ("gap, sideways", gap, SIDE, (1.10, 1.15, 1.20, 1.30, 1.40, 1.60, 1.80))]


def one(job):
    name, world, goal, size, how = job
    w = world(size)
    p, took = find(how, w, goal)
    return (name, size, how, p, took) + ((drive(p, w, goal),) if p else (None,))


def table():
    jobs = [(n, w, g, s, h) for n, w, g, sizes in CASES for s in sizes for h in ("direct", "car", "forward", "backward", "spot") if h != "car" or g is SIDE]
    with ThreadPoolExecutor(3) as pool:
        for (name, size, how, p, took, d), (_, world, *_) in zip(pool.map(one, jobs), jobs):
            print("%-16s %.2f m  %-9s" % (name, size, how), "no way (%.1f s)" % took if not p else
                  "room %.2f m, %2d legs, found in %4.1f s, driven in %3.0f s, %d changes ahead/back; really %.3f m, ends %.3f m %.1f deg off" % (
                      room(world(size), [q for _, l in p.legs for q in l]), len(p.legs), took, d[0], d[4], d[1], d[2], d[3]))


def noise():
    for name, world, goal, size in (("bay, nose first", bay, NOSE, 0.90), ("bay, back first", bay, BACK, 0.90), ("gap, sideways", gap, SIDE, 1.40)):
        w = world(size)
        p, _ = find("backward", w, goal)
        for n in (0.0, 0.01, 0.02, 0.03):
            r = [drive(p, w, goal, n, s) for s in range(10)]
            print("%-16s %.2f m, own place off by %.2f m: touches %d of 10, ends %.3f m off at most" % (name, size, n, sum(q[1] <= 0 for q in r), max(q[2] for q in r)))


def car():
    """The same with a car's measures, all of them divided by 4.5 so that the steps fit: 4.5 m x 1.8 m, its rear 0.9 m behind the axle, bends of 5 m."""
    k, body = 4.5, SimpleNamespace(front=0.8, rear=0.2, half=0.2, centre=0.3)
    for name, width, deep, goal in [("gap %.1f m, sideways" % g, g / k, 2.2 / k, (-body.centre, -0.245, 0.0)) for g in (5.5, 6.0, 6.5)] + \
            [("bay %.1f m, %s first" % (b, n), b / k, 5.0 / k, (0.0, -5.0 / k + 0.06 + r, h)) for b in (2.3, 2.5) for n, r, h in (("back", body.rear, math.pi / 2), ("nose", body.front, -math.pi / 2))]:
        w = maps(lambda x, y: (y > 6.0 / k) | (y < -deep) | (y < 0) & (abs(x) > width / 2))
        t = time.perf_counter()
        p = manoeuvre.ask(w, (-2.0, 0.5, 0.0), body, LIB, goal=goal, away=True, back=1.5, rooms=[(0.1, s / k, 0.1) for s in (0.3, 0.2, 0.15)], radius=5.0 / k, most=200000)
        ways = [q for q, _ in p.legs] if p else []
        print("a car, lane 6 m, %-22s" % name, "no way" if not p else "room %.2f m kept, %d changes of direction" % (p.room[1] * k, sum(a != b for a, b in zip(ways, ways[1:]))), "(found in %.1f s)" % (time.perf_counter() - t))


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "all"
    if what in ("table", "all"):
        table()
    if what in ("noise", "all"):
        noise()
    if what in ("car", "all"):
        car()
