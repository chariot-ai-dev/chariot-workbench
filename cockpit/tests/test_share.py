"""The shared way on made pavements with made people, who give way or do not. No simulator. Run as a program it prints how each meeting went."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from share import Share  # noqa: E402

HALF, FRONT, REAR, DT = 0.32, 0.848, 0.159, 0.1
NOISE, SEED = 0.05, 1                  # m: how badly the places of the others are measured


class Person:
    """Walks from AT with V; GIVES: steps aside, away from the chair, when it is near ahead; ON: goes on this way whatever comes."""

    def __init__(self, at, v, gives=False, stops=None, wait=0.0):
        self.p, self.v, self.gives, self.stops, self.t, self.now, self.wait = np.array(at, float), np.array(v, float), gives, stops, 0.0, np.array(v, float), wait
        self.aside = 0.0

    def step(self, chair, width):
        self.t += DT
        v = self.v.copy() if self.t >= self.wait else np.zeros(2)
        if self.stops and self.t > self.stops[0] and self.t < self.stops[1]:
            v[:] = 0
        fast = np.hypot(*v)
        if self.gives and fast > 0:
            u, w = v / fast, chair.p - self.p
            ahead, side = u @ w, u[0] * w[1] - u[1] * w[0]     # side: the chair is to their left
            if 0 < ahead < 4.5 and abs(side) < 1.1 and abs(self.p[1]) < width / 2 - 0.3:
                v = v + np.array([-u[1], u[0]]) * (-0.5 if side >= 0 else 0.5)
        w = chair.p - self.p
        if fast > 0 and np.hypot(*w) < 1.35 and v @ w > 0.75 * fast * np.hypot(*w):      # right before it anybody looks up, stops, and goes round
            u = v / fast
            v = np.array([-u[1], u[0]]) * (-0.4 if u[0] * w[1] - u[1] * w[0] >= 0 else 0.4)
        self.now += 0.4 * (v - self.now)
        self.p += self.now * DT


class Chair:
    def __init__(self, x, y, h, wish=1.0):
        self.p, self.h, self.v, self.w, self.wish, self.share = np.array([x, y], float), h, 0.8, 0.0, wish, Share(HALF, FRONT, REAR)

    def step(self, line, field, movers):
        way, pace, who = self.share.plan(line, *self.p, self.h, self.v, self.wish, field, movers, DT)
        self.v += max(-0.9 * DT, min(0.6 * DT, pace - self.v))
        s = np.r_[0, np.cumsum([math.dist(a, b) for a, b in zip(way, way[1:])])]
        look = 0.7
        at = [np.interp(look, s, [q[i] for q in way]) for i in (0, 1)]
        off = (math.atan2(at[1] - self.p[1], at[0] - self.p[0]) - self.h + math.pi) % (2 * math.pi) - math.pi
        w = max(-0.8, min(0.8, 2.0 * off)) if self.v > 0.02 else 0.0
        self.w += max(-0.15, min(0.15, w - self.w))
        self.h += self.w * DT
        self.p = self.p + self.v * DT * np.array([math.cos(self.h), math.sin(self.h)])
        self.who = who


def street(width, things=()):
    """The room on a pavement along x, WIDTH m wide, with round THINGS (x, y, r) on it."""
    def field(x, y):
        out = width / 2 - np.abs(y)
        for a, b, r in things:
            out = np.minimum(out, np.hypot(x - a, y - b) - r)
        return out
    return field


def meet(width, people, seconds=16.0, things=(), other=None, wish=1.0):
    """→ (m gone, the least m between the bodies while it drives, s it stood, its places, the belief at the end)"""
    rng = np.random.default_rng(SEED)
    c, field, out, least, stood, seen = Chair(0.0, 0.0, 0.0, wish), street(width, things), [], math.inf, 0.0, {}
    for k in range(round(seconds / DT)):
        movers = [(*q.p, *q.now, 0.25) for q in people]
        if other:
            movers.append((*other.p, other.v * math.cos(other.h), other.v * math.sin(other.h), HALF, True))
        me = (*c.p, c.v * math.cos(c.h), c.v * math.sin(c.h), HALF, True)
        near = [(*(np.array(m[:2]) + rng.normal(0, NOISE, 2)), *m[2:]) for m in movers]
        c.step([(x, 0.0) for x in np.arange(c.p[0] - 0.5, c.p[0] + 10)], field, near)
        if other:
            other.step([(x, 0.0) for x in np.arange(other.p[0] + 0.5, other.p[0] - 10, -1)], field, [me])
        for q in people:
            q.step(c, width)
        for x, y, _, _, half, *_ in movers:
            w = np.array([x, y]) - c.p
            a, b = w[0] * math.cos(c.h) + w[1] * math.sin(c.h), -w[0] * math.sin(c.h) + w[1] * math.cos(c.h)
            r = 0.45 if other else 0.0
            if c.v > 0.05:
                least = min(least, math.hypot(max(0, abs(a) - 0.5 - r), max(0, abs(b) - HALF)) - half)
        stood += DT * (c.v < 0.05)
        out.append((*c.p, c.v, float(field(*c.p)) - HALF))
        for q in c.share.people:
            seen[id(q)] = q.gives
    return c.p[0], least, stood, out, list(seen.values())


MEETINGS = {
    "nobody": lambda: meet(2.0, []),
    "gives way, 2.0 m": lambda: meet(2.0, [Person((9, 0.0), (-1.2, 0), True)]),
    "gives way, 1.6 m": lambda: meet(1.6, [Person((9, 0.0), (-1.2, 0), True)]),
    "looks at the phone, 2.6 m": lambda: meet(2.6, [Person((9, 0.0), (-1.2, 0))]),
    "looks at the phone, 1.6 m": lambda: meet(1.6, [Person((9, 0.0), (-1.2, 0))]),
    "crosses": lambda: meet(3.0, [Person((5, -4.0), (0, 1.2))]),
    "crosses later": lambda: meet(3.0, [Person((6, -3.0), (0, 1.0), wait=2.0)]),
    "stands, 2.6 m": lambda: meet(2.6, [Person((6, 0.2), (0, 0))]),
    "stands in the way, 1.4 m": lambda: meet(1.4, [Person((6, 0.0), (0, 0))]),
    "slower, same way, 2.6 m": lambda: meet(2.6, [Person((3, 0.0), (0.5, 0))], 20.0),
    "two side by side, one gives": lambda: meet(3.0, [Person((9, 0.4), (-1.2, 0)), Person((9, -0.4), (-1.2, 0), True)]),
    "five on a busy one": lambda: meet(3.2, [Person((8, 0.5), (-1.2, 0), True), Person((11, -0.6), (-1.0, 0)), Person((15, 0.2), (-1.3, 0), True),
                                            Person((4, -0.9), (0.6, 0)), Person((19, 0.8), (-1.2, 0))], 20.0),
    "another chair, 2.2 m": lambda: meet(2.2, [], other=Chair(10.0, 0.0, math.pi)),
    "a post and a bush": lambda: meet(2.4, [], things=((6, 0.0, 0.1), (11, -1.2, 0.8))),
}


class Meetings(unittest.TestCase):
    def test_who_gives_way_is_passed_without_a_stop(self):
        for name in ("gives way, 2.0 m", "gives way, 1.6 m", "crosses", "another chair, 2.2 m"):
            with self.subTest(name):
                gone, least, stood, *_ = MEETINGS[name]()
                self.assertGreater(gone, 10.5)
                self.assertGreater(least, 0.25)
                self.assertLess(stood, 0.5)

    def test_one_who_does_not_is_gone_round_where_there_is_room(self):
        for name in ("looks at the phone, 2.6 m", "stands, 2.6 m", "slower, same way, 2.6 m", "five on a busy one"):
            with self.subTest(name):
                gone, least, stood, *_ = MEETINGS[name]()
                self.assertGreater(gone, 10.5)
                self.assertGreater(least, 0.25)
                self.assertLess(stood, 1.0)

    def test_where_there_is_none_it_waits_with_some_distance(self):
        gone, least, stood, *_ = MEETINGS["stands in the way, 1.4 m"]()
        self.assertGreater(stood, 5.0)
        self.assertGreater(least, 0.5)
        self.assertLess(least, 2.0)

    def test_it_plans_from_far_beside_the_line_too(self):
        """Beside it by more than the map was wide, and turning away from it: it crashed."""
        for y in (-2.5, -1.6, -1.4, -1.2, 1.2, 1.4, 1.6, 2.5):
            for h in (-0.9, -0.5, 0.0, 0.5, 0.9):
                for v in (0.0, 0.5, 1.0):
                    for people in ([], [(3.0, y, -1.2, 0.0, 0.22)]):
                        way = Share(HALF, FRONT, REAR).plan([(i, 0) for i in range(-1, 13)], 0.0, y, h, v, 1.0, street(9.0), people, 0.25)[0]
                        self.assertAlmostEqual(way[0][1], y, delta=0.06)
                        if not people:                         # round a person it may first go farther out
                            self.assertLess(abs(way[-1][1]), 0.4 * abs(y))

    def test_it_learns_who_gives_way(self):
        self.assertGreater(MEETINGS["gives way, 2.0 m"]()[4][0], 0.62)      # over the guess it starts with (0.6), with noisy places
        self.assertLess(MEETINGS["looks at the phone, 2.6 m"]()[4][0], 0.4)

    def test_the_map_alone_leads_round_a_post_and_a_bush(self):
        gone, _, stood, out, _ = MEETINGS["a post and a bush"]()
        self.assertGreater(gone, 14.0)
        self.assertGreater(min(q[3] for q in out), 0.12)


if __name__ == "__main__":
    if sys.argv[1:] == ["show"]:
        import time
        for name, f in MEETINGS.items():
            t = time.perf_counter()
            gone, least, stood, out, gives = f()
            print("%-30s gone %5.1f m  nearest %5.2f m  stood %4.1f s  slowest %.2f  aside %+.2f..%+.2f  edge %.2f  gives %s  %.1f ms" % (
                name, gone, least, stood, min(q[2] for q in out[5:]), min(q[1] for q in out), max(q[1] for q in out), min(q[3] for q in out),
                " ".join("%.2f" % g for g in gives), 1000 * (time.perf_counter() - t) / len(out)))
    else:
        unittest.main()
