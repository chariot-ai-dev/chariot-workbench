"""The search for a manoeuvre, on made ground."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_rider import CHAIR, PLANT  # noqa: E402
import manoeuvre  # noqa: E402
import copy  # noqa: E402

LIB, N, CELL = manoeuvre.library(), 90, 0.1
LINE = [(0.5 * k, 0.0) for k in range(-2, 9)]


def cells(thing=lambda x, y: False, plant=lambda x, y: False, edge=lambda x, y: False):
    a = np.arange(N) * CELL - 4.5 + CELL / 2
    return (-4.5, -4.5, CELL, *(np.array([[bool(f(x, y)) for y in a] for x in a]) for f in (thing, plant, edge)))


def find(start=(0.0, 0.0, 0.0), **what):
    return manoeuvre.search(cells(**what), start, LINE, CHAIR, LIB)


def across(room, x0=1.5):
    """A wall across the way with a gap of ROOM m on the line."""
    return lambda x, y: x0 < x < x0 + 0.3 and abs(y) > room / 2


class Search(unittest.TestCase):
    def test_free_ground_is_one_leg_ahead(self):
        self.assertEqual([k for k, _ in find().legs], [1])

    def test_it_drives_as_a_car(self):
        for start in ((0.0, 0.0, 2.6), (0.0, 0.5, -1.5)):
            for kind, way in find(start).legs:
                self.assertIn(kind, (1, -1))
                for a, b in zip(way, way[1:]):
                    self.assertLessEqual(abs(math.remainder(b[2] - a[2], 2 * math.pi)), math.dist(a[:2], b[:2]) / manoeuvre.RADIUS * 1.02)

    def test_a_gap_is_taken_only_with_room_and_a_kerb_keeps_more_than_a_leaf(self):
        w = 2 * CHAIR.half
        self.assertIsNotNone(find(thing=across(w + 0.16)))
        self.assertIsNone(find(thing=across(w - 0.04)))
        self.assertIsNone(find(edge=across(w + 0.16)))         # 8 cm to a kerb
        p = find(plant=across(w - 0.04))
        self.assertTrue(p.leaves)
        self.assertIsNone(find(plant=across(w - 0.24)))        # 12 cm into the leaves

    def test_the_corner_of_a_thing_is_not_missed_between_the_points_of_the_outline(self):
        p = find(thing=lambda x, y: 1.0 < x < 1.1 and 0.3 < y < 0.4)
        for _, way in p.legs:
            for x, y, h in way:
                u, v = (1.05 - x) * math.cos(h) + (0.35 - y) * math.sin(h), -(1.05 - x) * math.sin(h) + (0.35 - y) * math.cos(h)
                self.assertFalse(-CHAIR.rear < u < CHAIR.front and abs(v) < CHAIR.half)

    def test_it_is_driven_as_planned(self):
        p = find((0.0, 0.0, 2.6))
        t, c, v0, w0 = manoeuvre.Tracker(p), copy.copy(PLANT), 0.0, 0.0
        c.x, c.y, c.yaw = 0.0, 0.0, 2.6
        c.vl = c.vr = c.v = c.w = 0.0
        for _ in range(2000):
            v, w, done = t.step((c.x, c.y, c.yaw), c.v)
            if done:
                break
            v0 = v if abs(v) <= abs(v0) and v * v0 >= 0 else v0 + max(-0.03, min(0.03, v - (v0 if v * v0 >= 0 else 0.0)))
            w0 += max(-CHAIR.turn_accel * 0.05, min(CHAIR.turn_accel * 0.05, w - w0))
            c.step_vw(v0, w0, 0.05)
        self.assertTrue(done)
        self.assertLess(math.dist((c.x, c.y), p.legs[-1][1][-1][:2]), 0.04)


if __name__ == "__main__":
    unittest.main()
