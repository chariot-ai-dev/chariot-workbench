"""Whether SICNav sees the hall as it is and the chair does what it plans. Needs CasADi and the submodule with SICNav; without them it is skipped."""
import importlib.util
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import sicnav_chair as sic  # noqa: E402
from drivers import MID, RADIUS, TURN  # noqa: E402
from hall import BODY, Hall  # noqa: E402

READY = importlib.util.find_spec("casadi") is not None and (sic.SOURCE / "sicnav").is_dir()


def some(*people):
    """A hall with just these in it: (x, y, vx, vy), who walk on as they do."""
    h = Hall("with", 0.0)
    h.n, h.late = len(people), np.zeros(len(people), bool)
    h.p, h.v = np.array([q[:2] for q in people], float), np.array([q[2:] for q in people], float)
    h.want = h.v.copy()
    return h


@unittest.skipUnless(READY, "no CasADi or no SICNav here")
class Seen(unittest.TestCase):
    def plan(self, people, kind="sicnav-n3", y=0.0, h=0.0, v=1.5):
        p = sic.Planner(sic.options(kind), 1.5, True)
        way, pace, _ = p.plan(None, 5.0, y, h, v, 1.5, None, [(*q, BODY) for q in people], 0.25)
        return p, p.policy.all_x_val[-1], pace

    def test_everybody_keeps_their_own_place_and_speed(self):
        people = [(5.0, 3.0, 0.2, 0.0), (8.0, -1.5, 0.0, 1.0), (40.0, 0.0, 1.0, 0.0), (9.0, 0.6, -1.3, 0.1)]
        p, x, _ = self.plan(people)
        self.assertNotIn(2, p.chosen)
        self.assertEqual(len(p.chosen), 3)
        for slot, who in enumerate(p.chosen):
            a = x[6 + 6 * slot:12 + 6 * slot, 0]
            np.testing.assert_allclose(a[:4], people[who], atol=1e-6)
            np.testing.assert_allclose(a[4:], np.array(people[who][:2]) + 2 * np.array(people[who][2:]), atol=1e-6)      # where they want to be in 2 s
            self.assertGreater(float((x[6 + 6 * slot:8 + 6 * slot, 1] - a[:2]) @ np.array(people[who][2:])), 0.0)          # and that way they go

    def test_the_rest_of_its_people_are_far_behind(self):
        p, x, _ = self.plan([(8.0, 1.0, -1.0, 0.0)])
        self.assertTrue((x[[12, 18], 0] < -20).all())

    def test_left_is_left(self):
        """With people who never give way, it goes round one on the side that is nearer; and a mirrored hall gives a mirrored plan."""
        for side in (1, -1):
            p, x, _ = self.plan([(9.0, 0.3 * side, -1.3, 0.0)], "sicnav-n1-c1")
            self.assertLess(p.turn * side, -0.2)
            self.assertLess(x[1, 4] * side, -0.1)

    def test_it_turns_back_to_its_goal(self):
        for h in (0.5, -0.5):
            p, x, _ = self.plan([], h=h)
            self.assertLess(p.turn * h, -0.05)

    def test_the_vehicles_limits_are_in_its_plan(self):
        p, x, _ = self.plan([(6.3, 0.2, 0.0, 0.05), (6.5, -0.5, 0.0, 0.05)], h=0.3, v=0.5)
        u = p.policy.all_u_val[-1]
        v = np.r_[0.5, u[0]]
        self.assertTrue((u[0] > -0.01).all() and (u[0] < 1.51).all(), u)
        self.assertTrue((np.abs(u[1]) < TURN + 0.01).all() and (np.abs(u[1]) * RADIUS < u[0] + 0.01).all(), u)
        self.assertTrue((np.diff(v) < 0.6 * 0.25 + 0.01).all() and (np.diff(v) > -0.9 * 0.25 - 0.01).all(), v)

    def test_the_wall(self):
        p, x, _ = self.plan([], y=3.0, h=0.3)
        self.assertLess(float(x[1, 3:].max()), 4.0 - 0.6)


@unittest.skipUnless(READY, "no CasADi or no SICNav here")
class Driven(unittest.TestCase):
    def test_the_chair_turns_as_planned(self):
        c, h = sic.Sicnav("sicnav-n1"), some((60.0, 0.0, 1e-3, 0.0))
        c.share = p = sic.Planner(sic.options("sicnav-n1"), 1.5, True)

        def plan(line, x, y, head, v, *_):
            p.turn = 0.5
            return p.way(x, y, head), 1.0, None
        p.plan, c.v, turns = plan, 1.0, []
        for _ in range(40):
            c.step(h, 0.05, h.g)
            turns.append(c.w)
        np.testing.assert_allclose(turns[10:], 0.5, atol=1e-6)
        self.assertAlmostEqual(c.h, 0.5 * 2.0, delta=0.12)

    def test_an_empty_hall_is_crossed_at_near_full_speed(self):
        r = sic.drive(Hall("with", 0.0), "sicnav-n1")
        self.assertTrue(r["done"] and r["pace"] > 1.3 and r["failed"] < 3, r)      # a solve fails now and then even here; its fallback drives on

    def test_one_who_comes_towards_it_is_passed(self):
        h = some((17.0, 0.1, -1.3, 0.0))
        r = sic.drive(h, "sicnav-n1")
        self.assertTrue(r["done"] and r["hits"] == r["walked"] == 0 and r["pace"] > 1.2, r)
        self.assertGreater(r["least"], 0.0)

    def test_it_goes_round_one_who_stands_and_never_moves(self):
        h = some((9.0, 0.05, 1e-3, 0.0))
        h.late, h.notice = np.array([True]), 0.0
        r = sic.drive(h, "sicnav-n1")
        self.assertTrue(r["done"] and r["hits"] == 0 and r["pace"] > 0.9, r)


if __name__ == "__main__":
    unittest.main()
