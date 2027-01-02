"""Whether the made crowd walks as real ones do, and the numbers say what they claim."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drivers import Chair, drive  # noqa: E402
from hall import BODY, DISCS, DT, FRONT, HALF, MAKES, REAR, ROOM, WIDE, Hall, gap  # noqa: E402


class Crowd(unittest.TestCase):
    def test_it_slows_down_with_the_density_as_real_ones_do(self):
        for d in (0.2, 0.5, 0.8):
            h = Hall("both", d, 1)
            u, r, touch = h.want / np.hypot(*h.want.T)[:, None], [], 0
            for k in range(300):
                h.step()
                if k >= 150:
                    r.append((h.v * u).sum(1).mean())
                    w = h.near(h.p[None] - h.p[:, None])
                    touch += int((np.hypot(w[..., 0], w[..., 1]) + 9 * np.eye(h.n) < 1.5 * BODY).sum())
            self.assertAlmostEqual(np.mean(r), 1.3 * (1 - math.exp(-1.913 * (1 / d - 1 / 5.4))), delta=0.12)      # Weidmann 1993, for a free speed of 1.3
            self.assertEqual(touch, 0)

    def test_the_number_of_people_is_the_density(self):
        self.assertEqual(Hall("mixed", 0.5).n, 120)


class Numbers(unittest.TestCase):
    def test_people_see_the_whole_outline(self):
        for a in np.linspace(-REAR, FRONT, 40):
            for b in np.linspace(-HALF, HALF, 20):
                self.assertLess(float((np.hypot(DISCS[:, 0] - a, DISCS[:, 1] - b) - DISCS[:, 2]).min()), 0.03)

    def test_the_gap_is_from_the_outline_to_the_body(self):
        p = np.array([[FRONT + 1, 0], [-REAR - 1, 0], [0, HALF + 1], [0.3, 0.1]])
        np.testing.assert_allclose(gap((0, 0, 0), p), [1 - BODY, 1 - BODY, 1 - BODY, -BODY], atol=1e-9)
        far, way = gap((0, 0, 0), p, way=True)
        np.testing.assert_allclose(way, [1, -1, 0, 0], atol=1e-9)
        turned = np.array([[0, FRONT + 1.0]])
        self.assertAlmostEqual(float(gap((0, 0, math.pi / 2), turned)[0]), 1 - BODY)

    def test_an_empty_hall_is_crossed_without_a_stop(self):
        h = Hall("with", 0.0)
        r = drive(h, "ours")
        self.assertTrue(r["done"] and r["hits"] == 0 and r["t"] < 28, r)

    def test_one_who_sees_nothing_and_comes_across_is_braked_for(self):
        """The guard alone: a person who never reacts, and a planner that does not know of them."""
        hits = 0
        for k in range(20):
            h = Hall("across", 0.0)
            h.n, h.late = 1, np.array([True])
            c = Chair("ours")
            c.v = 1.0
            c.share.plan = lambda line, *a: (line, 1.0, None)
            least = 9.0
            p0, v0 = np.array([[2.0 + 2.2 + 0.1 * k, -3.0]]), np.array([[0.0, 1.3]])
            h.p, h.v, h.want = p0, v0, v0
            for _ in range(80):
                c.step(h, 0.05, h.g)
                h.p = h.p + h.v * 0.05
                if c.v > 0.05:
                    least = min(least, float(gap(c.pose, h.p - [c.x, c.y])[0]))
            hits += least < 0
        self.assertEqual(hits, 0)


def some(*people, scene="with", hears=1.0):
    """A hall with just these in it: (x, y, vx, vy), who want to go on as they do."""
    h = Hall(scene, 0.0, hears=hears)
    h.n, h.late, h.hears = len(people), np.zeros(len(people), bool), np.full(len(people), hears > 0)
    h.p, h.v = np.array([q[:2] for q in people], float), np.array([q[2:] for q in people], float)
    h.want, h.until, h.side = h.v.copy(), np.zeros(h.n), np.zeros(h.n)
    return h


class Chime(unittest.TestCase):
    CHAIR = (5.0, 0.0, 0.0)

    def after(self, h, s, chair=True):
        for _ in range(round(s / DT)):
            h.step((*self.CHAIR, 0.0) if chair else None)
        return h.p

    def test_who_hears_steps_aside_to_the_nearer_side_and_the_rest_stay(self):
        for y in (0.1, -0.1):
            h = some((6.6, y, 0.0, 0.0))
            self.assertEqual(h.chime(*self.CHAIR), 1)
            self.assertGreater(self.after(h, MAKES)[0, 1] * math.copysign(1, y), HALF + BODY + 0.1)
        h = some((6.6, 0.1, 0.0, 0.0), hears=0.0)
        self.assertEqual(h.chime(*self.CHAIR), 0)
        self.assertLess(abs(self.after(h, MAKES)[0, 1]), 0.4)

    def test_it_is_the_chairs_way_that_counts_not_the_halls(self):
        h = some((5.0, 1.8, 0.0, 0.0))
        self.assertEqual(h.chime(5.0, 0.0, math.pi / 2), 1)
        self.assertGreater(abs(self.after(h, MAKES, chair=False)[0, 0] - 5.0), HALF + BODY + 0.1)

    def test_far_off_behind_or_beside_nobody_minds_it(self):
        h = some((10.0, 0.0, 0.0, 0.0), (3.0, 0.0, 0.0, 0.0), (6.0, 1.5, 0.0, 0.0), (8.0, 0.0, 1.2, 0.0))      # the last walks away, its back to the chair
        self.assertEqual(h.chime(*self.CHAIR), 0)

    def test_one_who_would_cross_waits_beside_the_way_and_then_goes_on(self):
        h = some((7.0, -1.8, 0.0, 1.2), scene="across")
        self.assertEqual(h.chime(*self.CHAIR), 1)
        self.assertLess(self.after(h, MAKES - 0.3, chair=False)[0, 1], -HALF - BODY)
        self.assertGreater(self.after(h, 3.0, chair=False)[0, 1], 0.5)

    def test_not_through_a_wall_and_not_through_others(self):
        x, y, h_ = 5.0, WIDE / 2 - 0.9, 0.0
        h = some((6.6, y + 0.1, 0.0, 0.0))                     # the nearer side is the wall's
        h.chime(x, y, h_)
        self.assertLess(h.side[0], 0)
        h = some((6.6, 0.1, 0.0, 0.0), (6.6, 0.7, 0.0, 0.0))
        h.hears[1] = False
        h.chime(*self.CHAIR)
        self.assertEqual(h.side[0], -ROOM)
        h = some((6.6, 0.0, 0.0, 0.0), (6.6, 0.6, 0.0, 0.0), (6.6, -0.6, 0.0, 0.0))
        h.hears[1:] = False
        self.assertEqual(h.chime(*self.CHAIR), 0)              # no side is free: they stay

    def test_in_a_full_hall_nobody_is_pushed_into_others_or_a_wall(self):
        for scene in ("streams", "busy"):
            least = []
            for hears in (0.0, 1.0):
                h, near, touch = Hall(scene, 0.5, 3, hears=hears), 9.0, 0
                for k in range(600):
                    if k % 40 == 0:
                        h.chime(*self.CHAIR)
                    h.step((*self.CHAIR, 0.0))
                    w = h.near(h.p[None] - h.p[:, None])
                    d = np.hypot(w[..., 0], w[..., 1]) + 9 * np.eye(h.n)
                    near, touch = min(near, float(d.min())), touch + int((d < 1.5 * BODY).sum())
                    self.assertTrue(not h.walls or (np.abs(h.p[:, 1]) <= WIDE / 2 - BODY + 1e-9).all())
                least.append((near, touch))
            self.assertEqual(least[1][1], 0, (scene, least))

    def test_the_crowd_is_the_same_whoever_hears(self):
        a, b, c = (Hall("busy", 0.3, 5, hears=q) for q in (0.0, 0.3, 0.6))
        np.testing.assert_array_equal(a.p, c.p)
        self.assertFalse(a.hears.any())
        self.assertTrue((c.hears | ~b.hears).all() and c.hears.sum() > b.hears.sum() > 0)


class Driven(unittest.TestCase):
    """The whole chair with the chime. Needs the chair's other repositories and g++."""

    def setUp(self):
        try:
            import real
        except (ImportError, OSError) as e:
            self.skipTest(repr(e))
        self.real = real

    def test_with_nobody_who_hears_the_chime_changes_nothing(self):
        rows = [drive(Hall("busy", 0.2, 301), k, 301) for k in ("real:back", "real:back+chime")]
        self.assertGreater(rows[1]["chimes"], 0)
        self.assertEqual(rows[1]["made_room"], 0)
        self.assertEqual(*[{k: v for k, v in r.items() if k != "chimes"} for r in rows])

    def test_one_who_stands_in_its_way_hears_it_and_steps_aside(self):
        t = {}
        for kind, hears in (("real:chime", 0), ("real:chime", 1), ("real:chime1", 1)):
            h = some((3.3, 0.02, 0.0, 0.0), hears=hears)       # 0.25 m before its front: no room to steer round them
            h.late[:], h.notice = True, 0.0
            r = drive(h, kind, most=1.0)
            t[kind, hears] = r
            self.assertEqual(r["made_room"] > 0, bool(hears), (kind, r))
            self.assertEqual(r["hits"], 0)
        self.assertLess(t["real:chime", 1]["longest"], t["real:chime", 0]["longest"])
        self.assertLess(t["real:chime1", 1]["longest"], t["real:chime", 1]["longest"] - 0.7)


if __name__ == "__main__":
    unittest.main()
