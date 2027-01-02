"""The filter on made walks: with the noise of measuring and the sway of walking. No simulator. `show` prints how soon each change is seen."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from course import MODES, Course  # noqa: E402

DT = 0.1


def walk(change, seed, noise=0.05, sway=0.03, wheels=False, speed=1.2, seconds=8.0, at=4.0):
    """[(measured, true place)] of one who goes along x, and from AT s on does CHANGE: None, "left", "right" or "stops"."""
    rng, p, v, h, out = np.random.default_rng(seed), np.zeros(2), np.array([speed, 0.0]), 0.0, []
    phase = rng.uniform(0, 6.28)
    for k in range(round(seconds / DT)):
        t, to = k * DT, np.array([speed, 0.0])
        if change and t >= at:
            e = {"left": 1, "right": -1}.get(change, 0)
            if change == "stops":
                to = np.zeros(2)
            elif wheels:
                h = max(-0.7, min(0.7, h + e * 0.5 * DT))
                to = speed * np.array([math.cos(h), math.sin(h)])
                v = to
            elif t < at + 1.6:
                to = np.array([speed, e * 0.5])
        v = v + 0.35 * (to - v)
        p = p + v * DT
        out.append((p + [0, sway * math.sin(2 * math.pi * 0.9 * t + phase)] + rng.normal(0, noise, 2), p.copy()))
    return out


def follow(seen, wheels=False, noise=0.05):
    c, out = Course(*seen[0][0], wheels=wheels, seen=math.hypot(noise, 0.04)), []
    for m, _ in seen[1:]:
        c.see(*m, DT)
        out.append((c.mu.copy(), c.at.copy(), c))
    return out


def seen_after(change, seed, sure=0.6, **kw):
    """s from the change until the filter says so with SURE; None: never within 2 s."""
    out = follow(walk(change, seed, **kw), kw.get("wheels", False), kw.get("noise", 0.05))
    m = MODES.index(change)
    return next((k * DT for k in range(20) if out[39 + k][0][m] > sure), None)


def wrong(seed, sure=0.6, **kw):
    """Whether it says "aside" of one who just walks on, after the first 1.5 s."""
    return any(max(mu[1], mu[2]) > sure for mu, _, _ in follow(walk(None, seed, seconds=20.0, **kw), kw.get("wheels", False), kw.get("noise", 0.05))[15:])


class Filter(unittest.TestCase):
    def test_a_step_aside_is_seen_in_time(self):
        for change in ("left", "right"):
            t = [seen_after(change, s) for s in range(40)]
            self.assertGreater(sum(q is not None for q in t), 37)
            self.assertLess(np.median([q for q in t if q is not None]), 0.85)

    def test_one_who_sways_and_walks_on_makes_no_way(self):
        self.assertLess(sum(wrong(s) for s in range(40)), 5)   # each 20 s long

    def test_who_stops_is_seen(self):
        t = [seen_after("stops", s) for s in range(40)]
        self.assertGreater(sum(q is not None for q in t), 37)
        self.assertLess(np.median([q for q in t if q is not None]), 0.7)

    def test_a_bicycle_turns_and_does_not_step(self):
        t = [seen_after("left", s, wheels=True, speed=3.0) for s in range(40)]
        self.assertGreater(sum(q is not None for q in t), 34)
        c = Course(0, 0, 3.0, 0.0, wheels=True)
        for k in range(20):
            c.see(0.3 * (k + 1), 0.0, DT)
        t = np.arange(0, 2.01, 0.25)
        left = c.ways(t)[1]
        self.assertLess(left[2][1] - c.at[1], 0.45)            # after half a second hardly aside
        self.assertGreater(left[-1][1] - c.at[1], 1.0)

    def test_the_speed_is_smooth_while_the_places_are_not(self):
        v = np.array([at[2:] for _, at, _ in follow(walk(None, 3, seconds=10.0))[20:]])
        base = follow(walk(None, 3, seconds=10.0))[-1][2].base
        self.assertLess(np.std(v[:, 1]), 0.12)
        self.assertAlmostEqual(base[0], 1.2, delta=0.12)
        self.assertAlmostEqual(base[1], 0.0, delta=0.08)


if __name__ == "__main__":
    if sys.argv[1:] == ["show"]:
        for noise in (0.03, 0.05, 0.10, 0.15):
            for wheels, speed in ((False, 1.2), (True, 3.0)):
                kw = dict(noise=noise, wheels=wheels, speed=speed, sway=0.0 if wheels else 0.03)
                row = []
                for c in ("left", "right", "stops"):
                    t = [seen_after(c, s, **kw) for s in range(60)]
                    ok = [q for q in t if q is not None]
                    row.append("%s %2d/60 in %.1f s" % (c, len(ok), np.median(ok) if ok else 9))
                print("noise %.2f m %-8s" % (noise, "wheels" if wheels else "on foot"), " | ".join(row), "| wrongly aside in %d of 60 walks of 20 s" % sum(wrong(s, **kw) for s in range(60)))
    else:
        unittest.main()
