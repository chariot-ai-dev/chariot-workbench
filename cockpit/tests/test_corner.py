"""A street corner in Town04 as the chair saw it (tests/ground/corner.npz: height, things and classes in cells of 0.10 m, and the pavement's middle):
round the corner to the right, a pole and a bush inside, the kerb outside, 0.78 m between them at the narrowest. The first drive there
went for the car road, the second cut the corner. The chair, 0.64 m wide and 1 m long, gets round with a manoeuvre: 0.10 m from the kerb, and
the tips of the leaves give way (cockpit/manoeuvre.py)."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_rider as base  # noqa: E402  (as a module: its tests are not to run here again)
from test_rider import CHAIR, FREE, PLANT, Truth, Wish, riding  # noqa: E402
from follow import Follower  # noqa: E402


class Corner(unittest.TestCase):
    def test_it_gets_round(self):
        from world import shapes
        d = np.load(Path(__file__).resolve().parent / "ground" / "corner.npz")
        g = Truth(307.0, 256.0)
        a, b = int(d["x0"]) - g.x0, int(d["y0"]) - g.y0
        for name in ("top", "thing", "cls"):
            part = d[name]
            getattr(g, name)[a:a + part.shape[0], b:b + part.shape[1]] = part
        r = base.Rider()
        r.setUp()
        strips = [[tuple(p[1:]) for p in d["strips"] if p[0] == k] for k in np.unique(d["strips"][:, 0])]
        r.r = riding.Rider(CHAIR, PLANT, (307.95, 261.96, -math.pi / 2), Follower([[tuple(map(float, p)) for p in s] for s in strips]))
        r.go(FREE, 0.1, g)
        r.go(Wish(1.0, 0.0, True), 2.2, g)
        seen, least = g.around(301.0, 251.0, 311.0, 263.0, alone=True), 9.0
        for _ in range(700):
            out = r.go(FREE, 0.1, g)
            body = CHAIR.outline(*r.r.pose)
            near = [(shapes.apart(body, s.points), s.name) for s in seen.shapes + seen.alone]
            least = min(least, min(d for d, name in near if name not in ("a plant", "an object")))      # "an object": the inside of the bush
            if out.key == "handed" or r.r.pose[0] < 303.5:
                break
        self.assertEqual(out.key, "automatic", out.why)
        self.assertLess(r.r.pose[0], 303.5)                    # round it
        self.assertGreater(least, 0.08)                        # to the kerb and the pole


if __name__ == "__main__":
    unittest.main()
