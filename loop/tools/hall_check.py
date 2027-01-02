#!/usr/bin/env python3
"""hall_check.py PROGRAM: do the walkers of the loop (hall.cc) walk as those of crowd/hall.py? Both start from one state and go on without dice."""
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "crowd"))
from hall import SCENES, Hall  # noqa: E402


class Still:
    def normal(self, a, b, shape):
        return np.zeros(shape)


def said(h, home, steps, v):
    return "%s %d %d %r\n" % (scene, h.n, steps, v) + "".join("%r %r %r %r %r %r %r %d\n" % (*map(float, (*h.p[i], *h.v[i], *h.want[i], home[i])), h.late[i]) for i in range(h.n))


# one step from each of many states: over many steps two sums rounded differently drift apart by themselves, as in any crowd
worst = 0.0
for scene in SCENES:
    for v in (0.0, 1.0):
        h = Hall(scene, 0.3, 5)
        home, far = h.home if h.home is not None else np.full(h.n, np.nan), []
        h.g = Still()
        for _ in range(60):
            ask = said(h, home, 1, v)
            h.step((2.0, 0.0, 0.1, v))
            got = np.array([list(map(float, q.split())) for q in subprocess.run([sys.argv[1]], input=ask, text=True, capture_output=True, check=True).stdout.splitlines()])
            far.append(max(float(np.abs(h.near(got[:, :2] - h.p)).max()), float(np.abs(got[:, 2:] - h.v).max())))
        worst = max(worst, *far)
        print("%-8s %.0f m/s: %d people, 60 single steps, farthest apart %.1e (m, m/s) at step %d" % (scene, v, h.n, max(far), int(np.argmax(far))))
sys.exit(worst > 1e-6)
