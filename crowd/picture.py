"""picture.py OUT.png scene density driver seed [late]: one way through the hall, as six moments of it and the chair's speed."""
import sys

import matplotlib
import matplotlib.collections

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from drivers import drive  # noqa: E402
from hall import BODY, DISC, DT, FRONT, HALF, LONG, REAR, WIDE, Hall  # noqa: E402


def main():
    out, scene, d, kind, seed = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4], int(sys.argv[5])
    hall, keep = Hall(scene, d, seed, float(sys.argv[6]) if len(sys.argv) > 6 else 0.2), []
    r = drive(hall, kind, seed, keep=keep)
    fig, axes = plt.subplots(7, 1, figsize=(10, 20), gridspec_kw={"height_ratios": [3] * 6 + [1.6]}, constrained_layout=True)
    for a, k in zip(axes, np.linspace(0, len(keep) - 1, 6).astype(int)):
        pose, p, v = keep[k]
        for late, colour in ((False, "#3b6fb6"), (True, "#e08a1e")):
            i = hall.late == late
            a.add_collection(matplotlib.collections.PatchCollection([plt.Circle(q, BODY) for q in p[i]], color=colour))
            a.quiver(*p[i].T, *v[i].T, color=colour, angles="xy", scale_units="xy", scale=1.5, width=0.0015)
        x = pose[0] % LONG
        if kind == "walker":
            a.add_patch(plt.Circle((x, pose[1]), DISC, color="#b3261e"))
        else:
            turn = matplotlib.transforms.Affine2D().rotate(pose[2]).translate(x, pose[1]) + a.transData
            a.add_patch(plt.Rectangle((-REAR, -HALF), FRONT + REAR, 2 * HALF, color="#b3261e", transform=turn))
        a.set(xlim=(0, LONG), ylim=(-WIDE / 2, WIDE / 2), aspect="equal", title="%.0f s" % (k * DT))
    t = DT * np.arange(len(keep))
    axes[-1].plot(t, [q[0][3] if kind != "walker" else np.hypot(*q[0][2:4]) for q in keep], color="#b3261e")
    axes[-1].set(xlabel="s", ylabel="m/s", ylim=(0, 1.4), xlim=(0, t[-1]))
    fig.suptitle("%s, %.2f people/m², %s (red). Orange: notices it late.  %s" % (scene, d, kind, r), fontsize=8, wrap=True)
    fig.savefig(out, dpi=70)
    print(r)


if __name__ == "__main__":
    main()
