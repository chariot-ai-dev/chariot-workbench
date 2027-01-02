"""table.py OUT.jsonl [key=value ...]: many runs through the hall, one line each; and table.py show OUT.jsonl: the table.
keys: scenes=both,with  densities=.1,.3  drivers=ours,alone,walker,streams  seeds=12 (start=0: the first one)  late=0.2  hears=0 (the share who make room for the chime: only for drivers that have one)  notice=0.8 (s before touching at which the late ones see the chair; 0: never)  wish=1.5 (m/s: the chair's limit)  jobs=5"""
import json
import math
import sys
import time
from multiprocessing import Pool

import numpy as np

from drivers import drive
from hall import SCENES, Hall


def one(a):
    scene, d, kind, seed, late, notice, wish, hears = a
    t = time.time()
    return dict(scene=scene, density=d, driver=kind, seed=seed, late=late, hears=hears, **drive(Hall(scene, d, seed, late, notice=notice, hears=hears), kind, seed, events=(ev := []), wish=wish), events=ev, wish=wish, took=round(time.time() - t, 1))


def show(path):
    """arrived: within three times the free time. frozen: the share of the time it stands. hits: it touches somebody it drives at; walked in: somebody touches it from the side, from behind or while it stands; close: passes under 0.2 m at over 0.3 m/s; handed, chimes: how often a run it gave itself back, and chimed"""
    rows = [json.loads(q) for q in open(path)]
    for r in rows:
        r["driver"] += " hears %g" % r["hears"] if "chime" in r["driver"] else ""
    wide = max(7, *(len(r["driver"]) for r in rows))
    keys = lambda k: sorted({r[k] for r in rows}, key=lambda v: list(SCENES).index(v) if k == "scene" else v)      # noqa: E731
    print("%-8s %-*s %5s %5s | %7s %6s %7s %8s | %9s %9s %6s | %6s %6s | %s" % ("scene", wide, "driver", "late", "/m2", "arrived", "m/s", "frozen", "longest", "hits/100m", "walked in", "close", "handed", "chimes", "crowd"))
    for s in ["all"] + keys("scene"):
        for k in keys("driver"):
            for lt in keys("late"):
                for d in keys("density"):
                    q = [r for r in rows if r["driver"] == k and r["density"] == d and r["late"] == lt and s in ("all", r["scene"])]
                    if q:
                        m = lambda n: float(np.mean([r.get(n, 0) for r in q]))      # noqa: E731
                        far = sum(r["pace"] * r["t"] for r in q) / 100
                        per = lambda n: sum(r[n] for r in q) / far if far > 0.05 * len(q) else math.nan      # noqa: E731
                        print("%-8s %-*s %5.1f %5.2f | %6.0f%% %6.2f %6.0f%% %7.1fs | %9.2f %9.2f %6.1f | %6.1f %6.1f | %.2f" % (
                            s, wide, k, lt, d, 100 * m("done"), m("pace"), 100 * m("stood"), m("longest"), per("hits"), per("walked"), per("close"), m("handed"), m("chimes"), m("flow")))


def main():
    if sys.argv[1] == "show":
        return show(sys.argv[2])
    o = dict(scenes=",".join(SCENES), densities=".1,.2,.3,.45,.6,.8", drivers="ours,alone,walker", seeds="12", start="0", late="0.2", hears="0", notice="0.8", wish="1.5", jobs="5") | dict(a.split("=") for a in sys.argv[2:])
    jobs = [(s, float(d), k, n, float(lt), float(o["notice"]), float(o["wish"]), float(he)) for d in o["densities"].split(",")[::-1] for k in o["drivers"].split(",") for s in o["scenes"].split(",")
            for lt in o["late"].split(",") for he in (o["hears"].split(",") if "chime" in k else ["0"]) for n in range(int(o["start"]), int(o["start"]) + int(o["seeds"]))]
    with Pool(int(o["jobs"])) as p, open(sys.argv[1], "w") as f:
        for r in p.imap_unordered(one, jobs):
            print(json.dumps(r), file=f, flush=True)


if __name__ == "__main__":
    main()
