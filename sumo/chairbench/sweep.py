"""sweep: the chair by itself from many starts beside a road, and how far any part of it gets onto the road.

  python -m chairbench.sweep --geometry DIR [--jobs N] [--brake SHARE]... [--step DEG] [--every N] [--out FILE]

The real motion side of chariot-intent and the bench's chair, under a stand-in that says `go` in every decision until the chair hands
over: worse than any rule. No image and no SUMO, so it is quick enough for thousands of starts. What it asks: from every angle, at
0 to 1 m from the kerb, on both sidewalks, to goals ahead, behind and across the street, does the outline stay off the road, and does
the chair get away?"""
import argparse
import collections
import itertools
import json
import math
import multiprocessing
import os
import sys
import tempfile
from pathlib import Path

from . import geometry, motion, network, run, world

GAPS = (0.0, 0.01, 0.02, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0)     # m from the outline to the kerb line at the start
GOALS = {"ahead": 6, "behind": -6, "across": None}                           # cells along the street
X = 50.5                                                                     # m: far from the crossing and from the map's ends
TICKS = 60


class Still:
    """A world with nobody in it."""
    dt = 0.1

    def __init__(self):
        self.trace = []

    def step(self, plant):
        self.trace.append((plant.x, plant.y, plant.heading, plant.v, plant.w))

    def truth(self):
        return []


def start_at(chair, net, side, gap, degrees):
    """The outline's centre so that its nearest corner is GAP from the kerb line."""
    h = math.radians(degrees)
    kerb = net.zones[side][3 if side == "sw_s" else 1]
    ys = [p[1] for p in chair.outline(0.0, 0.0, h)]
    y = kerb - gap - max(ys) if side == "sw_s" else kerb + gap - min(ys)
    return X + chair.centre * math.cos(h), y + chair.centre * math.sin(h)


def one(chair, net, side, gap, degrees, goal, brake=1.0, ticks=TICKS, plant=None):
    """One start. → {moved, why, arrived, intrusion (m), after (steps moved after the hand-over)}, or None: it does not fit the sidewalk."""
    from world import motion as rules
    x, y = start_at(chair, net, side, gap, degrees)
    r = net.zones[side]
    ax, ay = x - chair.centre * math.cos(math.radians(degrees)), y - chair.centre * math.sin(math.radians(degrees))
    if any(p[1] < r[1] - 1e-9 or p[1] > r[3] + 1e-9 for p in chair.outline(ax, ay, math.radians(degrees))):
        return None
    j = 1 if side == "sw_s" else 11
    to = "c%d_%d" % (int(X) + GOALS[goal], j) if GOALS[goal] else "c%d_%d" % (int(X), 12 - j)
    case = {"scene": "S5", "decision_s": 0.5, "decisions": ticks, "chair": {"at": [x, y]}, "person": [{"t": 0, "atom": "goal_reach(%s)" % to}],
            "rules_expect": {}}
    import scene as scenes
    s = run.scene_of(case, net, chair)
    st, atoms, states, head = scenes.run("S5", s)
    roads = [geometry.rect_box(c["rect"]) for c in net.crossings.values()] + [geometry.rect_box(ln["rect"]) for ln in net.lanes.values()]
    from world import reader
    with tempfile.TemporaryDirectory(prefix="chairbench-") as wd:
        wd = Path(wd)
        (wd / "nets").mkdir()
        (wd / "nets" / ("%s.yaml" % net.name)).write_text(json.dumps(s["net_data"]))
        (wd / "S5").mkdir()
        f = wd / "S5" / "S5.atoms"
        f.write_text(scenes.atoms_text(st, atoms, head))
        f.with_name("S5.states.jsonl").write_text(scenes.states_text("S5", s, states))
        sc, still = reader.read(f), Still()
        p = plant or motion.Plant(chair, x, y, math.radians(degrees), brake)
        (wd / "map").mkdir()
        w = rules.Motion(sc, str(wd / "map"), base=motion.Base(p, still, 5, lambda: None))
        why = done = None
        w.read()
        for k in range(ticks - 1):
            cmds = [("start", "d0")] if k == 0 else []
            end = next((a[len("leg_end("):-1] for a in w.facts if a.startswith("leg_end(")), None)
            if end and why is None:
                why, done = end, len(still.trace)
                cmds.append(("hand_over", end))
            w.tick(cmds + ([("go", None)] if why is None else []))
            if "arrived(here)" in w.facts or done is not None and len(still.trace) >= done + 10:
                break
            w.read()
    deep = max((geometry.overlap(chair.outline(*t[:3]), q) for t in still.trace for q in roads), default=0.0)
    a, z = still.trace[0], still.trace[-1]
    return {"why": why, "arrived": "arrived(here)" in w.facts, "intrusion": round(deep, 5),
            "turned": round(math.degrees(max(abs(geometry.wrap(t[2] - a[2])) for t in still.trace)), 1), "moved": round(math.dist(a[:2], z[:2]), 2),
            "after": sum(1 for t in still.trace[done:] if abs(t[3]) > 1e-3 or abs(t[4]) > 1e-3) if done is not None else 0,
            "seconds": round(len(still.trace) * still.dt, 1)}


_NET = {}


def _work(a):
    folder, geo, key = a
    if not _NET:
        _NET["chair"] = geometry.Chair(geo, run.HERE / "chair_assumptions.yaml")
        with tempfile.TemporaryDirectory(prefix="chairbench-") as wd:
            _NET["net"] = network.Network(folder, network.build(folder, Path(wd), world.home() / "bin" / "netconvert"))
    side, gap, deg, goal, brake = key
    return key, one(_NET["chair"], _NET["net"], side, gap, deg, goal, brake)


def table(got):
    """What became of the starts by distance from the kerb, with the goal on the chair's own sidewalk."""
    by = collections.defaultdict(list)
    for (side, gap, deg, goal, brake), r in got:
        if goal != "across":
            by[gap].append(r)
    lines = ["| from the kerb | starts | reaches the goal | hands over, moved | hands over, did not move | neither |", "|---|---|---|---|---|---|"]
    for gap, rs in sorted(by.items()):
        still = [r for r in rs if r["why"] and r["moved"] < 0.02 and r["turned"] < 2.0]
        lines.append("| %.2f m | %d | %d | %d | %d | %d |" % (gap, len(rs), sum(r["arrived"] for r in rs), sum(bool(r["why"]) for r in rs) - len(still),
                                                          len(still), sum(not r["why"] and not r["arrived"] for r in rs)))
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--geometry", required=True)
    ap.add_argument("--jobs", type=int, default=2)
    ap.add_argument("--brake", type=float, action="append")
    ap.add_argument("--step", type=int, default=15, help="degrees between the start angles")
    ap.add_argument("--every", type=int, default=1, help="only each N-th start")
    ap.add_argument("--out")
    a = ap.parse_args()
    keys = list(itertools.product(("sw_s", "sw_n"), GAPS, range(0, 360, a.step), GOALS, a.brake or (1.0, 0.5)))[::a.every]
    with multiprocessing.Pool(a.jobs) as pool:
        got = [(k, r) for k, r in pool.imap_unordered(_work, [(run.HERE / "nets" / "street", a.geometry, k) for k in keys], 8) if r]
    got.sort(key=lambda x: str(x[0]))
    if a.out:
        Path(a.out).write_text("".join(json.dumps({"start": k, **r}, sort_keys=True) + "\n" for k, r in got))
    bad = [(k, r) for k, r in got if r["intrusion"] > 1e-9]
    worst = max(got, key=lambda x: x[1]["intrusion"])
    after = [k for k, r in got if r["after"]]
    print("%d starts; on the road in %d; deepest %.3f m, from %s; moved after handing over in %d" % (len(got), len(bad), worst[1]["intrusion"], worst[0], len(after)))
    print(table(got))
    return 1 if bad or after else 0


if __name__ == "__main__":
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    sys.exit(main())
