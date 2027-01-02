#!/usr/bin/env python3
"""show.py OUT.jsonl [by=world] [old=BEFORE.jsonl]: the table of `chair_loop table` or `score`: the hall's scenes together, every drawn world for itself.
arrived: without ever coming nearer to a person by its own motion than the owner allows (0.10 m); "too near": how many more arrived, but with that.
gap: the smallest to a person in all runs (m; below 0: touched). under 0.10 m: who closed the gap, the chair's own motion ("rolls": of that, while it was told to
stand already) or the person's: how often, s in all, s at most at a stretch, the smallest gap meanwhile. touched: how many people, and at how many of them the chair drove; the others came to it.
stands: where the time it stood was decided. v: mean m/s that the rules allow, the plan wants, the follower asks, and that is sent. broken: what must never
be (src/watch.hh).
old=: the same runs in both tables, one against one. p: how often chance alone would part them so far (sign test, both sides); faster: mean m/s, by more than 2 cm/s."""
import collections
import json
import math
import sys

HALL = ("with", "against", "both", "across", "streams", "busy", "mixed", "across8", "busy8", "mixed8")
rows = [json.loads(q) for q in open(sys.argv[1])]
groups = collections.defaultdict(list)
for r in rows:
    groups[r["chain"] + "\n      " + r.get("parts", "parts not named: an old table"), r["world"] if "by=world" in sys.argv or r["world"] not in HALL else "hall", r["density"]].append(r)
chain = None
for (c, world, density), q in sorted(groups.items()):
    if c != chain:
        chain = c
        print("map/tracks/rules/plan/follow/check: " + c)
    ok = [r for r in q if r["ok"]]
    m = lambda k: sum(r[k] for r in ok) / max(1, len(ok))      # noqa: E731
    stands, broken = collections.Counter(), collections.Counter()
    for r in ok:
        stands.update(r["stands"])
        broken.update(r["broken"])
    every, near = sum(stands.values()) or 1, min((r["least"] for r in ok), default=9)
    print("%-9s %.2f: arrived %2d/%d (too near: %d)  own motion under 0.10 m: %d times, %s m  %.2f m/s  stood %2.0f%% longest %.1f s  gap %s  touched %d, by the chair %d  close %d  handed %.1f  v %.2f>%.2f>%.2f>%.2f" % (
        world, density, sum(r["done"] and not r["own"]["times"] for r in ok), len(q), sum(r["done"] and r["own"]["times"] > 0 for r in ok), sum(r["own"]["times"] for r in ok),
        "%.3f" % min(r["own"]["least"] for r in ok) if any(r["own"]["times"] for r in ok) else "-", m("pace"), 100 * m("stood"), m("longest"), "%.2f" % near if near < 9 else "-",
        sum(r["hits"] + r["walked"] for r in ok), sum(r["hits"] for r in ok), sum(r["close"] for r in ok), m("handed"), m("permit_v"), m("plan_v"), m("asked_v"), m("sent_v")))
    if near < 0.1:
        print("      under 0.10 m: " + ", ".join("%s %d times in %d runs, %.1f s, longest %.2f s, gap %s" % (
            word, sum(r[k]["times"] for r in ok), sum(r[k]["times"] > 0 for r in ok), sum(r[k]["s"] for r in ok), max(r[k]["longest"] for r in ok),
            "%.3f" % min(r[k]["least"] for r in ok) if any(r[k]["times"] for r in ok) else "-") for k, word in (("own", "the chair"), ("rolls", "of it rolls"), ("theirs", "the person"))))
    print("      stands: " + ", ".join("%s %.0f%%" % (k, 100 * v / every) for k, v in stands.most_common(6)), "| broken:", dict(broken) or "nothing", "| us:",
          " ".join("%s %.0f" % (k, sum(r["us"][k][0] for r in ok) / len(ok)) for k in ("rules", "plan", "guard")) if ok else "")
    gave = collections.Counter()
    for r in ok:
        gave.update(r.get("gave", {}))
    if gave:
        print("      handed over: " + ", ".join("%s %d" % q for q in gave.most_common(5)))
    for e in sorted({r["error"] for r in q if r["error"]}):
        print("      ERROR", e, [r["seed"] for r in q if r["error"] == e])

old = next((a[4:] for a in sys.argv[2:] if a.startswith("old=")), None)
if old:
    key = lambda r: (r["world"], r["density"], r["seed"])      # noqa: E731
    before, now = ({key(r): r for r in map(json.loads, open(f)) if r["ok"]} for f in (old, sys.argv[1]))
    good = lambda r: bool(r["done"]) and not r.get("own", {}).get("times", 0)      # noqa: E731

    def chance(a, b):
        n = a + b
        return min(1, 2 * sum(math.comb(n, k) for k in range(min(a, b) + 1)) / 2 ** n)
    print("against " + old.split("/")[-1])
    pairs = collections.defaultdict(list)
    for k in before.keys() & now.keys():
        pairs["hall" if k[0] in HALL else k[0], k[1]].append((before[k], now[k]))
    for (world, density), q in sorted(pairs.items()):
        lost, won = sum(good(a) and not good(b) for a, b in q), sum(good(b) and not good(a) for a, b in q)
        slow, fast = sum(b["pace"] < a["pace"] - 0.02 for a, b in q), sum(b["pace"] > a["pace"] + 0.02 for a, b in q)
        print("%-9s %.2f: %d runs, arrived %d -> %d: lost %d, won %d, p %.2f | %.2f -> %.2f m/s: slower %d, faster %d, p %.3f | own motion under 0.10 m: %d -> %d" % (
            world, density, len(q), sum(good(a) for a, _ in q), sum(good(b) for _, b in q), lost, won, chance(lost, won), sum(a["pace"] for a, _ in q) / len(q), sum(b["pace"] for _, b in q) / len(q),
            slow, fast, chance(slow, fast), sum(a.get("own", {}).get("times", 0) for a, _ in q), sum(b.get("own", {}).get("times", 0) for _, b in q)))
