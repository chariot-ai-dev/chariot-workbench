#!/usr/bin/env python3
"""story.py: parking from the touch on the phone to the closed brake, decided by the chair's own rules (chariot-intent domains/park_domain.llp) over the words of park.py.
  METISC=<metis-lang>/src/metisc story.py [finish | stories]"""
import math
import os
import sys
from pathlib import Path

import numpy as np

import park
from park import BACK, CHAIR, NOSE, SIDE, bay, chain, gap, room
import manoeuvre
from rules import Rules

DOMAIN = Path(__file__).resolve().parents[2] / "chariot-intent" / "behaviour" / "domains" / "park_domain.llp"
OFF, ASKEW = 0.03, math.radians(2.0)   # m, rad: nearer than this is there


def missing(pose, goal):
    """(m ahead, m to the left, rad to the left) from POSE to the GOAL, and its one word."""
    c, s = math.cos(goal[2]), math.sin(goal[2])
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    a, b, h = dx * c + dy * s, -dx * s + dy * c, math.remainder(goal[2] - pose[2], 2 * math.pi)
    size = {"aside": abs(b) / OFF, "askew": abs(h) / ASKEW, "along": abs(a) / OFF}
    word = max(size, key=size.get)
    return (a, b, h), word if size[word] > 1 else "done"


def correct(pose, goal, world):
    return manoeuvre.put_right(world, pose, goal, CHAIR, park.LIB)


def finish():
    """Standing in the place, but S m beside it: the bracket (four arcs, N times) against out and straight in again."""
    for name, world, goal, size in (("gap, sideways", gap, SIDE, 1.40), ("gap, sideways", gap, SIDE, 1.80), ("bay, back first", bay, BACK, 0.90)):
        w = world(size)
        for s in (0.02, 0.04, 0.06, 0.08):
            at = (goal[0] + s * math.sin(goal[2]), goal[1] - s * math.cos(goal[2]), goal[2])
            tries = [chain(at, park.arcs(s, n, r, f)) for n in (1, 2, 3, 4) for r in (park.RADIUS, 1.0, 2.0) for f in (1, -1)]
            r, legs = max(((room(w, [q for _, l in p for q in l]), p) for p in tries), key=lambda q: q[0])
            p = correct(at, goal, w)
            text = lambda p: "no way" if not p else "%2d legs, %3.0f s, least room %.3f m, ends %.3f m off" % ((len(p.legs),) + park.drive(p, w, goal)[:3])
            print("%-16s %.2f m, %.2f m beside it  bracket: %-55s out and in: %s" % (name, size, s, text(r > 0.02 and manoeuvre.Plan(legs, None, False, 0.05)), text(p)))


def story(title, world, size, goal, stand, noise=0.01, seed=1, person=(), yes=True):
    print("\n" + title)
    w, at, drives, rules = world(size), park.START, 0, Rules(DOMAIN, os.environ["METISC"], "idle")
    plans = {n: park.find("backward", w, g)[0] for n, g in (("nose", NOSE), ("back", BACK), ("side", SIDE)) if (n == "side") == (goal is SIDE)}
    fits = {n: "none" if not p else "roomy" if room(w, [q for _, l in p.legs for q in l]) >= 0.06 else "tight" for n, p in plans.items()}
    new, rng = ["park_at(touched,%s)" % stand], np.random.default_rng(seed)
    for tick in range(12):
        holds = ["seen(touched)", "unclear(person)" if tick in person else "clear"] + ["fits(%s,%s)" % (n, fits.get(n, "none")) for n in ("nose", "back", "side")]
        fired = rules.tick(new + holds)
        print("  %d  %s" % (tick, " ".join(new) or "(nothing new)"))
        for name, binds, said in fired:
            print("       %-12s %s" % (name, said))
        new, piece = [], None
        for name, binds, said in fired:
            if name in ("park", "park_now"):
                goal, piece = {"nose": NOSE, "back": BACK, "side": SIDE}[binds["W"]], plans[binds["W"]]
            elif name in ("shift", "straighten", "roll"):
                piece = correct(at, goal, w)
            elif name.startswith("offer") and yes:
                new = ["agree"]
        if rules.is_("idle"):
            break
        if piece:
            drives += 1
            d, at = drive_to(piece, w, goal, noise, seed * 100 + drives)
            print("       … drives %d pieces in %.0f s, least room %.2f m" % (len(piece.legs), d[0], d[1]))
        if rules.is_("parks"):                                 # measured standing: half as far off
            new = ["stands", "rest(%s)" % missing(tuple(np.array(at) + rng.normal(size=3) * noise / 2), goal)[1]]
    if drives:
        (a, b, h), _ = missing(at, goal)
        print("       stands %.0f mm along, %.0f mm aside, %.1f deg off" % (abs(1000 * a), abs(1000 * b), abs(math.degrees(h))))


def drive_to(plan, world, goal, noise, seed):
    keep = []
    d = park.drive(plan, world, goal, noise, seed, keep)
    return d, keep[-1]


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else "stories"
    if what == "finish":
        finish()
    else:
        story("Back first into a bay of 0.90 m", bay, 0.90, BACK, "back")
        story("Nose first into a bay of 0.90 m, somebody there for a while", bay, 0.90, NOSE, "nose", person=(1, 2, 3))
        story("Sideways into a gap of 1.60 m, its own place off by 2 cm", gap, 1.60, SIDE, "side", noise=0.02, seed=3)
        story("Any way into a bay of 0.75 m: tight", bay, 0.75, BACK, "any", noise=0.005)
        story("Sideways into a gap of 1.15 m: too short", gap, 1.15, SIDE, "side")
