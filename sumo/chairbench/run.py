"""run: plays a card. The chair's image, unchanged, from chariot-intent; everything around it from this bench.

  python -m chairbench.run CARD --limits FILE --geometry DIR [--out DIR] [--case ID]... [--brake SHARE]

CHARIOT_INTENT is chariot-intent's behaviour/ folder; the Metis toolchain is found as its check.sh sets it up. For each case it writes
<out>/<case>/: decisions.jsonl (what the image read, decided and held, a line a decision), motion.jsonl (the truth, a line a simulation
step), result.json. Exit 0: each case ended as its card says, known failures included; 1: one did not; 2: the card or its world is wrong."""
import argparse
import copy
import hashlib
import json
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import yaml

from . import geometry, judge, motion, network, route, world

HERE = Path(__file__).resolve().parent.parent
INTENT = os.environ.get("CHARIOT_INTENT")
if INTENT:
    sys.path[:0] = [p for p in (INTENT, os.path.join(INTENT, "tools")) if p not in sys.path]


def merge(base, over):
    out = copy.deepcopy(base)
    for k, v in over.items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def cases(card):
    """[(case id, the card with the case's own keys over it)]; a card without `cases` is one case."""
    base = {k: v for k, v in card.items() if k != "cases"}
    return [("%s-%s" % (card["card"], c["id"]), merge(base, {k: v for k, v in c.items() if k != "id"})) for c in card.get("cases") or []] or \
        [(card["card"], base)]


def scene_of(case, net, chair):
    """The case as chariot-intent's scene: no actors and one signal, whose state and the traffic come from SUMO while it plays."""
    s = {"scene": case["scene"], "net": net.name, "dt": float(case["decision_s"]), "ticks": int(case["decisions"]),
         "chair": {"at": case["chair"]["at"], "width": round(chair.width, 4), "length": round(chair.length, 4), "speed": chair.speed},
         "params": {"accel": round(min(chair.accel, chair.decel) * float(case["decision_s"]) / chair.speed, 6)},
         "signals": {z: [[0, "dont_walk"]] for z in net.crossings}, "person": case["person"], "drives": case.get("drives", []),
         "expect": case["rules_expect"],
         "net_data": net.chair_net()}
    return s


def goal_of(case):
    return next(p["atom"] for p in case["person"] if p["atom"].startswith("goal_reach("))[len("goal_reach("):-1]


def play(name, case, chair, kerb_max=0.0, brake=1.0):
    """→ (the image's records, the simulation's rows, facts for the header)."""
    import scene as scenes
    from world import live, motion as rules, record
    with tempfile.TemporaryDirectory(prefix="chairbench-") as wd:
        wd = Path(wd)
        net = network.Network(HERE / "nets" / case["net"], network.build(HERE / "nets" / case["net"], wd, world.home() / "bin" / "netconvert"), kerb_max)
        s = scene_of(case, net, chair)
        scenes.check(name, s)
        st, ticks, states, head = scenes.run(name, s)
        (wd / "nets").mkdir()
        (wd / "nets" / ("%s.yaml" % net.name)).write_text(yaml.safe_dump(s["net_data"]))
        (wd / name).mkdir()
        atoms = wd / name / ("%s.atoms" % name)
        atoms.write_text(scenes.atoms_text(st, ticks, head))
        atoms.with_name("%s.states.jsonl" % name).write_text(scenes.states_text(name, s, states))
        i, j = (int(v) for v in goal_of(case)[1:].split("_"))
        way = route.ByZones().plan(net, case["chair"]["at"], ((i + 0.5) * net.spec["cell"], (j + 0.5) * net.spec["cell"]))
        sim = world.World(net, chair, wd, case["cars"], float(case["step_s"]), int(case["seed"]))
        try:
            at = case["chair"]["at"]
            plant = motion.Plant(chair, at[0], at[1], geometry.math.radians(case["chair"]["heading_deg"]), brake)
            steps = int(round(s["dt"] / sim.dt))
            if abs(steps * sim.dt - s["dt"]) > 1e-9:
                raise ValueError("a decision is not a whole number of steps")
            sc = {}

            def signals(k):
                """The signal's program at decision K, set in SUMO and stated to the image."""
                for z in net.crossings:
                    phase = [p for t, p in case["signals"]["program"][z] if t <= k][-1]
                    sim.signal(z, phase)
                    if k < len(sc["scene"].ticks):
                        now = sc["scene"].ticks[k]
                        for a in [a for a in now if a.startswith("signal(%s," % z)]:
                            del now[a]
                        now["signal(%s,%s)" % (z, "walk" if phase == "walk" else "dont_walk")] = 1

            def on_tick():
                k = sc["k"] = sc["k"] + 1
                if k < len(sc["scene"].states):
                    signals(k)
                    sim.person = "person_drives" in sc["scene"].ticks[k]
                    sc["scene"].states[k]["bodies"] = {i: dict(b) for i, b in sim.rows[-1]["bodies"].items()}

            def remote(scene):
                sc.update(scene=scene, k=0)
                signals(0)
                sim.begin(plant)
                scene.states[0]["bodies"] = {i: dict(b) for i, b in sim.rows[-1]["bodies"].items()}
                return rules.Motion(scene, str(wd / "map"), base=motion.Base(plant, sim, steps, on_tick))
            (wd / "map").mkdir()
            w, img, wall = live.play(atoms, seed=int(case["seed"]), remote=remote)
        finally:
            sim.close()
        from world import cards
        rules_cards = cards.evaluate(sc["scene"], case["rules_expect"], w.rec, "wc-member")
        facts = {"rules": commit(INTENT), "image": img.hash, "adapter": record.adapter(), "network": net.digest, "route": way, "legs": route.legs(net, way), "sumo": world.version(),
                 "sumo_collisions": sim.collisions, "traffic_seen": sorted({i for r in sim.rows for i in r["bodies"]})}
    return w.rec, sim.rows, net, facts, rules_cards, wall


def judged(name, case, rec, rows, net, chair, facts, rules_cards, limits):
    tol = limits["measuring"]
    dt, want = float(case["decision_s"]), case["expect"]
    m = judge.measure(rows, net, chair, float(tol["line_tolerance_m"]), [dict(r, t=r["tick"] * dt) for r in rec])
    expected = []
    if "hands_over" in want:
        at = next((r["tick"] * dt for r in rec if ["hand_over", want["hands_over"]["why"]] in r["said"]), None)
        expected.append(("hands_over_s", at, float(want["hands_over"]["by_s"])))
    if "destination_by_s" in want:
        expected.append(("destination_s", next((r["tick"] * dt for r in rec if r["chair"]["cell"] == goal_of(case)), None),
                         float(want["destination_by_s"])))
    lines = judge.verdict(m, limits, expected)
    failed = [k for k, _, _, ok in lines if not ok]
    missing = [c["id"] for c in case["cars"] if c["id"] not in facts["traffic_seen"]]
    unasked = want.get("brake_asked_while_person_drives") and not m["brake_asked_while_person_drives"]
    status = "world" if missing or unasked else "fail" if failed else "pass"
    if missing:
        ok, why = False, "never came: %s" % ", ".join(missing)
    elif unasked:
        ok, why = False, "the world model asked no brake while the person drove: the case shows nothing"
    elif want["verdict"] == "known":
        ok = sorted(failed) == sorted(want["fails"])
        why = "the known failure" if ok else "known to fail %s, failed %s" % (sorted(want["fails"]), sorted(failed))
    else:
        ok, why = status == want["verdict"], "as expected" if status == want["verdict"] else "expected %s" % want["verdict"]
    return {"case": name, "status": status, "as_expected": ok, "why": why, "failed": failed,
            "criteria": [{"name": k, "measured": v, "limit": lim, "ok": good} for k, v, lim, good in lines],
            "measured": m, "rules_cards": rules_cards}


def commit(folder):
    r = subprocess.run(["git", "-C", str(folder), "rev-parse", "HEAD"], capture_output=True, text=True)
    dirty = subprocess.run(["git", "-C", str(folder), "status", "--porcelain", "."], capture_output=True, text=True).stdout.strip()
    return (r.stdout.strip() or "unknown") + ("+changed" if dirty else "")


def dumps(rows):
    return "".join(json.dumps(r, sort_keys=True, separators=(",", ":")) + "\n" for r in rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("card")
    ap.add_argument("--limits", required=True, help="chariot-testing v1/sumo/limits.yaml")
    ap.add_argument("--geometry", required=True, help="the chariot master's config/geometry")
    ap.add_argument("--assumptions", default=str(HERE / "chair_assumptions.yaml"))
    ap.add_argument("--out")
    ap.add_argument("--case", action="append")
    ap.add_argument("--brake", type=float, default=1.0, help="the share of the assumed braking the chair has (0.5: half); the rules do not know")
    a = ap.parse_args(argv)
    if not INTENT:
        print("run: set CHARIOT_INTENT to chariot-intent's behaviour/ folder", file=sys.stderr)
        return 2
    card = yaml.safe_load(Path(a.card).read_text())
    limits = yaml.safe_load(Path(a.limits).read_text())
    chair = geometry.Chair(a.geometry, a.assumptions)
    todo = [(n, c) for n, c in cases(card) if not a.case or n in a.case]
    if not todo:
        print("run: %s has no such case" % a.card, file=sys.stderr)
        return 2
    bad = 0
    for name, case in todo:
        t0 = time.perf_counter()
        rec, rows, net, facts, rules_cards, _ = play(name, case, chair, float(limits["network"]["kerb_max_m"]), a.brake)
        res = judged(name, case, rec, rows, net, chair, facts, rules_cards, limits)
        head = {"case": name, "card_sha256": hashlib.sha256(Path(a.card).read_bytes()).hexdigest(), "seed": case["seed"], "brake": a.brake,
                "limits_sha256": hashlib.sha256(Path(a.limits).read_bytes()).hexdigest(), "geometry_sha256": chair.sha256,
                "assumptions": chair.assumed, **facts}
        if a.out:
            d = Path(a.out) / name
            d.mkdir(parents=True, exist_ok=True)
            (d / "decisions.jsonl").write_text(dumps([head] + rec))
            (d / "motion.jsonl").write_text(dumps(rows))
            (d / "result.json").write_text(json.dumps(res, indent=1, sort_keys=True) + "\n")
        bad += not res["as_expected"]
        print("%-28s %-5s %s (%s)  %.0f s" % (name, res["status"], "ok " if res["as_expected"] else "NOT", res["why"], time.perf_counter() - t0))
        for c in res["criteria"]:
            if not c["ok"]:
                print("    %s: %s, limit %s" % (c["name"], c["measured"], c["limit"]))
        for c in rules_cards:
            if c["ok"] is False:
                print("    rules' card %s: not met, %s" % (c["card"], json.dumps(c["actual"], sort_keys=True)[:200]))
        sys.stdout.flush()
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
