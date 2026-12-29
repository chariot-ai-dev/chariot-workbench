"""compare: a scene of chariot-intent beside the same scene in SUMO, as a Markdown table.

  python -m chairbench.compare GOLDEN.record.jsonl [NAME=RECORD.jsonl]...

Times are of decisions (0.5 s): the first one at which the thing holds. Compared are the holders of the controls, the rules that fired
and the times; bytes cannot match, because the chair moves differently."""
import json
import sys


def load(path):
    rows = [json.loads(line) for line in open(path)]
    return [r for r in rows if "tick" in r]


def runs(rec, get):
    """[(value, first, last)] of consecutive decisions."""
    out = []
    for r in rec:
        v = get(r)
        if out and out[-1][0] == v:
            out[-1][2] = r["tick"]
        else:
            out.append([v, r["tick"], r["tick"]])
    return out


def _fired(rec, rule):
    return next((r["tick"] for r in rec if any(f[1].split("[")[0] == rule for f in r["fired"])), None)


def facts(rec):
    """[(name, value)]"""
    end = next((r["tick"] for r in rec if r["command"] == "arrived"), rec[-1]["tick"])
    rec = [r for r in rec if r["tick"] <= end]
    held = [h for h in runs(rec, lambda r: r["holder"])]
    out = [("order of holders", " > ".join(h[0] or "-" for h in held)),
           ("order of commands", " > ".join(c[0] or "-" for c in runs(rec, lambda r: r["command"])))]
    seen = {}
    for h, a, b in held:
        seen[h] = seen.get(h, 0) + 1
        out.append(("%s holds%s" % (h or "nobody", "" if seen[h] == 1 else ", time %d" % seen[h]), "%d-%d" % (a, b)))
    brake = [r["tick"] for r in rec if r["fold"]["resp_lon"] == "brake_min"]
    out.append(("the car asks for a brake", "%d-%d" % (brake[0], brake[-1]) if brake else "never"))
    for name, rule in (("responder stands down", "stand_down"), ("commits to the crossing", "commit_signalled"), ("on the crossing", "entered"),
                       ("off the crossing", "cleared"), ("arrives", "arrive")):
        out.append((name, _fired(rec, rule)))
    return out


def table(columns):
    """[(name, records)] → Markdown; the last column says how the last one differs from the first."""
    got = [(n, dict(facts(r))) for n, r in columns]
    keys = [k for k, _ in facts(columns[0][1])] + [k for n, g in got[1:] for k in g if k not in got[0][1]]
    lines = ["| | %s | difference |" % " | ".join(n for n, _ in got), "|---" * (len(got) + 2) + "|"]
    for k in dict.fromkeys(keys):
        vals = [g.get(k) for _, g in got]
        a, b = vals[0], vals[-1]
        diff = "same" if a == b else "%+d (%+.1f s)" % (b - a, (b - a) / 2) if isinstance(a, int) and isinstance(b, int) else "differs"
        lines.append("| %s | %s | %s |" % (k, " | ".join("-" if v is None else str(v) for v in vals), diff))
    return "\n".join(lines)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit(__doc__)
    print(table([("golden", load(sys.argv[1]))] + [(a.split("=", 1)[0], load(a.split("=", 1)[1])) for a in sys.argv[2:]]))
