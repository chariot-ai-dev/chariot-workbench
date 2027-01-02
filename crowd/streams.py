"""streams: who walks together, in words for chariot-intent's rules (domains/stream_domain.llp), and what their answer means for the chair's way.

Here are the numbers, there the decision. People near each other who walk alike are a stream; the chair's place in it is the lane behind those ahead of it.
The chair's planner still plans every step: it only gets another line to keep to. People are told apart by their number in the hall: a perfect tracker."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cockpit"))
from rules import Rules  # noqa: E402

NEAR, ALIKE, PACE = 2.5, 0.45, 0.5                       # m, rad and m/s between two who walk together
FEWEST = 2                                               # ahead of the chair, for a stream
AHEAD, BESIDE = (0.9, 7.0), 2.5                          # m from the chair's middle: who leads it, and how far to the side it would go for them
FITS, GOOD = math.cos(0.5), math.cos(0.3)                # between their way and the chair's
SLOW = 0.5                                               # m/s
LANE = 0.7                                               # m to each side of it: who comes towards the chair there
IN = 0.35                                                # m from the lane: it is in
WAITS, LOST, LONG = 6.0, 1.0, 8.0                        # s: a gap it has not reached by then is closed; a stream not seen for so long is gone; `steady`
HOLDS = 0.5                                              # s a class has to last before it is said
OURS = ("good", "fair")
GLIDE = 0.4                                              # m/s the line moves aside


class Streams:
    def __init__(self, program, metisc, beside=BESIDE, only_good=False):      # BESIDE: how far it would go for a stream; ONLY_GOOD: with nobody against it
        self.beside, self.only_good = beside, only_good
        self.rules = Rules(program, metisc, "alone", "left(c2)")
        self.named, self.lane, self.t, self.since, self.fired = {}, 0.0, 0.0, 0.0, []

    def _state(self):
        name = next(a for a in self.rules.state if a.split("(")[0] in ("alone", "joins", "follows"))
        return name.split("(")[0], name[name.find("(") + 1:-1] if "(" in name else None

    def _groups(self, p, v):
        """Lists of indices of people who walk together."""
        fast = np.hypot(*v.T)
        go = np.flatnonzero(fast > 0.3)
        if not len(go):
            return []
        a = np.arctan2(v[go, 1], v[go, 0])
        turn = np.abs((a[:, None] - a + math.pi) % (2 * math.pi) - math.pi)
        link = (np.hypot(*(p[go, None] - p[go]).transpose(2, 0, 1)) < NEAR) & (turn < ALIKE) & (np.abs(fast[go, None] - fast[go]) < PACE)
        out, left = [], set(range(len(go)))
        while left:
            new, one = {left.pop()}, set()
            while new:
                i = new.pop()
                one.add(i)
                more = set(np.flatnonzero(link[i]).tolist()) & left
                left -= more
                new |= more
            out.append(go[sorted(one)])
        return out

    def _judge(self, g, p, v):
        """→ (class, the lane's m aside of the chair, its leader's m ahead) of the group G"""
        u = v[g].mean(0)
        fast = float(np.hypot(*u))
        cos = u[0] / max(fast, 1e-6)
        if cos < FITS:
            return ("oncoming" if cos < -0.5 else "crossing"), 0.0, 0.0
        if fast < SLOW:
            return "slow", 0.0, 0.0
        q = p[g]
        lead = q[(q[:, 0] > AHEAD[0]) & (q[:, 0] < AHEAD[1]) & (np.abs(q[:, 1]) < self.beside)]
        if len(lead) < FEWEST:
            return "thin", 0.0, 0.0
        first = lead[np.argmin(np.abs(lead[:, 1]) + 0.25 * lead[:, 0])]
        aside = float(lead[np.abs(lead[:, 1] - first[1]) < 0.8][:, 1].mean())
        against = ((v[:, 0] < -0.2) & (p[:, 0] > 0) & (p[:, 0] < AHEAD[1]) & (np.abs(p[:, 1] - aside) < LANE)).sum()
        return ("good" if cos > GOOD and not against else "fair"), aside, float(first[0])

    def line(self, ids, p, v, y, near_exit, dt, stop=False, person=False):
        """The people IDS at P from the chair's middle (the hall along x) with speeds V; the chair at Y. → y of the line to keep to"""
        self.t += dt
        found = []
        for g in self._groups(p, v):
            how, aside, ahead = self._judge(g, p, v)
            found.append([set(ids[g].tolist()), how, aside, ahead])
        state, mine = self._state()
        names, taken = {}, set()
        for n, old in sorted(self.named.items(), key=lambda q: q[0] != mine):      # its own stream first: it keeps its name
            best = max((i for i in range(len(found)) if i not in taken), key=lambda i: len(found[i][0] & old["who"]), default=None)
            if best is not None and found[best][0] & old["who"]:
                taken.add(best)
                names[n] = old | dict(zip(("who", "how", "aside", "ahead"), found[best])) | {"seen": self.t}
            elif n == mine:
                names[n] = old | ({"how": "gone"} if self.t - old["seen"] > LOST else {})
        rest = sorted((f for i, f in enumerate(found) if i not in taken and f[1] in ("good", "fair")), key=lambda f: (f[1] != "good", abs(f[2])))
        for n in (q for q in "abc" if q not in names):
            if rest:
                names[n] = dict(zip(("who", "how", "aside", "ahead"), rest.pop(0))) | {"seen": self.t, "said": None, "new": None}
        for q in names.values():                         # a class is said when it has lasted
            if q["said"] is None or q["how"] == "gone":
                q["said"] = q["how"]
            elif q["how"] == q["said"]:
                q["new"] = None
            elif q["new"] is None or q["new"][0] != q["how"]:
                q["new"] = (q["how"], self.t)
            elif self.t - q["new"][1] >= HOLDS:
                q["said"], q["new"] = q["how"], None
        self.named = names
        facts = ["runs(%s,%s)" % (n, q["said"]) for n, q in names.items()]
        facts += ["stop_now"] if stop else ["person_drives"] if person else ["near_exit"] if near_exit else ["on_way"]      # never two of them
        for n, q in names.items():
            if n != mine and q["how"] in OURS[:1 + (not self.only_good)] and q["said"] in OURS[:1 + (not self.only_good)]:
                at = np.array([q["ahead"] - 1.3, q["aside"]])           # the place behind its leader: free, or whoever is there goes the same way and leaves it
                by = np.hypot(*(p - at).T)
                if not len(by) or by.min() > 0.5:
                    facts.append("gap(%s)" % n)
        if state == "joins":
            if abs(names[mine]["aside"]) < IN and names[mine]["how"] in ("good", "fair"):
                facts.append("inside(%s)" % mine)
            elif self.t - self.since > WAITS:
                facts.append("closed(%s)" % mine)
        if state == "follows" and self.t - self.since > LONG:
            facts.append("steady")
            self.since = self.t
        # nothing to decide: alone with no gap, or in a stream that fits with nothing new. Then the rules are not asked
        if state != "alone" or any(f[:3] == "gap" for f in facts):
            self.fired += [(round(self.t, 2), f[0]) for f in self.rules.tick(facts)]
        now = self._state()
        if now != (state, mine):
            self.since = self.t
        if now[0] != "alone" and names[now[1]]["how"] in ("good", "fair"):
            to = y + names[now[1]]["aside"]
        else:
            to = self.lane if now[0] != "alone" else 0.0
        self.lane += max(-GLIDE * dt, min(GLIDE * dt, to - self.lane))
        return self.lane
