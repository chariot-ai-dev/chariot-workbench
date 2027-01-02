"""parking: a place touched on the picture, or named, and how to stand there: nose first, back first, or along the wall. The geometry (survey) finds which way of
standing has a way there and says it in closed words; the chair's rules (chariot-intent, domains/park_domain.llp) decide, ask and answer; Parking carries
them out. All ways are a car's (manoeuvre.py).

Here the chair knows its own place exactly, so `unclear(unsure)` is never said; a real chair must say it beside a bay when it is not sure to about a centimetre."""
import math
from collections import namedtuple

import numpy as np

import manoeuvre
from rules import Rules

ROOMY, KEEP = 0.07, ((0.30, 0.10, 0.10), (0.15, 0.10, 0.10), (0.15, 0.07, 0.08), (0.15, 0.05, 0.05), (0.15, 0.03, 0.03))      # m to (edges, things, plants); ROOMY: to things
EDGE = 0.30                            # m it stands from a road, an edge, unknown ground (owner); on the way there as near as every manoeuvre: KEEP
LEAST = 0.03                           # m: with less it does not fit
OFF, ASKEW = 0.03, math.radians(2.0)   # m, rad: nearer than this is there
NEAR = 1.0                             # m from the way: a person there, and no piece begins
FAR = 4.0                              # m: a place farther off is not seen well enough
PATIENCE = 5.0                         # s it waits after the yes, as the brake does; then it asks again
STANDS = ("nose", "back", "side")
Fit = namedtuple("Fit", "goal plan")


def _rooms(maps, chair, poses):
    """For each of POSES (n, 3): the least m to a thing; an edge counts nearer, so that LEAST is EDGE there."""
    x0, y0, fine, m = maps
    rim, p = manoeuvre.outline(chair), np.asarray(poses, float)
    c, s = np.cos(p[:, 2:]), np.sin(p[:, 2:])
    i = np.floor((p[:, :1] + rim[:, 0] * c - rim[:, 1] * s - x0) / fine).astype(int)
    j = np.floor((p[:, 1:2] + rim[:, 0] * s + rim[:, 1] * c - y0) / fine).astype(int)
    out = (i < 0) | (j < 0) | (i >= m.shape[1]) | (j >= m.shape[2])
    near = np.minimum(m[0] - (EDGE - LEAST), m[1:].min(0))[np.clip(i, 0, m.shape[1] - 1), np.clip(j, 0, m.shape[2] - 1)]
    return np.where(out, -1.0, near).min(1)


def opening(maps, x, y, reach=2.5):
    """(rad, 0 to 1): which way the place at (x, y) is open, and how clearly: out of a bay, away from a wall. About 0: open all around."""
    x0, y0, fine, m = maps
    a, r = np.arange(72) * math.pi / 36, np.arange(0.0, reach, fine)
    i = np.clip(((x + np.cos(a)[:, None] * r - x0) / fine).astype(int), 0, m.shape[1] - 1)
    j = np.clip(((y + np.sin(a)[:, None] * r - y0) / fine).astype(int), 0, m.shape[2] - 1)
    shut = m.min(0)[i, j] <= 0
    free = np.where(shut.any(1), shut.argmax(1) * fine, reach)
    u, v = (free * np.cos(a)).mean(), (free * np.sin(a)).mean()
    return math.atan2(v, u), math.hypot(u, v) / max(0.1, free.mean())


def goal(maps, chair, x, y, heading):
    """The pose nearest to the outline's middle on (x, y) and to HEADING that has room, and its room: moved by 0.3 m and 15 degrees at most."""
    d = np.arange(-6, 7) * 0.05
    a, b, h = (q.ravel() for q in np.meshgrid(d, d, np.radians(np.arange(-15, 16, 3)), indexing="ij"))
    poses = np.stack([x + a - chair.centre * np.cos(heading + h), y + b - chair.centre * np.sin(heading + h), heading + h], 1)
    room = _rooms(maps, chair, poses)
    best = np.argmax(np.minimum(room, 0.15) - 0.15 * np.hypot(a, b) - 0.05 * abs(h))
    return tuple(map(float, poses[best])), float(room[best])


def ground(cells, pose, chair):
    """The maps of manoeuvre.py. Where the chair stands is free: its own laser does not see it."""
    x0, y0, cell = cells[:3]
    i, j = np.indices(cells[3].shape)
    u, v = x0 + (i + 0.5) * cell - pose[0], y0 + (j + 0.5) * cell - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    along, aside = u * c + v * s, -u * s + v * c
    under = (along > -chair.rear - 0.05) & (along < chair.front + 0.05) & (abs(aside) < chair.half + 0.05)
    return manoeuvre.far_maps((*cells[:3], *(g & ~under for g in cells[3:])))


def survey(cells, pose, spot, at, chair, lib):
    """What can be done at the place AT (x, y), or at the nearest free one beside a wall on the SPOT's side: {stand: Fit or None}, or None: no place seen."""
    maps, c, s = ground(cells, pose, chair), math.cos(pose[2]), math.sin(pose[2])
    if at is None:
        ahead, side = {"left": ((-0.5, 2.6), (0.4, 2.6)), "right": ((-0.5, 2.6), (-2.5, -0.3)), "ahead": ((1.3, 3.6), (-0.6, 0.7))}[spot]
        places = [(pose[0] + a * c - b * s, pose[1] + a * s + b * c, math.hypot(a, b)) for a in np.arange(ahead[0], ahead[1], 0.2) for b in np.arange(side[0], side[1], 0.1)]
        found = [(*opening(maps, x, y), d, x, y) for x, y, d in places]
        for way, clear, _, x, y in sorted((q for q in found if q[1] > 0.15), key=lambda q: 0.1 * q[2] - q[1]):      # well beside something, and not far
            if max(goal(maps, chair, x, y, h)[1] for h in (way, way + math.pi / 2)) >= LEAST + 0.04:
                at = x, y
                break
        else:
            return None
    if math.dist(at, pose[:2]) > FAR:
        return None
    way, clear = opening(maps, *at)
    if clear < 0.12:
        way = pose[2]                                          # nothing to stand at: as it stands now
    along = min((way + math.pi / 2, way - math.pi / 2), key=lambda h: abs(math.remainder(h - pose[2], 2 * math.pi)))
    out = {}
    for stand, heading in (("back", way), ("nose", way + math.pi), ("side", along)):
        to, room = goal(maps, chair, *at, heading)
        plan = manoeuvre.ask(maps, pose, chair, lib, goal=to, away=True, back=1.5, rooms=KEEP, most=100000) if room >= LEAST else None
        out[stand] = Fit(to, plan) if plan else None
    return out


def missing(pose, goal):
    """What is still missing, the largest, as the rules' one word."""
    c, s = math.cos(goal[2]), math.sin(goal[2])
    dx, dy = goal[0] - pose[0], goal[1] - pose[1]
    size = {"aside": abs(dy * c - dx * s) / OFF, "askew": abs(math.remainder(goal[2] - pose[2], 2 * math.pi)) / ASKEW, "along": abs(dx * c + dy * s) / OFF}
    word = max(size, key=size.get)
    return word if size[word] > 1 else "done"


class Parking:
    def __init__(self, program, metisc, chair, lib, pool):
        self.rules, self.chair, self.lib, self.pool = Rules(program, metisc, "idle"), chair, lib, pool
        self.keep = None                                       # KEEP(cells, pose, [the place]): each question, to ask it again later
        self.forget()

    def forget(self):
        self.spot = self.at = self.fits = self.job = self.fix = self.stand = self.asked_at = self.since = None
        self.rules.state, self.new, self.known, self.tracker, self.asks = ["idle"], [], None, None, ""

    @property
    def drives(self):
        return self.rules.is_("parks")

    @property
    def busy(self):
        return not self.rules.is_("idle") or bool(self.new)

    @property
    def goal(self):
        """Where it will stand, once that is clear."""
        f = (self.fits or {}).get(self.stand)
        return f.goal if f else None

    def ask(self, word, *more, at=None):
        """A word of the person: park_at(spot, stand) AT (x, y), agree, never_mind, stop_now."""
        if word == "park_at" and not self.drives:
            self.forget()
            self.spot, self.at = more[0], at
        self.new.append("%s(%s)" % (word, ",".join(more)) if more else word)

    def step(self, t, pose, stands, by_hand, cells, people):
        """T: s. STANDS: whether the chair does. CELLS(): of the ground. PEOPLE [(x, y)]. → [(rule, what it says)]"""
        if not self.busy:
            return []
        if self.asked_at and (by_hand or math.dist(pose[:2], self.asked_at[:2]) > 0.05) and not self.drives:
            self.new.append("never_mind")                      # it stands elsewhere now: the ways found begin where it was
        if self.fits is None and self.spot and stands:
            if self.job is None:
                self.asked_at = pose
                seen = cells()
                if self.keep:
                    self.keep(seen, pose, [self.at or (0.0, 0.0)])
                self.job = self.pool.submit(survey, seen, pose, self.spot, self.at, self.chair, self.lib)
            elif self.job.done():
                self.fits = self.job.result() or {}
        holds = []
        if self.fits is not None:
            holds += ["seen(%s)" % self.spot] + ["fits(%s,%s)" % (s, "none" if not self.fits.get(s) else "roomy" if self.fits[s].plan.room[1] >= ROOMY else "tight")
                                                 for s in STANDS] if self.fits else ["unseen(%s)" % self.spot]
        if by_hand:
            holds.append("person_drives")
        else:
            fit = (self.fits or {}).get(self.stand)
            way = [q for _, leg in fit.plan.legs for q in leg[::3]] if fit else []
            near = any(math.hypot(q[0] + self.chair.centre * math.cos(q[2]) - x, q[1] + self.chair.centre * math.sin(q[2]) - y) < NEAR for q in way for x, y in people)
            holds.append("unclear(person)" if near else "clear")
        if self.drives and self.tracker is None and stands:
            if self.fix is None:
                if self.goal and "stands" not in self.new:
                    self.new += ["stands", "rest(%s)" % missing(pose, self.goal)]
            elif self.fix.done():
                plan, self.fix = self.fix.result(), None
                if plan:
                    self.tracker = manoeuvre.Tracker(plan, True)   # without one it stands as it is, and the rules ask again
        if self.rules.is_("waits"):
            self.since = t if self.since is None else self.since
            if t - self.since >= PATIENCE:
                holds.append("waited")
        if not self.new and holds == self.known:
            return []
        fired, self.new, self.known = self.rules.tick(self.new + holds), [], holds
        for name, binds, said in fired:
            if name in ("offer", "offer_tight", "too_long"):
                self.stand, self.asks, self.since = binds["W"], said, None
            elif name in ("park", "park_now"):
                self.tracker, self.asks = manoeuvre.Tracker(self.fits[self.stand].plan, True), ""
            elif name in ("shift", "straighten", "roll"):
                self.fix = self.pool.submit(lambda q, p, g: manoeuvre.put_right(ground(q, p, self.chair), p, g, self.chair, self.lib), cells(), pose, self.goal)
            elif name != "look":
                self.asks = ""
        if self.rules.is_("idle"):
            self.forget()
        return [(name, said) for name, _, said in fired]

    def drive(self, pose, v):
        """(m/s, rad/s) while it parks."""
        if self.tracker is None:
            return 0.0, 0.0
        v, w, done = self.tracker.step(pose, v)
        if done:
            self.tracker = None
        return v, w
