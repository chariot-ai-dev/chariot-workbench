"""drivers: who steers the chair through the hall.
  ours    the cockpit's planner (cockpit/share.py) as it is, and a guard after it
  alone   expects nothing of anybody: straight on, as fast as nobody comes too near in the next seconds if all go on as now. The classic one that freezes
  streams ours, and the rules of chariot-intent for moving along with people (streams.py)
  real, real+streams, real+near: the whole chair of the cockpit (real.py): the planner with its own guard, words and waiting; real:back: it also backs up; real:back+chime: and it chimes
  near    as streams, but only for a stream it is nearly in already, with nobody against it
  walker  no chair: a person of the chair's width who walks with the others by their law. What the crowd allows; no driver can be expected to do better
The GUARD is a stand-in for the chair's own: it takes the speed away whenever the chair could not stop any more before somebody who goes on as now."""
import math
import os
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "cockpit"))
from hall import BODY, DISC, FRONT, GOAL, HALF, REAR, gap  # noqa: E402
from share import Share, _pace  # noqa: E402

UP, DOWN = 0.6, 0.9                                      # m/s², as share.py has them
TURN, RADIUS, LOOK = 0.7, 0.5, 0.7                       # rad/s; m, as a car: it does not turn on the spot; m ahead on the way it steers for
SEES, NOISE = 9.0, 0.05                                  # m: people it knows of, and how badly their places are measured
KEEPS, EARLY = 0.2, 0.3                                  # m the guard leaves, and s it takes to begin to brake
MID = (FRONT - REAR) / 2


class Chair:
    def __init__(self, kind, wish=1.5):
        self.kind, self.wish = kind, wish
        self.x, self.y, self.h, self.v, self.w = 2.0, 0.0, 0.0, 0.0, 0.0
        self.share, self.n, self.plan, self.guarded, self.streams, self.brakes = Share(HALF, FRONT, REAR), 0, None, 0, None, False
        self.streams = along(kind)

    @property
    def pose(self):
        return self.x, self.y, self.h, self.v

    def step(self, hall, dt, g):
        c, s = math.cos(self.h), math.sin(self.h)
        mx, my = self.x + MID * c, self.y + MID * s
        d = hall.near(hall.p - [mx, my])
        see = np.hypot(*d.T) < SEES
        if self.n % 5 == 0:                              # four times a second
            at = d[see] + [mx, my] + g.normal(0, NOISE, (int(see.sum()), 2))
            lane = self.streams.line(np.flatnonzero(see), at - [mx, my], hall.v[see], my, mx > 2.0 + GOAL - 2.0, 5 * dt) if self.streams else 0.0
            line = [(mx - 1.0 + i, lane) for i in range(14)]
            if self.kind != "alone":
                self.plan = self.share.plan(line, mx, my, self.h, self.v, self.wish, hall.room, [(*p, *v, BODY) for p, v in zip(at, hall.v[see])], 5 * dt)
            else:
                self.plan = line, self._fastest(at - [self.x, self.y], hall.v[see]), None
        self.n += 1
        way, pace, _ = self.plan
        s_ = np.r_[0, np.cumsum([math.dist(a, b) for a, b in zip(way, way[1:])])]
        k = float(np.interp(mx, [q[0] for q in way], s_)) + LOOK
        tx, ty = (float(np.interp(k, s_, [q[i] for q in way])) for i in (0, 1))
        off = (math.atan2(ty - my, tx - mx) - self.h + math.pi) % (2 * math.pi) - math.pi
        self.brakes = self._too_late(d + [mx - self.x, my - self.y], hall.v)
        if self.brakes:
            pace, self.guarded = 0.0, self.guarded + 1
        self.v += max(-DOWN * dt, min(UP * dt, pace - self.v))
        most = min(TURN, abs(self.v) / RADIUS)
        self.w += max(-1.5 * dt, min(1.5 * dt, max(-most, min(most, 2.0 * off)) - self.w))
        self.w = max(-most, min(most, self.w))
        self.h += self.w * dt
        self.x += self.v * math.cos(self.h) * dt
        self.y += self.v * math.sin(self.h) * dt

    def _least(self, p, u, t, s):
        """The least m to people at P with speed U over the times T, with the chair S m ahead."""
        c, q = np.array([math.cos(self.h), math.sin(self.h)]), math.inf
        for a, b in zip(t, s):
            if len(p):
                q = min(q, float(gap((0, 0, self.h), p + u * a - c * b).min()))
        return q

    def _too_late(self, p, u):
        """It brakes now or too late: on the way of a stop begun EARLY s from now somebody would be nearer than KEEPS. Who is that near already counts only
        if it would come nearer still: else it could never leave them."""
        if self.v < 0.02 and self.plan[1] < 0.02:
            return False
        near = np.hypot(*p.T) < 4.0
        p, u = p[near], u[near]
        v = max(self.v, 0.15)
        t = np.arange(0.0, EARLY + v / DOWN + 0.1, 0.1)
        s = np.where(t < EARLY, v * t, v * EARLY + _pace(v, 0.0, np.maximum(t - EARLY, 0.0)))
        now = self._least(p, u, [0.0], [0.0])
        c = np.array([math.cos(self.h), math.sin(self.h)])
        before = gap((0, 0, self.h), p) if len(p) else None
        for a, b in zip(t[1:], s[1:]) if len(p) else ():             # at whom it drives: it brakes, also if they would walk into it while it stands
            far, own = gap((0, 0, self.h), p + u * a - c * b, way=True)
            if ((far < KEEPS) & (far < before - 0.01) & (own > 0.3)).any():
                return True
        then = self._least(p, u, t[1:], s[1:])
        return then < KEEPS and then < now - 0.01 and then < self._least(p, u, t[1:], 0 * s[1:]) - 0.01      # and it is the chair that makes it nearer

    def _fastest(self, p, u):
        t = np.arange(0.25, 3.01, 0.25)
        for f in (1.0, 0.75, 0.5, 0.25):
            if self._least(p, u, t, _pace(self.v, f * self.wish, t)) > 0.3:
                return f * self.wish
        return 0.0


def along(kind):
    """The rules for streams, if this KIND of driver has them."""
    if not kind.endswith(("streams", "near")):
        return None
    from streams import Streams
    root = Path(os.environ.get("INTENT", Path(__file__).resolve().parents[2] / "chariot-intent")) / "behaviour/domains"
    return Streams(root / "stream_domain.llp", os.environ["METISC"], **(dict(beside=0.8, only_good=True) if kind.endswith("near") else {}))


class Walker:
    """The chair's place taken by a person."""
    guarded = 0

    def __init__(self, wish=1.5):
        self.p, self.u, self.wish, self.h = np.array([2.0 + MID, 0.0]), np.zeros(2), wish, 0.0

    @property
    def x(self):
        return self.p[0] - MID

    v = property(lambda s: float(np.hypot(*s.u)))
    pose = property(lambda s: (*s.p, *s.u, DISC))

    def step(self, hall, dt, g):
        from hall import MOST, TAU, push
        a = (np.array([self.wish, -0.3 * self.p[1]]) - self.u) / TAU + push(hall.near(hall.p - self.p), self.u - hall.v, BODY + DISC).sum(0)
        self.u = self.u + a * min(1.0, MOST / max(1e-9, float(np.hypot(*a)))) * dt
        self.u *= min(1.0, 1.3 * self.wish / max(1e-9, self.v))
        self.p = self.p + self.u * dt


def drive(hall, kind, seed=0, most=3.0, keep=None, events=None, wish=1.5):
    """One way through the hall. → a row of numbers"""
    from hall import DT
    g = np.random.default_rng(1000 + seed)
    if kind.startswith("real"):
        from real import Real
        c = Real(kind, wish)
    else:
        c = Walker(wish) if kind == "walker" else Chair(kind, wish)
    for _ in range(round(6.0 / DT)):                     # the crowd settles, round the standing chair
        hall.step(c.pose)
    t, x0, stood, longest, now, least, hits, walked, was, close, beside = 0.0, c.x, 0.0, 0.0, 0.0, math.inf, 0, 0, set(), 0, set()
    want = float(np.hypot(*hall.want.T).sum()) or 1.0
    back, back_hits, back_walked = 0.0, 0, 0             # s it moves backwards, and the hits and walked of that time
    flow = []
    inside = {"alone": [0, 0.0], "joins": [0, 0.0], "follows": [0, 0.0]}      # steps and m/s summed, by what the rules say
    while c.x - x0 < GOAL and t < most * GOAL:
        c.step(hall, DT, g)
        if getattr(c, "streams", None):
            q = inside[c.streams._state()[0]]
            q[0], q[1] = q[0] + 1, q[1] + float(c.v)
        hall.step(c.pose)
        t += DT
        if keep is not None:
            keep.append((c.pose, hall.p.copy(), hall.v.copy()))
        if kind == "walker":
            w = hall.near(hall.p - c.p)
            far = np.hypot(*w.T)
            own, far = (w @ c.u) / np.maximum(far, 1e-9), far - BODY - DISC
        else:
            far, own = gap(c.pose, hall.near(hall.p - [c.x, c.y]), way=True)
            own = own * c.v
        slow = abs(c.v) < 0.05
        back = back + DT * (c.v < -0.02)
        stood += slow * DT
        now = now + DT if slow else 0.0
        longest = max(longest, now)
        least = min(least, float(far.min()) if hall.n else math.inf)
        touch = {int(i) for i in np.flatnonzero(far < 0.0)}
        new = touch - was
        if events is not None and kind != "walker":
            co, si = math.cos(c.h), math.sin(c.h)
            for i in new:
                w = hall.near(hall.p[i] - [c.x, c.y])
                events.append(dict(t=round(t, 2), mine=bool(own[i] > 0.1), ahead=round(float(w[0] * co + w[1] * si), 2), left=round(float(w[1] * co - w[0] * si), 2), v=round(float(c.v), 2), w=round(float(c.w), 2),
                                   brakes=bool(c.brakes), plan=round(float(c.plan[1]), 2), late=bool(hall.late[i]), way=round(math.degrees(math.atan2(*hall.v[i][::-1]) - c.h)) % 360, fast=round(float(np.hypot(*hall.v[i])), 2)))
        mine = sum(own[i] > 0.1 for i in new)            # the chair drove at them; else they came at it: from the side, from behind, or while it stands
        hits, walked = hits + int(mine), walked + len(new) - int(mine)
        if c.v < -0.02:
            back_hits, back_walked = back_hits + int(mine), back_walked + len(new) - int(mine)
        was = touch | (was & {int(i) for i in np.flatnonzero(far < 0.05)})      # one that stays at it counts once
        by = {int(i) for i in np.flatnonzero(far < 0.2)} if c.v > 0.3 else set()
        close, beside = close + len(by - beside), by | (beside & {int(i) for i in np.flatnonzero(far < 0.3)})
        flow.append(float((hall.v * hall.want).sum() / max(1e-9, (hall.want ** 2).sum())))
    extra = {} if getattr(c, "streams", None) is None else dict(rules={n: sum(f[1] == n for f in c.streams.fired) for n in {f[1] for f in c.streams.fired}}, inside=inside)
    if hasattr(c, "handed"):
        extra |= dict(handed=c.handed, chimes=c.chimes, made_room=c.made_room, waited=c.waited, backed=c.backed, back=round(back, 1), back_hits=back_hits, back_walked=back_walked)
    return dict(**extra, done=bool(c.x - x0 >= GOAL), t=round(t, 1), pace=round(float((c.x - x0) / t), 3), stood=round(float(stood / t), 3), longest=round(float(longest), 1),
                least=round(least, 2), hits=hits, walked=walked, close=close, guarded=round(c.guarded * DT / t, 3), flow=round(float(np.mean(flow)), 3))
