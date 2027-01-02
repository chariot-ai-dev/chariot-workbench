"""share: the pavement as a cost map, and the way on it shared with the people there instead of stopping for each of them.

THE MAP. Every place costs by the room it leaves to the nearest thing, kerb or car road; the slope of that cost pushes the chair to where there is
most room. Nothing holds it to the pavement's middle: the map's line only says which way is on.

THE OTHERS. The idea is the road's level-k game (metis-worlds, levelk): each side plays the best reply to what it takes the other to do, and what the
other does shows how it thinks. Here the moves are places: aside by so much, slower by so much. For each person near:
  keeps    goes on as now (level 0: has not seen the chair, or expects it to give way)
  replies  makes the way that is best for THEM against the chair's plan as they can see it: a step aside, or slower (level 1)
GIVES is the belief that they reply; it starts at PRIOR and follows what they do. The chair's plan is the best against both, each by its belief.
So it moves aside early by its own share, which shows them where it goes; one who gives way as well is passed without a stop; for one who does not
it goes round alone if there is room, and else slows down, and waits with some distance.

It proposes only. The words, the guard and the brake (rider.py) stand over it as before and know nothing of a belief.
Every number is a choice, tried on made people (tests/test_share.py), not measured on real ones."""
import math

import numpy as np

from course import MODES, Course

HORIZON, TICK = 5.0, 0.25              # s looked ahead, and of a step of it
SIDE, FINE = 1.4, 0.05                 # m: how far aside of the line, and the step of it
FAR_OFF, SWINGS = 3.0, 0.35            # m: from farther beside the line it plans as from there; and what it still goes outwards before it has turned
OTHERS = 0.45                          # m: … and another chair or a bicycle so far, or more
RIGHT = 0.4                            # what a metre to the left costs them besides: who meets keeps to the right, or both step the same way
LONG = 0.35                            # m: the chair is a disc of its half width, drawn out so far before and behind
ASIDE, SLOPE = 3, 0.7                  # steps of FINE in a TICK, and m aside per m ahead: how much it may slant. Its turning lets that change by one a tick
SPREAD = 0.6                           # m of room beside the chair up to which more is better
TIP = 0.08                             # m less of it for a front corner that swings out
SPARE = 0.12                           # m of it that it does not give up for anybody: its corners swing out, and an edge may be off
BLOCKED = 60.0                         # a second at a place where it cannot be
W_ON = 0.3                             # a second a metre off the line, squared: a pull, no hold
TURN = 0.02                            # what a change of the slant costs
W_ROOM, W_LATE, W_BEND, W_CHANGE, W_RIGHT = 3.0, 3.0, 1.2, 0.1, 0.25    # a second with no room; a metre behind the wish; (aside per ahead)²; off the last plan; the left
PACES = (1.0, 0.75, 0.5, 0.25, 0.0)    # of the wished speed; the lower ones only because of people
UP, DOWN = 0.6, 0.9                    # m/s²
NEAR, TOUCH = 0.8, 0.3                 # m between the bodies: from here on they cost; and are too near. The guard lets no less than 0.2
W_NEAR = 12.0                          # a second right beside a person
SEES = 9.0                             # m: people farther than this are for later
PRIOR, LEAST = 0.6, 0.05               # the belief that a person gives way, before they did anything; and that it never leaves
STEPS = np.array([-0.9, -0.6, -0.3, 0.0, 0.3, 0.6, 0.9])      # m aside: what a person may do
SLOWS = (1.0, 0.5)                     # … and of their speed
THEIR_STEP, THEIR_SLOW, OVER = 1.5, 4.0, 2.0       # people step aside sooner than they slow down. What a metre aside, squared, and half their speed cost them; s they take for it
COMMIT = 12.0                          # a second beside them on the other side than it has shown
SURE = 0.6                             # the filter's belief (course.py) from which on a step aside or a stop is one
UNSURE, LEARNS = 0.15, 1.5             # m/s: how exactly a step aside shows; how much a second of it tells at most (log odds)
LATER = 4.0                            # a second at most, for one who may keep on, at times until which the chair can still stop: it need not decide yet
AGREED = 0.5                           # s it may go on with a plan that counts on others; then it must still be able to stop
STOOD = 0.15                           # what it counts to be met while it stands, as part of meeting them at more than a walk's third
SOON = 2.2                             # s: only what they do so shortly before they meet tells anything; farther off nobody reacts yet
WALKS = 0.25                           # m/s: slower, a person stands


class Someone:
    def __init__(self, x, y, vx, vy, half, wheels=False):
        self.long = OTHERS if wheels else 0.0
        self.half, self.course = half, Course(x, y, vx, vy, wheels)
        self.x, self.y, self.v, self.was = x, y, np.array([vx, vy]), self.course.base
        self.gives, self.told, self.soon = PRIOR, None, False  # TOLD: the reply expected of them
        self.side = 0                                          # -1: the chair passes to the right of them as it goes, 1: to the left, 0: not said

    def see(self, x, y, dt):
        """Where they were measured now, and what that says of them."""
        self.course.see(x, y, dt)
        (self.x, self.y), self.v, self.was = self.course.at[:2], self.course.at[2:], self.course.base
        fast = np.hypot(*self.was)
        changed, how = self.course.aside()
        if self.told is not None and fast > WALKS and self.soon:
            u = self.was / fast
            aside, slower = abs(u[0] * self.v[1] - u[1] * self.v[0]), max(0.0, fast - u @ self.v)
            a, s = abs(self.told[0]), self.told[1] * (aside < 0.2)
            if a > 0.1 or s > 0.1 or aside > 0.2:              # they were expected to do something that one can see, or do it
                less = max(0.0, a - aside) ** 2 + max(0.0, s - slower) ** 2
                says = (aside ** 2 + (slower if s > 0.1 else 0.0) ** 2 - less) / UNSURE ** 2      # over 0: they make way
                p = 1 / (1 + (1 - self.gives) / self.gives * math.exp(-dt * max(-LEARNS, min(LEARNS, says))))
                self.gives = max(LEAST, min(1 - LEAST, p))
            if how != "on" and changed > SURE:                 # they have left their way
                self.gives += max(0.0, min(1 - LEAST, changed) - self.gives) * min(1.0, dt / 0.4)      # not at once: one bad measurement is no step

    def ways(self, t):
        """Their moves over the times T: (the places [move, time, 2], what each costs them, (aside, slower) in m/s of each). The first is what they
        are seen to do now, a step aside too, if that is what they are about."""
        fast = float(np.hypot(*self.v))
        n = float(np.hypot(*self.was))
        u = self.was / n if n > WALKS else None
        left = np.array([-u[1], u[0]]) if u is not None else None
        changed, how = self.course.aside()
        on = self.course.ways(t)[MODES.index(how) if changed > SURE else 0]
        out, cost, told = [], [], []
        for f in SLOWS if fast > WALKS else (1.0,):
            for a in STEPS if left is not None else (0.0,):
                part = np.minimum(t / OVER, 1.0)
                at = on[0] + (on - on[0]) * f
                if left is not None:
                    at = at + left * (a * part)[:, None]
                out.append(at)
                cost.append(THEIR_STEP * a * a + RIGHT * max(a, 0.0) + THEIR_SLOW * (1 - f) * 2)
                told.append((a / OVER, fast * (1 - f)))
        return np.array(out), np.array(cost), told


class Share:
    def __init__(self, half, front, rear):
        self.half, self.long = half, max(LONG, (front + rear) / 2 - half)
        self.tip = (front + rear) / 2                          # from the middle to the front corners
        self.people, self.last, self.at = [], None, None       # LAST: (its places by time, its aside by place) of the plan before
        self.out = self.touch = None

    def forget(self):
        self.people, self.last, self.at, self.out = [], None, None, None

    def plan(self, line, x, y, h, v, wish, field, movers, dt):
        """The chair's middle at (x, y), heading H, at V m/s; LINE [(x, y)] the way on; WISH m/s; FIELD(x, y) → m of room there, for arrays; MOVERS
        [(x, y, vx, vy, half width[, on wheels])]. → (the line to drive, m/s, the person it is for or None)."""
        self._see(movers, dt)
        t = np.arange(0.0, HORIZON + 1e-6, TICK)
        p, along = _even(line)
        k0 = int(np.argmin(np.hypot(p[:, 0] - x, p[:, 1] - y)))
        n0 = _left(p)[k0]
        d0 = float((np.array([x, y]) - p[k0]) @ n0)
        d0 = max(-FAR_OFF, min(FAR_OFF, d0))
        cells = math.ceil(max(SIDE, abs(d0) + SWINGS) / FINE - 1e-6)      # the map reaches to where the chair is, and where it swings out to
        d = FINE * np.arange(-cells, cells + 1)
        slant = math.tan(max(-0.9, min(0.9, math.remainder(h - math.atan2(-n0[0], n0[1]), 2 * math.pi))))
        us = [q for q in self.people if math.hypot(q.x - x, q.y - y) < SEES]
        mine = self._shown(p, along, along[k0], d0, v, wish, t)
        guesses = []
        for q in us:
            at, cost, told = q.ways(t)
            room = field(at[..., 0], at[..., 1])
            theirs = cost + (np.clip(0.25 - room, 0, 0.25) * 4 * 20 * TICK).sum(1) + self._beside(at, mine[None], q.half).sum(1) * TICK
            i, still = int(np.argmin(theirs)), int(np.argmin(cost))
            q.told = told[i] if told[i] != told[still] else (0.0, 0.0)
            apart = np.hypot(*(at[still] - mine).T)
            q.soon = bool(apart[t <= SOON].min() < 1.5)
            if np.hypot(*q.was) > WALKS and q.was @ np.array([n0[1], -n0[0]]) < -0.7 * np.hypot(*q.was):      # comes towards it
                q.side = q.side or -1                          # on wheels: both keep to the right. People on foot step where they like
            guesses.append((q, at[still], at[i]))
        best = None
        for f in PACES if us else PACES[:1]:
            s = along[k0] + _pace(v, f * wish, t)
            row = self._way(p, along, s, d, d0, round(slant * v * TICK / FINE), t, field, guesses, v / DOWN + 0.5)
            total = row[0] + W_LATE * (_pace(v, wish, t)[-1] - (s[-1] - along[k0]))
            total -= row[4]                                    # only what people cost chooses the pace: a narrow place ahead is no reason to stand
            total += self._way_out(p, along, s, row[1], v, f * wish, t, guesses)
            if self.out and us:
                total += 0.3 * abs(f - self.out[1])            # it does not waver between two that are alike
            if best is None or total < best[0]:
                best = total, f, s, *row[1:4]
        _, f, s, aside, whose, self.touch = best                # TOUCH: after how many m it is too narrow with nobody there, or None
        q = np.stack([np.interp(s, along, p[:, i]) for i in (0, 1)], 1)
        n = _left(p)
        n = np.stack([np.interp(s, along, n[:, i]) for i in (0, 1)], 1)
        path = q + n * aside[:, None]
        self.last, self.out = path, (s, f)
        for g, keeps, _ in guesses:                            # who comes towards it is met on the right, unless the plan had to choose the left
            w, along_n = path - keeps, np.stack([n[:, 1], -n[:, 0]], 1)
            i = int(np.argmin(np.hypot(*w.T)))
            if float(np.hypot(*g.was)) < WALKS or float(g.was @ along_n[i]) > -0.5 * float(np.hypot(*g.was)):
                g.side = 0
            elif abs(float(w[i] @ n[i])) > 0.3:
                g.side = 1 if float(w[i] @ n[i]) > 0 else -1
        self.d = (s, aside)
        way = [tuple(path[0])]
        for a in path[1:]:
            if math.dist(a, way[-1]) > 0.05:
                way.append(tuple(a))
        rest = np.flatnonzero(along > s[-1] + 0.5)              # behind what is planned: on along the line, still as far aside
        way += [tuple(p[i] + _left(p)[i] * aside[-1]) for i in rest]
        return way, f * wish, whose if f < 1.0 else None

    # ── inside ──
    def _see(self, movers, dt):
        old, self.people = self.people, []
        for x, y, vx, vy, half, *wheels in movers:             # their speed only for one just met: from then on what is measured says it
            q = min(old, key=lambda q: math.hypot(q.x + q.v[0] * dt - x, q.y + q.v[1] * dt - y), default=None)
            if q is not None and math.hypot(q.x + q.v[0] * dt - x, q.y + q.v[1] * dt - y) < 0.5:
                old.remove(q)
                q.see(x, y, dt)
            else:
                q = Someone(x, y, vx, vy, half, *wheels)
            self.people.append(q)

    def _shown(self, p, along, s0, d0, v, wish, t):
        """Where a person takes the chair to be over the times T: along its last plan, and before there was one straight on beside the line."""
        s = s0 + _pace(v, max(v, 0.5 * wish), t)
        aside = np.interp(s, *self.d) if self.last is not None else np.full(len(t), d0)
        n = _left(p)
        return np.stack([np.interp(s, along, p[:, i]) + np.interp(s, along, n[:, i]) * aside for i in (0, 1)], 1)

    def _beside(self, a, b, half, u=None, who=None):
        """What a second costs with the middles at A and B: nothing from NEAR on. U: the chair's direction, for its length."""
        w = a - b
        if u is None:
            far = np.hypot(w[..., 0], w[..., 1]) - self.half - half - 0.1
        else:
            ahead, aside = w[..., 0] * u[..., 0] + w[..., 1] * u[..., 1], w[..., 0] * u[..., 1] - w[..., 1] * u[..., 0]
            c, i = 0.0, 0.0
            if who is not None and who.long:                   # the other is long too, along their way
                n = max(1e-6, float(np.hypot(*who.was)))
                c, i = (who.long * np.abs(u[..., 0] * who.was[a] + e * u[..., 1] * who.was[1 - a]) / n for a, e in ((0, 1), (1, -1)))
            far = np.hypot(np.maximum(np.abs(ahead) - self.long - c, 0.0), np.maximum(np.abs(aside) - i, 0.0)) - self.half - half
        return W_NEAR * np.clip((NEAR - far) / NEAR, 0, 1) ** 2 + BLOCKED * np.clip((TOUCH - far) / TOUCH, 0, 1.5) ** 2

    def _way_out(self, p, along, s, aside, v, to, t, guesses):
        """What it costs when nobody gives way after all, and the chair goes on with this plan for AGREED s and then stops."""
        if not guesses:
            return 0.0
        then = min(max(to, v - DOWN * AGREED), v + UP * AGREED)
        was, s = s, np.where(t < AGREED, s, np.interp(AGREED, t, s) + _pace(then, 0.0, np.maximum(t - AGREED, 0.0)))
        n = _left(p)
        q, m = (np.stack([np.interp(s, along, a[:, i]) for i in (0, 1)], 1) for a in (p, n))
        at = q + m * np.interp(s, was, aside)[:, None]
        u = np.stack([m[:, 1], -m[:, 0]], 1)
        fast = np.where(t < AGREED, then, np.maximum(0.0, then - DOWN * (t - AGREED)))
        part = np.clip(fast / 0.3, STOOD, 1.0) * (t <= 2.5)      # what it does itself, for every pace over the same time
        return sum(float((self._beside(at, keeps, g.half, u, g) * part).sum()) for g, keeps, _ in guesses) * TICK

    def _way(self, p, along, s, d, d0, slant, t, field, guesses, still):
        """The cheapest places aside over the times T at the pace S. → (cost, aside by time, who costs most, after how many m it is too narrow with
        nobody there, the cost with nobody there). STILL: s from which on it could stand, if by then they do not give way"""
        n = _left(p)
        q, m = (np.stack([np.interp(s, along, a[:, i]) for i in (0, 1)], 1) for a in (p, n))
        at = q[:, None] + m[:, None] * d[None, :, None]
        u = np.stack([m[:, 1], -m[:, 0]], 1)[:, None]
        # the room of the middle's circle and, for every slant, of the two front corners: in a turn they swing out. They
        # must not touch; the comfort is the middle's, or it weaves
        ms = np.arange(-ASIDE, ASIDE + 1)
        tan = np.clip(ms[None] * FINE / np.maximum(np.diff(s, prepend=s[0]), 0.05)[:, None], -SLOPE, SLOPE)[..., None]
        ahead = (u[:, None, 0] + tan * m[:, None]) / np.hypot(1.0, tan)                                # [time, slant, 2]
        left = np.stack([-ahead[..., 1], ahead[..., 0]], -1)
        middle = (field(at[..., 0], at[..., 1]) - self.half)[:, None]
        room = np.broadcast_to(middle, (len(s), len(ms), len(d)))
        for side in (-self.half, self.half):
            tip = at[:, None] + (ahead * self.tip + left * side)[:, :, None]
            room = np.minimum(room, field(tip[..., 0], tip[..., 1]))
        tight = (BLOCKED * np.clip((SPARE - np.minimum(middle, room + TIP)) / SPARE, 0, 3) ** 2 + W_ROOM * np.clip((SPREAD - middle) / SPREAD, 0, 1) ** 2) * TICK
        cost = W_RIGHT * np.clip(d, 0, None) + W_ON * np.broadcast_to(d, at.shape[:2]) ** 2
        if self.last is not None:
            cost = cost + W_CHANGE * np.abs(d - np.interp(s, *self.d)[:, None])
        worst, who = 0.0, None
        parts = []
        for g, keeps, replies in guesses:
            c = self._beside(at, keeps[:, None], g.half, u, g)
            may = np.where(t[:, None] > still, 1 - g.gives, max(0.8, 1 - g.gives))      # the belief buys time, never nearness
            c = may * np.where(t[:, None] > still, np.minimum(c, LATER), c) + g.gives * self._beside(at, replies[:, None], g.half, u, g)
            if g.side and g.long:                                         # the side it has shown them: another only if that one is shut
                w = at - keeps[:, None]
                by = np.abs((w * u).sum(-1)) < 1.0
                c = c + COMMIT * by * ((w * m[:, None]).sum(-1) * g.side < 0.0)
            parts.append((g, c))
        cost = np.stack([cost + sum(c for _, c in parts), cost][:2 if parts else 1]) * TICK      # both at once: with them, and with nobody there
        # over the times, by the place and the slant: the chair turns first, and then gets aside
        total = np.full((len(cost), len(ms), len(d)), 1e6)
        total[:, max(-ASIDE, min(ASIDE, slant)) + ASIDE] = np.where(np.abs(d - d0) <= FINE / 2 + 1e-9, 0.0, 1e6)
        back = []
        for k in range(1, len(s)):
            ds = s[k] - s[k - 1]
            most = max(1 if ds >= 0.05 else 0, int(SLOPE * ds / FINE))   # slower, the same slant is less aside in a tick
            wide = np.pad(total, ((0, 0), (1, 1), (0, 0)), constant_values=1e6)
            three = np.stack([wide[:, :-2] + TURN, wide[:, 1:-1], wide[:, 2:] + TURN])                  # it slanted by one less, as much, one more
            i = np.argmin(three, 0)
            came, new = np.take_along_axis(three, i[None], 0)[0], np.full_like(total, 1e6)
            for a, m in enumerate(ms):
                m = max(-most, min(most, int(m)))
                lo, hi = max(0, m), len(d) + min(0, m)
                new[:, a, lo:hi] = came[:, a, lo - m:hi - m] + cost[:, k, lo:hi] + tight[k, a, lo:hi] + W_BEND * (m * FINE) ** 2 / max(ds, 0.05)
            back.append((i, most))
            total = new
        ways = []
        for b, end in enumerate(total):
            a, j = map(int, np.unravel_index(int(np.argmin(end)), end.shape))
            least, js, free = float(end[a, j]), [j], []
            for k, (i, most) in reversed(list(enumerate(back, 1))):
                free.append(float(room[k, a, j]))
                j -= max(-most, min(most, int(ms[a])))
                a += int(i[b, a, j]) - 1
                js.append(j)
            ways.append((least, js[::-1], next((float(s[k] - s[0]) for k, r in enumerate(free[::-1], 1) if r < 0.0), None)))
        (least, js, _), (bare, _, touch) = ways[0], ways[-1]
        for g, c in parts:
            c = float(c[np.arange(len(s)), js].sum())
            if c >= worst:
                worst, who = c, g
        return least, d[js], who, touch, bare


def _pace(v, to, t):
    """m gone after T seconds from V to the speed TO."""
    a = UP if to > v else DOWN
    k = abs(to - v) / a
    return np.where(t < k, v * t + 0.5 * math.copysign(a, to - v) * t * t, 0.5 * (v + to) * k + to * (t - k))


def _even(line):
    """LINE in points 0.25 m apart, bent softly, and the metres along it."""
    a = np.array(line, float)
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(a, axis=0).T))]
    keep = np.r_[True, np.diff(s) > 1e-6]
    a, s = a[keep], s[keep]
    along = np.arange(0.0, max(s[-1], 0.5) + 1e-6, 0.25)
    p = np.stack([np.interp(along, s, a[:, i]) for i in (0, 1)], 1)
    more = HORIZON * 1.5                                       # its end goes straight on: how far it may drive is not said here
    u = p[-1] - p[-2]
    u = u / np.hypot(*u)
    p = np.concatenate([p, p[-1] + u * np.arange(0.25, more, 0.25)[:, None]])
    return p, 0.25 * np.arange(len(p))


def _left(p):
    g = np.gradient(p, axis=0)
    g = np.stack([np.convolve(np.pad(g[:, i], 3, "edge"), np.ones(7) / 7, "valid") for i in (0, 1)], 1)
    g /= np.hypot(g[:, 0], g[:, 1])[:, None]
    return np.stack([-g[:, 1], g[:, 0]], 1)
