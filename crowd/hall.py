"""hall: an airport hall with many people and one chair in it, without a simulator of pictures: some seconds a run, so that whole tables can be driven.

THE PEOPLE walk by the time left until they would touch each other, not by distance: the law that Karamouzas, Skinner and Guy found in recorded
crowds (Physical Review Letters 113, 238701, 2014), written here from its formula. Everybody has an own speed and keeps to an own direction. The
chair is to them five discs that cover its outline. LATE is the share of them who notice the chair only right before it: with a phone, a suitcase, a child.
THE HALL repeats: who leaves at one end comes in at the other, so the number of people a square metre stays. SCENES says who walks where.
THE CHIME: when the chair sounds it (chime), a share HEARS of the people makes room, the rest go on. How large that share is, nobody knows: an assumption.
THE CHAIR drives a straight way through it by one of the drivers (drivers.py). Everything is in metres and seconds; its outline is the real one's."""
import math

import numpy as np

HALF, FRONT, REAR = 0.32, 0.848, 0.159                  # the chair from the middle of its drive axle
DISC = 0.34                                             # … its half width, where a walker takes its place
DISCS = np.array([[FRONT - 0.15, 0.17, 0.21], [FRONT - 0.15, -0.17, 0.21], [0.15 - REAR, 0.17, 0.21], [0.15 - REAR, -0.17, 0.21], [(FRONT - REAR) / 2, 0, 0.36]])      # as people see it: (ahead, left, radius), its corners too
BODY = 0.22                                             # m, a person's half width as a circle
K, T0, TAU = 1.5, 3.0, 0.54                             # the law's strength and the time it looks ahead; s in which the own speed is taken up again
MOST, FASTER = 6.0, 1.3                                 # m/s² of a person; and times the own speed
LATE_T = 0.8                                            # s before touching at which who is late notices the chair
LONG, WIDE, GOAL = 30.0, 8.0, 24.0                      # m: the hall, and the chair's way in it
DT = 0.05
HEARD, BEHIND, AT_IT = 4.0, math.radians(120), 1.5      # m the chime reaches; a walker who has the chair farther round than this, and farther off than AT_IT m, does not think it is meant for them
ROOM = HALF + BODY + 0.35                               # m from the middle of the chair's way: out of it
MAKES, ASIDE, SOON = 3.0, 0.7, 1.5                      # s they make room; m/s to the side; s of their own walk that they look ahead: would it lead them into the way
# who walks where: (share, direction in rad or None: stands); walls: at both sides, else the hall repeats there too
SCENES = {"with": (((1.0, 0.0),), True), "against": (((1.0, math.pi),), True), "both": (((0.5, 0.0), (0.5, math.pi)), True),
          "across": (((0.5, math.pi / 2), (0.5, -math.pi / 2)), False),
          "streams": (((0.5, 0.0), (0.5, math.pi)), True), "busy": (((0.4, 0.0), (0.35, math.pi), (0.08, math.pi / 2), (0.07, -math.pi / 2), (0.10, None)), False),
          "mixed": (((0.35, 0.0), (0.25, math.pi), (0.15, math.pi / 2), (0.15, -math.pi / 2), (0.10, None)), False)}


BANDS = 4                                               # in "streams" and "busy": those who walk along the hall do it in so many streams side by side, one this way, one that


class Hall:
    def __init__(self, scene, density, seed=0, late=0.2, speed=(1.3, 0.2), notice=LATE_T, hears=0.0):
        self.g = g = np.random.default_rng(seed)
        ways, self.walls = SCENES[scene]
        n = self.n = round(density * LONG * WIDE)
        self.box = np.array([LONG, WIDE])
        which = np.repeat(np.arange(len(ways)), np.diff(np.round(np.cumsum([0.0] + [w[0] for w in ways]) * n).astype(int)))
        turn = np.array([w[1] if w[1] is not None else 0.0 for w in ways])[which]
        fast = np.clip(g.normal(*speed, n), 0.6, 1.9) * np.array([w[1] is not None for w in ways])[which]
        self.want = np.stack([np.cos(turn), np.sin(turn)], 1) * fast[:, None]
        self.late, self.notice = g.random(n) < late, notice      # NOTICE: s before touching; 0: never
        self.p = self._places(n)
        self.home = None                                 # the y they keep to
        if scene in ("streams", "busy"):
            wide, first = WIDE / BANDS, int(g.integers(2))      # a stream our way is at the chair's start or beside it, as it comes
            along = np.abs(self.want[:, 0]) > 0.1
            band = 2 * g.integers(BANDS // 2, size=n) + (first ^ (self.want[:, 0] < 0))
            y = -WIDE / 2 + (band + 0.15 + 0.7 * g.random(n)) * wide
            self.home = np.where(along, y, np.nan)
            self.p = self._places(n, self.home)
        self.v = self.want.copy()
        self.hears = np.random.default_rng([seed, 1]).random(n) < hears      # a person does or does not, every time. An own dice: with any share the crowd is the same, and who hears at 0.3 does at 0.6
        self.until, self.side, self.way = np.zeros(n), np.zeros(n), (0.0, 0.0, 0.0)      # steps they still make room; the m to the left of the chair's WAY (x, y, heading) where they go

    def _places(self, n, home=None):
        """Apart from each other and from the chair's start. HOME: the y of those who have one"""
        out = np.zeros((0, 2))
        apart = 0.9
        while len(out) < n:
            for _ in range(3000):
                if len(out) == n:
                    break
                q = self.g.random(2) * (self.box - [0, 0.6]) + [0, 0.3 - WIDE / 2]
                if home is not None and not math.isnan(home[len(out)]):
                    q[1] = home[len(out)]
                if math.hypot(q[0] - 2.35, q[1]) > 1.3 and (not len(out) or np.hypot(*self.near(out - q).T).min() > apart):
                    out = np.vstack([out, q])
            apart *= 0.9
        return out

    def near(self, d):
        """The shortest way in a hall that repeats."""
        d = d.copy()
        d[..., 0] -= LONG * np.round(d[..., 0] / LONG)
        if not self.walls:
            d[..., 1] -= WIDE * np.round(d[..., 1] / WIDE)
        return d

    def room(self, x, y):
        """m to the next wall, for the chair's planner. Without walls its way is still no wider: a person's escort would not wander off either."""
        return WIDE / 2 - np.abs(y)

    def _beside(self, p):
        """(m ahead, m to the left) of the chair's way when it last chimed, for the places P."""
        x, y, h = self.way
        w = self.near(p - [x, y])
        return w @ [math.cos(h), math.sin(h)], w @ [-math.sin(h), math.cos(h)]

    def _free(self, i, aside):
        """Whether person I has a free way to the side, to ASIDE m left of the chair's way: no wall and nobody in it."""
        (_,), (b,) = self._beside(self.p[i:i + 1])
        left = np.array([-math.sin(self.way[2]), math.cos(self.way[2])])
        to = self.p[i] + (aside - b) * left
        if self.walls and abs(to[1]) > WIDE / 2 - BODY - 0.05:
            return False
        w = np.delete(self.near(self.p - self.p[i]), i, 0)
        along = np.clip(w @ left, min(0.0, aside - b), max(0.0, aside - b))
        return not (np.hypot(*(w - along[:, None] * left).T) < 2 * BODY + 0.05).any()

    def chime(self, x, y, h):
        """The chair at (x, y), heading H, asks for room. Who hears it and is in its way, or about to walk into it, goes to the nearer side, or to the other one if only that
        is free. → how many do"""
        self.way, n = (x, y, h), 0
        d = self.near([x, y] - self.p)
        far = np.hypot(*d.T)
        turn = np.abs((np.arctan2(d[:, 1], d[:, 0]) - np.arctan2(self.v[:, 1], self.v[:, 0]) + math.pi) % (2 * math.pi) - math.pi)
        notice = self.hears & (far < HEARD) & ((turn < BEHIND) | (far < AT_IT) | (np.hypot(*self.want.T) < 0.1))
        (a, b), (a1, b1) = self._beside(self.p), self._beside(self.p + SOON * self.v)
        meant = notice & (np.maximum(a, a1) > -REAR) & ((np.abs(b) < ROOM) | (np.abs(b1) < ROOM) | (b * b1 < 0))
        for i in np.flatnonzero(meant):
            over = b1[i] - b[i]                          # who crosses goes on to the other side
            near = math.copysign(ROOM, over if abs(over) > 0.3 * SOON else b[i])
            self.side[i] = math.copysign(ROOM, b[i]) if abs(b[i]) >= ROOM else next((s for s in (near, -near) if self._free(i, s)), 0.0)
            self.until[i] = round(MAKES / DT) * (self.side[i] != 0.0)
            n += bool(self.side[i])
        return n

    def _wants(self):
        """The speed everybody wants now: who makes room goes to the side, and on along the chair's way as before; who has somebody there stays on their side of them."""
        makes = np.flatnonzero(self.until > 0)
        if not len(makes):
            return self.want
        out = self.want.copy()
        ahead, left = np.array([math.cos(self.way[2]), math.sin(self.way[2])]), np.array([-math.sin(self.way[2]), math.cos(self.way[2])])
        b = self._beside(self.p)[1]
        for i in makes:
            s = self.side[i]
            go = 0.0 if abs(b[i]) >= ROOM and b[i] * s > 0 else float(np.clip(2.0 * (s - b[i]), -ASIDE, ASIDE))
            w = np.delete(self.near(self.p - self.p[i]), i, 0)
            if go and ((np.hypot(*w.T) < 2 * BODY + 0.10) & (w @ left * go > 0)).any():
                go = 0.0
            out[i] = (self.want[i] @ ahead) * ahead + go * left
        self.until[makes] -= 1
        return out

    def step(self, chair=None):
        """CHAIR: (x, y, heading, m/s), or a walker (x, y, vx, vy, half) among them."""
        w, makes = self.near(self.p[None] - self.p[:, None]), self.until > 0
        a = push(w, self.v[:, None] - self.v[None], 2 * BODY).sum(1) + (self._wants() - self.v) / TAU
        if self.home is not None:
            a[:, 1] += np.where(np.isnan(self.home) | makes, 0.0, np.clip(0.5 * (self.home - self.p[:, 1]), -0.3, 0.3)) / TAU
        if chair is not None:
            if len(chair) == 4:
                x, y, h, v = chair
                c, s = math.cos(h), math.sin(h)
                at, u, r = np.stack([x + DISCS[:, 0] * c - DISCS[:, 1] * s, y + DISCS[:, 0] * s + DISCS[:, 1] * c], 1), np.array([v * c, v * s]), BODY + DISCS[:, 2]
            else:
                at, u, r = np.array([chair[:2]]), np.array(chair[2:4]), BODY + chair[4]
            f = push(self.near(at[None] - self.p[:, None]), (self.v - u)[:, None].repeat(len(at), 1), r, np.where(self.late, self.notice, np.inf)[:, None])
            a += np.take_along_axis(f, np.hypot(f[..., 0], f[..., 1]).argmax(1)[:, None, None].repeat(2, 2), 1)[:, 0]
        if self.walls:
            far = WIDE / 2 - np.abs(self.p[:, 1]) - BODY
            a[:, 1] -= np.sign(self.p[:, 1]) * 4.0 * np.exp(-far / 0.12)
        a += self.g.normal(0, 0.15, a.shape)
        n = np.hypot(a[:, 0], a[:, 1])
        a *= np.minimum(1.0, MOST / np.maximum(n, 1e-9))[:, None]
        self.v += a * DT
        n, most = np.hypot(self.v[:, 0], self.v[:, 1]), np.maximum(FASTER * np.hypot(self.want[:, 0], self.want[:, 1]), 0.5)
        self.v *= np.minimum(1.0, most / np.maximum(n, 1e-9))[:, None]
        self.p += self.v * DT
        self.p[:, 0] %= LONG
        if self.walls:
            self.p[:, 1] = np.clip(self.p[:, 1], -WIDE / 2 + BODY, WIDE / 2 - BODY)
        else:
            self.p[:, 1] = (self.p[:, 1] + WIDE / 2) % WIDE - WIDE / 2


def push(w, v, r, within=np.inf):
    """m/s² on one with the others at W from them and their own speed less the others' V, when R is touching; only if that is WITHIN so many s."""
    a, b, d2 = (v * v).sum(-1), (w * v).sum(-1), (w * w).sum(-1)
    d = np.sqrt(d2)
    self = d < 1e-9
    r = np.where(d < r, 0.99 * d, r)
    c = d2 - r * r
    disc = b * b - a * c
    hit = (b > 1e-6) & (disc > 1e-9) & ~self
    root = np.sqrt(np.where(hit, disc, 1.0))
    a_ = np.where(hit, a, 1.0)
    t = np.maximum(np.where(hit, (b - root) / a_, 1.0), 0.05)
    hit &= t < within
    size = np.where(hit, K * np.exp(-t / T0) / (a_ * t * t) * (2 / t + 1 / T0), 0.0)
    f = -size[..., None] * (v - (v * b[..., None] - w * a[..., None]) / root[..., None])
    close = np.where(self | (np.broadcast_to(within, d.shape) <= 0), 0.0, np.clip(0.10 - (d - r), 0, None) * 20.0) * (d < 2.0)          # nobody likes to stand skin to skin
    return f - close[..., None] * w / np.maximum(d, 1e-9)[..., None]


def gap(chair, p, way=False):
    """m between the chair's outline and the people at P (already the shortest way from its axle). WAY: and how much its own drive leads to them, −1 to 1"""
    c, s = math.cos(chair[2]), math.sin(chair[2])
    a, b = p[:, 0] * c + p[:, 1] * s, -p[:, 0] * s + p[:, 1] * c
    i, j = a - np.clip(a, -REAR, FRONT), b - np.clip(b, -HALF, HALF)
    far = np.hypot(i, j)
    return (far - BODY, i / np.maximum(far, 1e-9)) if way else far - BODY
