"""follow: the pavement's middle as a line to drive along. A STAND-IN, not the chair's planner: it goes round nobody and nothing. It only
says where to; whether the chair may, the guards say (rider.py).

It reads STRIPS: [[(x, y), ...]], the middles of pavements, in points about a metre apart, whichever way they were drawn. Where a strip ends,
the ways on are the strips that begin there. The map leaves gaps where streets meet, and two kinds are closed: round a corner, and straight
over to where the pavement goes on. A gap over WIDE is a street: the chair crosses none by itself, so where the pavement also goes on
round the corner, that is the way; where it does not, the line goes over and the guards stop the chair before the kerb. A fork is an end with more than one way on. Straight on, unless the rider chose a side."""
import math

NAME = "stand-in, not our planner"
AHEAD = 10.0                           # m of line
SIGHT = 8.0                            # m: where a way goes is judged by its direction so far on
FORK, FIRST = 35.0, 60.0               # degrees: a way to the side from here on; one that begins more to the side than this is none
JOIN = 2.5                             # m between two ends that touch
WIDE = 12.0                            # m: from here on a gap is a street (in Town04 they are up to 9 m, or 18 m and more)
CORNER, OVER = 9.0, 32.0               # m: the widest gap that is closed round a corner, and straight on
START = 1.5                            # m from a strip at which the chair may begin


class Follower:
    def __init__(self, strips, start=START, over=OVER, ends="the pavement's middle ends", against=0.0):
        self.start, self.over, self.over_why = start, over, ends             # OVER: m, the widest gap that is closed
        self.against = against                                 # m that a strip may be farther away before one is taken against the way it was drawn
        self.strips = [s for s in map(_apart, strips) if len(s) > 2]
        self.ends = [(k, w) for k in range(len(self.strips)) for w in (1, -1)]             # W: the direction one leaves it there
        self.known, self.at = {}, None

    def begin(self, x, y, heading):
        """From here, in this direction. → None, or why not"""
        best = None
        for k, s in enumerate(self.strips):
            i = min(range(len(s)), key=lambda i: math.dist(s[i], (x, y)))
            for w in (1, -1):
                if not 0 <= i + w < len(s) or math.dist(s[i], (x, y)) > self.start:
                    continue
                off = abs(math.degrees(wrap(_to(s[i], s[i + w]) - heading)))
                cost = math.dist(s[i], (x, y)) + off / 60 + (self.against if w < 0 else 0.0)
                if off <= FIRST and (best is None or cost < best[0]):
                    best = cost, (list(s) if w > 0 else s[::-1], i if w > 0 else len(s) - 1 - i, (k, w))
        for end in self.ends if best is None else ():          # between two pieces: on the way from the one to the other
            if math.dist(self.strips[end[0]][-1 if end[1] > 0 else 0], (x, y)) > CORNER + 2.0:
                continue
            for q, to in self.ways(end).values():
                q = [self.strips[end[0]][-1 if end[1] > 0 else 0]] + q
                i = min(range(len(q) - 1), key=lambda i: math.dist(q[i], (x, y)))
                off = abs(math.degrees(wrap(_to(q[i], q[i + 1]) - heading)))
                cost = math.dist(q[i], (x, y)) + off / 60
                if math.dist(q[i], (x, y)) <= self.start and off <= FIRST and (best is None or cost < best[0]):
                    best = cost, (q, i, to)
        self.at = best and best[1]                             # (the points of this piece in our direction, which is next to us, its end)
        return None if best else "no pavement or road to follow here"

    def ways(self, end):
        """{"straight" | "left" | "right": (points, end)} from this END on; the only way is "straight"."""
        if end in self.known:
            return self.known[end]
        s = self.strips[end[0]][::end[1]]
        a, h, found = s[-1], _to(s[-3], s[-1]), []
        for k, w in self.ends:
            if k == end[0]:
                continue
            q = self.strips[k][::w]                            # entered at its other end
            d = math.dist(a, q[0])
            if d > self.over:
                continue
            aside, turn = wrap(_to(a, q[0]) - h), wrap(_to(q[0], q[2]) - h)
            if d <= JOIN:
                q = [p for p in q[:4] if (p[0] - a[0]) * math.cos(h) + (p[1] - a[1]) * math.sin(h) > 0.3] + q[4:]
                if abs(wrap(_to(a, q[0]) - h)) > math.radians(FIRST) or abs(turn) > math.radians(FIRST):
                    continue
            elif abs(aside) < math.radians(15) and abs(turn) < math.radians(25):
                q = _curve(a, ((a[0] + q[0][0]) / 2, (a[1] + q[0][1]) / 2), q[0]) + q[1:]
            elif d <= CORNER and aside * turn > 0 and math.radians(20) < abs(aside) < math.radians(70) and math.radians(60) < abs(turn) < math.radians(120):
                t = d * math.sin(turn - aside) / math.sin(turn)                            # where the two lines meet
                q = _curve(a, (a[0] + t * math.cos(h), a[1] + t * math.sin(h)), q[0]) + q[1:]
            else:
                continue
            gone, n = 0.0, 1
            while n < len(q) - 1 and gone < SIGHT:
                gone, n = gone + math.dist(q[n - 1], q[n]), n + 1
            off = math.degrees(wrap(_to(q[n - 1], q[n]) - h)) if n < len(q) else 0.0
            found.append((d, abs(off), off, (q, (k, w))))
        if any(f[0] < WIDE for f in found):
            found = [f for f in found if f[0] < WIDE]
        out = {}
        for d, size, off, to in sorted(found, key=lambda f: f[:2]):                        # the nearest of each side
            out.setdefault("straight" if size < FORK else "left" if off > 0 else "right", to)
        if len(out) == 1:
            out = {"straight": next(iter(out.values()))}
        self.known[end] = out
        return out

    def line(self, x, y, choice=None):
        """From the chair at (x, y): (the points ahead, the next fork {"in": metres, "ways": [...]} or None, whether a fork was passed since the
        last call, why the line ends early or None)."""
        pts, i, end = self.at
        while i + 1 < len(pts) and math.dist(pts[i + 1], (x, y)) <= math.dist(pts[i], (x, y)):
            i += 1
        while i and math.dist(pts[i - 1], (x, y)) < math.dist(pts[i], (x, y)):      # it has backed up: else the line, and so the plan, would begin before the chair
            i -= 1
        taken = False
        if i + 1 >= len(pts):
            ways = self.ways(end)
            to = ways.get(choice) or ways.get("straight")
            if to:
                taken, i = len(ways) > 1, 0
                pts, end = to[0], to[1]
                pts = [self.at[0][-1]] + pts
                if taken:
                    choice = None
        self.at = pts, i, end
        out, gone, fork, why = [pts[i]], 0.0, None, None
        back = pts[i - 1] if i else None                       # the line begins behind the chair: begun ahead, a plan in a bend starts beside it
        while gone < AHEAD:
            if i + 1 >= len(pts):
                ways = self.ways(end)
                if len(ways) > 1:
                    if fork:
                        break                                  # the second fork is for the next choice
                    fork = {"in": round(gone, 1), "ways": sorted(ways)}
                to = ways.get(choice) or ways.get("straight")
                if not to:
                    why = "a fork: choose left or right" if ways else self.over_why
                    break
                pts, end, i = [out[-1]] + to[0], to[1], 0
                choice = None if len(ways) > 1 else choice
            i += 1
            gone += math.dist(out[-1], pts[i])
            out.append(pts[i])
        return ([back] if back else []) + out, fork, taken, why


def _apart(strip):
    """Without points on top of each other."""
    out = list(strip[:1])
    for p in strip[1:]:
        if math.dist(p, out[-1]) > 0.4:
            out.append(p)
    return out


def _curve(a, mid, b):
    m = max(3, math.ceil(math.dist(a, b)))
    return [tuple((1 - q) ** 2 * a[i] + 2 * q * (1 - q) * mid[i] + q * q * b[i] for i in (0, 1)) for q in (j / m for j in range(1, m + 1))]


def _to(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
