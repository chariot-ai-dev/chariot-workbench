"""ground: the ground and what stands on it around the chair, FROM THE SIMULATOR'S TRUTH: points of a laser that sees every surface with its
class. It collects them in cells of 0.10 m that stay, because the ground does. A cell nobody has seen is unknown, and unknown is no way.

The place for the camera model's answer: another class with see(), height() and around() that fills these cells from the model, and says so in
SOURCE. Nothing else here or on the page asks where the ground comes from."""
import math
from collections import namedtuple

import numpy as np
from scipy.ndimage import binary_opening, distance_transform_edt      # here, not when first asked: loading it takes seconds, and the chair stops for that

CELL = 0.10                            # m
SIZE = 1200                            # cells: 120 m, moved with the chair
TALL = 0.30                            # m above the chair's ground: from here on a thing and no step
FIELD, KNOWN = 8.0, 1.3                # m around the chair that the map of the room reaches; m to which all ground must be known
MOVING = [12, 13, 14, 15, 16, 17, 18, 19]                                                         # classes that are no ground: people, vehicles
ROAD, WALK, PLANT = (1, 24), (2,), 9
NAMES = {3: "a building", 4: "a wall", 5: "a fence", 6: "a pole", 7: "a traffic light", 8: "a sign", 9: "a plant", 20: "an object", 21: "an object",
         28: "a guard rail"}

# [Shape] that block; [Shape] low steps; [(x, y, x, y, z, kind)] to draw; [Shape] that block a chair that drives itself: all but pavement
# FIELD(): the map of the room, only worked out when asked for, a function of (x, y) for arrays: m from there to the nearest thing, edge or car road
Seen = namedtuple("Seen", "shapes low lines alone field road cells", defaults=(False, None))      # ROAD: the chair is on a car road


class Truth:
    SOURCE = "from the simulator"

    def __init__(self, x, y):
        from world import margin
        from world.shapes import Shape, box
        self.margin, self.Shape, self.box = margin, Shape, box
        self.clear(x, y)

    def clear(self, x, y):
        self.x0, self.y0 = round(x / CELL) - SIZE // 2, round(y / CELL) - SIZE // 2
        self.top = np.full((SIZE, SIZE), np.nan, np.float32)
        self.thing, self.cls = np.zeros((SIZE, SIZE), np.uint8), np.zeros((SIZE, SIZE), np.uint8)

    def see(self, points, classes, x, y, z):
        """POINTS n x 3 and their CLASSES; the chair at x, y with the ground at z."""
        if max(abs(x / CELL - self.x0 - SIZE / 2), abs(y / CELL - self.y0 - SIZE / 2)) > SIZE / 2 - 100:
            self.clear(x, y)
        i, j = (np.floor(points[:, k] / CELL).astype(np.int64) - o for k, o in ((0, self.x0), (1, self.y0)))
        high = points[:, 2] - z
        ok = ~np.isin(classes, MOVING) & (high < self.margin.HEAD + self.margin.HEADROOM) & (i >= 0) & (j >= 0) & (i < SIZE) & (j < SIZE)
        tall = ok & (high >= TALL)
        self.thing[i[tall], j[tall]] = classes[tall]
        flat = np.flatnonzero(ok & (high < TALL))
        flat = flat[np.argsort(points[flat, 2], kind="stable")]          # the highest is written last
        at, h = (i[flat], j[flat]), points[flat, 2].astype(np.float32)
        old = self.top[at]
        new = np.isnan(old) | (h > old)
        at = at[0][new], at[1][new]
        self.top[at], self.cls[at] = h[new], classes[flat][new]

    def height(self, x, y, r=0.10):
        """The ground's height around (x, y), or None."""
        i, j, n = math.floor(x / CELL) - self.x0, math.floor(y / CELL) - self.y0, round(r / CELL)
        part = self.top[max(0, i - n):i + n + 1, max(0, j - n):j + n + 1]
        return float(np.nanmedian(part)) if part.size and not np.isnan(part).all() else None

    def is_road(self, x, y):
        """Whether (x, y) is on a car road."""
        i, j = math.floor(x / CELL) - self.x0, math.floor(y / CELL) - self.y0
        part = self.cls[max(0, i - 2):i + 3, max(0, j - 2):j + 3]
        return bool(part.size and np.isin(part, ROAD).mean() > 0.5)

    def around(self, x0, y0, x1, y1, alone=False, road=False):
        """Seen, in this box. ALONE: also what only a chair that drives itself keeps off. ROAD: it was taken onto a car road, and that is
        its way."""
        a, b = max(0, math.floor(x0 / CELL) - self.x0), max(0, math.floor(y0 / CELL) - self.y0)
        c, d = math.ceil(x1 / CELL) - self.x0, math.ceil(y1 / CELL) - self.y0
        top, thing, cls = self.top[a:c, b:d], self.thing[a:c, b:d], self.cls[a:c, b:d]
        ox, oy, m = a + self.x0, b + self.y0, self.margin
        shapes, low, lines, other = [], [], [], []
        unknown = np.isnan(top) & (thing == 0)
        what = np.where(thing > 0, thing.astype(int), np.where(unknown, 255, 0))
        for k, i, i2, p, q in _blocks(_solid(what)):
            pts = self.box((ox + i) * CELL, (oy + p) * CELL, (ox + i2) * CELL, (oy + q) * CELL)
            shapes.append(self.Shape("road", pts, 0.0, "unknown ground") if k == 255 else self.Shape("object", pts, m.UNSURE, NAMES.get(k, "an object")))
        on_road, walk, road = road, np.isin(cls, WALK), np.isin(cls, ROAD)
        if alone:
            free = walk | road if on_road else walk
            no = np.where((what > 0) | free, 0, np.where(road, 1, 2))
            edge = np.pad(free, 2)                             # only its border with the pavement: what lies behind that is farther
            edge = np.any([edge[2 + u:edge.shape[0] - 2 + u, 2 + v:edge.shape[1] - 2 + v] for u in range(-2, 3) for v in range(-2, 3)], axis=0)
            for k, i, i2, p, q in _blocks(np.where(edge, no, 0) if free.any() else no):
                pts = self.box((ox + i) * CELL, (oy + p) * CELL, (ox + i2) * CELL, (oy + q) * CELL)
                other.append(self.Shape("road", pts, m.UNSURE, "a car road" if k == 1 else "ground that is no pavement"))
        for turned in (False, True):
            t, th, wa, ro = (v.T if turned else v for v in (top, thing, walk, road))
            with np.errstate(invalid="ignore"):
                h = np.abs(t[1:] - t[:-1])
            free = (th[1:] == 0) & (th[:-1] == 0) & ~np.isnan(h)
            kind = np.where(free & (h > m.STEP_RIDER), 1, np.where(free & (h > m.STEP_ALONE), 2, 0))
            kind = np.where((kind == 0) & (wa[1:] & ro[:-1] | ro[1:] & wa[:-1]), 3, kind)
            for i in np.flatnonzero(kind.any(axis=1)):
                for k, p, q in _runs(kind[i]):
                    o1, o2 = (oy, ox) if turned else (ox, oy)
                    ends = [((o1 + i + 1) * CELL, (o2 + e) * CELL) for e in (p, q)]
                    if turned:
                        ends = [e[::-1] for e in ends]
                    z = float(np.nanmax(t[i:i + 2, p:q])) if k != 3 else float(np.nanmedian(t[i:i + 2, p:q]))
                    lines.append((*ends[0], *ends[1], z, k % 3))
                    if k == 1:
                        shapes.append(self.Shape("road", ends, m.UNSURE, "kerb, %.0f cm" % (100 * h[i, p:q].max())))
                    elif k == 2:
                        low.append(self.Shape("road", ends, 0.0, "low step"))
        return Seen(shapes, low, lines, other, lambda: self.field((x0 + x1) / 2, (y0 + y1) / 2, on_road),
                    self.is_road((x0 + x1) / 2, (y0 + y1) / 2), lambda known=None: self.cells((x0 + x1) / 2, (y0 + y1) / 2, on_road, known=known))

    def cells(self, x, y, road=False, reach=4.5, known=None):
        """For manoeuvre.search: (x and y of the corner, cell, what stands there, plants, where edges and steps are: the lower side of a step down, the
        higher of a step up). Unseen ground is in the way nearer than KNOWN m only: farther off it will be seen on the way there, and the guard asks."""
        n = round(reach / CELL)
        i, j = (min(max(math.floor(q / CELL) - o - n, 0), SIZE - 2 * n) for q, o in ((x, self.x0), (y, self.y0)))
        top, thing, cls = (g[i:i + 2 * n, j:j + 2 * n] for g in (self.top, self.thing, self.cls))
        own = self.height(x, y)
        edge = (thing == 0) & ~np.isnan(top) & ~np.isin(cls, WALK + ROAD if road else WALK)
        with np.errstate(invalid="ignore"):
            for t, th, e in ((top, thing, edge), (top.T, thing.T, edge.T)):
                step = (np.abs(t[1:] - t[:-1]) > self.margin.STEP_ALONE) & (th[1:] == 0) & (th[:-1] == 0)
                other = np.abs(t[1:] - own) > np.abs(t[:-1] - own)                             # the side that is not the chair's
                e[1:] |= step & other
                e[:-1] |= step & ~other
        what = _solid(thing.astype(int))                       # as the guard takes them, in around()
        blind = binary_opening(np.isnan(top) & (thing == 0), np.ones((3, 3)))
        at = np.arange(2 * n) + 0.5
        close = (at[:, None] + i + self.x0 - x / CELL) ** 2 + (at[None] + j + self.y0 - y / CELL) ** 2 < ((known or KNOWN) / CELL) ** 2
        return (i + self.x0) * CELL, (j + self.y0) * CELL, CELL, (what > 0) & (what != PLANT) | blind & close, what == PLANT, edge

    def field(self, x, y, road=False):
        """The room around (x, y) as a map. A car road or an edge counts 0.1 m nearer than a thing, as in margin's words. Unknown ground is no way
        close by; farther off, behind a corner, it is only not seen yet, and must not push the plan aside."""
        n = round(FIELD / CELL)
        i, j = (min(max(math.floor(q / CELL) - o - n, 0), SIZE - 2 * n) for q, o in ((x, self.x0), (y, self.y0)))
        top, thing, cls = (g[i:i + 2 * n, j:j + 2 * n] for g in (self.top, self.thing, self.cls))
        blind = binary_opening(np.isnan(top) & (thing == 0), np.ones((3, 3)))
        at = np.arange(2 * n) - n
        blind &= at[:, None] ** 2 + at[None] ** 2 < (KNOWN / CELL) ** 2
        edge = blind | (thing == 0) & ~np.isnan(top) & ~np.isin(cls, WALK + ROAD if road else WALK)
        with np.errstate(invalid="ignore"):
            for t, th, e in ((top, thing, edge), (top.T, thing.T, edge.T)):
                step = (np.abs(t[1:] - t[:-1]) > self.margin.STEP_ALONE) & (th[1:] == 0) & (th[:-1] == 0)
                e[1:] |= step
                e[:-1] |= step
        far = [distance_transform_edt(~b) * CELL - CELL / 2 - off if b.any() else np.full(b.shape, 9.0) for b, off in ((thing > 0, 0.0), (edge, 0.1))]
        room, x0, y0 = np.minimum(*far), i + self.x0, j + self.y0

        def ask(x, y):
            u, v = np.asarray(x) / CELL - 0.5 - x0, np.asarray(y) / CELL - 0.5 - y0                      # between the middles of the cells
            a, b = np.floor(u).astype(int), np.floor(v).astype(int)
            inside = (a >= 0) & (b >= 0) & (a < 2 * n - 1) & (b < 2 * n - 1)
            a, b = np.clip(a, 0, 2 * n - 2), np.clip(b, 0, 2 * n - 2)
            u, v = u - a, v - b
            r = (room[a, b] * (1 - u) + room[a + 1, b] * u) * (1 - v) + (room[a, b + 1] * (1 - u) + room[a + 1, b + 1] * u) * v
            return np.where(inside, r, 0.5)
        return ask


def _solid(what):
    """WHAT stands in each cell, and behind two cells of a thing's border just "an object": the chair meets the border first, and a bush seen leaf
    by leaf was hundreds of boxes, more than there is time for. A gap less than three cells wide is no way into it, and counts as inside."""
    def grown(a, n, outside):
        a = np.pad(a, n, constant_values=outside)
        return np.any([a[n + u:a.shape[0] - n + u, n + v:a.shape[1] - n + v] for u in range(-n, n + 1) for v in range(-n, n + 1)], axis=0)
    open_ = grown(~grown(what > 0, 1, False), 1, False)        # free places of three by three cells
    return np.where(grown(open_, 2, True), what, 20)           # what lies beyond the box is not known here: a border too


def _blocks(grid):
    """(value, from row, to row, from, to): rectangles of one value that cover all of GRID that is not 0; rows alike are one."""
    grid, out, open_ = np.asarray(grid), [], {}
    for i in range(len(grid)):
        now = {}
        for run in _runs(grid[i]) if grid[i].any() else ():
            now[run] = open_.pop(run, i)
        out += [(k, start, i, p, q) for (k, p, q), start in open_.items()]
        open_ = now
    return out + [(k, start, len(grid), p, q) for (k, p, q), start in open_.items()]


def _runs(row):
    """(value, from, to) of ROW's runs that are not 0."""
    cut = np.flatnonzero(np.diff(row)) + 1
    for p, q in zip(np.r_[0, cut], np.r_[cut, len(row)]):
        if row[p]:
            yield int(row[p]), int(p), int(q)
