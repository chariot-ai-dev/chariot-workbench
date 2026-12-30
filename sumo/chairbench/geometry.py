"""geometry: the chair's outline and limits, read from the chariot master's config/geometry, never copied here."""
import hashlib
import json
import math
from pathlib import Path

import yaml


def _box(cx, cy, heading, front, rear, side):
    c, s = math.cos(heading), math.sin(heading)
    return [(cx + dx * c - dy * s, cy + dx * s + dy * c) for dx, dy in ((front, side), (front, -side), (-rear, -side), (-rear, side))]


class Chair:
    """Poses are of the rear axle's middle (base_link), metres and radians, 0 = +x. The rules know the chair by the outline's centre."""

    def __init__(self, config, assumptions):
        config = Path(config)
        files = [config / "plant" / "chair_plant.geometry.json", config / "limits" / "safety_limits.json"]
        plant, limits = (json.loads(f.read_text()) for f in files)
        self.sha256 = {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in files}
        fp, drive = plant["footprint"], limits["driving"]
        self.front, self.rear, self.half = fp["front_m"], fp["rear_m"], fp["half_width_m"]
        self.clear = (drive["front_m"], drive["rear_m"], drive["side_m"])
        self.opening = limits["opening"]["min_width_m"]
        self.length, self.width = self.front + self.rear, 2 * self.half
        self.centre = (self.front - self.rear) / 2                 # m the outline's centre is ahead of the axle
        a = {k: float(v["value"]) for k, v in yaml.safe_load(Path(assumptions).read_text()).items()}
        from world import assumed                                  # chariot-intent's: braking and delay stand there and nowhere else
        a.update(decel_mps2=assumed.BRAKE, delay_s=assumed.DELAY)
        self.assumed = a
        self.speed, self.accel, self.decel = a["speed_mps"], a["accel_mps2"], a["decel_mps2"]
        self.turn_rate, self.turn_accel, self.delay = a["turn_rate_rps"], a["turn_accel_rps2"], a["delay_s"]

    def outline(self, x, y, heading):
        return _box(x, y, heading, self.front, self.rear, self.half)

    def clearance(self, x, y, heading, ahead=0.0):
        """The owner's driving box; AHEAD: longer by this at the front."""
        return _box(x, y, heading, self.clear[0] + ahead, self.clear[1], self.clear[2])


def body_box(b):
    """A body of the truth: x, y its centre."""
    return _box(b["x"], b["y"], b["heading"], b["length"] / 2, b["length"] / 2, b["width"] / 2)


def rect_box(r):
    x0, y0, x1, y1 = r
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def overlap(p, q):
    """How deep two convex polygons overlap, m (the least move that parts them); 0.0 when they do not."""
    least = math.inf
    for poly in (p, q):
        for i in range(len(poly)):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % len(poly)]
            n = math.hypot(x1 - x0, y1 - y0)
            ax, ay = (y0 - y1) / n, (x1 - x0) / n
            a, b = [ax * x + ay * y for x, y in p], [ax * x + ay * y for x, y in q]
            least = min(least, max(a) - min(b), max(b) - min(a))
            if least <= 0.0:
                return 0.0
    return least


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi
