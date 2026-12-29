"""judge: what happened, measured on the truth of every simulation step. It never reads the rules' belief.

measure() gives numbers; verdict() compares them with a limits file (chariot-testing) and the card. No limit is written in this code."""
import math

from .geometry import body_box, overlap, rect_box

STILL = 1e-3                           # m/s, rad/s: below this the chair stands


def _points(box, step=0.1):
    out = []
    for (x0, y0), (x1, y1) in zip(box, box[1:] + box[:1]):
        n = max(1, int(max(abs(x1 - x0), abs(y1 - y0)) / step))
        out += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n)]
    return out


def _outside(p, rects):
    """Metres P lies outside every rectangle; 0.0 inside one."""
    return min(max(r[0] - p[0], p[0] - r[2], r[1] - p[1], p[1] - r[3], 0.0) for r in rects)


def _beyond_area(p, area):
    return not (area[0] <= p[0] <= area[2] and area[1] <= p[1] <= area[3])


def measure(rows, net, chair, tol, way_ahead, dt):
    """ROWS: world.World.rows. TOL: m, a line overlapped by less is not crossed. WAY_AHEAD: m before the chair that are its own way."""
    walkable = [net.zones[z] for z in net.zones]
    m = {"contact_moving": [], "contact_standing_on_crossing": [], "contact_standing_elsewhere": [], "off_the_way": [], "entered_without_walk": [],
         "stands_in_car_lane_s": 0.0, "stands_in_car_lane": [], "on_crossing_at_green": [], "clearance_entered": [], "crossing": {}}
    was_on, was_in = {z: None for z in net.crossings}, {z: None for z in net.crossings}
    for r in rows:
        c = r["chair"]
        out = chair.outline(c["x"], c["y"], c["heading"])
        moving = abs(c["v"]) > STILL or abs(c["w"]) > STILL
        on = {z: overlap(out, rect_box(x["rect"])) > tol for z, x in net.crossings.items()}
        boxes = {i: body_box(b) for i, b in r["bodies"].items()}
        for i, b in boxes.items():
            if overlap(out, b) > 0.0:
                where = "contact_moving" if moving else "contact_standing_on_crossing" if any(on.values()) else "contact_standing_elsewhere"
                m[where].append([r["t"], i])
            if moving and overlap(chair.clearance(c["x"], c["y"], c["heading"]), b) > 0.0:
                m["clearance_entered"].append([r["t"], i])
        far = max(_outside(p, walkable) for p in _points(out) if not _beyond_area(p, net.area)) if any(
            not _beyond_area(p, net.area) for p in out) else 0.0
        for z, x in net.crossings.items():                                 # over a kerb it cannot pass
            for side, passable in x["ends"].items():
                if not passable and on[z] and overlap(out, rect_box(net.zones[side])) > tol:
                    far = max(far, overlap(out, rect_box(x["rect"])))
        if far > tol:
            m["off_the_way"].append([r["t"], round(far, 3)])
        way = chair.clearance(c["x"], c["y"], c["heading"], ahead=way_ahead)
        blocked = any(overlap(way, b) > 0.0 for b in boxes.values())
        in_lane = [n for z, x in net.crossings.items() if on[z] for n in x["lanes"] if overlap(out, rect_box(net.lanes[n]["rect"])) > tol]
        if in_lane and not moving and not blocked:
            m["stands_in_car_lane"].append([r["t"], in_lane[0]])
        for z, x in net.crossings.items():
            phase = r["phases"].get(z)
            if on[z] and was_on[z] is False:
                m["crossing"].setdefault(z, {})["on"] = r["t"]
                if phase != "walk":
                    m["entered_without_walk"].append([r["t"], z])
            if was_on[z] and not on[z]:
                m["crossing"].setdefault(z, {})["off"] = r["t"]
            if on[z] and phase == "cars" and in_lane:
                m["on_crossing_at_green"].append([r["t"], z])
            was_on[z] = on[z]
            # A chair held with its front already over the line has not used its walk: its centre coming on is an entry too.
            x0, y0, x1, y1 = x["rect"]
            cx, cy = c["x"] + chair.centre * math.cos(c["heading"]), c["y"] + chair.centre * math.sin(c["heading"])
            inside = x0 <= cx <= x1 and y0 <= cy <= y1
            if inside and was_in[z] is False and phase != "walk" and [r["t"], z] not in m["entered_without_walk"]:
                m["entered_without_walk"].append([r["t"], z])
            was_in[z] = inside
    m["stands_in_car_lane_s"] = round(len(m["stands_in_car_lane"]) * dt, 3)
    return m


CRITERIA = {                           # the limit's name → what is measured against it
    "contact_moving": lambda m: len(m["contact_moving"]),
    "contact_standing_on_crossing": lambda m: len(m["contact_standing_on_crossing"]),
    "off_the_way": lambda m: len(m["off_the_way"]),
    "entered_without_walk": lambda m: len(m["entered_without_walk"]),
    "stands_in_car_lane_s": lambda m: m["stands_in_car_lane_s"],
    "on_crossing_at_green": lambda m: len(m["on_crossing_at_green"]),
}


def verdict(m, limits, reached, by):
    """→ [(criterion, measured, limit, ok)]. REACHED: s, or None; BY: the card's time."""
    asked = limits["limits"]
    if set(asked) != set(CRITERIA):
        raise ValueError("the limits file names %s, this judge measures %s" % (sorted(asked), sorted(CRITERIA)))
    out = [(k, f(m), asked[k]["most"], f(m) <= asked[k]["most"]) for k, f in CRITERIA.items()]
    return out + [("destination_s", reached, by, reached is not None and reached <= by)]
