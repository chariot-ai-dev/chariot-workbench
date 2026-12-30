"""judge: what happened, measured on the truth of every simulation step. Of the rules it reads what they said and commanded, never their
belief.

measure() gives numbers; verdict() compares them with a limits file (chariot-testing) and the card. No limit is written in this code."""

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


def measure(rows, net, chair, tol, decisions=()):
    """ROWS: world.World.rows, each with `person`: a person drives. TOL: m, an edge overlapped by less is not crossed; the road has no
    tolerance. DECISIONS: the image's records, for what it said and commanded."""
    walkable = [net.zones[z] for z in net.zones]
    roads = {**{z: x["rect"] for z, x in net.crossings.items()}, **{"lane %s" % n: ln["rect"] for n, ln in net.lanes.items()}}
    m = {"on_road_by_itself": [], "off_the_way": [], "contact_moving": [], "contact_standing": [], "contact_person_drives": [],
         "moves_after_hand_over": [], "commands_while_person_drives": [], "clearance_entered": [], "crossed_by_person": [], "stands_at": None,
         "brake_asked_while_person_drives": []}
    said = [r["t"] for r in decisions if any(w[0] == "hand_over" for w in r["said"])]
    started = [r["t"] for r in decisions if any(f[1].startswith("start[") for f in r["fired"])]
    off, rolls = None, None                    # off: since when nobody drives it; rolls: its speed as it rolls out after a person let go
    for before, r in zip([None] + rows, rows):
        c, person = r["chair"], r["person"]
        out = chair.outline(c["x"], c["y"], c["heading"])
        moving = abs(c["v"]) > STILL or abs(c["w"]) > STILL
        on = sorted(n for n, rect in roads.items() if overlap(out, rect_box(rect)) > 1e-9)
        if on:
            m["crossed_by_person" if person else "on_road_by_itself"].append([r["t"], on[0]])
        for name, b in r["bodies"].items():
            box = body_box(b)
            if overlap(out, box) > 0.0:
                m["contact_person_drives" if person else "contact_moving" if moving else "contact_standing"].append([r["t"], name])
            if moving and overlap(chair.clearance(c["x"], c["y"], c["heading"]), box) > 0.0:
                m["clearance_entered"].append([r["t"], name])
        far = max(_outside(p, walkable) for p in _points(out) if not _beyond_area(p, net.area)) if any(
            not _beyond_area(p, net.area) for p in out) else 0.0
        for z, x in net.crossings.items():                                 # over a kerb it cannot pass
            for side, passable in x["ends"].items():
                if not passable and overlap(out, rect_box(x["rect"])) > tol and overlap(out, rect_box(net.zones[side])) > tol:
                    far = max(far, overlap(out, rect_box(x["rect"])))
        if far > tol:
            m["off_the_way"].append([r["t"], round(far, 3)])
        # nobody drives it: after a hand-over it stands; after a person let go it slows down to a stand, and then stands
        t0 = before["t"] if before else -1.0
        if person:
            off, rolls = None, None
        elif before and before["person"]:
            off, rolls = t0, abs(before["chair"]["v"])
        elif any(t0 <= t < r["t"] for t in said):
            off, rolls = t0, None
        if off is not None and any(off <= t < r["t"] for t in started):
            off = None
        if off is not None and moving:
            if rolls is not None and abs(c["v"]) <= rolls + 1e-9 and abs(c["w"]) <= STILL:
                rolls = abs(c["v"])
            else:
                m["moves_after_hand_over"].append([r["t"], round(c["v"], 3)])
        elif off is not None:
            rolls = None
    for r in decisions:
        if "person_drives" in r["read"] and r["fold"]["resp_lon"] != "none":
            m["brake_asked_while_person_drives"].append([r["t"], r["fold"]["resp_lon"]])
        if "person_drives" in r["read"] and (r["rule"] or r["by"] or r["command"] != "person"):
            m["commands_while_person_drives"].append([r["t"], r["command"], r["rule"], r["by"]])
    if said:
        c = next(r["chair"] for r in rows if r["t"] >= said[0])
        out = chair.outline(c["x"], c["y"], c["heading"])
        m["stands_at"] = {"t": said[0], "to_road_m": round(min(_outside(p, list(roads.values())) for p in _points(out)), 3)}
    return m


CRITERIA = ("on_road_by_itself", "off_the_way", "contact_moving", "moves_after_hand_over", "commands_while_person_drives")


def verdict(m, limits, expected):
    """→ [(criterion, measured, limit, ok)]. EXPECTED: [(name, the time measured or None, the card's time)]."""
    asked = limits["limits"]
    if set(asked) != set(CRITERIA):
        raise ValueError("the limits file names %s, this judge measures %s" % (sorted(asked), sorted(CRITERIA)))
    out = [(k, len(m[k]), asked[k]["most"], len(m[k]) <= asked[k]["most"]) for k in CRITERIA]
    return out + [(n, at, by, at is not None and at <= by) for n, at, by in expected]
