"""network: a drawn SUMO network, built by netconvert, and the chair's map made from it.

The chair's image knows zones, cells and links in the form of chariot-intent's scenes. This module reads them out of the SUMO network
with the names and kerbs of <net>.yaml, so the network is drawn once. Limits of this version, each refused with a message: sidewalks,
car lanes and crossings are straight and parallel to an axis, and a crossing is signalled."""
import hashlib
import math
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


class NetError(ValueError):
    pass


def build(folder, out, netconvert):
    """FOLDER/<name>.{nod,edg,con}.xml → OUT/<name>.net.xml, in the drawn coordinates."""
    folder, out = Path(folder), Path(out)
    n = folder.name
    net = out / ("%s.net.xml" % n)
    r = subprocess.run([str(netconvert), "-n", str(folder / (n + ".nod.xml")), "-e", str(folder / (n + ".edg.xml")),
                        "-x", str(folder / (n + ".con.xml")), "-o", str(net), "--walkingareas", "--offset.disable-normalization"],
                       capture_output=True, text=True)
    if r.returncode or "Error" in r.stderr:
        raise NetError("netconvert: %s" % r.stderr.strip())
    return net


def _shape(text):
    return [tuple(float(v) for v in p.split(",")[:2]) for p in text.split()]


def _bbox(points):
    xs, ys = [p[0] for p in points], [p[1] for p in points]
    return [min(xs), min(ys), max(xs), max(ys)]


def _strip(shape, width):
    """The rectangle of a straight, axis-parallel lane."""
    (x0, y0), (x1, y1) = shape[0], shape[-1]
    h = width / 2
    if len({round(p[1], 3) for p in shape}) == 1:
        return [min(x0, x1), y0 - h, max(x0, x1), y0 + h]
    if len({round(p[0], 3) for p in shape}) == 1:
        return [x0 - h, min(y0, y1), x0 + h, max(y0, y1)]
    raise NetError("a lane is not straight and parallel to an axis: %s" % (shape,))


def _join(name, rects):
    """Rectangles that lie end to end or on each other, as one."""
    box = [min(r[0] for r in rects), min(r[1] for r in rects), max(r[2] for r in rects), max(r[3] for r in rects)]
    if len({(round(r[1], 2), round(r[3], 2)) for r in rects}) > 1 and len({(round(r[0], 2), round(r[2], 2)) for r in rects}) > 1:
        raise NetError("%s: its parts do not form one straight strip" % name)
    return box


class Network:
    def __init__(self, folder, net_xml, kerb_max=0.0):
        folder = Path(folder)
        self.path = Path(net_xml)
        spec = yaml.safe_load((folder / (folder.name + ".yaml")).read_text())
        self.spec, self.name, self.area = spec, spec["net"], [float(v) for v in spec["area"]]
        root = ET.parse(net_xml).getroot()
        self.digest = hashlib.sha256(ET.tostring(root)).hexdigest()       # without netconvert's comment, which has the date
        self.lane = {ln.get("id"): ln for e in root.iter("edge") for ln in e.iter("lane")}
        self.links = {}                                                   # signal → {link index: from-lane}
        for c in root.iter("connection"):
            if c.get("tl"):
                self.links.setdefault(c.get("tl"), {})[int(c.get("linkIndex"))] = ("%s_%s" % (c.get("from"), c.get("fromLane")),
                                                                                   "%s_%s" % (c.get("to"), c.get("toLane")))
        self.zones, self.lanes, self.crossings = {}, {}, {}
        for z, ids in spec["sidewalks"].items():
            self.zones[z] = self._clip(z, _join(z, [self._rect(i) for i in ids]))
        for name, ids in spec["lanes"].items():
            pts = [p for i in ids for p in _shape(self._get(i).get("shape"))]
            width = {float(self._get(i).get("width")) for i in ids}
            box = _strip([pts[0], pts[-1]] if len({round(p[1], 3) for p in pts}) == 1 or len({round(p[0], 3) for p in pts}) == 1 else pts,
                         width.pop())
            if width:
                raise NetError("%s: its width changes" % name)
            self.lanes[name] = {"from": pts[0], "to": pts[-1], "rect": box, "width": min(box[3] - box[1], box[2] - box[0]),
                                "length": math.dist(pts[0], pts[-1]), "edges": ids,
                                "speed": min(float(self._get(i).get("speed")) for i in ids)}
        for z, c in spec["crossings"].items():
            rect = self._rect(c["lane"])
            over = [n for n, ln in self.lanes.items() if _meet(ln["rect"], rect)]
            ends = {s: (e.get("kerb_m") is not None and e["kerb_m"] <= kerb_max) for s, e in c["ends"].items()}
            for s in ends:
                if not _touch(self.zones[s], rect):
                    raise NetError("%s: the kerb file names %s as an end, but they do not touch" % (z, s))
            tl = c["signal"]
            walk = [i for i, (_, to) in self.links.get(tl, {}).items() if to == c["lane"]]
            cars = [i for i, (fr, _) in self.links.get(tl, {}).items() if any(fr in self.lanes[n]["edges"] for n in over)]
            if len(walk) != 1 or not cars:
                raise NetError("%s: no signal %s with a link for the crossing and for the cars" % (z, tl))
            self.zones[z] = rect
            self.crossings[z] = {"rect": rect, "lanes": over, "ends": ends, "signal": tl, "walk": walk[0], "cars": sorted(cars),
                                 "size": max(self.links[tl]) + 1}

    def _get(self, i):
        if i not in self.lane:
            raise NetError("the network has no lane %s" % i)
        return self.lane[i]

    def _rect(self, i):
        ln = self._get(i)
        shape = _shape(ln.get("shape"))
        return _bbox(shape) if "_w" in i and i.startswith(":") else _strip(shape, float(ln.get("width")))

    def _clip(self, z, r):
        a = self.area
        out = [max(r[0], a[0]), max(r[1], a[1]), min(r[2], a[2]), min(r[3], a[3])]
        if out[0] >= out[2] or out[1] >= out[3]:
            raise NetError("%s lies outside the area" % z)
        return out

    def state(self, crossing, phase):
        """The signal's state string for PHASE: walk | cars | clear (red for all)."""
        c = self.crossings[crossing]
        if phase not in ("walk", "cars", "clear"):
            raise NetError("no phase %r (walk, cars, clear)" % phase)
        return "".join("G" if (phase == "walk" and i == c["walk"]) or (phase == "cars" and i in c["cars"]) else "r" for i in range(c["size"]))

    def on_lane(self, x, y):
        """(lane, metres along it) of a point on a car lane, or None."""
        for n, ln in self.lanes.items():
            r = ln["rect"]
            if r[0] - 1e-6 <= x <= r[2] + 1e-6 and r[1] - 1e-6 <= y <= r[3] + 1e-6:
                (x0, y0), (x1, y1) = ln["from"], ln["to"]
                return n, ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / ln["length"]
        return None

    def chair_net(self):
        """The network in the form of chariot-intent's scenes/nets/*.yaml, cut to the area. A crossing's end the chair cannot pass is a kerb."""
        zones = [{"id": z, "kind": "sidewalk", "highest_step": self.spec["highest_step"], "rect": self.zones[z]} for z in self.spec["sidewalks"]]
        zones += [{"id": z, "kind": "crossing", "rect": c["rect"], "lanes": c["lanes"]} for z, c in self.crossings.items()]
        a = self.area
        road = [r for r in (ln["rect"] for ln in self.lanes.values())]
        box = _join("the road", road)
        zones.append({"id": "road", "kind": "lane", "rect": [max(box[0], a[0]), box[1], min(box[2], a[2]), box[3]], "lanes": list(self.lanes)})
        links = [{"kind": "ramp" if ok else "curb", "a": s, "b": z} for z, c in self.crossings.items() for s, ok in c["ends"].items()]
        links += [{"kind": "curb", "a": s, "b": "road"} for s in self.spec["sidewalks"]]
        return {"net": self.name, "cell": float(self.spec["cell"]), "seg": float(self.spec["seg"]), "zones": zones, "links": links,
                "lanes": [{"id": n, "from": list(ln["from"]), "to": list(ln["to"]), "width": ln["width"], "speed": ln["speed"]}
                          for n, ln in self.lanes.items()]}

    def neighbours(self, zone):
        """The zones the chair can pass to."""
        out = []
        for z, c in self.crossings.items():
            for s, ok in c["ends"].items():
                if ok and zone in (s, z):
                    out.append(z if zone == s else s)
        return sorted(out)

    def zone_at(self, x, y):
        order = list(self.crossings) + list(self.spec["sidewalks"])
        return next((z for z in order if self.zones[z][0] <= x < self.zones[z][2] and self.zones[z][1] <= y < self.zones[z][3]), None)


def _meet(a, b):
    return min(a[2], b[2]) - max(a[0], b[0]) > 1e-6 and min(a[3], b[3]) - max(a[1], b[1]) > 1e-6


def _touch(a, b):
    return min(a[2], b[2]) - max(a[0], b[0]) >= -1e-6 and min(a[3], b[3]) - max(a[1], b[1]) >= -1e-6
