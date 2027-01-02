#!/usr/bin/env python3
"""sidecar.py: the chair in CARLA, driven by hand from a browser. One process: CARLA's client, the chair, the surround view and the page's server.

  sidecar.py --town Town04 --hmi <chariot-hmi>/cockpit --intent <chariot-intent>/behaviour --geometry <chariot>/config/geometry \\
             --egg libegg.so --out <folder> (--socket <path> | --port 8470)

The chair is a carrier without a body: CARLA moves nothing for it and nothing bumps into it. People do not see it either."""
import argparse
import io
import json
import math
import os
import random
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt

CAMS = ("fl", "fr", "rl", "rr")
DT = 0.05                              # s of a tick: 20 a second, as many as the joystick sends
WIDE = (1000, 800, 2.5)                # CARLA's own picture: pixels, and the tangent of half its width. The real lens is cut out of it
NEAR = 14.0                            # m: people and vehicles farther away are not told of
EYE = 2.2                              # m: the laser of the truth, above the chair, so that it sees down a kerb
IN_LANE = 0.6                          # m from the edge of a car road, where the chair's middle goes when a person took it there
HIDDEN = 0.5                           # s that somebody is still told of after the cameras have lost them
DARK = 3.0                             # degrees of the sun above the ground: below it, it is dark
SLEEP = 10.0                           # s without anybody watching: the world stands still and costs nothing


class Lens:
    """The chair's camera: OpenCV's fisheye. From a calibration, or else the maker's angles with an even lens."""

    def __init__(self, path=None):
        if path:
            i = json.loads(Path(path).read_text())["cameras"][0]["intrinsics"]
            self.row = [float(i[k]) for k in ("width", "height", "fx", "fy", "cx", "cy", "k1", "k2", "k3", "k4")]
        else:
            self.row = [640.0, 480.0, 320 / math.radians(67.5), 240 / math.radians(50.35), 320.0, 240.0, 0.0, 0.0, 0.0, 0.0]

    def cut(self):
        """Where each pixel of the lens lies in CARLA's wide picture; 0: outside it."""
        w, h, fx, fy, cx, cy, *k = self.row
        u, v = np.meshgrid(np.arange(int(w)) + 0.5, np.arange(int(h)) + 0.5)
        x, y = (u - cx) / fx, (v - cy) / fy
        bent = np.hypot(x, y)
        t = bent.copy()
        for _ in range(50):
            q = t * t
            t = bent / (1 + q * (k[0] + q * (k[1] + q * (k[2] + q * k[3]))))
        s, f = np.where(bent > 1e-9, np.tan(t) / np.maximum(bent, 1e-9), 1.0), WIDE[0] / 2 / WIDE[2]
        a, b = np.floor(WIDE[0] / 2 + f * x * s).astype(int), np.floor(WIDE[1] / 2 + f * y * s).astype(int)
        out = (t > 1.5) | (a < 0) | (b < 0) | (a >= WIDE[0]) | (b >= WIDE[1])
        return np.where(out, 0, b * WIDE[0] + a)


class World:
    """All that is CARLA's. Its y points right and its yaw turns right; here y is left and yaw left."""

    def __init__(self, a):
        import carla
        self.carla, self.a = carla, a
        self.client = carla.Client("127.0.0.1", a.carla_port)
        self.client.set_timeout(120)
        self.world = self.client.get_world()
        if a.town.replace("_Opt", "") != self.world.get_map().name.split("/")[-1].replace("_Opt", ""):
            self.world = self.client.load_world(a.town)
        self.before = self.world.get_settings()
        s = self.world.get_settings()
        s.synchronous_mode, s.fixed_delta_seconds = True, DT
        self.world.apply_settings(s)
        self.world.set_weather(carla.WeatherParameters.ClearNoon)
        self.map, self.bl = self.world.get_map(), self.world.get_blueprint_library()
        self.tm = self.client.get_trafficmanager(a.tm_port)
        self.tm.set_synchronous_mode(True)
        self.rng, self.mine, self.walkers, self.guides, self.sensors = random.Random(a.seed), [], [], [], []
        self.images, self.points, self.lock = {}, None, threading.Condition()
        self.sides = self._sidewalks()
        if not self.sides:
            raise SystemExit("no pavement in " + a.town)
        self.bodies, self.listed = {}, -math.inf
        self.eyes, self.last, self.held = [], {}, set()        # the cameras' places; when each was last seen; cars that wait for the chair

    def _sidewalks(self):
        out = []
        for w in self.map.generate_waypoints(5.0):
            r = w.transform.get_right_vector()
            for off in (-4.5, 4.5):
                s = self.map.get_waypoint(w.transform.location + r * off, project_to_road=True, lane_type=self.carla.LaneType.Sidewalk)
                if s and s.lane_type == self.carla.LaneType.Sidewalk:
                    out.append(s)
        return out

    def strips(self):
        """The middles of the pavements, each as its points in order."""
        out = {}
        for w in self.map.generate_waypoints(1.0):
            for beside in ("get_right_lane", "get_left_lane"):
                q = w
                for _ in range(8):
                    q = getattr(q, beside)()
                    if q is None:
                        break
                    if q.lane_type == self.carla.LaneType.Sidewalk:
                        at = q.transform.location
                        out.setdefault((q.road_id, q.section_id, q.lane_id), {})[round(q.s, 2)] = at.x, -at.y
        return [[p for _, p in sorted(s.items())] for s in out.values()]

    def edges(self):
        """Along the outer edges of the car roads, IN_LANE m from them, each as its points in order. None in a junction: the chair does not cross
        by itself."""
        out = {}
        for w in self.map.generate_waypoints(1.0):
            side = w.get_right_lane()
            if w.is_junction or w.lane_type != self.carla.LaneType.Driving or side is not None and side.lane_type == self.carla.LaneType.Driving:
                continue
            at, r = w.transform.location, w.transform.get_right_vector()
            off = w.lane_width / 2 - IN_LANE
            out.setdefault((w.road_id, w.section_id, w.lane_id), {})[round(w.s, 2)] = at.x + off * r.x, -(at.y + off * r.y)
        return [[p for _, p in sorted(s.items(), reverse=k[2] > 0)] for k, s in out.items()]     # the way the cars go

    def sees(self, i, kind, x, y, z, hx, hy, h):
        """Whether one of the chair's cameras sees it: a line to its head, its middle or its feet with nothing between. Its own time without a
        line is bridged for HIDDEN s, as a tracker does."""
        c, now = self.carla, self.world.get_snapshot().timestamp.elapsed_seconds
        for part in (0.9, 0.5, 0.15):
            to = c.Location(x, -y, z + part * h)
            for eye in self.eyes:
                far = eye.distance(to) - max(hx, hy) - 0.1
                if all(eye.distance(q.location) > far or str(q.label) == "NONE" for q in self.world.cast_ray(eye, to)):
                    self.last[i] = now
                    return True
        return now - self.last.get(i, -math.inf) < HIDDEN

    def give_way(self, x, y, on_road):
        """The chair has no body here, so cars would drive through it: ours stop behind it while it is on the road."""
        for v in self.mine:
            t = v.get_transform()
            f, dx, dy = t.get_forward_vector(), x - t.location.x, -y - t.location.y
            ahead = on_road and 0 < dx * f.x + dy * f.y < 14 and abs(dx * f.y - dy * f.x) < 2.0
            if ahead != (v.id in self.held):
                self.tm.vehicle_percentage_speed_difference(v, 100.0 if ahead else 30.0)
                (self.held.add if ahead else self.held.discard)(v.id)

    def place(self):
        """A pavement with some free metres ahead: (x, y, yaw, z)."""
        L = self.carla.Location
        for _ in range(200):
            t = self.rng.choice(self.sides).transform
            f, r = t.get_forward_vector(), t.get_right_vector()
            g = self.world.ground_projection(t.location + L(z=1.0), 3.0)
            if g and g.label == self.carla.CityObjectLabel.Sidewalks and not any(
                    self.world.cast_ray(L(t.location.x + r.x * o - f.x, t.location.y + r.y * o - f.y, g.location.z + h),
                                        L(t.location.x + r.x * o + f.x * 8, t.location.y + r.y * o + f.y * 8, g.location.z + h))
                    for h in (0.3, 1.0) for o in (-0.5, 0.0, 0.5)):
                return t.location.x, -t.location.y, -math.radians(t.rotation.yaw), g.location.z
        raise SystemExit("no free pavement found")

    def on(self, x, y, degrees):
        g = self.world.ground_projection(self.carla.Location(x, -y, 50.0), 100.0)
        if not g:
            raise SystemExit("no ground there")
        return x, y, math.radians(degrees), g.location.z

    def rig(self, poses):
        """The carrier, the four cameras on it, and the laser over it."""
        c, self.poses = self.carla, [poses[n] for n in CAMS]
        self.carrier = self.world.spawn_actor(self.bl.find("sensor.other.imu"), c.Transform())
        self.sensors.append(self.carrier)
        for n in CAMS:
            p = poses[n]
            bp = self.bl.find("sensor.camera.rgb")
            for k, v in (("image_size_x", WIDE[0]), ("image_size_y", WIDE[1]), ("fov", 2 * math.degrees(math.atan(WIDE[2]))),
                         ("exposure_min_bright", 11.0), ("exposure_max_bright", 11.0), ("motion_blur_intensity", 0.0)):
                bp.set_attribute(k, str(v))
            s = self.world.spawn_actor(bp, c.Transform(c.Location(p["x"], -p["y"], p["z"]), c.Rotation(pitch=p["pitch_deg"], yaw=-p["yaw_deg"],
                                       roll=p["roll_deg"])), attach_to=self.carrier)
            s.listen(lambda im, n=n: self._image(n, im))
            self.sensors.append(s)
        bp = self.bl.find("sensor.lidar.ray_cast_semantic")
        for k, v in (("channels", 96), ("range", 9), ("points_per_second", 96 * 540 * 10), ("rotation_frequency", 10), ("upper_fov", -20),
                     ("lower_fov", -90), ("sensor_tick", 0.0)):
            bp.set_attribute(k, str(v))
        self.laser = self.world.spawn_actor(bp, c.Transform())
        self.laser.listen(self._laser)
        self.sensors.append(self.laser)

    def _image(self, name, im):
        px = np.frombuffer(im.raw_data, np.uint32).copy()
        with self.lock:
            self.images.setdefault(im.frame, {})[name] = px
            for f in [f for f in self.images if f < im.frame - 20]:
                del self.images[f]
            self.lock.notify_all()

    def _laser(self, m):
        d = np.frombuffer(m.raw_data, np.dtype([("p", np.float32, 3), ("cos", np.float32), ("id", np.uint32), ("tag", np.uint32)]))
        t = m.transform
        y = math.radians(t.rotation.yaw)
        x0, y0 = d["p"][:, 0].astype(float), d["p"][:, 1].astype(float)
        p = np.stack([t.location.x + x0 * math.cos(y) - y0 * math.sin(y), -(t.location.y + x0 * math.sin(y) + y0 * math.cos(y)),
                      t.location.z + d["p"][:, 2]], 1)
        with self.lock:
            self.points = p, d["tag"].copy()

    def shot(self, wait=1.0):
        """(frame, its four pictures): the newest that is complete, once. The graphics card may be some ticks behind the world."""
        def whole():
            return max((f for f, p in self.images.items() if len(p) == len(CAMS)), default=None)
        with self.lock:
            f = self.lock.wait_for(whole, wait)
            if f is None:
                return None, {}
            out = self.images[f]
            for old in [q for q in self.images if q <= f]:
                del self.images[old]
            return f, out

    def move(self, x, y, yaw, z, pitch):
        c = self.carla
        k, s = math.cos(yaw), math.sin(yaw)
        self.eyes = [c.Location(x + p["x"] * k - p["y"] * s, -(y + p["x"] * s + p["y"] * k), z + p["z"]) for p in self.poses]
        self.carrier.set_transform(c.Transform(c.Location(x, -y, z), c.Rotation(yaw=-math.degrees(yaw), pitch=math.degrees(pitch))))
        self.laser.set_transform(c.Transform(c.Location(x, -y, z + EYE), c.Rotation(yaw=-math.degrees(yaw))))

    def people(self, x, y, n):
        """N walkers on the pavement around, instead of those that were there."""
        c = self.carla
        for g in self.guides:
            g.stop()
        self.client.apply_batch_sync([c.command.DestroyActor(q) for q in self.guides + self.walkers], True)
        self.walkers, self.guides = [], []
        here = c.Location(x, -y, 0)
        near = [s for s in self.sides if 6 < math.hypot(s.transform.location.x - here.x, s.transform.location.y - here.y) < 35]
        for _ in range(4 * n):
            if len(self.walkers) >= n or not near:
                break
            w = self.world.try_spawn_actor(self.rng.choice(self.bl.filter("walker.pedestrian.*")),
                                           c.Transform(self.rng.choice(near).transform.location + c.Location(self.rng.uniform(-1, 1), self.rng.uniform(-1, 1), 1.0)))
            if w:
                self.walkers.append(w)
                self.guides.append(self.world.spawn_actor(self.bl.find("controller.ai.walker"), c.Transform(), attach_to=w))
        self.world.tick()
        for g in self.guides:
            g.start()
            to = self.world.get_random_location_from_navigation()
            if to:
                g.go_to_location(to)
            g.set_max_speed(0.8 + 0.6 * self.rng.random())
        self.listed = -math.inf

    def traffic(self, n):
        for p in self.rng.sample(self.map.get_spawn_points(), min(n, len(self.map.get_spawn_points()))):
            v = self.world.try_spawn_actor(self.rng.choice(self.bl.filter("vehicle.*")), p)
            if v:
                v.set_autopilot(True, self.tm.get_port())
                self.mine.append(v)

    def movers(self, x, y):
        """[(kind, x, y, z of its foot, yaw, half length, half width, height, vx, vy)] near (x, y)"""
        if time.monotonic() - self.listed > 1.0:               # somebody else may have put one there
            self.listed, actors = time.monotonic(), self.world.get_actors()
            self.bodies = {q.id: (k, q.bounding_box) for k, f in (("person", "walker.*"), ("vehicle", "vehicle.*")) for q in actors.filter(f)}
        out, snap = [], self.world.get_snapshot()
        for i, (kind, b) in self.bodies.items():
            s = snap.find(i)
            if not s:
                continue
            t, v = s.get_transform(), s.get_velocity()
            if math.hypot(t.location.x - x, -t.location.y - y) > NEAR:
                continue
            at = t.transform(self.carla.Location(b.location.x, b.location.y, b.location.z))
            e = b.extent
            hx, hy = (max(e.x, 0.2), max(e.y, 0.2)) if kind == "person" else (max(e.x, 0.3), max(e.y, 0.3))
            if not self.sees(i, kind, at.x, -at.y, at.z - e.z, hx, hy, 2 * e.z):
                continue
            out.append((kind, at.x, -at.y, at.z - e.z, -math.radians(t.rotation.yaw), hx, hy, 2 * e.z, v.x, -v.y))
        return out

    def dark(self):
        return self.world.get_weather().sun_altitude_angle < DARK

    def end(self):
        c = self.carla
        for s in self.sensors[1:]:
            s.stop()
        for g in self.guides:
            g.stop()
        self.client.apply_batch_sync([c.command.DestroyActor(q) for q in self.sensors[::-1] + self.guides + self.walkers + self.mine], False)
        self.tm.set_synchronous_mode(False)
        self.world.apply_settings(self.before)


class Painter(threading.Thread):
    """Makes the pictures somebody looks at, always of the newest moment, beside the loop that moves the world."""

    def __init__(self, world, cockpit, egg, cut, limits, turn):      # TURN(wish): the share of the fastest turn that it asks for, + left
        super().__init__(daemon=True)
        self.w, self.c, self.egg, self.cut, self.limits, self.turn = world, cockpit, egg, cut, limits, turn
        self.jobs, self.last, self.ms, self.drawn = {}, None, 0.0, 0

    def put(self, frame, **what):
        """What was so at FRAME; its pictures come later."""
        self.jobs[frame] = what
        self.jobs.pop(frame - 100, None)

    def run(self):
        while True:
            frame, shot = self.w.shot()
            what = self.jobs.get(frame)
            for _ in range(20):                                # the pictures can be here before the loop has said what they show
                if what or frame is None:
                    break
                time.sleep(0.002)
                what = self.jobs.get(frame)
            if not what:
                continue
            try:
                self.paint(frame, shot, **what)
            except Exception as e:                             # one bad picture: said, and the next one is tried
                print("painter: %r" % e, file=sys.stderr, flush=True)

    def paint(self, frame, shot, taken, pose, state, v, w, wish, movers, lines, room, people):
        views = self.c.wanted()
        if not views:
            return
        t0 = time.perf_counter()
        frames = {}
        for n in CAMS if "egg" in views else views:
            if n in shot:
                shot[n][0] = 0                                 # what the wide picture does not have points here: black
                px = np.take(shot[n], self.cut)
                frames[n] = np.ascontiguousarray(px.view(np.uint8).reshape(*px.shape, 4)[..., :3])
        for n in views - {"egg"}:
            if n in frames:
                self.send(n, frame, taken, frames[n])
        if "egg" in views:
            x, y, yaw, z = pose
            c, s = math.cos(yaw), math.sin(yaw)

            def here(px, py):
                return (px - x) * c + (py - y) * s, -(px - x) * s + (py - y) * c
            boxes = [(*here(m[1], m[2]), m[3] - z, m[4] - yaw, m[5], m[6], m[7], 1 if m[0] == "person" else 2) for m in movers]
            ground = [(*here(a, b), h - z, *here(e, f), h - z, k) for a, b, e, f, h, k in lines]
            dt = 0.0 if self.last is None else min(0.5, taken - self.last)
            self.last = taken
            self.egg.lay(*floor_map(pose, room, people), HALF)
            self.send("egg", frame, taken, self.egg.draw(frames, v, w, dt, boxes, ground, wish.forward, self.turn(wish), wish.button, *self.limits,
                                                         mode="", reason=""))      # the page says the state, once
        self.ms, self.drawn = 0.9 * self.ms + 100 * (time.perf_counter() - t0), self.drawn + 1

    def send(self, view, frame, taken, bgr):
        from PIL import Image
        f = io.BytesIO()
        Image.frombuffer("RGB", (bgr.shape[1], bgr.shape[0]), bgr, "raw", "BGR", 0, 1).save(f, "JPEG", quality=80)
        self.c.picture(view, frame, taken, f.getvalue())


def place(rider, body, z):
    """Where it will park, and the way there, as lines on the ground."""
    p, c = rider.parking, rider.chair
    if not p.goal:
        return []
    rim = list(c.outline(*p.goal))
    way = [q for _, leg in p.fits[p.stand].plan.legs for q in leg[::4] + leg[-1:]]
    return [(*a[:2], *b[:2], z + 0.02, 3) for a, b in list(zip(rim, rim[1:] + rim[:1])) + (list(zip(way, way[1:])) if not p.drives else [])]


HALF, FINE = 5.0, 0.10                 # m to each side of the chair that the coloured map reaches, and its cells
TIGHT = 0.7                            # m from the nearest thing or edge on, for the chair's middle: from here on yellow
SOON = np.arange(0.0, 2.01, 0.25)      # s: where people may be in this time


def floor_map(pose, room, people):
    """(how little room, how likely somebody is there soon), 0 to 1, in the chair's frame as Egg.lay takes them. ROOM(x, y): ground.field's.
    PEOPLE [(places [motion, time, 2], how likely each motion is, half width)]."""
    x, y, yaw = pose[:3]
    r = np.linspace(-HALF, HALF, round(2 * HALF / FINE) + 1)
    a, b = np.meshgrid(r, r, indexing="ij")
    wx, wy = x + a * math.cos(yaw) - b * math.sin(yaw), y + a * math.sin(yaw) + b * math.cos(yaw)
    free = room(wx, wy)
    behind = distance_transform_edt(free <= 0.02) * FINE       # an edge is what counts: behind it the colour goes, and the picture stays to be seen
    tight = np.clip((TIGHT - free) / TIGHT, 0, 1) * np.exp(-(behind / 0.45) ** 2) * np.clip((HALF - np.hypot(a, b)) / 0.8, 0, 1)      # its rim fades
    who = np.zeros_like(a)
    for at, likely, half in people:
        for places, p in zip(at, likely):
            for k, (u, v) in enumerate(places):
                wide = half + 0.10 + 0.15 * SOON[k]            # the later, the less is known
                near = np.exp(-((wx - u) ** 2 + (wy - v) ** 2) / (2 * wide * wide))
                who = np.maximum(who, p * near * (1 - 0.25 * SOON[k]))
    return tight, who


def say(w):
    """What the person asks with the button, in words. The stick alone is said by the joystick itself."""
    if not w.button:
        return "nothing"
    part = [("forward" if w.forward > 0 else "back", abs(w.forward)), ("right" if w.right > 0 else "left", abs(w.right))]
    return ", ".join(["button"] + ["%s %d %%" % (n, 25 * max(1, round(4 * v))) for n, v in part if v > 0.1]) if max(p[1] for p in part) > 0.1 else "button alone"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k in ("hmi", "intent", "geometry", "egg", "out"):
        ap.add_argument("--" + k, required=True)
    ap.add_argument("--town", default="Town04")
    ap.add_argument("--lens", default="", help="a calibration (cameras[0].intrinsics); without it the maker's angles")
    ap.add_argument("--socket")
    ap.add_argument("--port", type=int, help="on 127.0.0.1")
    ap.add_argument("--carla-port", type=int, default=2000)
    ap.add_argument("--tm-port", type=int, default=8810)
    ap.add_argument("--walkers", type=int, default=12)
    ap.add_argument("--vehicles", type=int, default=12)
    ap.add_argument("--at", default="", help="x,y,degrees: start here instead of on some pavement (y and the angle to the left)")
    ap.add_argument("--keep-code", action="store_true", help="go on with the code of the run before, if it is still there")
    ap.add_argument("--metisc", default="", help="the rules' compiler; without it, no parking")
    ap.add_argument("--seed", type=int, default=4)
    a = ap.parse_args()
    if a.town.replace("_Opt", "") not in ("Town02", "Town04", "Town10HD", "Town10"):
        raise SystemExit("%s is not for the cockpit: Town02, Town04 or Town10HD" % a.town + (" (Town05 is the blind test town)" if "05" in a.town else ""))
    if bool(a.socket) == bool(a.port):
        raise SystemExit("either --socket or --port")
    sys.path[:0] = [a.hmi]
    from cockpit import Cockpit, new_code, serve
    from egg import Egg
    import rider as riding
    chair, plant = riding.load(a.intent, a.geometry)
    from follow import Follower, NAME as DRIVES
    from rules import Words
    import signals
    from ground import Truth
    from world.shapes import Shape, body
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    f = out / "code"
    code = f.read_text().strip() if a.keep_code and f.exists() else new_code()
    f.unlink(missing_ok=True)
    os.close(os.open(f, os.O_CREAT | os.O_WRONLY, 0o600))
    f.write_text(code + "\n")
    cockpit = Cockpit(code, str(out / time.strftime("cockpit-%Y%m%d-%H%M%S.jsonl")))
    serve(cockpit, a.socket or a.port)
    cockpit.status(word="Starting", tone="none", why="the simulator loads " + a.town)

    world = World(a)
    going = [True]
    for s in (signal.SIGTERM, signal.SIGINT):
        signal.signal(s, lambda *_: going.clear())
    try:
        lens = Lens(a.lens)
        poses = {c["name"]: c["pose"] for c in json.loads((Path(a.geometry) / "cameras" / "rig_poses.json").read_text())["cameras"]}
        rig = [(n, [poses[n][k] for k in ("x", "y", "z", "yaw_deg", "pitch_deg", "roll_deg")], lens.row) for n in CAMS]
        egg = Egg(a.egg, rig, "out_w=960,out_h=720,fp_front=%g,fp_rear=%g,fp_half_w=%g" % (chair.front, chair.rear, chair.half))
        world.rig(poses)
        world.traffic(a.vehicles)
        x, y, yaw, z = world.place() if not a.at else world.on(*map(float, a.at.split(",")))
        rider, ground = riding.Rider(chair, plant, (x, y, yaw), Follower(world.strips()),
                                    Follower(world.edges(), 5.0, 2.5, "the road's edge ends at a crossing: you decide", 9.0),
                                    (Path(a.intent) / "domains" / "park_domain.llp", a.metisc) if a.metisc else None), Truth(x, y)

        def keep(cells, pose, line):
            np.savez_compressed(out / time.strftime("manoeuvre-%H%M%S.npz"), at=cells[:3], thing=cells[3], plant=cells[4], edge=cells[5], pose=pose, line=line)
        rider.keep = keep
        if rider.parking:
            rider.parking.keep = keep
        painter = Painter(world, cockpit, egg, lens.cut(), (plant.v_fwd, riding.FASTEST_TURN), lambda q: riding.steer(q.forward, q.right, q.forward * plant.v_fwd, chair.turn_rate) / riding.FASTEST_TURN)
        painter.start()

        try:
            lamps = signals.Signals(signals.library())
        except Exception as e:                                 # the chair drives the same without
            lamps = None
            cockpit.event("simulator", did="no lamps and sounds", why=repr(e)[:80])

        def settle():
            world.move(x, y, yaw, z, 0.0)
            world.people(x, y, a.walkers)
            for _ in range(6):
                world.world.tick()
        settle()
        cockpit.event("simulator", did="the chair stands on a pavement in " + a.town, why="nothing here is a real chair")
        run(a, world, cockpit, rider, ground, painter, going, Shape, body, z, DRIVES, Words(Path(a.intent) / "domains" / "task" / "intent.yaml"), lamps)
    finally:
        cockpit.event("simulator", did="ends")
        world.end()
        os._exit(0)                                            # CARLA's client can abort in callbacks of sensors that are gone


def run(a, world, cockpit, rider, ground, painter, going, Shape, body, z, drives, words, lamps=None):
    from cockpit import OLD
    looked = due = since = time.monotonic()
    asked, state, pitch, rate, cost, spoken = "nothing", None, 0.0, (0.0, 0.0), 0.0, -math.inf
    ticks, counted, told, room, poses = 0, (0, 0), -math.inf, None, {}
    shown, dark, sounded = {}, False, 0
    while going:
        t = time.monotonic()
        if cockpit.wanted():
            looked = t
        *hands, (now_hand, wish) = cockpit.wishes()
        if t - looked > SLEEP and rider.brake:                 # nobody looks: the world stands still
            time.sleep(0.05)
            due = time.monotonic()
            continue
        if cockpit.new_place() and rider.brake:
            px, py, pyaw, z = world.place()
            rider.put((px, py, pyaw))
            ground.clear(px, py)
            world.move(px, py, pyaw, z, 0.0)
            world.people(px, py, a.walkers)
            pitch = 0.0
            for _ in range(4):
                world.world.tick()
            cockpit.event("simulator", asked="another place", did="the chair is put on another pavement")
        t0 = time.perf_counter()
        with world.lock:
            seen, world.points = world.points, None
        x, y, yaw = rider.pose
        for m in cockpit.requests():
            word, more = words.word(m)
            at = None
            if word == "park_at" and more[0] == "touched":
                there = painter.egg.floor(m["u"], m["v"]) if all(isinstance(m.get(k), float) and 0 <= m[k] <= 1 for k in "uv") else None
                px, py, h = poses.get(m.get("seen")) or rider.pose
                at = there and (px + there[0] * math.cos(h) - there[1] * math.sin(h), py + there[0] * math.sin(h) + there[1] * math.cos(h))
            does = more if word is None else "touch the place first" if word == "park_at" and more[0] == "touched" and not at else rider.ask(word, *more, at=at)
            cockpit.event("in words", asked=str(m.get("say") or m.get("intent"))[:60], did=does, why=" ".join([word or ""] + (more if word else [])).strip())
        busy = rider.parking is not None and rider.parking.busy
        if seen:
            ground.see(*seen, x, y, z)
        here = ground.around(*(rider.reach_to_park() if busy and not rider.parks else rider.reach()), alone=rider.automatic or busy, road=rider.road)
        movers = world.movers(x, y)
        if ticks % 4 == 0:
            world.give_way(x, y, rider.road)
        shapes = [Shape(m[0], body(m[1], m[2], m[4], 2 * m[5], 2 * m[6]), 0.0, "a " + m[0], (m[8], m[9])) for m in movers]
        new = rider.step(wish, here, shapes, DT, now_hand, hands)
        cost = 0.95 * cost + 0.05 * 1000 * (time.perf_counter() - t0)
        x, y, yaw = rider.pose
        if lamps:
            dark = world.dark() if ticks % 200 == 0 else dark
            q = lamps.step(t, rider, new, cockpit.horn, cockpit.light, dark)
            shown = dict(signals=q.words())
            if q.sound_seq != sounded and q.sound in (1, 2):   # the beeps are not worth a line each
                cockpit.event("chair", did={1: "chimes: may I pass?", 2: "sounds the horn"}[q.sound], why=shown["signals"]["why"])
            sounded = q.sound_seq
        # the wheels stand on the ground; the chair tilts with it, softly
        back = [h for h in (ground.height(x - s * 0.28 * math.sin(yaw), y + s * 0.28 * math.cos(yaw)) for s in (-1, 1)) if h is not None]
        fx, fy = x + 0.57 * math.cos(yaw), y + 0.57 * math.sin(yaw)
        front = [h for h in (ground.height(fx - s * 0.28 * math.sin(yaw), fy + s * 0.28 * math.cos(yaw)) for s in (-1, 1)) if h is not None]
        if back:
            z += 0.3 * (sum(back) / len(back) - z)
        if back and front:
            pitch += 0.3 * (math.atan2(sum(front) / len(front) - sum(back) / len(back), 0.57) - pitch)
        now = "nothing" if wish.why else say(wish)
        if now != asked and (t - spoken > 0.4 or now in ("nothing", "button alone")):
            cockpit.event("rider", asked=now, did=new.did, why=wish.why or new.why)
            asked, spoken = now, t
        for what, did, why in new.said:
            cockpit.event("joystick", asked=what, did=did + (" (%s)" % drives if did == "automatic starts" else ""), why=why)
        if state is None or new.word != state.word or new.why.split(".")[0] != state.why.split(".")[0] and new.tone == "care" and t - told > 1.5:
            told = t
            cockpit.event("chair", asked=now, did=new.word, why=new.why, x=round(x, 2), y=round(y, 2),
                          yaw=round(math.degrees(yaw), 1), v=round(rider.plant.v, 3))
        if new.fork and not (state and state.fork):
            cockpit.event("automatic", did="sees a fork: " + ", ".join(new.fork["ways"]), why="goes %s" % (new.joy.choice or "straight on"))
        state = new
        if ticks % 10 == 0 and not rider.brake:
            cockpit.event("chair", asked=now, did=new.did, why=new.why, show=False, x=round(x, 2), y=round(y, 2), yaw=round(math.degrees(yaw), 1),
                          v=round(rider.plant.v, 3), w=round(rider.plant.w, 3), forward=round(wish.forward, 2), right=round(wish.right, 2))
        world.move(x, y, yaw, z, pitch)
        taken = time.monotonic()
        frame = world.world.tick()
        poses[frame] = x, y, yaw
        poses.pop(frame - 200, None)
        r = 4.5
        egg = "egg" in cockpit.wanted()
        if egg and (ticks % 2 == 0 or room is None):
            room = ground.field(x, y, rider.road)
        near = [m for m in movers if math.hypot(m[1] - x, m[2] - y) < HALF + 2.0] if egg else []
        if rider.automatic:                                    # what its filter thinks of each; by hand there is none: straight on
            people = [(q.course.ways(SOON), q.course.mu, q.half) for q in rider.share.people if math.hypot(q.x - x, q.y - y) < HALF + 2.0]
        else:
            people = [(np.array([[(m[1] + m[8] * s, m[2] + m[9] * s) for s in SOON]]), [1.0], min(m[5], m[6])) for m in near if m[0] == "person"]
        painter.put(frame=frame, taken=taken, pose=(x, y, yaw, z), state=state, v=rider.plant.v, w=rider.plant.w, wish=wish, movers=movers,
                    lines=ground.around(x - r, y - r, x + r, y + r).lines + (place(rider, body, z) if rider.parking else []), room=room or (lambda x, y: np.full(np.shape(x), 9.0)), people=people)
        ticks += 1
        if t - since > 2.0:
            rate = (ticks - counted[0]) / (t - since), (painter.drawn - counted[1]) / (t - since)
            counted, since = (ticks, painter.drawn), t
        cockpit.status(**shown, state=state.key, word=state.word, tone=state.tone, why=state.why, speed=rider.plant.v, turn=rider.plant.w, brake=rider.brake, town=a.town,
                       source=ground.SOURCE, mode=state.joy.mode, ready=round(state.joy.ready, 2), choice=state.joy.choice, wished=state.joy.pace, fork=state.fork, next=state.next,
                       press=state.press, drives=drives, parking=dict(asks=rider.parking.asks, busy=rider.parking.busy) if rider.parking else {}, pose=[round(x, 3), round(y, 3), round(yaw, 4), round(z, 3)], rate=[round(r, 1) for r in rate],
                       ms=dict(rules=round(cost, 1), picture=round(painter.ms, 1), tick=round(1000 * (time.monotonic() - taken), 1)))
        if time.monotonic() - t > 0.25:                        # a stall is ours, not the joystick's
            cockpit.event("simulator", did="stood still for %d ms" % (1000 * (time.monotonic() - t)), show=False, why="rules %d, tick %d" % (1000 * (taken - t), 1000 * (time.monotonic() - taken)))
        due = max(due + DT, time.monotonic() - OLD / 10)       # behind: not made up for by running faster
        time.sleep(max(0.0, due - time.monotonic()))


if __name__ == "__main__":
    main()
