"""world: one SUMO process. The chair is a person that is placed anew each step, so SUMO's cars see it; the cars are SUMO's.

A car is given by the card: its lane, its speed, what it does at the light, and when and where it comes into view.
  stops    SUMO's own law-abiding driver
  runs     constant speed, all of SUMO's safety checks off: letting it ignore red is not enough, it still stops for a person"""
import contextlib
import math
import os
import subprocess
import sys
from pathlib import Path

CAR = {"length": 4.5, "width": 1.8, "accel": 3.5, "decel": 4.0}       # m, m/s²: chariot-intent's car body, the world model's passenger car
CHAIR = "chair"


def home():
    import sumo
    return Path(sumo.SUMO_HOME)


def version():
    r = subprocess.run([str(home() / "bin" / "sumo"), "--version"], capture_output=True, text=True, check=True)
    return r.stdout.splitlines()[0].split("Version ")[-1].strip()


def traci():
    tools = str(home() / "tools")
    if tools not in sys.path:
        sys.path.append(tools)
    os.environ.setdefault("SUMO_HOME", str(home()))
    import traci as t
    return t


class World:
    def __init__(self, net, chair, work, cars=(), dt=0.1, seed=1):
        self.net, self.chair, self.dt = net, chair, dt
        self.cars = [dict(c) for c in cars]
        self.phases = {}                       # crossing → the phase now
        self.t, self.n, self.rows, self.collisions = 0.0, 0, [], []
        self.person = False                    # a person drives the chair now
        work = Path(work)
        rou = work / "traffic.rou.xml"
        edges = {n: [i.rsplit("_", 1)[0] for i in ln["edges"] if not i.startswith(":")] for n, ln in net.lanes.items()}
        rou.write_text("<routes>\n<vType id=\"chair\" vClass=\"pedestrian\" length=\"%.4f\" width=\"%.4f\"/>\n" % (chair.length, chair.width) +
                       "<vType id=\"car\" vClass=\"passenger\" sigma=\"0\" speedDev=\"0\" %s/>\n" % " ".join('%s="%s"' % kv for kv in CAR.items()) +
                       "".join('<route id="%s" edges="%s"/>\n' % (n, " ".join(e)) for n, e in edges.items()) + "</routes>\n")
        self.edges = edges
        self.lib = traci()
        self.log = open(work / "sumo.log", "w")
        with contextlib.redirect_stdout(self.log):                         # traci tells there that it waits for SUMO
            self.lib.start([str(home() / "bin" / "sumo"), "-n", str(net.path), "-r", str(rou), "--step-length", str(dt), "--seed", str(seed),
                            "--no-step-log", "--collision.action", "warn", "--collision.check-junctions", "--intermodal-collision.action", "warn",
                            "--intermodal-collision.stoptime", "0", "--time-to-teleport", "-1", "--no-warnings"], stdout=self.log, label=str(work))
        self.c = self.lib.getConnection(str(work))

    def close(self):
        self.c.close()
        self.log.close()

    def begin(self, plant):
        """The world at time 0: the chair on its place, the cars of time 0 on theirs."""
        self.start = plant.centre()
        side = next(i for i in next(iter(self.net.spec["sidewalks"].values())) if not i.startswith(":")).rsplit("_", 1)[0]
        self.c.person.add(CHAIR, side, 1.0, typeID="chair")
        self.c.person.appendWalkingStage(CHAIR, [side], -1.0)
        self._enter(plant)
        self._advance(plant)
        self._row(plant)

    def signal(self, crossing, phase):
        self.phases[crossing] = phase
        self.c.trafficlight.setRedYellowGreenState(self.net.crossings[crossing]["signal"], self.net.state(crossing, phase))

    def step(self, plant):
        self._enter(plant)
        self._advance(plant)
        self.n += 1
        self.t = round(self.n * self.dt, 3)
        self._row(plant)

    def _advance(self, plant):
        x, y = plant.centre()
        self.c.person.moveToXY(CHAIR, "", x, y, 90.0 - math.degrees(plant.heading), keepRoute=2)
        self.c.simulationStep()
        self.collisions += [{"t": round(self.t + self.dt, 3), "collider": k.collider, "victim": k.victim} for k in self.c.simulation.getCollisions()]

    def _due(self, car, plant):
        w = car["when"]
        if "t" in w:
            return self.t >= w["t"] - 1e-9
        r, (x, y) = self.net.zones[w["zone"]], plant.centre()              # the chair's centre is this far onto the zone
        return r[0] <= x <= r[2] and r[1] <= y <= r[3] and min(y - r[1], r[3] - y) >= w["by_m"] and self._came_from(w["zone"], y) >= w["by_m"]

    def _came_from(self, zone, y):
        r = self.net.zones[zone]
        first = self.start[1]
        return y - r[1] if first < r[1] else r[3] - y

    def _enter(self, plant):
        for car in self.cars:
            if car.get("in") or not self._due(car, plant):
                continue
            car["in"] = True
            ln = self.net.lanes[car["lane"]]
            front = self._front(car, ln, plant)
            first = self.net.lane[ln["edges"][0]]
            if not CAR["length"] <= front <= float(first.get("length")):
                raise ValueError("car %s: its place, %.1f m, is not on the lane's first part" % (car["id"], front))
            self.c.vehicle.add(car["id"], car["lane"], typeID="car", departLane=ln["edges"][0].rsplit("_", 1)[1], departPos="%.3f" % front,
                               departSpeed="%.4f" % car["speed_mps"])
            self.c.vehicle.setMaxSpeed(car["id"], car["speed_mps"])
            if car["at_light"] == "runs":
                self.c.vehicle.setSpeedMode(car["id"], 0)
                self.c.vehicle.setSpeed(car["id"], car["speed_mps"])
            elif car["at_light"] != "stops":
                raise ValueError("car %s: at_light is stops or runs" % car["id"])

    def _front(self, car, ln, plant):
        """Where its front enters, m along its lane: BEFORE_M before the crossing, or with its centre SIGHT_M from the chair's."""
        (x0, y0), (x1, y1), L = ln["from"], ln["to"], ln["length"]

        def along(x, y):
            return ((x - x0) * (x1 - x0) + (y - y0) * (y1 - y0)) / L
        if "before_m" in car:
            r = next(c["rect"] for c in self.net.crossings.values() if car["lane"] in c["lanes"])
            return min(along(r[0], r[1]), along(r[2], r[3])) - car["before_m"]
        x, y = plant.centre()
        across = abs((x - x0) * (y1 - y0) - (y - y0) * (x1 - x0)) / L
        return along(x, y) - math.sqrt(car["sight_m"] ** 2 - across ** 2) + CAR["length"] / 2

    def bodies(self):
        out = {}
        v = self.c.vehicle
        for i in sorted(v.getIDList()):
            (fx, fy), h = v.getPosition(i), math.radians(90.0 - v.getAngle(i))
            L, W = v.getLength(i), v.getWidth(i)
            b = {"x": round(fx - L / 2 * math.cos(h), 4), "y": round(fy - L / 2 * math.sin(h), 4), "heading": round(h, 4), "length": L,
                 "width": W, "v": round(v.getSpeed(i), 4), "vclass": "passenger"}
            on = self.net.on_lane(fx, fy)
            if on:
                b.update(lane=on[0], s=round(on[1], 4))
            out[i] = b
        return out

    def _row(self, plant):
        self.rows.append({"t": self.t, "chair": {"x": round(plant.x, 5), "y": round(plant.y, 5), "heading": round(plant.heading, 5),
                                                 "v": round(plant.v, 5), "w": round(plant.w, 5)},
                          "bodies": self.bodies(), "phases": dict(self.phases), "person": self.person})

    def truth(self):
        """The bodies now, as the rules' host takes them."""
        return [{"id": i, "class": b["vclass"], "speed": b["v"], **{k: b[k] for k in ("x", "y", "heading", "length", "width", "lane", "s") if k in b}}
                for i, b in self.rows[-1]["bodies"].items()]
