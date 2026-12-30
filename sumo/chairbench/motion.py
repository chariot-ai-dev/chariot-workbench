"""motion: a simple differential-drive chair (no slip, no casters, no slope) and the base that puts it under the rules' own planner.

Plant holds the pose of the rear axle's middle. The planner gives a path for the centre of the outline and a speed; Plant follows it
with the turn rate and the speed changes the chair is assumed to have, and turns on the spot when the path is far off its heading.
Base has the interface of chariot-intent's world/base.py; its `settle` moves the chair and the traffic together through one decision."""
import math

from .geometry import wrap

TURN_FIRST = 0.8                       # rad off the path: turn on the spot before driving (as the rules' own fake bases do)
LOOK = 0.6                             # m along the path the chair steers at
GAIN = 2.5                             # 1/s, turn rate per rad off


class Plant:
    def __init__(self, chair, x, y, heading, brake=1.0):
        """X, Y: the outline's centre. BRAKE: the share of the assumed braking it has, forward and turning."""
        self.c, self.brake, self.decel = chair, brake, chair.decel * brake
        self.heading = self.turned = heading   # `turned` is not brought into ±π
        self.x, self.y = x - chair.centre * math.cos(heading), y - chair.centre * math.sin(heading)
        self.v = self.w = 0.0

    def centre(self):
        return self.x + self.c.centre * math.cos(self.heading), self.y + self.c.centre * math.sin(self.heading)

    def step(self, dt, speed, path, back=False, turn=None):
        """One step of DT towards SPEED along PATH [(x, y)] for the centre; no path: straight on. BACK: drive it in reverse. TURN: instead,
        on the spot until `turned` is this."""
        c, w_goal = self.c, 0.0
        if turn is not None:
            speed, off = 0.0, turn - self.turned
            w_goal = max(-c.turn_rate, min(c.turn_rate, GAIN * off)) if abs(off) > 0.01 else 0.0
        elif path and speed > 0.0:
            at, left = _ahead(path, self.centre(), LOOK)
            speed = min(speed, math.sqrt(2 * self.decel * left))
            if left > 1e-3:
                off = wrap(math.atan2(at[1] - self.centre()[1], at[0] - self.centre()[0]) + (math.pi if back else 0.0) - self.heading)
                w_goal = max(-c.turn_rate, min(c.turn_rate, GAIN * off))
                if abs(off) > TURN_FIRST:
                    speed = 0.0
        goal = -speed if back else speed
        v0, w0 = self.v, self.w
        slower = abs(goal) < abs(v0) or goal * v0 < 0
        most = (self.decel if slower else c.accel) * dt
        self.v = v0 + max(-most, min(most, goal - v0))
        slower = abs(w_goal) < abs(w0) or w_goal * w0 < 0
        most = c.turn_accel * (self.brake if slower else 1.0) * dt
        self.w = w0 + max(-most, min(most, w_goal - w0))
        self.turned += (w0 + self.w) / 2 * dt
        mid = self.heading + (w0 + self.w) / 4 * dt
        self.x += (v0 + self.v) / 2 * dt * math.cos(mid)
        self.y += (v0 + self.v) / 2 * dt * math.sin(mid)
        self.heading = wrap(self.heading + (w0 + self.w) / 2 * dt)


def _ahead(path, at, look):
    """(the point LOOK metres further on PATH than its point nearest AT, the metres left to its end)."""
    best = None
    for i, (a, b) in enumerate(zip(path, path[1:])):
        L = math.dist(a, b)
        if L < 1e-9:
            continue
        s = max(0.0, min(L, ((at[0] - a[0]) * (b[0] - a[0]) + (at[1] - a[1]) * (b[1] - a[1])) / L))
        p = (a[0] + (b[0] - a[0]) * s / L, a[1] + (b[1] - a[1]) * s / L)
        d = math.dist(p, at)
        if best is None or d < best[0] - 1e-9:
            best = (d, i, s)
    if best is None:
        return path[-1], 0.0
    _, i, s = best
    lens = [math.dist(a, b) for a, b in zip(path, path[1:])]
    left = sum(lens[i:]) - s
    s += look
    while i < len(lens) and s > lens[i]:
        s -= lens[i]
        i += 1
    if i >= len(lens):
        return path[-1], left
    a, b, L = path[i], path[i + 1], lens[i]
    return (a[0] + (b[0] - a[0]) * s / L, a[1] + (b[1] - a[1]) * s / L), left


class Base:
    """What the rules' motion side needs of a robot (chariot-intent, world/base.py). WORLD: world.World; STEPS: its steps a decision. It says
    what is assumed of the chair; that a card's chair brakes worse, it does not."""

    def __init__(self, plant, world, steps, on_tick):
        self.p, self.world, self.steps, self.on_tick = plant, world, steps, on_tick
        self.now = self.next = {"speed": 0.0, "path": None}            # Plant.step's: in force, and as just commanded
        self.delay = plant.c.delay
        self.wait = int(round(plant.c.delay / world.dt))

    def bind(self, truth):
        pass

    def pose(self):
        x, y = self.p.centre()
        return {"x": round(x, 6), "y": round(y, 6), "heading": round(self.p.heading, 6), "v": round(abs(self.p.v), 6), "w": round(self.p.w, 6)}

    def people(self, k):
        return self.world.truth()

    def global_path(self, goal):
        return None

    def ask_path(self, goal):
        pass

    def path(self):
        return None

    def _told(self, what, *args):
        if what == "follow" and len(args[0]) > 1 and args[1] > 0.0:
            return {"speed": args[1], "path": [tuple(p) for p in args[0]]}
        if what == "away":
            h, at = args[0] * math.pi / 4, self.p.centre()
            return {"speed": self.p.c.speed, "path": [at, (at[0] + args[1] * math.cos(h), at[1] + args[1] * math.sin(h))],
                    "back": abs(wrap(h - self.p.heading)) > math.pi / 2}
        if what == "turn":
            return {"speed": 0.0, "path": None, "turn": self.p.turned + args[0]}
        return {"speed": 0.0, "path": None}

    def follow(self, path, v, along):
        self.next = self._told("follow", path, v, along)

    def hold(self):
        self.next = self._told("hold")

    def away(self, sector, length):
        self.next = self._told("away", sector, length)

    def turn(self, by):
        self.next = self._told("turn", by)

    def foresee(self, what, *args):
        from world import swept                                       # chariot-intent's own prediction, told what is assumed here
        p, c = self.p, self.p.c

        def of(told):
            if told.get("turn") is not None:
                return swept.Turn(p.heading + told["turn"] - p.turned)
            return swept.Follow(told["path"], told["speed"], told.get("back", False)) if told["path"] and told["speed"] > 0.0 else swept.Stop()
        d = swept.Drive(c.centre, c.delay, c.accel, c.decel, c.turn_rate, c.turn_accel, LOOK, GAIN, TURN_FIRST)
        ask = p.centre() + (p.heading, p.v, p.w, of(self.now), of(self._told(what, *args)))
        return tuple(zip(d.roll(*ask, lasts=self.steps * self.world.dt), d.roll(*ask)))    # (braking as stated, weaker)

    def floor_stopped(self):
        return False

    def settle(self):
        for i in range(self.steps):
            if i == self.wait:
                self.now = self.next
            self.p.step(self.world.dt, **self.now)
            self.world.step(self.p)
        if self.wait >= self.steps:
            self.now = self.next
        self.on_tick()
