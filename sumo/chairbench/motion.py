"""motion: a simple differential-drive chair (no slip, no casters, no slope) and the base that puts it under the rules' own planner.

Plant holds the pose of the rear axle's middle. The planner gives a path for the centre of the outline and a speed; Plant follows it
with the turn rate and the speed changes the chair is assumed to have, and turns on the spot when the path is far off its heading.
Base has the interface of chariot-intent's world/base.py; its `settle` moves the chair and the traffic together through one decision."""
import math

from .geometry import wrap

TURN_FIRST = 0.8                       # rad off the path: turn on the spot before driving (as the rules' own fake bases do)
LOOK = 0.6                             # m along the path the chair steers at
GAIN = 2.5                             # 1/s, turn rate per rad off


def drive(chair, dt=0.1):
    """The chair as assumed here, in chariot-intent's terms: its integration moves the plant and rolls the rules' prediction, one and the same."""
    from world import swept
    return swept.Drive(chair.centre, chair.delay, chair.accel, chair.decel, chair.turn_rate, chair.turn_accel, LOOK, GAIN, TURN_FIRST, dt)


class Plant:
    def __init__(self, chair, x, y, heading, brake=1.0):
        """X, Y: the outline's centre. BRAKE: the share of the assumed braking it has, forward and turning."""
        self.c, self.brake = chair, brake
        self.s = drive(chair).state(x, y, heading)

    x, y, turned, v, w = (property(lambda self, k=k: getattr(self.s, k)) for k in ("x", "y", "turned", "v", "w"))      # of the axle's middle
    heading = property(lambda self: wrap(self.s.turned))               # `turned` is not brought into ±π

    def centre(self):
        return self.x + self.c.centre * math.cos(self.turned), self.y + self.c.centre * math.sin(self.turned)

    def step(self, dt, speed, path, back=False, turn=None, rate=math.inf):
        """One step of DT towards SPEED along PATH [(x, y)] for the centre; no path: straight on. BACK: drive it in reverse. TURN: instead,
        on the spot until `turned` is this. RATE: turning no faster than this, rad/s."""
        self.s = drive(self.c, dt).step(self.s, {"speed": speed, "path": path, "back": back, "turn": turn, "rate": rate}, self.brake)


class Base:
    """What the rules' motion side needs of a robot (chariot-intent, world/base.py). WORLD: world.World; STEPS: its steps a decision. It says
    what is assumed of the chair; that a card's chair brakes worse, it does not."""

    def __init__(self, plant, world, steps, on_tick):
        self.p, self.world, self.steps, self.on_tick = plant, world, steps, on_tick
        self.now = self.next = {"speed": 0.0, "path": None}            # Plant.step's: in force, and as just commanded
        self.axle = plant.c.centre
        self.wait, self.rate = int(round(plant.c.delay / world.dt)), math.inf

    def bind(self, truth):
        pass

    def pose(self):
        x, y = self.p.centre()
        return {"x": round(x, 6), "y": round(y, 6), "heading": round(self.p.heading, 6), "v": round(abs(self.p.v), 6), "w": round(self.p.w, 6)}

    def people(self, k):
        return self.world.truth()

    def terrain(self, k):
        """The bench's chair has no height sensor: its drawn map is all it knows of the ground."""
        return None

    def fix(self, k):
        """The bench tells it where it is, exactly."""
        from world.base import SURE            # chariot-intent's
        return SURE

    def kerbs(self, k):
        """… and nothing that sees kerbs."""
        return []

    def global_path(self, goal):
        return None

    def ask_path(self, goal):
        pass

    def path(self):
        return None

    def _told(self, what, *args):
        if what == "follow" and len(args[0]) > 1 and args[1] > 0.0:
            return {"speed": args[1], "path": [tuple(p) for p in args[0]], "rate": self.rate}
        if what == "away":
            h, at = args[0] * math.pi / 4, self.p.centre()
            return {"speed": args[1] / (self.steps * self.world.dt), "rate": self.rate, "path": [at, (at[0] + args[1] * math.cos(h), at[1] + args[1] * math.sin(h))],
                    "back": abs(wrap(h - self.p.heading)) > math.pi / 2}
        if what == "turn":
            return {"speed": 0.0, "path": None, "turn": self.p.turned + args[0], "rate": self.rate}
        return {"speed": 0.0, "path": None}

    def follow(self, path, v, along):
        self.next = self._told("follow", path, v, along)

    def hold(self):
        self.next = self._told("hold")

    def away(self, sector, length):
        self.next = self._told("away", sector, length)

    def turn(self, by):
        self.next = self._told("turn", by)

    def limit(self, rate):
        self.rate = math.inf if rate is None else rate

    def coming(self):
        d, s = drive(self.p.c, self.world.dt), self.p.s
        for _ in range(self.wait):
            s = d.step(s, self.now)
        return d.centre(s) + (abs(s.v),)

    def foresee(self, what, *args):
        from world import swept
        d, told = drive(self.p.c, self.world.dt), self._told(what, *args)
        return tuple([d.roll(self.p.s, self.now, told, lasts, share) for lasts in (self.steps * self.world.dt, None)] for share in (1.0, swept.WEAK))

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
