"""rider: the simulated chair under the rider's hand. No simulator here, only the ground it is told of.

What is the chair's own and only called here: the outline and the assumed turning (sumo/chairbench/geometry.py), the motion (chairsim), the
last check `guard.refuses`, the words of the room beside the chair and the highest steps `margin` (chariot-intent, behaviour/world).
What is of this file: how these are put together while a person drives, because chariot-intent asks them only of a chair that drives itself.
What the stick and its button mean is joystick.py; which way automatic goes is follow.py, and how it shares that way with people share.py: both
stand in for the chair's own planner.

Frame: metres, x forward or east, y LEFT, heading + left; the pose is that of the middle of the drive axle."""
import copy
import json
import math
import sys
from collections import namedtuple
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import manoeuvre
from parking import FAR, Parking
from joystick import PACE as PACE_ASKED, Joystick, hint
from share import DOWN, Share

HERE = Path(__file__).resolve().parent
SOFT = 0.6                             # m/s²: how fast a push takes effect; a choice for comfort. A stop is as hard as the chair can
EASE = 1.2                             # m/s²: how fast automatic slows down for something near, that is not yet a stop
PACE = {"ok": math.inf, "close": 0.5, "too_close": 0.2, "critical": 0.2}     # m/s: `slow` and `creep` of chariot-intent, behaviour/ROAD.md
GLIDE = 2.5                            # m ahead per m beside the pavement's middle: how gently automatic joins it
ROLLS = 0.3                            # m/s: above it, no stop to turn on the spot
LOOK = 1.0                             # s the way it is about to go is looked at, before the stop
LEAVES = "a plant"                     # as ground.NAMES says it
TRICKS = 6                             # manoeuvres at one place, then it hands over
CLOSE = 5.0                            # s of standing after which the parking brake closes in automatic; at once when a person drives
CLEAR = 0.5                            # s there must be a way on before automatic, that stands for a person, takes it
BACK, BACK_PACE = (0.8, 0.5), 0.3      # m it backs up to get steering room before a person, the first that is free; m/s
BACK_AFTER, BACKS = 4.0, 2             # s it has stood for them before, after the chime (2 s) and under CLOSE; and how often at one place. 0: never
STAYS, ROUND = 0.3, 1.5                # m/s: who is slower stays; m before the front within which all must stay. In a crowd that walks, backing up gained nothing
PLACE = 2.5                            # m: farther away is another place, for TRICKS and BACKS
BIKE = 0.45                            # m half as wide: a vehicle up to here is a bicycle, and shares the way as people do
TOUCHES = 1.8                          # m ahead: where even the best way is too narrow, it stops so far before, and looks for a manoeuvre
BASE, ANGLE = 0.570, math.radians(50)  # m from the rear axle to the casters' contact, measured (chariot-docs, geometry); the front wheel's angle at a full push
PIVOT = 0.35                           # of a full push ahead: below it the chair also turns on the spot
FASTEST_TURN, ACROSS, TURNS = 1.5, 1.5, 4.0      # rad/s; m/s² to the side; rad/s²: guesses, for the person's hand only
THINKS = 2                             # steps from one plan to the next
DT = 0.05                              # s of a step of what is predicted

# KEY, WORD: the one state of the chair, brake ready hand back let_go automatic waiting stopping stopped handed; SAID: lines for the log; JOY: joystick.Out
State = namedtuple("State", "key word tone why did said joy next press fork")
SHORT = {"the button alone": "button", "no word from the joystick": "lost connection", "the picture is old": "lost connection, old picture",
         "the page is not in front": "page not in front", "the pavement's middle ends": "the way ends"}


def load(intent, geometry):
    """The chair's own parts: chariot-intent's behaviour folder, and the chariot master's config/geometry."""
    sys.path[:0] = [str(intent), str(HERE.parent / "sumo"), str(HERE.parent / "chairsim" / "tools")]
    from chair_plant import ChairPlant
    from chairbench.geometry import Chair
    chair = Chair(geometry, HERE.parent / "sumo" / "chair_assumptions.yaml")
    plant = ChairPlant(json.loads((Path(geometry) / "plant" / "chair_plant.geometry.json").read_text()),
                       json.loads((HERE.parent / "chairsim" / "chair_drive.json").read_text()))
    return chair, plant


def _apart(a, b, x, y):
    """m from (x, y) to the piece of line from A to B."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    u = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy or 1.0)))
    return math.hypot(a[0] + u * dx - x, a[1] + u * dy - y)


def steer(forward, right, v, on_the_spot):
    """The turn rate (rad/s, + left) for the stick at FORWARD, RIGHT and V m/s: as a car's (Ackermann), sideways is the angle of a front wheel, so
    a push gives the same bend at every speed. The chair can do more than a car: the less it is pushed ahead, the more it turns ON_THE_SPOT (rad/s).
    Right is right, also in reverse."""
    bend = math.tan(right * ANGLE) / BASE
    spin = max(0.0, 1.0 - abs(forward) / PIVOT) * right * on_the_spot
    most = min(FASTEST_TURN, ACROSS / max(abs(v), 0.1))
    return -max(-most, min(most, bend * abs(v) + spin))


class Trick:
    """A manoeuvre: WHY it is needed, the search that runs, and then what drives it."""

    def __init__(self, why):
        self.why, self.job, self.drive = why, None, None

    @property
    def leaves(self):
        """Whether it brushes the tips of leaves: the search has kept how far."""
        return self.drive is not None and self.drive.leaves


class Rider:
    def __init__(self, chair, plant, pose, follower=None, roads=None, rules=None):      # ROADS: a Follower of the edges of car roads; RULES: (park_domain.llp, metisc)
        from world import guard, margin, shapes, swept
        self.guard, self.margin, self.shapes, self.Way = guard, margin, shapes, swept.Way
        from chairbench import motion
        self.steer, self.swept, self.follower, self.pavements, self.roads = motion, swept, follower, follower, roads
        self.lib, self.pool = manoeuvre.library(), ThreadPoolExecutor(1)
        self.keep = None                                       # KEEP(cells, pose, line): each question to the search, to ask it again later
        self.chair, self.plant, self.t = chair, plant, 0.0
        self.parking = Parking(*rules, chair, self.lib, ThreadPoolExecutor(1)) if rules else None
        self.put(pose)

    def put(self, pose):
        """At POSE, standing."""
        p = self.plant
        p.x, p.y, p.yaw = pose
        p.vl = p.vr = p.v = p.w = 0.0
        self.v = self.w = 0.0                                  # the command
        self.brake, self.why, self.joy = True, "", Joystick(self.chair.speed)  # WHY: of the last stop, until the next drive
        self.handed = False                                    # automatic stopped by itself and gave the chair back
        self.share, self.thought = Share(self.chair.half, self.chair.front, self.chair.rear), 0
        self.late, self.stood = False, None                    # LATE: it was automatic that stopped, so the brake has its time; since when it stands
        self.road, self.trick, self.tricks = False, None, (0, pose)      # ROAD: a person took it onto a car road; TRICKS: how many, near where
        self.waits = self.free = None                          # automatic stands for this person; since when its way is free
        self.back, self.backs = None, (0, pose)                # BACK: (from where, how many m) while it backs up for them; BACKS: how often, near where
        self.words, self.starts, self.heard = self.margin.Margins(), None, []
        if self.parking:
            self.parking.forget()
        if self.follower:
            self.follower.at = None

    @property
    def pose(self):
        return self.plant.x, self.plant.y, self.plant.yaw

    def roll(self, v, w, lasts):
        """The Way under a command for LASTS seconds and a stop after it, by the chair's own motion."""
        p, out = copy.copy(self.plant), [self.pose]
        ends, i = [0.0], 0
        while i < 200:
            on = i * DT < lasts - 1e-9
            p.step_vw(v if on else 0.0, w if on else 0.0, DT)
            i += 1
            if i % 2 == 0 or not on:
                out.append((p.x, p.y, out[-1][2] + (p.yaw - out[-1][2] + math.pi) % (2 * math.pi) - math.pi))
                ends.append(i * DT)
            if not on and max(abs(p.vl), abs(p.vr)) < 0.02:
                break
        return self.Way(out, ends)

    def reach(self):
        """(x0, y0, x1, y1): what must be known of the ground for the next step."""
        r = 0.5 + self.chair.front + abs(self.plant.v) * (LOOK + 0.8) + 0.5
        x, y, _ = self.pose
        return x - r, y - r, x + r, y + r

    def step(self, wish, ground, movers, dt, now=None, hands=()):
        """WISH: cockpit.Wish. GROUND: ground.Seen for reach(), with what is no way for a chair that drives itself if `automatic`. MOVERS
        [Shape] people (kind person) and vehicles, with their speed. NOW: s, the clock of the person's hand; without it the time stepped. HANDS [(s, Wish)]: what
        the hand did since the last step.
        → State"""
        p, m = self.plant, self.margin
        self.t, self.live, self.around = (self.t + dt if now is None else now), now is not None, movers
        stood = not self.automatic
        early = [self.joy.step(t, q.button, q.forward, q.right, q.why) for t, q in hands]
        j = self.joy.step(self.t, wish.button, wish.forward, wish.right, wish.why)
        j = j._replace(said=[s for q in early + [j] for s in q.said], stop=next((q.stop for q in [j] + early[::-1] if q.stop), None))
        if self.starts and self.joy.mode == "standing" and not wish.why:      # asked in words, or the yes to parking
            self.joy.start()
            self.trick = Trick("parking") if self.parks else None      # its search has kept the room
            j = j._replace(mode="automatic", said=j.said + [(self.starts, "parks" if self.parks else "automatic starts", "asked")])
        if stood and j.mode == "automatic" and self.stood is not None:      # a person starts it again: it waits for the next one from now on, not since the last stop
            self.waits = self.free = None
            self.stood = self.t
        self.starts, heard, self.heard = None, self.heard, []
        said, why, tone, fork, v, w = heard + list(j.said), "", "go", None, 0.0, 0.0
        if j.stop:
            self.why, self.late, self.handed = j.stop, False, False
        if self.parking:
            self._parking(ground, movers, said)
        alone = j.mode == "automatic" and self.automatic
        if j.mode == "manual":
            v = j.forward * (p.v_fwd if j.forward > 0 else p.v_rev)
            w = steer(j.forward, j.right, v, self.chair.turn_rate)
        if alone:
            v, w, fork, no, why = self._follow(j, dt, ground, movers)
            if no:
                self._stop(no)
        if not self.automatic:
            self.waits = self.free = self.trick = self.back = None
            self.road = ground.road
        elif self.waits:
            why = self._wait(v, w, ground, movers, said)
            if self.waits or not self.automatic:
                v, w = -BACK_PACE if self.back else 0.0, 0.0
        go = self.joy.mode != "standing" and bool(v or w)
        if go:
            still = movers if alone else [s for s in movers if s.kind == "person" or math.hypot(*s.v) < 0.5]
            solid = ground.shapes + (ground.alone + ground.low if alone else [])
            near = ([] if self.trick else solid) + [self.shapes.Shape("object" if s.kind == "vehicle" else s.kind, s.points, 0.0, s.name)
                                                       for s in still if (s.kind == "person" or math.hypot(*s.v) < 0.5) and not (self.back and self._before(s))]
            stop, ahead = self.roll(p.v, p.w, 0.0), self.roll(v, w, LOOK)
            words = self.words.read(self._gaps(ahead, near), self._gaps(stop, near))
            (side, kind), worst = max(words.items(), key=lambda x: m.BANDS.index(x[1]))
            side = "on the " + side if words["left", kind] != words["right", kind] else "ahead"
            if worst != "ok":
                tone, why = "care", "%s %s %s" % (self._which(kind, near, ahead), worst.replace("_", " "), side)
                if alone:                                      # gently: whether it can still stop, the guard asks each step. By hand it is only said
                    v = max(-PACE[worst], min(max(PACE[worst], self.v - EASE * dt), v))
                if alone and worst == "critical":              # as chariot-intent: it stops, and a person takes over
                    go = False
                    what = "%s %s" % (self._which(kind, near, stop), side)
                    if self.back or all(k == "person" for (_, k), b in words.items() if b == worst):
                        self._hold(what, said)
                    else:
                        self._look(what, said)
        self.v = v if abs(v) <= abs(self.v) and v * self.v >= 0 else self.v + max(-SOFT * dt, min(SOFT * dt, v - (self.v if v * self.v >= 0 else 0.0)))
        if j.mode == "manual":                                 # the speed is not there yet: the same bend at every speed
            w = steer(j.forward, j.right, self.v, self.chair.turn_rate)
        most = (self.chair.turn_accel if alone else TURNS) * dt
        self.w = self.w + max(-most, min(most, w - self.w)) if go else 0.0
        if go and (self.v or self.w):
            least = m.TABLE["person"][2]                       # below it: critical
            if self.trick:                                     # its search has kept the room; here nothing may touch
                solid = [self.shapes.Shape(s.kind, s.points, 0.0, s.name) for s in solid if not (self.trick.leaves and s.name == LEAVES)]
            around = solid + [self.shapes.Shape(s.kind, s.points, least, s.name, s.v) for s in still]
            no = self.guard.refuses(self.roll(self.v, self.w, dt), self.chair.outline, around) if alone else None      # by hand nothing stops the person
            if no and alone and (self.back or no.kind == "person"):
                self._hold(no.name or no.kind, said)
            elif no:
                self._look(no.name or no.kind, said)
            else:
                self.brake, self.stood, self.why, self.late, self.handed = False, None, "", alone, False
                if not alone:
                    car = self.guard.refuses(ahead, self.chair.outline, [s for s in movers if s not in still])
                    if car:
                        tone, why = "care", "a vehicle comes: you decide"    # a person drives it across: warn, never brake or steer
        elif alone and no:
            said.append(("automatic", "stops and hands over", self.why))
        if not self.brake:
            p.step_vw(self.v, self.w, dt)
            if not (self.v or self.w) and max(abs(p.vl), abs(p.vr)) < 0.02:
                p.vl = p.vr = p.v = p.w = 0.0
                self.stood = self.t if self.stood is None else self.stood
                self.brake = not self.late or self.t - self.stood >= CLOSE
        return self._say(j, tone, why, said, fork, not wish.why)

    @property
    def automatic(self):
        return self.joy.mode == "automatic"

    def _follow(self, j, dt, ground, movers):
        """(m/s, rad/s, the next fork, why not, why slower than wished) along the pavement's middle, steered as the bench's chair is.
        It goes on from where the person let go: the farther beside the line, the farther ahead it aims, so that the chair glides over to it, and a
        higher speed comes down gently. (Aimed at LOOK ahead from half a metre beside it, the line lay across: it stopped dead and turned first.)"""
        if self.parks:
            v, w = self.parking.drive(self.pose, self.plant.v)
            return v, w, None, None, "parks: " + ("back" if v < 0 else "ahead" if v else "stands a moment")
        x, y, h = self.pose
        x, y = x + self.chair.centre * math.cos(h), y + self.chair.centre * math.sin(h)      # the outline's centre goes along the line
        begins = any(s[0] == "both let go" for s in j.said)
        if begins:
            self.follower = self.roads if self.road and self.roads else self.pavements
        f = self.follower
        if f is None:
            return 0.0, 0.0, None, "nothing here drives by itself", ""
        if begins:
            no = f.begin(x, y, h)
            self.share.forget()
            self.thought, self.tight, self.trick, self.tricks = 0, None, None, (0, self.pose)
            self.backs = 0, self.pose
            if no:
                return 0.0, 0.0, None, no, ""
        line, fork, taken, why = f.line(x, y, j.choice)
        if taken:
            self.joy.taken()
        if len(line) < 2:
            return 0.0, 0.0, fork, why, ""
        left = self.swept.ahead([tuple(q) for q in line], x, y, self.steer.LOOK)[1]
        if left < 0.3:
            return 0.0, 0.0, fork, why, ""
        if self.trick:
            out = self._manoeuvre(line, ground)
            if out:
                return out[0], out[1], fork, *out[2:]
        if self.back:                                          # _wait drives
            return 0.0, 0.0, fork, None, ""
        if self.thought % THINKS == 0:
            def half(s):
                return min(math.dist(a, b) for a, b in zip(s.points, s.points[1:])) / 2
            people = [(sum(p[0] for p in s.points) / len(s.points), sum(p[1] for p in s.points) / len(s.points), *s.v,
                       half(s), s.kind == "vehicle") for s in movers if s.kind == "person" or half(s) < BIKE]
            self.plan = self.share.plan(line, x, y, h, self.plant.v, j.pace, ground.field(), people, THINKS * dt)
            near = self.share.touch is not None and self.share.touch < TOUCHES
            self.tight = (self.tight or 0.0) + THINKS * dt if near else None
        self.thought += 1
        if self.tight and self.tight > 0.5:
            self._look("no way on: " + self._there(ground, x, y, h), j.said)
            return 0.0, 0.0, fork, None, "looks for a way through"
        line, wish, who = self.plan
        beside = min(_apart(q, r, x, y) for q, r in zip(line, line[1:]))
        look = max(self.steer.LOOK, GLIDE * beside)
        at = self.swept.ahead(line, x, y, look)[0]
        if who and wish == 0.0 and self.plant.v < 0.05 and not self.waits:
            self._hold("a person", j.said)
        word = "makes room for a person" if who and wish < j.pace else ""
        off = self.swept.wrap(math.atan2(at[1] - y, at[0] - x) - h)
        w = max(-self.chair.turn_rate, min(self.chair.turn_rate, self.steer.GAIN * self.steer.LOOK / look * off))
        ends, pace, rolls = math.sqrt(2 * self.chair.decel / 2 * left), max(wish, self.v - (DOWN if who else SOFT) * dt), self.v > ROLLS
        if abs(off) > self.steer.TURN_FIRST:
            if not rolls:
                return 0.0, w, fork, None, "turns on the spot first"
            pace = max(ROLLS, self.v - SOFT * dt)              # it rolls: slower into the turn, no stop
        return min(pace, ends), w, fork, None, "the way ends ahead" if ends < j.pace else word

    @property
    def parks(self):
        return self.parking is not None and self.parking.drives

    def reach_to_park(self):
        """As reach(): while it looks for a place, or parks."""
        x, y, _ = self.pose
        r = FAR + 0.5
        return x - r, y - r, x + r, y + r

    def ask(self, word, *more, at=None):
        """A wish in words (rules.Words): a voice assistant's, or the page's. It brings no power of its own: it goes to where the stick's wishes go. AT: (x, y) of a
        touched place. → what becomes of it"""
        mode = self.joy.mode
        if word == "stop_now":
            if self.parking and self.parking.busy:
                self.parking.ask(word)
            if mode == "standing":
                return "stands already"
            self._stop("asked to stop")
            self.handed = False
            return "stops"
        if word == "go_on":
            if mode != "standing":
                return "drives already"
            if self.parking and self.parking.busy:
                return "first yes or no to parking"
            self.starts = "go"
            return "automatic starts"
        if word in ("park_at", "agree", "never_mind"):
            if not self.parking:
                return "no rules for parking here"
            if mode == "manual":
                return "a person drives: let go first"
            if word == "park_at" and mode == "automatic" and not self.parks:
                self._stop("to look for the place")
                self.handed = False
            self.parking.ask(word, *more, at=at)
            return "heard"
        if word in ("turn_at", "set_pace", "resume_plan"):
            if mode != "automatic" or self.parks:
                return "only while it drives by itself"
            if word != "set_pace":
                self.joy.choice = more[0] if more and more[0] != "straight" else None
            if word != "turn_at":
                self.joy.pace = {"easy": 0.6, "brisk": self.joy.fastest}.get(more[0] if more else "", min(PACE_ASKED, self.joy.fastest))
            return "%s at the next fork" % (self.joy.choice or "straight on") if word == "turn_at" else "%.1f m/s" % self.joy.pace
        if word == "what_around":
            near = sorted((math.dist(self.pose[:2], (sum(p[0] for p in s.points) / len(s.points), sum(p[1] for p in s.points) / len(s.points))), s.name) for s in self.around)
            return "; ".join("%s at %.0f m" % (n, d) for d, n in near[:3]) or "nobody near"
        return "not for the chair"

    def _parking(self, ground, movers, said):
        p, mode = self.parking, self.joy.mode
        if p.drives and mode != "automatic":                   # the button, a lost line, something in the way: it has stopped
            p.ask("stop_now")
        people = [(sum(q[0] for q in s.points) / len(s.points), sum(q[1] for q in s.points) / len(s.points)) for s in movers if s.kind == "person"]
        stands = max(abs(self.plant.vl), abs(self.plant.vr)) < 0.02
        cells = ground.cells or (lambda known=None: None)
        for name, words in p.step(self.t, self.pose, stands, mode == "manual", lambda: cells(FAR), people):
            said.append(("parking", words, name))
            if name in ("park", "park_now"):
                self.starts = "yes"
            elif name in ("parked", "enough"):
                self.joy.stopped()
                self.why, self.v, self.w, self.late, self.handed, self.trick = "parked", 0.0, 0.0, False, False, None
            elif name.startswith("stop_") or name.startswith("taken_"):
                self.trick = None

    def _look(self, why, said):
        """The simple plan has no way on because of WHY: it stands and looks for a manoeuvre. After some of them at one place it hands over."""
        if self.parks:                                         # its way was free when it looked: somebody else has to
            self._stop(why)
            said.append(("automatic", "stops parking, hands over", why))
            return
        n, at = self.tricks
        if math.dist(at[:2], self.pose[:2]) > PLACE:
            n, at = 0, self.pose
        self.v = self.w = 0.0
        if n >= TRICKS or self.follower is None:
            self._stop(why)
            said.append(("automatic", "stops and hands over", self.why))
            return
        self.tricks, self.trick, self.tight = (n + 1, at), Trick(why), None
        said.append(("automatic", "stands and looks for a way through", why))

    def _manoeuvre(self, line, ground):
        """→ (m/s, rad/s, why not, what to say), or None: it is through."""
        t = self.trick
        if t.drive is None:
            if t.job is None:
                if max(abs(self.plant.vl), abs(self.plant.vr)) > 0.02 or ground.cells is None:
                    return 0.0, 0.0, None if ground.cells else t.why, "looks for a way through"
                asked = ground.cells(), self.pose, line
                if self.keep:
                    self.keep(*asked)
                t.job = self.pool.submit(manoeuvre.search, *asked, self.chair, self.lib)
            if self.live and not t.job.done():
                return 0.0, 0.0, None, "looks for a way through"
            plan = t.job.result()
            if plan is None:
                return 0.0, 0.0, t.why, ""
            t.drive = manoeuvre.Tracker(plan)
        v, w, done = t.drive.step(self.pose, self.plant.v)
        if done:
            self.trick, self.tight, self.thought = None, None, 0
            self.share.forget()
            return None
        return v, w, None, ("brushes the leaves: " if t.leaves else "manoeuvres: ") + ("backs up" if v < 0 else "ahead, slowly" if v else "turns on the spot")

    def _there(self, ground, x, y, h):
        """The name of what is nearest to the chair's front."""
        far = (self.chair.front + self.chair.rear) / 2
        tips = self.shapes.Shape("", [(x + far * math.cos(h) - s * self.chair.half * math.sin(h), y + far * math.sin(h) + s * self.chair.half * math.cos(h)) for s in (-1, 1)], 0.0, "")
        near = min(ground.shapes + ground.alone + ground.low, key=lambda s: self.shapes.apart(tips.points, s.points), default=None)
        return near.name if near else "too narrow"

    def _hold(self, who, said):
        """A person is in automatic's way: it stands and stays automatic. The brake keeps its time; once closed, only a person opens it."""
        if self.back:
            self._backed()
        self.waits, self.free, self.late = who, None, True
        self.v = self.w = 0.0
        said.append(("automatic", "stops and waits", who))

    def _wait(self, v, w, ground, movers, said):
        """Whether the wait is over: the plan has had a way on, V and W, for CLEAR s, and nobody stands in its first metre. → what to say of it."""
        if self.stood is not None and self.t - self.stood >= CLOSE:
            self._stop("%s, waited %g s" % (self.waits, CLOSE))
            said.append(("automatic", "the brake closes, hands over", self.why))
            return self.why
        if self.back:
            left = self.back[1] - math.dist(self.back[0][:2], self.pose[:2])
            if left > 0.02 and self._behind(left, ground, movers):
                return "backs up to go round a person"
            self._backed()
            return self.waits
        people, m = [s for s in movers if s.kind == "person"], self.margin
        way = self.roll(min(v, PACE["close"]), w, LOOK)
        near = min(self._gaps(way, people).values(), default=math.inf)
        if not (v or w and self.trick) or near < m.TABLE["person"][2] or self.guard.refuses(way, self.chair.outline, people):
            self.free = None
            if not self.trick and self.stood is not None and self.t - self.stood >= BACK_AFTER:
                self._back_up(ground, movers, said)
            return "backs up to go round a person" if self.back else self.waits
        self.free = self.t if self.free is None else self.free
        if self.t - self.free < CLEAR - 1e-6:
            return "a way on, goes in a moment"
        said.append(("automatic", "goes on", "there is a way"))
        self.waits = self.free = None
        return ""

    def _back_up(self, ground, movers, said):
        """The person stays: a little way straight back, if that is free, gives room to steer round them. Only some times at one place."""
        x, y, h = self.pose
        front = self.shapes.Shape("", self.chair.outline(x + ROUND / 2 * math.cos(h), y + ROUND / 2 * math.sin(h), h), 0.0, "")
        here = [s for s in movers if self._before(s) and self.shapes.apart(front.points, s.points) < ROUND / 2]
        if not here or any(math.hypot(*s.v) > STAYS for s in here):
            return
        n, at = self.backs
        if math.dist(at[:2], self.pose[:2]) > PLACE:
            n, at = 0, self.pose
        far = next((d for d in BACK if self._behind(d, ground, movers)), None) if n < BACKS else None
        if far:
            self.back, self.backs = (self.pose, far), (n + 1, at)
            said.append(("automatic", "backs up to go round a person", self.waits))

    def _behind(self, far, ground, movers):
        """Whether FAR m straight back are free, by the words and the guard that hold ahead: for the whole way, and where people will be by then. Who is before its front
        counts only for the guard's next step: who walks at the chair is not run away from."""
        way, solid, aft = self.roll(-BACK_PACE, 0.0, far / BACK_PACE), ground.shapes + ground.alone + ground.low, [s for s in movers if not self._before(s)]
        if "critical" in self.margin.Margins().read(self._gaps(way, solid + aft)).values():
            return False
        wide = lambda who: [self.shapes.Shape(s.kind, s.points, self.margin.TABLE["person"][2], s.name, s.v) for s in who]      # noqa: E731
        return not (self.guard.refuses(way, self.chair.outline, solid + wide(aft)) or self.guard.refuses(self.roll(-BACK_PACE, 0.0, DT), self.chair.outline, wide(movers)))

    def _before(self, s):
        """S is wholly before the chair's front: straight back it only goes away from there."""
        x, y, h = self.pose
        return min((a - x) * math.cos(h) + (b - y) * math.sin(h) for a, b in s.points) >= self.chair.front

    def _backed(self):
        """It has backed up, as far as it could: it stands, still waiting, and plans afresh from here."""
        self.back, self.tight, self.thought = None, None, 0
        self.share.forget()

    def _stop(self, why):
        """Something else than the person stops it: a new push drives again."""
        self.late = self.handed = self.automatic
        self.joy.stopped()
        self.why, self.v, self.w = why, 0.0, 0.0

    def _say(self, j, tone, why, said, fork, there):
        mode = self.joy.mode
        j = j._replace(mode=mode, ready=j.ready if mode == "manual" else 0.0, choice=self.joy.choice)
        moves = max(abs(self.plant.vl), abs(self.plant.vr)) > 0.0
        nxt = hint(j, self.joy.stale)
        if self.parking and self.parking.asks:
            nxt = self.parking.asks
        press = "press: stop" if mode == "automatic" or moves and mode == "standing" else "let go both: automatic" if j.ready >= 1.0 else \
                "let go: stop" if mode == "manual" else "hold and push: drive"
        slow = " slowly" if tone == "care" else ""
        if mode == "automatic" and self.waits and not self.back:
            out = "waiting", "WAITING: " + self.waits, "care", why or self.waits, "brakes" if moves else "stands"
        elif mode == "automatic":
            out = "automatic", "PARKING" if self.parks else "AUTOMATIC", tone, why, "drives itself" + slow
        elif mode == "manual" and j.ready >= 1.0:
            out = "let_go", "AUTOMATIC READY - LET GO", tone, why, "drives" + slow
        elif mode == "manual":
            out = ("back", "DRIVING BACK") if j.forward < 0 else ("hand", "DRIVING BY HAND")
            out = *out, tone, why, ("backs" if j.forward < 0 else "drives") + slow
        elif moves:
            out = "stopping", "STOPPING", "stop", self.why, "brakes"
        elif self.why == "parked":
            out = "brake", "PARKED", "none", "", "stands"
        elif self.why and self.why != "let go":
            word = SHORT.get(self.why, self.why)
            out = ("handed", "HANDED OVER: " + word) if self.handed else ("stopped", "STOPPED: " + word)
            out = *out, "stop", self.why, "stands"
        elif there and not self.joy.stale:
            out = "ready", "READY", "none", "", "stands"
        else:
            out = "brake", "BRAKE ON", "none", "", "stands"
        return State(*out, said, j, nxt, press, fork)

    def _gaps(self, way, around):
        """margin.gaps over the WAY, asked only of what is near enough to change a word: farther than that is "ok" at any distance."""
        m, out = self.margin, {}
        for pose in way[::4] + way[-1:]:
            body = self.chair.outline(*pose)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            along, aside = [x * c + y * s for x, y in body], [y * c - x * s for x, y in body]
            a0, a1, b0, b1 = min(along), max(along), min(aside), max(aside)
            near = []
            for q in around:
                if q.kind in m.TABLE:
                    x0, y0, x1, y1 = q.box
                    x, y, hx, hy = (x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2
                    u, v, ru, rv = x * c + y * s, y * c - x * s, hx * abs(c) + hy * abs(s), hx * abs(s) + hy * abs(c)
                    most = m.TABLE[q.kind][0] + m.HOLD + q.off + 0.01
                    if u - ru < a1 + most and u + ru > a0 - most and v - rv < b1 + most and v + rv > b0 - most:
                        near.append(q)
            for key, d in m.gaps([pose], self.chair.outline, near).items():
                out[key] = min(d, out.get(key, math.inf))
        return out

    def _which(self, kind, around, way):
        """The name of the nearest of this kind over the way."""
        bodies = [self.chair.outline(*way[i]) for i in (0, len(way) // 2, -1)]
        s, least = None, math.inf
        for q in around:
            if q.kind == kind:
                for b in bodies:
                    xs, ys = [p[0] for p in b], [p[1] for p in b]
                    if math.hypot(max(0.0, q.box[0] - max(xs), min(xs) - q.box[2]), max(0.0, q.box[1] - max(ys), min(ys) - q.box[3])) < least:
                        d = self.shapes.apart(b, q.points)
                        if d < least:
                            s, least = q, d
        return (s.name or s.kind).split(",")[0] if s else kind
