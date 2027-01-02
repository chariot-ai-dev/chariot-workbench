"""joystick: what the stick and the ONE button on top of it mean. One state machine, no chair and no page in it.

  standing    nothing drives. The stick alone does nothing: a bump is harmless, said once a push
  manual      the button and a push: the chair does what the stick says, forward, back, turning
  automatic   the chair goes on by itself. The stick alone gives notches: left and right choose the way at the next fork, forward is
              faster and back is slower. Back never stops and never reverses: stopping is the button

- Button and forward held for READY s: automatic is ready. Both let go: automatic. Let go earlier: it stops.
- THE SLOPPY RELEASE. The two are never let go at once. Ready stays for LOOSE s after the last moment at which both were held, and the
  chair keeps its last command so long. Both gone within it, whichever was first: automatic. Else, at its end: it stops. Before ready
  there is no such time: the first of the two that goes stops the chair, and the other, let go later, starts nothing.
- The button pressed with the stick in the middle is a stop, on the press. If the stick is then pushed with the button still held, the
  person drives, and the READY s begin afresh. The same press during the sloppy release is a stop too.
- Back is never the way to automatic: a pull ends "ready" at once.
- A stop that is not the person's (a guard, a lost link) and the start of a drive both want a NEW push: until button and push were not
  both there, they count for nothing."""
import math
from collections import namedtuple

READY = 2.0                            # s: the owner's
LOOSE = 0.35                           # s: the owner's "about 0.3 s", and one message of the page
PUSHED = 0.10                          # of a full push: below it the stick is in the middle
FORWARD = 0.25                         # of a full push: from here on it is a forward push, however much it steers besides
NOTCH = 0.5                            # …: a notch, in automatic. One a push, however long it is held: the next only after the middle. The larger
                                       # of the two directions counts, so a diagonal push is never two
PACE, STEP, SLOWEST, FASTEST = 0.8, 0.2, 0.4, 1.5      # m/s: the wished speed at each start of automatic, a notch, and the range. The chair's own
                                       # limit goes before the last, and the guards before all

# MODE as above; FORWARD, RIGHT: the person's command (manual only); READY: 0..1; CHOICE: None, "left", "right"; PACE: the wished m/s in automatic; SAID: [(what was asked, what
# it did, why)] for the log; STOP: why it has just stopped, or None
Out = namedtuple("Out", "mode forward right ready choice pace said stop")


class Joystick:
    def __init__(self, fastest=FASTEST):
        self.fastest, self.pace = fastest, PACE
        self.mode, self.stale, self.choice = "standing", True, None
        self.since = self.last = None                          # both held forward: since when, and when last
        self.ready = False
        self.button, self.bumped, self.notched = False, False, False
        self.command, self.alone = (0.0, 0.0), False

    def stopped(self):
        """Something else than the person stopped the chair: automatic ends, and only a new push drives."""
        self._stand()
        self.stale = True

    def start(self):
        """Automatic, by another way than the stick: a person said so."""
        self._stand()
        self.mode, self.pace = "automatic", min(PACE, self.fastest)

    def taken(self):
        """The fork is behind the chair."""
        self.choice = None

    def _stand(self):
        self.mode, self.choice, self.since, self.ready, self.command = "standing", None, None, False, (0.0, 0.0)

    def step(self, t, button, forward, right, lost=None):
        """T: s, a clock that only goes on. LOST: why there is no word from the person, or None."""
        said, stop = [], None

        def out():
            part = 1.0 if self.ready else min(1.0, (t - self.since) / READY) if self.since is not None else 0.0
            return Out(self.mode, *self.command, part, self.choice, self.pace, said, stop)
        if lost:
            if self.mode != "standing":
                stop = lost
                said.append(("nothing", "automatic ends" if self.mode == "automatic" else "stops", lost))
            self.stopped()
            self.button = True                                 # held or not, nobody knows: only a press seen from the start is a press
            return out()
        pushed = math.hypot(forward, right) >= PUSHED
        press, self.button = button and not self.button, button
        if not (button and pushed):
            self.stale = False
        if not pushed:
            self.bumped = self.notched = False

        if press and not pushed:                               # the button alone, on the press
            if self.mode != "standing":
                stop = "the button alone"
                said.append(("button alone", "automatic ends" if self.mode == "automatic" else "stops", stop))
            self._stand()
            return out()

        if button and pushed and not self.stale:
            if self.mode == "automatic":
                said.append(("button and stick", "the person drives", "takes over from automatic"))
            if self.mode != "manual":
                self._stand()
                self.mode = "manual"
            if not (self.ready and t - self.last <= LOOSE + 1e-6 and forward > -PUSHED and math.hypot(forward, right) < FORWARD):
                self.command = forward, right                  # else: the stick springs back, a sloppy release
            if forward >= FORWARD:
                self.since, self.last = t if self.since is None else self.since, t
                if not self.ready and t - self.since >= READY - 1e-6:
                    self.ready = True
                    said.append(("button and forward", "automatic is ready", "held for %g s" % READY))
            elif forward <= -PUSHED or not self.ready or t - self.last > LOOSE + 1e-6:
                self.since, self.ready = None, False
            return out()

        if self.mode == "manual":                              # one of the two is let go, or both
            if self.ready and t - self.last <= LOOSE + 1e-6:
                if not button and not pushed:
                    self._stand()
                    self.mode, self.pace = "automatic", min(PACE, self.fastest)
                    said.append(("both let go", "automatic starts", "was ready"))
                return out()                                   # else: the last command goes on, until it is clear
            stop = "let go" if not button and not pushed else "the stick was let go" if button else "the button was let go"
            if self.ready:
                stop += ", the other was held on"
            self._stand()
            self.bumped = pushed                               # the rest of this push is no bump
            return out()

        if self.mode == "automatic":
            if max(abs(forward), abs(right)) >= NOTCH and not self.notched and not button:
                self.notched = True
                if abs(right) > abs(forward):
                    self.choice = "right" if right > 0 else "left"
                    said.append(("stick " + self.choice, "%s at the next fork" % self.choice, "chosen"))
                else:
                    was, word = self.pace, "faster" if forward > 0 else "slower"
                    self.pace = round(max(min(SLOWEST, self.fastest), min(self.fastest, was + math.copysign(STEP, forward))), 2)
                    said.append(("stick " + ("forward" if forward > 0 else "back"), "%s: %.1f m/s" % (word, self.pace),
                                 "wished" if self.pace != was else "the range ends here"))
            return out()

        if pushed and not button and not self.bumped:
            self.bumped = True
            said.append(("stick alone", "nothing", "it needs the button"))
        return out()


def hint(out, stale=False):
    """The next possible step, in one line."""
    if out.mode == "automatic":
        return "Stick: faster / slower, left / right at the fork; button: stop"
    if out.mode == "manual":
        if out.ready >= 1.0:
            return "Let both go: the chair goes on by itself. Button alone: stop"
        if out.ready > 0.0:
            return "Hold on: automatic is ready soon. Let go: stop"
        return "Let go: stop"
    return "Let go first, then hold the button and push" if stale else "Hold the button and push: drive. Forward for %g s: automatic is ready" % READY
