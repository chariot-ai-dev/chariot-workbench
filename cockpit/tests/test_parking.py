"""Parking in the cockpit: a wall, a bay in it, and the chair beside it; decided by the chair's own rules. METISC=<metis-lang>/src/metisc; without it, skipped."""
import math
import os
import unittest

import numpy as np

from test_rider import CHAIR, FREE, PLANT, REPOS, Wish, body, riding, Shape
from ground import CELL, Truth
from rules import Words

METISC = os.environ.get("METISC")
DOMAINS = (os.environ.get("INTENT") and __import__("pathlib").Path(os.environ["INTENT"]) or REPOS / "chariot-intent" / "behaviour") / "domains"


def yard(bay=0.9, deep=1.2):
    """A pavement with a wall along y = -1, and a bay in it at x = 1.5."""
    g, a = Truth(0.0, 0.0), np.arange(-60, 60) * CELL + CELL / 2
    p = np.array([(x, y) for x in a for y in a])
    wall = (p[:, 1] < -1.0) & ((abs(p[:, 0] - 1.5) > bay / 2) | (p[:, 1] < -1.0 - deep))
    for q, k, z in ((p[~wall], 2, 0.0), (p[wall], 3, 1.0)):
        for _ in range(3):
            g.see(np.column_stack([q, np.full(len(q), z)]), np.full(len(q), k), 0.0, 0.0, 0.0)
    return g


@unittest.skipUnless(METISC, "no METISC")
class Parking(unittest.TestCase):
    def setUp(self):
        self.r, self.g, self.log, self.t = riding.Rider(CHAIR, PLANT, (0.0, 0.0, 0.0), rules=(DOMAINS / "park_domain.llp", METISC)), yard(), [], 0.0

    def go(self, s, until=None, wish=FREE, people=()):
        who = [Shape("person", body(x, y, 0.0, 0.5, 0.5), 0.0, "a person") for x, y in people]
        for _ in range(round(s / 0.05)):
            if self.r.parking.job and not self.r.parking.fits:
                self.r.parking.job.result()                    # the search runs beside it: here it is waited for
            if self.r.parking.fix:
                self.r.parking.fix.result()
            box = self.r.reach_to_park() if self.r.parking.busy else self.r.reach()
            out = self.r.step(wish, self.g.around(*box, alone=self.r.automatic or self.r.parking.busy), who, 0.05)
            self.log += [q for q in out.said if q[0] == "parking"]
            if until and any(q[2] == until for q in self.log):
                return out
        return out

    def rules(self):
        return [q[2] for q in self.log]

    def test_back_first_and_nose_first_into_the_bay(self):
        for stand, looks in (("back", math.pi / 2), ("nose", -math.pi / 2)):
            self.setUp()
            self.r.ask("park_at", "touched", stand, at=(1.5, -1.6))
            out = self.go(1.0)
            self.assertIn(self.rules()[-1], ("offer", "offer_tight"))
            self.assertIn("Shall I?", out.next)
            self.assertTrue(self.r.brake)                      # it has only asked
            self.assertEqual(self.r.pose, (0.0, 0.0, 0.0))
            self.r.ask("agree")
            out = self.go(90.0, "parked")
            self.assertEqual((self.rules()[-1], out.word), ("parked", "PARKED"))
            x, y, h = self.r.pose
            self.assertLess(abs(math.remainder(h - looks, 2 * math.pi)), 0.06)
            self.assertLess(math.hypot(x + CHAIR.centre * math.cos(h) - 1.5, y + CHAIR.centre * math.sin(h) + 1.6), 0.3)
            self.go(1.0)
            self.assertTrue(self.r.brake)

    def test_along_the_wall_where_it_is_named_by_side(self):
        self.g = yard(bay=0.0)
        self.r.ask("park_at", "right", "side")
        self.go(1.0)
        self.assertIn(self.rules()[-1], ("offer", "offer_tight"))
        self.r.ask("agree")
        self.go(90.0, "parked")
        self.assertEqual(self.rules()[-1], "parked")
        self.assertLess(abs(self.r.pose[2]), 0.06)
        self.assertLess(self.r.pose[1] - CHAIR.half + 1.0, 0.45)

    def test_too_narrow_or_too_far(self):
        self.g = yard(bay=0.6)
        self.r.ask("park_at", "touched", "back", at=(1.5, -1.75))
        self.go(1.0)
        self.assertEqual(self.rules()[-1], "refuse")
        self.r.ask("park_at", "touched", "back", at=(6.0, 0.0))
        self.go(1.0)
        self.assertEqual(self.rules()[-1], "no_place")

    def test_the_button_ends_it_and_it_does_not_go_on_alone(self):
        self.r.ask("park_at", "touched", "back", at=(1.5, -1.6))
        self.go(1.0)
        self.r.ask("agree")
        self.assertEqual(self.go(4.0).word, "PARKING")
        self.go(0.1, wish=Wish(button=True))
        out = self.go(8.0)
        self.assertEqual(self.rules()[-1], "stop_parking")
        self.assertTrue(self.r.brake)
        self.assertNotEqual(out.word, "PARKING")

    def test_a_person_beside_it_is_waited_for_and_the_yes_lapses(self):
        self.r.ask("park_at", "touched", "back", at=(1.5, -1.6))
        self.go(1.0)
        self.r.ask("agree")
        self.go(6.0, people=[(1.5, 0.9)])
        self.assertEqual(self.rules()[-2:], ["wait", "too_long"])
        self.assertTrue(self.r.brake)
        self.go(3.0)
        self.assertEqual(self.r.pose, (0.0, 0.0, 0.0))
        self.r.ask("agree")
        self.go(1.0)
        self.assertEqual(self.rules()[-1], "park")

    def test_driven_away_by_hand_the_question_is_gone(self):
        self.r.ask("park_at", "touched", "back", at=(1.5, -1.6))
        self.go(1.0)
        self.go(1.5, wish=Wish(1.0, 0.0, True))
        self.assertEqual(self.rules()[-1], "leave_it")


class Said(unittest.TestCase):
    def test_a_voice_assistants_words(self):
        w = Words(DOMAINS / "task" / "intent.yaml")
        self.assertEqual(w.word({"intent": "PARK", "spot": "LEFT", "stand": "BACK"}), ("park_at", ["left", "back"]))
        self.assertEqual(w.word({"say": "Yes, do it!"}), ("agree", []))
        for bad in ({"intent": "PARK", "spot": "LEFT"}, {"intent": "PARK", "spot": "left) * x", "stand": "BACK"}, {"intent": "release_brake"}, {"say": "fly"}, {"intent": 3}, {"intent": "UNKNOWN"}):
            self.assertIsNone(w.word(bad)[0])

    def test_what_they_do(self):
        r = riding.Rider(CHAIR, PLANT, (0.0, 0.0, 0.0))
        self.assertEqual(r.ask("turn_at", "left"), "only while it drives by itself")
        r.ask("go_on")
        g = yard(bay=0.0)
        r.step(FREE, g.around(*r.reach()), [], 0.05)
        self.assertFalse(r.automatic)                          # asked, but nothing here drives by itself: it has handed over
        self.assertEqual(r.ask("park_at", "left", "any"), "no rules for parking here")


if __name__ == "__main__":
    unittest.main()
