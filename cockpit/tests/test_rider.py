"""The rider's rules on made ground, without a simulator. INTENT=<chariot-intent>/behaviour GEOMETRY=<chariot>/config/geometry; else the
repositories beside this one."""
import math
import os
import sys
import unittest
from collections import namedtuple
from pathlib import Path
from unittest import mock

import numpy as np

HERE = Path(__file__).resolve()
REPOS = HERE.parents[3]
sys.path.insert(0, str(HERE.parents[1]))
import rider as riding  # noqa: E402

CHAIR, PLANT = riding.load(os.environ.get("INTENT", REPOS / "chariot-intent" / "behaviour"), os.environ.get("GEOMETRY", REPOS / "chariot" / "config" / "geometry"))
from follow import Follower  # noqa: E402
from ground import CELL, Truth  # noqa: E402
from world.shapes import Shape, body  # noqa: E402

Wish = namedtuple("Wish", "forward right button why", defaults=(0.0, 0.0, False, None))
FREE = Wish()


def ground(height=lambda x, y: 0.0, holes=None, wall=None):
    """A pavement of made points, one a cell."""
    g = Truth(0.0, 0.0)
    a = np.arange(-120, 120) * CELL + CELL / 2
    p = np.array([(x, y, height(x, y)) for x in a for y in a if not (holes and holes(x, y))])
    g.see(p, np.full(len(p), 2), 0.0, 0.0, 0.0)
    if wall:
        q = np.array([(wall, y, 1.0) for y in a])
        g.see(q, np.full(len(q), 4), 0.0, 0.0, 0.0)
    return g


class Rider(unittest.TestCase):
    def setUp(self):
        self.r = riding.Rider(CHAIR, PLANT, (0.0, 0.0, 0.0))

    def go(self, wish, s, g, movers=()):
        for _ in range(round(s / 0.05)):
            out = self.r.step(wish, g.around(*self.r.reach(), alone=self.r.automatic), list(movers), 0.05)
        return out

    def front(self):
        return self.r.pose[0] + CHAIR.front

    def test_brake_on_until_a_push_and_again_when_standing(self):
        g = ground()
        self.assertTrue(self.r.brake)
        self.go(Wish(1.0, 0.0, True), 0.5, g)
        self.assertTrue(self.r.brake)                          # pushed already at the start: not a new push
        self.go(FREE, 0.1, g)
        self.assertEqual(self.go(Wish(1.0, 0.0, True), 1.0, g).key, "hand")
        self.assertFalse(self.r.brake)
        self.assertEqual(self.go(FREE, 2.0, g).key, "ready")
        self.assertTrue(self.r.brake)

    def test_one_state_at_a_time_and_each_has_its_word(self):
        g = ground()
        self.assertEqual(self.go(Wish(why="nobody drives"), 0.1, g).word, "BRAKE ON")
        self.assertEqual(self.go(FREE, 0.1, g).word, "READY")
        self.assertEqual(self.go(Wish(1.0, 0.0, True), 1.0, g).word, "DRIVING BY HAND")
        self.assertEqual(self.go(FREE, 0.1, g).word, "STOPPING")
        self.assertEqual(self.go(FREE, 2.0, g).word, "READY")
        self.assertEqual(self.go(Wish(-1.0, 0.0, True), 1.0, g).word, "DRIVING BACK")
        self.go(FREE, 2.0, g)
        self.assertEqual(self.go(Wish(1.0, 0.0, True), 2.2, g).word, "AUTOMATIC READY - LET GO")
        self.assertEqual(self.go(Wish(why="no word from the joystick"), 3.0, g).word, "STOPPED: lost connection")

    def test_soft_start_and_the_full_speed_of_the_drive_file(self):
        g = ground()
        self.go(FREE, 0.1, g)
        self.go(Wish(1.0, 0.0, True), 1.0, g)
        self.assertLess(self.r.plant.v, 0.65)
        self.go(Wish(1.0, 0.0, True), 3.0, g)
        self.assertAlmostEqual(self.r.plant.v, PLANT.v_fwd, delta=0.05)

    def test_the_button_silence_and_an_old_picture_stop_it_until_a_new_push(self):
        g = ground()
        for stop in (Wish(0.0, 0.0, True), Wish(why="no word from the joystick"), Wish(why="the picture is old")):
            self.r.put((0.0, 0.0, 0.0))
            self.go(FREE, 0.1, g)
            self.go(Wish(1.0, 0.0, True), 2.0, g)
            self.go(stop, 2.0, g)
            self.assertTrue(self.r.brake)
            if stop.button:                                    # the button alone, then pushed: that drives
                self.assertEqual(self.go(Wish(1.0, 0.0, True), 1.0, g).key, "hand")
                continue
            self.assertTrue(self.go(Wish(1.0, 0.0, True), 1.0, g).word.startswith("STOPPED"))
            self.go(FREE, 0.1, g)
            self.assertEqual(self.go(Wish(1.0, 0.0, True), 1.0, g).key, "hand")

    def test_by_hand_nothing_stops_or_slows_it_and_everything_is_said(self):
        """The owner: "When I drive by hand, I have full control." """
        who = Shape("person", body(4.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")
        for g, movers, why in ((ground(lambda x, y: 0.0 if x < 4.0 else -0.12), (), "kerb"), (ground(lambda x, y: 0.0 if x < 4.0 else 0.15), (), "kerb"),
                               (ground(wall=4.05), (), "wall"), (ground(holes=lambda x, y: x > 4.0), (), "unknown"), (ground(), [who], "person")):
            self.setUp()
            self.go(FREE, 0.1, g)
            said = set()
            for _ in range(100):
                out = self.go(Wish(1.0, 0.0, True), 0.05, g, movers)
                said.add(out.why)
            self.assertTrue(any(why in q for q in said), (why, said))
            self.assertGreater(self.front(), 5.0)
            self.assertAlmostEqual(self.r.plant.v, PLANT.v_fwd, delta=0.05)

    @mock.patch.object(riding, "BACKS", 0)                     # the waiting alone
    def test_started_again_it_waits_afresh_for_who_is_still_there(self):
        class Way:                                             # straight on
            at = None
            begin = staticmethod(lambda x, y, h: None)
            line = staticmethod(lambda x, y, choice: ([(x - 1.0 + i, 0.0) for i in range(14)], None, False, None))
        self.r = riding.Rider(CHAIR, PLANT, (0.0, 0.0, 0.0), Way())
        g, who = ground(), [Shape("person", body(3.5, y, 0.0, 0.4, 0.4), 0.0, "a person") for y in np.arange(-3.0, 3.1, 0.5)]
        self.go(FREE, 0.1, g)
        self.r.ask("go_on")
        self.go(FREE, 11.0, g, who)
        self.assertEqual(self.r.joy.mode, "standing")          # it has waited, and gave itself back
        self.r.ask("go_on")
        self.go(FREE, 3.0, g, who)
        self.assertEqual(self.r.joy.mode, "automatic")
        self.go(FREE, 4.0, g, who)
        self.assertEqual(self.r.joy.mode, "standing")

    def test_the_stick_steers_like_a_car_and_on_the_spot(self):
        g, bends = ground(), []
        for push in (0.4, 0.7, 1.0):                           # the same bend at every speed
            self.setUp()
            self.go(FREE, 0.1, g)
            self.go(Wish(push, 0.3, True), 4.0, g)
            bends.append(self.r.plant.w / self.r.plant.v)
        for b in bends:
            self.assertAlmostEqual(b, -math.tan(0.3 * riding.ANGLE) / riding.BASE, delta=0.03)
        self.setUp()
        self.go(FREE, 0.1, g)
        self.go(Wish(0.0, 1.0, True), 2.0, g)                  # sideways alone: on the spot, to the right
        self.assertLess(self.r.pose[2], -0.8)
        self.assertLess(math.hypot(*self.r.pose[:2]), 0.02)
        for f in np.linspace(-1, 1, 41):                       # no jump from the one to the other
            a, b = (riding.steer(f + e, 0.5, f * 1.5, 0.7) for e in (0.0, 0.01))
            self.assertLess(abs(a - b), 0.05)

    def test_a_coming_vehicle_is_said_and_never_braked_for(self):
        g, car = ground(), Shape("vehicle", body(4.0, 6.0, 0.0, 2.0, 4.0), 0.0, "a vehicle", (0.0, -5.0))
        self.go(FREE, 0.1, g)
        self.go(Wish(1.0, 0.0, True), 2.0, g)
        v = self.r.plant.v
        self.assertIn("vehicle", self.go(Wish(1.0, 0.0, True), 0.1, g, [car]).why)
        self.assertGreaterEqual(self.r.plant.v, v)

    def alone(self, g, strip, start=(0.0, 0.0, 0.0), s=0.0, movers=()):
        """In automatic after the 2 s of push."""
        self.r = riding.Rider(CHAIR, PLANT, start, Follower([strip]))
        self.go(FREE, 0.1, g)
        self.go(Wish(1.0, 0.0, True), 2.2, g)
        return self.go(FREE, 0.05 + s, g, movers)

    def test_automatic_goes_on_along_the_line_at_its_pace_until_the_button(self):
        g = ground()
        out = self.alone(g, [(x, 0.4) for x in range(-5, 12)], s=4.0)
        self.assertEqual(out.key, "automatic")
        self.assertAlmostEqual(self.r.plant.v, 0.8, delta=0.05)
        self.assertGreater(self.r.pose[1], 0.1)                # the line only pulls: on open ground there is no hurry to it
        self.assertLess(self.r.pose[1], 0.5)
        self.assertTrue(self.go(Wish(0.0, 0.0, True), 1.5, g).word == "STOPPED: button")
        self.assertTrue(self.r.brake)

    def test_automatic_goes_on_from_where_the_person_let_go_without_a_break(self):
        """Beside the middle, across it, faster than its pace: no stop, no jerk, and along the way without swinging past the line."""
        strip = [(float(x), 0.0) for x in range(-10, 30)]
        for y, yaw in ((0.0, 0.0), (0.6, 0.0), (-0.9, 0.0), (0.6, 0.3), (-0.6, 0.4)):
            with self.subTest(y=y, yaw=yaw):
                g = ground()
                self.r = riding.Rider(CHAIR, PLANT, (-4.0, y, yaw), Follower([strip]))
                self.go(FREE, 0.1, g)
                self.go(Wish(1.0, 0.0, True), 2.2, g)
                v0, side, far = self.r.plant.v, math.copysign(1.0, self.r.pose[1]), abs(self.r.pose[1]) > 0.3
                self.assertGreater(v0, 1.0)
                speeds, over = [v0], 0.0
                for _ in range(200):
                    self.assertEqual(self.go(FREE, 0.05, g).key, "automatic")
                    speeds.append(self.r.plant.v)
                    if far:                                    # else the person was steering across it already
                        over = min(over, side * self.r.pose[1])
                self.assertGreater(min(speeds), 0.72)
                self.assertLess(max(a - b for a, b in zip(speeds, speeds[1:])), 0.05)        # under 1 m/s²
                self.assertGreater(over, -0.15)
                self.assertLess(abs(self.r.pose[1]), 0.45)
                self.assertLess(abs(self.r.pose[2]), 0.1)

    def test_automatic_stops_before_a_low_step_and_a_car_road_and_the_brake_waits_5_s(self):
        road = ground()
        road.cls[road.cls > 0] = 2
        road.cls[round(6.0 / CELL) - road.x0:] = 1
        for g, movers, why in ((ground(lambda x, y: 0.0 if x < 6.0 else 0.03), (), "edge|low"), (road, (), "edge|road")):
            out = self.alone(g, [(x, 0.0) for x in range(-5, 12)], s=3.0, movers=movers)
            for _ in range(200):
                if not self.r.automatic:
                    break
                out = self.go(FREE, 0.05, g, movers)
            self.assertFalse(self.r.automatic)
            self.assertRegex(self.r.why, why)
            self.assertLess(self.front(), 6.0)
            out = self.go(FREE, 2.0, g, movers)
            self.assertTrue(out.word.startswith("HANDED OVER: "), out.word)
            self.go(FREE, 1.0, g, movers)
            self.assertFalse(self.r.brake)
            self.go(FREE, 3.5, g, movers)
            self.assertTrue(self.r.brake)

    def test_on_a_narrow_way_it_keeps_the_same_room_on_both_sides(self):
        """A bush over the right of the pavement and grass on the left: the map's middle is a hand's breadth from the leaves."""
        def seen(left, right):
            g = ground()
            for i in range(-120, 120):
                y = i * CELL + CELL / 2
                if y > left:
                    g.cls[:, i - g.y0] = 9
                if y < -right:
                    g.thing[round(3.0 / CELL) - g.x0:, i - g.y0] = 9
            return g
        for left, right, y in ((1.2, 0.45, 0.25), (0.75, 0.45, 0.05)):
            g = seen(left, right)
            out = self.alone(g, [(x, 0.0) for x in range(-5, 30)], (-1.5, 0.0, 0.0), 11.0)      # by hand it comes up fast
            self.assertEqual(out.key, "automatic", out.why)
            self.assertGreater(self.r.pose[0], 3.5)
            self.assertAlmostEqual(self.r.pose[1], y, delta=0.08)
            self.assertNotIn("too close", out.why)

    def test_the_quick_gaps_give_the_same_words(self):
        rng = np.random.default_rng(5)
        m = self.r.margin
        for _ in range(150):
            self.r.put((0.0, 0.0, rng.uniform(-3, 3)))
            way = self.r.roll(0.8, rng.uniform(-0.8, 0.8), 1.0)
            around = [Shape(rng.choice(["road", "object", "person"]), body(*rng.uniform(-2, 2, 2), rng.uniform(-3, 3), *rng.uniform(0.1, 0.6, 2)), 0.05) for _ in range(4)]
            for bound in (0.0, m.HOLD):
                a, b = (m.Margins().read({k: d - bound for k, d in g.items()}) for g in (self.r._gaps(way, around), m.gaps(way[::4] + way[-1:], CHAIR.outline, around)))
                self.assertEqual(a, b)

    def narrow(self):
        """A pavement 1.5 m wide between walls: no way round a person."""
        g = ground()
        for i in range(-120, 120):
            if abs(i * CELL + CELL / 2) > 0.75:
                g.thing[:, i - g.y0] = 4
        return g

    def until_it_waits(self, g, who):
        self.alone(g, [(x, 0.0) for x in range(-5, 30)], s=0.5, movers=who)
        for _ in range(300):
            out = self.go(FREE, 0.05, g, who)
            if out.key == "waiting":
                break
        self.assertEqual(out.key, "waiting")
        self.assertRegex(out.word, "WAITING: .*person")
        return self.go(FREE, 1.0, g, who)

    def test_for_a_person_it_waits_and_goes_on_when_there_is_a_way(self):
        g, who = self.narrow(), [Shape("person", body(5.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        self.until_it_waits(g, who)
        self.assertLess(self.front(), 4.8)
        self.assertEqual(self.r.plant.v, 0.0)
        self.assertEqual(self.go(FREE, 0.3, g).key, "waiting")
        self.assertEqual(self.go(FREE, 0.5, g).key, "automatic")
        self.go(FREE, 1.5, g)
        self.assertGreater(self.r.plant.v, 0.4)

    def test_a_person_who_stands_on_a_wide_pavement_is_gone_round_without_a_stop(self):
        g, who = ground(), [Shape("person", body(5.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        self.alone(g, [(x, 0.0) for x in range(-5, 30)], s=0.5, movers=who)
        near = 9.0
        for _ in range(180):
            self.assertEqual(self.go(FREE, 0.05, g, who).key, "automatic")
            near = min(near, math.dist(self.r.pose[:2], (5.0, 0.0)))
        self.assertGreater(self.r.pose[0], 6.0)
        self.assertGreater(near, 0.8)

    def test_one_who_comes_back_is_waited_for_again(self):
        g, who = self.narrow(), [Shape("person", body(5.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        self.until_it_waits(g, who)
        self.go(FREE, 0.3, g)
        self.go(FREE, 0.2, g, who)
        self.assertEqual(self.go(FREE, 0.3, g).key, "waiting")
        self.assertEqual(self.go(FREE, 0.5, g).key, "automatic")

    @mock.patch.object(riding, "BACKS", 0)
    def test_after_5_s_for_a_person_the_brake_closes_and_only_a_push_drives(self):
        g, who = self.narrow(), [Shape("person", body(5.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        self.until_it_waits(g, who)
        self.assertFalse(self.r.brake)
        self.assertEqual(self.go(FREE, 5.0, g, who).key, "handed")
        self.go(FREE, 5.0, g)
        self.assertTrue(self.r.brake)
        self.assertEqual(self.r.plant.v, 0.0)

    AHEAD = Shape("person", body(4.45, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")

    def steps_in(self, g, s, more=lambda t: [], who=lambda t: [Rider.AHEAD]):
        """Somebody steps in front of it: it stands at x = 3.2, its rear at 3.1. Then S s with them, and with MORE(s since then). → [(s, x, m/s, key, why)], how often it backed up"""
        self.alone(g, [(x, 0.0) for x in range(-5, 30)], s=1.55)
        way, n = [], 0
        for k in range(round(s / 0.05)):
            out = self.go(FREE, 0.05, g, who(k * 0.05) + more(k * 0.05))
            n += sum(q[1].startswith("backs up") for q in out.said)
            way.append((k * 0.05, self.r.pose[0], self.r.plant.v, out.key, out.why))
        return way, n

    def test_for_one_who_stays_close_ahead_it_backs_up_and_goes_round(self):
        way, n = self.steps_in(ground(), 20.0 + riding.BACK_AFTER)
        stands = next(q[0] for q in way if q[2] == 0.0)
        back = [q for q in way if q[2] < 0.0]
        self.assertIn(n, (1, 2))
        self.assertAlmostEqual(back[0][0] - stands, riding.BACK_AFTER, delta=0.15)
        self.assertGreater(min(q[2] for q in back), -0.4)
        self.assertLess(max(q[1] for q in way[:round(20 * (8.0 + riding.BACK_AFTER))]) - min(q[1] for q in way), 2 * 1.0)
        self.assertEqual({q[4] for q in back if q[2] < -0.28 and q[3] == "automatic"}, {"backs up to go round a person"})
        self.assertGreater(self.r.pose[0], 6.0)
        self.assertEqual(self.r.joy.mode, "automatic")

    def test_it_does_not_back_up_when_that_way_is_not_free(self):
        def behind(x, v=0.0):
            return [Shape("person", body(x, 0.0, 0.0, 0.4, 0.4), 0.0, "a person", (v, 0.0))]
        wall, road, hole, step = ground(), ground(), ground(), ground()
        for name, g, more in (("a person", ground(), lambda t: behind(2.5)), ("one who comes", ground(), lambda t: behind(-2.0 + t, 1.0) if t < 4.5 else behind(2.5)),
                              ("a wall", wall, None), ("a road", road, None), ("unknown", hole, None), ("a step", step, None)):
            with self.subTest(name):
                def later(t, g=g):                             # not there yet when it comes by
                    i = slice(round(2.2 / CELL) - g.x0, round(2.7 / CELL) - g.x0)
                    if g is wall:
                        g.thing[i] = 4
                    if g is road:
                        g.cls[i] = 1
                    if g is hole:
                        g.top[i] = np.nan
                    if g is step:
                        g.top[i] = -0.1
                    return []
                way, n = self.steps_in(g, 8.0, more or later)
                self.assertEqual(n, 0)
                self.assertGreaterEqual(min(q[2] for q in way), 0.0)
                self.assertEqual(way[-1][3], "handed")         # the 5 s are as they were

    def test_backing_up_it_stops_for_one_who_comes_behind_it(self):
        who = Shape("person", body(2.35, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")
        way, n = self.steps_in(ground(), 6.0 + riding.BACK_AFTER, lambda t: [who] if t > riding.BACK_AFTER + 1.6 else [])
        self.assertEqual(n, 1)
        self.assertLess(min(q[2] for q in way), -0.2)
        self.assertGreaterEqual(min(q[1] for q in way) - CHAIR.rear - 2.55, self.r.margin.TABLE["person"][2] - 0.01)

    def test_at_one_place_it_backs_up_only_so_often_and_then_hands_over(self):
        way, n = self.steps_in(self.narrow(), 30.0)
        self.assertEqual(n, riding.BACKS)
        self.assertEqual(way[-1][3], "handed")
        self.assertTrue(self.r.brake)
        last = max(q[0] for q in way if q[2] != 0.0)
        self.assertAlmostEqual(next(q[0] for q in way if q[3] == "handed") - last, riding.CLOSE, delta=0.15)

    def test_for_one_who_walks_on_it_only_waits(self):
        way, n = self.steps_in(ground(), 8.0, who=lambda t: [Rider.AHEAD] if t < 2.0 else [])
        self.assertEqual(n, 0)
        self.assertGreaterEqual(min(q[2] for q in way), 0.0)
        self.assertGreater(self.r.pose[0], 5.0)

    def test_in_a_crowd_that_walks_it_does_not_back_up(self):
        walks = Shape("person", body(4.45, 0.0, 0.0, 0.4, 0.4), 0.0, "a person", (0.0, 0.5))      # there is always the next one
        way, n = self.steps_in(ground(), 8.0, who=lambda t: [walks])
        self.assertEqual(n, 0)
        self.assertGreaterEqual(min(q[2] for q in way), 0.0)

    def test_by_hand_it_never_backs_up_by_itself(self):
        g = ground()
        self.r = riding.Rider(CHAIR, PLANT, (3.2, 0.0, 0.0), Follower([[(x, 0.0) for x in range(-5, 30)]]))
        self.go(FREE, 4.0, g, [self.AHEAD])
        self.assertEqual(self.r.pose[0], 3.2)
        self.go(Wish(0.3, 0.0, True), 1.0, g, [self.AHEAD])
        x = self.r.pose[0]
        self.assertGreater(x, 3.2)
        self.go(FREE, 6.0, g, [self.AHEAD])
        self.assertGreaterEqual(self.r.pose[0], x)

    def test_the_button_ends_the_wait(self):
        g, who = self.narrow(), [Shape("person", body(5.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        self.until_it_waits(g, who)
        self.assertEqual(self.go(Wish(0.0, 0.0, True), 0.1, g, who).word, "STOPPED: button")
        self.assertEqual(self.go(FREE, 4.0, g).key, "stopped")
        self.assertEqual(self.r.plant.v, 0.0)

    def test_a_lost_connection_ends_the_wait(self):
        g, who = self.narrow(), [Shape("person", body(5.0, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        self.until_it_waits(g, who)
        self.go(Wish(why="no word from the joystick"), 0.1, g, who)
        self.go(FREE, 4.0, g)
        self.assertFalse(self.r.automatic)
        self.assertEqual(self.r.plant.v, 0.0)

    def test_the_wished_speed_outlives_a_guards_slow_down(self):
        g = ground()
        self.alone(g, [(x, 0.0) for x in range(-5, 12)], s=0.5)
        self.go(Wish(1.0), 0.2, g)
        self.go(FREE, 0.1, g)
        beside = Shape("person", body(self.r.pose[0] + 2.5, 1.0, 0.0, 0.4, 0.4), 0.0, "a person")
        out = self.go(FREE, 1.2, g, [beside])
        self.assertEqual((out.key, out.joy.pace), ("automatic", 1.0))
        self.go(FREE, 1.5, g)
        self.assertAlmostEqual(self.r.plant.v, 1.0, delta=0.05)

    def test_automatic_hands_over_where_the_line_ends_or_there_is_none(self):
        g = ground()
        out = self.alone(g, [(x, 0.0) for x in range(-5, 7)], s=12.0)
        self.assertIn("ends", out.why)
        self.assertIn("no pavement", self.alone(g, [(x, 5.0) for x in range(-5, 7)], s=1.0).why)

    def test_silence_stops_automatic_and_closes_the_brake_at_once(self):
        g = ground()
        self.alone(g, [(x, 0.0) for x in range(-5, 12)], s=1.0)
        self.go(Wish(why="no word from the joystick"), 1.5, g)
        self.assertTrue(self.r.brake)

    def test_right_is_right_also_in_reverse(self):
        g = ground()
        for f in (0.5, -0.5):
            self.r.put((0.0, 0.0, 0.0))
            self.go(FREE, 0.1, g)
            self.go(Wish(f, 0.5, True), 1.0, g)
            self.assertLess(self.r.pose[2], -0.1)


if __name__ == "__main__":
    unittest.main()
