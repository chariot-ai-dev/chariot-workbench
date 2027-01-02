"""What the lamps and sounds are asked, read off a rider on made ground; the rules are the chair's own."""
import ctypes as C
import re
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as N

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_rider import CHAIR, FREE, PLANT, Wish, ground, riding  # noqa: E402
import signals as sig  # noqa: E402
from follow import Follower  # noqa: E402
from world.shapes import Shape, body  # noqa: E402


class Side(unittest.TestCase):
    def run_(self, values, dt=0.05):
        s = sig.Side(0.4, 0.25, 0.3)
        return [s.step(k * dt, v) for k, v in enumerate(values)]

    def test_only_what_is_clear_and_lasts(self):
        self.assertEqual(set(self.run_([0.39] * 40)), {sig.NONE})
        self.assertEqual(set(self.run_(([0.6] * 5 + [0.0]) * 6)), {sig.NONE})
        got = self.run_([0.6] * 10)
        self.assertEqual((got[5], got[6]), (sig.NONE, sig.LEFT))

    def test_it_does_not_flicker_about_the_threshold_and_ends_below_it(self):
        got = self.run_([0.6] * 10 + [0.45, 0.3] * 20 + [0.2])
        self.assertEqual(set(got[6:-1]), {sig.LEFT})
        self.assertEqual(got[-1], sig.NONE)

    def test_over_to_the_other_side_it_begins_afresh(self):
        got = self.run_([0.6] * 10 + [-0.6] * 10)
        self.assertEqual((got[9], got[10], got[-1]), (sig.LEFT, sig.NONE, sig.RIGHT))


class Header(unittest.TestCase):
    def test_the_structs_are_those_of_the_header(self):
        """Every field by its name, place and size, and no field more: one moved in signals_c.h would be read as another lamp."""
        pairs = (("sig_request", sig.Request), ("sig_motion", sig.Motion), ("sig_state", sig.State))
        text = re.sub(r"/\*.*?\*/", "", (sig.source() / "signals_c.h").read_text(), flags=re.S)
        for name, k in pairs:                                  # one more at the end could hide in what fills the struct up
            inside = re.search(r"struct \{([^}]*)\} %s;" % name, text).group(1)
            self.assertEqual(re.findall(r"(\w+)(?:\[\d+\])?\s*[,;]", inside), [f for f, _ in k._fields_], name)
        show = "".join('printf("%%zu", sizeof(%s));' % n + "".join('printf(" %%zu %%zu", offsetof(%s, %s), sizeof((%s*)0)->%s);' % (n, f, n, f) for f, _ in k._fields_) + 'puts("");' for n, k in pairs)
        with tempfile.TemporaryDirectory() as d:
            (Path(d) / "a.cc").write_text('#include "signals/signals_c.h"\n#include <cstddef>\n#include <cstdio>\nint main() {%s}' % show)
            subprocess.run(["g++", "-I", str(sig.source().parent), d + "/a.cc", "-o", d + "/a"], check=True)
            lines = subprocess.run([d + "/a"], check=True, capture_output=True, text=True).stdout.splitlines()
        for (name, k), line in zip(pairs, lines, strict=True):
            self.assertEqual([C.sizeof(k)] + [q for f, _ in k._fields_ for q in (getattr(k, f).offset, getattr(k, f).size)], list(map(int, line.split())), name)


class Lamps(unittest.TestCase):
    def setUp(self):
        self.r = riding.Rider(CHAIR, PLANT, (0.0, 0.0, 0.0))
        self.s, self.t, self.horn, self.light, self.dark = sig.Signals(sig.library()), 0.0, 0, "auto", False

    def go(self, wish, s, g, movers=()):
        """→ the words of each step"""
        out = []
        for _ in range(round(s / 0.05)):
            self.t += 0.05
            self.state = self.r.step(wish, g.around(*self.r.reach(), alone=self.r.automatic), list(movers), 0.05)
            q = self.s.step(self.t, self.r, self.state, self.horn, self.light, self.dark).words() if self.s else {}
            out.append(N(**q, x=self.r.pose[0], y=self.r.pose[1]))
        return out

    def drive(self, g, line, s=1.0, movers=()):
        self.r.follower = self.r.pavements = line if isinstance(line, Follower) else Follower([line])
        self.go(FREE, 0.1, g, movers)
        self.go(Wish(1.0, 0.0, True), 2.1, g, movers)
        return self.go(FREE, s, g, movers)

    def test_the_stick_to_one_side_by_hand(self):
        g = ground()
        self.go(FREE, 0.1, g)
        a = self.go(Wish(0.8, -0.5, True), 1.0, g)
        self.assertFalse(any(q.left for q in a[:5]))
        self.assertTrue(a[-1].left and not a[-1].right)
        self.assertFalse(any(q.left or q.right for q in self.go(Wish(0.8, 0.15, True), 4.0, g)[-5:]))
        self.assertTrue(self.go(Wish(0.8, 0.5, True), 1.0, g)[-1].right)
        self.assertFalse(any(q.left or q.right for q in self.go(FREE, 4.0, g)[-5:]))
        self.assertFalse(any(q.left or q.right for q in self.go(Wish(0.0, 1.0), 1.0, g)))      # without the button it drives nowhere

    def test_straight_on_nothing_blinks_and_it_stands_with_the_stop_lamp(self):
        g = ground()
        a = self.drive(g, [(x, 0.0) for x in range(-5, 30)], 4.0)
        self.assertFalse(any(q.left or q.right or q.back for q in a))
        self.assertTrue(a[20].stop)                            # from the hand's 1.5 m/s down to its own 0.8
        self.assertFalse(any(q.stop for q in a[-10:]))
        self.r._stop("asked to stop")
        self.assertTrue(any(q.stop for q in self.go(FREE, 1.0, g)))

    def test_round_a_person_it_says_the_side(self):
        g, who = ground(), [Shape("person", body(5.5, -0.2, 0.0, 0.4, 0.4), 0.0, "a person")]
        a = self.drive(g, [(x, 0.0) for x in range(-5, 30)], 6.0, who)
        far = max(a, key=lambda q: abs(q.y))
        first = next(q for q in a if q.left or q.right)
        self.assertEqual(first.left, far.y > 0)
        self.assertLess(first.x + CHAIR.front, 5.3)

    def test_a_chosen_fork(self):
        g = ground()
        line = Follower([[(float(x), 0.0) for x in range(-5, 7)], [(7.0 + x, 0.0) for x in range(20)], [(7.0 + 0.5 * x, 0.866 * x + 0.3) for x in range(12)]])
        self.drive(g, line, 0.1)
        self.assertEqual(self.state.fork and self.state.fork["ways"], ["left", "straight"])
        self.r.joy.choice = "left"
        a = self.go(FREE, 1.5, g)
        self.assertTrue(a[-1].left and not a[-1].right)

    def test_for_a_person_it_chimes_and_backs_with_lamp_and_beeps(self):
        who = [Shape("person", body(4.45, 0.0, 0.0, 0.4, 0.4), 0.0, "a person")]
        g = ground()
        self.drive(g, [(x, 0.0) for x in range(-5, 30)], 1.55)
        a = self.go(FREE, 8.0, g, who)
        sounds = [(k, q.sound) for k, (p, q) in enumerate(zip(a, a[1:])) if q.sound_seq != p.sound_seq]
        self.assertIn("chime", {n for _, n in sounds})
        self.assertIn("back", {n for _, n in sounds})
        self.assertTrue(any(q.back for q in a))
        self.assertNotIn("horn", {n for _, n in sounds})

    def test_only_a_press_sounds_the_horn(self):
        g = ground()
        seq = self.go(FREE, 1.0, g)[-1].sound_seq
        self.horn = 1
        a = self.go(FREE, 1.0, g)
        self.assertEqual((a[-1].sound_seq, a[0].sound), (seq + 1, "horn"))

    def test_the_light(self):
        g = ground()
        self.assertFalse(self.go(FREE, 0.1, g)[-1].tail)
        self.dark = True
        a = self.go(FREE, 0.1, g)[-1]
        self.assertTrue(a.tail)
        self.light = "off"
        self.assertFalse(self.go(FREE, 0.1, g)[-1].tail)
        self.dark, self.light = False, "on"
        self.assertTrue(self.go(FREE, 0.1, g)[-1].tail)

    def test_a_lost_connection_blinks_on_both_sides(self):
        g = ground()
        self.go(FREE, 0.1, g)
        self.go(Wish(1.0, 0.0, True), 1.0, g)
        a = self.go(Wish(why="no word from the joystick"), 1.0, g)[-1]
        self.assertTrue(a.left and a.right)

    def test_the_chair_moves_the_same_with_them_and_without(self):
        g, who = ground(), [Shape("person", body(5.5, -0.2, 0.0, 0.4, 0.4), 0.0, "a person")]
        line = [(x, 0.0) for x in range(-5, 30)]
        self.drive(g, line, 3.0, who)
        one = self.r.pose
        self.setUp()
        self.s = None
        self.drive(g, line, 3.0, who)
        self.assertEqual(one, self.r.pose)

    def test_a_wrong_parameter_is_said(self):
        with self.assertRaises(ValueError):
            sig.Signals(sig.library(), nonsense=1.0)

    def test_parking_says_the_side_of_its_place(self):
        """Out of its way there, which swings out to the other side first."""
        self.r.joy.mode = "automatic"
        self.r.parking = N(drives=True, goal=(1.0, 1.2, 0.0), tracker=None)
        for goal, turn in ((1.2, sig.LEFT), (0.2, sig.LEFT), (0.1, sig.NONE), (-0.6, sig.RIGHT)):
            self.r.parking.goal = (1.0, goal, 0.0)
            self.t += 1.0
            self.assertEqual(self.s._way(self.t, self.r, N(fork=None)), turn)


if __name__ == "__main__":
    unittest.main()
