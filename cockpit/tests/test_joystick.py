"""Each line of the owner's rule for the stick and its one button."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from joystick import LOOSE, READY, Joystick, hint  # noqa: E402

DT = 0.05


class Rule(unittest.TestCase):
    def setUp(self):
        self.j, self.t, self.said, self.stops = Joystick(), 0.0, [], []
        self.hold(0.1)

    def hold(self, s, button=False, forward=0.0, right=0.0, lost=None):
        for _ in range(max(1, round(s / DT))):
            self.t += DT
            out = self.j.step(self.t, button, forward, right, lost)
            self.said += out.said
            self.stops += [out.stop] if out.stop else []
        return out

    def automatic(self):
        self.hold(READY + 0.2, True, 1.0)
        self.assertEqual(self.hold(0.1).mode, "automatic")

    # button and push
    def test_button_and_push_drives_with_steering_back_too(self):
        self.assertEqual(self.hold(0.1, True, 0.8, 0.3)[:3], ("manual", 0.8, 0.3))
        self.assertEqual(self.hold(0.1, True, -0.6)[:3], ("manual", -0.6, 0.0))
        self.assertEqual(self.hold(0.1, True, 0.0, 1.0)[:3], ("manual", 0.0, 1.0))

    def test_button_first_then_stick_and_stick_first_then_button(self):
        self.hold(0.5, True)
        self.assertEqual(self.hold(0.1, True, 0.5).mode, "manual")
        self.setUp()
        self.hold(0.5, False, 0.5)
        self.assertEqual(self.hold(0.1, True, 0.5).mode, "manual")

    # ready after 2 s
    def test_ready_fills_in_two_seconds(self):
        self.assertAlmostEqual(self.hold(1.05, True, 1.0).ready, 0.5, delta=0.03)
        self.assertLess(self.hold(0.9, True, 1.0).ready, 1.0)
        self.assertEqual(self.hold(0.15, True, 1.0).ready, 1.0)
        self.assertEqual([s[1] for s in self.said].count("automatic is ready"), 1)

    def test_ready_and_both_let_go_is_automatic(self):
        self.automatic()
        self.assertEqual(self.hold(20.0).mode, "automatic")
        self.assertEqual(self.stops, [])

    def test_let_go_before_ready_stops(self):
        for first in ((True, 0.0), (False, 1.0), (False, 0.0)):        # the stick first, the button first, both
            self.setUp()
            self.hold(READY - 0.2, True, 1.0)
            self.assertEqual(self.hold(0.05, *first).mode, "standing")
            self.hold(0.1, *first)
            self.assertEqual(self.hold(3.0).mode, "standing")

    def test_sloppy_release_in_both_orders(self):
        for first in ((True, 0.0), (False, 1.0), (False, 0.15), (True, 0.15)):
            for late in (0.05, 0.2, LOOSE - 0.05):
                self.setUp()
                self.hold(READY + 0.1, True, 1.0)
                out = self.hold(late, *first)
                self.assertEqual(out[:3], ("manual", 1.0, 0.0), "it rolls on meanwhile")
                self.assertEqual(self.hold(0.05).mode, "automatic", (first, late))
                self.assertEqual(self.stops, [])

    def test_too_sloppy_stops_and_the_late_one_starts_nothing(self):
        for first in ((True, 0.0), (False, 1.0)):
            self.setUp()
            self.hold(READY + 0.1, True, 1.0)
            self.assertEqual(self.hold(LOOSE + 0.1, *first).mode, "standing")
            self.assertEqual(self.hold(5.0).mode, "standing")
            self.assertEqual(len(self.stops), 1)

    def test_a_gap_while_ready_taken_up_again_goes_on(self):
        self.hold(READY + 0.1, True, 1.0)
        self.hold(0.15, True, 0.0)
        out = self.hold(0.1, True, 1.0)
        self.assertEqual((out.mode, out.ready), ("manual", 1.0))

    # the button alone
    def test_button_alone_stops_automatic_on_the_press(self):
        self.automatic()
        self.assertEqual(self.hold(0.05, True).mode, "standing")
        self.assertEqual(self.stops, ["the button alone"])
        self.hold(1.0, True)
        self.assertEqual(self.hold(3.0).mode, "standing")              # and letting it go starts nothing

    def test_the_same_press_then_pushed_is_the_override_with_its_own_two_seconds(self):
        self.automatic()
        self.hold(1.0, True)
        out = self.hold(1.0, True, 1.0)
        self.assertEqual(out.mode, "manual")
        self.assertLess(out.ready, 0.6)
        self.assertEqual(self.hold(0.2).mode, "standing")

    def test_a_press_with_the_stick_pushed_overrides_automatic(self):
        self.automatic()
        self.hold(0.2, False, 0.0, 1.0)
        self.assertEqual(self.hold(0.1, True, 0.0, 1.0)[:3], ("manual", 0.0, 1.0))

    def test_a_new_press_during_the_sloppy_release_is_a_stop(self):
        self.hold(READY + 0.1, True, 1.0)
        self.hold(0.1, False, 1.0)
        self.assertEqual(self.hold(0.05, True).mode, "standing")
        self.assertEqual(self.hold(1.0).mode, "standing")

    # the stick alone
    def test_stick_alone_moves_nothing_and_is_said_once_a_push(self):
        self.assertEqual(self.hold(5.0, False, 1.0, 0.5).mode, "standing")
        self.assertEqual(len(self.said), 1)
        self.hold(0.1)
        self.hold(1.0, False, -1.0)
        self.assertEqual(len(self.said), 2)

    def test_notch_chooses_and_changes_nothing_else(self):
        self.automatic()
        self.assertEqual(self.hold(0.3, False, 0.0, -1.0)[:6][0:1] + (self.j.choice,), ("automatic", "left"))
        self.hold(0.2)
        self.assertEqual(self.hold(0.3, False, 0.0, 1.0).choice, "right")
        self.hold(0.2)
        self.assertEqual(self.hold(1.0, False, 1.0, 0.0).choice, "right")      # a forward push is no notch
        self.assertEqual(self.hold(1.0, False, -1.0, 0.0).mode, "automatic")
        self.j.taken()
        self.assertIsNone(self.hold(0.1).choice)

    def notch(self, forward, right=0.0, s=0.3):
        out = self.hold(s, False, forward, right)
        self.hold(0.1)
        return out

    def test_forward_is_faster_and_back_slower_one_step_a_push(self):
        self.automatic()
        self.assertEqual(self.hold(0.1).pace, 0.8)
        self.assertEqual(self.notch(1.0).pace, 1.0)
        self.assertEqual(self.notch(-1.0).pace, 0.8)
        self.assertEqual(self.notch(-1.0, s=5.0).pace, 0.6)            # held: still one step
        self.assertEqual([s[1] for s in self.said if "m/s" in s[1]], ["faster: 1.0 m/s", "slower: 0.8 m/s", "slower: 0.6 m/s"])

    def test_a_new_notch_only_after_the_middle(self):
        self.automatic()
        self.hold(0.2, False, 1.0)
        self.hold(0.2, False, 0.3)                                     # not the middle yet
        self.assertEqual(self.hold(0.2, False, 1.0).pace, 1.0)
        self.assertEqual(self.notch(0.4).pace, 1.0)                    # not half way
        self.assertEqual(self.notch(0.6).pace, 1.2)

    def test_both_ends_of_the_range_and_back_never_stops(self):
        self.automatic()
        for _ in range(9):
            out = self.notch(1.0)
        self.assertEqual(out.pace, 1.5)
        for _ in range(9):
            out = self.notch(-1.0)
        self.assertEqual((out.pace, out.mode), (0.4, "automatic"))
        self.assertIn("range", self.said[-1][2])
        self.assertEqual(self.stops, [])

    def test_a_diagonal_push_is_one_notch_of_the_larger(self):
        self.automatic()
        out = self.notch(0.8, 0.6)
        self.assertEqual((out.pace, out.choice), (1.0, None))
        out = self.notch(0.6, -0.8)
        self.assertEqual((out.pace, out.choice), (1.0, "left"))
        self.hold(0.2, False, 0.9, 0.1)
        out = self.hold(0.2, False, 0.1, 0.9)                          # turned round without the middle: nothing more
        self.assertEqual((out.pace, out.choice), (1.2, "left"))

    def test_no_pace_while_standing_and_a_fresh_one_at_each_start(self):
        self.notch(1.0)
        self.automatic()
        self.assertEqual(self.hold(0.1).pace, 0.8)
        self.notch(1.0)
        self.hold(0.1, True)
        self.hold(0.1)
        self.notch(1.0)
        self.automatic()
        self.assertEqual(self.hold(0.1).pace, 0.8)

    # back
    def test_back_never_becomes_automatic(self):
        self.hold(5.0, True, -1.0)
        self.assertEqual(self.hold(1.0).mode, "standing")
        self.hold(READY + 0.2, True, 1.0)
        self.assertEqual(self.hold(0.05, True, -1.0).ready, 0.0)       # ready, then pulled
        self.assertEqual(self.hold(1.0).mode, "standing")

    # no word from the person
    def test_a_lost_link_stops_every_state_and_wants_a_new_push(self):
        for auto in (True, False):
            self.setUp()
            self.automatic() if auto else self.hold(1.0, True, 1.0)
            self.assertEqual(self.hold(0.05, lost="no word").mode, "standing")
            self.assertEqual(self.stops, ["no word"])
            self.assertEqual(self.hold(3.0, True, 1.0).mode, "standing")       # still held when the link is back
            self.hold(0.1)
            self.assertEqual(self.hold(0.1, True, 1.0).mode, "manual")

    def test_lost_while_ready_never_becomes_automatic(self):
        self.hold(READY + 0.2, True, 1.0)
        self.hold(0.05, lost="no word")
        self.assertEqual(self.hold(1.0).mode, "standing")

    # a guard
    def test_a_guards_stop_ends_automatic_and_button_and_push_start_again(self):
        self.automatic()
        self.j.stopped()
        self.assertEqual(self.hold(5.0).mode, "standing")
        self.assertEqual(self.hold(0.1, True, 1.0).mode, "manual")
        self.j.stopped()
        self.assertEqual(self.hold(3.0, True, 1.0).mode, "standing")
        self.hold(0.1, True)                                           # the stick back in the middle is enough
        self.assertEqual(self.hold(0.1, True, 1.0).mode, "manual")

    def test_held_from_before_the_start_is_no_push(self):
        self.assertEqual([Joystick().step(1.0, True, 1.0, 0.0).mode], ["standing"])

    def test_there_is_always_a_next_step(self):
        for h in ((0.1, False), (0.1, True, 1.0), (READY, True, 1.0), (0.1, False)):
            self.assertTrue(hint(self.hold(*h)))


if __name__ == "__main__":
    unittest.main()
