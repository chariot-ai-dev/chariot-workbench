import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from follow import Follower  # noqa: E402


def row(x0, y0, x1, y1):
    n = round(math.dist((x0, y0), (x1, y1)))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


# along x to 20; round to the right from (24, -4) down; straight on over a driveway from 29 on, or over a street from 34 on
CORNER = [row(0, 0, 20, 0), row(24, -30, 24, -4), row(29, 0, 60, 0)]
STREET = CORNER[:2] + [row(34, 0, 60, 0)]


def go(f, x, y, metres, choice=None):
    taken = False
    for _ in range(round(metres / 0.2)):
        line, fork, t, why = f.line(x, y, None if taken else choice)
        taken = taken or t
        at = next((p for p in line[1:] if math.dist(p, (x, y)) > 0.5), line[-1])
        d = math.dist(at, (x, y)) or 1.0
        x, y = x + 0.2 * (at[0] - x) / d, y + 0.2 * (at[1] - y) / d
    return x, y, taken, why


class Follow(unittest.TestCase):
    def test_straight_on_unless_chosen(self):
        for choice, end in ((None, (40, 0)), ("right", (24, -18)), ("left", (40, 0))):     # there is no way to the left: straight on
            f = Follower(CORNER)
            self.assertIsNone(f.begin(2, 0.3, 0.1))
            x, y, taken, _ = go(f, 2, 0.3, 38, choice)
            self.assertLess(math.dist((x, y), end), 3.0, (choice, x, y))
            self.assertTrue(taken)

    def test_no_street_is_crossed_where_the_pavement_goes_round_the_corner(self):
        f = Follower(STREET)
        self.assertIsNone(f.begin(2, 0.3, 0.1))
        x, y, _, _ = go(f, 2, 0.3, 38)
        self.assertLess(math.dist((x, y), (24, -18)), 3.0)

    def test_the_line_begins_behind_the_chair(self):
        f = Follower(CORNER)
        self.assertIsNone(f.begin(2, 0.3, 0.1))
        self.assertLessEqual(f.line(6.6, 0.0)[0][0][0], 6.6)
        self.assertLessEqual(f.line(4.2, 0.0)[0][0][0], 4.2)   # also when it has backed up

    def test_the_fork_is_said_before(self):
        f = Follower(CORNER)
        f.begin(15, 0, 0.0)
        fork = f.line(15, 0)[1]
        self.assertEqual(fork["ways"], ["right", "straight"])
        self.assertAlmostEqual(fork["in"], 5.0, delta=0.6)

    def test_either_direction_of_a_strip(self):
        f = Follower(CORNER)
        self.assertIsNone(f.begin(10, 0, math.pi))
        line, _, _, why = f.line(10, 0)
        self.assertLess(line[-1][0], 4.0)
        self.assertIn("ends", f.line(2, 0)[3])

    def test_a_corner_without_another_way_is_no_fork(self):
        f = Follower(CORNER[:2])
        f.begin(15, 0, 0.0)
        self.assertIsNone(f.line(15, 0)[1])
        self.assertLess(math.dist(go(f, 15, 0, 25)[:2], (24, -18)), 3.0)

    def test_no_pavement_near_or_across_it(self):
        f = Follower(CORNER)
        self.assertIsNotNone(f.begin(10, 5, 0.0))
        self.assertIsNotNone(f.begin(10, 0, math.pi / 2))

    def test_between_two_pieces_it_begins_on_the_way_from_the_one_to_the_other(self):
        f = Follower([[(float(x), 0.0) for x in range(-10, 1)], [(float(x), 0.0) for x in range(8, 20)]])
        self.assertIsNone(f.begin(4.0, 0.3, 0.0))
        self.assertGreater(f.line(4.0, 0.3)[0][-1][0], 10.0)

    def test_the_edge_of_a_road_is_not_led_over_a_crossing(self):
        f = Follower([[(float(x), 0.0) for x in range(-10, 1)], [(float(x), 0.0) for x in range(8, 20)]], 4.0, 2.5, "the road's edge ends")
        self.assertIsNone(f.begin(-6.0, 2.6, 0.0))             # from the middle of the lane
        line, _, _, why = f.line(-6.0, 2.6)
        self.assertEqual((line[-1], why), ((0.0, 0.0), "the road's edge ends"))

    def test_on_a_road_it_goes_with_the_cars_also_from_the_other_side(self):
        f = Follower([[(float(x), 0.0) for x in range(0, 20)], [(float(x), 5.0) for x in range(20, 0, -1)]], 5.0, 2.5, "", 9.0)
        self.assertIsNone(f.begin(10.0, 3.5, 0.0))             # nearer to the edge of those who come
        self.assertEqual(f.line(10.0, 3.5)[0][-1][1], 0.0)


if __name__ == "__main__":
    unittest.main()
