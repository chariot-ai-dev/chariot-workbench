"""The inside of a thing is one box; its border, and every free place the chair could be at, stay as they were seen."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ground import _blocks, _solid  # noqa: E402


class Solid(unittest.TestCase):
    def test_a_ragged_bush_is_few_boxes_and_its_border_stays(self):
        rng = np.random.default_rng(3)
        what = np.zeros((60, 60), int)
        what[:, 30:] = rng.choice([9, 255, 0], (30 * 2, 30), p=[0.6, 0.32, 0.08])
        new = _solid(what)
        self.assertTrue((new[:, :32] == what[:, :32]).all())
        self.assertFalse(((what > 0) & (new == 0)).any())      # nothing that stood there is gone
        self.assertTrue((new[4:-4, 36:-4] > 0).all())
        self.assertLess(len(_blocks(new)), 0.5 * len(_blocks(what)))

    def test_a_free_place_inside_stays_free(self):
        what = np.full((40, 40), 9)
        what[15:25, 15:25] = 0
        self.assertTrue((_solid(what) == what)[13:27, 13:27].all())
        self.assertTrue((_solid(what)[15:25, 15:25] == 0).all())


if __name__ == "__main__":
    unittest.main()
