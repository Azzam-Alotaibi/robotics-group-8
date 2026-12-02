"""A scan that cannot tell where along a corridor the robot is must not move it there."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'scripts'))
from test_localisation_corridor import ANGLES, BOTTOM, RES, TOP, corridor, scan, spread_along_corridor


def mean_xy(f):
    spatial = f.belief.sum(axis=2)
    return (float(np.dot(spatial.sum(axis=0), f.x[0, :, 0])),
            float(np.dot(spatial.sum(axis=1), f.y[:, 0, 0])))


class CorridorHoldTests(unittest.TestCase):
    # The thicker wall on the left half pulls a plain correction west.
    Y = (BOTTOM + 5) * RES + 0.1
    RANGES = scan(Y, (TOP + 1) * RES + 0.1, (BOTTOM + 1) * RES)

    def correct(self, **settings):
        # A weak pull that slides the belief but leaves its spread as it was,
        # as one scan did in the logged factory corridor.
        f = spread_along_corridor(corridor(), 5.0, self.Y, evidence_weight=0.02, **settings)
        before = mean_xy(f)
        f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        return before, mean_xy(f)

    def test_plain_correction_slides_along_the_corridor(self):
        before, after = self.correct()
        self.assertGreater(abs(after[0] - before[0]), 0.5)

    def test_held_correction_stays_put_along_the_corridor(self):
        before, after = self.correct(hold_weak_axis_m=0.3)
        self.assertLess(abs(after[0] - before[0]), 0.02)

    def test_held_correction_still_fixes_the_lane(self):
        # Half the belief sits two rows off the true lane.
        f = spread_along_corridor(corridor(), 5.0, self.Y, evidence_weight=0.02, hold_weak_axis_m=0.3)
        two = f.belief + np.roll(f.belief, 2, axis=0)
        f.belief = two / two.sum()
        x0 = mean_xy(f)[0]
        for _ in range(10):
            f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        x, y = mean_xy(f)
        self.assertAlmostEqual(y, self.Y, delta=0.02)
        self.assertAlmostEqual(x, x0, delta=0.02)

    def test_a_scan_that_clearly_narrows_the_spread_is_kept(self):
        # At full weight the thicker wall pins the position along the
        # corridor, so this is real evidence and must still be used.
        grid = corridor()
        plain = spread_along_corridor(grid, 5.0, self.Y)
        held = spread_along_corridor(grid, 5.0, self.Y, hold_weak_axis_m=0.3)
        plain.correct(self.RANGES, ANGLES, 0.05, 8.0)
        held.correct(self.RANGES, ANGLES, 0.05, 8.0)
        np.testing.assert_allclose(plain.belief, held.belief)

    def test_narrow_belief_is_left_alone(self):
        grid = corridor()
        plain = spread_along_corridor(grid, 5.0, self.Y)
        held = spread_along_corridor(grid, 5.0, self.Y, hold_weak_axis_m=5.0)
        plain.correct(self.RANGES, ANGLES, 0.05, 8.0)
        held.correct(self.RANGES, ANGLES, 0.05, 8.0)
        np.testing.assert_allclose(plain.belief, held.belief)

    def test_held_spread_is_kept_under_the_cap(self):
        f = spread_along_corridor(corridor(), 5.0, self.Y, evidence_weight=0.02,
                                  hold_weak_axis_m=0.3, hold_spread_cap_m=1.0)
        x0 = mean_xy(f)[0]
        f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        _, cov = f._moments(f.belief)
        # A flat spread is not Gaussian, so one step lands near, not on, the cap.
        self.assertLess(cov[0, 0] ** .5, 1.15)
        self.assertAlmostEqual(mean_xy(f)[0], x0, delta=0.02)

    def test_negative_threshold_is_rejected(self):
        with self.assertRaises(ValueError):
            spread_along_corridor(corridor(), 5.0, self.Y, hold_weak_axis_m=-1.0)
        with self.assertRaises(ValueError):
            spread_along_corridor(corridor(), 5.0, self.Y, hold_spread_cap_m=-1.0)


if __name__ == '__main__':
    unittest.main()
