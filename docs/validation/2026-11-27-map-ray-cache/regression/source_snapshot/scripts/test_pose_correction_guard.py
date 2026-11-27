"""Safety boundary checks for the isolated pose-correction prototype."""
from pathlib import Path
import sys
import unittest
import math
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.pose_pipeline import PosePipeline
from integration.footprint_search import known_footprint
from localisation import GridMap

class CorrectionTests(unittest.TestCase):
    def setUp(self):
        data = np.zeros((30, 30))
        data[:, :10] = -1
        data[[0, -1], :] = 1
        data[:, -1] = 1
        self.p = object.__new__(PosePipeline)
        self.p.navigation_map = GridMap(data, .1, (-1.5, -1.5))
        self.p.pose = np.array([0., 0., 0.])
        self.p.correction_hold_since = None
        self.p.correction_hold_distance = 0.
        self.p.correction_holds = 0
        self.p.correction_status = ''
        self.bad = np.array([-.3, 0., 0.])
        self.assertFalse(known_footprint(self.p.navigation_map, self.bad[:2], 0.))

    def test_unknown_body_correction_preserves_only_known_free_encoder_motion(self):
        got = self.p.constrain_correction(self.bad, np.zeros(3), np.array([.02, 0., 0.]), 10.)
        np.testing.assert_allclose(got, [.02, 0., 0.])
        self.assertTrue(known_footprint(self.p.navigation_map, got[:2], got[2]))

    def test_time_limit_restores_original_estimate_for_existing_stop_checks(self):
        self.p.constrain_correction(self.bad, np.zeros(3), np.zeros(3), 10.)
        np.testing.assert_array_equal(self.p.constrain_correction(self.bad, np.zeros(3), np.zeros(3), 13.01), self.bad)

    def test_distance_limit_restores_original_estimate(self):
        self.p.correction_hold_since = 10.
        self.p.correction_hold_distance = .29
        np.testing.assert_array_equal(self.p.constrain_correction(self.bad, np.zeros(3), np.array([.02, 0., 0.]), 11.), self.bad)

    def test_valid_measurement_resumes_without_a_stale_hold(self):
        self.p.correction_hold_since = 1.
        self.p.correction_hold_distance = .2
        good = np.array([.1, 0., 0.])
        np.testing.assert_array_equal(self.p.constrain_correction(good, np.zeros(3), np.zeros(3), 15.), good)
        self.assertIsNone(self.p.correction_hold_since)

    def test_encoder_continuation_cannot_enter_unknown_space(self):
        np.testing.assert_array_equal(self.p.constrain_correction(self.bad, np.zeros(3), self.bad, 10.), self.bad)
        self.assertEqual(self.p.correction_holds, 0)

    def test_encoder_steps_are_composed_in_the_reported_map_frame(self):
        self.p.pose = np.array([0., 0., math.pi/2])
        got = self.p.constrain_correction(self.bad, np.zeros(3), np.array([.02,0.,0.]), 10.)
        np.testing.assert_allclose(got, [0., .02, math.pi/2], atol=1e-12)

    def test_pending_encoder_steps_are_not_counted_twice(self):
        previous = np.zeros(3)
        for i in range(1,4):
            current = np.array([i*.02,0.,0.])
            self.p.pose = self.p.constrain_correction(self.bad, previous, current, 10.+i*.1)
            previous = current
        np.testing.assert_allclose(self.p.pose, [.06,0.,0.], atol=1e-12)

if __name__ == '__main__':
    unittest.main(verbosity=2)
