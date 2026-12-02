"""Run with: python scripts/test_localisation.py (no Webots required)."""

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from localisation import GridMap, GridMarkov, relative_motion, wrap_angle
from localisation.demo import make_map, synthetic_scan


class LocalisationTests(unittest.TestCase):
    def test_unexpected_near_returns_preserve_tracking_until_static_walls_return(self):
        f=GridMarkov(make_map(),beam_skip=True,max_beams=24)
        pose=(2.5,1.1,0.);f.initialise(pose,.03,.03)
        angles=np.linspace(-2.,2.,100);before=f.belief.copy()
        for _ in range(5):f.correct([.4]*100,angles,.06,8.)
        self.assertEqual(f.last_update['status'],'sensor_mismatch')
        np.testing.assert_array_equal(f.belief,before)
        f.correct(synthetic_scan(pose,angles),angles,.06,8.)
        self.assertEqual(f.last_update['status'],'corrected')
        self.assertGreater(f.last_update['used_beams'],6)
        self.assertAlmostEqual(f.belief.sum(),1.)

    def test_moving_with_most_beams_disagreeing_uses_all_beams(self):
        f=GridMarkov(make_map(),beam_skip=True,max_beams=24)
        pose=(2.5,1.1,0.);f.initialise(pose,.03,.03)
        angles=np.linspace(-2.,2.,100)
        f.predict(.3,0,0)
        f.predict(-.3,0,0)
        f.correct([.4]*100,angles,.06,8.)
        self.assertEqual(f.last_update['status'],'corrected')
        self.assertEqual(f.mismatch_travel,0.)

    def setUp(self):
        self.grid = make_map()

    def test_map_roundtrip_and_validation(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "map.json"
            self.grid.save(path)
            loaded = GridMap.load(path)
            np.testing.assert_array_equal(loaded.data, self.grid.data)
            value = json.loads(path.read_text())
            value["row_order"] = "top_to_bottom"
            path.write_text(json.dumps(value))
            with self.assertRaises(ValueError):
                GridMap.load(path)
        with self.assertRaises(ValueError):
            GridMap([[0, float("nan")], [0, 1]], 0.2)

    def test_relative_motion_respects_frame_and_angle_wrap(self):
        motion = relative_motion((4, 7, math.pi / 2), (4, 8, math.pi / 2))
        np.testing.assert_allclose(motion, (1, 0, 0), atol=1e-12)
        delta = relative_motion((0, 0, math.pi - .01), (0, 0, -math.pi + .01))
        self.assertAlmostEqual(delta[2], .02)

    def test_prediction_mass_direction_and_heading_wrap(self):
        f = GridMarkov(self.grid, translation_noise=0, rotation_noise=0)
        f.initialise((1.1, 1.1, math.pi / 2), .01, .01)
        f.predict(.4, 0, 0)
        pose = f.estimate()
        self.assertAlmostEqual(pose["x_m"], 1.1)
        self.assertAlmostEqual(pose["y_m"], 1.5)
        f.predict(0, 0, math.pi)
        self.assertAlmostEqual(float(wrap_angle(f.estimate()["theta_rad"] + math.pi / 2)), 0)
        self.assertAlmostEqual(f.belief.sum(), 1)
        self.assertEqual(float(f.belief[~f.valid].sum()), 0)

    def test_translation_does_not_wrap_across_map_edge(self):
        f = GridMarkov(self.grid, translation_noise=0, rotation_noise=0)
        f.belief[:] = 0
        f.belief[6, 30, 18] = 1
        with self.assertRaises(RuntimeError):
            f.predict(20, 0, 0)

    def test_missing_and_max_range_measurements_do_not_change_belief(self):
        f = GridMarkov(self.grid)
        before = f.belief.copy()
        f.correct([None, float("nan"), float("inf"), 8.0, -1], [0] * 5, .06, 8.0)
        np.testing.assert_array_equal(f.belief, before)
        self.assertEqual(f.last_update["used_beams"], 0)
        with self.assertRaises(ValueError):
            f.correct([1], [0, 1], .06, 8)

    def test_unknown_cells_are_not_robot_hypotheses(self):
        cells = self.grid.data.copy()
        cells[5:8, 5:8] = -1
        f = GridMarkov(GridMap(cells, .2, (-.2, -.2)))
        self.assertEqual(float(f.belief[5:8, 5:8].sum()), 0)
        with self.assertRaises(ValueError):
            f.initialise((1.1, 1.1, 0))

    def test_lidar_recovers_offset_initial_pose(self):
        f = GridMarkov(self.grid, max_beams=40, sensor_sigma_m=.15,beam_skip=True)
        truth = (2.5, 1.1, math.radians(20))
        f.initialise((2.9, 1.5, math.radians(40)), .6, .5)
        angles = np.linspace(-2.0, 2.0, 100)
        scan = synthetic_scan(truth, angles)
        f.correct(scan, angles, .06, 8)
        estimate = f.estimate()
        self.assertLess(math.hypot(estimate["x_m"] - truth[0], estimate["y_m"] - truth[1]), .3)
        self.assertLess(abs(float(wrap_angle(estimate["theta_rad"] - truth[2]))), math.radians(15))
        self.assertAlmostEqual(f.belief.sum(), 1)

    def test_sensor_mount_offset(self):
        f = GridMarkov(self.grid, max_beams=40, sensor_sigma_m=.15)
        truth = (2.5, 1.1, 0)
        f.initialise(truth, .5, .4)
        angles = np.linspace(-2, 2, 100)
        scan = synthetic_scan((3.0, 1.1, .2), angles)
        f.correct(scan, angles, .06, 8, (.5, 0, .2))
        e = f.estimate()
        self.assertLess(math.hypot(e["x_m"] - truth[0], e["y_m"] - truth[1]), .3)

    def test_state_limit(self):
        with self.assertRaises(ValueError):
            GridMarkov(self.grid, max_states=10)


if __name__ == "__main__":
    unittest.main(verbosity=2)
