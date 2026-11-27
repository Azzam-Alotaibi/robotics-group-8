"""Analytical checks for belief spread and shared-controller logging."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from localisation import GridMap, GridMarkov
from integration.window_filter import WindowMarkov
from integration.pose_pipeline import PosePipeline


def grid():
    cells = np.zeros((50, 50))
    cells[[0, -1], :] = 1
    cells[:, [0, -1]] = 1
    return GridMap(cells, .2)


class UncertaintyTests(unittest.TestCase):
    def setUp(self):
        self.filter = GridMarkov(grid())
        self.filter.belief.fill(0)

    def test_single_hypothesis_preserves_pose_and_belief(self):
        f = self.filter
        f.belief[10, 12, 18] = 1
        before = f.belief.copy()
        e = f.estimate()
        self.assertAlmostEqual(e['x_m'], 2.5)
        self.assertAlmostEqual(e['y_m'], 2.1)
        self.assertEqual(e['theta_rad'], 0)
        self.assertEqual(e['uncertainty']['position_std_m'], 0)
        self.assertEqual(e['uncertainty']['heading_circular_std_rad'], 0)
        np.testing.assert_array_equal(f.belief, before)

    def test_separated_position_modes_have_expected_spread(self):
        f = self.filter
        f.belief[10, 10, 18] = .5
        f.belief[10, 20, 18] = .5
        u = f.uncertainty()
        self.assertAlmostEqual(u['position_std_m'], 1)
        self.assertAlmostEqual(u['position_major_std_m'], 1)
        np.testing.assert_allclose(u['position_covariance_m2'], [[1, 0], [0, 0]], atol=1e-12)
        self.assertAlmostEqual(f.estimate()['x_m'], 2.1)  # MAP, never the between-mode mean

    def test_correlated_xy_modes_preserve_covariance(self):
        f = self.filter
        f.belief[10, 10, 18] = .5
        f.belief[20, 20, 18] = .5
        u = f.uncertainty()
        np.testing.assert_allclose(u['position_covariance_m2'], [[1, 1], [1, 1]])
        self.assertAlmostEqual(u['position_major_std_m'], math.sqrt(2))

    def test_heading_wrap_is_narrow(self):
        f = self.filter
        f.belief[10, 10, 0] = .5
        f.belief[10, 10, -1] = .5
        u = f.uncertainty()
        self.assertAlmostEqual(u['heading_resultant'], math.cos(f.bin_width / 2))
        self.assertLess(u['heading_circular_std_rad'], math.radians(6))

    def test_uniform_and_opposite_headings_are_ambiguous_and_json_safe(self):
        f = self.filter
        for indices in (list(range(36)), [0, 18]):
            f.belief.fill(0)
            f.belief[10, 10, indices] = 1 / len(indices)
            u = f.uncertainty()
            self.assertIsNone(u['heading_circular_std_rad'])
            self.assertLessEqual(u['heading_resultant'], 1e-12)
            json.dumps(f.estimate(), allow_nan=False)

    def test_window_recentre_keeps_spread(self):
        w = WindowMarkov(grid(), window_m=4)
        w.initialise((5.1, 5.1, 0), position_sigma_m=.1)
        w.local.belief.fill(0)
        w.local.belief[5, 5, 18] = .5
        w.local.belief[5, 6, 18] = .5
        before = w.estimate()
        w._recenter()
        after = w.estimate()
        self.assertGreater(w.recentres, 0)
        for key in ('x_m', 'y_m', 'theta_rad'):
            self.assertAlmostEqual(before[key], after[key])
        np.testing.assert_allclose(before['uncertainty']['position_covariance_m2'],
                                   after['uncertainty']['position_covariance_m2'], atol=1e-12)

    def test_pipeline_exposes_uncertainty_for_full_and_window_filter(self):
        sample = next((ROOT / 'data/samples').glob('*.jsonl'))
        metadata = json.loads(sample.read_text().splitlines()[0])
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            grid().save(folder / 'map.json')
            (folder / 'handoff.json').write_text(json.dumps({
                'pose': [5.1, 5.1, 0],
                'initial_uncertainty': {'position_sigma_m': .1, 'heading_sigma_rad': .2}}))
            for config in ({}, {'tracking_window_m': 4}):
                p = PosePipeline(metadata, config)
                p.resume(folder)
                report = p.describe()
                self.assertGreater(report['localisation_uncertainty']['position_std_m'], 0)
                self.assertGreater(report['localisation_uncertainty']['heading_circular_std_rad'], 0)
                json.dumps(report, allow_nan=False)


if __name__ == '__main__':
    unittest.main(verbosity=2)
