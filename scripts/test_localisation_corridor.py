"""Likelihood options that keep the grid filter from sliding along a corridor."""
import json
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.localisation_guard import LocalisationGuard
from localisation import GridMap, GridMarkov

RES = 0.2
BOTTOM, TOP = 3, 12            # wall rows; the corridor is the free rows between them
ANGLES = np.radians(np.r_[np.arange(50, 131, 10), np.arange(-130, -49, 10)])


def corridor(thick_until=20, width=60):
    """East-west corridor. Left of `thick_until` the cell behind the top wall is known too."""
    data = np.full((16, width), -1.0)
    data[BOTTOM + 1:TOP, :] = 0.0
    data[[BOTTOM, TOP], :] = 1.0
    data[TOP + 1, :thick_until] = 1.0
    return GridMap(data.tolist(), RES)


def scan(y, top_wall_y, bottom_wall_y):
    """Ranges to two infinite walls from a robot facing east at height y."""
    return np.array([(top_wall_y - y) / math.sin(a) if a > 0 else (bottom_wall_y - y) / math.sin(a)
                     for a in ANGLES])


def spread_along_corridor(grid, centre_x, y, **settings):
    """Belief that knows its lane and heading but not where along the corridor it is."""
    f = GridMarkov(grid, max_beams=len(ANGLES), **settings)
    row = int(y / RES)
    f.belief[:] = 0
    lo, hi = int(centre_x / RES) - 20, int(centre_x / RES) + 21
    f.belief[row, lo:hi, 18] = 1.0     # heading bin 18 is 0 rad
    f.belief /= f.belief.sum()
    return f


class WallDepthTests(unittest.TestCase):
    # The real top wall is 0.1 m further out than its mapped cell, as it is with
    # a small lateral map error. Its returns land in the unknown cell behind it.
    Y = (BOTTOM + 5) * RES + 0.1
    RANGES = scan(Y, (TOP + 1) * RES + 0.1, (BOTTOM + 1) * RES)

    def mass_left_of(self, f, x):
        return float(f.belief[:, :int(x / RES), :].sum())

    def test_without_it_the_estimate_is_drawn_to_where_both_sides_are_known(self):
        f = spread_along_corridor(corridor(), 6.0, self.Y)
        f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        self.assertGreater(self.mass_left_of(f, 4.0), 0.9)
        self.assertLess(f.estimate()['x_m'], 4.0)

    def test_returns_just_behind_a_mapped_wall_count_as_that_wall(self):
        plain = spread_along_corridor(corridor(), 6.0, self.Y)
        deep = spread_along_corridor(corridor(), 6.0, self.Y, surface_depth_m=0.3)
        row, thick, thin = int(self.Y / RES), 15, 35
        for f in (plain, deep):
            f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        pull = lambda f: math.log(f.belief[row, thick, 18] / f.belief[row, thin, 18])
        # Nine beams reach the top wall. Unexplained, each costs about 3 log
        # units; explained at 0.2 m from the mapped cell, about half a unit.
        self.assertGreater(pull(plain), 25)
        self.assertLess(pull(deep), 5)

    def test_both_options_together_keep_the_belief_spread_along_the_corridor(self):
        # Either one alone still leaves most of the mass in the thick-wall part,
        # which is what the factory replay showed as well.
        prior = self.mass_left_of(spread_along_corridor(corridor(), 6.0, self.Y), 4.0)
        results = {}
        for name, settings in (('depth', {'surface_depth_m': 0.3}), ('weight', {'evidence_weight': 0.1}),
                               ('both', {'surface_depth_m': 0.3, 'evidence_weight': 0.1})):
            f = spread_along_corridor(corridor(), 6.0, self.Y, **settings)
            f.correct(self.RANGES, ANGLES, 0.05, 8.0)
            results[name] = self.mass_left_of(f, 4.0)
        self.assertGreater(results['depth'], 0.8)
        self.assertGreater(results['weight'], 0.8)
        self.assertLess(results['both'], prior + 0.15)

    def test_returns_deep_in_unknown_space_still_do_not_count(self):
        f = spread_along_corridor(corridor(), 6.0, self.Y, surface_depth_m=0.3)
        far = scan(self.Y, (TOP + 4) * RES, (BOTTOM + 1) * RES)
        plain = spread_along_corridor(corridor(), 6.0, self.Y)
        f.correct(far, ANGLES, 0.05, 8.0)
        plain.correct(far, ANGLES, 0.05, 8.0)
        np.testing.assert_allclose(f.belief, plain.belief)


class EvidenceWeightTests(unittest.TestCase):
    def test_weight_scales_the_log_likelihood(self):
        y = WallDepthTests.Y
        ranges = WallDepthTests.RANGES
        full = spread_along_corridor(corridor(), 6.0, y)
        tenth = spread_along_corridor(corridor(), 6.0, y, evidence_weight=0.1)
        full.correct(ranges, ANGLES, 0.05, 8.0)
        tenth.correct(ranges, ANGLES, 0.05, 8.0)
        row, a, b = int(y / RES), 15, 35     # one cell in the thick-wall part, one outside it
        ratio = lambda f: math.log(f.belief[row, a, 18] / f.belief[row, b, 18])
        self.assertGreater(ratio(full), 5)
        self.assertAlmostEqual(ratio(tenth), 0.1 * ratio(full), places=6)

    def test_defaults_leave_the_filter_unchanged(self):
        f = GridMarkov(corridor())
        self.assertIsNone(f.near_surface)
        self.assertEqual((f.evidence_weight, f.local_mean), (1.0, 0.0))


class LocalMeanTests(unittest.TestCase):
    def belief_at(self, cells, **settings):
        f = GridMarkov(corridor(), **settings)
        f.belief[:] = 0
        for (row, col, heading_bin), mass in cells.items():
            f.belief[row, col, heading_bin] = mass
        return f

    def test_estimate_lies_between_cells_that_share_the_mass(self):
        cells = {(8, 30, 18): 0.5, (8, 31, 18): 0.3, (8, 31, 19): 0.2}
        best = self.belief_at(cells).estimate()
        mean = self.belief_at(cells, local_mean_m=1.0).estimate()
        self.assertAlmostEqual(best['x_m'], 30.5 * RES)
        self.assertAlmostEqual(best['theta_rad'], 0.0)
        self.assertAlmostEqual(mean['x_m'], 31.0 * RES)
        self.assertAlmostEqual(mean['y_m'], 8.5 * RES)
        self.assertAlmostEqual(mean['theta_rad'], 0.2 * math.radians(10))

    def test_a_second_mode_elsewhere_is_ignored(self):
        cells = {(8, 30, 18): 0.6, (8, 50, 18): 0.4}
        mean = self.belief_at(cells, local_mean_m=1.0).estimate()
        self.assertAlmostEqual(mean['x_m'], 30.5 * RES)

    def test_heading_mean_wraps_at_pi(self):
        cells = {(8, 30, 0): 0.5, (8, 30, 35): 0.5}     # -180 and +170 degrees
        mean = self.belief_at(cells, local_mean_m=1.0).estimate()
        self.assertAlmostEqual(abs(mean['theta_rad']), math.radians(175))


class StillScanTests(unittest.TestCase):
    # Factory layout 1 in Webots: paused 65 m down a straight corridor, the
    # robot kept correcting on the same view twice a second. In the replay of
    # that log the estimate slid 3 m along the corridor during the 20 s stop.
    Y = (BOTTOM + 5) * RES + 0.1
    RANGES = scan(Y, (TOP + 1) * RES + 0.1, (BOTTOM + 1) * RES)

    def after_scans(self, count, **settings):
        f = spread_along_corridor(corridor(), 6.0, self.Y, evidence_weight=0.1, **settings)
        for _ in range(count):
            f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        return f

    def test_by_default_every_scan_from_the_same_spot_counts_again(self):
        once, many = self.after_scans(1), self.after_scans(40)
        left = int(4.0 / RES)
        self.assertLess(once.belief[:, :left, :].sum(), 0.95)
        self.assertGreater(many.belief[:, :left, :].sum(), 0.99)

    def test_a_scan_without_motion_replaces_the_one_before(self):
        once = self.after_scans(1, replace_still_scans=True)
        many = self.after_scans(40, replace_still_scans=True)
        np.testing.assert_allclose(many.belief, once.belief)
        np.testing.assert_allclose(once.belief, self.after_scans(1).belief)

    def test_the_latest_still_scan_is_the_one_that_counts(self):
        f = self.after_scans(1, replace_still_scans=True)
        other = scan(self.Y, (TOP + 1) * RES, (BOTTOM + 1) * RES)
        f.correct(other, ANGLES, 0.05, 8.0)
        fresh = spread_along_corridor(corridor(), 6.0, self.Y, evidence_weight=0.1)
        fresh.correct(other, ANGLES, 0.05, 8.0)
        np.testing.assert_allclose(f.belief, fresh.belief)

    def test_evidence_counts_again_once_the_robot_has_moved(self):
        f = self.after_scans(3, replace_still_scans=True)
        f.predict(0.2, 0.0, 0.0)
        moved = f.belief.copy()
        f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        first = f.belief.copy()
        self.assertFalse(np.allclose(first, moved))
        f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        np.testing.assert_allclose(f.belief, first)

    def test_a_zero_motion_prediction_is_still_standing_still(self):
        f = self.after_scans(1, replace_still_scans=True)
        first = f.belief.copy()
        f.predict(0.0, 0.0, 0.0)
        f.correct(self.RANGES, ANGLES, 0.05, 8.0)
        np.testing.assert_allclose(f.belief, first)


class FactoryConfigTests(unittest.TestCase):
    def test_guard_limit_allows_for_the_weighted_belief(self):
        # Weighting the evidence by w widens the belief by about 1/sqrt(w).
        # With the default 0.5 m limit the factory run paused in a straight
        # corridor with the pose 0.16 m from the truth, and never resumed.
        settings = json.loads((ROOT / 'config' / 'inspection_factory.json').read_text(encoding='utf-8'))
        guard = LocalisationGuard(**settings['localisation_guard'])
        default = LocalisationGuard().position_limit
        self.assertGreaterEqual(guard.position_limit,
                                default / math.sqrt(settings['filter']['evidence_weight']))
        self.assertTrue(settings['filter']['replace_still_scans'])
        GridMarkov(corridor(), **{k: v for k, v in settings['filter'].items() if k != 'max_states'})


class SettingsTests(unittest.TestCase):
    def test_bad_values_are_rejected(self):
        for settings in ({'surface_depth_m': -0.1}, {'evidence_weight': 0}, {'evidence_weight': 1.5},
                         {'local_mean_m': -1}, {'surface_depth_m': math.nan}, {'replace_still_scans': 1}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                GridMarkov(corridor(), **settings)


if __name__ == '__main__':
    unittest.main()
