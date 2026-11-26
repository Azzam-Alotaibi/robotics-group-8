"""Deterministic offline failure scenarios using the real estimator and guard.

Scans come from independent analytic rectangle intersections. These are sensor
replays, not Webots physics or a navigation benchmark. Truth generates scans
and scores estimates only; it is never passed to the guard.
"""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from integration.pose_pipeline import PosePipeline
from integration.inspection import InspectionMission
from integration.localisation_guard import LocalisationGuard
from localisation import GridMarkov, wrap_angle
from localisation.demo import make_map, synthetic_scan


class FailureScenarios(unittest.TestCase):
    def setUp(self):
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        folder = Path(self.folder.name)
        make_map().save(folder / 'map.json')
        (folder / 'handoff.json').write_text(json.dumps({
            'pose': [1.1, 1.1, 0.0],
            'initial_uncertainty': {'position_sigma_m': .03, 'heading_sigma_rad': .03}}))
        sample = sorted((ROOT / 'data/samples').glob('*.jsonl'))[0]
        metadata = json.loads(sample.read_text().splitlines()[0])
        self.pipeline = PosePipeline(metadata, {
            'filter': {'beam_skip': True},
            'localisation_health': {'max_correction_age_s': 1., 'max_uncorrected_scans': 2}})
        self.pipeline.resume(folder)
        model = self.pipeline.model
        self.scan = synthetic_scan((1.1, 1.1, 0.), model.angles, model.max_range)
        self.mission = InspectionMission(self.pipeline.navigation_map, (1.1, 1.1, 0.))
        self.guard = LocalisationGuard(recovery_timeout_s=2.)

    def step(self, now, scan):
        report = self.pipeline.update(scan, (0., 0., 0.), now)
        pose = self.pipeline.pose
        command = self.guard.step(self.mission, report, pose, scan,
                                  self.pipeline.model.angles, 27., now,
                                  recovery_time_s=now, odometry=(0., 0., 0.))
        json.dumps(report, allow_nan=False)
        return report, command

    def test_small_initial_pose_error_with_noisy_scans(self):
        truth = (2.5, 1.1, math.radians(20))
        angles = np.linspace(-2., 2., 100)
        ideal = synthetic_scan(truth, angles)
        for seed in (0, 1, 2):
            with self.subTest(seed=seed):
                rng = np.random.default_rng(seed)
                f = GridMarkov(make_map(), max_beams=40, sensor_sigma_m=.15, beam_skip=True)
                f.initialise((2.9, 1.5, math.radians(40)), .6, .5)
                f.correct(ideal + rng.normal(0, .015, len(ideal)), angles, .06, 8.)
                e = f.estimate()
                self.assertLess(math.hypot(e['x_m']-truth[0], e['y_m']-truth[1]), .3)
                self.assertLess(abs(float(wrap_angle(e['theta_rad']-truth[2]))), math.radians(15))
                self.assertAlmostEqual(f.belief.sum(), 1.)

    def test_short_dropout_is_tolerated(self):
        self.step(0., self.scan)
        r, _ = self.step(.5, [None]*len(self.scan))
        self.assertEqual(r['localisation_health']['consecutive_uncorrected_scans'], 1)
        self.assertNotEqual(self.mission.state, 'paused_localisation')
        r, _ = self.step(1., self.scan)
        self.assertEqual(r['localisation_health']['consecutive_uncorrected_scans'], 0)
        self.assertNotEqual(self.mission.state, 'paused_localisation')

    def test_long_dropout_pauses_then_resumes_on_real_fresh_corrections(self):
        self.step(0., self.scan)
        invalid = [None, float('nan'), float('inf')] * (len(self.scan)//3) + [None]*(len(self.scan)%3)
        self.step(.5, invalid)
        r, command = self.step(1., invalid)
        self.assertEqual(command, (0., 0.))
        self.assertEqual(self.mission.state, 'paused_localisation')
        self.assertIn('correction_timeout', r['localisation_health']['reasons'])
        samples = list(self.mission.samples)
        for stamp in (1.5, 2.):
            _, command = self.step(stamp, self.scan)
            self.assertEqual(command, (0., 0.))
            self.assertEqual(self.mission.state, 'paused_localisation')
            self.assertEqual(self.mission.samples, samples)
        _, command = self.step(2.5, self.scan)
        self.assertEqual(command, (0., 0.))
        self.assertEqual(self.mission.state, 'inspecting')
        self.assertEqual(self.mission.samples, samples)
        self.assertEqual(self.mission.localisation_recovery['stable_corrections'], 3)

    def test_rejected_scan_interrupts_actual_recovery_streak(self):
        self.guard = LocalisationGuard(recovery_timeout_s=5.)
        self.step(0., self.scan)
        empty = [None]*len(self.scan)
        self.step(.5, empty); self.step(1., empty)
        self.step(1.5, self.scan); self.step(2., self.scan)
        self.assertEqual(self.mission.localisation_recovery['stable_corrections'], 2)
        self.step(2.5, empty)
        self.assertEqual(self.mission.localisation_recovery['stable_corrections'], 0)
        for stamp in (3., 3.5):
            self.step(stamp, self.scan)
            self.assertEqual(self.mission.state, 'paused_localisation')
        self.step(4., self.scan)
        self.assertEqual(self.mission.state, 'inspecting')

    def test_sustained_short_obstacle_returns_pause_without_moving_belief(self):
        self.step(0., self.scan)
        before = self.pipeline.filter.belief.copy()
        # Occluder returns replace wall returns; their geometry is not in the fixed map.
        for stamp in (.5, 1.):
            r, command = self.step(stamp, [.4]*len(self.scan))
            self.assertEqual(r['localisation_update']['status'], 'sensor_mismatch')
            np.testing.assert_array_equal(self.pipeline.filter.belief, before)
        self.assertEqual(command, (0., 0.))
        self.assertEqual(self.mission.state, 'paused_localisation')

    def test_recovery_timeout_remains_failed_after_real_scans_return(self):
        self.step(0., self.scan)
        empty = [None]*len(self.scan)
        for stamp in (.5, 1., 1.5, 2., 2.5, 3.):self.step(stamp, empty)
        self.assertEqual(self.mission.localisation_recovery['state'], 'failed')
        for stamp in (3.5, 4., 4.5):
            _, command = self.step(stamp, self.scan)
            self.assertEqual(command, (0., 0.))
            self.assertEqual(self.mission.state, 'paused_localisation')
        self.assertFalse(self.mission.summary(4.5)['return_success'])

    def test_separated_position_hypotheses_pause_despite_recent_correction(self):
        self.step(0., self.scan)
        f = self.pipeline.filter
        f.belief.fill(0)
        f.belief[6, 6, 18] = .5
        f.belief[6, 16, 18] = .5
        self.pipeline.filter_estimate = f.estimate()
        r = self.pipeline.describe()
        self.assertEqual(r['localisation_health']['state'], 'tracking')
        self.assertIn('position_uncertain', self.guard.reasons(r))
        self.assertEqual(self.guard.step(self.mission, r, recovery_time_s=.1), (0., 0.))
        self.assertEqual(self.mission.state, 'paused_localisation')

    def test_opposite_headings_pause_without_nan_in_logs(self):
        self.step(0., self.scan)
        f = self.pipeline.filter
        f.belief.fill(0)
        f.belief[6, 6, 0] = .5
        f.belief[6, 6, 18] = .5
        self.pipeline.filter_estimate = f.estimate()
        r = self.pipeline.describe()
        self.assertIsNone(r['localisation_uncertainty']['heading_circular_std_rad'])
        self.assertIn('heading_uncertain', self.guard.reasons(r))
        json.dumps(r, allow_nan=False)
        self.assertEqual(self.guard.step(self.mission, r, recovery_time_s=.1), (0., 0.))
        self.assertEqual(self.mission.state, 'paused_localisation')


if __name__ == '__main__':
    unittest.main(verbosity=2)
