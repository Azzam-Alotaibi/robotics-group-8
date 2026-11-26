"""Offline health telemetry and real pose-pipeline regression tests."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from integration.localisation_health import LocalisationHealth
from integration.pose_pipeline import PosePipeline
from localisation.demo import make_map, synthetic_scan


class HealthTests(unittest.TestCase):
    def test_unknown_until_first_correction_and_json_safe(self):
        h = LocalisationHealth()
        h.advance((0, 0, 0), 1)
        h.observe({"status": "no_valid_hits", "used_beams": 0})
        self.assertIsNone(h.describe()["correction_age_s"])
        self.assertIsNone(h.describe()["distance_since_correction_m"])
        json.dumps(h.describe(), allow_nan=False)

    def test_travel_counts_path_not_displacement_and_resets(self):
        h = LocalisationHealth()
        h.advance((0, 0, 0), 1)
        h.observe({"status": "corrected", "used_beams": 12})
        h.advance((.3, 0, 0), 2)
        h.advance((0, 0, 0), 3)
        self.assertAlmostEqual(h.describe()["distance_since_correction_m"], .6)
        self.assertEqual(h.describe()["correction_age_s"], 2)
        h.observe({"status": "sensor_mismatch", "used_beams": 0, "skipped_beams": 24})
        self.assertEqual(h.describe()["consecutive_uncorrected_scans"], 1)
        h.advance((0, 0, 1), 4)
        h.observe({"status": "corrected", "used_beams": 20})
        self.assertEqual(h.describe()["distance_since_correction_m"], 0)
        self.assertEqual(h.describe()["consecutive_uncorrected_scans"], 0)
        self.assertEqual(h.describe()["accepted_corrections"], 2)

    def test_reading_telemetry_does_not_count_more_scans(self):
        h = LocalisationHealth()
        h.advance((0, 0, 0), 1)
        h.observe({"status": "sensor_mismatch", "used_beams": 0})
        for _ in range(10):
            self.assertEqual(h.describe()["correction_attempts"], 1)

    def test_invalid_inputs_leave_counters_unchanged(self):
        h = LocalisationHealth()
        h.advance((0, 0, 0), 2)
        for pose, now in [((0, 0, 0), 1), ((0, 0, 0), float('nan')),
                          ((float('inf'), 0, 0), 3)]:
            with self.assertRaises(ValueError):
                h.advance(pose, now)
        self.assertEqual(h.now, 2)
        self.assertEqual(h.attempts, 0)

    def test_startup_grace_and_timeout_without_scan_attempts(self):
        h = LocalisationHealth(max_correction_age_s=2)
        self.assertEqual(h.describe()['state'], 'awaiting_correction')
        h.advance((0, 0, 0), 100)
        h.advance((0, 0, 0), 101.99)
        self.assertEqual(h.describe()['state'], 'awaiting_correction')
        h.advance((0, 0, 0), 102)
        self.assertEqual(h.describe()['reasons'], ['correction_timeout'])
        self.assertEqual(h.describe()['correction_attempts'], 0)

    def test_brief_failure_is_tolerated_and_scan_streak_has_exact_boundary(self):
        h = LocalisationHealth(max_uncorrected_scans=3)
        h.advance((0, 0, 0), 0)
        h.observe({'status': 'corrected', 'used_beams': 20})
        for i, status in enumerate(['no_valid_hits', 'sensor_mismatch', 'no_valid_hits']):
            h.advance((0, 0, 0), (i + 1) * .1)
            h.observe({'status': status, 'used_beams': 0})
            self.assertEqual(h.describe()['state'], 'tracking' if i < 2 else 'degraded')
        self.assertEqual(h.describe()['reasons'], ['uncorrected_scan_streak'])
        h.observe({'status': 'corrected', 'used_beams': 20})
        self.assertEqual(h.describe()['state'], 'tracking')
        self.assertEqual(h.describe()['reasons'], [])

    def test_uncorrected_path_limit_also_applies_before_first_correction(self):
        h = LocalisationHealth(max_uncorrected_distance_m=.5)
        h.advance((0, 0, 0), 0)
        h.advance((.25, 0, 0), .1)
        self.assertEqual(h.describe()['state'], 'awaiting_correction')
        h.advance((0, 0, 0), .2)
        self.assertEqual(h.describe()['reasons'], ['uncorrected_travel'])
        self.assertEqual(h.describe()['uncorrected_travel_m'], .5)
        self.assertIsNone(h.describe()['distance_since_correction_m'])

    def test_time_since_accepted_correction_advances_without_scans(self):
        h = LocalisationHealth(max_correction_age_s=1)
        h.advance((0, 0, 0), 10)
        h.observe({'status': 'corrected', 'used_beams': 1})
        h.advance((0, 0, 1), 11)
        self.assertEqual(h.describe()['reasons'], ['correction_timeout'])
        self.assertEqual(h.describe()['uncorrected_travel_m'], 0)
        json.dumps(h.describe(), allow_nan=False)

    def test_invalid_detection_configuration_is_rejected(self):
        for key in ('max_correction_age_s', 'max_uncorrected_distance_m'):
            for value in (0, -1, float('inf'), float('nan'), True, '3'):
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    LocalisationHealth(**{key: value})
        for value in (0, -1, 1.5, True, '6'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                LocalisationHealth(max_uncorrected_scans=value)

    def test_real_pipeline_gating_logging_and_restart(self):
        sample = next((ROOT / 'data/samples').glob('*.jsonl'))
        metadata = json.loads(sample.read_text().splitlines()[0])
        p = PosePipeline(metadata, {'filter': {'beam_skip': True},
                                    'localisation_health': {'max_correction_age_s': .5}})
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            make_map().save(folder / 'map.json')
            (folder / 'handoff.json').write_text(json.dumps({
                'pose': [1.1, 1.1, 0],
                'initial_uncertainty': {'position_sigma_m': .35, 'heading_sigma_rad': .25}}))
            p.resume(folder)
            ranges = synthetic_scan((1.1, 1.1, 0), p.model.angles, max_range=p.model.max_range)
            p.update(ranges, (0, 0, 0), 1)
            self.assertEqual(p.describe()['localisation_health']['accepted_corrections'], 1)
            belief = p.filter.belief.copy()
            p.update(ranges, (.01, 0, 0), 1.1)
            np.testing.assert_array_equal(p.filter.belief, belief)
            info = p.describe()['localisation_health']
            self.assertEqual(info['correction_attempts'], 1)
            self.assertAlmostEqual(info['distance_since_correction_m'], .01)
            p.update([float('inf')] * len(ranges), (.02, 0, 0), 1.6)
            info = p.describe()['localisation_health']
            self.assertEqual(info['consecutive_uncorrected_scans'], 1)
            self.assertAlmostEqual(info['correction_age_s'], .6)
            self.assertEqual(info['state'], 'degraded')
            self.assertIn('correction_timeout', info['reasons'])
            json.dumps(p.describe(), allow_nan=False)
            p.resume(folder)
            self.assertEqual(p.describe()['localisation_health']['correction_attempts'], 0)
            self.assertIsNone(p.describe()['localisation_health']['correction_age_s'])
            self.assertEqual(p.describe()['localisation_health']['state'], 'awaiting_correction')
            self.assertEqual(p.describe()['localisation_health']['limits']['max_correction_age_s'], .5)


    def test_restart_keeps_navigation_and_primary_lidar_maps_separate(self):
        sample = next((ROOT / 'data/samples').glob('*.jsonl'))
        metadata = json.loads(sample.read_text().splitlines()[0])
        p = PosePipeline(metadata, {})
        with tempfile.TemporaryDirectory() as folder:
            folder = Path(folder)
            primary = make_map()
            primary.save(folder / 'primary_lidar_map.json')
            navigation = make_map()
            navigation.data[10, 10] = 1.0
            navigation.save(folder / 'map.json')
            (folder / 'handoff.json').write_text(json.dumps({
                'pose': [1.1, 1.1, 0],
                'initial_uncertainty': {'position_sigma_m': .35, 'heading_sigma_rad': .25}}))
            p.resume(folder)
            np.testing.assert_array_equal(p.filter.map.data, primary.data)
            np.testing.assert_array_equal(p.navigation_map.data, navigation.data)
            self.assertNotEqual(p.filter.map.data[10, 10], p.navigation_map.data[10, 10])
            self.assertEqual(p.describe()['localisation_health']['correction_attempts'], 0)


if __name__ == '__main__':
    unittest.main(verbosity=2)
