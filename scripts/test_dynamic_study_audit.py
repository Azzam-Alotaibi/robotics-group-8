"""Check physical acceptance against retained success and failure recordings."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.verify_dynamic_study import evaluate_policy


class DynamicStudyAuditTests(unittest.TestCase):
    def test_complete_controller_with_bad_physical_return_still_fails(self):
        pair = ROOT / 'docs/validation/2026-11-26-dynamic-obstacles-baseline/layout_2_seed_0'
        result = evaluate_policy(pair, 'adaptive')
        self.assertEqual(result['state'], 'complete')
        self.assertEqual(result['missing_mandatory'], [])
        self.assertTrue(result['actor']['accepted'])
        self.assertFalse(result['accepted'])
        self.assertEqual(result['failure_checks'], ['physical_return_outside_tolerance'])
        self.assertAlmostEqual(result['true_return_error_m'], .3575770946732681)

    def test_corrected_physical_recording_passes(self):
        pair = ROOT / 'docs/validation/2026-11-26-dynamic-obstacles/layout_2_seed_0'
        result = evaluate_policy(pair, 'adaptive')
        self.assertTrue(result['accepted'])
        self.assertEqual(result['failure_checks'], [])
        self.assertAlmostEqual(result['true_return_error_m'], .32592808682733604)

    def test_failed_startup_is_not_reported_as_zero_contacts_or_missing_from_denominator(self):
        with tempfile.TemporaryDirectory() as folder:
            pair = Path(folder)
            (pair / 'mapping').mkdir()
            (pair / 'mapping/launcher_outcome.json').write_text(json.dumps({'status': 'wall_timeout'}))
            for strategy in ('uniform', 'adaptive'):
                result = evaluate_policy(pair, strategy)
                self.assertEqual(result['state'], 'mapping_failed')
                self.assertFalse(result['accepted'])
                self.assertIsNone(result['mapping_contacts'])
                self.assertIsNone(result['inspection_contacts'])
                self.assertIsNone(result['true_return_error_m'])

    def test_controller_completion_does_not_hide_missing_repeat_readings(self):
        source = ROOT / 'docs/validation/2026-11-26-dynamic-obstacles/layout_2_seed_0'
        with tempfile.TemporaryDirectory() as folder:
            pair = Path(folder) / source.name
            shutil.copytree(source, pair)
            path = pair / 'adaptive/mission.json'
            mission = json.loads(path.read_text(encoding='utf-8-sig'))
            mission['samples'][0]['readings_c'] = mission['samples'][0]['readings_c'][:2]
            path.write_text(json.dumps(mission), encoding='utf-8')
            result = evaluate_policy(pair, 'adaptive')
            self.assertEqual(result['state'], 'complete')
            self.assertFalse(result['accepted'])
            self.assertEqual(result['failure_checks'], ['invalid_repeat_readings'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
