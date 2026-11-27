"""Verify mandatory sampling gates against actual retained static observations."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.verify_refuge_recovery import audit_static

CASE = ROOT/'docs/validation/2026-11-26-encoder-refuge-recovery/checkpoints/static-l0s4-uniform'


class AuditTests(unittest.TestCase):
    def test_upstream_optional_changes_preserve_every_original_required_point(self):
        result = audit_static(CASE)
        self.assertTrue(result['accepted'])
        self.assertEqual(result['mandatory'],9)
        self.assertEqual(result['missing_mandatory'],[])
        self.assertEqual(len(result['upstream_optional_removed']),3)
        self.assertEqual(len(result['upstream_optional_added']),1)

    def test_controller_completion_cannot_hide_a_missing_mandatory_measurement(self):
        with tempfile.TemporaryDirectory() as folder:
            case = Path(folder)/'case'
            shutil.copytree(CASE,case)
            path = case/'mission.json'
            mission = json.loads(path.read_text(encoding='utf-8-sig'))
            grid = json.loads((case/'map.json').read_text(encoding='utf-8-sig'))
            required = set(map(tuple,mission['candidate_cells']))-set(map(tuple,mission['snapped_cells']))
            remove = next(iter(required))
            cell = lambda s: tuple(int((s['target_position_m'][i]-grid['origin_xy_m'][i])//grid['resolution_m']) for i in range(2))
            mission['samples'] = [s for s in mission['samples'] if cell(s)!=remove]
            path.write_text(json.dumps(mission),encoding='utf-8')
            result = audit_static(case)
            self.assertEqual(result['state'],'complete')
            self.assertFalse(result['accepted'])
            self.assertIn('mandatory_points_missing',result['failure_checks'])

    def test_missing_result_retains_unknown_contacts_as_unknown(self):
        with tempfile.TemporaryDirectory() as folder:
            case = Path(folder)
            (case/'launcher_outcome.json').write_text(json.dumps({'status':'wall_timeout'}),encoding='utf-8')
            result = audit_static(case)
            self.assertEqual(result['state'],'no_result')
            self.assertFalse(result['accepted'])
            self.assertIsNone(result['inspection_contacts'])
            self.assertIsNone(result['true_return_error_m'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
