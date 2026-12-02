"""Ground-truth return checks for single-session factory reports."""
import json
from pathlib import Path
import tempfile
import unittest

from report_factory_run import report


class FactoryReportTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.run_dir = Path(folder.name)
        self.logs = self.run_dir / 'logs'
        self.logs.mkdir()
        robot = {'type': 'sample', 'simulation_time_s': 0.0, 'pose_estimate': {'mode': 'mapping'}}
        (self.logs / 'robot_data_run.jsonl').write_text(json.dumps(robot))
        truth = [
            {'type': 'sample', 'simulation_time_s': t,
             'true_pose': {'x_m': x, 'y_m': -4.0, 'theta_rad': 0.0}}
            for t, x in [(0, 0), (0.064, 0.35), (0.128, 0.2), (1.024, 1.1)]
        ]
        (self.logs / 'ground_truth_observer.jsonl').write_text('\n'.join(map(json.dumps, truth)))
        self.output = self.run_dir / 'report.json'

    def save_mission(self, end_ms, state='complete', run_id='run'):
        path = self.logs / f'inspection_{run_id}_{end_ms}.json'
        path.write_text(json.dumps({'state': state}))

    def test_each_return_uses_truth_at_its_own_finish_time(self):
        self.save_mission(128)
        self.save_mission(64)
        self.save_mission(1024, run_id='older')
        summary = report(self.run_dir, self.output)
        missions = json.loads(self.output.read_text())['inspection_outcomes']
        self.assertEqual([m['true_return_error_m'] for m in missions], [0.35, 0.2])
        self.assertEqual([m['physical_return_success'] for m in missions], [False, True])
        self.assertEqual(summary['true_return_error_m'], 0.2)
        self.assertTrue(summary['physical_return_success'])

    def test_unfinished_inspection_near_entrance(self):
        self.save_mission(128, state='incomplete')
        result = report(self.run_dir, self.output)
        self.assertEqual(result['state'], 'incomplete')
        self.assertFalse(result['physical_return_success'])

    def test_failed_localisation_recovery_is_terminal_not_running(self):
        self.save_mission(128, state='paused_localisation')
        path = self.logs / 'inspection_run_128.json'
        record = json.loads(path.read_text())
        record.update(reason='localisation_recovery_timeout',
                      localisation_recovery={'state': 'failed'})
        path.write_text(json.dumps(record))
        result = report(self.run_dir, self.output)
        self.assertEqual(result['state'], 'incomplete')
        self.assertFalse(result['physical_return_success'])
        saved = json.loads(self.output.read_text())['inspection_outcomes'][-1]
        self.assertEqual(saved['state'], 'paused_localisation')
        self.assertEqual(saved['reason'], 'localisation_recovery_timeout')

    def test_recoverable_localisation_pause_is_not_terminal(self):
        self.save_mission(128, state='paused_localisation')
        path = self.logs / 'inspection_run_128.json'
        record = json.loads(path.read_text())
        record['localisation_recovery'] = {'state': 'waiting_for_observations'}
        path.write_text(json.dumps(record))
        result = report(self.run_dir, self.output)
        self.assertEqual(result['state'], 'not_finished')
        self.assertIsNone(result['physical_return_success'])

    def test_shared_report_does_not_label_every_scene_as_a_factory(self):
        result = report(self.run_dir, self.output)
        self.assertNotIn('factory', result['scope'])
        self.assertIn('pinned scene', result['scope'])
        (self.logs / 'ground_truth_second.jsonl').touch()
        missing = report(self.run_dir, self.output)
        self.assertNotIn('factory', missing['scope'])
        self.assertEqual(missing['state'], 'no_result')

    def test_mapping_only_or_missing_finish_observation(self):
        for end_ms in (None, 2048):
            with self.subTest(end_ms=end_ms):
                if end_ms is not None:
                    self.save_mission(end_ms)
                summary = report(self.run_dir, self.output)
                self.assertIsNone(summary['true_return_error_m'])
                self.assertIsNone(summary['physical_return_success'])

    def test_ambiguous_observer_recordings(self):
        (self.logs / 'ground_truth_second.jsonl').touch()
        summary = report(self.run_dir, self.output)
        self.assertEqual(summary['state'], 'no_result')
        self.assertEqual(summary['reason'], 'missing_or_ambiguous_recordings')
        self.assertIsNone(summary['physical_return_success'])

    def test_checkpoint_restart_has_no_recorded_entrance(self):
        path = self.logs / 'robot_data_run.jsonl'
        robot = json.loads(path.read_text())
        robot['pose_estimate']['mode'] = 'localising'
        path.write_text(json.dumps(robot))
        self.save_mission(128)
        summary = report(self.run_dir, self.output)
        self.assertIsNone(summary['physical_return_success'])
        self.assertIsNone(summary['true_return_error_m'])


if __name__ == '__main__':
    unittest.main()
