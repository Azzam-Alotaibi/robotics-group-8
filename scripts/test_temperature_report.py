from pathlib import Path
import sys
import unittest
import json
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.report_inspection_experiments import paired_thermal_results, report


def pair(noise, uniform_returned, adaptive_returned, same_start=True):
    def run(strategy, success, recall):
        return {'strategy': strategy, 'state': 'complete', 'remaining': 0, 'elapsed_s': 100.,
                'launcher_outcome': {'status': 'exited', 'returncode': 0, 'observer_result_exists': True},
                'metrics': {'return_success': success, 'collisions': 0,
                            'mapping_collisions': 0, 'inspection_collisions': 0,
                            'hotspot_recall': recall, 'inspection_ground_truth_distance_m': 20.}}
    return {'layout': 0, 'seed': 0, 'state': 'evaluated', 'hotspot_count': 2, 'temperature_noise_c': noise,
            'mapping_launcher_outcome': {'status': 'exited', 'returncode': 0, 'observer_result_exists': True},
            'identical_candidates': True, 'identical_first_sample': same_start,
            'policies': [run('uniform', uniform_returned, .5), run('adaptive', adaptive_returned, 1.)]}


class TemperatureReportTests(unittest.TestCase):
    def test_export_preserves_failed_attempts_without_comparing_them(self):
        valid, timed_out = pair(.1, True, True), pair(.5, True, True)
        timed_out['policies'][1]['launcher_outcome']['status'] = 'wall_timeout'
        data = {'scope': 'Synthetic report regression', 'planned_pairs': 2,
                'proposal_sweep': True, 'pairs': [valid, timed_out]}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'results.json'
            path.write_text(json.dumps(data), encoding='utf-8')
            original = path.read_bytes()
            result = report(path)
            thermal = result['thermal_comparison']
            self.assertEqual(thermal['attempted_pairs'], 2)
            self.assertEqual(thermal['verified_matched_pairs'], 1)
            self.assertEqual(thermal['excluded_pairs'][0]['temperature_noise_c'], .5)
            saved = json.loads(path.with_name('summary.json').read_text(encoding='utf-8'))
            self.assertEqual(saved['thermal_comparison'], thermal)
            retained = json.loads(path.with_name('evaluated_results.json').read_text(encoding='utf-8'))
            self.assertEqual(retained['pairs'][1]['policies'][1]['launcher_outcome']['status'], 'wall_timeout')
            self.assertEqual(path.read_bytes(), original)

    def test_opposite_failures_in_different_conditions_never_make_a_pair(self):
        result = paired_thermal_results([pair(.1, True, False), pair(.5, False, True)])
        self.assertEqual(result['attempted_pairs'], 2)
        self.assertEqual(result['verified_matched_pairs'], 0)
        self.assertIsNone(result['means_among_verified_matched_pairs']['hotspot_recall']['mean'])

    def test_compare_same_shared_start_and_both_physical_returns(self):
        result = paired_thermal_results([pair(.1, True, True), pair(.5, True, True, same_start=False)])
        self.assertEqual(result['verified_matched_pairs'], 1)
        self.assertEqual(result['adaptive_minus_uniform'][0]['temperature_noise_c'], .1)
        self.assertEqual(result['means_among_verified_matched_pairs']['hotspot_recall'], {'n': 1, 'mean': .5})

    def test_timeout_or_unobserved_exit_never_forms_a_verified_pair(self):
        for phase in ('mapping', 'uniform', 'adaptive'):
            for outcome in ({'status': 'wall_timeout', 'observer_result_exists': True},
                            {'status': 'exited', 'returncode': 1, 'observer_result_exists': True},
                            {'status': 'exited', 'returncode': 0, 'observer_result_exists': False},
                            {}):
                with self.subTest(phase=phase, outcome=outcome):
                    item = pair(.1, True, True)
                    if phase == 'mapping':
                        item['mapping_launcher_outcome'] = outcome
                    else:
                        run = next(p for p in item['policies'] if p['strategy'] == phase)
                        run['launcher_outcome'] = outcome
                    result = paired_thermal_results([item])
                    self.assertEqual(result['verified_matched_pairs'], 0)
                    self.assertIsNone(result['means_among_verified_matched_pairs']['hotspot_recall']['mean'])
                    self.assertEqual(result['excluded_pairs'][0]['reason'], 'unverified_launch:' + phase)

    def test_incomplete_mission_or_remaining_samples_override_a_stale_return_flag(self):
        for state, remaining in (('incomplete', 0), ('paused_localisation', 1), ('complete', 1)):
            with self.subTest(state=state, remaining=remaining):
                item = pair(.1, True, True)
                item['policies'][1].update(state=state, remaining=remaining)
                result = paired_thermal_results([item])
                self.assertEqual(result['verified_matched_pairs'], 0)
                self.assertEqual(result['excluded_pairs'][0]['reason'], 'mission_not_complete')
