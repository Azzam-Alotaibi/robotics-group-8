from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts.report_inspection_experiments import paired_thermal_results


def pair(noise, uniform_returned, adaptive_returned, same_start=True):
    def run(strategy, success, recall):
        return {'strategy': strategy, 'elapsed_s': 100.,
                'metrics': {'return_success': success, 'collisions': 0,
                            'hotspot_recall': recall, 'inspection_ground_truth_distance_m': 20.}}
    return {'layout': 0, 'seed': 0, 'hotspot_count': 2, 'temperature_noise_c': noise,
            'identical_candidates': True, 'identical_first_sample': same_start,
            'policies': [run('uniform', uniform_returned, .5), run('adaptive', adaptive_returned, 1.)]}


class TemperatureReportTests(unittest.TestCase):
    def test_opposite_failures_in_different_conditions_never_make_a_pair(self):
        result = paired_thermal_results([pair(.1, True, False), pair(.5, False, True)])
        self.assertEqual(result['attempted_pairs'], 2)
        self.assertEqual(result['verified_matched_pairs'], 0)
        self.assertIsNone(result['means_among_verified_matched_pairs']['hotspot_recall']['mean'])
