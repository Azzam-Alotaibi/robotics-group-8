import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts import summarise_inspection_runs as summary


def truth(points, step=0.032):
    return [(i * step, x, y, theta) for i, (x, y, theta) in enumerate(points)]


def write_run(folder, strategy, points, **run):
    logs = folder / 'layout_0_seed_0' / strategy / 'logs'
    logs.mkdir(parents=True)
    lines = [json.dumps({'type': 'metadata'})]
    lines += [json.dumps({'type': 'sample', 'simulation_time_s': t,
                          'true_pose': {'x_m': x, 'y_m': y, 'theta_rad': theta}}) for t, x, y, theta in truth(points)]
    (logs / 'ground_truth_1.jsonl').write_text('\n'.join(lines), encoding='utf-8')
    return {'strategy': strategy, 'state': 'complete', 'visited': 3, 'abandoned_cells': [], **run}


class SummaryTests(unittest.TestCase):
    def test_distance_follows_the_true_path(self):
        rows = truth([(0, 0, 0), (3, 0, 0), (3, 4, 0)])
        self.assertAlmostEqual(summary.distance(rows), 7.0)

    def test_turning_on_the_spot_counts_only_rotation_without_travel(self):
        spin = truth([(0, 0, 0.02 * i) for i in range(200)])
        drive = truth([(0.01 * i, 0, 0) for i in range(200)])
        self.assertAlmostEqual(summary.turning_on_spot(spin), 196 * 0.032, places=2)
        self.assertEqual(summary.turning_on_spot(drive), 0.0)

    def test_time_to_all_hotspots_is_the_first_full_recall(self):
        curve = [{'time_s': 10, 'recall': 0.5}, {'time_s': 25, 'recall': 1.0}, {'time_s': 40, 'recall': 1.0}]
        self.assertEqual(summary.time_to_all_hotspots({'recall_curve': curve}), 25)
        self.assertIsNone(summary.time_to_all_hotspots({'recall_curve': curve[:1]}))

    def test_summary_uses_the_truth_log_not_the_logged_distance(self):
        with tempfile.TemporaryDirectory() as name:
            folder = Path(name)
            runs = [write_run(folder, 'uniform', [(0, 0, 0), (2, 0, 0)], distance_estimated_m=3.1, elapsed_s=20.0,
                              metrics={'hotspot_recall': 1.0, 'collisions': 0,
                                       'recall_curve': [{'time_s': 12.0, 'recall': 1.0}]}),
                    write_run(folder, 'route', [(0, 0, 0), (1, 0, 0)], distance_estimated_m=1.6, elapsed_s=11.0,
                              metrics={'hotspot_recall': 1.0, 'collisions': 0, 'recall_curve': []})]
            (folder / 'results.json').write_text(json.dumps({'pairs': [{'layout': 0, 'seed': 0, 'policies': runs}]}))
            rows = summary.summarise(folder)
        self.assertEqual([row['true_distance_m'] for row in rows], [2.0, 1.0])
        self.assertEqual(rows[0]['logged_distance_m'], 3.1)
        self.assertEqual(rows[1]['time_to_all_hotspots_s'], None)
        means = summary.by_strategy(rows)
        self.assertEqual(means['uniform']['true_distance_m'], 2.0)
        self.assertEqual(means['route']['cases'], 1)

    def test_means_only_use_cases_every_strategy_completed(self):
        rows = [{'layout': 0, 'seed': s, 'strategy': st, 'state': state, 'true_distance_m': d, 'elapsed_s': 1.0,
                 'time_to_all_hotspots_s': None, 'turning_on_spot_s': 0.0}
                for s, st, state, d in [(0, 'uniform', 'complete', 10.0), (0, 'route', 'complete', 6.0),
                                        (1, 'uniform', 'complete', 30.0), (1, 'route', 'incomplete', 2.0)]]
        means = summary.by_strategy(rows)
        self.assertEqual(means['uniform'], {'cases': 1, 'true_distance_m': 10.0, 'elapsed_s': 1.0,
                                            'time_to_all_hotspots_s': None, 'turning_on_spot_s': 0.0})


if __name__ == '__main__':
    unittest.main()
