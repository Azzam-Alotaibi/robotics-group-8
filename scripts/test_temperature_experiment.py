from pathlib import Path
import sys
import unittest
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import json
import math
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from scripts import run_inspection_experiments as runner
from integration.metrics import accessible_regions


class TemperatureExperimentTests(unittest.TestCase):

    def test_five_room_keyframe_limit(self):
        defaults = json.loads((runner.ROOT / 'config/inspection.json').read_text())
        with TemporaryDirectory() as directory:
            for five_rooms, limit in [(True, 5000), (False, defaults['max_keyframes'])]:
                with self.subTest(five_rooms=five_rooms):
                    dest = Path(directory) / str(five_rooms)
                    runner.project(dest, 'WorldInfo {}', {'sensor_noise_c': .1}, {},
                                   mapping=True, limit=3600, five_rooms=five_rooms)
                    settings = json.loads((dest / 'config/inspection.json').read_text())
                    self.assertEqual(settings['max_keyframes'], limit)
                    self.assertEqual(settings['slam'], defaults['slam'])

    def test_all_five_interiors_reachable_from_the_corridor_and_marked(self):
        marker_ids = json.loads((runner.ROOT/'perception/marker_ids.json').read_text())
        for layout in range(3):
            geometry = runner.five_room_layout(layout)
            world, obstacles = runner.layout_world(layout, five_rooms=geometry)
            self.assertEqual(len(geometry['rooms']), 5)
            self.assertEqual(len(geometry['markers']), 10)
            # A uniformly warm field exposes the evaluator's entire physical
            # free component after wall, rack, and body-radius inflation.
            field = {'base_temperature_c': 30., 'threshold_c': 25., 'hotspots': []}
            free, = accessible_regions(field, geometry['bounds'], obstacles, geometry['spawn'])
            for room in geometry['rooms']:
                x0, x1, y0, y1 = room['bounds']
                centre = np.array([(x0+x1)/2, (y0+y1)/2])
                self.assertLess(np.linalg.norm(free-centre, axis=1).min(), .1)
                for mid in room['marker_ids']:
                    self.assertEqual(marker_ids[str(mid)], room['code'])
                    self.assertEqual(world.count(f'name "aruco_{mid}"'), 1)
                    marker = next(m for m in geometry['markers'] if m['id'] == mid)
                    outward_y = -1 if room['door_side'] == 'south' else 1
                    # marker_node's readable face is local -x.
                    self.assertGreater(-math.sin(marker['yaw'])*outward_y, .99)

    def test_each_layout_gets_the_five_paired_conditions(self):
        args = SimpleNamespace(proposal_sweep=True)
        expected = {(1, .1), (1, .5), (2, .3), (3, .1), (3, .5)}
        for layout in range(3):
            cases = [runner.thermal_condition(args, layout, seed) for seed in range(5)]
            self.assertEqual(set(cases), expected)
            for seed, (count, _) in enumerate(cases):
                geometry = runner.five_room_layout(layout)
                _, obstacles = runner.layout_world(layout, five_rooms=geometry)
                sources = runner.random_hotspots(obstacles, seed, count, geometry['rooms'])
                self.assertEqual(len(sources), count)
                self.assertEqual(sources, runner.random_hotspots(obstacles, seed, count, geometry['rooms']))
                for source in sources:
                    x, y = source['x_m'], source['y_m']
                    self.assertTrue(any(x0 < x < x1 and y0 < y < y1
                                        for x0, x1, y0, y1 in (r['bounds'] for r in geometry['rooms'])))

    def test_explicit_count_and_noise_are_independent(self):
        args = SimpleNamespace(proposal_sweep=False, hotspot_count=3, temperature_noise_c=.2)
        self.assertEqual(runner.thermal_condition(args, 1, 2), (3, .2))

    def test_distance_comes_from_the_physical_trajectory(self):
        truth = [{'true_pose': {'x_m': x, 'y_m': y}} for x, y in ((0, 0), (3, 4), (3, 4))]
        self.assertEqual(runner.truth_distance(truth), 5.)
        self.assertIsNone(runner.truth_distance([]))
