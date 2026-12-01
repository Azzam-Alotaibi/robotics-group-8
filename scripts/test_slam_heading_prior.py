"""Wall-direction heading prior used by SLAM."""
import json
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from slam import LidarModel, Slam
from slam.graph import PoseGraph
from slam.manhattan import HeadingPrior, fold, wall_direction


def room_points(width, height, yaw=0.0, spacing=0.05, at=(0.0, 0.0)):
    """Wall points of an axis-aligned room, seen from `at` with heading `yaw`."""
    xs = np.arange(-width / 2, width / 2, spacing)
    ys = np.arange(-height / 2, height / 2, spacing)
    walls = np.vstack([np.c_[xs, np.full_like(xs, -height / 2)], np.c_[xs, np.full_like(xs, height / 2)],
                       np.c_[np.full_like(ys, -width / 2), ys], np.c_[np.full_like(ys, width / 2), ys]])
    c, s = math.cos(yaw), math.sin(yaw)
    return (walls - at) @ np.array([[c, -s], [s, c]])


def room_ranges(angles, x, y, yaw, half_width=3.0, half_height=2.0):
    """Exact ranges from inside an axis-aligned box."""
    ranges = []
    for beam in angles + yaw:
        dx, dy = math.cos(beam), math.sin(beam)
        hits = [t for t in ((half_width - x) / dx if dx > 1e-9 else math.inf,
                            (-half_width - x) / dx if dx < -1e-9 else math.inf,
                            (half_height - y) / dy if dy > 1e-9 else math.inf,
                            (-half_height - y) / dy if dy < -1e-9 else math.inf)]
        ranges.append(min(hits))
    return np.array(ranges)


def lidar():
    return LidarModel(np.linspace(math.pi, -math.pi, 360, endpoint=False), 0.1, 10.0, np.zeros(3))


class WallDirectionTests(unittest.TestCase):
    def test_finds_the_rotation_of_a_rectangular_room(self):
        for degrees in (0, 12, -30, 44):
            with self.subTest(degrees=degrees):
                direction, concentration = wall_direction(room_points(6, 4, math.radians(degrees)))
                # A room seen with heading +a has its walls at -a in the robot frame.
                self.assertAlmostEqual(fold(direction + math.radians(degrees)), 0, delta=math.radians(0.5))
                self.assertGreater(concentration, 0.95)

    def test_clutter_is_not_trusted(self):
        rng = np.random.default_rng(3)
        direction, concentration = wall_direction(rng.uniform(-3, 3, (300, 2)))
        self.assertTrue(direction is None or concentration < 0.85)

    def test_too_few_points_gives_no_direction(self):
        self.assertEqual(wall_direction(room_points(6, 4)[:30]), (None, 0.0))

    def test_fold_treats_quarter_turns_as_the_same_axis(self):
        for angle in (0.1, 0.1 + math.pi / 2, 0.1 - math.pi, 0.1 + 3 * math.pi):
            self.assertAlmostEqual(fold(angle), 0.1)


class HeadingPriorTests(unittest.TestCase):
    def graph_with(self, headings):
        graph = PoseGraph()
        graph.poses = [np.array([0.0, 0.0, h]) for h in headings]
        return graph

    def test_slow_heading_drift_is_held_near_the_wall_axis(self):
        prior, graph = HeadingPrior(), self.graph_with([0.0])
        corrected = 0.0
        for index in range(1, 400):
            # Odometry adds 0.02 degrees of heading error per keyframe. The robot
            # never turns, so the scan always shows the room at zero heading.
            corrected += math.radians(0.02)
            graph.poses.append(np.array([0.0, 0.0, corrected]))
            prior.update(graph, index, room_points(6, 4))
            corrected = graph.poses[index][2]
        self.assertLess(abs(math.degrees(corrected)), 0.3)
        self.assertGreater(prior.applied, 390)
        self.assertEqual(prior.rejected, 0)

    def test_heading_edges_only_constrain_heading(self):
        prior, graph = HeadingPrior(), self.graph_with([0.0] * 7)
        graph.poses[6] = np.array([1.0, 2.0, math.radians(1)])
        for index in range(1, 7):
            prior.update(graph, index, room_points(6, 4))
        edge = graph.edges[-1]
        self.assertEqual(edge.kind, 'heading')
        self.assertEqual((edge.first, edge.second), (0, 6))
        np.testing.assert_allclose(np.diag(edge.information)[:2], 0)
        self.assertAlmostEqual(edge.measurement[2], 0, delta=1e-9)

    def test_large_offsets_are_ignored(self):
        prior, graph = HeadingPrior(max_offset_deg=3), self.graph_with([0.0] * 6)
        for index in range(1, 6):
            prior.update(graph, index, room_points(6, 4))
        graph.poses.append(np.array([0.0, 0.0, math.radians(10)]))
        self.assertIsNone(prior.update(graph, 6, room_points(6, 4)))
        self.assertEqual(prior.rejected, 1)
        self.assertEqual(graph.poses[6][2], math.radians(10))
        self.assertFalse(graph.edges)

    def test_steady_large_offset_after_a_bad_match_is_corrected(self):
        # One bad scan match turns the heading by 4 degrees at once. Every later
        # scan then disagrees by the same amount, unlike a one-off misread.
        prior, graph = HeadingPrior(max_offset_deg=3, persist_keyframes=15), self.graph_with([0.0] * 6)
        for index in range(1, 6):
            prior.update(graph, index, room_points(6, 4))
        heading = math.radians(4)
        for index in range(6, 60):
            graph.poses.append(np.array([0.0, 0.0, heading]))
            prior.update(graph, index, room_points(6, 4))
            heading = graph.poses[index][2]
        self.assertEqual(prior.rejected, 14)
        self.assertGreater(prior.recovered, 0)
        self.assertLess(abs(math.degrees(heading)), 0.1)

    def test_axis_is_learned_before_anything_is_corrected(self):
        prior, graph = HeadingPrior(seed_keyframes=5), self.graph_with([0.0] * 5)
        for index in range(5):
            self.assertIsNone(prior.update(graph, index, room_points(6, 4)))
        self.assertAlmostEqual(prior.axis, 0, delta=math.radians(0.5))
        self.assertEqual(prior.applied, 0)

    def test_rejects_bad_settings(self):
        for settings in ({'gain': 0}, {'gain': 1.5}, {'min_concentration': 0},
                         {'max_offset_deg': 0}, {'sigma_deg': -1}, {'seed_keyframes': 0}):
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                HeadingPrior(**settings)


class SlamOptionTests(unittest.TestCase):
    def drive(self, **options):
        model = lidar()
        slam = Slam(model, translation_step=0.1, rotation_step=0.1, allow_degenerate=True, **options)
        for step in range(40):
            x = -2 + 0.1 * step
            slam.update(room_ranges(model.angles, x, 0.3, 0.0), [x + 2, 0.0, 0.0], float(step))
        return slam

    def test_off_by_default(self):
        slam = self.drive()
        self.assertIsNone(slam.heading_prior)
        self.assertFalse(any(edge.kind == 'heading' for edge in slam.graph.edges))

    def test_switched_on_from_config(self):
        slam = self.drive(manhattan_heading={'seed_keyframes': 3})
        self.assertIsNotNone(slam.heading_prior.axis)
        self.assertTrue(any(edge.kind == 'heading' for edge in slam.graph.edges))
        slam.finish()
        self.assertLess(abs(slam.pose[2]), math.radians(0.5))

    def test_both_configs_recover_tracking_and_hold_heading(self):
        # Compact layout 2 in Webots: one scan match was rejected 35 s in, and
        # with no re-anchoring the reference keyframe was never replaced. The
        # other 700 keyframes ran on odometry, the heading drifted 18 degrees
        # and the map stopped growing, so exploration could not finish.
        for name in ('inspection.json', 'inspection_factory.json'):
            with self.subTest(config=name):
                settings = json.loads((ROOT / 'config' / name).read_text(encoding='utf-8'))['slam']
                self.assertGreaterEqual(settings['reanchor_after_keyframes'], 2)
                self.assertTrue(settings['manhattan_heading'])
                slam = Slam(lidar(), **settings)
                self.assertIsNotNone(slam.heading_prior)
                self.assertEqual(slam.reanchor_after_keyframes, settings['reanchor_after_keyframes'])

    def test_same_trajectory_when_walls_already_agree(self):
        plain, prior = self.drive(), self.drive(manhattan_heading=True)
        np.testing.assert_allclose(np.array(prior.graph.poses), np.array(plain.graph.poses), atol=2e-3)


if __name__ == '__main__':
    unittest.main()
