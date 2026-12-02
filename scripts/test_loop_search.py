"""Loop closures after the estimate has drifted further than the usual 0.8 m window."""
from pathlib import Path
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from slam.geometry import between, transform
from slam.loop_search import LoopSearch
from slam.matching import icp
from slam.pipeline import Keyframe, LidarModel, Slam


def room():
    """A 6 x 4 m room with a box in one corner, so a scan fixes x, y and heading."""
    side = np.linspace(0, 1, 60)
    walls = [np.column_stack((6 * side, np.zeros_like(side))),
             np.column_stack((6 * side, np.full_like(side, 4))),
             np.column_stack((np.zeros_like(side), 4 * side)),
             np.column_stack((np.full_like(side, 6), 4 * side))]
    box = [np.column_stack((4 + side, np.full_like(side, 2.5))),
           np.column_stack((np.full_like(side, 4), 2.5 + side))]
    return np.vstack(walls + box)


def seen_from(scene, pose):
    return transform(scene, between(pose, np.zeros(3)))


def lidar():
    return LidarModel(np.linspace(1, -1, 50), 0.1, 4.0, np.zeros(3))


def keyframe(points, travel):
    return Keyframe(0.0, np.zeros(3), np.zeros(50), points, True, 'matched', 0.01, 1.0, travel)


class LoopSearchTests(unittest.TestCase):
    def test_off_unless_asked_for(self):
        self.assertIsNone(Slam(lidar()).loop_search)
        self.assertIsNotNone(Slam(lidar(), loop_search=True).loop_search)

    def test_window_grows_with_distance_and_stops_at_the_cap(self):
        search = LoopSearch()
        self.assertAlmostEqual(search.radius(0), 0.8)
        self.assertAlmostEqual(search.radius(100), 1.8)
        self.assertAlmostEqual(search.radius(10000), 2.5)

    def test_finds_a_match_that_plain_icp_misses_from_1_3_m_away(self):
        scene = room()
        old, current = np.array([2.0, 1.5, 0.1]), np.array([3.0, 2.0, 0.05])
        truth = between(old, current)
        drifted = truth + np.array([1.3, 0.2, 0.0])
        settings = dict(max_distance=0.5, min_overlap=0.8, max_rmse=0.025)
        source, target = seen_from(scene, current), seen_from(scene, old)
        self.assertFalse(icp(source, target, drifted, **settings).accepted)
        match = LoopSearch().match(source, target, drifted, 1.8, **settings)
        self.assertTrue(match.accepted)
        np.testing.assert_allclose(match.pose, truth, atol=0.02)

    def test_repeating_posts_are_ambiguous(self):
        # A grid of identical crosses looks the same every metre, so several
        # start points settle on different but equally good poses.
        arm = np.linspace(-0.3, 0.3, 13)
        cross = np.vstack((np.column_stack((arm, np.zeros_like(arm))),
                           np.column_stack((np.zeros_like(arm), arm))))
        centres = np.array([(x, y) for x in range(-3, 4) for y in range(-3, 4)], dtype=float)
        target = (centres[:, None, :] + cross[None, :, :]).reshape(-1, 2)
        # The scan sees only the middle, so a shift of one cross still overlaps fully.
        source = target[np.all(np.abs(target) <= 1.35, axis=1)]
        # Where the arms cross there is no wall direction, which costs some overlap.
        match = LoopSearch(seeds=6).match(source, target, np.array([0.3, 0.2, 0.0]), 1.8,
                                          max_distance=0.5, min_overlap=0.7, max_rmse=0.025)
        self.assertFalse(match.accepted)
        self.assertEqual(match.reason, 'ambiguous')


class DriftedLoopClosureTests(unittest.TestCase):
    def slam_with_drift(self, old_scenes, loop_search):
        """Old keyframes at their true poses, then a current keyframe whose estimate is 1.3 m off."""
        scene = room()
        slam = Slam(lidar(), loop_search=loop_search)
        true_current = np.array([3.0, 2.0, 0.0])
        for i in range(40):
            pose = np.array([2.0 + 0.02 * i, 1.6, 0.0])
            points = seen_from(old_scenes(i, scene), pose)
            slam.graph.poses.append(pose)
            slam.keyframes.append(keyframe(points, travel=0.3 * i))
            if i:
                slam.graph.add_edge(i - 1, i, between(slam.graph.poses[i - 1], pose), (0.01, 0.01, 0.005), 'odometry')
        drifted = true_current + np.array([1.3, 0.0, 0.0])
        slam.graph.poses.append(drifted)
        slam.keyframes.append(keyframe(seen_from(scene, true_current), travel=150.0))
        slam.graph.add_edge(39, 40, between(slam.graph.poses[39], drifted), (2.0, 2.0, 0.01), 'odometry')
        return slam, true_current

    def test_drift_beyond_the_old_window_is_pulled_back(self):
        slam, truth = self.slam_with_drift(lambda i, scene: scene, True)
        slam._close_loop(40)
        self.assertEqual(slam.wide_loops, 1)
        self.assertLess(np.linalg.norm(slam.graph.poses[40][:2] - truth[:2]), 0.1)

    def test_old_behaviour_cannot_reach_it(self):
        slam, truth = self.slam_with_drift(lambda i, scene: scene, None)
        slam._close_loop(40)
        self.assertFalse(any(edge.kind == 'loop' for edge in slam.graph.edges))
        self.assertGreater(np.linalg.norm(slam.graph.poses[40][:2] - truth[:2]), 1.0)

    def test_one_matching_old_scan_is_not_enough(self):
        # Only one old keyframe saw this room; the others saw something else.
        other = room() + np.array([0.0, 9.0])
        slam, truth = self.slam_with_drift(lambda i, scene: scene if i == 14 else other, True)
        slam._close_loop(40)
        self.assertFalse(any(edge.kind == 'loop' for edge in slam.graph.edges))


if __name__ == '__main__':
    unittest.main()
