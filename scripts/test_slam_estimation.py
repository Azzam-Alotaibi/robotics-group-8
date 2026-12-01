"""Pose and frame regressions for the SLAM estimator."""
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from slam.geometry import between, compose, transform
from slam.graph import residual_jacobians
from slam.io import save_run
from slam.matching import icp
from slam.pipeline import LidarModel, Slam


class SlamEstimationTests(unittest.TestCase):
    def test_corridor_yaw_correction_preserves_encoder_travel(self):
        x = np.linspace(-1.8, 1.8, 100)
        corridor = np.vstack([np.column_stack((x, np.full_like(x, y))) for y in (-1, 1)])
        actual = [0.30, 0.25, 0.0]
        encoder = [0.38, 0.30, 0.12]
        scan = transform(corridor, between(actual, np.zeros(3)))

        for angle in (0.0, 0.73):
            with self.subTest(angle=angle):
                frame = [0.0, 0.0, angle]
                result = icp(scan, transform(corridor, frame), compose(frame, encoder),
                             allow_degenerate=True, min_singular_ratio=0.1)
                self.assertEqual(result.reason, 'matched_partial')
                # Walls fix lateral position and yaw. Encoders alone fix travel.
                np.testing.assert_allclose(between(frame, result.pose),
                                           [encoder[0], actual[1], actual[2]], atol=1e-8)

    def test_corner_constrains_both_translations_and_yaw(self):
        coordinate = np.linspace(-1, 1, 100)
        edge = np.ones_like(coordinate)
        corner = np.vstack((np.column_stack((coordinate, edge)),
                            np.column_stack((edge, coordinate))))
        actual = [0.28, -0.15, 0.24]
        scan = transform(corner, between(actual, np.zeros(3)))
        result = icp(scan, corner, [0.35, -0.10, 0.33])
        self.assertEqual(result.reason, 'matched')
        np.testing.assert_allclose(result.pose, actual, atol=1e-6)

    def test_graph_edge_jacobians_across_heading_wrap(self):
        first = np.array([1.4, -2.0, 3.1])
        second = np.array([0.6, -1.4, -3.0])
        measurement = np.array([0.9, -0.65, 0.15])
        _, jac_first, jac_second = residual_jacobians(first, second, measurement)
        for index, expected in enumerate((jac_first, jac_second)):
            for axis, delta in enumerate(np.eye(3) * 1e-6):
                plus = [first.copy(), second.copy()]
                minus = [first.copy(), second.copy()]
                plus[index] += delta
                minus[index] -= delta
                difference = (residual_jacobians(*plus, measurement)[0]
                              - residual_jacobians(*minus, measurement)[0]) / 2e-6
                np.testing.assert_allclose(expected[:, axis], difference, atol=1e-8)

    def test_same_encoder_motion_has_same_handoff_covariance_between_keyframes(self):
        lidar = LidarModel(np.linspace(-1, 1, 80), 0.1, 4.0, np.zeros(3))
        motion = [0.12, -0.09, 0.13]
        covariances = []
        with tempfile.TemporaryDirectory() as tmp:
            for step, expected_keyframes in ((0.05, 2), (0.30, 1)):
                slam = Slam(lidar, translation_step=step, rotation_step=step)
                slam.update(np.full(80, 2.0), np.zeros(3), 0.0)
                # No returns on the final scan. Both estimates use only encoders.
                slam.update(np.full(80, np.nan), motion, 1.0)
                summary = save_run(slam, Path(tmp) / str(step))
                self.assertEqual(summary['keyframes'], expected_keyframes)
                covariances.append(summary['final_covariance_xytheta'])
        np.testing.assert_allclose(*covariances, atol=1e-12)

    def test_keyframe_limit_allows_retry_of_the_same_scan(self):
        lidar = LidarModel(np.linspace(-1, 1, 80), 0.1, 4.0, np.zeros(3))
        slam = Slam(lidar, max_keyframes=2)
        ranges = np.full(80, 2.0)
        slam.update(ranges, [0, 0, 0], 0)
        slam.update(ranges, [0.1, 0, 0], 1)
        # Samples between keyframes still advance the reported robot pose.
        previous = slam.update(ranges, [0.12, 0, 0], 2)
        with self.assertRaisesRegex(ValueError, 'keyframe limit'):
            slam.update(ranges, [0.2, 0, 0], 3)
        self.assertEqual(slam.samples, 3)
        self.assertEqual(slam.last_timestamp, 2)
        self.assertAlmostEqual(slam.travel, 0.12)
        np.testing.assert_allclose(slam.pose, previous)
        slam.max_keyframes = 3
        slam.update(ranges, [0.2, 0, 0], 3)
        self.assertEqual(len(slam.keyframes), 3)
        self.assertEqual(slam.samples, 4)
        self.assertAlmostEqual(slam.travel, 0.2)


if __name__ == '__main__':
    unittest.main()
