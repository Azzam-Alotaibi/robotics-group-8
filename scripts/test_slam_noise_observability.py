"""Noise must not turn a corridor into a confident travel measurement."""
import unittest
from unittest.mock import patch

import numpy as np

from slam.geometry import between, compose, rotation, transform
from slam.matching import icp
from slam.pipeline import LidarModel, Slam


class NoisyObservabilityTests(unittest.TestCase):
    def test_noisy_parallel_walls_remain_weak_in_multiple_orientations(self):
        x = np.linspace(-1.8, 1.8, 100)
        walls = np.vstack([np.c_[x, np.full_like(x, y)] for y in (-1., 1.)])
        actual = np.array([.30, .25, 0.])
        encoder = np.array([.38, .30, .12])
        for noise in (.005, .015):
            for heading in (0., .73, 1.57):
                for seed in range(8):
                    with self.subTest(noise=noise, heading=heading, seed=seed):
                        rng = np.random.default_rng(seed)
                        frame = np.array([0., 0., heading])
                        target = transform(walls+rng.normal(0, noise, walls.shape), frame)
                        source = transform(walls, between(actual, np.zeros(3)))
                        source += rng.normal(0, noise, source.shape)
                        result = icp(source, target, compose(frame, encoder), allow_degenerate=True)
                        self.assertTrue(result.accepted, result.reason)
                        self.assertEqual(result.reason, 'matched_partial')
                        estimate = between(frame, result.pose)
                        self.assertLess(abs(estimate[0]-encoder[0]), .04)
                        self.assertLess(abs(estimate[1]-actual[1]), .015)
                        information = result.information
                        np.testing.assert_allclose(information, information.T, atol=1e-9)
                        values = np.linalg.eigvalsh(information)
                        self.assertGreaterEqual(values[0], -1e-7)
                        self.assertLess(abs(values[0]), 1e-6)
                        # Graph residuals express translation in the second
                        # robot frame, so rotate the corridor tangent into it.
                        tangent = np.r_[rotation(estimate[2]).T @ np.array([1., 0.]), 0.]
                        self.assertLess(float(tangent@information@tangent), .02*values[-1])

    def test_corner_information_retains_geometry_and_correlations(self):
        x = np.linspace(-1., 1., 100)
        corner = np.vstack((np.c_[x, np.ones_like(x)], np.c_[np.ones_like(x), x]))
        actual = np.array([.28, -.15, .24])
        source = transform(corner, between(actual, np.zeros(3)))
        result = icp(source, corner, [.35, -.10, .33])
        self.assertTrue(result.accepted, result.reason)
        np.testing.assert_allclose(result.pose, actual, atol=1e-6)
        self.assertIsNotNone(result.information)
        self.assertTrue(np.isfinite(result.information).all())
        self.assertGreater(np.linalg.eigvalsh(result.information)[0], 0.)
        # An off-centre corner couples heading and translation; independent
        # isotropic confidence would discard these measured correlations.
        self.assertGreater(np.linalg.norm(result.information[:2, 2]), 1.)

    def test_slam_default_uses_noise_tolerant_observability(self):
        lidar = LidarModel(np.linspace(-1., 1., 80), .1, 4., np.zeros(3))
        self.assertEqual(Slam(lidar).observability_ratio, .1)

    def test_online_graph_solve_is_bounded_and_only_runs_on_new_keyframes(self):
        lidar = LidarModel(np.linspace(-1., 1., 80), .1, 4., np.zeros(3))
        estimator = Slam(lidar, loop_closure=False, optimise_every_keyframes=5)
        ranges = np.full(80, 2.)
        with patch.object(estimator.graph, 'optimise', wraps=estimator.graph.optimise) as optimise:
            for index in range(10):
                estimator.update(ranges, [.1*index, 0., 0.], float(index))
            self.assertEqual(optimise.call_count, 2)
            for call in optimise.call_args_list:
                self.assertEqual(call.kwargs, {'iterations': 3})
            estimator.update(ranges, [.9, 0., 0.], 10.)
            self.assertEqual(optimise.call_count, 2)
        self.assertEqual(estimator.online_optimisations, 2)
        np.testing.assert_array_equal(estimator.graph.poses[0], np.zeros(3))

    def test_online_graph_solve_is_optional_and_rejects_bad_intervals(self):
        lidar = LidarModel(np.linspace(-1., 1., 80), .1, 4., np.zeros(3))
        self.assertIsNone(Slam(lidar).optimise_every_keyframes)
        for value in (0, 4, True, 5.5):
            with self.subTest(interval=value), self.assertRaises(ValueError):
                Slam(lidar, optimise_every_keyframes=value)


if __name__ == '__main__':
    unittest.main()
