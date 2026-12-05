"""Cost-only trials must preserve graph objectives and optimiser decisions."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from slam.graph import PoseGraph
from slam.geometry import between


class FullAssemblyCostGraph(PoseGraph):
    def cost(self, poses=None):
        return self.linearise(poses, sparse=len(self.poses) > 200)[2]


def graph(cls=PoseGraph, size=12, seed=17):
    rng = np.random.default_rng(seed)
    truth = [np.array([i*.12, .4*np.sin(i*.04), .2*np.sin(i*.03)]) for i in range(size)]
    result = cls()
    result.poses = [truth[0].copy()] + [p+rng.normal(0, [.02, .03, .015]) for p in truth[1:]]
    for i in range(size-1):
        matrix = rng.normal(size=(3, 3))
        information = matrix.T @ matrix * 20
        if i % 7 == 0:
            information[0, :] = information[:, 0] = 0
        result.add_edge(i, i+1, between(truth[i], truth[i+1]), [.1, .1, .1],
                        'scan', information=information)
    for i in range(0, size-4, 11):
        result.add_edge(i, i+4, between(truth[i], truth[i+4])+[.1, -.2, .08],
                        [.04, .04, .03], 'loop')
    return result


class CostEfficiencyTests(unittest.TestCase):
    def test_objective_is_exact_for_dense_sparse_correlated_and_degenerate_constraints(self):
        for seed in range(6):
            value = graph(seed=seed)
            for sparse in (False, True):
                with self.subTest(seed=seed, sparse=sparse):
                    self.assertEqual(value.cost(), value.linearise(sparse=sparse)[2])
                    trial = [p + [0., .3, 2*np.pi-.2] for p in value.poses]
                    self.assertEqual(value.cost(trial), value.linearise(trial, sparse=sparse)[2])

    def test_optimised_poses_are_identical_to_full_trial_assembly(self):
        for size in (12, 205):
            candidate, baseline = graph(size=size), graph(FullAssemblyCostGraph, size=size)
            candidate.optimise(iterations=3)
            baseline.optimise(iterations=3)
            np.testing.assert_array_equal(candidate.poses, baseline.poses)

    def test_empty_and_fixed_single_pose_have_zero_cost(self):
        value = PoseGraph()
        self.assertEqual(value.cost(), 0.)
        value.poses = [np.zeros(3)]
        self.assertEqual(value.cost(), 0.)


if __name__ == '__main__':
    unittest.main()
