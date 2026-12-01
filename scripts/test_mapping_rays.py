import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from slam import LidarModel, build_map


class MappingRayTests(unittest.TestCase):
    def test_hit_and_max_range_in_same_cell_retain_both_observations(self):
        lidar = LidarModel([0, 0, math.pi / 2, math.pi], 0.02, 2.05, np.zeros(3))
        pose = np.array([1.23, 2.56, 0])
        frame = SimpleNamespace(ranges=np.array([2.03, 2.05, 1.1, 1.7]), mapped=True)
        slam = SimpleNamespace(lidar=lidar, keyframes=[frame],
                               graph=SimpleNamespace(poses=[pose]), allow_odometry_mapping=True)

        for mapped in (True, False):
            with self.subTest(mapped=mapped):
                frame.mapped = mapped
                grid = build_map(slam, 0.2)
                endpoints = [[3.26, 2.56], [1.23, 3.66], [-0.47, 2.56]]
                x, y = np.floor((np.array(endpoints) - grid['origin_xy_m']) / 0.2).astype(int).T
                observed = np.asarray(grid['data'])[y, x]
                if mapped:
                    self.assertTrue(np.all(observed > 0.5))
                else:
                    self.assertGreaterEqual(observed[0], 0)
                    self.assertLess(observed[0], 0.5)
                    np.testing.assert_array_equal(observed[1:], -1)


if __name__ == '__main__':
    unittest.main()
