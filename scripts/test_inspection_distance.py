"""Inspection distance follows the wheels, not the filter's correction jumps."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from localisation import GridMap


def open_room(width=60, height=40):
    data = np.zeros((height, width))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    return GridMap(data, 0.1)


ANGLES = np.linspace(-math.pi, math.pi, 360, endpoint=False)
RANGES = np.full(360, 4.0)


class DistanceTests(unittest.TestCase):
    def drive(self, with_odometry):
        m = InspectionMission(open_room(), (1.0, 1.0, 0.0), 'uniform', spacing_m=0.8)
        for k in range(11):
            odometry = (0.1 * k, 0.0, 0.0)
            # the estimate jumps back and forth as scans correct it
            jitter = 0.15 if k % 2 else -0.15
            pose = (1.0 + 0.1 * k, 1.0 + jitter, 0.0)
            m.update(pose, RANGES, ANGLES, 20.0, 0.1 * k,
                     odometry=odometry if with_odometry else None)
        return m.distance

    def test_distance_uses_odometry_when_given(self):
        self.assertAlmostEqual(self.drive(True), 1.0, places=6)

    def test_without_odometry_it_still_sums_the_estimate(self):
        self.assertGreater(self.drive(False), 2.5)


if __name__ == '__main__':
    unittest.main()
