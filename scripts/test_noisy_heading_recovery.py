"""A steady heading error that noisy scans see with some scatter still gets corrected."""
from pathlib import Path
import math
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from slam.geometry import rotation
from slam.graph import PoseGraph
from slam.manhattan import HeadingPrior


def walls_seen_at(angle):
    """Points of a 6 x 4 m room seen by a robot turned `angle` away from the walls."""
    side = np.linspace(-1, 1, 80)
    walls = np.vstack([np.column_stack((3 * side, np.full_like(side, 2))),
                       np.column_stack((3 * side, np.full_like(side, -2))),
                       np.column_stack((np.full_like(side, 3), 2 * side)),
                       np.column_stack((np.full_like(side, -3), 2 * side))])
    return walls @ rotation(-angle).T


def run(prior, offsets_deg):
    graph = PoseGraph()
    graph.poses.append(np.zeros(3))
    for _ in range(prior.seed_keyframes):
        graph.poses.append(np.zeros(3))
        prior.update(graph, len(graph.poses) - 1, walls_seen_at(0.0))
    for offset in offsets_deg:
        # The robot faces the walls squarely; only its estimate is turned.
        graph.poses.append(np.array([0.0, 0.0, math.radians(offset)]))
        prior.update(graph, len(graph.poses) - 1, walls_seen_at(0.0))
    return prior


class NoisyHeadingRecoveryTests(unittest.TestCase):
    # An 8 degree error seen with up to +-2 degrees of scatter between scans.
    offsets = [8 + 2 * math.sin(1.7 * i) for i in range(40)]

    def test_old_spread_limit_never_corrects_it(self):
        prior = run(HeadingPrior(persist_spread_deg=1.0), self.offsets)
        self.assertEqual(prior.recovered, 0)

    def test_wider_spread_limit_corrects_it(self):
        prior = run(HeadingPrior(persist_spread_deg=5.0), self.offsets)
        self.assertGreater(prior.recovered, 0)

    def test_scattered_large_offsets_are_still_ignored(self):
        # Offsets that jump around by more than the limit look like clutter, not drift.
        scattered = [8 + 6 * math.sin(1.7 * i) for i in range(40)]
        prior = run(HeadingPrior(persist_spread_deg=5.0), scattered)
        self.assertEqual(prior.recovered, 0)


if __name__ == '__main__':
    unittest.main()
