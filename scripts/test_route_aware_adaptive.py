"""Adaptive ordering in multi-room maps must compare drivable routes.

In the factory a straight-line-nearest point is often in the next room, so
straight-line ordering sends the robot round long corridors between rooms.
"""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from localisation.grid_markov import GridMap
from integration.inspection import InspectionMission


def two_rooms():
    """8 m x 4 m at 0.1 m; a wall at x = 4 m with a gap only at the far end."""
    grid = np.zeros((40, 80))
    grid[0, :] = grid[-1, :] = 1
    grid[:, 0] = grid[:, -1] = 1
    grid[:32, 40] = 1          # dividing wall, open for y in 3.2-3.9 m
    return GridMap(grid.tolist(), .1, (0., 0.))


class RouteAwareAdaptiveTests(unittest.TestCase):
    def mission(self, route_distance):
        m = InspectionMission(two_rooms(), (3.6, 0.8, 0.), 'adaptive', spacing_m=.8,
                              radius_m=.32, route_distance=route_distance)
        m.samples = [{'mean_c': 20.0, 'position_m': [3.6, 0.8]}]  # no warmth anywhere
        return m

    def test_point_behind_the_wall_is_not_treated_as_near(self):
        behind, ahead = (48, 8), (16, 8)    # (4.8, 0.8) behind the wall; (1.6, 0.8) open
        m = self.mission(True)
        self.assertEqual(m.choose_target((3.6, 0.8, 0.), [behind, ahead]), ahead)

    def test_default_keeps_the_previous_straight_line_ordering(self):
        behind, ahead = (48, 8), (16, 8)
        m = self.mission(False)
        self.assertEqual(m.choose_target((3.6, 0.8, 0.), [behind, ahead]), behind)

    def test_route_costs_follow_the_gap(self):
        m = self.mission(True)
        costs = m.route_costs((3.6, 0.8, 0.), [(48, 8), (16, 8)])
        self.assertGreater(costs[(48, 8)], 5.0)   # round the wall via y ~ 3.5 m
        self.assertLess(costs[(16, 8)], 2.5)

    def test_only_the_adaptive_policy_receives_refinement_rounds(self):
        for strategy, expected in (('uniform', 0), ('route', 0), ('adaptive', 2)):
            m = InspectionMission(two_rooms(), (3.0, 0.8, 0.), strategy, spacing_m=.8,
                                  radius_m=.32, adaptive_refine_rounds=2)
            self.assertEqual(m.refine_rounds, expected, strategy)
        with self.assertRaises(ValueError):
            InspectionMission(two_rooms(), (3.0, 0.8, 0.), 'adaptive', adaptive_refine_rounds=-1)


if __name__ == '__main__':
    unittest.main()
