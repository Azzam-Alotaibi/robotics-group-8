"""Refinement keeps going when the hottest cell of a region was already sampled."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from temperature_mapping.heat_map import build_heat_map, min_distance
from temperature_mapping.refine import refinement_points

THRESHOLD = 25.0
# Compact layout 2, seed 0, uniform order: the robot drove up to a hotspot from
# one side and stopped on its rim. Position and temperature of the stop, then
# of the single readings taken on the way to it.
STOP = ([0.14, -1.84], 25.04)
ON_THE_WAY = [([0.34, -0.89], 20.47), ([0.34, -1.10], 20.80), ([0.34, -1.30], 21.27),
              ([0.24, -1.48], 22.40), ([0.15, -1.66], 23.55)]
# other stops of that run, all at room temperature
ELSEWHERE = [[-1.0, -1.8], [1.4, -1.8], [-1.0, -0.6], [0.2, -0.6], [1.4, -0.6], [-1.0, 0.6], [1.4, 0.6]]


def samples():
    stops = [{'position_m': STOP[0], 'readings_c': [STOP[1]] * 3}]
    stops += [{'position_m': xy, 'readings_c': [20.0] * 3} for xy in ELSEWHERE]
    return stops, [{'position_m': xy, 'readings_c': [t]} for xy, t in ON_THE_WAY]


class SampledPeakTests(unittest.TestCase):
    def setUp(self):
        stops, moving = samples()
        self.stops = np.array([s['position_m'] for s in stops])
        self.heat = build_heat_map(stops + moving, (-2.0, 2.4, -2.9, 1.6), 0.05, 0.1, ambient=20.0)

    def reachable(self, x, y):
        return y > -2.1          # the wall margin starts just past the stop

    def test_the_hottest_reachable_cell_is_the_stop_itself(self):
        mean = np.where(self.heat.support, self.heat.mean, -np.inf)
        mean[self.heat.ys <= -2.1, :] = -np.inf
        r, c = np.unravel_index(np.argmax(mean), mean.shape)
        self.assertLessEqual(min_distance(np.array([self.heat.xs[c], self.heat.ys[r]]), self.stops), 0.2)

    def test_a_point_beside_the_stop_is_still_proposed(self):
        points = refinement_points(self.heat, self.stops, [], THRESHOLD, self.reachable)
        self.assertEqual(len(points), 1)
        gap = min_distance(np.array(points[0]), self.stops)
        self.assertGreater(gap, 0.2)
        self.assertLess(gap, 0.6)

    def test_cells_the_robot_cannot_reach_are_passed_over(self):
        points = refinement_points(self.heat, self.stops, [], THRESHOLD, lambda x, y: self.reachable(x, y) and x < 0)
        self.assertEqual(len(points), 1)
        self.assertLess(points[0][0], 0)

    def test_a_confirmed_stop_ends_refinement_there(self):
        self.assertEqual(refinement_points(self.heat, self.stops, [STOP[0]], THRESHOLD, self.reachable), [])

    def test_nothing_is_proposed_when_every_cell_is_near_a_stop(self):
        self.assertEqual(refinement_points(self.heat, self.stops, [], THRESHOLD, self.reachable, min_gap=10.0), [])


if __name__ == '__main__':
    unittest.main()
