"""Planned tour: one visit order for all points, shorter than nearest-first."""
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


def drive_length(mission, start, order, end):
    cells = [start] + list(order) + [end]
    d = mission.route_distances(cells)
    return sum(d[i, i + 1] for i in range(len(cells) - 1))


def nearest_first(mission, start, cells):
    d = mission.route_distances([start] + list(cells))
    left, order, current = set(range(1, len(cells) + 1)), [], 0
    while left:
        current = min(left, key=lambda j: (d[current, j], j))
        left.discard(current)
        order.append(cells[current - 1])
    return order


class TourStrategyTests(unittest.TestCase):
    def setUp(self):
        self.m = InspectionMission(open_room(), (0.5, 0.5, 0.0), 'tour', spacing_m=0.8)

    def test_tour_visits_every_point_once(self):
        start = self.m.cell((0.5, 0.5))
        order = self.m.tour_order(start, list(self.m.remaining), self.m.home)
        self.assertEqual(sorted(order), sorted(self.m.remaining))

    def test_tour_is_no_longer_than_nearest_first(self):
        start = self.m.cell((0.5, 0.5))
        cells = list(self.m.remaining)
        greedy = nearest_first(self.m, start, cells)
        tour = self.m.tour_order(start, cells, self.m.home)
        self.assertLessEqual(drive_length(self.m, start, tour, self.m.home),
                             drive_length(self.m, start, greedy, self.m.home) + 1e-9)

    def test_route_distance_goes_round_a_wall(self):
        data = np.zeros((40, 60))
        data[[0, -1], :] = 1
        data[:, [0, -1]] = 1
        data[:30, 30] = 1
        m = InspectionMission(GridMap(data, 0.1), (1.0, 1.0, 0.0), 'tour', spacing_m=0.8)
        a, b = m.cell((1.0, 1.0)), m.cell((5.0, 1.0))
        d = m.route_distances([a, b])[0, 1]
        self.assertGreater(d, math.dist(m.xy(a), m.xy(b)) + 2.0)

    def test_choose_target_follows_the_planned_order(self):
        pose = (0.5, 0.5, 0.0)
        first = self.m.choose_target(pose)
        order = sorted(self.m.tour_rank, key=self.m.tour_rank.get)
        self.assertEqual(first, order[0])
        self.assertEqual(self.m.choose_target(pose, order[3:]), order[3])

    def test_parked_points_still_wait_for_the_end(self):
        pose = (0.5, 0.5, 0.0)

        self.m.choose_target(pose)
        first = min(self.m.remaining, key=self.m.tour_rank.get)
        self.m.parked = [first]
        self.assertNotEqual(self.m.choose_target(pose), first)

    def test_point_outside_the_tour_falls_back_to_nearest(self):
        pose = (0.5, 0.5, 0.0)
        self.m.choose_target(pose)
        extra = self.m.cell((4.0, 2.0))
        self.assertEqual(self.m.choose_target(pose, [extra]), extra)


if __name__ == '__main__':
    unittest.main()
