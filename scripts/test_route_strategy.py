import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from localisation import GridMap

START = (1.0, 1.0, 0.0)


def ring():
    """8 m square corridor, 1.9 m wide, around a closed block (0.1 m cells)."""
    data = np.zeros((80, 80))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    data[20:60, 20:60] = 1
    return GridMap(data, 0.1)


def mission(strategy):
    return InspectionMission(ring(), START, strategy, spacing_m=1.0)


def route_length(m):
    """Distance driven if every point is taken in the order the strategy picks."""
    pose, total = np.array(START), 0.0
    while m.remaining:
        target = m.choose_target(pose)
        path = m.plan(m.cell(pose[:2]), target, set())
        total += sum(math.dist(a, b) for a, b in zip(path[:-1], path[1:])) * m.grid.resolution
        pose[:2] = m.xy(target)
        m.remaining.remove(target)
    return total


class RouteStrategyTests(unittest.TestCase):
    def test_same_points_as_uniform(self):
        self.assertEqual(mission('route').candidates, mission('uniform').candidates)

    def test_every_point_is_chosen_once(self):
        m = mission('route')
        expected = sorted(m.candidates)
        pose, chosen = np.array(START), []
        while m.remaining:
            target = m.choose_target(pose)
            chosen.append(target)
            pose[:2] = m.xy(target)
            m.remaining.remove(target)
        self.assertEqual(sorted(chosen), expected)

    def test_shorter_than_rows_around_a_closed_block(self):
        rows, route = route_length(mission('uniform')), route_length(mission('route'))
        self.assertLess(route, 0.6 * rows)

    def test_picks_by_route_not_by_straight_line(self):
        # A wall separates the robot from the point that is nearest in a straight line.
        data = np.zeros((50, 50))
        data[[0, -1], :] = 1
        data[:, [0, -1]] = 1
        data[1:38, 24:26] = 1
        m = InspectionMission(GridMap(data, 0.1), START, 'route', spacing_m=1.0)
        behind_wall, same_side = m.cell((3.05, 1.05)), m.cell((1.05, 2.65))
        self.assertIn(behind_wall, m.reachable)
        self.assertIn(same_side, m.reachable)
        pose = np.array([1.95, 1.05, 0.0])
        self.assertLess(math.dist(m.xy(behind_wall), pose[:2]), math.dist(m.xy(same_side), pose[:2]))
        self.assertEqual(m.choose_target(pose, [behind_wall, same_side]), same_side)

    def test_subset_choice_stays_inside_the_subset(self):
        m = mission('route')
        subset = list(m.remaining[-3:])
        self.assertIn(m.choose_target(np.array(START), subset), subset)

    def test_falls_back_when_the_pose_is_outside_the_map(self):
        m = mission('route')
        self.assertIn(m.choose_target(np.array([-5.0, -5.0, 0.0])), m.remaining)

    def test_unknown_strategy_is_still_rejected(self):
        with self.assertRaises(ValueError):
            mission('spiral')


if __name__ == '__main__':
    unittest.main()
