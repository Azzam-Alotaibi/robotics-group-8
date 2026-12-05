"""Best-effort points: the time allowed grows with the drive to them, and a
refinement point given up on is not offered again.

Factory adaptive run 2026-12-03: the refinement point 0.11 m from a hidden
hotspot lay 6.75 m from the last grid point. The fixed 90 s budget ran out with
the robot 0.6 m short, and the second round chose the same cell and dropped
it at once, so the hotspot stayed unconfirmed.
"""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from integration.inspection import InspectionMission
from localisation import GridMap

POSE = (0.5, 0.5, 0.0)


def mission():
    data = np.zeros((60, 60))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    return InspectionMission(GridMap(data, 0.1), POSE, spacing_m=1.0)


def stop(xy, temperature):
    return {'position_m': list(xy), 'readings_c': [temperature] * 3, 'mean_c': temperature,
            'confirmed_above_threshold': temperature >= 25.0, 'refinement': False}


class AllowanceTests(unittest.TestCase):
    def setUp(self):
        self.m = mission()
        self.m.extra_budget = 90.0
        self.near = self.m.cell((0.9, 0.5))
        self.far = self.m.cell((5.0, 5.0))

    def test_without_a_pose_the_budget_is_unchanged(self):
        self.assertEqual(self.m.extra_allowance_for(self.far, None), 90.0)

    def test_allowance_covers_twice_the_drive_time(self):
        allowance = self.m.extra_allowance_for(self.far, POSE)
        route = self.m.route_costs(POSE, [self.far])[self.far]
        self.assertGreaterEqual(route, math.dist(POSE[:2], self.m.xy(self.far)) - 0.1)
        self.assertAlmostEqual(allowance, 90.0 + 2 * route / self.m.linear_speed)

    def test_a_far_point_gets_more_time_than_a_near_one(self):
        self.assertGreater(self.m.extra_allowance_for(self.far, POSE),
                           self.m.extra_allowance_for(self.near, POSE) + 60.0)

    def test_allowance_is_fixed_when_the_robot_first_sets_off(self):
        first = self.m.extra_allowance_for(self.far, POSE)
        self.assertEqual(self.m.extra_allowance_for(self.far, (4.9, 4.9, 0.0)), first)

    def test_still_runs_out_on_a_point_it_cannot_reach(self):
        self.m.target = self.far
        allowance = self.m.extra_allowance_for(self.far, POSE)
        now, overdue = 0.0, False
        while now < allowance + 2.0 and not overdue:
            overdue = self.m.extra_point_overdue(True, now, POSE)
            now += 0.5
        self.assertTrue(overdue)
        self.assertLess(now, allowance + 2.0)


class NoRepeatTests(unittest.TestCase):
    def setUp(self):
        self.m = mission()
        self.m.remaining = []
        cool = [(x + 0.5, y + 0.5) for x in range(0, 6, 1) for y in range(0, 6, 1)
                if math.dist((x + 0.5, y + 0.5), (3.0, 3.0)) > 1.2]
        # warm rim reading 0.6 m from a hotspot centred at (3, 3)
        self.m.samples = [stop(xy, 20.0) for xy in cool] + [stop((3.0, 2.4), 24.7)]
        self.m.visited = {self.m.cell(s['position_m']) for s in self.m.samples}

    def test_a_point_is_proposed_near_the_warm_reading(self):
        cells = self.m.refinement_targets()
        self.assertEqual(len(cells), 1)
        self.assertLess(math.dist(self.m.xy(cells[0]), (3.0, 2.4)), 1.0)

    def test_after_giving_up_a_different_cell_is_offered(self):
        first = self.m.refinement_targets()[0]
        self.m.abandoned.append(first)
        again = self.m.refinement_targets()
        self.assertEqual(len(again), 1)
        self.assertNotEqual(again[0], first)


if __name__ == '__main__':
    unittest.main()
