"""A snapped or refinement point the robot cannot make progress to is dropped, not fatal."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.inspection import InspectionMission
from localisation import GridMap


def room():
    data = np.zeros((30, 30))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    return GridMap(data, 0.2)


def stuck_mission(extra):
    """A mission whose robot never moves from where it started."""
    pose = (1.5, 1.5, 0.0)
    mission = InspectionMission(room(), pose, spacing_m=1.6, timeout_s=600)
    target = mission.remaining[-1]
    if extra:
        mission.extra_points.add(target)
    # the last point in the list is across the room, so the robot would have to drive there
    mission.remaining.remove(target)
    mission.remaining.insert(0, target)
    return mission, pose, target


def stand_still(mission, pose, seconds, start=0.0):
    now = start
    while now < start + seconds and mission.state == 'inspecting':
        mission.update(pose, [], [], 20.0, now)
        now += 0.1
    return now


class StalledPointTests(unittest.TestCase):
    def test_stalled_grid_point_still_ends_the_mission(self):
        mission, pose, target = stuck_mission(extra=False)
        stand_still(mission, pose, 40)
        self.assertEqual((mission.state, mission.reason), ('incomplete', 'no_navigation_progress'))
        self.assertIn(target, mission.remaining)
        self.assertEqual(mission.abandoned, [])

    def test_stalled_best_effort_point_is_dropped_and_the_rest_carry_on(self):
        mission, pose, target = stuck_mission(extra=True)
        others = [cell for cell in mission.remaining if cell != target]
        now = stand_still(mission, pose, 31.5)
        self.assertEqual(mission.state, 'inspecting')
        self.assertEqual(mission.abandoned, [target])
        self.assertNotIn(target, mission.remaining)
        self.assertEqual(sorted(mission.remaining), sorted(others))
        self.assertEqual(mission.samples, [])
        # the next point is a grid point with a fresh 30 s of its own
        self.assertIn(mission.target, others)
        self.assertGreater(mission.progress_time, 30.0)
        stand_still(mission, pose, 31.5, start=now)
        self.assertEqual((mission.state, mission.reason), ('incomplete', 'no_navigation_progress'))
        self.assertEqual(mission.abandoned, [target])

    def test_dropped_point_is_reported_as_abandoned_not_visited(self):
        mission, pose, target = stuck_mission(extra=True)
        now = stand_still(mission, pose, 31.5)
        summary = mission.summary(now)
        self.assertIn(list(target), summary['abandoned_cells'])
        self.assertEqual(summary['visited'], 0)

    def test_progress_inside_30_s_changes_nothing(self):
        mission, pose, target = stuck_mission(extra=True)
        stand_still(mission, pose, 25)
        self.assertEqual(mission.state, 'inspecting')
        self.assertEqual(mission.target, target)
        self.assertEqual(mission.abandoned, [])

    def test_the_way_home_is_never_dropped(self):
        mission, pose, target = stuck_mission(extra=True)
        mission.state, mission.target = 'returning', mission.home
        mission.extra_points.add(mission.home)
        mission.progress_time = 0.0
        self.assertTrue(mission.no_progress(31.0))
        self.assertEqual((mission.state, mission.reason), ('incomplete', 'no_navigation_progress'))
        self.assertEqual(mission.abandoned, [])


if __name__ == '__main__':
    unittest.main()
