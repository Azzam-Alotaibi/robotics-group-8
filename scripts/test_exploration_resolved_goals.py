"""A goal the robot gave up on only keeps the map incomplete while it still borders unknown space."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from localisation import GridMap

POSE = (2., 2., 0.)


def explorer(unknown_patch=False):
    """One 8 m by 4 m room at 0.2 m cells, optionally with an unseen patch at its far end."""
    data = np.zeros((20, 40))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    if unknown_patch:
        data[9:11, 30:32] = -1
    grid = GridMap(data.tolist(), .2, (0., 0.), require_occupied=False)
    found = FrontierExplorer()
    found.state, found.started, found.last_refresh = 'exploring', 0., 100.
    found.navigator = InspectionMission(grid, POSE, spacing_m=2, radius_m=found.radius,
                                        allow_start_margin=True)
    return found


def goals(found):
    return [list(found.navigator.xy(cell)) for _, cell in found.frontiers(POSE)]


class ResolvedGoalTests(unittest.TestCase):
    def test_failed_goal_in_a_fully_seen_map_no_longer_counts(self):
        # Webots, compact layout 2: one goal timed out, the next viewpoint saw
        # the same corner, and the finished map still came out as incomplete.
        found = explorer()
        found.failed = [[6.1, 2.1]]
        self.assertEqual(found.unresolved(POSE), [])
        found.update(None, POSE, [], [], 1., odometry=POSE)
        self.assertEqual((found.state, found.reason), ('complete', 'no_reachable_frontiers'))
        self.assertEqual(found.summary(1.)['failed_frontiers'], [[6.1, 2.1]])

    def test_failed_goal_beside_unseen_space_is_noted_then_mapping_finishes(self):
        found = explorer(unknown_patch=True)
        open_goals = goals(found)
        self.assertTrue(open_goals)
        found.failed = open_goals            # the robot gave up on every way of seeing the patch
        self.assertEqual(goals(found), [])
        self.assertEqual(found.unresolved(POSE), open_goals)
        found.update(None, POSE, [], [], 1., odometry=POSE)
        self.assertEqual(found.unreached, open_goals)
        found.update(None, POSE, [], [], 2., odometry=POSE)
        self.assertEqual((found.state, found.reason), ('complete', 'some_frontiers_unreached'))
        
    def test_only_the_goals_next_to_what_is_left_are_unresolved(self):
        found = explorer(unknown_patch=True)
        open_goals = goals(found)
        found.failed = [[1.1, 1.1]] + open_goals      # the first one is across the room
        self.assertEqual(found.unresolved(POSE), open_goals)
        self.assertEqual(found.failed[0], [1.1, 1.1])

    def test_no_failures_still_ends_complete(self):
        found = explorer()
        found.update(None, POSE, [], [], 1., odometry=POSE)
        self.assertEqual((found.state, found.reason), ('complete', 'no_reachable_frontiers'))


if __name__ == '__main__':
    unittest.main()
