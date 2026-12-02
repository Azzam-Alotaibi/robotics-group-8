"""Exploration must not give up while a cut-off goal still has a known-free way out."""
import sys
import unittest
from unittest.mock import patch
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from localisation import GridMap


def two_rooms(gap_cells):
    """Two free rooms joined by a gap in the dividing wall, 0.2 m cells, nothing unknown."""
    data = np.zeros((20, 40))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    data[:, 20] = 1
    data[10:10 + gap_cells, 20] = 0
    return GridMap(data.tolist(), .2, (0., 0.), require_occupied=False)


def explorer_in_left_room(grid, pose=(2., 2., 0.)):
    explorer = FrontierExplorer()
    explorer.state, explorer.started, explorer.last_refresh = 'exploring', 0., 100.
    explorer.navigator = InspectionMission(grid, pose, spacing_m=2, radius_m=explorer.radius,
                                           allow_start_margin=True)
    return explorer, pose


class CutOffGoalTests(unittest.TestCase):
    def test_explicit_cache_budget_is_bounded_and_validated(self):
        explorer=FrontierExplorer(cache_map_rays=True,map_cache_bytes=1024)
        self.assertEqual(explorer.map_cache.max_bytes,1024)
        for value in (-1,True,1.5):
            with self.subTest(value=value),self.assertRaises(ValueError):
                FrontierExplorer(map_cache_bytes=value)

    def test_body_safe_start_in_long_narrow_corridor_reaches_the_body_planner(self):
        data = np.ones((20, 50))
        data[1:19, 1:12] = 0
        data[1:19, 35:49] = 0
        data[10:13, 12:35] = 0
        data[9:12, 43:45] = -1
        pose = (4.5, 2.3, 0.)
        grid = GridMap(data, .2)
        with self.assertRaises(ValueError):
            InspectionMission(grid, pose, allow_start_margin=True)
        explorer = FrontierExplorer()
        explorer.state = 'exploring'
        with patch('integration.exploration.build_map', return_value={
                'data': data, 'origin_xy_m': [0., 0.]}):
            explorer.update(None, pose, [], [], 0., odometry=pose)
        self.assertEqual(explorer.state, 'exploring')
        self.assertIsNotNone(explorer.target)
        self.assertTrue(explorer.body_route_attempts)
        self.assertFalse(explorer.navigator.escape_path(explorer.navigator.cell(pose[:2]), set()))

    def test_body_start_permission_never_admits_unknown_or_occupied_footprints(self):
        for blocked in (-1., 1.):
            data = np.zeros((20, 50))
            data[9:14, 20:25] = blocked
            with self.subTest(blocked=blocked), self.assertRaises(ValueError):
                InspectionMission(GridMap(data,.2,require_occupied=False), (4.5,2.3,0.),
                                  allow_start_margin=True, allow_body_start=True)

    def test_failed_raw_connected_viewpoints_are_noted_then_exploration_finishes(self):
        grid = two_rooms(3)
        grid.data[9:12, 31:33] = -1
        explorer, pose = explorer_in_left_room(grid)
        blocked = [explorer.navigator.xy(cell).tolist()
                   for _, cell in explorer.frontiers(pose, raw_connected=True)]
        self.assertTrue(blocked)
        explorer.failed = blocked
        explorer.update(None, pose, [], [], 1., odometry=pose)
        explorer.update(None, pose, [], [], 2., odometry=pose)
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'some_frontiers_unreached'))
        self.assertTrue(explorer.unreached)

    def test_unseen_component_is_found_without_a_previous_cut_off_goal(self):
        grid = two_rooms(3)
        grid.data[9:12, 31:33] = -1
        explorer, pose = explorer_in_left_room(grid)
        self.assertFalse(explorer.frontiers(pose))
        self.assertTrue(explorer.frontiers(pose, raw_connected=True))
        before = grid.data.copy()
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(explorer.state, 'exploring')
        self.assertIsNotNone(explorer.target)
        self.assertGreater(explorer.target[0], 4.)
        self.assertEqual(len(explorer.body_route_attempts), 1)
        np.testing.assert_array_equal(grid.data, before)

    def test_unseen_component_behind_a_solid_wall_is_not_a_recovery_goal(self):
        grid = two_rooms(0)
        grid.data[9:12, 31:33] = -1
        explorer, pose = explorer_in_left_room(grid)
        self.assertFalse(explorer.frontiers(pose, raw_connected=True))
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(explorer.state, 'complete')
        self.assertEqual(explorer.body_route_attempts, [])

    def test_gap_is_too_narrow_for_the_inflated_planner_but_known_free(self):
        explorer, pose = explorer_in_left_room(two_rooms(3))
        nav = explorer.navigator
        start, goal = nav.cell(pose[:2]), nav.cell((6., 2.))
        self.assertFalse(nav.plan(start, goal, set()))
        self.assertTrue(nav.raw_guide(start, goal))

    def test_cut_off_goal_is_tried_with_the_body_planner_before_giving_up(self):
        explorer, pose = explorer_in_left_room(two_rooms(3))
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(explorer.state, 'exploring')
        np.testing.assert_allclose(explorer.target, [6.1, 2.1])
        self.assertEqual(explorer.body_route_attempts, [[6.1, 2.1]])

    def test_each_cut_off_goal_gets_one_attempt(self):
        explorer, pose = explorer_in_left_room(two_rooms(3))
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.update(None, pose, [], [], 1., odometry=pose)
        explorer.target = None    # the attempt ran out of time
        explorer.update(None, pose, [], [], 40., odometry=pose)
        explorer.update(None, pose, [], [], 41., odometry=pose)
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'some_frontiers_unreached'))
        self.assertEqual(explorer.unreached, [[6.1, 2.1]])

    def test_goal_behind_a_solid_wall_is_not_attempted(self):
        explorer, pose = explorer_in_left_room(two_rooms(0))
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.update(None, pose, [], [], 1., odometry=pose)
        explorer.update(None, pose, [], [], 2., odometry=pose)
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'some_frontiers_unreached'))
        self.assertEqual(explorer.body_route_attempts, [])

    def test_map_refresh_does_not_drop_a_body_route_attempt(self):
        grid = two_rooms(3)
        explorer, pose = explorer_in_left_room(grid)
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.update(None, pose, [], [], 1., odometry=pose)
        explorer.last_refresh = -1e9
        explorer._refresh = lambda *args: setattr(explorer, 'last_refresh', 9.)
        explorer.update(None, pose, [], [], 9., odometry=pose)
        np.testing.assert_allclose(explorer.target, [6.1, 2.1])
        self.assertEqual(explorer.state, 'exploring')

    def test_cut_off_goal_with_nothing_left_to_see_is_dropped(self):
        explorer, pose = explorer_in_left_room(two_rooms(0))
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.last_refresh = -1e9
        explorer._refresh = lambda *args: setattr(explorer, 'last_refresh', 1.)
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(explorer.disconnected_goals, [])
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'no_reachable_frontiers'))

    def test_cut_off_goal_beside_unknown_space_is_kept(self):
        grid = two_rooms(0)
        grid.data[6:15, 31:39] = -1
        explorer, pose = explorer_in_left_room(grid)
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.last_refresh = -1e9
        explorer._refresh = lambda *args: setattr(explorer, 'last_refresh', 1.)
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(explorer.unreached, [[6.1, 2.1]])
        self.assertEqual(explorer.state, 'exploring')

    def test_cut_off_goal_beside_a_small_sliver_is_dropped(self):
        grid = two_rooms(0)
        grid.data[10, 32] = -1
        explorer, pose = explorer_in_left_room(grid)
        explorer.disconnected_goals = [[6.1, 2.1]]
        explorer.last_refresh = -1e9
        explorer._refresh = lambda *args: setattr(explorer, 'last_refresh', 1.)
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(explorer.disconnected_goals, [])

    def test_raw_connected_sliver_does_not_hold_exploration(self):
        grid = two_rooms(3)
        grid.data[10, 32] = -1
        explorer, pose = explorer_in_left_room(grid)
        self.assertFalse(explorer.frontiers(pose, raw_connected=True))
        explorer.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'no_reachable_frontiers'))
        self.assertEqual(explorer.body_route_attempts, [])

if __name__ == '__main__':
    unittest.main()
