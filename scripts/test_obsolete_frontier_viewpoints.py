"""Recorded stale endpoints must not hide valid, unexplored viewpoints."""
import gzip
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from integration.footprint_search import known_footprint
from localisation import GridMap


class ObsoleteViewpointTests(unittest.TestCase):
    def setUp(self):
        with gzip.open(Path(__file__).parent / 'fixtures/selected_factory_obsolete_viewpoint.json.gz', 'rt') as f:
            self.fixture = json.load(f)
        m = self.fixture['mapping']
        self.pose = self.fixture['pose']
        self.grid = GridMap(m['data'], m['resolution_m'], m['origin_xy_m'])
        self.explorer = FrontierExplorer(linear_speed_m_s=.24, angular_speed_rad_s=.6)
        e = self.explorer
        e.navigator = InspectionMission(self.grid, self.pose, allow_start_margin=True, allow_body_start=True)
        report = self.fixture['explorer']
        e.visited = report['visited_frontiers']
        e.failed = report['failed_frontiers']
        e.body_route_attempts = report['body_route_attempts']
        e.disconnected_goals = report['disconnected_goals']
        e.state = 'exploring'
        e.progress = 10.

    def refresh_update(self):
        e = self.explorer
        with patch.object(e, '_refresh'), patch.object(e.navigator.passage, 'update', return_value=None), \
                patch.object(e, 'observed_scan_turn', return_value=(0., 0.)):
            return e.update(None, self.pose, [], [], 10., .1, odometry=self.pose)

    def test_recorded_obsolete_goal_hides_287_valid_candidates_before_fix(self):
        e = self.explorer
        self.assertEqual(len(e.frontiers(self.pose, raw_connected=True)), 287)
        self.assertTrue(e.still_open(e.disconnected_goals[0]))
        self.assertFalse(e.viewpoint_feasible(e.disconnected_goals[0]))
        self.assertIn(e.disconnected_goals[0], e.body_route_attempts)
        self.assertFalse(e.frontiers(self.pose))

    def test_refresh_replaces_obsolete_pending_goal_without_changing_map(self):
        before = self.grid.data.copy()
        self.refresh_update()
        e = self.explorer
        self.assertEqual(e.state, 'exploring')
        self.assertIsNotNone(e.target)
        self.assertTrue(e.viewpoint_feasible(e.target))
        self.assertGreater(math.dist(e.target, self.fixture['explorer']['disconnected_goals'][0]), 1.)
        np.testing.assert_array_equal(self.grid.data, before)

    def test_active_body_attempt_is_revalidated_on_refresh(self):
        e = self.explorer
        e.target = np.array(e.disconnected_goals[0])
        old = e.target.copy()
        self.assertIn(old.tolist(), e.body_route_attempts)
        self.refresh_update()
        self.assertEqual(e.state, 'exploring')
        self.assertEqual(e.invalidated_goals, 1)
        self.assertGreater(math.dist(e.target, old), 1.)

    def test_valid_but_failed_goal_does_not_hide_other_untried_viewpoints(self):
        e = self.explorer
        point = e.navigator.xy(e.frontiers(self.pose, raw_connected=True)[0][1]).tolist()
        self.assertTrue(e.still_open(point))
        self.assertTrue(e.viewpoint_feasible(point))
        self.assertFalse(e.navigator.plan(e.navigator.cell(self.pose[:2]), e.navigator.cell(point), set()))
        e.disconnected_goals = [point]
        e.body_route_attempts.append(point)
        self.refresh_update()
        self.assertEqual(e.state, 'exploring')
        self.assertIsNotNone(e.target)
        self.assertGreater(math.dist(e.target, point), .65)

    def test_exhausted_disconnected_goals_still_prevent_false_completion(self):
        e = self.explorer
        point = e.navigator.xy(e.frontiers(self.pose, raw_connected=True)[0][1]).tolist()
        e.disconnected_goals = [point]
        e.body_route_attempts.append(point)
        with patch.object(e, 'frontiers', return_value=[]):
            self.refresh_update()
        self.assertEqual((e.state, e.reason), ('incomplete', 'disconnected_frontiers'))

    def test_narrow_body_safe_endpoint_is_not_discarded_by_circle_inflation(self):
        data = np.ones((40, 80))
        data[15:25, 2:78] = 0.
        grid = GridMap(data, .05, (0., 0.))
        point = (2., 1.)
        nav = InspectionMission(grid, [*point, 0.], allow_start_margin=True, allow_body_start=True)
        self.explorer.navigator = nav
        self.assertFalse(nav.is_free(nav.cell(point)))
        self.assertTrue(known_footprint(grid, point, 0.))
        self.assertTrue(self.explorer.viewpoint_feasible(point))
        grid.data[15:25, 2:78] = -1.
        grid.free[:] = False
        self.assertFalse(self.explorer.viewpoint_feasible(point))


if __name__ == '__main__':
    unittest.main()
