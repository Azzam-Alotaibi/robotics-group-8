"""Factory profile: never squeeze the body through gaps narrower than the margin.

Regression for a factory run on 2 Dec 2026 (scene v4): exploration followed a
body-only route around a pallet into a 0.55 m slot between the pallet and a
wall, then alternated left/right clearance turns for 90 s without net motion
and stopped with exploration_no_motion.
"""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer
from integration.footprint_search import FootprintPassage
from integration.inspection import InspectionMission
from localisation import GridMap


def two_rooms(gap_cells):
    """Two 0.2 m-cell rooms joined by a gap in the dividing wall."""
    data = np.zeros((20, 40))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    data[:, 20] = 1
    data[10:10 + gap_cells, 20] = 0
    return GridMap(data.tolist(), .2, (0., 0.), require_occupied=False)


def explorer(grid, body_routes, pose=(2., 2., 0.)):
    value = FrontierExplorer(body_routes=body_routes)
    value.state, value.started, value.last_refresh = 'exploring', 0., 100.
    value.navigator = InspectionMission(grid, pose, spacing_m=2, radius_m=value.radius,
                                        allow_start_margin=True)
    return value, pose


class MarginLimitedExplorationTests(unittest.TestCase):
    def narrow_gap_with_unknown_beyond(self):
        grid = two_rooms(3)                 # 0.6 m gap: body-only, not inflated-free
        grid.data[9:12, 31:33] = -1
        return grid

    def test_default_keeps_body_route_search_for_narrow_gaps(self):
        value, pose = explorer(self.narrow_gap_with_unknown_beyond(), True)
        value.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(value.state, 'exploring')
        self.assertIsNotNone(value.target)

    def test_cut_off_view_gets_one_body_attempt_then_is_reported(self):
        """An early partial map can make a 1.2 m door look narrower than the
        margin (a v5 run completed at 111 s with most rooms unseen), so a
        cut-off view gets one body-route attempt before being reported."""
        value, pose = explorer(self.narrow_gap_with_unknown_beyond(), False)
        value.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(value.state, 'exploring')
        self.assertTrue(value.body_route_attempts)
        self.assertTrue(value.body_attempt())
        for attempt in range(10):          # each attempt makes no progress
            value._abandon_target()
            value.last_refresh = 100.
            command = value.update(None, pose, [], [], 2. + attempt, odometry=pose)
            if value.state != 'exploring':
                break
        self.assertLess(attempt, 9)
        self.assertEqual((value.state, value.reason), ('complete', 'no_reachable_frontiers'))
        self.assertEqual(command, (0., 0.))
        self.assertTrue(value.summary(2.)['margin_limited_frontiers'])

    def test_wide_gap_is_still_explored_with_the_margin(self):
        grid = two_rooms(6)                 # 1.2 m gap: inflated-free
        grid.data[9:12, 31:33] = -1
        value, pose = explorer(grid, False)
        value.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(value.state, 'exploring')
        self.assertIsNotNone(value.target)

    def test_flag_is_validated(self):
        with self.assertRaises(ValueError):
            FrontierExplorer(body_routes=1)

    def test_failed_reachable_goal_is_retried_a_bounded_number_of_times(self):
        grid = two_rooms(6)
        grid.data[9:12, 31:33] = -1
        value, pose = explorer(grid, False)
        goals = [value.navigator.xy(cell).tolist() for _, cell in value.frontiers(pose)]
        self.assertTrue(goals)
        outcomes = []
        for attempt in range(4):
            value.failed = list(goals)
            value.target = None
            value.last_refresh = 100.   # keep the synthetic map
            value.update(None, pose, [], [], 1. + attempt, odometry=pose)
            outcomes.append(value.state)
            if value.state != 'exploring':
                break
            value.state = 'exploring'
        self.assertEqual(outcomes[:2], ['exploring', 'exploring'])
        self.assertEqual((value.state, value.reason), ('incomplete', 'unresolved_frontiers'))

    def test_live_returns_beside_the_robot_do_not_replace_the_route_with_turns(self):
        """Recorded at 540-590 s in a v5 run: a dynamic-aware plan failed every
        other step, so route turns (-0.6 rad/s) alternated with fallback scan
        turns (+0.3 rad/s) and the explorer stopped with no net motion."""
        grid = two_rooms(6)
        grid.data[9:12, 31:33] = -1
        value, pose = explorer(grid, False)
        value.update(None, pose, [], [], 1., odometry=pose)
        self.assertIsNotNone(value.target)
        nav = value.navigator
        x, y = nav.cell(pose[:2])
        ring = {(x + dx, y + dy): 1e9 for dx in range(-3, 4) for dy in range(-3, 4) if (dx, dy) != (0, 0)}
        nav.observe_obstacles = lambda *args: nav.dynamic.update(ring)
        nav.last_plan = -1e9
        value.path = []
        value.update(None, pose, [], [], 2., odometry=pose)
        self.assertTrue(value.path)

    def test_robot_left_in_a_body_only_pocket_returns_before_finishing(self):
        """Recorded at 3472 s in a v5 run: exploration finished with the robot
        in an alcove reached by a body route, and inspection refused to start
        because the entrance was not reachable with the margin."""
        data = np.zeros((20, 40))
        data[[0, -1], :] = 1; data[:, [0, -1]] = 1
        data[:, 20] = 1; data[10:13, 20] = 0          # 0.6 m gap: body-only
        grid = GridMap(data.tolist(), .2, (-2., -2.), require_occupied=False)   # origin cell (10, 10)
        value, pose = explorer(grid, False, pose=(4.0, 0.0, 0.))   # right room
        value.update(None, pose, [], [], 1., odometry=pose)
        self.assertEqual(value.state, 'exploring')
        self.assertIsNotNone(value.target)
        self.assertLess(value.target[0], 2.0)          # target lies in the entrance room
        self.assertEqual(value.rejoin_attempts, 1)


class ClearanceTurnHysteresisTests(unittest.TestCase):
    def test_chosen_turn_direction_is_kept_while_it_still_helps(self):
        """Contract check for the hysteresis (the corner here does not itself
        reproduce the recorded alternation, which depended on live returns)."""
        # Corner: wall ahead-left and close on the left side.
        data = np.zeros((30, 30)); data[[0, -1], :] = 1; data[:, [0, -1]] = 1
        grid = GridMap(data.tolist(), .1, (0., 0.), require_occupied=False)
        angles = np.linspace(-2., 2., 241)
        def ranges(yaw):
            out = []
            for a in angles:
                hits = []
                for wall, (nx, ny), d in ((1, (0, 1), .35), (2, (1, 0), .6)):
                    c = math.cos(a + yaw) * nx + math.sin(a + yaw) * ny
                    if c > 1e-6: hits.append(d / c)
                out.append(min(hits) if hits else math.inf)
            return out
        planner = FootprintPassage()
        pose = [1.5, 1.5, 0.]
        directions = []
        for _ in range(6):
            turn = planner.clearance_turn(grid, pose, ranges(pose[2]), angles, .6)
            if turn is None: break
            directions.append(1 if turn[1] > 0 else -1)
            pose[2] += turn[1] * .2
        self.assertTrue(directions)
        self.assertEqual(len(set(directions)), 1, directions)


class LongWayTurnTests(unittest.TestCase):
    """Recorded 757-818 s in a v5 run: the short turn towards the route was
    rejected by the full-body map check every other step, so it alternated
    with an opposite fallback turn and the explorer stopped with no motion."""
    def mission(self, long_turns):
        grid = two_rooms(6)
        m = InspectionMission(grid, (2., 2., 0.), spacing_m=2, radius_m=.32, allow_start_margin=True)
        m.long_turns = long_turns
        return m

    def test_blocked_short_turn_commits_to_the_other_way_until_aligned(self):
        from unittest.mock import patch
        m = self.mission(True)
        path = m.plan(m.cell((2., 2.)), m.cell((2., 0.8)), set())   # goal behind-right: short turn is clockwise
        self.assertTrue(path)
        clockwise_blocked = lambda grid, pose, v, w, *a: not (v == 0 and w < 0)
        with patch('integration.inspection.known_command', clockwise_blocked):
            first = m.drive_path(path, (2., 2., 0.))
            self.assertEqual(first[0], 0.); self.assertGreater(first[1], 0.)
        # Even once the short turn is allowed again, keep the committed direction.
        second = m.drive_path(path, (2., 2., .4))
        self.assertGreater(second[1], 0.)

    def test_default_behaviour_is_unchanged(self):
        from unittest.mock import patch
        m = self.mission(False)
        path = m.plan(m.cell((2., 2.)), m.cell((2., 0.8)), set())
        clockwise_blocked = lambda grid, pose, v, w, *a: not (v == 0 and w < 0)
        with patch('integration.inspection.known_command', clockwise_blocked):
            self.assertEqual(m.drive_path(path, (2., 2., 0.)), (0., 0.))


class MarginModeHandoffTests(unittest.TestCase):
    """Factory, route, seed 3 (4 Dec 2026): exploration completed in margin
    mode with the robot 0.27 m from a rack; staging was skipped because a
    reported cut-off view counted as pending, and inspection then timed out
    without moving."""

    def run_case(self, pose, attempted):
        value, pose = explorer(two_rooms(3), False, pose)
        value.disconnected_goals = [[6.3, 2.1]]
        value.body_route_attempts = [[6.3, 2.1]] if attempted else []
        value.failed_body_attempts = int(attempted)
        value.update(None, pose, [], [], 1., odometry=pose, prepare_handoff=True)
        return value

    def test_cramped_finish_is_staged_to_a_clear_spot(self):
        value = self.run_case((0.55, 2.0, 0.), True)
        self.assertEqual(value.state, 'exploring')
        self.assertTrue(value.staging_handoff)
        self.assertTrue(value._handoff_clear(value.navigator.cell(value.target)))

    def test_an_untried_cut_off_view_still_gets_its_body_attempt(self):
        value = self.run_case((0.55, 2.0, 0.), False)
        self.assertFalse(value.staging_handoff)
        self.assertEqual(value.target.tolist(), [6.3, 2.1])

    def test_strict_footprint_rule_is_not_applied_to_a_margin_finish(self):
        # Seed 1 finishes where the strict known-footprint test fails; that
        # rule ended it as no_clear_handoff_position when first extended here.
        import integration.exploration as module
        saved = module.known_footprint
        module.known_footprint = lambda *args: False
        try:
            value = self.run_case((0.55, 2.0, 0.), True)
        finally:
            module.known_footprint = saved
        self.assertNotEqual(value.reason, 'no_clear_handoff_position')
        self.assertEqual(value.state, 'exploring')

    def test_a_clear_finish_completes_at_once(self):
        value = self.run_case((2., 2., 0.), True)
        self.assertEqual((value.state, value.reason), ('complete', 'no_reachable_frontiers'))


if __name__ == '__main__':
    unittest.main()
