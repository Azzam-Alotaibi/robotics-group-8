"""Own-body returns, turning without progress, and the time budget of best-effort points."""
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from integration.progress import MotionProgress
from integration.robot_geometry import pioneer_clearance
from localisation import GridMap

POSE = (3.0, 3.0, 0.0)


def mission():
    data = np.zeros((60, 60))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    return InspectionMission(GridMap(data, 0.1), POSE, spacing_m=1.0)


class OwnBodyReturnTests(unittest.TestCase):
    def test_return_inside_the_outline_is_ignored(self):
        m = mission()
        self.assertLess(pioneer_clearance(0.19 * math.cos(math.pi / 4), 0.19 * math.sin(math.pi / 4)), 0)
        m.observe_obstacles(POSE, [0.19], [math.pi / 4], 1.0)
        self.assertEqual(m.dynamic_hits, {})
        self.assertEqual(m.dynamic, {})

    def test_return_from_any_side_of_the_body_is_ignored(self):
        m = mission()
        angles = [math.radians(a) for a in (-135, -72, -45, 74, 136, 161)]
        m.observe_obstacles(POSE, [0.16] * len(angles), angles, 1.0)
        self.assertEqual(m.dynamic_hits, {})

    def test_obstacle_just_outside_the_outline_is_kept(self):
        m = mission()
        self.assertGreater(pioneer_clearance(0.45, 0.0), 0)
        m.observe_obstacles(POSE, [0.45], [0.0], 1.0)
        self.assertEqual(list(m.dynamic_hits), [m.cell((3.45, 3.0))])
        self.assertIn(m.cell((3.45, 3.0)), m.dynamic)

    def test_grazing_return_no_longer_blocks_the_way_out(self):
        m = mission()
        goal = m.cell((1.0, 3.0))
        before = m.plan(m.cell(POSE[:2]), goal, set())
        m.observe_obstacles(POSE, [0.19], [math.pi / 4], 1.0)
        self.assertEqual(m.plan(m.cell(POSE[:2]), goal, set(m.dynamic)), before)


class TurnStallTests(unittest.TestCase):
    def swing(self, amplitude):
        """Largest turn extent recorded while the heading swings without the robot moving."""
        progress = MotionProgress()
        for step in range(400):
            progress.observe((1.0, 1.0, amplitude * math.sin(step / 10)))
        return progress.turn_extent

    def test_logged_swing_now_counts_as_a_stall(self):
        self.assertGreater(self.swing(0.52), InspectionMission.turn_stall_extent)

    def test_corrections_up_to_a_third_of_a_radian_stay_below(self):
        self.assertLess(self.swing(0.3), InspectionMission.turn_stall_extent)

    def test_small_heading_corrections_do_not_count(self):
        self.assertLess(self.swing(0.2), InspectionMission.turn_stall_extent)

    def planned_turns(self, amplitude):
        """How often update lets the body planner turn while the heading swings on the spot."""
        m = mission()
        allowed = []
        with patch.object(m.passage, 'update', side_effect=lambda *a, **k: allowed.append(k['allow_planned_turn'])), \
                patch.object(m.passage, 'clearance_turn', return_value=None):
            for step in range(110):
                m.update((POSE[0], POSE[1], amplitude * math.sin(step / 10)), [], [], 20.0, step * 0.128)
        return sum(allowed)

    def test_update_hands_the_logged_swing_to_the_body_planner(self):
        self.assertGreater(self.planned_turns(0.52), 0)

    def test_update_leaves_small_corrections_alone(self):
        self.assertEqual(self.planned_turns(0.2), 0)


class BudgetTests(unittest.TestCase):
    def setUp(self):
        self.m = mission()
        self.point, self.other = self.m.remaining[0], self.m.remaining[1]
        self.m.extra_budget = 90.0

    def head_for(self, cell, start, seconds, step=0.5):
        self.m.target = cell
        now, overdue = start, False
        while now < start + seconds:
            overdue = self.m.extra_point_overdue(cell == self.point, now) or overdue
            now += step
        return now, overdue

    def test_time_spent_elsewhere_is_not_counted(self):
        now, overdue = self.head_for(self.point, 0.0, 2.0)
        self.assertFalse(overdue)
        now, overdue = self.head_for(self.other, now, 200.0)
        self.assertFalse(overdue)
        now, overdue = self.head_for(self.point, now, 60.0)
        self.assertFalse(overdue)
        self.assertLess(self.m.extra_spent[self.point], 63.0)

    def test_runs_out_after_the_budget_of_continuous_trying(self):
        _, overdue = self.head_for(self.point, 0.0, 89.0)
        self.assertFalse(overdue)
        _, overdue = self.head_for(self.point, 89.0, 3.0)
        self.assertTrue(overdue)

    def test_separate_attempts_add_up(self):
        now, _ = self.head_for(self.point, 0.0, 50.0)
        now, _ = self.head_for(self.other, now, 30.0)
        _, overdue = self.head_for(self.point, now, 45.0)
        self.assertTrue(overdue)

    def test_grid_points_have_no_budget(self):
        _, overdue = self.head_for(self.other, 0.0, 500.0)
        self.assertFalse(overdue)
        self.assertEqual(self.m.extra_spent, {})

class LoneVetoTests(unittest.TestCase):
    """A single guard veto with the route still open keeps the target."""

    def setup(self):
        m = mission()
        a, b = m.remaining[0], m.remaining[1]
        m.remaining = [a, b]
        m.target = a
        return m, a, b

    def run_step(self, m, now):
        with patch.object(m, 'passage_candidates', return_value=[]), \
             patch.object(m.passage, 'clearance_turn', return_value=None), \
             patch.object(m, 'holding_path', return_value=[]):
            m.guard_blocked = True
            m.update(POSE, [], [], 20.0, now)

    def test_lone_veto_keeps_the_target(self):
        m, a, _ = self.setup()
        self.run_step(m, 1.0)
        self.assertEqual(m.target, a)
        self.assertEqual(m.target_deferrals, 0)
        self.assertEqual(m.deferral_counts.get(a, 0), 0)
        self.assertEqual(m.kept_after_veto, 1)

    def test_second_veto_soon_after_defers_as_before(self):
        m, a, b = self.setup()
        self.run_step(m, 1.0)
        self.run_step(m, 1.5)
        self.assertEqual(m.target, b)
        self.assertEqual(m.deferral_counts[a], 1)

    def test_vetoes_far_apart_each_keep_the_target(self):
        m, a, _ = self.setup()
        for now in (1.0, 4.0, 7.0):
            self.run_step(m, now)
        self.assertEqual(m.target, a)
        self.assertEqual(m.target_deferrals, 0)

    def test_lone_veto_with_the_route_blocked_still_defers(self):
        m, a, b = self.setup()
        real_plan = m.plan
        # live obstacles close the route to a; the static map still has one
        m.dynamic = {(0, 0): 100.}
        with patch.object(m, 'plan', side_effect=lambda s, g, d: [] if (g == a and d) else real_plan(s, g, d)), \
             patch.object(m, 'observe_obstacles'):
            self.run_step(m, 1.0)
        self.assertEqual(m.target, b)
        self.assertEqual(m.deferral_counts[a], 1)


class DeferralLimitTests(unittest.TestCase):
    def test_two_blocked_points_stop_taking_turns(self):
        m = mission()
        a, b = m.remaining[0], m.remaining[1]
        for step in range(8):
            target = m.target if m.target is not None else m.remaining[0]
            dx, dy = m.xy(target) - np.array(POSE[:2])
            m.update(POSE, [math.hypot(dx, dy)], [math.atan2(dy, dx)], 20.0, 1.0 + 2.0 * step)
        self.assertEqual(m.deferral_counts[a], 3)
        self.assertEqual(m.deferral_counts[b], 3)
        # Both wait at the back of the queue; neither is dropped yet.
        self.assertEqual(m.parked, [a, b])
        self.assertEqual(m.abandoned, [])
        self.assertIn(a, m.remaining)
        self.assertIn(b, m.remaining)
        self.assertNotIn(m.target, (a, b))

    def test_parked_points_wait_until_the_rest_are_done(self):
        m = mission()
        a, b = m.remaining[0], m.remaining[1]
        m.parked = [a]
        m.remaining = [a, b]
        self.assertEqual(m.choose_target(POSE), b)
        m.remaining = [a]
        self.assertEqual(m.choose_target(POSE), a)

    def test_stuck_parked_point_is_dropped_not_the_mission(self):
        m = mission()
        a = m.remaining[0]
        m.parked = [a]
        m.remaining = [a]
        m.target = a
        m.progress_time = 0.0
        self.assertTrue(m.no_progress(31.0))
        self.assertEqual(m.state, 'inspecting')
        self.assertEqual(m.abandoned, [a])
        self.assertEqual(m.remaining, [])
        self.assertIsNone(m.target)

    def test_stuck_ordinary_point_still_ends_the_mission(self):
        m = mission()
        m.target = m.remaining[0]
        m.progress_time = 0.0
        self.assertTrue(m.no_progress(31.0))
        self.assertEqual((m.state, m.reason), ('incomplete', 'no_navigation_progress'))

    def test_blocked_last_parked_point_is_dropped_after_a_wait(self):
        m = mission()
        a = m.remaining[0]
        m.parked = [a]
        m.remaining = [a]
        m.target = a
        dx, dy = m.xy(a) - np.array(POSE[:2])
        ranges, angles = [math.hypot(dx, dy)], [math.atan2(dy, dx)]
        with patch.object(m, 'passage_candidates', return_value=[]), \
             patch.object(m.passage, 'clearance_turn', return_value=None), \
             patch.object(m, 'holding_path', return_value=[]):
            for step in range(30):
                m.update(POSE, ranges, angles, 20.0, 1.0 + step)
                if a not in m.remaining:
                    break
        self.assertEqual(m.abandoned, [a])
        self.assertNotEqual(m.state, 'incomplete')

    def test_point_is_given_up_only_after_a_second_round(self):
        m = mission()
        a = m.remaining[0]
        m.remaining = [a]
        for _ in range(m.max_point_deferrals):
            m.count_deferral(a)
        self.assertEqual(m.parked, [a])
        self.assertIn(a, m.remaining)
        for _ in range(m.max_point_deferrals):
            m.count_deferral(a)
        self.assertEqual(m.abandoned, [a])
        self.assertNotIn(a, m.remaining)
        self.assertEqual(m.parked, [])

    def test_deferred_point_is_kept_while_fresh_points_wait(self):
        m = mission()
        a = m.remaining[0]
        for _ in range(4 * m.max_point_deferrals):
            m.count_deferral(a)
        self.assertEqual(m.abandoned, [])
        self.assertEqual(m.parked, [a])
        self.assertIn(a, m.remaining)

    def test_deferred_point_goes_once_only_parked_points_are_left(self):
        m = mission()
        a, b = m.remaining[0], m.remaining[1]
        m.remaining = [a, b]
        m.parked = [b]
        for _ in range(2 * m.max_point_deferrals):
            m.count_deferral(a)
        self.assertEqual(m.abandoned, [a])

    def test_stuck_parked_point_waits_while_fresh_points_are_left(self):
        # final2_noise: a parked W03 point was given up after one wait while
        # most of the factory was still to do, failing the mandatory check
        m = mission()
        a, b = m.remaining[0], m.remaining[1]
        m.parked = [a]
        m.target = a
        m.last_pose = POSE
        m.progress_time = 0.0
        self.assertTrue(m.no_progress(31.0))
        self.assertEqual(m.state, 'inspecting')
        self.assertEqual(m.abandoned, [])
        self.assertIn(a, m.remaining)
        self.assertIn(a, m.parked)
        self.assertNotEqual(m.target, a)
        self.assertIsNotNone(m.target)

    def test_blocked_parked_point_waits_while_fresh_points_are_left(self):
        m = mission()
        a = m.remaining[0]
        m.parked = [a]
        m.target = a
        # the ordinary deferral budget is used up, so only the parked wait applies
        m.deferrals_since_sample = len(m.remaining)
        dx, dy = m.xy(a) - np.array(POSE[:2])
        ranges, angles = [math.hypot(dx, dy)], [math.atan2(dy, dx)]
        with patch.object(m, 'passage_candidates', return_value=[]), \
             patch.object(m.passage, 'clearance_turn', return_value=None), \
             patch.object(m, 'holding_path', return_value=[]), \
             patch.object(m, 'choose_target', side_effect=lambda pose, cells=None: a if cells is None else cells[0]):
            for step in range(30):
                m.update(POSE, ranges, angles, 20.0, 1.0 + step)
                if m.target != a:
                    break
        self.assertNotEqual(m.target, a)
        self.assertEqual(m.abandoned, [])
        self.assertIn(a, m.remaining)
        self.assertNotEqual(m.state, 'incomplete')

    def test_last_parked_points_each_get_one_more_turn(self):
        m = mission()
        a, b = m.remaining[0], m.remaining[1]
        m.remaining = [a, b]
        m.parked = [a, b]
        m.last_pose = POSE
        m.target = a
        m.progress_time = 0.0
        m.no_progress(31.0)
        self.assertEqual(m.abandoned, [])
        self.assertEqual(m.target, b)
        m.progress_time = 31.0
        m.no_progress(62.0)
        self.assertEqual(m.abandoned, [])
        self.assertEqual(m.target, a)
        m.progress_time = 62.0
        m.no_progress(93.0)
        self.assertEqual(m.abandoned, [a])


if __name__ == '__main__':
    unittest.main()
