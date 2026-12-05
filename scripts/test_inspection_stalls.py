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
        self.assertEqual(m.abandoned, [])
        self.assertIn(a,m.remaining)
        self.assertIn(b,m.remaining)
        self.assertNotIn(m.target, (a, b))

    def test_mandatory_points_survive_repeated_deferrals(self):
        m=mission();cell=m.remaining[0]
        for now in range(10):
            m.count_deferral(cell,float(now))
        self.assertIn(cell,m.remaining)
        self.assertEqual(m.abandoned,[])
        self.assertIn(cell,m.candidates)
        self.assertEqual(m.blocked_candidates[cell],39.)
        with self.assertRaises(ValueError):
            m.give_up_point(cell)

    def test_optional_point_may_be_abandoned_after_its_deferral_limit(self):
        m=mission();cell=m.remaining[0];m.extra_points.add(cell)
        for now in range(3):
            m.count_deferral(cell,float(now))
        self.assertNotIn(cell,m.remaining)
        self.assertEqual(m.abandoned,[cell])

    def test_uniform_visits_available_work_before_temporarily_blocked_point(self):
        m=mission();first,second=m.remaining[:2]
        m.blocked_candidates[first]=30.
        self.assertEqual(m.choose_target(POSE),second)
        m.blocked_candidates.clear()
        self.assertEqual(m.choose_target(POSE),first)


if __name__ == '__main__':
    unittest.main()
