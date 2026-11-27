"""Check refuge release hysteresis and full-body route requirements."""
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.inspection import InspectionMission
from localisation import GridMap

class RefugeReleaseTests(unittest.TestCase):
    def setUp(self):
        data = np.zeros((50, 50))
        data[[0,-1],:] = 1
        data[:,[0,-1]] = 1
        self.pose = (2.05, 2.05, 0.)
        self.m = InspectionMission(GridMap(data, .1), self.pose, spacing_m=1.)
        self.m.target = self.m.remaining[0]

    def body_route(self, *args):
        self.m.passage.path = [(2.5, 2.05, 0., .1, 'forward')]
        self.m.passage_goal = np.array([2.5, 2.05])
        self.m.passage_velocity = (.1, 0.)
        self.m.last_passage_plan = args[3]
        return True

    def test_full_body_release_requires_two_seconds_and_retains_measurement(self):
        m = self.m
        m.holding_cell = m.cell(self.pose[:2])
        m.hold_until = 1.
        target, remaining = m.target, m.remaining[:]
        with patch.object(m, 'plan', return_value=[]), patch.object(m, 'refuge_body_route', side_effect=self.body_route):
            self.assertEqual(m.update(self.pose, [], [], None, 5.), (0., 0.))
            self.assertEqual(m.update(self.pose, [], [], None, 6.), (0., 0.))
            self.assertEqual(m.update(self.pose, [], [], None, 7.01), (.1, 0.))
        self.assertIsNone(m.holding_cell)
        self.assertEqual(m.body_refuge_releases, 1)
        self.assertEqual((m.target, m.remaining), (target, remaining))
        self.assertFalse(m.samples)

    def test_clearance_turn_without_a_body_route_does_not_release(self):
        m = self.m
        with patch.object(m, 'plan', return_value=[m.cell(self.pose[:2]), m.target]), \
                patch.object(m.passage, 'update', return_value=(0., .1)) as update:
            self.assertFalse(m.refuge_body_route(self.pose, [], [], 5., None, False))
            self.assertFalse(update.call_args.kwargs['allow_clearance_turn'])

    def test_a_new_blockage_restarts_the_two_second_clearance_interval(self):
        m = self.m
        m.holding_cell = m.cell(self.pose[:2])
        m.hold_until = 1.
        m.holding_clear_since = 5.
        with patch.object(m, 'plan', return_value=[]), patch.object(m, 'refuge_body_route', return_value=False):
            self.assertEqual(m.update(self.pose, [], [], None, 6.9), (0., 0.))
        self.assertIsNone(m.holding_clear_since)
        self.assertIsNotNone(m.holding_cell)

    def test_expired_backoff_budget_cannot_preempt_an_active_route(self):
        m = self.m
        m.dynamic_hits = {(25, 25): 20.}
        m.backoffs_since_sample = m.max_backoffs
        m.passage.path = [(2.5, 2.05, 0., .1, 'forward')]
        before = m.passage.path[:]
        self.assertIsNone(m.proactive_refuge(self.pose, 10.))
        self.assertEqual(m.passage.path, before)
        self.assertEqual(m.backoffs, 0)

    def test_productive_encoder_motion_prevents_early_refuge(self):
        m = self.m
        m.dynamic_hits = {(25, 25): 20.}
        m.dynamic = {(25, 25): 20.}
        m.refuge_target = (m.state, m.target)
        m.refuge_route_since = 0.
        m.encoder_progress_time = 9.5
        with patch.object(m, 'plan', side_effect=lambda start, goal, live: [] if live else [start, goal]), \
                patch.object(m, 'holding_path') as holding:
            self.assertIsNone(m.proactive_refuge(self.pose, 10.))
            holding.assert_not_called()

    def test_stagnant_encoders_allow_an_existing_safe_refuge(self):
        m = self.m
        m.dynamic_hits = {(25, 25): 20.}
        m.dynamic = {(25, 25): 20.}
        m.refuge_target = (m.state, m.target)
        m.refuge_route_since = 0.
        m.encoder_progress_time = 7.
        with patch.object(m, 'plan', side_effect=lambda start, goal, live: [] if live else [start, goal]), \
                patch.object(m, 'holding_path', return_value=[(20,20),(21,20)]), \
                patch.object(m, 'begin_holding', return_value=(.1,0.)):
            self.assertEqual(m.proactive_refuge(self.pose, 10.), (.1,0.))

    def test_map_distance_progress_cannot_reset_encoder_stagnation(self):
        m = self.m
        m.observe_navigation_motion((0.,0.,0.), 0.)
        m.progress_time = 99.
        m.observe_navigation_motion((0.,0.,0.), 3.)
        self.assertEqual(m.encoder_progress_time, 0.)
        m.observe_navigation_motion((.05,0.,0.), 4.)
        self.assertEqual(m.encoder_progress_time, 4.)
        m.observe_navigation_motion((.05,0.,.2), 5.)
        self.assertEqual(m.encoder_progress_time, 5.)

if __name__ == '__main__':
    unittest.main(verbosity=2)
