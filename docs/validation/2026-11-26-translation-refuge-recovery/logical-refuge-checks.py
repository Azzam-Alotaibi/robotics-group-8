"""Check target-progress deadlines and refusal of uncertified refuge suffixes."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.inspection import InspectionMission
from localisation import GridMap


class LogicalRefugeTests(unittest.TestCase):
    def setUp(self):
        data=np.zeros((50,50));data[[0,-1],:]=1.;data[:,[0,-1]]=1.
        self.pose=(2.05,2.05,0.)
        self.m=InspectionMission(GridMap(data,.1),self.pose,spacing_m=1.)
        m=self.m
        m.target=(35,20);m.refuge_target=(m.state,m.target)
        m.dynamic_hits={(25,25):100.};m.dynamic={(25,25):100.}
        m.refuge_route_since=0.;m.logical_progress_time=0.
        m.translation_progress_time=0.
        m.logical_best_distance=math.dist(self.pose[:2],m.goal_point(m.target))

    def attempt(self,pose,now):
        m=self.m;m.encoder_progress_time=now
        with patch.object(m,'plan',side_effect=lambda start,goal,live:[] if live else [start,goal]), \
             patch.object(m,'holding_path',return_value=[(20,20),(21,20)]), \
             patch.object(m,'begin_holding',return_value=(.1,0.)):
            return m.proactive_refuge(pose,now)

    def test_turning_can_yield_only_after_thirty_seconds_of_goal_nonprogress(self):
        self.assertIsNone(self.attempt(self.pose,29.))
        self.assertEqual(self.attempt(self.pose,30.),(.1,0.))

    def test_logical_nonprogress_cannot_preempt_a_productive_detour(self):
        self.m.translation_progress_time=29.5
        self.assertIsNone(self.attempt(self.pose,30.))
        self.assertEqual(self.m.proactive_backoffs,0)

    def test_logical_nonprogress_can_yield_after_translation_stops(self):
        self.m.translation_progress_time=28.
        self.assertEqual(self.attempt(self.pose,30.),(.1,0.))

    def test_real_approach_resets_logical_deadline_despite_a_blocked_grid_route(self):
        self.assertIsNone(self.attempt((2.2,2.05,0.),30.))
        self.assertEqual(self.m.logical_progress_time,30.)

    def test_new_target_does_not_inherit_previous_target_timeout(self):
        self.m.target=(35,25)
        self.assertIsNone(self.attempt(self.pose,50.))
        self.assertEqual(self.m.logical_progress_time,50.)
        self.assertEqual(self.m.refuge_target,(self.m.state,self.m.target))

    def test_staging_prefix_without_global_live_clear_suffix_cannot_release(self):
        m=self.m
        with patch.object(m,'plan',return_value=[]), \
             patch.object(m,'raw_guide',return_value=[(20,20),m.target]), \
             patch.object(m,'passage_candidates',return_value=[np.array([2.5,2.05])]), \
             patch.object(m.passage,'update') as follower:
            self.assertFalse(m.refuge_body_route(self.pose,[],[],5.,None,False))
            follower.assert_not_called()

    def test_stale_stationary_route_is_recertified_before_release(self):
        m=self.m;m.last_passage_plan=0.
        m.passage.path=[(2.5,2.05,0.,.1,'forward')]
        m.passage_velocity=(.1,0.)
        with patch.object(m,'plan',return_value=[]),patch.object(m,'raw_guide',return_value=[]):
            self.assertFalse(m.refuge_body_route(self.pose,[],[],.51,None,False))
        self.assertEqual(m.passage.path,[])
        self.assertIsNone(m.passage_velocity)


if __name__=='__main__':unittest.main(verbosity=2)
