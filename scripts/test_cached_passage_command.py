"""Cached passage velocities must use fresh pose, encoders and lidar."""
from pathlib import Path
from unittest.mock import patch
import json,sys,unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from localisation import GridMap
from slam.geometry import compose
ROOT=Path(__file__).resolve().parent/'fixtures/passage_pose_correction'

class CachedPassageTests(unittest.TestCase):
    def setUp(self):
        self.grid=GridMap.load(ROOT/'map.json');self.frame=json.loads((ROOT/'commands.json').read_text())[1]
        self.ranges=np.full(181,4.);self.angles=np.linspace(-np.pi,np.pi,181)

    def mission(self,pose):
        m=InspectionMission(self.grid,pose,allow_start_margin=True)
        m.target=max(m.remaining,key=lambda cell:np.linalg.norm(m.xy(cell)-np.array(pose[:2])))
        m.passage_velocity=tuple(self.frame['command']);m.last_passage_plan=0.
        track=np.array(self.frame['tracking_pose'])
        m.passage.anchor_pose=track.copy();m.passage.anchor_odometry=np.zeros(3)
        m.passage.current_pose=tuple(track);m.passage.tracking_pose=tuple(track)
        point=m.goal_point(m.target)
        m.passage.path=[(point[0],point[1],0.,.16,'forward')]
        # Keep dynamic target selection outside this cached-command unit test.
        m.observe_obstacles=lambda *args:None;m.proactive_refuge=lambda *args:None
        return m

    def test_new_correction_can_reject_a_command_before_the_next_route_update(self):
        pose=self.frame['estimated_pose'];m=self.mission(pose)
        with patch.object(m.passage,'update',side_effect=AssertionError('Route update is not due')):
            command=m.update(pose,self.ranges,self.angles,None,.064,odometry=np.zeros(3))
        self.assertEqual(command,(0.,0.));self.assertIsNone(m.passage_velocity)
        self.assertFalse(m.passage.path)

    def test_new_live_obstacle_is_not_hidden_by_the_velocity_cache(self):
        pose=self.frame['tracking_pose'];m=self.mission(pose);ranges=self.ranges.copy()
        ranges[np.abs(self.angles)<.1]=.15
        self.assertEqual(m.update(pose,ranges,self.angles,None,.064,odometry=np.zeros(3)),(0.,0.))

    def test_safe_cached_command_does_not_require_another_route_search(self):
        pose=self.frame['tracking_pose'];m=self.mission(pose);expected=m.passage_velocity
        with patch.object(m.passage,'update',side_effect=AssertionError('Do not replan')):
            self.assertEqual(m.update(pose,self.ranges,self.angles,None,.064,odometry=np.zeros(3)),expected)

    def test_current_encoder_increment_updates_the_tracking_safety_pose(self):
        pose=self.frame['tracking_pose'];m=self.mission(pose);odom=np.array([.02,-.01,.03]);seen=[]
        def accept(grid,tracked,*args):seen.append(np.array(tracked));return True
        with patch.object(m.passage,'safe_command',side_effect=accept):
            m.update(pose,self.ranges,self.angles,None,.064,odometry=odom)
        self.assertEqual(len(seen),1)
        np.testing.assert_allclose(seen[0],compose(m.passage.anchor_pose,odom))
        np.testing.assert_allclose(m.passage.current_pose,pose)

    def test_clearance_only_command_without_a_route_anchor_is_checked(self):
        pose=self.frame['tracking_pose'];m=self.mission(pose);m.passage.anchor_pose=None
        m.passage.anchor_odometry=None;m.passage.escape_origin=tuple(pose);m.passage.path=[]
        expected=m.passage_velocity
        self.assertEqual(m.checked_passage_velocity(pose,self.ranges,self.angles,None),expected)

if __name__=='__main__':unittest.main()
