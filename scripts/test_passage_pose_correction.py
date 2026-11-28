"""Recorded commands must be safe in both tracking and corrected map poses."""
from pathlib import Path
import json,sys,unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.footprint_search import FootprintPassage
from localisation import GridMap
ROOT=Path(__file__).resolve().parent/'fixtures/passage_pose_correction'

class DualPosePassageTests(unittest.TestCase):
    def setUp(self):
        self.grid=GridMap.load(ROOT/'map.json')
        self.commands=json.loads((ROOT/'commands.json').read_text())
        self.ranges=np.full(181,4.)
        self.angles=np.linspace(-np.pi,np.pi,181)

    def passage(self,frame):
        p=FootprintPassage();p.anchor_pose=np.array(frame['tracking_pose']);p.map_limits={}
        return p

    def test_recorded_tracking_only_acceptance_is_refused_at_corrected_pose(self):
        for frame in self.commands:
            with self.subTest(time_s=frame['time_s']):
                p=self.passage(frame);v,w=frame['command'];track=frame['tracking_pose']
                self.assertTrue(p.safe_command(self.grid,track,self.ranges,self.angles,v,w))
                p.current_pose=frame['estimated_pose']
                self.assertFalse(p.safe_command(self.grid,track,self.ranges,self.angles,v,w))

    def test_agreeing_safe_hypotheses_preserve_the_original_command(self):
        frame=self.commands[0];p=self.passage(frame);p.current_pose=frame['tracking_pose'];v,w=frame['command']
        self.assertTrue(p.safe_command(self.grid,frame['tracking_pose'],self.ranges,self.angles,v,w))

    def test_a_safe_current_pose_does_not_override_an_unsafe_tracking_pose(self):
        frame=self.commands[0];p=self.passage(frame);p.current_pose=frame['tracking_pose'];v,w=frame['command']
        self.assertFalse(p.safe_command(self.grid,frame['estimated_pose'],self.ranges,self.angles,v,w))

    def test_live_obstacle_guard_remains_authoritative_for_both_poses(self):
        frame=self.commands[0];p=self.passage(frame);p.current_pose=frame['tracking_pose']
        ranges=self.ranges.copy();ranges[np.abs(self.angles)<.1]=.15
        self.assertFalse(p.safe_command(self.grid,frame['tracking_pose'],ranges,self.angles,.1,0.))

    def test_route_following_keeps_the_new_measurement_for_safety(self):
        frame=self.commands[1];p=self.passage(frame);track=frame['tracking_pose'];estimate=frame['estimated_pose']
        p.anchor_odometry=np.zeros(3);p.path=[(track[0]+1.,track[1],track[2],.16,'forward')]
        p.update(self.grid,estimate,self.ranges,self.angles,(track[0]+1.,track[1]),.16,odometry=np.zeros(3))
        np.testing.assert_array_equal(p.current_pose,estimate)
        np.testing.assert_allclose(p.tracking_pose,track)

if __name__=='__main__':unittest.main()
