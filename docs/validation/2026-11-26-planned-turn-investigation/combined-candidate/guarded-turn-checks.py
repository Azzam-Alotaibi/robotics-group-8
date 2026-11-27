"""Signed turn metadata and guarded recovery of a recorded long turn."""
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration import footprint_search as body
from localisation import GridMap
from integration.inspection import InspectionMission


class GuardedTurnTests(unittest.TestCase):
    def fixture(self):
        value=json.loads((ROOT/'scripts/fixtures/footprint_repeated_query.json').read_text(encoding='utf-8'))
        return value,GridMap(value['grid'],value['resolution'],value['origin'])

    def start(self):
        value,grid=self.fixture()
        follower=body.FootprintPassage()
        command=follower.update(grid,value['pose'],value['ranges'],value['angles'],value['target'],value['speed'],
            angular_speed=value['angular_speed'],allow_reverse=value['allow_reverse'],allow_clearance_turn=False,allow_planned_turn=True)
        return value,grid,follower,command

    def test_signed_extent_survives_long_turns_and_angle_wrap(self):
        increment=2*math.pi/32
        for yaw in (0.,3.05,-3.05):
            for direction in (-1,1):
                for count in range(1,32):
                    with self.subTest(yaw=yaw,direction=direction,count=count):
                        trail=[(0.,0.,(i*direction)%32,0.) for i in range(1,count+1)]
                        route=body.compact_route(trail,(0.,0.,yaw),increment)
                        self.assertEqual(len(route),1)
                        self.assertAlmostEqual(route[0][5],direction*count*increment)

    def test_opposing_turns_are_not_collapsed_into_a_shortcut(self):
        increment=2*math.pi/32
        route=body.compact_route([(0.,0.,1,0.),(0.,0.,2,0.),(0.,0.,1,0.),(0.,0.,0,0.)],(0.,0.,0.),increment)
        self.assertEqual(len(route),2)
        self.assertAlmostEqual(route[0][5],2*increment)
        self.assertAlmostEqual(route[1][5],-2*increment)

    def test_straight_compression_and_reverse_waypoints_remain(self):
        route=body.compact_route([(.08,0.,0,.1),(.16,0.,0,.1),(.08,0.,0,-.08),(0.,0.,0,-.08)],(1.,2.,0.),2*math.pi/32)
        self.assertEqual([p[4] for p in route],['forward','reverse','reverse'])
        self.assertAlmostEqual(route[0][0],1.16)

    def test_recorded_refused_shortcut_uses_guarded_planned_turn(self):
        value,grid,follower,command=self.start()
        self.assertIsNone(value['expected_follower_command'])
        self.assertIsNotNone(command)
        self.assertEqual(command[0],0.)
        self.assertGreater(command[1],0.)
        self.assertEqual(follower.turn_direction,1.)
        for i in range(1,11):
            self.assertTrue(body.known_footprint(grid,value['pose'][:2],value['pose'][2]+command[1]*.05*i))

    def test_a_chosen_long_turn_does_not_flip_back_to_the_refused_shortcut(self):
        value,grid,follower,command=self.start()
        pose=np.array(value['pose'])
        initial_yaw=pose[2]
        for _ in range(6):
            self.assertIsNotNone(command)
            self.assertEqual(command[0],0.)
            self.assertGreater(command[1],0.)
            pose[2]+=command[1]*.1
            angles=[a-(pose[2]-initial_yaw) for a in value['angles']]
            command=follower.update(grid,pose,value['ranges'],angles,value['target'],value['speed'],
                angular_speed=value['angular_speed'],allow_reverse=value['allow_reverse'],allow_clearance_turn=False,allow_planned_turn=True)

    def test_unknown_map_space_still_refuses_the_planned_turn(self):
        value,grid,follower,command=self.start()
        data=np.full_like(grid.data,-1.)
        data[0,0]=0.;data[-1,-1]=1.
        unknown=GridMap(data,grid.resolution,grid.origin)
        result=follower.update(unknown,value['pose'],value['ranges'],value['angles'],value['target'],value['speed'],
            angular_speed=value['angular_speed'],allow_reverse=value['allow_reverse'],allow_clearance_turn=False,allow_planned_turn=True)
        self.assertIsNone(result)
        self.assertEqual(follower.path,[])
        self.assertIsNone(follower.turn_direction)

    def test_normal_tracking_does_not_enable_a_new_long_turn(self):
        value,grid=self.fixture()
        follower=body.FootprintPassage()
        command=follower.update(grid,value['pose'],value['ranges'],value['angles'],value['target'],value['speed'],
            angular_speed=value['angular_speed'],allow_reverse=value['allow_reverse'],allow_clearance_turn=False)
        self.assertIsNone(command)
        self.assertIsNone(follower.turn_direction)

    def test_legacy_waypoints_do_not_invent_an_unplanned_long_turn(self):
        value,grid,follower,command=self.start()
        follower.path=value['expected_route']
        follower.turn_direction=None
        result=follower.update(grid,value['pose'],value['ranges'],value['angles'],value['target'],value['speed'],
            angular_speed=value['angular_speed'],allow_reverse=value['allow_reverse'],allow_clearance_turn=False,allow_planned_turn=True)
        self.assertIsNone(result)

    def test_inspection_enables_long_turn_only_after_encoder_stagnation(self):
        value=json.loads((ROOT/'scripts/fixtures/inspection_turn_oscillation.json').read_text(encoding='utf-8'))
        for stalled in (False,True):
            with self.subTest(stalled=stalled):
                grid=GridMap(value['grid'],value['resolution'],value['origin'])
                nav=InspectionMission(grid,value['pose'],allow_start_margin=True)
                nav.target=tuple(value['target_cell']);nav.remaining=[nav.target]
                nav.progress_time=8.;nav.translation_progress_time=0. if stalled else 8.5
                nav.motion_progress.anchor=(*value['odometry'][:2],value['odometry'][2]-(.8 if stalled else 0.))
                nav.motion_progress.turn_extent=.8 if stalled else 0.
                nav.guard_blocked=True
                with patch.object(nav.passage,'update',wraps=nav.passage.update) as calls:
                    nav.update(value['pose'],value['ranges'],value['angles'],None,9.,
                               odometry=value['odometry'],allow_reverse=value['allow_reverse'])
                self.assertTrue(calls.called)
                self.assertTrue(all(c.kwargs.get('allow_planned_turn',False)==stalled for c in calls.call_args_list))


if __name__=='__main__':unittest.main(verbosity=2)
