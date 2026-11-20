"""Failure-focused tests for exploration, bounded tracking and evaluation."""
import math
import json
import tempfile
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from integration.window_filter import WindowMarkov
from integration.metrics import accessible_regions, detection_metrics, position_rmse, actor_motion_metrics
from localisation import GridMap
from slam.graph import PoseGraph
from slam.matching import icp
from slam.geometry import transform,between
from perception import RoomPerception
from slam import Slam,LidarModel
from slam.mapping import build_map
from integration.motion_guard import guard_motion,clearance
from integration.recovery import ClearanceRecovery


class AutonomyTests(unittest.TestCase):
    def test_refuge_waits_for_a_sustained_measured_route_before_departing(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0))
        m.target=(13,5);m.remaining=[m.target]
        m.holding_cell=(5,5);m.hold_until=0.
        m.dynamic={(9,y):100. for y in range(20)}
        with patch.object(m,'observe_obstacles'):
            self.assertEqual(m.update((1.1,1.1,0),[],[],20.,4.),(0.,0.))
            self.assertIsNotNone(m.holding_cell)
            m.dynamic={}
            self.assertEqual(m.update((1.1,1.1,0),[],[],20.,5.),(0.,0.))
            self.assertIsNotNone(m.holding_cell)
            m.dynamic={(9,y):100. for y in range(20)}
            self.assertEqual(m.update((1.1,1.1,0),[],[],20.,6.),(0.,0.))
            m.dynamic={}
            self.assertEqual(m.update((1.1,1.1,0),[],[],20.,6.5),(0.,0.))
            self.assertEqual(m.update((1.1,1.1,0),[],[],20.,7.1),(0.,0.))
            command=m.update((1.1,1.1,0),[],[],20.,8.6)
        self.assertIsNone(m.holding_cell)
        self.assertGreater(command[0],0.)
        self.assertFalse(m.samples)

    def test_permanently_blocked_refuge_has_a_failure_deadline(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0))
        m.target=(13,5);m.remaining=[m.target]
        m.holding_cell=(5,5);m.hold_until=0.
        m.dynamic={(9,y):100. for y in range(20)}
        with patch.object(m,'observe_obstacles'):
            self.assertEqual(m.update((1.1,1.1,0),[],[],20.,61.),(0.,0.))
        self.assertEqual(m.state,'incomplete')
        self.assertEqual(m.reason,'holding_route_timeout')
        self.assertEqual(len(m.remaining),1)
        self.assertFalse(m.samples)

    def test_side_refuge_need_not_be_wider_than_the_blocked_junction(self):
        data=np.ones((40,50));data[20:30,2:48]=0;data[6:30,20:30]=0
        m=InspectionMission(GridMap(data,.1),(2.25,2.45,0))
        start=m.cell((2.25,2.45));hit=(28,24)
        dynamic={(x,y) for x in range(24,33) for y in range(20,29)
                 if math.dist((x,y),hit)<=3.5}
        m.dynamic_hits={hit:10.}
        path=m.holding_path(start,dynamic)
        self.assertTrue(path)
        self.assertTrue(m.lateral_refuge(start,path[-1]))
        self.assertLess(m.clearance_map[path[-1][1],path[-1][0]]-
                        m.clearance_map[start[1],start[0]],.25)
        self.assertTrue(all(m.is_free(c,dynamic) for c in path))
        self.assertFalse(m.samples)
        self.assertFalse(m.lateral_refuge(start,(22,2)))

    def test_corrected_pose_follows_remaining_route_not_a_past_corner(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[7:10,7:10]=1
        m=InspectionMission(GridMap(data,.2),(.9,.9,0))
        path=([(4,y) for y in range(4,13)]+[(x,12) for x in range(5,13)]+
              [(12,y) for y in range(11,3,-1)])
        self.assertTrue(all(m.is_free(c) for c in path))
        command=m.drive_path(path,(*m.xy((12,12)),-math.pi/2))
        self.assertGreater(command[0],0.)
        self.assertAlmostEqual(command[1],0.,places=7)
        self.assertEqual(path[0],(12,11))

    def test_off_route_pose_correction_replans_before_the_regular_timer(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[7:10,7:10]=1
        m=InspectionMission(GridMap(data,.2),(.9,.9,0))
        m.target=(12,4);m.remaining=[m.target]
        m.path=[(x,4) for x in range(4,13)]
        m.path_anchor=(4,4);m.last_plan=0.
        command=m.update((*m.xy((12,12)),-math.pi/2),[],[],None,.1)
        self.assertGreater(command[0],0.)
        self.assertAlmostEqual(command[1],0.,places=7)
        self.assertEqual(m.last_plan,.1)
        self.assertFalse(m.samples)

    def test_rescan_clears_pending_frontier_only_after_its_route_reconnects(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        nav=InspectionMission(GridMap(data,.2),(1.3,2.1,0))
        e=FrontierExplorer();e.state='exploring';e.disconnected_goals=[[3.7,2.1]]
        def refresh(*args):e.navigator=nav;e.last_refresh=1.
        with patch.object(e,'_refresh',side_effect=refresh),patch.object(e,'frontiers',return_value=[]):
            e.update(None,[1.3,2.1,0],[],[],1.)
        self.assertFalse(e.disconnected_goals)
        self.assertEqual(e.state,'complete')
        self.assertEqual(e.reason,'no_reachable_frontiers')

    def test_live_escape_can_use_a_narrower_but_statically_clear_exit(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(2.1,2.1,0))
        start=(10,10);hit=(11,10)
        dynamic={(x,y) for x in range(8,15) for y in range(7,14)
                 if math.dist((x,y),hit)<=2.1}
        m.dynamic_hits={hit:10.}
        path=m.escape_path(start,dynamic)
        self.assertTrue(path)
        self.assertTrue(all(m.is_free(c) for c in path))
        self.assertNotIn(path[-1],dynamic)
        self.assertTrue(any(m.clearance_map[y,x]<m.clearance_map[start[1],start[0]]
                            for x,y in path))
        distances=[math.dist(c,hit) for c in path]
        self.assertEqual(distances,sorted(distances))

    def test_yielding_prefers_a_mapped_open_bay_over_the_same_narrow_corridor(self):
        data=np.ones((40,50));data[8:16,2:48]=0;data[15:37,14:36]=0
        m=InspectionMission(GridMap(data,.1),(2.15,1.15,0))
        start=m.cell((2.15,1.15));dynamic={(18,y) for y in range(8,16)}
        path=m.holding_path(start,dynamic)
        self.assertTrue(path)
        end=path[-1]
        self.assertGreater(m.xy(end)[1],1.6)
        self.assertGreaterEqual(m.clearance_map[end[1],end[0]]-
                                m.clearance_map[start[1],start[0]],.25)
        self.assertTrue(all(m.is_free(p,dynamic) for p in path))
        self.assertLessEqual(sum(math.dist(a,b)*.1 for a,b in zip(path,path[1:])),3.2)
        self.assertFalse(m.samples)

    def test_map_refresh_reselects_a_clear_but_disconnected_frontier(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[:,12]=1
        nav=InspectionMission(GridMap(data,.2),(1.3,2.1,0))
        e=FrontierExplorer();e.state='exploring';e.target=np.array([3.7,2.1])
        e.progress=0.
        self.assertTrue(nav.is_free(nav.cell(e.target)))
        self.assertFalse(nav.plan(nav.cell((1.3,2.1)),nav.cell(e.target),set()))
        def refresh(*args):e.navigator=nav;e.last_refresh=1.
        with patch.object(e,'_refresh',side_effect=refresh),patch.object(
                e,'frontiers',return_value=[(0.,(8,10))]):
            e.update(None,[1.3,2.1,0],[],[],1.)
            self.assertEqual(e.state,'scanning')
            self.assertEqual(e.disconnected_goals,[[3.7,2.1]])
            e.swept=e.scan_sweep+.01
            e.last_yaw=None
            e.update(None,[1.3,2.1,0],[],[],2.)
        self.assertEqual(e.invalidated_goals,1)
        np.testing.assert_allclose(e.target,nav.xy((8,10)))
        self.assertEqual(e.failed,[])
        self.assertEqual(e.state,'exploring')

    def test_disconnected_map_component_is_not_reported_as_finished_mapping(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[:,12]=1
        nav=InspectionMission(GridMap(data,.2),(1.3,2.1,0))
        e=FrontierExplorer();e.state='exploring';e.target=np.array([3.7,2.1])
        e.route_recovery_views=[[1.3,2.1]]
        def refresh(*args):e.navigator=nav;e.last_refresh=1.
        with patch.object(e,'_refresh',side_effect=refresh),patch.object(e,'frontiers',return_value=[]):
            self.assertEqual(e.update(None,[1.3,2.1,0],[],[],1.),(0.,0.))
        self.assertEqual(e.state,'incomplete')
        self.assertEqual(e.reason,'disconnected_frontiers')
        self.assertFalse(e.failed)

    def test_stalled_staging_prefix_cannot_starve_a_clear_yielding_route(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0))
        m.target=(14,10);m.remaining=[m.target]
        m.dynamic={(x,8):100. for x in range(1,23)}
        m.dynamic[(4,5)]=100.
        start=m.cell((1.1,1.1))
        self.assertFalse(m.plan(start,m.target,set(m.dynamic)))
        self.assertTrue(m.plan(start,m.target,set()))
        self.assertTrue(m.holding_path(start,set(m.dynamic)))
        m.update((1.1,1.1,0),[],[],None,0.)
        self.assertIsNone(m.holding_cell)
        m.update((1.1,1.1,0),[],[],None,4.)
        self.assertIsNotNone(m.holding_cell)
        self.assertEqual(m.backoffs,1)
        self.assertFalse(m.samples)
        self.assertEqual(m.remaining,[(14,10)])

    def test_overlapping_wall_and_live_margins_allow_only_a_joint_clearance_exit(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[:,4]=1
        m=InspectionMission(GridMap(data,.2),(2.1,2.1,0))
        start=(5,10);hit=(5,8)
        dynamic={(x,y) for x in range(3,8) for y in range(6,11)
                 if math.dist((x,y),hit)<=2.1}
        m.dynamic_hits={hit:10.}
        self.assertFalse(m.is_free(start))
        self.assertIn(start,dynamic)
        path=m.escape_path(start,dynamic)
        self.assertTrue(path)
        self.assertEqual(path[0],start)
        self.assertTrue(m.is_free(path[-1],dynamic))
        static=[m.clearance_map[y,x] for x,y in path]
        live=[math.dist(p,hit) for p in path]
        self.assertEqual(static,sorted(static))
        self.assertEqual(live,sorted(live))
        self.assertTrue(all(data[y,x]==0 and (x,y)!=hit for x,y in path))
        self.assertLessEqual((len(path)-1)*.2,.8)
        m.dynamic_hits.clear()
        self.assertFalse(m.escape_path(start,dynamic))

    def test_patrol_span_does_not_hide_a_sleeping_cart_after_yield(self):
        rows=[]
        for i in range(100):
            x=-1+i*.05 if i<41 else 1.
            rows.append({'simulation_time_s':i*.1,'actor_position_m':[x,0,.4],
                         'actor_command_m_s':.15 if i<41 or i>=51 else 0.,
                         'actor_yielding':41<=i<51,'true_pose':{'x_m':3,'y_m':0}})
        result=actor_motion_metrics(rows)
        self.assertTrue(result['patrol_observed'])
        self.assertFalse(result['drive_tracking_verified'])
        self.assertGreater(result['longest_commanded_stall_s'],4.)
        from scripts.report_inspection_experiments import report
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'results.json'
            path.write_text(json.dumps({'scope':'stalled cart regression','planned_pairs':1,
                'dynamic':True,'pairs':[{'layout':0,'seed':0,'state':'evaluated',
                'policies':[{'strategy':s,'state':'incomplete','metrics':{'dynamic_actor':result}}
                            for s in ('uniform','adaptive')]}]}))
            summary=report(path)
            self.assertTrue(summary['dynamic_actor_patrol_observed'])
            self.assertFalse(summary['dynamic_actor_motion_verified'])
        # A resumed patrol passes, while intentional yielding is not a stall.
        for i in range(52,100):rows[i]['actor_position_m'][0]=1-(i-51)*.015
        self.assertTrue(actor_motion_metrics(rows)['drive_tracking_verified'])
        for row in rows:row.pop('actor_command_m_s')
        self.assertIsNone(actor_motion_metrics(rows)['drive_tracking_verified'])

    def test_autonomous_site_boundary_is_physical_and_preserves_the_base_world(self):
        from scripts.prepare_autonomous_world import prepare
        base=ROOT/'worlds/pharmaceutical_plant.wbt'
        original=base.read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'bounded.wbt'
            prepare(base,output,site_size_m=(112,56))
            text=output.read_text()
            self.assertEqual(text.count('name "site_boundary_'),4)
            self.assertIn('translation -56.0 0 .6',text)
            self.assertEqual(base.read_bytes(),original)
            with self.assertRaises(ValueError):prepare(base,output,site_size_m=(math.nan,56))

    def test_waiting_retreat_requires_explicit_context_and_recent_trail(self):
        f=ClearanceRecovery()
        self.assertEqual(f.update([],[],0,0,0,True,0,0,True),(0.,0.,'idle'))
        self.assertEqual(f.update([],[],0,0,1,True,0,0,False,
                                 allow_wait_retreat=True),(0.,0.,'idle'))
        command=f.update([],[],0,0,2,True,0,0,True,allow_wait_retreat=True)
        self.assertEqual(command,(-.08,0.,'waiting_trail_retreat'))
        self.assertEqual(f.update([],[],0,0,3.3,True,0,0,True,
                                  allow_wait_retreat=True),(0.,0.,'idle'))
        self.assertEqual(f.wait_retreat_events,1)
        # Manual stop/sampling immediately revokes the pulse.
        self.assertEqual(f.update([],[],0,0,3.4,True,0,0,True),(0.,0.,'idle'))
        # An obstacle in the rear is still checked by the braking guard.
        g=ClearanceRecovery()
        v,w,state=g.update([.31],[math.pi],0,0,2,True,0,0,True,allow_wait_retreat=True)
        self.assertEqual((v,w),(0.,0.))
        h=ClearanceRecovery()
        for now in (0.,5.,10.,15.):
            command=h.update([],[],0,0,now,True,0,0,True,allow_wait_retreat=True)
        self.assertEqual(command,(0.,0.,'idle'))
        self.assertEqual(h.wait_retreat_events,3)

    def test_robot_can_exit_live_inflation_margin_only_away_from_observed_hits(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0))
        hit=(10,10);start=(9,10)
        dynamic={(x,y) for x in range(8,13) for y in range(8,13)
                 if math.dist((x,y),hit)<=2.1}
        m.dynamic_hits={hit:10.}
        path=m.escape_path(start,dynamic)
        self.assertTrue(path)
        self.assertEqual(path[0],start)
        self.assertNotIn(path[-1],dynamic)
        distances=[math.dist(c,hit) for c in path]
        self.assertEqual(distances,sorted(distances))
        self.assertTrue(all(m.is_free(c) for c in path))
        self.assertLessEqual((len(path)-1)*.2,.8)
        m.dynamic_hits.clear()
        self.assertFalse(m.escape_path(start,dynamic))

    def test_weak_corridor_shape_does_not_create_strong_travel_information(self):
        xs=np.linspace(-3,3,150)
        target=np.concatenate([np.column_stack((xs,1+.005*xs**2)),
                               np.column_stack((xs,-1-.005*xs**2))])
        source=transform(target,between([.6,.12,.03],[0,0,0]))
        match=icp(source,target,[.7,.08,.02],allow_degenerate=True,min_singular_ratio=.1)
        self.assertTrue(match.accepted,match.reason)
        self.assertEqual(match.reason,'matched_partial')
        self.assertLess(abs(np.linalg.eigvalsh(match.information)[0]),1e-6)
        self.assertAlmostEqual(match.pose[0],.7,delta=.02)

    def test_dynamic_holding_point_increases_clearance_without_sampling(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0))
        m.target=(14,5);m.remaining=[m.target]
        m.dynamic={(6,y):100. for y in range(1,23)}
        start=m.cell((1.1,1.1));path=m.holding_path(start,set(m.dynamic))
        self.assertTrue(path)
        self.assertTrue(all(m.is_free(p,m.dynamic) for p in path))
        self.assertLess(path[-1][0],start[0])
        m.update([1.1,1.1,0],[],[],None,0.)
        m.update([1.1,1.1,0],[],[],None,4.)
        self.assertIsNotNone(m.holding_cell)
        at=[*m.xy(m.holding_cell),0.]
        self.assertEqual(m.update(at,[],[],None,5.),(0.,0.))
        self.assertFalse(m.samples)
        self.assertEqual(m.remaining,[(14,5)])

    def test_lost_scan_overlap_reanchors_locally_without_resetting_map_frame(self):
        angles=np.linspace(-1.2,1.2,120)
        model=LidarModel(angles,.06,4.096,np.zeros(3))
        s=Slam(model,loop_closure=False,reanchor_after_keyframes=2)
        first=2+.3*np.sin(angles*5)
        other=3+.2*np.cos(angles*3)
        s.update(first,[0,0,0],1.)
        s.update(other,[5,0,0],2.)
        self.assertEqual(s.reference,0)
        s.update(other,[6,0,0],3.)
        self.assertEqual(s.reference,2)
        self.assertFalse(s.keyframes[-1].mapped)
        self.assertTrue(s.keyframes[-1].status.startswith('reanchor_'))
        s.update(other,[6.1,0,0],4.)
        self.assertTrue(s.keyframes[-1].mapped)
        self.assertEqual(s.reanchors,1)
        self.assertGreater(s.pose[0],5.5)
        np.testing.assert_array_equal(s.graph.poses[0],np.zeros(3))
        self.assertTrue(any(e.kind=='odometry' and e.second==2 for e in s.graph.edges))

    def test_obstructed_candidate_is_deferred_without_fabricating_a_sample(self):
        data=np.zeros((24,24));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0),spacing_m=1.2)
        original=m.candidates
        first=m.remaining[0];blocked=m.xy(first)
        pose=[*m.xy(m.remaining[-1]),0]
        m.dynamic[first]=100.
        m.update(pose,[],[],None,0.)
        self.assertNotEqual(m.target,first)
        self.assertIn(first,m.remaining)
        self.assertEqual(m.target_deferrals,1)
        self.assertEqual(m.candidates,original)
        self.assertFalse(m.samples)

    def test_dynamic_wait_resumes_and_permanent_obstacle_has_a_deadline(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0),dynamic_wait_s=40,max_dynamic_backoffs=0)
        m.target=(12,5);m.remaining=[m.target];m.dynamic={(6,y):100. for y in range(1,19)}
        for t in (0.,20.,35.):self.assertEqual(m.update([1.1,1.1,0],[],[],None,t),(0.,0.))
        self.assertEqual(m.state,'inspecting')
        m.dynamic.clear()
        m.update([1.1,1.1,0],[],[],None,36.)
        self.assertEqual(m.state,'inspecting')
        self.assertEqual(m.progress_time,36.)
        m.dynamic={(6,y):100. for y in range(1,19)}
        m.path=[]
        m.update([1.1,1.1,0],[],[],None,37.)
        m.update([1.1,1.1,0],[],[],None,78.)
        self.assertEqual(m.reason,'dynamic_obstacle_timeout')
        self.assertFalse(m.samples)

    def test_blocked_destination_allows_clear_approach_but_never_false_sampling(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(1.1,1.1,0),max_dynamic_backoffs=0)
        m.target=(12,5);m.remaining=[m.target];m.dynamic[m.target]=100.
        command=m.update([1.1,1.1,0],[],[],None,0.)
        self.assertGreater(command[0],0.)
        self.assertFalse(m.samples)
        self.assertEqual(m.target,(12,5))
        m.update([1.1,1.1,0],[],[],None,61.)
        self.assertEqual(m.reason,'dynamic_obstacle_timeout')

    def test_actor_commands_do_not_substitute_for_observed_movement(self):
        rows=[{'actor_position_m':[0,0,.4],'true_pose':{'x_m':2,'y_m':0}}
              for _ in range(10)]
        self.assertFalse(actor_motion_metrics(rows)['patrol_observed'])
        for r,x in zip(rows,np.linspace(-1,1,10)):r['actor_position_m'][0]=float(x)
        self.assertTrue(actor_motion_metrics(rows)['patrol_observed'])

    def test_report_counts_mapping_contacts_and_retains_missing_policies(self):
        from scripts.report_inspection_experiments import report
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);logs=root/'mapping/logs';logs.mkdir(parents=True)
            (logs/'ground_truth_test.jsonl').write_text(json.dumps(
                {'type':'sample','collision_events':1})+'\n')
            raw={'scope':'test','planned_pairs':2,'pairs':[
                {'layout':0,'seed':0,'state':'evaluated','shared_map':str(logs/'slam_test'),
                 'policies':[{'strategy':'uniform','state':'complete','metrics':{'collisions':0}}]},
                {'layout':1,'seed':0,'state':'mapping_failed','policies':[]}]}
            path=root/'results.json';path.write_text(json.dumps(raw))
            result=report(path)
            self.assertEqual(result['states'],{'complete':1,'no_result':1,'mapping_failed':2})
            self.assertEqual(result['contact_free_completed_runs'],0)
            evaluated=json.loads((root/'evaluated_results.json').read_text())
            metrics=evaluated['pairs'][0]['policies'][0]['metrics']
            self.assertEqual(metrics['collisions'],1)
            self.assertEqual(metrics['inspection_collisions'],0)
            self.assertEqual(json.loads(path.read_text()),raw)

    def test_blocked_frontier_refresh_turn_is_bounded_and_cancellable(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        nav=InspectionMission(GridMap(data,.2),(.9,.9,0))
        e=FrontierExplorer();e.state='exploring';e.navigator=nav
        e.target=np.array([2.5,2.5]);e.progress=0.;e.last_refresh=100.
        with patch.object(nav,'plan',return_value=[]):
            v,w=e.update(None,[.9,.9,0],[],[],1.)
            self.assertEqual(v,0.)
            self.assertLessEqual(abs(w),.25)
            self.assertNotEqual(w,0.)
            self.assertEqual(e.update(None,[.9,.9,0],[],[],26.),(0.,0.))
        e.cancel()
        self.assertEqual(e.update(None,[.9,.9,0],[],[],27.),(0.,0.))
        self.assertEqual(e.summary(27.)['elapsed_s'],26.)

    def test_explicit_start_margin_can_exit_but_never_accepts_unknown(self):
        data=np.zeros((16,16));data[[0,-1],:]=1;data[:,[0,-1]]=1
        grid=GridMap(data,.2)
        with self.assertRaises(ValueError):
            InspectionMission(grid,(.5,1.1,0))
        mission=InspectionMission(grid,(.5,1.1,0),allow_start_margin=True)
        self.assertTrue(mission.plan(mission.home,(6,5),set()))
        data[5,2]=-1
        with self.assertRaises(ValueError):
            InspectionMission(GridMap(data,.2),(.5,1.1,0),allow_start_margin=True)

    def test_measurements_wait_for_settling_and_reset_after_departure(self):
        data=np.zeros((12,12));data[[0,-1],:]=1;data[:,[0,-1]]=1
        m=InspectionMission(GridMap(data,.2),(.9,.9,0))
        at=[*m.xy(m.remaining[0]),0]
        for now in (0,.2,.4,.59):m.update(at,[],[],27,now)
        self.assertFalse(m.readings)
        m.update(at,[],[],27,.6)
        self.assertEqual(len(m.readings),1)
        m.update([at[0]-.4,at[1],0],[],[],27,.7)
        self.assertFalse(m.readings)
        self.assertFalse(m.samples)
        m.update(at,[],[],27,.8)
        m.update(at,[],[],27,1.)
        self.assertFalse(m.readings)

    def test_narrow_aisle_scan_has_a_time_budget_and_records_partial_coverage(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        nav=InspectionMission(GridMap(data,.2),(.9,.9,0))
        e=FrontierExplorer(max_scan_s=1)
        e.update(None,[.9,.9,0],[],[],0)
        def refresh(*args):e.navigator=nav;e.last_refresh=1.1
        with patch.object(e,'_refresh',side_effect=refresh),patch.object(e,'frontiers',return_value=[]):
            e.update(None,[.9,.9,0],[],[],1.1)
        self.assertEqual(e.partial_scans,1)
        self.assertEqual(e.swept,0)
        self.assertNotEqual(e.state,'scanning')

    def test_scan_recovery_can_move_along_a_parallel_wall(self):
        points=[(x/20,.31) for x in range(-30,31)]
        ranges=[math.hypot(x,y) for x,y in points]
        angles=[math.atan2(y,x) for x,y in points]
        f=ClearanceRecovery()
        v,w,state=f.update(ranges,angles,0,.4,5,True,0,0,False,True)
        self.assertEqual(state,'clearance_recovery')
        self.assertGreater(v,0)
        self.assertLessEqual(w,0)
        for t in np.linspace(0,4,80):
            yaw=w*t
            x=v*t if w==0 else v*math.sin(yaw)/w
            y=0 if w==0 else v*(1-math.cos(yaw))/w
            c,s=math.cos(yaw),math.sin(yaw)
            self.assertGreaterEqual(min(clearance(c*(px-x)+s*(py-y),-s*(px-x)+c*(py-y))
                                        for px,py in points),0)

    def test_map_invalidated_goal_is_reselected_not_blacklisted(self):
        data=np.zeros((20,20));data[[0,-1],:]=1;data[:,[0,-1]]=1
        before=InspectionMission(GridMap(data,.2),(.9,.9,0))
        data[8,8]=1
        after=InspectionMission(GridMap(data,.2),(.9,.9,0))
        e=FrontierExplorer();e.state='exploring';e.navigator=before
        e.target=np.array([1.7,1.7])
        def refresh(*args):
            e.navigator=after;e.last_refresh=1
        with patch.object(e,'_refresh',side_effect=refresh),patch.object(e,'frontiers',return_value=[]):
            e.update(None,[.9,.9,0],[],[],1)
        self.assertEqual(e.invalidated_goals,1)
        self.assertFalse(e.failed)
        self.assertEqual(e.state,'complete')

    def test_clearance_recovery_reverses_only_on_a_recent_trail(self):
        points=[(.31,y/20) for y in range(-20,21)]
        ranges=[math.hypot(x,y) for x,y in points]
        angles=[math.atan2(y,x) for x,y in points]
        f=ClearanceRecovery()
        f.update(ranges,angles,0,.5,0,True,0,0,False)
        self.assertEqual(f.update(ranges,angles,0,.5,2,True,0,0,False)[2],'path_blocked')
        v,w,state=f.update(ranges,angles,0,.5,3,True,0,0,True)
        self.assertEqual(state,'clearance_recovery')
        self.assertLess(v,0)
        self.assertEqual(w,0)
        self.assertNotEqual(guard_motion(ranges,angles,v,w)[2],'path_blocked')
        self.assertEqual(f.update(ranges,angles,0,0,3.1,True,0,0,True),(0.,0.,'idle'))

    def test_scan_oscillation_does_not_count_as_a_complete_sweep(self):
        e=FrontierExplorer(scan_sweep_rad=.8)
        for i,yaw in enumerate([0,.1,.2,.1,0,-.1,0,.1,.2,.1,0]*3):
            e.update(None,[0,0,yaw],[],[],i*.1)
        self.assertEqual(e.state,'scanning')
        self.assertAlmostEqual(e.swept,.3)

    def test_turn_only_fallback_still_checks_measured_braking_motion(self):
        points=[(.43,y/20) for y in range(-20,21)]
        ranges=[math.hypot(x,y) for x,y in points]
        angles=[math.atan2(y,x) for x,y in points]
        v,w,state=guard_motion(ranges,angles,.3,.4)
        self.assertEqual(state,'turn_only')
        self.assertEqual(v,0)
        self.assertGreater(w,0)
        v,w,state=guard_motion(ranges,angles,.3,.4,True,.4,0)
        self.assertEqual((v,w,state),(0.,0.,'path_blocked'))

    def test_window_refuses_to_drop_a_separated_mode(self):
        data=np.zeros((80,600));data[[0,-1],:]=1;data[:,[0,-1]]=1
        f=WindowMarkov(GridMap(data,.2),window_m=12)
        f.initialise((25,8,0),.1,.1)
        f.local.belief.fill(0)
        f.local.belief[30,1,18]=.5
        f.local.belief[30,-2,18]=.5
        with self.assertRaisesRegex(RuntimeError,'uncertainty'):
            f.predict(.2,0,0)

    def test_open_space_fallback_clears_without_inventing_obstacle_hits(self):
        angles=np.linspace(-math.pi,math.pi,120,endpoint=False)
        model=LidarModel(angles,.06,4.,np.zeros(3))
        slam=Slam(model,allow_odometry_mapping=True,rotation_step=.1)
        for i in range(5):
            slam.update(np.full(120,4.),[0,0,i*.2],i+1.)
        count=len(slam.keyframes)
        slam.update(np.full(120,4.),[0,0,.8],7.)
        self.assertEqual(len(slam.keyframes),count)
        grid=build_map(slam,.2)
        data=np.array(grid['data'])
        self.assertFalse((data>=.65).any())
        self.assertTrue(((data>=0)&(data<=.35)).any())
        # Exploration may use measured open space. The frozen localisation map
        # still refuses to initialise until occupied landmarks have been seen.
        GridMap(data,.2,grid['origin_xy_m'],require_occupied=False)
        with self.assertRaises(ValueError):
            GridMap(data,.2,grid['origin_xy_m'])

    def test_room_crossing_survives_slam_handoff_and_checkpoint_restore(self):
        history=[]
        correction=np.array([4.,-2.,.3])
        for i,y in enumerate((-1.5,-1.,-.5,0.,.5,1.)):
            pose=np.array([0.,y,math.pi/2])
            observations=[]
            if i<3:
                for mid,x in ((12,-.8),(13,.8)):
                    observations.append({'marker_id':mid,'room':'W01','x':-y,'y':-x,
                                         'yaw':-math.pi,'dist':math.hypot(x,y),
                                         'err':.1,'side_px':60.})
            from slam.geometry import compose
            history.append({'pose':compose(correction,pose).tolist(),'observations':observations})
        p=object.__new__(RoomPerception);p.min_hits=3
        p.restore_history(history)
        self.assertEqual(p.room,'W01')
        self.assertEqual(len(p.marker_map()),2)
        # A fresh controller restores the same state using no simulator data.
        q=object.__new__(RoomPerception);q.min_hits=3
        q.restore_history(history)
        self.assertEqual(q.room,p.room)

    def test_parallel_walls_keep_encoder_direction_without_fake_information(self):
        xs=np.linspace(-3,3,150)
        target=np.concatenate([np.column_stack((xs,np.ones(len(xs)))),
                               np.column_stack((xs,-np.ones(len(xs))))])
        source=transform(target,between([.6,.12,.03],[0,0,0]))
        strict=icp(source,target,[.7,.08,.02])
        self.assertFalse(strict.accepted)
        partial=icp(source,target,[.7,.08,.02],allow_degenerate=True)
        self.assertTrue(partial.accepted,partial.reason)
        self.assertEqual(partial.reason,'matched_partial')
        self.assertAlmostEqual(partial.pose[0],.7,delta=.01)
        self.assertAlmostEqual(partial.pose[1],.12,delta=.005)
        self.assertAlmostEqual(partial.pose[2],.03,delta=.005)
        eigenvalues=np.linalg.eigvalsh(partial.information)
        self.assertLess(abs(eigenvalues[0]),1e-6)
        self.assertGreater(eigenvalues[1],1)

    def test_frontier_does_not_chase_unknown_behind_a_wall(self):
        data=np.full((30,40),-1.)
        data[3:27,3:37]=0
        data[3,:]=data[26,:]=1
        data[:,3]=data[:,36]=1
        nav=InspectionMission(GridMap(data,.2),(2,2,0))
        e=FrontierExplorer();e.navigator=nav
        self.assertFalse(e.frontiers((2,2,0)))

    def test_frontier_detects_open_unknown_boundary_and_never_targets_it(self):
        data=np.full((30,40),-1.)
        data[3:27,3:25]=0
        data[3,:]=data[26,:]=1;data[:,3]=1
        nav=InspectionMission(GridMap(data,.2),(2,2,0))
        e=FrontierExplorer();e.navigator=nav
        goals=e.frontiers((2,2,0))
        self.assertTrue(goals)
        self.assertTrue(all(nav.is_free(p) for _,p in goals))

    def test_window_recenter_keeps_global_pose_and_probability(self):
        data=np.zeros((280,560));data[[0,-1],:]=1;data[:,[0,-1]]=1
        grid=GridMap(data,.2,(-56,-28))
        self.assertGreater(data.size*36,2_000_000)
        f=WindowMarkov(grid,window_m=12,translation_noise=0,rotation_noise=0)
        f.initialise((-40,0,0),.08,.04)
        initial=f.estimate()
        for _ in range(80):
            f.predict(.2,0,0)
        estimate=f.estimate()
        self.assertAlmostEqual(estimate['x_m']-initial['x_m'],16,places=6)
        self.assertGreater(f.recentres,0)
        self.assertLess(f.local.belief.size,200000)
        self.assertAlmostEqual(f.local.belief.sum(),1)
        self.assertLess(f.discarded_mass,1e-6)

    def test_broad_uncertainty_is_rejected_not_silently_cropped(self):
        data=np.zeros((80,600));data[[0,-1],:]=1;data[:,[0,-1]]=1
        f=WindowMarkov(GridMap(data,.2),window_m=12)
        with self.assertRaisesRegex(ValueError,'uncertainty'):
            f.initialise((20,5,0),2,.3)

    def test_sparse_graph_matches_dense_system_and_covariance(self):
        g=PoseGraph()
        for i in range(205):
            g.poses.append(np.array([i*.2,.001*(i%2),0.]))
            if i:
                g.add_edge(i-1,i,[.2,0,0],[.03,.03,.01],'odometry')
        h,b,c=g.linearise()
        sparse,sb,sc=g.linearise(sparse=True)
        np.testing.assert_allclose(h,sparse.toarray(),atol=1e-10)
        np.testing.assert_allclose(b,sb,atol=1e-10)
        self.assertAlmostEqual(c,sc)
        g.optimise()
        self.assertLess(abs(g.poses[-1][1]),1e-4)
        covariance=g.last_covariance()
        self.assertTrue(np.isfinite(covariance).all())
        self.assertTrue((np.linalg.eigvalsh(covariance)>0).all())

    def test_threshold_regions_and_duplicate_detections(self):
        field={'base_temperature_c':20,'threshold_c':25,'hotspots':[
            {'x_m':2,'y_m':2,'peak_rise_c':8,'radius_m':.4}]}
        regions=accessible_regions(field,[0,4,0,4],[],[1,1,0])
        self.assertEqual(len(regions),1)
        samples=[{'position_m':[2,2],'time_s':1,'confirmed_above_threshold':True},
                 {'position_m':[2.1,2],'time_s':2,'confirmed_above_threshold':True},
                 {'position_m':[3.5,3.5],'time_s':3,'confirmed_above_threshold':True}]
        result=detection_metrics(samples,regions,[0,0,0])
        self.assertEqual(result['hotspot_recall'],1)
        self.assertEqual(result['false_positive_clusters'],1)

    def test_rmse_aligns_map_frame_and_interpolates_truth_time(self):
        rows=[{'simulation_time_s':1,'pose_estimate':{'pose':{'x_m':1,'y_m':0}}}]
        truth=[{'simulation_time_s':t,'true_pose':{'x_m':5,'y_m':t+3}} for t in (0,2)]
        self.assertAlmostEqual(position_rmse(rows,truth,[5,3,math.pi/2]),0)


if __name__=='__main__':
    unittest.main(verbosity=2)
