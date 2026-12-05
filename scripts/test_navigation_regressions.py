"""Cross-grid doorway and motion-ownership regressions; no simulator truth input."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
from types import SimpleNamespace
import json
import tempfile
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.exploration import FrontierExplorer
from integration.footprint_search import known_command, known_footprint, map_escape_limits
from integration.inspection import InspectionMission
from integration.progress import MotionProgress
from integration.recovery import ClearanceRecovery
from integration.robot_geometry import pioneer_clearance
from localisation import GridMap
from integration.safety_scan import body_observations
from integration.motion_guard import guard_motion
from slam import LidarModel,Slam
from slam.mapping import build_map


def doorway_grid(resolution,phase):
    """Conservatively rasterise a measured 1.14 m opening between two rooms.

    Cell areas intersecting either wall are occupied. A few centimetres of
    measured endpoint spread relative to a 1.2 m doorway must not require
    erasing a wall cell or reducing the configured 0.32 m safety radius.
    """
    size=math.ceil(4/resolution)
    origin=np.array([-2.+phase,-2.+phase])
    yy,xx=np.indices((size,size))
    xa=origin[0]+xx*resolution;xb=xa+resolution
    ya=origin[1]+yy*resolution;yb=ya+resolution
    wall=(ya<.2-1e-9)&(yb>1e-9)&((xa<-.57-1e-9)|(xb>.57+1e-9))
    data=wall.astype(float);data[[0,-1],:]=1;data[:,[0,-1]]=1
    return GridMap(data,resolution,origin)


class NavigationRegressions(unittest.TestCase):
    def test_clearance_preference_remains_a_cost_inside_a_narrow_aisle(self):
        start, goal = (5, 4), (26, 4)
        for height, has_wider_route in ((18, True), (9, False)):
            with self.subTest(height=height):
                walls = np.zeros((height, 32))
                walls[[0, -1], :] = walls[:, [0, -1]] = 1.
                grid = GridMap(walls, .1)
                pose = (.55, .45, 0.)
                original = InspectionMission(grid, pose, radius_m=.32)
                preferred = InspectionMission(grid, pose, radius_m=.32, prefer_static_clearance=True)
                straight = original.plan(start, goal, set())
                self.assertEqual(straight, [(x, 4) for x in range(5, 27)])
                path = preferred.plan(start, goal, set())
                self.assertEqual((path[0], path[-1]), (start, goal))
                self.assertEqual(any(y > 4 for _, y in path), has_wider_route)
                self.assertTrue(all(preferred.is_free(cell) for cell in path))

    def test_handoff_drives_clear_of_wall_then_rechecks_frontiers(self):
        data = np.zeros((30, 30))
        data[:, 4] = 1.
        grid = GridMap(data, .1)
        pose = np.array([.75, 1.45, -math.pi/2])
        nav = InspectionMission(grid, pose, allow_start_margin=True)
        explorer = FrontierExplorer()
        explorer.state, explorer.navigator, explorer.last_refresh = 'exploring', nav, 0.
        self.assertTrue(known_footprint(grid, pose[:2], pose[2]))
        self.assertFalse(nav.comfortable(nav.cell(pose[:2])))
        with patch('integration.exploration.build_map',
                   return_value={'data': data, 'origin_xy_m': [0., 0.]}):
            for tick in range(500):
                v, w = explorer.update(None, pose, [3.5], [0.], tick*.05, .1,
                                       odometry=pose.copy(), prepare_handoff=True)
                if tick == 0:
                    self.assertTrue(explorer.staging_handoff)
                pose += .05*np.array([v*math.cos(pose[2]), v*math.sin(pose[2]), w])
                if explorer.state != 'exploring':
                    break
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'no_reachable_frontiers'))
        self.assertTrue(nav.comfortable(nav.cell(pose[:2])))
        self.assertEqual(explorer.visited, [])
        np.testing.assert_allclose(explorer.handoff_position, pose[:2])
        self.assertGreater(explorer.last_refresh, 0.)

    def test_handoff_staging_only_follows_genuine_frontier_exhaustion(self):
        data = np.zeros((30, 30))
        data[:, 4] = 1.
        for x, failed, disconnected, state, reason in [
            (1.45, [], [], 'complete', 'no_reachable_frontiers'),
            (.75, [[1., 2.]], [], 'incomplete', 'unresolved_frontiers'),
            (.75, [], [[1., 2.]], 'incomplete', 'disconnected_frontiers'),
        ]:
            with self.subTest(reason=reason):
                pose = (x, 1.45, -math.pi/2)
                explorer = FrontierExplorer()
                explorer.navigator = InspectionMission(GridMap(data, .1), pose, allow_start_margin=True)
                explorer.state, explorer.last_refresh = 'exploring', 0.
                explorer.failed, explorer.disconnected_goals = failed, disconnected
                # The cut-off goal has already had its one body-planner try, and the
                # failed goal still has unexplored space beside it.
                explorer.body_route_attempts = list(disconnected)
                with patch.object(explorer, 'unresolved', return_value=list(failed)):
                    self.assertEqual(explorer.update(None, pose, [], [], 0., .1, prepare_handoff=True), (0., 0.))
                self.assertEqual((explorer.state, explorer.reason), (state, reason))
                self.assertIsNone(explorer.handoff_position)

    def test_failed_goal_seen_from_elsewhere_still_gets_handoff_staging(self):
        data = np.zeros((30, 30))
        data[:, 4] = 1.
        pose = (.75, 1.45, -math.pi/2)
        explorer = FrontierExplorer()
        explorer.navigator = InspectionMission(GridMap(data, .1), pose, allow_start_margin=True)
        explorer.state, explorer.last_refresh = 'exploring', 0.
        explorer.failed = [[1., 2.]]
        explorer.update(None, pose, [3.5], [0.], 0., .1, prepare_handoff=True)
        self.assertEqual(explorer.state, 'exploring')
        self.assertTrue(explorer.staging_handoff)

    def test_narrow_aisle_handoff_requires_only_the_current_footprint_if_staging_unavailable(self):
        data = np.ones((30, 40))
        data[10:19, :] = 0.
        for y, expected in [(1.45, ('complete', 'no_reachable_frontiers')),
                            (1.05, ('incomplete', 'no_clear_handoff_position'))]:
            with self.subTest(y=y):
                pose = (1.45, y, 0.)
                explorer = FrontierExplorer()
                explorer.navigator = InspectionMission(GridMap(data, .1), pose, allow_start_margin=True)
                explorer.state, explorer.last_refresh = 'exploring', 0.
                self.assertEqual(explorer.update(None, pose, [], [], 0., .1, prepare_handoff=True), (0., 0.))
                self.assertEqual((explorer.state, explorer.reason), expected)
                self.assertEqual(explorer.failed, [])

    def test_stalled_optional_staging_is_not_retried_or_counted_as_failed_frontier(self):
        data = np.zeros((30, 30))
        data[:, 4] = 1.
        pose = (.75, 1.45, -math.pi/2)
        for elapsed, last_progress in [(26., 0.), (30., 29.)]:
            with self.subTest(elapsed=elapsed):
                explorer = FrontierExplorer()
                nav = InspectionMission(GridMap(data, .1), pose, allow_start_margin=True)
                explorer.state, explorer.navigator, explorer.last_refresh = 'exploring', nav, 0.
                explorer.update(None, pose, [3.5], [0.], 0., .1, prepare_handoff=True)
                self.assertTrue(explorer.staging_handoff)
                explorer.last_refresh, explorer.progress = elapsed, last_progress
                with patch.object(nav, 'plan', return_value=[]):
                    self.assertEqual(explorer.update(None, pose, [], [], elapsed, .1, prepare_handoff=True), (0., 0.))
                self.assertIsNone(explorer.target)
                with patch('integration.exploration.build_map',
                           return_value={'data': data, 'origin_xy_m': [0., 0.]}):
                    explorer.update(None, pose, [], [], elapsed+.1, .1, prepare_handoff=True)
                self.assertEqual((explorer.state, explorer.reason), ('complete', 'no_reachable_frontiers'))
                self.assertEqual(explorer.failed, [])

    def test_staging_skipped_when_mapping_budget_is_nearly_spent(self):
        data = np.zeros((30, 30))
        data[:, 4] = 1.
        pose = (.75, 1.45, -math.pi/2)
        explorer = FrontierExplorer(timeout_s=100.)
        explorer.navigator = InspectionMission(GridMap(data, .1), pose, allow_start_margin=True)
        explorer.state, explorer.started, explorer.last_refresh = 'exploring', 0., 95.
        self.assertFalse(explorer._handoff_clear(explorer.navigator.cell(pose[:2])))
        self.assertEqual(explorer.update(None, pose, [], [], 95., .1, prepare_handoff=True), (0., 0.))
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'no_reachable_frontiers'))

    def test_disappearing_staging_route_is_not_an_unresolved_frontier(self):
        data = np.zeros((30, 30))
        data[:, 4] = 1.
        pose = (.75, 1.45, -math.pi/2)
        explorer = FrontierExplorer()
        nav = InspectionMission(GridMap(data, .1), pose, allow_start_margin=True)
        explorer.state, explorer.navigator, explorer.last_refresh = 'exploring', nav, 0.
        explorer.update(None, pose, [3.5], [0.], 0., .1, prepare_handoff=True)
        self.assertTrue(explorer.staging_handoff)
        with patch.object(explorer, '_refresh'), patch.object(nav, 'plan', return_value=[]):
            self.assertEqual(explorer.update(None, pose, [], [], 4., .1, prepare_handoff=True), (0., 0.))
        self.assertEqual((explorer.state, explorer.reason), ('complete', 'no_reachable_frontiers'))
        self.assertEqual(explorer.disconnected_goals, [])

    def test_frontier_near_partition_turns_out_of_existing_margin(self):
        # Minimise the second compact layout's stalled pose to the wall cells
        # and one measured lidar return needed to reproduce the turn veto.
        data = np.zeros((64, 54))
        data[30, 32:44] = 1.
        grid = GridMap(data, .1, (-1.1, -3.1))
        pose = (2.68829, -.27473, -.47208)
        ranges, angles = [.26474], [2.09125]
        explorer = FrontierExplorer(linear_speed_m_s=.25)
        nav = InspectionMission(grid, pose, allow_start_margin=True, linear_speed_m_s=.25)
        explorer.navigator = nav
        explorer.state = 'exploring'
        explorer.target = np.array([.45, -1.95])
        explorer.last_refresh = 100.
        explorer.progress = 0.
        explorer.scan_direction = -1
        limits = map_escape_limits(grid, pose[:2], pose[2])
        self.assertFalse(known_command(grid, pose, 0., -.5, pose, limits))
        command = explorer.update(None, pose, ranges, angles, 1.)
        self.assertEqual(command, (0., .3))
        self.assertTrue(known_command(grid, pose, *command, pose, limits))
        self.assertEqual(guard_motion(ranges, angles, *command, clearance_fn=pioneer_clearance)[:2], command)
        # If it still makes no progress, the frontier stays unresolved.
        self.assertEqual(explorer.update(None, pose, ranges, angles, 27.), (0., 0.))
        self.assertEqual(explorer.failed, [[.45, -1.95]])

    def test_grid_turn_near_an_obstacle_takes_a_safe_body_route(self):
        # The compact room run at 68 s needed only this one cell to invalidate
        # its anticlockwise grid turn. The robot's starting footprint was clear.
        data = np.zeros((60, 60))
        data[24, 25] = 1.
        grid = GridMap(data, .1, (-1.7, -3.3))
        pose = (.65, -.55, math.pi/2)
        mission = InspectionMission(grid, pose, allow_start_margin=True)
        mission.target = (36, 24)
        mission.remaining = [mission.target]
        mission.progress_time = 0.
        self.assertTrue(known_footprint(grid, pose[:2], pose[2]))
        self.assertFalse(known_command(grid, pose, 0., .5, pose, {}))
        command = mission.update(pose, [3.5], [0.], 20., 1., odometry=(0., 0., 0.))
        self.assertTrue(mission.passage.path)
        self.assertLess(command[1], 0.)
        self.assertTrue(known_command(grid, pose, *command, pose, {}))
        self.assertEqual(mission.remaining, [(36, 24)])

    def test_recorded_turn_oscillation_has_a_guard_safe_body_escape(self):
        value=json.loads((ROOT/'scripts/fixtures/inspection_turn_oscillation.json').read_text())
        grid=GridMap(value['grid'],value['resolution'],value['origin'])
        nav=InspectionMission(grid,value['pose'],allow_start_margin=True)
        nav.target=tuple(value['target_cell']);nav.remaining=[nav.target]
        nav.progress_time=8.;nav.translation_progress_time=0.
        nav.motion_progress.anchor=(*value['odometry'][:2],value['odometry'][2]-.8)
        nav.motion_progress.turn_extent=.8
        command=nav.update(value['pose'],value['ranges'],value['angles'],None,9.,
                           odometry=value['odometry'],allow_reverse=value['allow_reverse'])
        self.assertGreater(command[0],.05)
        self.assertTrue(nav.passage.path)
        checked=guard_motion(value['ranges'],value['angles'],*command,clearance_fn=pioneer_clearance)
        self.assertEqual(checked[:2],command)

    def test_guard_safe_turn_oscillation_requests_a_committed_body_route(self):
        nav=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        nav.target=nav.cell((0.,1.));nav.remaining=[nav.target]
        nav.progress_time=8.;nav.translation_progress_time=0.
        nav.motion_progress.anchor=(0.,-1.,0.)
        nav.motion_progress.turn_extent=.8
        route=[nav.cell((0.,-1.)),nav.target]
        with patch.object(nav,'plan',return_value=route),\
             patch.object(nav.passage,'update',return_value=(.12,.2)) as body:
            command=nav.update((0.,-1.,.8),[],[],None,9.,odometry=(0.,-1.,.8))
        self.assertEqual(command,(.12,.2))
        self.assertEqual(nav.target_deferrals,0)
        self.assertEqual(nav.footprint_passage_steps,1)
        body.assert_called_once()

    def test_idle_replan_consumes_previous_guard_veto(self):
        nav=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        nav.remaining=[];nav.state='returning'
        nav.home_position=(0.,1.);nav.home=nav.cell(nav.home_position)
        nav.target=nav.home;nav.progress_time=0.
        nav.guard_blocked=True
        route=[nav.cell((0.,-1.)),nav.home]
        with patch.object(nav,'plan',return_value=route),\
             patch.object(nav,'passage_candidates',return_value=[]),\
             patch.object(nav.passage,'clearance_turn',return_value=None):
            self.assertEqual(nav.update((0.,-1.,0.),[],[],None,1.),(0.,0.))
            self.assertFalse(nav.guard_blocked)
            command=nav.update((0.,-1.,0.),[],[],None,1.128)
        self.assertNotEqual(command,(0.,0.))

    def test_repeated_veto_idle_cycles_do_not_restart_progress_deadline(self):
        nav=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        nav.remaining=[];nav.state='returning'
        nav.home_position=(0.,1.);nav.home=nav.cell(nav.home_position)
        nav.target=nav.home;nav.progress_time=0.;nav.max_backoffs=0
        route=[nav.cell((0.,-1.)),nav.home]
        with patch.object(nav,'plan',return_value=route),\
             patch.object(nav,'passage_candidates',return_value=[]),\
             patch.object(nav.passage,'clearance_turn',return_value=None):
            for tick in range(66):
                nav.guard_blocked=(tick%2==0)
                nav.update((0.,-1.,0.),[],[],None,float(tick),odometry=(0.,0.,0.))
                if nav.state=='incomplete':break
        self.assertEqual(nav.reason,'no_navigation_progress')
        self.assertLess(tick,35)

    def test_drive_guard_feedback_requests_a_body_route_despite_a_geometric_path(self):
        nav=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        explorer=FrontierExplorer();explorer.state='exploring';explorer.navigator=nav
        explorer.target=np.array([0.,1.]);explorer.progress=0.;explorer.last_refresh=100.
        explorer.guard_blocked=True
        start,goal=nav.cell((0.,-1.)),nav.cell((0.,1.))
        with patch.object(nav,'plan',return_value=[start,goal]),\
             patch.object(nav.passage,'update',return_value=(.08,.1)):
            self.assertEqual(explorer.update(None,(0.,-1.,0.),[],[],1.,odometry=(0.,0.,0.)),(.08,.1))
        self.assertEqual(explorer.footprint_passage_steps,1)

    def test_mapping_can_use_a_body_route_when_the_live_circular_route_is_blocked(self):
        nav=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        explorer=FrontierExplorer();explorer.state='exploring';explorer.navigator=nav
        explorer.target=np.array([0.,1.]);explorer.progress=0.;explorer.last_refresh=100.
        start,goal=nav.cell((0.,-1.)),nav.cell((0.,1.))
        with patch.object(nav,'plan',return_value=[]),patch.object(nav,'raw_guide',return_value=[start,goal]),\
             patch.object(nav.passage,'update',return_value=(.08,.1)) as passage:
            self.assertEqual(explorer.update(None,(0.,-1.,0.),[],[],1.,odometry=(0.,0.,0.)),(.08,.1))
            self.assertFalse(passage.call_args.kwargs['allow_clearance_turn'])

    def test_map_refresh_preserves_the_committed_body_follower(self):
        grid=doorway_grid(.1,0.)
        explorer=FrontierExplorer();explorer.navigator=InspectionMission(grid,(0.,-1.,0.))
        follower=explorer.navigator.passage
        with patch('integration.exploration.build_map',return_value={'data':grid.data,'origin_xy_m':grid.origin}):
            explorer._refresh(None,(0.,-1.,0.),4.,.1)
        self.assertIs(explorer.navigator.passage,follower)

    def test_active_and_terminal_navigation_diagnostics_are_json_serializable(self):
        nav=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        nav.target=nav.cell((0.,1.))
        for state in ('inspecting','incomplete','complete'):
            nav.state=state
            detail=json.loads(json.dumps(nav.summary(30.)))['navigation_diagnostics']
            self.assertIsInstance(detail['current_inflated_free'],bool)
            self.assertIsInstance(detail['target_inflated_free'],bool)

    def test_refusal_diagnostics_distinguish_inflation_from_a_raw_wall(self):
        for phase in np.arange(0,.2,.02):
            grid=doorway_grid(.2,float(phase));original=grid.data.copy()
            nav=InspectionMission(grid,(0.,-1.,0.));goal=nav.cell((0.,1.))
            if nav.plan(nav.home,goal,set()):continue
            detail=nav.navigation_diagnostics(goal)
            self.assertTrue(detail['raw_known_free_connection'])
            self.assertFalse(detail['static_inflated_connection'])
            np.testing.assert_array_equal(grid.data,original)
            return
        self.fail('Expected an inflation-sensitive doorway phase')

    def test_rejected_frame_cannot_introduce_low_layer_occupied_hits(self):
        model=LidarModel(np.array([-.05,0.,.05]),.02,3.,np.zeros(3))
        mapped=SimpleNamespace(mapped=True,ranges=np.full(3,3.),safety_ranges=None)
        rejected=SimpleNamespace(mapped=False,ranges=np.full(3,3.),safety_ranges=np.full(3,.5))
        slam=SimpleNamespace(lidar=model,safety_lidar=model,keyframes=[mapped,rejected],
            graph=SimpleNamespace(poses=[np.zeros(3),np.zeros(3)]),allow_odometry_mapping=True)
        value=build_map(slam,.1)
        self.assertLessEqual(np.max(value['data']),.5)

    def test_low_shelf_return_is_transformed_from_the_central_mount_before_braking(self):
        ranges,angles=body_observations([.29],[0.],.02,4.)
        self.assertAlmostEqual(ranges[0],.29)
        self.assertEqual(guard_motion(ranges,angles,.25,0.,
                         clearance_fn=pioneer_clearance)[2],'path_blocked')
        self.assertEqual(body_observations([None,float('nan'),4.],[0.]*3,.02,4.),([],[]))

    def test_high_free_rays_cannot_erase_a_low_obstacle_layer(self):
        high=LidarModel(np.array([-.05,0.,.05]),.02,3.,np.zeros(3))
        low=LidarModel(np.array([-.05,0.,.05]),.02,3.,np.array([.19,0.,0.]))
        frame=SimpleNamespace(mapped=True,ranges=np.full(3,3.),safety_ranges=np.array([np.nan,.7,np.nan]))
        slam=SimpleNamespace(lidar=high,safety_lidar=low,keyframes=[frame]*5,
                             graph=SimpleNamespace(poses=[np.array([2.,1.,math.pi/2])]*5))
        value=build_map(slam,.1);grid=GridMap(value['data'],.1,value['origin_xy_m'],require_occupied=False)
        cell=np.floor((np.array([2.,1.89])-grid.origin)/.1).astype(int)
        self.assertGreater(grid.data[cell[1],cell[0]],.9)
        self.assertEqual(value['observation_layers'],2)
        primary=build_map(slam,.1,include_safety=False)
        high_grid=GridMap(primary['data'],.1,primary['origin_xy_m'],require_occupied=False)
        high_cell=np.floor((np.array([2.,1.89])-high_grid.origin)/.1).astype(int)
        self.assertLess(high_grid.data[high_cell[1],high_cell[0]],.1)
        self.assertEqual(primary['observation_layers'],1)

    def test_auxiliary_obstacles_do_not_change_primary_icp_pose_estimation(self):
        high=LidarModel(np.linspace(-1.4,1.4,80),.02,3.,np.zeros(3))
        low=LidarModel(np.linspace(-1.4,1.4,20),.02,3.,np.array([.19,0.,0.]))
        a=Slam(high,safety_lidar=low);b=Slam(high,safety_lidar=low)
        for now,x in ((0.,0.),(1.,.2)):
            a.update(np.full(80,2.),(x,0.,0.),now,safety_ranges=np.full(20,.7))
            b.update(np.full(80,2.),(x,0.,0.),now,safety_ranges=np.full(20,1.5))
        np.testing.assert_allclose(a.graph.poses,b.graph.poses)
        np.testing.assert_allclose(a.keyframes[-1].points,b.keyframes[-1].points)

    def test_auxiliary_scan_survives_recording_replay(self):
        from slam.io import replay
        sensor={'horizontal_resolution':80,'field_of_view_rad':2.8,'number_of_layers':1,
                'min_range_m':.02,'max_range_m':3.,'mount_translation_m':[0.,0.,.3],
                'mount_rotation_axis_angle':[0.,0.,1.,0.]}
        metadata={'type':'metadata','schema_version':1,'distance_unit':'m','angle_unit':'rad',
                  'lidar':sensor,'safety_lidar':{**sensor,'mount_translation_m':[.19,0.,.15]}}
        sample={'type':'sample','simulation_time_s':0.,'odometry':{'x_m':0.,'y_m':0.,'theta_rad':0.},
                'lidar_ranges_m':[2.]*80,'safety_lidar_ranges_m':[.7]*80}
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'recording.jsonl'
            path.write_text(json.dumps(metadata)+'\n'+json.dumps(sample)+'\n')
            result=replay(path)
            from slam.io import save_run
            from integration.pose_pipeline import PosePipeline
            destination=Path(folder)/'frozen'
            save_run(result,destination,.1)
            loaded=PosePipeline.measurement_map(destination)
            primary=GridMap.load(destination/'primary_lidar_map.json')
            np.testing.assert_array_equal(loaded.data,primary.data)
            with patch('integration.pose_pipeline.GridMarkov') as factory:
                factory.return_value.estimate.return_value={}
                pipeline=PosePipeline(metadata,{'map_resolution_m':.1})
                pipeline.slam=result;pipeline.last_odometry=np.asarray(result.last_odometry)
                pipeline.freeze(Path(folder)/'handoff')
                np.testing.assert_array_equal(pipeline.navigation_map.data,GridMap.load(destination/'map.json').data)
                np.testing.assert_array_equal(factory.call_args.args[0].data,primary.data)
                self.assertFalse(np.array_equal(pipeline.navigation_map.data,primary.data))
                pipeline.resume(Path(folder)/'handoff')
                np.testing.assert_array_equal(factory.call_args.args[0].data,primary.data)
                np.testing.assert_array_equal(pipeline.navigation_map.data,GridMap.load(destination/'map.json').data)
            (destination/'primary_lidar_map.json').unlink()
            with self.assertRaisesRegex(ValueError,'rebuild'):
                PosePipeline.measurement_map(destination)
        self.assertAlmostEqual(result.keyframes[0].safety_ranges[0],.7)
        self.assertEqual(build_map(result,.1)['observation_layers'],2)

    def test_fine_map_preserves_doorway_across_grid_phases_without_editing_walls(self):
        coarse_failures=0
        for phase in np.arange(0,.2,.02):
            for resolution in (.2,.1):
                grid=doorway_grid(resolution,float(phase));original=grid.data.copy()
                nav=InspectionMission(grid,(0.,-1.,0.))
                path=nav.plan(nav.cell((0.,-1.)),nav.cell((0.,1.)),set())
                if resolution==.1:self.assertTrue(path,(phase,resolution))
                elif not path:coarse_failures+=1
                np.testing.assert_array_equal(grid.data,original)
        self.assertGreater(coarse_failures,0)

    def test_motion_progress_does_not_count_repeated_turn_oscillation(self):
        tracker=MotionProgress()
        self.assertFalse(tracker.observe((0.,0.,0.)))
        self.assertTrue(tracker.observe((0.,0.,.2)))
        for yaw in (0.,.2,0.,.2):self.assertFalse(tracker.observe((0.,0.,yaw)))
        self.assertTrue(tracker.observe((.05,0.,.2)))

    def test_two_room_turn_sweep_crosses_recovery_threshold_only_once(self):
        # Rounded encoder offsets from the stalled two-room run. Replay across
        # the heading wrap as well as at the recorded initial orientation.
        for start in (.021, math.pi - .1):
            with self.subTest(start=start):
                tracker = MotionProgress()

                def observe(offset, x=0.):
                    return tracker.observe((x, 0., math.remainder(start + offset, 2*math.pi)))

                for offset in (0., .15, .38, -.25, .47):
                    observe(offset)
                self.assertGreater(tracker.turn_extent, .6)
                for offset in (-.25, .47, -.25, .47):
                    self.assertFalse(observe(offset))
                self.assertTrue(observe(.47, .05))
                self.assertEqual(tracker.turn_extent, 0.)
                self.assertFalse(observe(.46, .05))

    def test_local_route_resets_cannot_restart_turn_oscillation_progress(self):
        grid=doorway_grid(.1,0.)
        nav=InspectionMission(grid,(0.,-1.,0.));nav.progress_time=0.
        for now,yaw in ((1.,0.),(2.,.2),(12.,0.),(22.,.2),(32.,0.)):
            nav.reset_passage()
            nav.record_passage_progress((0.,-1.,yaw),(0.,0.,yaw),now)
        self.assertEqual(nav.progress_time,2.)

    def test_exploration_uses_encoder_motion_across_unchanged_route_metrics(self):
        explorer=FrontierExplorer();explorer.state='exploring'
        explorer.target=np.array([0.,1.]);explorer.progress=0.;explorer.best=.01
        explorer.started=0.;explorer.last_refresh=100.
        explorer.navigator=InspectionMission(doorway_grid(.1,0.),(0.,-1.,0.))
        start=explorer.navigator.cell((0.,-1.));goal=explorer.navigator.cell((0.,1.))
        with patch.object(explorer.navigator,'plan',return_value=[start,goal]):
            for now,x in ((1.,0.),(20.,.1),(40.,.2)):
                explorer.update(None,(0.,-1.,0.),[],[],now,odometry=(x,0.,0.))
        self.assertEqual(explorer.progress,40.)
        self.assertFalse(explorer.failed)

    def test_recovery_rechecks_blind_sector_hits_for_an_active_reverse(self):
        recovery=ClearanceRecovery();recovery.active_until=10.;recovery.command=(-.08,0.)
        v,w,state=recovery.update([.29],[math.pi],-.08,0.,1.,True,0.,0.,True,
                                  clearance_fn=pioneer_clearance)
        self.assertEqual((v,w),(0.,0.))
        self.assertEqual(state,'path_blocked')


if __name__=='__main__':unittest.main(verbosity=2)
