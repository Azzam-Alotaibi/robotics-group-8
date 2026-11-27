"""Offline tests for the real shared-controller integration components."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import warnings
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from integration.pose_pipeline import PosePipeline
from integration.motion_guard import guard_motion
from integration.inspection import InspectionMission
from localisation import GridMap
from simulated_sensors import OdometryNoise
from slam.io import replay


class IntegrationTests(unittest.TestCase):
    def test_nonfinite_time_is_rejected_before_mapping_or_localisation(self):
        pipeline=self.replay_pipeline()
        for now in (math.inf,-math.inf,math.nan):
            with self.assertRaisesRegex(ValueError,'time must be finite'):
                pipeline.update(pipeline.slam.keyframes[-1].ranges,pipeline.last_odometry,now)
        with tempfile.TemporaryDirectory() as folder:
            pipeline.freeze(Path(folder)/'frozen')
            with self.assertRaisesRegex(ValueError,'time must be finite'):
                pipeline.update(pipeline.slam.keyframes[-1].ranges,pipeline.last_odometry,math.nan)

    def test_policies_visit_identical_candidates_confirm_and_return(self):
        data = np.zeros((12,12))
        data[[0,-1],:] = 1
        data[:,[0,-1]] = 1
        grid = GridMap(data,.2)
        candidates = []
        for strategy in ('uniform','adaptive'):
            pose = [.9,.9,0.0]
            mission = InspectionMission(grid,pose,strategy,timeout_s=300)
            candidates.append(mission.candidates)
            for i in range(6000):
                now = i*.05
                temperature = 27 if pose[0] > 1.2 else 20
                v,w = mission.update(pose,[],[],temperature,now)
                pose[0] += v*math.cos(pose[2]+w*.025)*.05
                pose[1] += v*math.sin(pose[2]+w*.025)*.05
                pose[2] += w*.05
                self.assertTrue(mission.is_free(mission.cell(pose[:2])))
                if mission.state in ('complete','incomplete'):
                    break
            self.assertEqual(mission.state,'complete',mission.summary(now))
            self.assertEqual(len(mission.samples),len(mission.candidates))
            self.assertTrue(mission.hotspots)
            self.assertTrue(all(len(s['readings_c'])==3 for s in mission.samples))
            self.assertTrue(mission.summary(now)['return_success'])
        self.assertEqual(candidates[0],candidates[1])

    def test_astar_routes_around_static_and_live_obstacles(self):
        data = np.zeros((25,25))
        data[[0,-1],:] = 1
        data[:,[0,-1]] = 1
        data[3:15,12] = 1
        mission = InspectionMission(GridMap(data,.2),(.9,.9,0))
        path = mission.plan((4,4),(20,4),set())
        self.assertTrue(path)
        self.assertTrue(all(mission.is_free(p) for p in path))
        self.assertGreater(max(p[1] for p in path),15)
        blocked = set(path[len(path)//2:len(path)//2+1])
        alternative = mission.plan((4,4),(20,4),blocked)
        self.assertTrue(alternative)
        self.assertTrue(blocked.isdisjoint(alternative))

    def test_missing_temperature_does_not_complete_or_confirm_a_hotspot(self):
        data = np.zeros((12,12)); data[[0,-1],:]=1; data[:,[0,-1]]=1
        mission = InspectionMission(GridMap(data,.2),(.9,.9,0),timeout_s=1)
        for i in range(30):
            mission.update((.9,.9,0),[],[],None,i*.1)
        self.assertEqual(mission.state,'incomplete')
        self.assertFalse(mission.samples)
        self.assertFalse(mission.hotspots)

    def test_path_can_exit_inflation_margin_but_not_an_occupied_start(self):
        data = np.zeros((16,16)); data[[0,-1],:]=1; data[:,[0,-1]]=1
        mission = InspectionMission(GridMap(data,.2),(1.1,1.1,0))
        start = (2,5)
        self.assertTrue(mission.grid.free[start[1],start[0]])
        self.assertFalse(mission.is_free(start))
        path = mission.plan(start,(6,5),set())
        self.assertTrue(path)
        self.assertTrue(all(mission.is_free(p) for p in path[1:]))
        self.assertFalse(mission.plan((0,5),(6,5),set()))

    def replay_pipeline(self, config=None):
        recording = sorted((ROOT/'data/samples').glob('*.jsonl'))[0]
        metadata = json.loads(recording.read_text().splitlines()[0])
        pipeline = PosePipeline(metadata, config or {'map_resolution_m': .2})
        pipeline.slam = replay(recording)
        pipeline.last_scan_time = pipeline.slam.last_timestamp
        pipeline.last_odometry = pipeline.slam.last_odometry.copy()
        pipeline.pose = pipeline.slam.pose
        return pipeline

    def test_frozen_map_loads_and_keeps_frame_without_double_motion(self):
        pipeline = self.replay_pipeline()
        before = pipeline.slam.pose.copy()
        with tempfile.TemporaryDirectory() as folder:
            handoff = pipeline.freeze(Path(folder)/'frozen')
            self.assertEqual(pipeline.mode, 'localising')
            np.testing.assert_allclose(handoff['pose'], before, atol=.03)
            odom = pipeline.last_odometry.copy()
            state = pipeline.update(pipeline.slam.keyframes[-1].ranges, odom, pipeline.slam.last_timestamp+.032)
            estimate = pipeline.filter.estimate()
            np.testing.assert_allclose(pipeline.pose[:2], [estimate['x_m'],estimate['y_m']])
            self.assertEqual(state['frame'], 'map')
            self.assertTrue((Path(folder)/'frozen/handoff.json').is_file())

    def test_failed_handoff_keeps_mapping_and_no_candidate_installed(self):
        pipeline = self.replay_pipeline({'map_resolution_m': .2, 'filter': {'max_states': 1}})
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(ValueError, 'max_states'):
                pipeline.freeze(Path(folder)/'too_large')
            self.assertEqual(pipeline.mode, 'mapping')
            self.assertIsNone(pipeline.filter)
            self.assertTrue((Path(folder)/'too_large/map.json').is_file())

    def test_handoff_accounts_for_motion_since_last_scan_once(self):
        pipeline = self.replay_pipeline()
        odom = pipeline.last_odometry.copy()
        odom[:2] += (.02, .01)
        pipeline.update(pipeline.slam.keyframes[-1].ranges, odom, pipeline.last_scan_time+.032)
        expected = pipeline.pose.copy()
        with tempfile.TemporaryDirectory() as folder:
            handoff = pipeline.freeze(Path(folder)/'frozen')
            np.testing.assert_allclose(handoff['pose'], expected, atol=.03)

    def test_keyframe_limit_is_a_stoppable_state(self):
        pipeline = self.replay_pipeline()
        pipeline.slam.max_keyframes = len(pipeline.slam.keyframes)
        state = pipeline.update(pipeline.slam.keyframes[-1].ranges,
                                pipeline.last_odometry, pipeline.last_scan_time+1)
        self.assertTrue(state['mapping_limit'])

    def test_localisation_carries_small_motion_without_repeated_grid_diffusion(self):
        pipeline = self.replay_pipeline()
        with tempfile.TemporaryDirectory() as folder:
            pipeline.freeze(Path(folder)/'frozen')
            base = pipeline.filter_odometry.copy()
            odom = base.copy()
            odom[0] += .03
            with patch.object(pipeline.filter,'predict',wraps=pipeline.filter.predict) as predict:
                pipeline.update(pipeline.slam.keyframes[-1].ranges,odom,pipeline.slam.last_timestamp+.032)
                predict.assert_not_called()
            np.testing.assert_array_equal(pipeline.filter_odometry,base)
            self.assertGreater(np.linalg.norm(pipeline.pose[:2]-np.array([
                pipeline.filter.estimate()['x_m'],pipeline.filter.estimate()['y_m']])),.02)

    def test_directional_escape_and_front_stop(self):
        def wall(x):
            points = [(x,y/20) for y in range(-20,21)]
            return [math.hypot(a,b) for a,b in points], [math.atan2(b,a) for a,b in points]
        ranges, angles = wall(.4)
        self.assertEqual(guard_motion(ranges,angles,.3,0)[2], 'path_blocked')
        self.assertLess(guard_motion(ranges,angles,-.12,0)[0], 0)
        points = [(x/10,.32) for x in range(-10,11)]
        ranges = [math.hypot(x,y) for x,y in points]
        angles = [math.atan2(y,x) for x,y in points]
        self.assertGreater(guard_motion(ranges,angles,.12,0)[0],0)
        self.assertEqual(guard_motion([],[],.12,0,False)[2], 'scan_not_ready')

    def test_legacy_noise_config_is_not_silently_disabled(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'noise.json'
            path.write_text(json.dumps({'level':'medium','seed':3}))
            with warnings.catch_warnings(record=True) as caught:
                warnings.simplefilter('always')
                noise = OdometryNoise.from_config(path)
            self.assertEqual(noise.level,'medium')
            self.assertTrue(caught)

    def test_windows_marker_arguments_are_literal_forward_slash_paths(self):
        import importlib.util
        sys.path.insert(0, str(ROOT/'tools'))
        spec = importlib.util.spec_from_file_location('placement_test', ROOT/'tools/place_markers.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        text = 'DEF INSPECTION_ROBOT Pioneer3dx {\n controller "robot_interface"\n extensionSlot []\n}'
        output = module.edit_robot_header(text,'pioneer3dx',controller='aruco_eval',
                                         controller_args=['--plan',r'worlds\eval_pioneer_scans.json'])
        self.assertIn('"worlds/eval_pioneer_scans.json"',output)
        self.assertNotIn('worlds\\eval',output)


if __name__ == '__main__':
    unittest.main(verbosity=2)
