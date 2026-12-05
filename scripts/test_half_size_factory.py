"""Check scale consistency and preservation of the robot/device contract."""
import json
import hashlib
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from tools.make_half_size_factory import scale_world,scale_layout,scale_field,geometry_check,nodes,reduce_west_half,build
from localisation import GridMap,GridMarkov
from integration.window_filter import WindowMarkov


class HalfSizeFactoryTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original=(ROOT/'worlds/pharmaceutical_plant_autonomous.wbt').read_text(encoding='utf-8')
        cls.world=scale_world(cls.original)
        cls.layout=scale_layout(json.loads((ROOT/'docs/factory_scene/plant_layout.json').read_text()))

    def test_robot_devices_and_geometry_are_unchanged(self):
        def robot(text):
            n=next(n for n in nodes(text) if n['kind']=='Pioneer3dx')
            return text[n['start']:n['end']]
        before=robot(self.original)
        self.assertEqual(robot(self.world),before.replace('translation -34 -13.5 0.0975',
                                                          'translation -17 -6.75 0.0975',1))

    def test_floor_and_room_geometry_are_consistent(self):
        self.assertEqual(self.layout['floor_m'],[56.,28.])
        self.assertIn('size 56 28',self.world)
        self.assertEqual(len(self.layout['rooms']),62)
        self.assertEqual(self.layout['robot_start'],[-17.,-6.75,.0975])

    def test_marker_dimensions_and_height_are_preserved(self):
        self.assertEqual(self.world.count('size 0.002 0.2000 0.2000'),22)
        self.assertIn('translation 21.4535 0.925 0.351',self.world)

    def test_temperature_geometry_is_consistent_but_noise_is_unchanged(self):
        original=json.loads((ROOT/'config/temperature_field.json').read_text())
        scaled=scale_field(original)
        self.assertEqual(scaled['hotspots'][0]['x_m'],original['hotspots'][0]['x_m']/2)
        self.assertEqual(scaled['hotspots'][0]['radius_m'],.5)
        self.assertEqual(scaled['sensor_noise_c'],original['sensor_noise_c'])
        self.assertEqual(scaled['threshold_c'],original['threshold_c'])
        self.assertEqual(scaled['random_hotspots']['rooms']['W02'],[[-14.,-8.,6.5,11.]])

    def test_rotated_box_keeps_world_height(self):
        text='Solid { rotation 1 0 0 1.5707963267948966 children [ Shape { geometry Box { size 2 4 6 } } ] }'
        self.assertIn('size 1 4 3',scale_world(text))

    def test_horizontal_cylinder_has_scaled_visual_and_conservative_collider(self):
        text='Solid { rotation 1 0 0 1.5707963267948966 children [ Shape { geometry Cylinder { radius 1 height 4 } } ] boundingObject Cylinder { radius 1 height 4 } }'
        scaled=scale_world(text)
        self.assertIn('IndexedFaceSet',scaled)
        self.assertIn('boundingObject Box { size 1 2 2 }',scaled)
        nodes(scaled)

    def test_all_room_interiors_have_a_conservative_route(self):
        report=geometry_check(self.world,self.layout)
        self.assertTrue(report['spawn_clear'])
        self.assertEqual(report['reachable_rooms'],62)
        self.assertEqual(report['unreachable_rooms'],[])
        self.assertEqual(report['minimum_door_width_m'],.75)

    def test_reduction_removes_actual_geometry_and_keeps_metadata_consistent(self):
        layout=json.loads((ROOT/'docs/factory_scene/plant_layout.json').read_text())
        field=json.loads((ROOT/'config/temperature_field.json').read_text())
        markers=json.loads((ROOT/'perception/marker_ids.json').read_text())
        world,reduced,field,markers=reduce_west_half(self.original,layout,field,markers)
        self.assertEqual(len(reduced['rooms']),31)
        self.assertEqual(len(markers),12)
        self.assertNotIn('name "aruco_0"',world)
        self.assertIn('name "aruco_12"',world)
        self.assertNotIn('name "site_boundary_east"',world)
        self.assertIn('name "reduced_east_boundary"',world)
        self.assertEqual(set(field['random_hotspots']['rooms_in_use']),
                         {'W01','W02','W03','RCV','RTN','REJ'})
        report=geometry_check(scale_world(world),scale_layout(reduced))
        self.assertEqual(report['floor_m'],[28.,28.])
        self.assertEqual(report['reachable_rooms'],31)
        self.assertTrue(report['spawn_clear'])
        self.assertLess(report['colliders_checked'],300)

    def test_reduced_project_activates_and_pins_matched_profile(self):
        with tempfile.TemporaryDirectory() as folder:
            destination=Path(folder)/'matched'
            result=build(destination,reduce_rooms=True)
            self.assertEqual(result['room_count'],31)
            self.assertEqual(result['runtime_map_resolution_m'],.1)
            self.assertEqual(result['active_config'],'config/inspection_reduced_factory.json')
            world=(destination/'worlds/experiment.wbt').read_text()
            self.assertIn('"--inspection-config" "config/inspection_reduced_factory.json"',world)
            self.assertNotIn('"config/inspection_factory.json"',world)
            self.assertEqual(json.loads((destination/'config/noise.json').read_text()),
                             dict(odometry_level='low',lidar_level='low',seed=1))
            self.assertEqual(json.loads((destination/'config/observer.json').read_text())['limit_s'],4530)
            for name in ('temperature_field.json','experiment_field.json'):
                field=json.loads((destination/'config'/name).read_text())
                self.assertEqual(field['sensor_noise_c'],.1)
                self.assertEqual(set(field['random_hotspots']['rooms_in_use']),{'W01','W02','W03','RCV','RTN','REJ'})
            pins=json.loads((destination/'source-manifest.json').read_text())
            for name in ('config/inspection_reduced_factory.json','config/noise.json','worlds/experiment.wbt'):
                self.assertEqual(pins[name],hashlib.sha256((destination/name).read_bytes()).hexdigest())

    def test_matched_large_map_localisation_stays_within_the_same_state_budget(self):
        profile=json.loads((ROOT/'config/inspection_reduced_factory.json').read_text())
        data=np.zeros((300,300));data[[0,-1],:]=1;data[:,[0,-1]]=1
        grid=GridMap(data,profile['map_resolution_m'],(-15.,-15.))
        with self.assertRaisesRegex(ValueError,'max_states'):
            GridMarkov(grid,**profile['filter'])
        tracker=WindowMarkov(grid,window_m=profile['tracking_window_m'],**profile['filter'])
        tracker.initialise([0.,0.,0.],.2,.05)
        self.assertLessEqual(tracker.local.belief.size,profile['filter']['max_states'])
        self.assertAlmostEqual(tracker.local.belief.sum(),1.)
        estimate=tracker.estimate()
        self.assertLess(np.hypot(estimate['x_m'],estimate['y_m']),.2)


if __name__=='__main__':
    unittest.main()
