"""Check compact scene geometry, shelves and isolated runtime configuration."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

from scripts.run_three_room_demo import three_room_layout,prepare,ROOT
from tools.make_half_size_factory import geometry_check


class ThreeRoomDemoTests(unittest.TestCase):
    def test_optional_online_graph_interval_is_pinned_and_isolated(self):
        original=(ROOT/'config/inspection.json').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            destination=prepare(Path(folder)/'graph',graph_interval=20)
            config=destination/'config/inspection.json'
            self.assertEqual(json.loads(config.read_text())['slam']['optimise_every_keyframes'],20)
            pins=json.loads((destination/'source-manifest.json').read_text())
            self.assertEqual(pins['config/inspection.json'],hashlib.sha256(config.read_bytes()).hexdigest())
            invalid=Path(folder)/'invalid'
            with self.assertRaises(ValueError):
                prepare(invalid,graph_interval=4)
            self.assertFalse(invalid.exists())
        self.assertEqual((ROOT/'config/inspection.json').read_bytes(),original)

    def test_noise_condition_is_explicit_and_isolated(self):
        original=(ROOT/'config/noise.json').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            destination=prepare(Path(folder)/'run',seed=4,noise_level='low')
            noise=json.loads((destination/'config/noise.json').read_text())
            self.assertEqual(noise,dict(odometry_level='low',lidar_level='low',seed=5))
        self.assertEqual((ROOT/'config/noise.json').read_bytes(),original)

    def test_each_layout_is_connected_and_has_exactly_three_marked_rooms(self):
        with tempfile.TemporaryDirectory() as folder:
            for layout in (0,1,2):
                destination=prepare(Path(folder)/str(layout),layout=layout)
                geometry=three_room_layout(layout)
                self.assertEqual(len(geometry['rooms']),3)
                self.assertEqual(len(geometry['markers']),6)
                layout_info=dict(rooms=geometry['rooms'],floor_m=[11,7],
                                 robot_start=geometry['spawn'],doors=[dict(lo=-.72,hi=.72)])
                world=(destination/'worlds/experiment.wbt').read_text()
                check=geometry_check(world,layout_info)
                self.assertTrue(check['spawn_clear'])
                self.assertEqual(check['reachable_rooms'],3)
                self.assertEqual(world.count('_shelf_level_'),9)
                self.assertEqual(world.count('_shelf_post_'),12)
                self.assertEqual(world.count('name "aruco_'),6)
                self.assertNotIn('SPAWN_',world)
                self.assertNotIn('ROBOT_ARGUMENTS',world)

    def test_runtime_keeps_unknown_map_and_pins_matching_room_ids(self):
        original=(ROOT/'config/inspection.json').read_bytes()
        with tempfile.TemporaryDirectory() as folder:
            destination=prepare(Path(folder)/'run',strategy='adaptive',seed=4)
            config=json.loads((destination/'config/inspection.json').read_text())
            world=(destination/'worlds/experiment.wbt').read_text()
            self.assertIn('"--slam" "--rooms" "--auto" "--strategy" "adaptive"',world)
            self.assertNotIn('--load-map',world)
            self.assertEqual(config['inspection']['radius_m'],.32)
            self.assertEqual(config['inspection']['repeats'],3)
            self.assertEqual(config['inspection']['spacing_m'],.8)
            self.assertEqual(config['slam']['submap_keyframes'],5)
            self.assertEqual(json.loads((destination/'perception/marker_ids.json').read_text()),
                             json.loads((destination/'evaluation/installed_markers.json').read_text()))
            pins=json.loads((destination/'source-manifest.json').read_text())
            for name,digest in pins.items():
                self.assertEqual(hashlib.sha256((destination/name).read_bytes()).hexdigest(),digest)
        self.assertEqual((ROOT/'config/inspection.json').read_bytes(),original)


if __name__=='__main__':
    unittest.main()
