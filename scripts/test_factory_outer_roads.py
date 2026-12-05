"""Check retained indoor connectivity and physical sealing after apron removal."""
from pathlib import Path
import json
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from tools.make_half_size_factory import reduce_west_half,scale_world,scale_layout,nodes,geometry_check
from tools.remove_factory_outer_roads import remove_outer_roads,FLOOR_RECTS


class FactoryOuterRoadTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        original=(ROOT/'worlds/pharmaceutical_plant_autonomous.wbt').read_text()
        layout=json.loads((ROOT/'docs/factory_scene/plant_layout.json').read_text())
        field=json.loads((ROOT/'config/temperature_field.json').read_text())
        markers=json.loads((ROOT/'perception/marker_ids.json').read_text())
        world,layout,_,_=reduce_west_half(original,layout,field,markers)
        cls.before=scale_world(world);cls.layout_before=scale_layout(layout)
        cls.world,cls.layout=remove_outer_roads(cls.before,cls.layout_before)

    def test_all_31_interiors_remain_connected_without_an_outdoor_route(self):
        report=geometry_check(self.world,self.layout)
        self.assertTrue(report['spawn_clear'])
        self.assertEqual(report['reachable_rooms'],31)
        self.assertEqual(report['unreachable_rooms'],[])
        self.assertEqual(self.layout['rooms'],self.layout_before['rooms'])

    def test_original_apron_and_site_fence_are_removed(self):
        self.assertFalse(any(node['kind']=='Floor' for node in nodes(self.world)))
        self.assertNotIn('name "site_boundary_',self.world)
        self.assertNotIn('name "reduced_east_boundary"',self.world)
        for point in ((-27,0),(-10,13),(-10,-13),(-24,-10),(-1,9)):
            x,y=point
            self.assertFalse(any(xa<=x<=xb and ya<=y<=yb for xa,xb,ya,yb in FLOOR_RECTS))

    def test_boundary_has_physical_walls_and_exterior_doors_are_closed(self):
        self.assertEqual(self.world.count('name "indoor_outline_'),12)
        self.assertNotIn('enableBoundingObject FALSE',self.world)
        self.assertEqual(len(self.layout_before['doors'])-len(self.layout['doors']),2)
        self.assertFalse(any(door['orientation']=='h' and door['coord']==-12
                             for door in self.layout['doors']))

    def test_robot_and_all_twelve_markers_are_unchanged(self):
        for kind in ('Pioneer3dx',):
            def robot(world):
                node=next(node for node in nodes(world) if node['kind']==kind)
                return world[node['start']:node['end']]
            self.assertEqual(robot(self.world),robot(self.before))
        self.assertEqual(self.world.count('size 0.002 0.2000 0.2000'),12)
        for marker in (4,5,6,7,8,9,12,13,14,15,16,17):
            self.assertIn(f'name "aruco_{marker}"',self.world)


if __name__=='__main__':unittest.main()
