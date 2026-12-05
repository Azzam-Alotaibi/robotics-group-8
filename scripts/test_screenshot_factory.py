"""Validate the selected wing has actual geometry and no stale removed rooms."""
from pathlib import Path
import json
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from tools.make_half_size_factory import build,nodes,field


class ScreenshotFactoryTests(unittest.TestCase):
    def test_fresh_build_preserves_selected_regions_and_relocates_robot(self):
        with tempfile.TemporaryDirectory() as folder:
            project=Path(folder)/'selected'
            report=build(project,reduce_rooms=True,screenshot_rooms=True)
            self.assertEqual(report['room_count'],22)
            self.assertEqual(report['reachable_rooms'],22)
            self.assertTrue(report['spawn_clear'])
            self.assertEqual(report['floor_m'],[25.6,10.6])
            layout=json.loads((project/'evaluation/plant_layout.json').read_text())
            self.assertEqual(layout['robot_start'],[-17.,5.75,.0975])
            codes={r['code'] for r in layout['rooms']}
            self.assertTrue({'RCV','RTN','REJ','SAM','W01','W02','W03','P01','P05','PAL1','MAL5'}<=codes)
            self.assertTrue({'ADM','SPR','HVAC','WC','CAF','G01','G02','QC1','QC2'}.isdisjoint(codes))
            world=(project/'worlds/experiment.wbt').read_text()
            for code in ('ADM','SPR','HVAC','QC1','QC2','G01','G02','CAF','WC'):
                self.assertNotIn(f'name "{code}_',world)
            robot=next(n for n in nodes(world) if n['kind']=='Pioneer3dx')
            self.assertEqual(field(world,robot,'translation',3)[2].tolist(),layout['robot_start'])
            self.assertEqual(world.count('name "indoor_outline_'),6)
            self.assertEqual(world.count('size 0.002 0.2000 0.2000'),12)
            markers=json.loads((project/'perception/marker_ids.json').read_text())
            self.assertEqual(len(markers),12)

    def test_selection_requires_reduced_scene(self):
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):build(Path(folder)/'invalid',screenshot_rooms=True)


if __name__=='__main__':unittest.main()
