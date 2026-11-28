"""Measured deadlock: a returned route must have an executable first command."""
from pathlib import Path
import sys,json,unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.footprint_search import FootprintPassage,known_footprint
from localisation import GridMap
ROOT=Path(__file__).resolve().parent/'fixtures/passage_first_command'
class FirstCommandTests(unittest.TestCase):
    def test_recorded_stopped_scene_produces_a_safe_followable_route(self):
        d=json.loads((ROOT/'state.json').read_text());grid=GridMap.load(ROOT/'map.json')
        p=FootprintPassage()
        cmd=p.update(grid,d['pose'],d['ranges'],d['angles'],d['goals'][0],.25,odometry=np.zeros(3),allow_reverse=True)
        self.assertIsNotNone(cmd)
        self.assertNotEqual(cmd,(0.,0.))
        self.assertTrue(p.safe_command(grid,d['pose'],d['ranges'],d['angles'],*cmd))
        self.assertTrue(known_footprint(grid,d['pose'][:2],d['pose'][2]))
if __name__=='__main__':unittest.main()
