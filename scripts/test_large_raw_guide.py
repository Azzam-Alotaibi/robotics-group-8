"""Known-free search must finish its finite component instead of truncating heap pops."""
from pathlib import Path
import gzip,json,sys,unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from localisation import GridMap
from integration.inspection import InspectionMission


class LargeRawGuideTests(unittest.TestCase):
    def test_recorded_factory_goal_has_a_complete_known_free_guide(self):
        with gzip.open(Path(__file__).parent/'fixtures/selected_factory_raw_search.json.gz','rt',encoding='utf-8') as f:
            fixture=json.load(f)
        mapping=fixture['mapping']
        grid=GridMap(mapping['data'],mapping['resolution_m'],mapping['origin_xy_m'])
        nav=InspectionMission(grid,fixture['pose'],allow_start_margin=True,allow_body_start=True)
        start=nav.cell(fixture['pose'][:2]);goal=nav.cell(fixture['goal'])
        before=grid.data.copy()
        self.assertGreater(int(grid.free.sum()),20000)
        route=nav.raw_guide(start,goal)
        self.assertEqual((route[0],route[-1]),(start,goal))
        self.assertEqual(len(route),229)
        self.assertEqual(len(set(route)),len(route))
        self.assertTrue(all(grid.free[y,x] for x,y in route))
        self.assertTrue(all(abs(a[0]-b[0])+abs(a[1]-b[1])==1 for a,b in zip(route,route[1:])))
        self.assertTrue(np.array_equal(before,grid.data))

    def test_disconnected_known_free_component_remains_unreachable(self):
        data=np.zeros((140,180));data[[0,-1],:]=1;data[:,[0,-1]]=1;data[:,90]=-1
        grid=GridMap(data,.1)
        nav=InspectionMission(grid,(1.,7.,0.),allow_start_margin=True,allow_body_start=True)
        self.assertEqual(nav.raw_guide((10,70),(160,70)),[])


if __name__=='__main__':unittest.main()
