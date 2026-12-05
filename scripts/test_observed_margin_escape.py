"""Observed uncertain margins may be exited, never entered or deepened."""
from pathlib import Path
import json
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from localisation import GridMap
from integration.footprint_search import known_footprint,map_escape_limits,known_command


class ObservedMarginEscapeTests(unittest.TestCase):
    def grid(self,probability):
        data=np.zeros((25,25))
        data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[10,10]=probability
        return GridMap(data,.2)

    def test_observed_evidence_has_continuous_exit_semantics_across_threshold(self):
        for probability in (.350001,.5,.622459,.649999,.65,1.):
            with self.subTest(probability=probability):
                grid=self.grid(probability);before=grid.data.copy()
                anchor=(1.85,2.1,0.)
                limits=map_escape_limits(grid,anchor[:2],anchor[2])
                self.assertFalse(known_footprint(grid,anchor[:2],anchor[2]))
                self.assertTrue(known_command(grid,anchor,-.05,0.,anchor,limits))
                self.assertFalse(known_command(grid,anchor,.05,0.,anchor,limits))
                self.assertTrue(np.array_equal(before,grid.data))

    def test_unobserved_cell_never_gets_an_escape_exemption(self):
        grid=self.grid(-1);anchor=(1.85,2.1,0.)
        limits=map_escape_limits(grid,anchor[:2],anchor[2])
        self.assertEqual(limits,{})
        self.assertFalse(known_command(grid,anchor,-.05,0.,anchor,limits))
        self.assertFalse(known_footprint(grid,(1.8,2.1),0.,{(10,10):-.3}))

    def test_new_observed_margin_is_still_blocked(self):
        grid=self.grid(.622459);anchor=(1.5,2.1,0.)
        limits=map_escape_limits(grid,anchor[:2],anchor[2])
        self.assertEqual(limits,{})
        self.assertFalse(known_footprint(grid,(1.85,2.1),0.,limits))

    def test_start_center_must_remain_known_free(self):
        grid=self.grid(.622459)
        self.assertEqual(map_escape_limits(grid,(2.1,2.1),0.),{})

    def test_recorded_factory_stall_can_exit_without_changing_the_map(self):
        fixture=json.loads((Path(__file__).parent/'fixtures/factory_observed_margin.json').read_text())
        grid=GridMap(fixture['data'],fixture['resolution_m'],fixture['origin_xy_m'])
        pose=fixture['pose'];v,w=fixture['command'];before=grid.data.copy()
        limits=map_escape_limits(grid,pose[:2],pose[2])
        self.assertEqual(len(limits),1)
        x,y=next(iter(limits))
        self.assertAlmostEqual(grid.data[y,x],.622459)
        self.assertFalse(known_command(grid,pose,v,w,pose,{}))
        self.assertTrue(known_command(grid,pose,v,w,pose,limits))
        self.assertTrue(np.array_equal(before,grid.data))
        grid.data[y,x]=-1
        self.assertFalse(known_command(grid,pose,v,w,pose,limits))


if __name__=='__main__':unittest.main()
