"""Recorded preferred-turn blockage must not hide a safe opposite turn."""
from pathlib import Path
from types import SimpleNamespace
import gzip,json,sys,unittest
from unittest.mock import patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from integration.footprint_search import known_command,map_escape_limits
from localisation import GridMap


class OppositeTurnTests(unittest.TestCase):
    def setUp(self):
        with gzip.open(Path(__file__).parent/'fixtures/selected_factory_opposite_turn.json.gz','rt') as f:self.data=json.load(f)
        m=self.data['mapping']
        self.grid=GridMap(m['data'],m['resolution_m'],m['origin_xy_m'])
        self.value=FrontierExplorer(linear_speed_m_s=.24,angular_speed_rad_s=.6)
        self.value.navigator=SimpleNamespace(grid=self.grid)

    def test_recorded_opposite_turn_is_safe_and_preference_persists(self):
        p=self.data['pose'];limits=map_escape_limits(self.grid,p[:2],p[2])
        self.assertFalse(known_command(self.grid,p,0.,.3,p,limits))
        self.assertTrue(known_command(self.grid,p,0.,-.3,p,limits))
        before=self.grid.data.copy()
        for _ in range(2):
            self.assertEqual(self.value.observed_scan_turn(p,self.data['ranges'],self.data['angles']),(0.,-.3))
            self.assertEqual(self.value.scan_direction,-1)
        self.assertTrue(np.array_equal(self.grid.data,before))

    def test_live_guard_can_veto_the_map_safe_opposite_turn(self):
        with patch('integration.exploration.guard_motion',return_value=(0.,0.,'blocked')):
            self.assertEqual(self.value.observed_scan_turn(self.data['pose'],self.data['ranges'],self.data['angles']),(0.,0.))

    def test_unobserved_body_overlap_still_blocks_both_directions(self):
        for x,y in map_escape_limits(self.grid,self.data['pose'][:2],self.data['pose'][2]):self.grid.data[y,x]=-1
        self.grid.free=(self.grid.data>=0)&(self.grid.data<=.35)
        self.grid.occupied=self.grid.data>=.65
        self.assertEqual(self.value.observed_scan_turn(self.data['pose'],self.data['ranges'],self.data['angles']),(0.,0.))

    def test_full_explorer_update_recovers_at_the_recorded_pose(self):
        self.value.state='exploring'
        self.value.last_refresh=1.
        self.value.progress=1.
        self.value.target=np.array(self.data['goal'])
        self.value.navigator=InspectionMission(self.grid,self.data['pose'],allow_start_margin=True,allow_body_start=True)
        command=self.value.update(None,self.data['pose'],self.data['ranges'],self.data['angles'],1.,.1,
            odometry=self.data['odometry'],allow_reverse=True,prepare_handoff=True)
        self.assertEqual(command,(0.,-.3))
        self.assertEqual(self.value.state,'exploring')


if __name__=='__main__':unittest.main()
