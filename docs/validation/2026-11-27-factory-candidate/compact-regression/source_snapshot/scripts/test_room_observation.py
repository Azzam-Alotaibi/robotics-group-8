"""Door observation must never invent a room, a detection, or a safe route."""
from pathlib import Path
import sys
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.inspection import InspectionMission
from integration.room_observation import viewpoints
from integration.exploration import FrontierExplorer
from localisation import GridMap


class ObservationTests(unittest.TestCase):
    def setUp(self):
        data=np.zeros((40,40),dtype=int);data[:,0]=data[:,-1]=1;data[0,:]=data[-1,:]=1
        data[:,14]=1
        self.nav=InspectionMission(GridMap(data,.2,(0,0)),(4.,4.,0.))
        self.marker={9:{'room':'RTN','x':3.,'y':4.,'yaw':0.,'hits':14}}
        self.pose=(4.,4.,0.)

    def test_unpaired_observed_sign_offers_two_outward_known_free_views(self):
        views=viewpoints(self.nav,self.pose,self.marker,set(),set())
        self.assertEqual({v[1] for v in views},{('RTN',9,-1),('RTN',9,1)})
        self.assertTrue(all(self.nav.xy(v[2])[0]>3 for v in views))

    def test_no_detection_does_not_create_targets(self):
        self.assertEqual(viewpoints(self.nav,self.pose,{},set(),set()),[])

    def test_confirmed_pair_needs_no_extra_views(self):
        self.assertEqual(viewpoints(self.nav,self.pose,self.marker,{9},set()),[])

    def test_observation_attempts_are_bounded_per_room(self):
        self.assertEqual(viewpoints(self.nav,self.pose,self.marker,set(),{('RTN',9,-1),('RTN',9,1)}),[])

    def test_remote_old_marker_cannot_divert_exploration(self):
        self.assertEqual(viewpoints(self.nav,(7.5,7.5,0.),self.marker,set(),set()),[])

    def test_wall_or_unknown_space_cannot_authorise_an_observation_route(self):
        data=self.nav.grid.data.copy();data[:,20:23]=-1
        nav=InspectionMission(GridMap(data,.2,(0,0)),(5.2,4.,0.))
        self.assertEqual(viewpoints(nav,(5.2,4.,0.),self.marker,set(),set()),[])

    def test_no_view_through_a_disconnected_component(self):
        data=self.nav.grid.data.copy();data[17:23,15:]=1
        nav=InspectionMission(GridMap(data,.2,(0,0)),(4.,6.,0.))
        views=viewpoints(nav,(4.,6.,0.),self.marker,set(),set())
        self.assertNotIn(('RTN',9,-1),{v[1] for v in views})

    def test_other_portal_of_an_already_paired_room_still_gets_observed(self):
        signs={4:{'room':'RCV','x':3.,'y':3.,'yaw':0.,'hits':5},
               5:{'room':'RCV','x':3.,'y':5.3,'yaw':0.,'hits':5},
               22:{'room':'RCV','x':3.,'y':6.,'yaw':0.,'hits':5}}
        views=viewpoints(self.nav,self.pose,signs,{4,5},set())
        self.assertTrue(views)
        self.assertTrue(all(v[1][1]==22 for v in views))

    def test_compact_layouts_keep_default_exploration(self):
        self.assertFalse(FrontierExplorer().observe_room_signs)


if __name__=='__main__':
    unittest.main()


