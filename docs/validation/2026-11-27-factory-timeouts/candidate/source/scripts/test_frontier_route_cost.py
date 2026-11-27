"""Regression checks for route costs and measured-free coverage viewpoints."""
from pathlib import Path
from types import SimpleNamespace
import math
import sys
import unittest
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from localisation import GridMap


class RouteCostTests(unittest.TestCase):
    def nav(self,data,pose=(1.3,2.1,0.)):
        return InspectionMission(GridMap(data,.2,(0.,0.)),pose,radius_m=.32,allow_start_margin=True)

    def divided(self):
        data=np.zeros((50,60));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[:40,25]=1
        return data

    def test_costs_equal_existing_astar_and_include_detour(self):
        pose=(3.7,2.1,0.);nav=self.nav(self.divided(),pose)
        explorer=FrontierExplorer(route_cost_frontiers=True);explorer.navigator=nav
        costs=explorer.route_distances(pose)
        for cell in ((20,10),(30,10),(30,42),(5,42)):
            path=nav.plan(nav.cell(pose[:2]),cell,set())
            expected=sum(math.dist(a,b)*.2 for a,b in zip(path,path[1:]))
            self.assertTrue(path)
            self.assertAlmostEqual(costs[cell],expected,places=10)
        self.assertGreater(costs[(30,10)],math.dist(pose[:2],nav.xy((30,10)))*3)

    def test_unknown_barrier_never_becomes_a_coverage_route(self):
        data=self.divided();data[:,25]=-1
        nav=self.nav(data);explorer=FrontierExplorer(route_cost_frontiers=True,coverage_clearance_m=.75)
        explorer.navigator=nav;costs=explorer.route_distances((1.3,2.1,0.))
        self.assertTrue(costs)
        self.assertTrue(all(x<25 for x,y in costs))
        slam=SimpleNamespace(graph=SimpleNamespace(poses=[]))
        self.assertTrue(all(cell[0]<25 for _,cell in explorer.coverage_viewpoints(slam,costs)))

    def test_costs_never_cut_diagonal_corners(self):
        nav=self.nav(self.divided());explorer=FrontierExplorer(route_cost_frontiers=True)
        explorer.navigator=nav
        nav.free[:]=False;nav.free[10,6]=True;nav.free[11,7]=True
        self.assertEqual(explorer.route_distances((1.3,2.1,0.)),{(6,10):0.})

    def test_real_margin_exit_is_not_a_teleport(self):
        nav=self.nav(self.divided());pose=(.7,2.1,0.)
        explorer=FrontierExplorer(route_cost_frontiers=True);explorer.navigator=nav
        escape=nav.escape_path(nav.cell(pose[:2]),set())
        self.assertTrue(escape)
        costs=explorer.route_distances(pose)
        goal=(10,10);path=nav.plan(nav.cell(pose[:2]),goal,set())
        self.assertAlmostEqual(costs[goal],sum(math.dist(a,b)*.2 for a,b in zip(path,path[1:])))

    def test_visible_but_unentered_free_core_offers_a_view(self):
        data=np.zeros((40,60));data[[0,-1],:]=1;data[:,[0,-1]]=1
        data[:,30]=1;data[17:23,30]=0
        nav=self.nav(data);explorer=FrontierExplorer(route_cost_frontiers=True,coverage_clearance_m=.8)
        explorer.navigator=nav;costs=explorer.route_distances((1.3,2.1,0.))
        slam=SimpleNamespace(graph=SimpleNamespace(poses=[np.array([1.3,2.1,0.])]))
        views=explorer.coverage_viewpoints(slam,costs)
        self.assertTrue(any(cell[0]>30 for _,cell in views))
        self.assertTrue(all(nav.plan(nav.cell((1.3,2.1)),cell,set()) for _,cell in views))
        # Actual estimated traversal removes that core's pending observation.
        slam.graph.poses.append(np.array([8.,4.,0.]))
        self.assertFalse(any(cell[0]>30 for _,cell in explorer.coverage_viewpoints(slam,costs)))

    def test_failed_target_neighbourhood_is_not_retried_by_coverage(self):
        data=self.divided();nav=self.nav(data)
        explorer=FrontierExplorer(route_cost_frontiers=True,coverage_clearance_m=.8);explorer.navigator=nav
        costs=explorer.route_distances((1.3,2.1,0.))
        slam=SimpleNamespace(graph=SimpleNamespace(poses=[]))
        views=explorer.coverage_viewpoints(slam,costs)
        self.assertTrue(views)
        explorer.failed=[nav.xy(cell).tolist() for _,cell in views]
        for _,cell in explorer.coverage_viewpoints(slam,costs):
            self.assertTrue(all(math.dist(nav.xy(cell),p)>=.65 for p in explorer.failed))

    def test_arrival_short_of_a_core_does_not_repeat_full_scans_forever(self):
        nav=self.nav(self.divided())
        nav.clearance_map[:]=0.;nav.clearance_map[10:13,20:23]=.9
        explorer=FrontierExplorer(route_cost_frontiers=True,coverage_clearance_m=.85)
        explorer.navigator=nav;costs=explorer.route_distances((1.3,2.1,0.))
        target=nav.xy((20,11))
        observed=np.r_[target-np.array([.17,0.]),0.]
        self.assertNotEqual(nav.cell(observed[:2]),(20,11))
        slam=SimpleNamespace(graph=SimpleNamespace(poses=[observed]))
        self.assertEqual(explorer.coverage_viewpoints(slam,costs),[])

    def test_defaults_preserve_legacy_exploration(self):
        explorer=FrontierExplorer()
        self.assertFalse(explorer.route_cost_frontiers)
        self.assertIsNone(explorer.coverage_clearance)
        self.assertIsNone(explorer.full_scan_separation)
        self.assertAlmostEqual(explorer.scan_sweep,2*math.pi+.1)

    def test_configuration_validation_and_full_initial_scan(self):
        for settings in ({'route_cost_frontiers':1},{'coverage_clearance_m':.8},
                         {'route_cost_frontiers':True,'coverage_clearance_m':.2},
                         {'full_scan_separation_m':0},{'full_scan_separation_m':math.inf}):
            with self.assertRaises(ValueError):FrontierExplorer(**settings)
        self.assertAlmostEqual(FrontierExplorer(scan_sweep_rad=2.25,full_scan_separation_m=3.).scan_sweep,2*math.pi)


if __name__=='__main__':unittest.main()
