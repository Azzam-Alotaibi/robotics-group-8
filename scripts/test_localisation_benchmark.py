"""Check benchmark inputs, coordinate frames and honest failure reporting."""
from pathlib import Path
import sys
import unittest
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
import numpy as np
from benchmark_localisation import observations, route, fixture_map, run_trial


class BenchmarkTests(unittest.TestCase):
    def test_observations_are_repeatable_and_seed_changes_noise(self):
        a=observations('curve','medium',7)
        b=observations('curve','medium',7)
        c=observations('curve','medium',8)
        for first,second in zip(a,b):
            for x,y in zip(first,second):np.testing.assert_equal(x,y)
        self.assertFalse(np.array_equal(a[-1][2],c[-1][2]))

    def test_clean_odometry_matches_all_routes_including_oblique_start(self):
        for name in ('turn','curve','zigzag'):
            for _,truth,odom,scan in observations(name,'clean',0):
                np.testing.assert_allclose(odom,truth,atol=1e-12)
                self.assertTrue(np.isfinite(scan).all())

    def test_routes_stay_in_free_space_and_holdout_is_distinct(self):
        grid=fixture_map(.1)
        for name in ('turn','curve','zigzag'):
            for x,y,_ in route(name):
                ix,iy=np.floor((np.array([x,y])-grid.origin)/grid.resolution).astype(int)
                self.assertTrue(grid.free[iy,ix])
                self.assertGreater(grid.distance[iy,ix],.3)
        self.assertNotEqual(route('zigzag'),route('turn'))
        self.assertNotEqual(route('zigzag'),route('curve'))

    def test_failed_trial_is_retained_without_zero_error_claim(self):
        rows,result=run_trial('turn','clean',0,{'map_resolution_m':.2,'filter':{'max_states':1}})
        self.assertEqual(result['state'],'failed')
        self.assertEqual(rows,[])
        self.assertIsNone(result['localisation_position_rmse_m'])
        self.assertIn('error',result)

    def test_pipeline_replay_handles_nonzero_initial_heading(self):
        rows,result=run_trial('zigzag','clean',0,{'map_resolution_m':.2})
        self.assertEqual(result['state'],'complete')
        self.assertEqual(result['samples'],result['planned_samples'])
        self.assertLess(result['odometry_position_rmse_m'],1e-12)
        self.assertLess(result['odometry_heading_rmse_rad'],1e-12)
        self.assertTrue(all(np.isfinite(r['localisation_position_error_m']) for r in rows))
        self.assertGreater(result['update_p95_ms'],0)


if __name__=='__main__':
    unittest.main(verbosity=2)
