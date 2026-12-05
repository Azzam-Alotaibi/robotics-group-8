"""Compare cached map refreshes against the separately retained original builder."""
from pathlib import Path
from types import SimpleNamespace
import copy
import hashlib
import importlib.util
import json
import sys
import unittest
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from slam.mapping import build_map,RasterCache
from slam.pipeline import LidarModel
from integration.exploration import FrontierExplorer

fixture=ROOT/'docs/validation/2026-11-27-factory-candidate/compact-regression'
path=fixture/'source_snapshot/slam/mapping.py'
pins=json.loads((fixture/'runtime-source.json').read_text())
value=path.read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()
assert hashlib.sha256(value).hexdigest()==pins['slam/mapping.py']
spec=importlib.util.spec_from_file_location('slam.retained_mapping_reference',path)
reference=importlib.util.module_from_spec(spec);spec.loader.exec_module(reference)


class MapRasterCacheTests(unittest.TestCase):
    def setUp(self):
        model=LidarModel(np.linspace(-2,2,41),.06,4.,np.zeros(3))
        self.slam=SimpleNamespace(lidar=model,safety_lidar=copy.deepcopy(model),
            allow_odometry_mapping=True,keyframes=[],graph=SimpleNamespace(poses=[]))
        self.rng=np.random.default_rng(4801)
        self.add()

    def add(self):
        self.slam.keyframes.append(SimpleNamespace(mapped=True,
            ranges=self.rng.uniform(.03,5,41),safety_ranges=self.rng.uniform(.03,5,41)))
        self.slam.graph.poses.append(self.rng.normal(0,.8,3))

    def check_map(self,cache,resolution=.2,safety=True):
        expected=reference.build_map(self.slam,resolution,include_safety=safety)
        actual=build_map(self.slam,resolution,include_safety=safety,cache=cache)
        self.assertEqual(actual,expected)
        self.assertLessEqual(cache.bytes,cache.max_bytes)
        return actual

    def test_seventy_evolving_maps_match_retained_reference(self):
        cache=RasterCache()
        for step in range(70):
            if step%3==0:self.add()
            if step%5==0:
                i=step%len(self.slam.keyframes)
                self.slam.graph.poses[i]+=self.rng.normal(0,.07,3)
                self.slam.keyframes[i].mapped=not self.slam.keyframes[i].mapped
            if step%7==0:self.slam.keyframes[-1].ranges[::3]=np.nan
            if step%11==0 and len(self.slam.keyframes)>3:
                self.slam.keyframes.pop(0);self.slam.graph.poses.pop(0)
            for repeat in range(2):
                with self.subTest(step=step,repeat=repeat):
                    self.check_map(cache,(.1,.2,.25)[step%3],bool(step%2))

    def test_loop_correction_and_in_place_scan_changes_do_not_reuse_stale_cells(self):
        cache=RasterCache();self.check_map(cache)
        self.slam.graph.poses[0]+=[.27,-.19,.2]
        self.slam.keyframes[0].ranges[:]=.7
        self.check_map(cache)
        self.slam.keyframes[0].mapped=False
        self.check_map(cache)

    def test_map_origin_expansion_reuses_unchanged_relative_rays(self):
        self.slam.graph.poses[0] = np.array([-.713, .913, .1])
        cache=RasterCache()
        before=self.check_map(cache)
        hits_before=cache.hits
        self.add()
        self.slam.graph.poses[-1]=np.array([-10.137, -9.323, .2])
        expanded=self.check_map(cache)
        self.assertNotEqual(before['origin_xy_m'],expanded['origin_xy_m'])
        self.assertGreaterEqual(cache.hits-hits_before,2)

    def test_primary_and_low_layers_remain_separate(self):
        cache=RasterCache()
        self.slam.keyframes[0].ranges[:]=3.5
        self.slam.keyframes[0].safety_ranges[:]=.8
        union=self.check_map(cache)
        primary=self.check_map(cache,safety=False)
        self.assertEqual(primary['observation_layers'],1)
        self.assertEqual(union['observation_layers'],2)
        self.assertNotEqual(union['data'],primary['data'])
        self.check_map(cache)

    def test_zero_and_evicted_caches_preserve_the_map(self):
        for _ in range(4):self.add()
        for limit in (0,64,1024):
            cache=RasterCache(limit)
            for _ in range(2):self.check_map(cache)

    def test_invalid_cache_budgets_are_rejected(self):
        for invalid in (-1,1.5,None,True):
            with self.assertRaises(ValueError):RasterCache(invalid)

    def test_replacing_a_key_keeps_byte_accounting_exact(self):
        cache=RasterCache(1024)
        a=np.array([[1,2],[3,4]],dtype=np.intp)
        b=np.empty((2,0),dtype=np.intp)
        cache.put('same',b'first',a.copy(),b.copy())
        cache.put('same',b'second',a.copy(),b.copy())
        self.assertEqual(cache.bytes,a.nbytes)
        self.assertEqual(len(cache.entries),1)
        self.assertIsNone(cache.get('same',b'wrong'))
        self.assertEqual(cache.bytes,0)

    def test_experiment_preserves_configured_cache_setting(self):
        import tempfile
        from scripts.run_inspection_experiments import project
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)/'run'
            project(root,'',{'sensor_noise_c':.1},{},False,1800)
            settings=json.loads((root/'config/inspection.json').read_text())
            self.assertTrue(settings['exploration']['cache_map_rays'])
            self.assertEqual(settings['exploration']['timeout_s'],1790)

    def test_explorer_cache_requires_explicit_boolean_option(self):
        self.assertIsNone(FrontierExplorer().map_cache)
        self.assertIsInstance(FrontierExplorer(cache_map_rays=True).map_cache,RasterCache)
        with self.assertRaises(ValueError):FrontierExplorer(cache_map_rays='true')

    def test_empty_scans_cannot_return_a_previous_map(self):
        cache=RasterCache();self.check_map(cache)
        for f in self.slam.keyframes:f.ranges[:]=np.nan;f.safety_ranges[:]=np.nan
        with self.assertRaises(ValueError):build_map(self.slam,.2,cache=cache)

    def test_caller_map_edits_cannot_modify_cached_rasters(self):
        cache=RasterCache();value=self.check_map(cache)
        value['data'][0][0]=999
        self.check_map(cache)
        self.assertGreater(cache.hits,0)


if __name__=='__main__':unittest.main()
