"""Check relocation, frozen inputs and preservation of previous results."""
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
import run_demo


class DeliveryTests(unittest.TestCase):
    def test_runtime_matches_the_original_accepted_manifest(self):
        # Pinned to an accepted run of the exact template (seed 1, which
        # reproduces the 3 Dec 2026 seed study); older evidence is history.
        self.assert_code_matches('template','evidence/final_code/three_rooms/three_uniform_seed1_final_code')

    def test_factory_runtime_matches_its_accepted_run(self):
        self.assert_code_matches('factory_template','evidence/final_code/plant/factory_adaptive_seed1_windows')

    def assert_code_matches(self,template,evidence):
        pins=json.loads((ROOT/evidence/'source-manifest.json').read_text())
        checked=0
        for folder in ('integration','slam','localisation','perception','simulated_sensors','temperature_mapping'):
            for p in (ROOT/template/folder).rglob('*.py'):
                name=p.relative_to(ROOT/template).as_posix()
                self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),pins[name],name)
                checked+=1
        self.assertGreater(checked,30)

    def test_dynamic_cart_is_added_once_and_only_to_the_runtime_copy(self):
        with tempfile.TemporaryDirectory() as folder:
            dest=run_demo.prepare(Path(folder)/'cart','uniform','three_room',None,True)
            world=(dest/'worlds/experiment.wbt').read_text()
            self.assertEqual(world.count('DEF DYNAMIC_OBSTACLE'),1)
            self.assertIn('"--dynamic-start" "200"',world)
            self.assertIn('material1 "cart_rollers"',world)
            self.assertNotIn('DYNAMIC_OBSTACLE',(ROOT/'template/worlds/experiment.wbt').read_text())

    def test_prepared_output_cannot_overwrite_previous_evidence(self):
        with tempfile.TemporaryDirectory() as folder:
            dest=Path(folder)/'existing';dest.mkdir()
            sentinel=dest/'keep.txt';sentinel.write_text('previous evidence')
            with self.assertRaises(ValueError):run_demo.prepare(dest,'uniform')
            self.assertEqual(sentinel.read_text(),'previous evidence')

    def test_modified_template_is_rejected_before_project_creation(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            shutil.copytree(ROOT/'template',root/'template')
            (root/'template/integration/exploration.py').write_text('# changed')
            with patch.object(run_demo,'ROOT',root):
                with self.assertRaisesRegex(ValueError,'modified'):
                    run_demo.prepare(root/'output','uniform')
            self.assertFalse((root/'output').exists())

    def test_cli_works_after_relocation_to_a_path_with_spaces(self):
        with tempfile.TemporaryDirectory(prefix='robot demo ') as folder:
            root=Path(folder)/'moved package';shutil.copytree(ROOT,root,ignore=shutil.ignore_patterns('__pycache__','runs','.venv'))
            dest=Path(folder)/'fresh run'
            result=subprocess.run([sys.executable,str(root/'run_demo.py'),'--prepare-only',
                '--strategy','adaptive','--output',str(dest)],cwd=folder,capture_output=True,text=True)
            self.assertEqual(result.returncode,0,result.stderr)
            self.assertIn('"--strategy" "adaptive"',(dest/'worlds/experiment.wbt').read_text())
            self.assertFalse((dest/'logs').exists())
            pins=json.loads((dest/'source-manifest.json').read_text())
            for name,digest in pins.items():self.assertEqual(hashlib.sha256((dest/name).read_bytes()).hexdigest(),digest)
            runtime=(dest/'controllers/robot_interface/runtime.ini').read_text()
            self.assertIn(Path(sys.executable).as_posix(),runtime)

    def test_untracked_runtime_state_is_neither_required_nor_pinned(self):
        # Git ignores *.wbproj and __pycache__; Webots and Python rewrite them.
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            shutil.copytree(ROOT/'template',root/'template')
            (root/'template/worlds/.experiment.wbproj').write_text('gui state')
            (root/'template/perception/__pycache__').mkdir(exist_ok=True)
            (root/'template/perception/__pycache__/stale.pyc').write_bytes(b'stale')
            with patch.object(run_demo,'ROOT',root):
                run_demo.prepare(root/'output','uniform')
            pins=json.loads((root/'output/source-manifest.json').read_text())
            self.assertFalse([n for n in pins if n.endswith('.wbproj') or '__pycache__' in n])
            self.assertFalse((root/'output/perception/__pycache__').exists())

    def test_missing_pinned_file_is_reported_as_a_modified_template(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            shutil.copytree(ROOT/'template',root/'template')
            (root/'template/slam/graph.py').unlink()
            with patch.object(run_demo,'ROOT',root):
                with self.assertRaisesRegex(ValueError,'modified or missing'):
                    run_demo.prepare(root/'output','uniform')

    def test_factory_scene_prepares_with_route_strategy_and_intact_pins(self):
        with tempfile.TemporaryDirectory() as folder:
            dest=Path(folder)/'factory'
            run_demo.prepare(dest,'route','factory')
            world=(dest/'worlds/experiment.wbt').read_text()
            self.assertIn('"--strategy" "route"',world)
            self.assertIn('inspection_reduced_factory.json',world)
            pins=json.loads((dest/'source-manifest.json').read_text())
            self.assertGreater(len(pins),100)
            for name,digest in pins.items():
                self.assertEqual(hashlib.sha256((dest/name).read_bytes()).hexdigest(),digest,name)


if __name__=='__main__':unittest.main()
