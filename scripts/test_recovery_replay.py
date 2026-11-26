"""Check portable replay inputs without launching a simulator."""
import json
import gzip
import hashlib
from pathlib import Path
import re
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.replay_recovery_checkpoint import prepare, audit_output

EVIDENCE = ROOT / 'docs/validation/2026-11-26-encoder-refuge-recovery'


class ReplayInputTests(unittest.TestCase):
    def check_prepared(self, phase):
        with tempfile.TemporaryDirectory(prefix='recovery replay ') as folder:
            output = Path(folder) / 'output with spaces'
            prepare(phase,output)
            original = (phase/'experiment.wbt').read_text(encoding='utf-8')
            world = (output/'worlds/experiment.wbt').read_text(encoding='utf-8')
            pattern = r'("--load-map"\s+)"[^"\n]+"'
            self.assertEqual(re.sub(pattern,'MAP',original),re.sub(pattern,'MAP',world))
            self.assertIn(json.dumps((output/'checkpoint').as_posix()),world)
            mapping = phase.parent/'mapping' if (phase/'config-inspection.json').exists() else phase
            for name in ('map.json','primary_lidar_map.json','handoff.json'):
                self.assertEqual((mapping/name).read_bytes(),(output/'checkpoint'/name).read_bytes())
            config = 'config-inspection.json' if (phase/'config-inspection.json').exists() else 'config.json'
            self.assertEqual(json.loads((phase/config).read_text(encoding='utf-8-sig')),
                             json.loads((output/'config/inspection.json').read_text(encoding='utf-8')))
            metadata = json.loads((output/'replay-inputs.json').read_text(encoding='utf-8'))
            self.assertTrue(metadata['only_load_map_reference_rewritten'])
            self.assertEqual(metadata['world_sha256'],hashlib.sha256((output/'worlds/experiment.wbt').read_bytes()).hexdigest())
            expected = json.loads((EVIDENCE/'runtime-source.json').read_text(encoding='utf-8'))
            self.assertEqual(metadata['runtime_sha256'],expected)

    def test_dynamic_world_and_pose_unchanged_with_spaces_in_path(self):
        self.check_prepared(EVIDENCE/'layout_0_seed_1/adaptive')

    def test_static_checkpoint_uses_its_original_configuration(self):
        self.check_prepared(EVIDENCE/'checkpoints/static-l0s4-uniform')

    def test_existing_output_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as folder:
            marker = Path(folder)/'keep.txt'
            marker.write_text('keep',encoding='utf-8')
            with self.assertRaises(FileExistsError):
                prepare(EVIDENCE/'layout_0_seed_1/adaptive',Path(folder))
            self.assertEqual(marker.read_text(encoding='utf-8'),'keep')

    def test_incomplete_map_is_rejected_before_creating_output(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = Path(folder)/'pair/adaptive'
            phase.mkdir(parents=True)
            for name in ('config-inspection.json','config-experiment_field.json','config-noise.json','experiment.wbt'):
                shutil.copyfile(EVIDENCE/'layout_0_seed_1/adaptive'/name,phase/name)
            output = Path(folder)/'output'
            with self.assertRaises(FileNotFoundError):
                prepare(phase,output)
            self.assertFalse(output.exists())

    def recorded_run(self, output, phase):
        prepare(phase,output)
        (output/'logs').mkdir(exist_ok=True)
        shutil.copyfile(phase/'mission.json',output/'logs/inspection_test.json')
        shutil.copyfile(phase/'launcher_outcome.json',output/'launcher_outcome.json')
        with gzip.open(phase/'truth.jsonl.gz','rb') as src,(output/'logs/ground_truth_test.jsonl').open('wb') as dest:
            shutil.copyfileobj(src,dest)

    def test_replay_verdict_checks_actual_retained_physical_observations(self):
        phase = EVIDENCE/'layout_0_seed_1/adaptive'
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/'run'
            self.recorded_run(output,phase)
            self.assertTrue(audit_output(output,phase)['accepted'])

    def test_clean_simulator_exit_does_not_hide_an_incomplete_mission(self):
        phase = EVIDENCE/'layout_0_seed_1/adaptive'
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder)/'run'
            self.recorded_run(output,phase)
            path = output/'logs/inspection_test.json'
            mission = json.loads(path.read_text(encoding='utf-8-sig'))
            mission.update(state='incomplete',reason='dynamic_obstacle_timeout')
            path.write_text(json.dumps(mission),encoding='utf-8')
            self.assertFalse(audit_output(output,phase)['accepted'])


if __name__ == '__main__':
    unittest.main(verbosity=2)
