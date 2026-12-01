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
MISSION_LOG = Path('logs/inspection_test_1000.json')


class ReplayInputTests(unittest.TestCase):
    def check_prepared(self, phase):
        with tempfile.TemporaryDirectory(prefix='recovery replay ') as folder:
            output = Path(folder).resolve() / 'output with spaces'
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
            # Preparation must copy this checkout, even when replaying an older
            # checkpoint. The archived experiment keeps its own pinned hashes.
            historical = json.loads((EVIDENCE/'runtime-source.json').read_text(encoding='utf-8'))
            names = metadata['runtime_sha256']
            self.assertTrue(set(historical) <= set(names))
            for helper in ('integration/room_observation.py','slam/structural_heading.py'):
                if (ROOT/helper).exists():self.assertIn(helper,names)
            expected = {name:hashlib.sha256((ROOT/name).read_text(encoding='utf-8-sig')
                        .replace('\r\n','\n').encode()).hexdigest() for name in names}
            self.assertEqual(metadata['runtime_sha256'],expected)

    def test_dynamic_world_and_pose_unchanged_with_spaces_in_path(self):
        self.check_prepared(EVIDENCE/'layout_0_seed_1/adaptive')

    def test_static_checkpoint_uses_its_original_configuration(self):
        self.check_prepared(EVIDENCE/'checkpoints/static-l0s4-uniform')

    def test_actual_wall_timeout_archive_can_be_prepared(self):
        self.check_prepared(ROOT/'docs/validation/2026-11-26-repaired-five-seed-dynamic/layout_2_seed_2/adaptive')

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

    def recorded_run(self, output, phase, recording_phase=None):
        prepare(phase,output)
        phase = recording_phase or phase
        (output/'logs').mkdir(exist_ok=True)
        shutil.copyfile(phase/'mission.json',output/MISSION_LOG)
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
            path = output/MISSION_LOG
            mission = json.loads(path.read_text(encoding='utf-8-sig'))
            mission.update(state='incomplete',reason='dynamic_obstacle_timeout')
            path.write_text(json.dumps(mission),encoding='utf-8')
            self.assertFalse(audit_output(output,phase)['accepted'])

    def missing_result_pair(self, folder):
        pair = Path(folder).resolve()/'pair'
        shutil.copytree(EVIDENCE/'layout_0_seed_1',pair)
        (pair/'adaptive/mission.json').unlink()
        return pair/'adaptive'

    def test_missing_original_result_uses_verified_paired_point_contract(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            output = Path(folder)/'run'
            self.recorded_run(output,phase,EVIDENCE/'layout_0_seed_1/adaptive')
            result = audit_output(output,phase)
            self.assertTrue(result['accepted'])
            self.assertEqual(Path(result['required_contract_source']),phase.parent/'uniform/mission.json')
            self.assertFalse((phase/'mission.json').exists())

    def test_missing_both_original_contracts_is_rejected_before_launch(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            (phase.parent/'uniform/mission.json').unlink()
            output = Path(folder)/'run'
            with self.assertRaises(FileNotFoundError):
                prepare(phase,output)
            self.assertFalse(output.exists())

    def test_paired_contract_does_not_supply_a_missing_new_mission(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            output = Path(folder)/'run'
            self.recorded_run(output,phase,EVIDENCE/'layout_0_seed_1/adaptive')
            (output/MISSION_LOG).unlink()
            result = audit_output(output,phase)
            self.assertFalse(result['accepted'])
            self.assertEqual(result['state'],'no_result')
            self.assertIn('missing_inspection_result',result['failure_checks'])

    def test_paired_contract_with_different_noise_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            path = phase.parent/'uniform/config-noise.json'
            noise = json.loads(path.read_text(encoding='utf-8-sig'))
            noise['seed'] += 1
            path.write_text(json.dumps(noise),encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'different noise'):
                prepare(phase,Path(folder)/'run')

    def test_paired_contract_with_different_world_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            path = phase.parent/'uniform/experiment.wbt'
            path.write_text(path.read_text(encoding='utf-8')+'\nSolid {}\n',encoding='utf-8')
            with self.assertRaisesRegex(ValueError,'different world'):
                prepare(phase,Path(folder)/'run')

    def test_replay_cannot_drop_required_points_from_paired_contract(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            output = Path(folder)/'run'
            self.recorded_run(output,phase,EVIDENCE/'layout_0_seed_1/adaptive')
            path = output/MISSION_LOG
            mission = json.loads(path.read_text(encoding='utf-8'))
            mission['candidate_cells'].pop()
            path.write_text(json.dumps(mission),encoding='utf-8')
            with self.assertRaisesRegex(AssertionError,'mandatory points'):
                audit_output(output,phase)

    def test_paired_contract_cannot_change_after_preparation(self):
        with tempfile.TemporaryDirectory() as folder:
            phase = self.missing_result_pair(folder)
            output = Path(folder)/'run'
            self.recorded_run(output,phase,EVIDENCE/'layout_0_seed_1/adaptive')
            path = phase.parent/'uniform/mission.json'
            mission = json.loads(path.read_text(encoding='utf-8'))
            mission['candidate_cells'].pop()
            path.write_text(json.dumps(mission),encoding='utf-8')
            with self.assertRaisesRegex(AssertionError,'changed after preparation'):
                audit_output(output,phase)


if __name__ == '__main__':
    unittest.main(verbosity=2)
