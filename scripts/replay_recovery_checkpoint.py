"""Prepare or run a retained checkpoint without depending on Windows paths."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts import run_inspection_experiments as runner
from scripts.archive_dynamic_study import compress
from scripts.verify_dynamic_study import evaluate_policy
from scripts.verify_refuge_recovery import audit_static


def measurement_contract(phase):
    """Use an original mission or a verified paired policy's point contract.

    A paired mission supplies required identities only. It never supplies the
    missing run's measurements, completion state or physical observations.
    """
    own = phase / 'mission.json'
    if own.exists():
        return json.loads(own.read_text(encoding='utf-8-sig')), own
    if not (phase / 'config-inspection.json').exists() or phase.name not in ('uniform','adaptive'):
        raise FileNotFoundError('No original measurement contract is available')
    paired = phase.parent / ('uniform' if phase.name == 'adaptive' else 'adaptive')
    contract = paired / 'mission.json'
    if not contract.exists():
        raise FileNotFoundError('Neither paired policy has an original measurement contract')
    for name in ('inspection','noise','experiment_field'):
        filename = f'config-{name}.json'
        if json.loads((phase/filename).read_text(encoding='utf-8-sig')) != json.loads((paired/filename).read_text(encoding='utf-8-sig')):
            raise ValueError(f'Paired measurement contract has different {name} configuration')
    def world(path):
        content = (path/'experiment.wbt').read_text(encoding='utf-8')
        pattern = r'("--strategy"\s+)"(?:uniform|adaptive)"'
        canonical, count = re.subn(pattern,lambda m:m[1]+'"PAIRED"',content)
        if count != 1:
            raise ValueError('Expected exactly one paired strategy argument')
        return canonical
    if world(phase) != world(paired):
        raise ValueError('Paired measurement contract has a different world or spawn')
    return json.loads(contract.read_text(encoding='utf-8-sig')), contract


def prepare(phase, output):
    phase, output = phase.resolve(), output.resolve()
    if output.exists():
        raise FileExistsError('Choose a new output directory')
    dynamic_format = (phase / 'config-inspection.json').exists()
    mapping = phase.parent / 'mapping' if dynamic_format else phase
    config = json.loads((phase / ('config-inspection.json' if dynamic_format else 'config.json')).read_text(encoding='utf-8-sig'))
    field = json.loads((phase / ('config-experiment_field.json' if dynamic_format else 'field.json')).read_text(encoding='utf-8-sig'))
    noise = json.loads((phase / ('config-noise.json' if dynamic_format else 'noise.json')).read_text(encoding='utf-8-sig'))
    required = ('map.json','primary_lidar_map.json','handoff.json')
    for name in required:
        if not (mapping / name).exists():
            raise FileNotFoundError(f'Checkpoint lacks {name}; do not substitute a different map')
    _, contract = measurement_contract(phase)
    checkpoint = output / 'checkpoint'
    world = (phase / 'experiment.wbt').read_text(encoding='utf-8')
    pattern = r'("--load-map"\s+)"[^"\n]+"'
    rewritten, count = re.subn(pattern,lambda m:m[1]+json.dumps(checkpoint.as_posix(),ensure_ascii=False),world)
    assert count == 1, 'Expected exactly one saved-map reference'
    assert re.sub(pattern,'LOAD_MAP_REFERENCE',world) == re.sub(pattern,'LOAD_MAP_REFERENCE',rewritten)
    settings = config['inspection']
    runner.project(output,rewritten,field,noise,False,1800,
        settings['linear_speed_m_s'],settings['spacing_m'],config['map_resolution_m'],
        settings.get('snap_margin',False),settings.get('refine_rounds',0),settings.get('en_route_readings',False))
    (output / 'config/inspection.json').write_text(json.dumps(config),encoding='utf-8')
    checkpoint.mkdir()
    files = {}
    for name in required + ('perception_checkpoint.json',):
        if (mapping / name).exists():
            shutil.copyfile(mapping / name,checkpoint / name)
            files[name] = hashlib.sha256((checkpoint / name).read_bytes()).hexdigest()
    metadata = {'original_phase':str(phase),'only_load_map_reference_rewritten':True,
                'measurement_contract_source':str(contract),
                'measurement_contract_sha256':hashlib.sha256(contract.read_bytes()).hexdigest(),
                'checkpoint_sha256':files,'world_sha256':hashlib.sha256((output/'worlds/experiment.wbt').read_bytes()).hexdigest(),
                'note':'Same saved pose and map; full ODE dynamics are not restored. Native Mac results may differ.'}
    runtime = {}
    for name in ('integration','slam','localisation','perception','simulated_sensors','temperature_mapping',
                 'controllers/robot_interface','controllers/environment_supervisor'):
        for path in sorted((output / name).rglob('*.py')):
            original = path.with_name('implementation.txt') if path.relative_to(output).as_posix() == 'controllers/robot_interface/robot_interface.py' else path
            content = original.read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()
            runtime[path.relative_to(output).as_posix()] = hashlib.sha256(content).hexdigest()
    metadata['runtime_sha256'] = runtime
    (output / 'replay-inputs.json').write_text(json.dumps(metadata,indent=2),encoding='utf-8')
    return output


def audit_output(project, phase):
    """Apply the same physical gates to a new run, not just its exit status."""
    project, phase = project.resolve(), phase.resolve()
    metadata = json.loads((project/'replay-inputs.json').read_text(encoding='utf-8'))
    original_contract, contract = measurement_contract(phase)
    contract_digest = hashlib.sha256(contract.read_bytes()).hexdigest()
    assert metadata.get('measurement_contract_sha256',contract_digest) == contract_digest, 'Original measurement contract changed after preparation'
    for name,digest in metadata['checkpoint_sha256'].items():
        assert hashlib.sha256((project/'checkpoint'/name).read_bytes()).hexdigest() == digest
    pattern = r'("--load-map"\s+)"[^"\n]+"'
    world = (project/'worlds/experiment.wbt').read_text(encoding='utf-8')
    assert re.sub(pattern,'MAP',world) == re.sub(pattern,'MAP',(phase/'experiment.wbt').read_text(encoding='utf-8'))
    dynamic_format = (phase/'config-inspection.json').exists()
    aliases = ('config-inspection.json','config-noise.json','config-experiment_field.json') if dynamic_format else ('config.json','noise.json','field.json')
    for name,original in zip(('inspection.json','noise.json','experiment_field.json'),aliases):
        assert json.loads((project/'config'/name).read_text(encoding='utf-8')) == json.loads((phase/original).read_text(encoding='utf-8-sig'))
    audit = project/'acceptance'
    if dynamic_format:
        shutil.copytree(phase.parent/'mapping',audit/'mapping')
        saved = audit/phase.name
        saved.mkdir()
    else:
        saved = audit
        saved.mkdir()
        for name in ('original-config.json','original-mission.json','mapping-truth.jsonl.gz','map.json','baseline-candidate-contract.json'):
            shutil.copyfile(phase/name,saved/name)
        shutil.copyfile(project/'config/inspection.json',saved/'config.json')
        (saved/'original-world.wbt').write_text(world,encoding='utf-8')
    (saved/'experiment.wbt').write_text(world,encoding='utf-8')
    shutil.copyfile(project/'launcher_outcome.json',saved/'launcher_outcome.json')
    mission = runner.latest(project/'logs','inspection_*.json')
    if mission:
        shutil.copyfile(mission,saved/'mission.json')
    truth = runner.latest(project/'logs','ground_truth_*.jsonl')
    if truth:
        compress(truth,saved/'truth.jsonl.gz')
    result = evaluate_policy(audit,phase.name) if dynamic_format else audit_static(saved)
    if mission:
        current = json.loads(mission.read_text(encoding='utf-8-sig'))
        required = lambda d:set(map(tuple,d['candidate_cells']))-set(map(tuple,d['snapped_cells']))
        assert required(current) == required(original_contract), 'Replay changed the original mandatory points'
    result['required_contract_source'] = str(contract)
    (project/'acceptance.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase',required=True,type=Path)
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--webots',type=Path)
    parser.add_argument('--port',type=int,default=1600)
    parser.add_argument('--wall-timeout',type=float,default=1800.)
    parser.add_argument('--prepare-only',action='store_true')
    args = parser.parse_args()
    if not args.prepare_only and args.webots is None:
        parser.error('--webots is required unless --prepare-only is selected')
    project = prepare(args.phase,args.output)
    print(f'Prepared {project}',flush=True)
    if not args.prepare_only:
        runner.launch(project,args.webots,args.port,args.wall_timeout)
        result = audit_output(project,args.phase)
        print(json.dumps(result,indent=2))
        raise SystemExit(0 if result['accepted'] else 1)
