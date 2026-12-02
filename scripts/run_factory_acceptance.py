"""Run the real factory in an isolated project with optional per-run budgets."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.run_inspection_experiments import project, launch
from integration.test_speed import fast_test_settings


def prepare(destination, simulation_limit=None, *, max_keyframes=None,
            exploration_timeout=None, inspection_timeout=None, fast_test=False):
    config_bytes = (ROOT / 'config/inspection_factory.json').read_bytes()
    config = json.loads(config_bytes)
    if max_keyframes is not None:
        if type(max_keyframes) is not int or max_keyframes < 2:
            raise ValueError('max_keyframes must be an integer of at least 2')
        config['max_keyframes'] = max_keyframes
    for phase, override in (('exploration', exploration_timeout), ('inspection', inspection_timeout)):
        timeout = config[phase]['timeout_s'] if override is None else override
        if (isinstance(timeout, bool) or not isinstance(timeout, (int, float))
                or not math.isfinite(timeout) or timeout <= 0):
            raise ValueError(f'{phase} timeout must be finite and positive')
        config[phase]['timeout_s'] = timeout
    if fast_test:
        config = fast_test_settings(config, factory=True)

    # Allow the existing 30 simulated seconds for startup, handoff and shutdown.
    minimum_limit = config['exploration']['timeout_s'] + config['inspection']['timeout_s'] + 30
    if simulation_limit is None:
        simulation_limit = minimum_limit
    if not math.isfinite(simulation_limit) or simulation_limit < minimum_limit:
        raise ValueError(f'Observer simulation limit must allow at least {minimum_limit} simulated seconds')
    world = (ROOT / 'worlds/pharmaceutical_plant_autonomous.wbt').read_text(encoding='utf-8')
    required = ('"--slam"', '"--rooms"', '"--auto"', '"config/inspection_factory.json"')
    if not all(value in world for value in required):
        raise ValueError('Factory automatic startup contract changed')
    world += '\nRobot { name "experiment_observer" supervisor TRUE controller "experiment_observer" }\n'
    field = json.loads((ROOT / 'config/temperature_field.json').read_text())
    noise = json.loads((ROOT / 'config/noise.json').read_text())
    project(destination, world, field, noise, False, simulation_limit)
    shutil.copytree(ROOT / 'worlds/factory_textures', destination / 'worlds/factory_textures')
    if fast_test or any(value is not None for value in (max_keyframes, exploration_timeout, inspection_timeout)):
        config_bytes = (json.dumps(config, indent=2) + '\n').encode('utf-8')
    (destination / 'config/inspection_factory.json').write_bytes(config_bytes)
    for name in ('temperature_field.json', 'noise.json'):
        shutil.copyfile(ROOT / 'config' / name, destination / 'config' / name)
    # Evaluation geometry is never read by the controller. Pin it separately so
    # a future layout edit cannot silently change an old run's offline verdict.
    (destination / 'evaluation').mkdir()
    shutil.copyfile(ROOT / 'docs/factory_scene/plant_layout.json',
                    destination / 'evaluation/plant_layout.json')
    # A refused stopped handoff cannot recover without a manual acknowledgement.
    # Detect the controller's explicit error event, without inspecting truth or
    # changing its navigation commands, rather than waiting hours at idle.
    observer = destination / 'controllers/experiment_observer/experiment_observer.py'
    text = observer.read_text(encoding='utf-8')
    helper = '''
recording=None
def controller_fault():
    global recording
    if recording is None:
        files=list((root/'logs').glob('robot_data_*.jsonl'))
        if not files: return False
        recording=files[0].open(encoding='utf-8')
    while True:
        position=recording.tell()
        line=recording.readline()
        if not line.endswith('\\n'):
            recording.seek(position)
            # Keep a terminal controller fault asserted through the shutdown grace.
            return (root/'observer_failure.json').exists()
        if ('"type": "integration_error"' in line or
                '"type": "estimation_error"' in line or
                '"type": "inspection_refused"' in line):
            event=json.loads(line)
            (root/'observer_failure.json').write_text(json.dumps(event))
            return True
'''
    text = text.replace('while r.step(ts)!=-1:', helper + '\nwhile r.step(ts)!=-1:')
    text = text.replace("failed=(root/'controller_error.txt').exists()",
                        "failed=(root/'controller_error.txt').exists() or controller_fault()")
    observer.write_text(text, encoding='utf-8')
    paths = [p for sub in ('integration', 'slam', 'localisation', 'perception',
                          'simulated_sensors', 'temperature_mapping', 'config')
             for p in (destination / sub).rglob('*') if p.suffix in ('.py', '.json')]
    paths += [destination / 'controllers/robot_interface/implementation.txt',
              destination / 'controllers/environment_supervisor/environment_supervisor.py',
              destination / 'controllers/experiment_observer/experiment_observer.py',
              destination / 'worlds/experiment.wbt',
              destination / 'evaluation/plant_layout.json']
    paths += [p for sub in ('textures', 'factory_textures')
              for p in (destination / 'worlds' / sub).rglob('*') if p.is_file()]
    manifest = {p.relative_to(destination).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
                for p in paths}
    (destination / 'source-manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    return destination


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--port', type=int, default=1780)
    parser.add_argument('--wall-timeout', type=float, default=43200)
    parser.add_argument('--simulation-limit', type=float,
                        help='Observer cutoff in simulated seconds (default: both phase budgets plus 30 s)')
    parser.add_argument('--max-keyframes', type=int, help='Maximum SLAM keyframes for this factory run')
    parser.add_argument('--exploration-timeout', type=float, help='Exploration budget in simulated seconds')
    parser.add_argument('--inspection-timeout', type=float, help='Inspection budget in simulated seconds')
    parser.add_argument('--fast-test', action='store_true', help='Use 0.35 m/s travel and 0.7 rad/s turns; retain safety and sampling settings')
    args = parser.parse_args()
    destination = prepare(args.output.resolve(), args.simulation_limit, max_keyframes=args.max_keyframes,
                          exploration_timeout=args.exploration_timeout, inspection_timeout=args.inspection_timeout,
                          fast_test=args.fast_test)
    print('Full factory project:', destination, flush=True)
    finished = launch(destination, args.webots, args.port, args.wall_timeout)
    print('Launcher finished:', finished, '(not an acceptance verdict)', flush=True)
    from scripts.report_factory_run import report
    print(json.dumps(report(destination, destination / 'factory-report.json'), indent=2))
    from scripts.audit_factory_run import audit
    result = audit(destination)
    (destination / 'factory-acceptance.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2))
    if not result['accepted']:
        sys.exit(1)
