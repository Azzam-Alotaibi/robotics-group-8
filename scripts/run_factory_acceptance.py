"""Run the real factory in an isolated project, preserving its selected config."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.run_inspection_experiments import project, launch


def prepare(destination, simulation_limit=43230):
    if simulation_limit < 43230:
        raise ValueError('A full attempt must allow both configured phase budgets')
    world = (ROOT / 'worlds/pharmaceutical_plant_autonomous.wbt').read_text(encoding='utf-8')
    required = ('"--slam"', '"--rooms"', '"--auto"', '"config/inspection_factory.json"')
    if not all(value in world for value in required):
        raise ValueError('Factory automatic startup contract changed')
    world += '\nRobot { name "experiment_observer" supervisor TRUE controller "experiment_observer" }\n'
    field = json.loads((ROOT / 'config/temperature_field.json').read_text())
    noise = json.loads((ROOT / 'config/noise.json').read_text())
    project(destination, world, field, noise, False, simulation_limit)
    shutil.copytree(ROOT / 'worlds/factory_textures', destination / 'worlds/factory_textures')
    # The world selects these original files, not the compact aliases prepared
    # by project(). Preserve their exact bytes, including the full phase budgets.
    for name in ('inspection_factory.json', 'temperature_field.json', 'noise.json'):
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
            return False
        if ('"type": "integration_error"' in line or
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
    parser.add_argument('--simulation-limit', type=float, default=43230)
    args = parser.parse_args()
    destination = prepare(args.output.resolve(), args.simulation_limit)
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
