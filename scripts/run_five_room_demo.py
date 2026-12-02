"""Run a continuous five-room demonstration with an independent physical audit."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.five_room_layouts import five_room_layout
from scripts.run_inspection_experiments import project, layout_world, random_hotspots, launch
from scripts.audit_factory_run import audit
from scripts.report_factory_run import report
from integration.test_speed import fast_test_settings


def prepare(destination, layout=0, strategy='uniform', *, fast_test=False):
    if layout not in (0, 1, 2) or strategy not in ('uniform', 'adaptive'):
        raise ValueError('Choose layout 0, 1 or 2 and uniform or adaptive sampling')
    geometry = five_room_layout(layout)
    world, obstacles = layout_world(layout, five_rooms=geometry)
    world = world.replace('SPAWN_POSITION', '0 -1.5 .0975').replace('SPAWN_YAW', str(geometry['spawn'][2]))
    world = world.replace('ROBOT_ARGUMENTS', f'"--slam" "--rooms" "--auto" "--strategy" "{strategy}"')
    settings = json.loads((ROOT/'config/inspection.json').read_text())
    # The 1,500-frame single-room budget exhausted before all five rooms were mapped.
    settings['max_keyframes'] = 6000
    # The five-room route can leave the last matched scan's field of view.
    # Resume local matching on the existing encoder graph after five rejected
    # keyframes. The rejected reference itself remains excluded from occupancy.
    settings['slam']['reanchor_after_keyframes'] = 5
    # Reject physically impossible existing hypotheses before applying scans.
    # Keep the independent full-body correction guard and recovery timeout.
    settings['condition_body_prior'] = True
    settings.setdefault('exploration', {})['timeout_s'] = 3600
    settings['inspection']['timeout_s'] = 5400
    if fast_test:
        settings = fast_test_settings(settings)
    limit = settings['exploration']['timeout_s'] + settings['inspection']['timeout_s'] + 30
    field = {'base_temperature_c': 20, 'threshold_c': 25, 'sensor_noise_c': .1, 'seed': 0,
             'hotspots': random_hotspots(obstacles, 0, 2, geometry['rooms'])}
    noise = json.loads((ROOT/'config/noise.json').read_text())
    project(destination, world, field, noise, False, limit)
    (destination/'config/inspection.json').write_text(json.dumps(settings, indent=2), encoding='utf-8')
    evaluation = destination/'evaluation'
    evaluation.mkdir()
    (evaluation/'plant_layout.json').write_text(json.dumps({'rooms': geometry['rooms']}), encoding='utf-8')
    (evaluation/'geometry.json').write_text(json.dumps(geometry), encoding='utf-8')
    markers = {str(mid): room['code'] for room in geometry['rooms'] for mid in room['marker_ids']}
    (evaluation/'installed_markers.json').write_text(json.dumps(markers), encoding='utf-8')
    inputs = ('integration', 'slam', 'localisation', 'perception', 'simulated_sensors',
              'temperature_mapping', 'config', 'controllers', 'worlds', 'evaluation')
    manifest = {path.relative_to(destination).as_posix(): hashlib.sha256(path.read_bytes()).hexdigest()
                for folder in inputs for path in (destination/folder).rglob('*') if path.is_file()}
    (destination/'source-manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    return destination


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--layout', type=int, choices=(0, 1, 2), default=0)
    parser.add_argument('--strategy', choices=('uniform', 'adaptive'), default='uniform')
    parser.add_argument('--port', type=int, default=1902)
    parser.add_argument('--wall-timeout', type=float, default=14400)
    parser.add_argument('--fast-test', action='store_true', help='Use 0.24 m/s travel and 0.6 rad/s turns; retain safety and sampling settings')
    args = parser.parse_args()
    destination = prepare(args.output.resolve(), args.layout, args.strategy, fast_test=args.fast_test)
    launch(destination, args.webots, args.port, args.wall_timeout)
    report(destination, destination/'run-report.json')
    layout = json.loads((destination/'evaluation/plant_layout.json').read_text())
    markers = json.loads((destination/'evaluation/installed_markers.json').read_text())
    result = audit(destination, layout, markers)
    result['scope'] = 'One continuous five-room run; not a paired study or whole-factory certification.'
    (destination/'acceptance.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    print(json.dumps(result, indent=2), flush=True)
    if not result['accepted']:
        sys.exit(1)


if __name__ == '__main__':
    main()
