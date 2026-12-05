"""Run the pinned three-room coursework demo in a fresh isolated project."""
import argparse
from datetime import datetime
import hashlib
import importlib
import json
import math
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parent
# Webots rewrites its per-world GUI file (.NAME.wbproj); it is not a run input.
GUI_STATE = '.wbproj'


def dependencies():
    for name in ('numpy', 'scipy', 'cv2'):
        try:
            module = importlib.import_module(name)
        except ImportError as error:
            raise RuntimeError('Install requirements.txt with this Python interpreter first') from error
        if name == 'cv2' and not hasattr(module, 'aruco'):
            raise RuntimeError('This OpenCV installation has no ArUco module')


def find_webots(explicit=None):
    candidates = [explicit, shutil.which('webots')]
    home = os.environ.get('WEBOTS_HOME')
    if home:
        candidates += [str(Path(home) / p) for p in
                       ('webots', 'webots.exe', 'msys64/mingw64/bin/webots.exe', 'Contents/MacOS/webots')]
    candidates += ['D:/Webots/msys64/mingw64/bin/webots.exe',
                   'C:/Program Files/Webots/msys64/mingw64/bin/webots.exe',
                   '/Applications/Webots.app/Contents/MacOS/webots', '/usr/local/webots/webots']
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return Path(candidate).resolve()
    raise RuntimeError('Webots was not found. Supply --webots with its executable path.')


SCENES = {
    # name: (template folder, default wall timeout in seconds)
    'three_room': ('template', 1800),
    'factory': ('factory_template', 6 * 3600),
}


CART = ('DEF DYNAMIC_OBSTACLE Solid { translation 0 0 -5 contactMaterial "cart_rollers" children [ Shape { '
        'appearance PBRAppearance { baseColor .9 .4 .1 } geometry Box { size .45 .45 .8 } } ] '
        'boundingObject Box { size .45 .45 .8 } physics Physics { density -1 mass 20 centerOfMass [ 0 0 -.25 ] } }\n')
# Corridor cart for --dynamic-cart: joins at 200 s (after exploration, which ends
# near 142 s in the accepted runs), patrols y = -2.0 m between x = -3 and 3 m at
# 0.15 m/s and yields when the robot is ahead within 0.75 m. Never mapped.
CART_ARGS = '"--dynamic" "--dynamic-start" "200" "--lane" "-2.0" "-3.0" "3.0"'


def add_cart(world):
    text = world.read_text(encoding='utf-8')
    supervisor = re.compile(r'(controller "environment_supervisor" controllerArgs \[ "--field" "[^"]+")')
    if len(supervisor.findall(text)) != 1 or text.count('DEF INSPECTION_ROBOT') != 1:
        raise ValueError('Unexpected supervisor or robot entry in the pinned world')
    text = supervisor.sub(lambda m: m.group(1) + ' ' + CART_ARGS, text)
    if text.count('WorldInfo {\n}') != 1:
        raise ValueError('Unexpected WorldInfo entry in the pinned world')
    # Same low-friction rollers and no idle-body sleeping as the 26 Nov cart campaign.
    text = text.replace('WorldInfo {\n}', 'WorldInfo {\n  physicsDisableTime 1000000000\n  contactProperties [ ContactProperties '
                        '{ material1 "cart_rollers" material2 "default" coulombFriction [ 0.02 ] bounce 0 } ]\n}')
    world.write_text(text.replace('DEF INSPECTION_ROBOT', CART + 'DEF INSPECTION_ROBOT'), encoding='utf-8')


def prepare(destination, strategy, scene='three_room', seed=None, dynamic_cart=False):
    if destination.exists():
        raise ValueError('Output already exists. Choose a fresh folder to preserve earlier results.')
    template = ROOT / SCENES[scene][0]
    pins = json.loads((template / 'source-manifest.json').read_text())
    for name, digest in pins.items():
        if name.endswith(GUI_STATE):
            continue  # Webots GUI state: Git-ignored and rewritten by Webots
        path = template / name
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise ValueError('Pinned template was modified or missing: ' + name)
    shutil.copytree(template, destination,
                    ignore=shutil.ignore_patterns('*' + GUI_STATE, '__pycache__', '*.pyc'))
    world = destination / 'worlds/experiment.wbt'
    text = world.read_text(encoding='utf-8')
    setting = re.compile(r'"--strategy" "[a-z]+"')
    if len(setting.findall(text)) != 1:
        raise ValueError('Unexpected strategy setting in the pinned world')
    world.write_text(setting.sub(f'"--strategy" "{strategy}"', text), encoding='utf-8')
    if seed is not None:
        # Repeat the same scene under another encoder/LiDAR noise realisation
        # and another temperature-reading noise stream. Hotspots do not move.
        noise = destination / 'config/noise.json'
        values = json.loads(noise.read_text(encoding='utf-8'))
        values['seed'] = int(seed)
        noise.write_text(json.dumps(values), encoding='utf-8')
        field_name = re.search(r'"--field" "([^"]+)"', world.read_text(encoding='utf-8'))
        field = destination / (field_name.group(1) if field_name else 'config/temperature_field.json')
        values = json.loads(field.read_text(encoding='utf-8'))
        values['seed'] = int(seed)
        field.write_text(json.dumps(values), encoding='utf-8')
    if dynamic_cart:
        add_cart(world)
    for controller in (destination / 'controllers').iterdir():
        if controller.is_dir():
            (controller / 'runtime.ini').write_text(
                '[python]\nCOMMAND = ' + Path(sys.executable).as_posix() + '\n', encoding='utf-8')
    # Freeze inputs only after interpreter paths and the policy are configured.
    pins = {p.relative_to(destination).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for folder in ('integration', 'slam', 'localisation', 'perception', 'simulated_sensors',
                           'temperature_mapping', 'controllers', 'config', 'worlds', 'evaluation')
            for p in (destination / folder).rglob('*') if p.is_file() and not p.name.endswith(GUI_STATE) and '__pycache__' not in p.parts}
    (destination / 'source-manifest.json').write_text(json.dumps(pins, indent=2), encoding='utf-8')
    return destination


def latest_sample(destination):
    files = list((destination / 'logs').glob('robot_data*.jsonl'))
    if not files:
        return None
    with files[0].open('rb') as stream:
        stream.seek(max(0, files[0].stat().st_size - 200000))
        for line in reversed(stream.read().splitlines()):
            try:
                row = json.loads(line)
            except ValueError:
                continue
            if row.get('type') == 'sample':
                return row
    return None


def launch(destination, executable, port, wall_timeout, show=False):
    from scripts.process_cleanup import isolated_process_options, stop_owned_process_tree
    command = [str(executable), '--mode=fast', '--stdout', '--stderr', f'--port={port}']
    if not show:
        command += ['--batch', '--minimize', '--no-rendering']
    command.append(str(destination / 'worlds/experiment.wbt'))
    options = isolated_process_options()
    if show and os.name == 'nt':
        options.pop('startupinfo', None)
    started = time.monotonic()
    outcome = dict(status='starting', command=command, wall_timeout_s=wall_timeout)
    with (destination / 'webots_stdout.txt').open('w') as out, \
            (destination / 'webots_stderr.txt').open('w') as err:
        process = subprocess.Popen(command, stdout=out, stderr=err, **options)
        outcome['pid'] = process.pid
        last_print = -math.inf
        try:
            while process.poll() is None:
                elapsed = time.monotonic() - started
                if elapsed >= wall_timeout:
                    outcome.update(status='wall_timeout', cleanup=stop_owned_process_tree(process))
                    break
                if elapsed - last_print >= 20:
                    row = latest_sample(destination)
                    if row:
                        phase = row.get('inspection_state') or row.get('exploration_state') or 'starting'
                        print(f"Simulation {row['simulation_time_s']:.0f} s | {phase} | "
                              f"guard={row.get('guard_state', 'unknown')}", flush=True)
                    else:
                        print('Waiting for Webots and controllers to start...', flush=True)
                    last_print = elapsed
                time.sleep(1)
            if outcome['status'] == 'starting':
                outcome.update(status='exited', returncode=process.returncode)
        except BaseException:
            outcome.update(status='interrupted', cleanup=stop_owned_process_tree(process))
            raise
        finally:
            outcome['elapsed_wall_s'] = time.monotonic() - started
            outcome['observer_result_exists'] = (destination / 'observer_result.json').exists()
            (destination / 'launcher_outcome.json').write_text(json.dumps(outcome, indent=2), encoding='utf-8')
    return outcome


def evaluate(destination):
    # Layout and simulator truth are read by evaluators only, after execution.
    sys.path.insert(0, str(destination))
    from scripts.audit_factory_run import audit
    from scripts.report_factory_run import report
    result = audit(destination)
    (destination / 'acceptance.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
    report(destination, destination / 'run-report.json')
    status = 'PASS' if result['accepted'] else 'FAIL'
    summary = '\n'.join([
        f'{status}: {destination.name}',
        f"Contacts: {result.get('collision_events')}",
        f"Mandatory sampling points: {result.get('mandatory')}",
        f"Real return error (m): {result.get('physical_return_error_m')}",
        f"Failed checks: {', '.join(result.get('failed_checks', [])) or 'none'}",
        'See acceptance.json and run-report.json for recorded evidence.',
    ])
    (destination / 'RESULT.txt').write_text(summary + '\n', encoding='utf-8')
    print(summary, flush=True)
    try:
        from plot_results import plot
        plot(destination)
    except (ImportError, ValueError, OSError) as error:
        print('Optional result figure unavailable: ' + str(error), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', choices=tuple(SCENES), default='three_room',
                        help='three_room: accepted coursework demo; factory: 17-region pharmaceutical plant')
    parser.add_argument('--strategy', choices=('uniform', 'adaptive', 'route'),
                        help='Default: uniform for three_room, route for factory')
    parser.add_argument('--seed', type=int, help='Noise seed for encoders, LiDAR and temperature readings')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--webots')
    parser.add_argument('--port', type=int, default=2020)
    parser.add_argument('--wall-timeout', type=float, help='Default: 30 min (three_room), 6 h (factory)')
    parser.add_argument('--show', action='store_true', help='Show 3D rendering during the same automatic mission')
    parser.add_argument('--prepare-only', action='store_true')
    parser.add_argument('--dynamic-cart', action='store_true',
                        help='three_room only: an unmapped cart patrols the corridor from 200 s')
    args = parser.parse_args()
    args.strategy = args.strategy or ('route' if args.scene == 'factory' else 'uniform')
    if args.dynamic_cart and args.scene != 'three_room':
        parser.error('--dynamic-cart is defined for the three_room scene only')
    if args.wall_timeout is None:
        args.wall_timeout = SCENES[args.scene][1]
    if not math.isfinite(args.wall_timeout) or args.wall_timeout <= 0:
        parser.error('Wall timeout must be positive and finite')
    if not 1024 <= args.port <= 65535:
        parser.error('Port must be between 1024 and 65535')
    dependencies()
    executable = None if args.prepare_only else find_webots(args.webots)
    destination = (args.output or ROOT / 'runs' /
                   (datetime.now().strftime('%Y%m%d_%H%M%S_%f') + f'_{args.scene}_{args.strategy}'
                    + ('' if args.seed is None else f'_seed{args.seed}') + ('_cart' if args.dynamic_cart else ''))).resolve()
    prepare(destination, args.strategy, args.scene, args.seed, args.dynamic_cart)
    print('Fresh demo project: ' + str(destination), flush=True)
    if args.prepare_only:
        return 0
    launch(destination, executable, args.port, args.wall_timeout, args.show)
    return 0 if evaluate(destination)['accepted'] else 1


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, ValueError, OSError) as error:
        print('Demo could not run: ' + str(error), file=sys.stderr)
        raise SystemExit(2)
