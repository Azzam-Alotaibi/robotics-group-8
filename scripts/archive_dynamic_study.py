"""Retain source-pinned evidence from completed five-seed runner pairs.

This can be repeated while the runners progress. The verifier still requires
every planned pair before it can report a completed study.
"""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def normalized(path):
    return hashlib.sha256(path.read_text(encoding='utf-8-sig').replace('\r\n', '\n').encode()).hexdigest()


def copy(source, dest):
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(source, dest)


def compress(source, dest):
    with source.open('rb') as src, dest.open('wb') as out:
        with gzip.GzipFile(filename='', mode='wb', fileobj=out, mtime=0) as gz:
            shutil.copyfileobj(src, gz)


def archive(sources, output):
    sources = [p.resolve() for p in sources]
    assert len(sources) == 3
    output.mkdir(parents=True, exist_ok=True)
    runtime = {name: normalized(sources[0] / 'source_snapshot' / name)
               for name in read(sources[0] / 'runtime_manifest.json')}
    for source in sources:
        actual = {name: normalized(source / 'source_snapshot' / name)
                  for name in read(source / 'runtime_manifest.json')}
        assert actual == runtime, 'Sources use different runtime implementations'
    metadata = {'layouts': [0, 1, 2], 'seeds': [0, 1, 2, 3, 4],
                'random_hotspots': True, 'cart_y_m': -1.5,
                'source_roots': list(map(str, sources)),
                'runtime_manifest_sha256': hashlib.sha256(json.dumps(runtime, sort_keys=True).encode()).hexdigest()}
    if (output / 'study.json').exists():
        assert read(output / 'study.json') == metadata, 'Do not overwrite a different study'
    (output / 'study.json').write_text(json.dumps(metadata, indent=2), encoding='utf-8')
    (output / 'runtime-source.json').write_text(json.dumps(runtime, indent=2), encoding='utf-8')
    completed = 0
    for index, source in enumerate(sources):
        for name in ('source_manifest.json', 'runtime_manifest.json'):
            copy(source / name, output / f'layout-{index}-{name}')
        if not (source / 'results.json').exists():
            continue
        report = read(source / 'results.json')
        assert report['planned_pairs'] == 5 and report['dynamic'] is True
        assert report['random_hotspots'] is True and report['cart_route_y_m'] == -1.5
        copy(source / 'results.json', output / f'layout-{index}-runner-results.json')
        for pair in report['pairs']:
            assert pair['layout'] == index and 0 <= pair['seed'] <= 4
            completed += 1
            original_pair = source / f'layout_{index}_seed_{pair["seed"]}'
            saved_pair = output / original_pair.name
            full_recordings = {'mapping'} if pair['state'] == 'mapping_failed' else set()
            for run in pair['policies']:
                metrics = run.get('metrics') or {}
                if not (run['state'] == 'complete' and metrics.get('return_success') is True
                        and metrics.get('collisions') == 0
                        and metrics.get('dynamic_actor', {}).get('drive_tracking_verified') is True):
                    full_recordings.add(run['strategy'])
                if metrics.get('mapping_collisions'):
                    full_recordings.add('mapping')
            for phase in ('mapping', 'uniform', 'adaptive'):
                original = original_pair / phase
                if not original.exists():
                    continue
                saved = saved_pair / phase
                saved.mkdir(parents=True, exist_ok=True)
                for name, expected in runtime.items():
                    actual = original / name
                    if name == 'controllers/robot_interface/robot_interface.py':
                        actual = actual.with_name('implementation.txt')
                    assert normalized(actual) == expected, (original, name)
                for name in ('launcher_outcome.json', 'observer_result.json', 'webots_stdout.txt',
                             'webots_stderr.txt', 'controller_error.txt'):
                    if (original / name).exists():
                        copy(original / name, saved / name)
                copy(original / 'worlds/experiment.wbt', saved / 'experiment.wbt')
                for name in ('inspection.json', 'noise.json', 'experiment_field.json'):
                    copy(original / 'config' / name, saved / ('config-' + name))
                for pattern, name in (('inspection_*.json', 'mission.json'), ('exploration_*.json', 'exploration.json')):
                    files = sorted((original / 'logs').glob(pattern))
                    if files:
                        assert len(files) == 1
                        copy(files[0], saved / name)
                truth = list((original / 'logs').glob('ground_truth_*.jsonl'))
                if truth:
                    assert len(truth) == 1
                    compress(truth[0], saved / 'truth.jsonl.gz')
                robots = list((original / 'logs').glob('robot_data_*.jsonl'))
                provenance = {'runtime_files_verified': len(runtime),
                              'runtime_manifest_sha256': metadata['runtime_manifest_sha256']}
                if robots:
                    assert len(robots) == 1
                    robot = robots[0]
                    provenance.update(original_recording_path=str(robot), original_recording_bytes=robot.stat().st_size,
                                      original_recording_sha256=digest(robot))
                    provenance['full_controller_recording_retained'] = phase in full_recordings
                    if phase in full_recordings:
                        compress(robot, saved / 'robot-recording.jsonl.gz')
                    keep = ('type', 'simulation_time_s', 'odometry', 'encoders_rad', 'pose_estimate',
                            'requested_motion', 'next_command', 'guard_state', 'inspection_state',
                            'navigation', 'exploration_state', 'reason', 'error')
                    truncated = False
                    with robot.open(encoding='utf-8') as src, gzip.open(saved / 'navigation.jsonl.gz', 'wt', encoding='utf-8') as out:
                        for line in src:
                            try:
                                row = json.loads(line)
                            except json.JSONDecodeError:
                                if line.endswith('\n') or src.read(1):
                                    raise
                                truncated = True
                                break
                            out.write(json.dumps({key: row[key] for key in keep if key in row}) + '\n')
                    provenance['controller_recording_truncated_tail'] = truncated
                (saved / 'provenance.json').write_text(json.dumps(provenance, indent=2), encoding='utf-8')
                if phase == 'mapping':
                    maps = sorted((original / 'logs').glob('slam_*/map.json'))
                    if maps:
                        assert len(maps) == 1
                        for name in ('map.json', 'primary_lidar_map.json', 'handoff.json'):
                            if (maps[0].parent / name).exists():
                                copy(maps[0].parent / name, saved / name)
    print(json.dumps({'reported_pairs_archived': completed, 'planned_pairs': 15, 'output': str(output)}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', nargs=3, type=Path, help='Layout 0, 1 and 2 runner output directories, in that order')
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    archive(args.sources, args.output)
