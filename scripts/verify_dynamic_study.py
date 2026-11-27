"""Audit all planned outcomes of the five-seed moving-cart study.

Read retained physical observations, including failed mappings and launches.
No numerical package or Webots installation is needed to verify the archive.
"""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.verify_dynamic_acceptance import audit_actor, read

DEFAULT = ROOT / 'docs/validation/2026-11-26-five-seed-dynamic'


def read_trace(path):
    """Retain an interrupted trace prefix without treating it as complete."""
    if not path.exists():
        return [], False
    rows = []
    with gzip.open(path, 'rt', encoding='utf-8') as handle:
        for line in handle:
            try:
                row = json.loads(line)
            except json.JSONDecodeError:
                if line.endswith('\n') or handle.read(1):
                    raise
                return rows, True
            if row.get('type') == 'sample':
                assert math.isfinite(row['simulation_time_s'])
                assert all(math.isfinite(row['true_pose'][key]) for key in ('x_m', 'y_m', 'theta_rad'))
                rows.append(row)
    return rows, False


def evaluate_policy(pair, strategy):
    """Compute physical acceptance without trusting controller completion."""
    mapping = pair / 'mapping'
    phase = pair / strategy
    mapping_truth, mapping_truncated = read_trace(mapping / 'truth.jsonl.gz')
    mapping_contacts = max((r['collision_events'] for r in mapping_truth), default=None)
    mapping_launch = read(mapping / 'launcher_outcome.json')
    exploration = read(mapping / 'exploration.json') if (mapping / 'exploration.json').exists() else {}
    mapping_ok = (mapping_launch['status'] == 'exited' and mapping_launch.get('returncode') == 0
                  and mapping_launch.get('observer_result_exists') is True
                  and exploration.get('state') == 'complete' and (mapping / 'map.json').exists())
    result = {'case': pair.name, 'strategy': strategy, 'accepted': False,
              'mapping_contacts': mapping_contacts, 'inspection_contacts': None,
              'true_return_error_m': None, 'mandatory': None, 'visited': None,
              'missing_mandatory': None, 'actor': None, 'failure_checks': []}
    if not mapping_ok:
        result.update(state='mapping_failed', reason=exploration.get('reason', mapping_launch['status']))
        result['failure_checks'].append('mapping_not_complete')
        return result
    truth, inspection_truncated = read_trace(phase / 'truth.jsonl.gz')
    if truth:
        result['inspection_contacts'] = max(r['collision_events'] for r in truth)
        result['physical_phase_distance_m'] = sum(math.dist(
            (a['true_pose']['x_m'], a['true_pose']['y_m']),
            (b['true_pose']['x_m'], b['true_pose']['y_m'])) for a, b in zip(truth, truth[1:]))
        end = truth[-1]['true_pose']
        result['true_return_error_m'] = math.dist((end['x_m'], end['y_m']), (0., -1.5))
        if all(r.get('actor_position_m') is not None for r in truth):
            result['actor'] = audit_actor(truth)
    launch = read(phase / 'launcher_outcome.json')
    if not (phase / 'mission.json').exists():
        result.update(state='no_result', reason=launch['status'])
        result['failure_checks'].append('missing_inspection_result')
        return result
    mission = read(phase / 'mission.json')
    grid = read(mapping / 'map.json')
    cell = lambda xy: tuple(math.floor((xy[i] - grid['origin_xy_m'][i]) / grid['resolution_m']) for i in range(2))
    mandatory = set(map(tuple, mission['candidate_cells'])) - set(map(tuple, mission['snapped_cells']))
    measured = {cell(s['target_position_m']) for s in mission['samples']}
    missing = sorted(mandatory - measured)
    result.update(state=mission['state'], reason=mission['reason'], mandatory=len(mandatory),
                  visited=mission['visited'], missing_mandatory=missing,
                  abandoned=mission['abandoned_cells'], elapsed_s=mission['elapsed_s'],
                  estimated_distance_m=mission['distance_estimated_m'])
    checks = {
        'physical_trace_incomplete': mapping_truncated or inspection_truncated,
        'mission_not_complete': mission['state'] != 'complete',
        'mandatory_points_missing': bool(missing) or mission['remaining'] != 0,
        'invalid_repeat_readings': any(len(s.get('readings_c', [])) != 3 or
            not all(math.isfinite(t) for t in s.get('readings_c', [])) for s in mission['samples']),
        'mapping_contacts': mapping_contacts != 0,
        'inspection_contacts': result['inspection_contacts'] != 0 or any(
            r['body_contact'] or r['contact_points_world_m'] for r in truth),
        'physical_return_outside_tolerance': result['true_return_error_m'] is None
            or not result['true_return_error_m'] < .35,
        'actor_motion_or_encounter_not_verified': not (result['actor'] or {}).get('accepted', False),
        'launcher_not_complete': launch['status'] != 'exited' or launch.get('returncode') != 0
            or launch.get('observer_result_exists') is not True,
    }
    result['failure_checks'] = [name for name, failed in checks.items() if failed]
    result['accepted'] = not result['failure_checks']
    return result


def verify(evidence, historical=False):
    for name, expected in read(evidence / 'evidence-index.json').items():
        content = (evidence / name).read_bytes()
        assert len(content) == expected['bytes'], f'Changed size: {name}'
        assert hashlib.sha256(content).hexdigest() == expected['sha256'], f'Changed evidence: {name}'
    runtime_matches = True
    for name, expected in read(evidence / 'runtime-source.json').items():
        content = (ROOT / name).read_text(encoding='utf-8-sig').replace('\r\n', '\n').encode()
        matches = hashlib.sha256(content).hexdigest() == expected
        runtime_matches = runtime_matches and matches
        assert historical or matches, f'Runtime changed: {name}'
    metadata = read(evidence / 'study.json')
    assert metadata['layouts'] == [0, 1, 2] and metadata['seeds'] == [0, 1, 2, 3, 4]
    assert metadata['random_hotspots'] is True and metadata['cart_y_m'] == -1.5
    outcomes = []
    for layout in metadata['layouts']:
        fields = set()
        for seed in metadata['seeds']:
            pair = evidence / f'layout_{layout}_seed_{seed}'
            field = read(pair / 'mapping/config-experiment_field.json')
            fields.add(json.dumps(field['hotspots'], sort_keys=True))
            assert field['seed'] == seed and len(field['hotspots']) == 2
            mapping_launch = read(pair / 'mapping/launcher_outcome.json')
            assert mapping_launch['wall_timeout_s'] == 1800.
            assert 'DEF DYNAMIC_OBSTACLE ' not in (pair / 'mapping/experiment.wbt').read_text(encoding='utf-8')
            mapping_trace, _ = read_trace(pair / 'mapping/truth.jsonl.gz')
            assert all(r.get('actor_position_m') is None for r in mapping_trace)
            original_world = original_config = original_noise = candidates = None
            for strategy in ('uniform', 'adaptive'):
                result = evaluate_policy(pair, strategy)
                outcomes.append({'layout': layout, 'seed': seed, **result})
                phase = pair / strategy
                if result['state'] == 'mapping_failed':
                    assert not phase.exists(), 'Unexpected inspection after failed mapping'
                    continue
                config = read(phase / 'config-inspection.json')
                assert config['require_safety_lidar'] is True and config['map_resolution_m'] == .1
                assert config['inspection']['radius_m'] == .32
                assert config['inspection']['linear_speed_m_s'] == .25
                assert config['inspection']['spacing_m'] == 1.2
                assert config['inspection']['timeout_s'] == 1790.
                assert config['inspection']['repeats'] == 3
                assert config['inspection']['snap_margin'] is False
                assert read(phase / 'config-experiment_field.json') == field
                noise = read(phase / 'config-noise.json')
                assert noise['seed'] == seed and noise['odometry_level'] == noise['lidar_level'] == 'low'
                world = (phase / 'experiment.wbt').read_text(encoding='utf-8')
                assert 'DEF DYNAMIC_OBSTACLE Solid { translation -1 -1.5 .4' in world
                assert '"--dynamic"' in world
                world = re.sub(r'"--strategy" "(?:uniform|adaptive)"', '"--strategy" "PAIRED"', world)
                if strategy == 'uniform':
                    original_world, original_config, original_noise = world, config, noise
                else:
                    assert world == original_world and config == original_config and noise == original_noise
                if (phase / 'mission.json').exists():
                    mission = read(phase / 'mission.json')
                    assert mission['return_tolerance_m'] == .08
                    if candidates is None:
                        candidates = mission['candidate_cells']
                    assert candidates == mission['candidate_cells'], 'Unpaired mandatory candidates'
        assert len(fields) == 5, 'Hotspot placement did not vary with seed'
    assert len(outcomes) == 30
    return {'scope': 'Windows Webots R2025a, three compact layouts, five seeds, central moving cart',
            'runtime_matches_current': runtime_matches, 'planned_policy_runs': 30,
            'accepted_runs': sum(r['accepted'] for r in outcomes),
            'completed_runs': sum(r['state'] == 'complete' for r in outcomes),
            'all_accepted': all(r['accepted'] for r in outcomes), 'runs': outcomes}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, default=DEFAULT)
    parser.add_argument('--historical', action='store_true')
    parser.add_argument('--require-pass', action='store_true')
    args = parser.parse_args()
    report = verify(args.evidence, args.historical)
    print(json.dumps(report, indent=2))
    if args.require_pass and not report['all_accepted']:
        raise SystemExit(1)
