"""Independently audit the retained central-corridor moving-cart campaign.

This uses standard-library code only. Raw physical observations determine
contacts, cart motion and return error; controller completion alone cannot
pass a run. Historical failures remain failures in the resulting report.
"""
import argparse
import gzip
import hashlib
import json
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT / 'docs/validation/2026-11-26-dynamic-obstacles'


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def samples(path):
    with gzip.open(path, 'rt', encoding='utf-8') as stream:
        return [row for line in stream if (row := json.loads(line)).get('type') == 'sample']


def audit_actor(rows):
    """Check actual displacement, including intervals after a cart has yielded."""
    positions = [r['actor_position_m'] for r in rows]
    assert all(p is not None for p in positions), 'Missing actor observations'
    assert all(all(math.isfinite(v) for v in p) for p in positions)
    distance = sum(math.dist(a[:2], b[:2]) for a, b in zip(positions, positions[1:]))
    span = max(p[0] for p in positions) - min(p[0] for p in positions)
    stall = longest = duration = 0.
    for before, after in zip(rows, rows[1:]):
        dt = after['simulation_time_s'] - before['simulation_time_s']
        assert 0 < dt <= .5, 'Incomplete actor tracking interval'
        command = before['actor_command_m_s']
        assert command is not None and math.isfinite(command)
        if abs(command) >= .05:
            duration += dt
            speed = math.dist(before['actor_position_m'][:2], after['actor_position_m'][:2]) / dt
            stall = stall + dt if speed < .02 else 0.
            longest = max(longest, stall)
        else:
            stall = 0.
    nearest = min(math.dist((r['true_pose']['x_m'], r['true_pose']['y_m']), p[:2])
                  for r, p in zip(rows, positions))
    yielding = sum(bool(r['actor_yielding']) for r in rows)
    lane_error = max(abs(p[1] + 1.5) for p in positions)
    return {'distance_m': distance, 'x_span_m': span,
            'commanded_motion_s': duration, 'longest_commanded_stall_s': longest,
            'nearest_robot_centre_m': nearest, 'yield_steps': yielding,
            'maximum_central_lane_error_m': lane_error,
            'accepted': span >= 1.5 and distance >= 2. and duration >= 2.
                        and longest <= 2. and yielding > 0 and nearest < .8 and lane_error < .1}


def audit_checkpoint(folder, dynamic):
    mission = read(folder / 'mission.json')
    original = read(folder / 'original-mission.json')
    assert mission['candidate_cells'] == original['candidate_cells']
    assert read(folder / 'config.json') == read(folder / 'original-config.json')
    assert (folder / 'experiment.wbt').read_text(encoding='utf-8') == (folder / 'original-world.wbt').read_text(encoding='utf-8')
    assert mission['return_tolerance_m'] == .08
    grid = read(folder / 'map.json')
    cell = lambda xy: tuple(math.floor((xy[i] - grid['origin_xy_m'][i]) / grid['resolution_m']) for i in range(2))
    mandatory = set(map(tuple, mission['candidate_cells'])) - set(map(tuple, mission['snapped_cells']))
    missing = sorted(mandatory - {cell(s['target_position_m']) for s in mission['samples']})
    truth = samples(folder / 'truth.jsonl.gz')
    mapping = samples(folder / 'mapping-truth.jsonl.gz')
    contacts = max(r['collision_events'] for r in truth)
    mapping_contacts = max(r['collision_events'] for r in mapping)
    end = truth[-1]['true_pose']
    error = math.dist((end['x_m'], end['y_m']), (0., -1.5))
    actor = audit_actor(truth) if dynamic else None
    launch = read(folder / 'launcher_outcome.json')
    accepted = (mission['state'] == 'complete' and not missing and mission['remaining'] == 0
                and contacts == mapping_contacts == 0
                and not any(r['body_contact'] or r['contact_points_world_m'] for r in truth)
                and error < .35 and (not dynamic or actor['accepted'])
                and launch['status'] == 'exited' and launch['returncode'] == 0)
    return {'case': folder.name, 'state': mission['state'], 'visited': mission['visited'],
            'mandatory': len(mandatory), 'missing_mandatory': missing,
            'abandoned': mission['abandoned_cells'], 'inspection_contacts': contacts,
            'mapping_contacts': mapping_contacts, 'true_return_error_m': error,
            'actor': actor, 'accepted': accepted}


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
        assert historical or matches, f'Runtime changed: {name}; use --historical only to audit old evidence'
    outcomes = []
    for layout in (0, 1, 2):
        pair = evidence / f'layout_{layout}_seed_0'
        mapping = pair / 'mapping'
        grid = read(mapping / 'map.json')
        mapping_truth = samples(mapping / 'truth.jsonl.gz')
        assert all(r.get('actor_position_m') is None for r in mapping_truth)
        mapping_contacts = max(r['collision_events'] for r in mapping_truth)
        mapping_launcher = read(mapping / 'launcher_outcome.json')
        mapping_ok = (mapping_launcher['status'] == 'exited' and mapping_launcher['returncode'] == 0
                      and mapping_launcher['observer_result_exists']
                      and read(mapping / 'exploration.json')['state'] == 'complete')
        candidates = None
        paired_world = paired_config = paired_noise = None
        for strategy in ('uniform', 'adaptive'):
            phase = pair / strategy
            mission = read(phase / 'mission.json')
            assert historical or mission['return_tolerance_m'] == .08
            config = read(phase / 'config-inspection.json')
            assert config['inspection']['radius_m'] == .32
            assert config['map_resolution_m'] == .1
            assert config['require_safety_lidar'] is True
            assert config['inspection']['linear_speed_m_s'] == .25
            assert config['inspection']['spacing_m'] == 1.2
            assert config['inspection']['timeout_s'] == 1790.
            assert config['inspection']['repeats'] == 3
            assert config['inspection']['snap_margin'] is False
            world = (phase / 'experiment.wbt').read_text(encoding='utf-8')
            assert 'DEF DYNAMIC_OBSTACLE Solid { translation -1 -1.5 .4' in world
            assert '"--dynamic"' in world
            world = re.sub(r'"--strategy" "(?:uniform|adaptive)"', '"--strategy" "PAIRED"', world)
            noise = read(phase / 'config-noise.json')
            if candidates is None:
                candidates = mission['candidate_cells']
                paired_world, paired_config, paired_noise = world, config, noise
            assert mission['candidate_cells'] == candidates, 'Unpaired candidate identities'
            assert world == paired_world, 'Different physical checkpoint, map or fixture'
            assert config == paired_config and noise == paired_noise, 'Different paired configuration'
            cell = lambda xy: tuple(math.floor((xy[i] - grid['origin_xy_m'][i]) /
                                              grid['resolution_m']) for i in range(2))
            mandatory = set(map(tuple, candidates)) - set(map(tuple, mission['snapped_cells']))
            measured = {cell(s['target_position_m']) for s in mission['samples']}
            missing = sorted(mandatory - measured)
            truth = samples(phase / 'truth.jsonl.gz')
            contacts = max(r['collision_events'] for r in truth)
            contact_observed = any(r['body_contact'] or r['contact_points_world_m'] for r in truth)
            end = truth[-1]['true_pose']
            error = math.dist((end['x_m'], end['y_m']), (0., -1.5))
            actor = audit_actor(truth)
            launcher = read(phase / 'launcher_outcome.json')
            accepted = (mapping_ok and mission['state'] == 'complete' and not missing and mission['remaining'] == 0
                        and contacts == mapping_contacts == 0 and not contact_observed
                        and error < .35 and actor['accepted'] and launcher['status'] == 'exited'
                        and launcher['returncode'] == 0 and launcher['observer_result_exists'])
            outcomes.append({'layout': layout, 'seed': 0, 'strategy': strategy,
                             'state': mission['state'], 'reason': mission['reason'],
                             'visited': mission['visited'], 'mandatory': len(mandatory),
                             'missing_mandatory': missing, 'abandoned': mission['abandoned_cells'],
                             'mapping_contacts': mapping_contacts, 'inspection_contacts': contacts,
                             'true_return_error_m': error, 'elapsed_s': mission['elapsed_s'],
                             'actor': actor, 'accepted': accepted})
    checkpoints = []
    if not historical:
        checkpoints = [audit_checkpoint(evidence / 'checkpoints' / name, name.startswith('exact-'))
                       for name in ('exact-layout2-adaptive', 'static-l1s4-uniform', 'static-l0s4-uniform')]
    return {'scope': 'Three compact layouts, seed 0, two paired policies; Windows Webots R2025a',
            'runtime_matches_current': runtime_matches,
            'accepted_runs': sum(r['accepted'] for r in outcomes),
            'total_runs': len(outcomes),
            'all_accepted': all(r['accepted'] for r in outcomes + checkpoints),
            'runs': outcomes, 'checkpoint_regressions': checkpoints}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, default=DEFAULT)
    parser.add_argument('--require-pass', action='store_true')
    parser.add_argument('--historical', action='store_true', help='Audit an older runtime without claiming current-source verification')
    args = parser.parse_args()
    report = verify(args.evidence, args.historical)
    print(json.dumps(report, indent=2))
    if args.require_pass and not report['all_accepted']:
        raise SystemExit(1)
