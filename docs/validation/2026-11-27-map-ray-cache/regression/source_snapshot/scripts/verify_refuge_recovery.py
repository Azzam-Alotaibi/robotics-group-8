"""Audit source-pinned physical recovery and regression records, without Webots."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.verify_dynamic_study import evaluate_policy, read_trace
from scripts.verify_dynamic_acceptance import read

DEFAULT = ROOT / 'docs/validation/2026-11-26-encoder-refuge-recovery'


def normalized(path):
    return hashlib.sha256(path.read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()).hexdigest()


def audit_static(folder):
    """Keep startup failures and missing physical observations as failures."""
    launch = read(folder / 'launcher_outcome.json')
    truth, truncated = read_trace(folder / 'truth.jsonl.gz')
    if not (folder / 'mission.json').exists() or not truth or truncated:
        return {'case':folder.name, 'state':'no_result', 'accepted':False,
                'reason':'missing_or_incomplete_physical_result', 'inspection_contacts':None,
                'true_return_error_m':None}
    mission = read(folder / 'mission.json')
    original = read(folder / 'original-mission.json')
    config = read(folder / 'config.json')
    assert config == read(folder / 'original-config.json')
    assert (folder / 'experiment.wbt').read_text(encoding='utf-8') == (folder / 'original-world.wbt').read_text(encoding='utf-8')
    contract = read(folder / 'baseline-candidate-contract.json')
    baseline = read(ROOT / 'docs/validation/2026-11-26-five-seed-dynamic/runtime-source.json')
    assert contract['inspection_source_sha256'] == baseline['integration/inspection.py']
    assert contract['map_sha256'] == hashlib.sha256((folder / 'map.json').read_bytes()).hexdigest()
    assert contract['config_sha256'] == hashlib.sha256(json.dumps(config,sort_keys=True).encode()).hexdigest()
    assert mission['candidate_cells'] == contract['candidate_cells'], 'Changed pre-fix candidate contract'
    assert mission['snapped_cells'] == contract['snapped_cells'], 'Changed pre-fix optional point contract'
    mandatory = set(map(tuple,mission['candidate_cells'])) - set(map(tuple,mission['snapped_cells']))
    original_required = set(map(tuple,original['candidate_cells'])) - set(map(tuple,original['snapped_cells']))
    assert mandatory == original_required, 'Changed original mandatory points'
    grid = read(folder / 'map.json')
    cell = lambda xy: tuple(math.floor((xy[i]-grid['origin_xy_m'][i])/grid['resolution_m']) for i in range(2))
    missing = sorted(mandatory - {cell(s['target_position_m']) for s in mission['samples']})
    mapping, mapping_truncated = read_trace(folder / 'mapping-truth.jsonl.gz')
    contacts = max((r['collision_events'] for r in truth),default=None)
    mapping_contacts = max((r['collision_events'] for r in mapping),default=None)
    end = truth[-1]['true_pose']
    error = math.dist((end['x_m'],end['y_m']),(0.,-1.5))
    repeats_ok = all(len(s.get('readings_c', [])) == 3 and
                     all(math.isfinite(t) for t in s['readings_c']) for s in mission['samples'])
    no_actor = all(r.get('actor_position_m') is None for r in truth)
    checks = {'mission_not_complete':mission['state'] != 'complete',
              'mandatory_points_missing':bool(missing) or mission['remaining'] != 0,
              'mapping_contacts':mapping_contacts != 0 or mapping_truncated,
              'inspection_contacts':contacts != 0 or any(r['body_contact'] or r['contact_points_world_m'] for r in truth),
              'invalid_repeat_readings':not repeats_ok,
              'unexpected_actor':not no_actor,
              'physical_return_outside_tolerance':not error < .35,
              'launcher_not_complete':launch['status'] != 'exited' or launch.get('returncode') != 0 or
                   launch.get('observer_result_exists') is not True}
    assert mission['return_tolerance_m'] == .08
    return {'case':folder.name,'state':mission['state'],'reason':mission['reason'],
            'accepted':not any(checks.values()),'failure_checks':[k for k,v in checks.items() if v],
            'mandatory':len(mandatory),'visited':mission['visited'],'missing_mandatory':missing,
            'inspection_contacts':contacts,'mapping_contacts':mapping_contacts,'true_return_error_m':error,
            'elapsed_s':mission['elapsed_s'],'repeats_verified':repeats_ok,'no_dynamic_actor_verified':no_actor,
            'upstream_optional_removed':sorted(set(map(tuple,original['snapped_cells']))-set(map(tuple,mission['snapped_cells']))),
            'upstream_optional_added':sorted(set(map(tuple,mission['snapped_cells']))-set(map(tuple,original['snapped_cells'])))}


def verify(evidence, historical=False):
    index = read(evidence / 'evidence-index.json')
    inventory = {p.relative_to(evidence).as_posix() for p in evidence.rglob('*') if p.is_file()
                 and p.name not in ('evidence-index.json','verification.json')}
    assert inventory == set(index), 'Retained file inventory changed'
    for name, expected in index.items():
        content = (evidence / name).read_bytes()
        assert len(content) == expected['bytes'] and hashlib.sha256(content).hexdigest() == expected['sha256'], name
    matches = all(normalized(ROOT / name) == digest for name,digest in read(evidence / 'runtime-source.json').items())
    assert historical or matches, 'Runtime changed: use --historical for archived experiments'
    manifest = read(evidence / 'manifest.json')
    assert manifest['baseline_commit'] == '7d0a5b27a508a188604d2a1ef848fcabd785116e'
    keys = {(r['pair'],r['strategy']) for r in manifest['dynamic_runs']}
    assert len(keys) == len(manifest['dynamic_runs']), 'Duplicate planned comparison'
    if manifest['selected_for_main']:
        expected = {(f'layout_{l}_seed_0',s) for l in range(3) for s in ('uniform','adaptive')}
        expected |= {('layout_0_seed_1',s) for s in ('uniform','adaptive')}
        expected |= {('layout_0_seed_3',s) for s in ('uniform','adaptive')}
        assert keys == expected, 'Missing repaired case or paired dynamic regression'
        assert manifest['static_checkpoints'] == ['static-l0s4-uniform','static-l1s4-uniform']
    outcomes = []
    baseline = ROOT / 'docs/validation/2026-11-26-five-seed-dynamic'
    for run in manifest['dynamic_runs']:
        pair, strategy = run['pair'], run['strategy']
        folder, original = evidence / pair, baseline / pair
        for name in ('map.json','primary_lidar_map.json','handoff.json'):
            assert (folder / 'mapping' / name).read_bytes() == (original / 'mapping' / name).read_bytes(), name
        phase = folder / strategy
        for name in ('inspection','noise','experiment_field'):
            assert read(phase / f'config-{name}.json') == read(original / strategy / f'config-{name}.json'), name
        assert (phase / 'experiment.wbt').read_text(encoding='utf-8') == (original / strategy / 'experiment.wbt').read_text(encoding='utf-8')
        mission = read(phase / 'mission.json') if (phase / 'mission.json').exists() else None
        if mission:
            assert mission['candidate_cells'] == read(original / strategy / 'mission.json')['candidate_cells']
            assert mission['return_tolerance_m'] == .08
        result = evaluate_policy(folder, strategy)
        before = evaluate_policy(original, strategy)
        final_guard = None
        if (phase / 'navigation.jsonl.gz').exists():
            with gzip.open(phase / 'navigation.jsonl.gz','rt',encoding='utf-8') as handle:
                for line in handle:
                    record = json.loads(line)
                    if record.get('type') == 'sample' and record.get('pose_estimate'):
                        final_guard = record['pose_estimate'].get('correction_guard')
        result.update(role=run['role'], baseline_state=before['state'], baseline_accepted=before['accepted'],
                      baseline_final_distance_m=before['true_return_error_m'],
                      baseline_elapsed_s=before.get('elapsed_s'), correction_guard=final_guard,
                      proactive_backoffs=(mission or {}).get('proactive_backoffs'),
                      body_refuge_releases=(mission or {}).get('body_refuge_releases'))
        outcomes.append(result)
    static = []
    for name in manifest['static_checkpoints']:
        folder = evidence / 'checkpoints' / name
        world = (folder / 'experiment.wbt').read_text(encoding='utf-8')
        assert 'DEF DYNAMIC_OBSTACLE' not in world and '"--dynamic"' not in world
        cfg = read(folder / 'config.json')
        assert cfg['require_safety_lidar'] is True and cfg['map_resolution_m'] == .1
        assert cfg['inspection']['radius_m'] == .32 and cfg['inspection']['repeats'] == 3
        assert cfg['inspection']['linear_speed_m_s'] == .25 and cfg['inspection']['spacing_m'] == 1.2
        static.append(audit_static(folder))
    assert len(outcomes)+len(static) == manifest['planned_total']
    return {'scope':manifest['scope'], 'variant':manifest['variant'],
            'selected_for_main':manifest['selected_for_main'], 'runtime_matches_current':matches,
            'planned_total':manifest['planned_total'],
            'accepted_total':sum(r['accepted'] for r in outcomes+static),
            'repaired_original_failures':sum(not r['baseline_accepted'] and r['accepted'] for r in outcomes),
            'dynamic_regressions':sum(r['baseline_accepted'] and not r['accepted'] for r in outcomes),
            'all_accepted':all(r['accepted'] for r in outcomes+static),
            'dynamic_runs':outcomes, 'static_checkpoints':static}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,default=DEFAULT)
    parser.add_argument('--historical',action='store_true')
    parser.add_argument('--require-pass',action='store_true')
    args = parser.parse_args()
    result = verify(args.evidence,args.historical)
    print(json.dumps(result,indent=2))
    if args.require_pass and not result['all_accepted']:
        raise SystemExit(1)
