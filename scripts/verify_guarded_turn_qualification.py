"""Recompute the selected fourteen physical checkpoint outcomes without Webots."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import re
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.replay_recovery_checkpoint import measurement_contract
from scripts.verify_dynamic_study import evaluate_policy
from scripts.verify_refuge_recovery import audit_static

DEFAULT=ROOT/'docs/validation/2026-11-26-guarded-turn-qualification'

def read(path):return json.loads(path.read_text(encoding='utf-8-sig'))
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def normalized(path):return hashlib.sha256(path.read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()).hexdigest()
def required(mission):return set(map(tuple,mission['candidate_cells']))-set(map(tuple,mission['snapped_cells']))


def audit_run(evidence,run,runtime,prefix=''):
    folder=evidence/prefix/run['key']
    original=ROOT/run['original_phase']
    metadata=read(folder/'replay-inputs.json')
    assert metadata['runtime_sha256']==runtime,'Mixed physical trial source'
    assert metadata['only_load_map_reference_rewritten'] is True
    mapping=folder.parent/'mapping' if run['dynamic'] else folder
    baseline_mapping=original.parent/'mapping' if run['dynamic'] else original
    for name,h in metadata['checkpoint_sha256'].items():
        # Perception state is preserved by preparation; some earlier audit
        # folders only retain the three navigation checkpoint inputs.
        if name=='perception_checkpoint.json' and not (mapping/name).exists():
            assert digest(baseline_mapping/name)==h
        else:
            assert digest(mapping/name)==h==digest(baseline_mapping/name),name
    assert set(('map.json','primary_lidar_map.json','handoff.json'))<=set(metadata['checkpoint_sha256'])
    assert digest(folder/'experiment.wbt')==metadata['world_sha256']
    pattern=r'("--load-map"\s+)"[^"\n]+"'
    canonical=lambda p:re.sub(pattern,'MAP',p.read_text(encoding='utf-8'))
    assert canonical(folder/'experiment.wbt')==canonical(original/'experiment.wbt'),'Changed world or spawn'
    aliases=('config-inspection.json','config-noise.json','config-experiment_field.json') if run['dynamic'] else ('config.json','noise.json','field.json')
    for alias in aliases:assert read(folder/alias)==read(original/alias),alias
    contract,path=measurement_contract(original)
    assert metadata['measurement_contract_sha256']==digest(path)==digest(folder/'required-contract.json')
    mission=read(folder/'mission.json')
    assert required(mission)==required(contract),'Required sampling set changed'
    assert mission['candidate_cells']==contract['candidate_cells'],'Candidate list changed'
    assert mission['snapped_cells']==contract['snapped_cells'],'Optional candidate list changed'
    assert mission['return_tolerance_m']==.08
    provenance=read(folder/'provenance.json')
    assert provenance['runtime_files_verified']==len(runtime)
    assert provenance['complete_physical_truth_retained'] is True
    recording=folder/'robot-recording.jsonl.gz'
    assert recording.exists()==provenance['full_controller_recording_retained']
    if recording.exists():
        h=hashlib.sha256();size=0
        with gzip.open(recording,'rb') as handle:
            while block:=handle.read(1024*1024):h.update(block);size+=len(block)
        assert h.hexdigest()==provenance['original_recording_sha256'] and size==provenance['original_recording_bytes']
    result=evaluate_policy(folder.parent,folder.name) if run['dynamic'] else audit_static(folder)
    result['case']=run['key']
    saved=read(folder/'runner-result.json')
    for name in ('accepted','state','reason','mandatory','visited','inspection_contacts','mapping_contacts','true_return_error_m'):
        assert result[name]==saved[name],(run['key'],name,'Physical audit differs from runner report')
    return result


def verify(evidence,historical=False):
    index=read(evidence/'evidence-index.json')
    inventory={p.relative_to(evidence).as_posix() for p in evidence.rglob('*') if p.is_file() and p.name not in ('evidence-index.json','verification.json')}
    assert inventory==set(index),'Retained inventory changed'
    for name,entry in index.items():
        p=evidence/name
        assert p.stat().st_size==entry['bytes'] and digest(p)==entry['sha256'],name
    runtime=read(evidence/'runtime-source.json')
    matches=all(normalized(ROOT/name)==h for name,h in runtime.items())
    assert historical or matches,'Runtime changed: use --historical to audit old qualification'
    gate=read(evidence/'component-gate.json')
    assert gate['runtime']==runtime and gate['passed'] and gate['total']==135
    expected={'test_autonomy.py':70,'test_navigation_regressions.py':19,'test_integration.py':13,
              'test_localisation.py':10,'test_pose_correction_guard.py':7,'test_refuge_recovery.py':7,'test_guarded_turn.py':9}
    assert {r['test']:r['passed'] for r in gate['tests']}==expected
    for name,count in expected.items():
        log=(evidence/'component-tests'/f'{name}.txt').read_text(encoding='utf-8')
        assert re.search(rf'Ran {count} tests?\b',log) and log.rstrip().endswith('OK'),name
    installed=read(evidence/'post-install-gate.json')
    installed_expected={**expected,'test_recovery_replay.py':14,'test_refuge_audit.py':3,'test_logical_refuge.py':5}
    assert installed['runtime']==runtime and installed['total']==157
    assert {r['test']:r['passed'] for r in installed['tests']}==installed_expected
    for name,count in installed_expected.items():
        log=(evidence/'post-install-checks'/f'{name}.txt').read_text(encoding='utf-8')
        assert re.search(rf'Ran {count} tests?\b',log) and log.rstrip().endswith('OK'),name
    changed=sorted(name for name,h in runtime.items() if h!=read(evidence/'baseline-runtime.json')[name])
    assert changed==gate['changed']==['integration/footprint_search.py','integration/inspection.py']
    for name in changed:assert normalized(evidence/'source'/name)==runtime[name]
    manifest=read(evidence/'manifest.json')
    assert manifest['selected_for_main'] and manifest['planned_total']==14 and manifest['component_checks']==135
    keys={r['key'] for r in manifest['runs']}
    dynamic={f'layout_{l}_seed_0/{s}' for l in range(3) for s in ('uniform','adaptive')}
    dynamic|={f'layout_0_seed_{seed}/{s}' for seed in (1,3) for s in ('uniform','adaptive')}
    dynamic|={'layout_1_seed_3/adaptive','layout_2_seed_2/adaptive'}
    assert keys==dynamic|{'checkpoints/static-l0s4-uniform','checkpoints/static-l1s4-uniform'}
    assert len(manifest['runs'])==len(keys)==14
    for r in manifest['runs']:
        assert r['dynamic']==(r['key'] in dynamic)
        base=('docs/validation/2026-11-26-repaired-five-seed-dynamic/' if r['dynamic'] else 'docs/validation/2026-11-26-encoder-refuge-recovery/')
        assert r['original_phase']==base+r['key']
    results=[audit_run(evidence,r,runtime) for r in manifest['runs']]
    intermediate_gate=read(evidence/'intermediate-gate.json')
    for name in intermediate_gate['changed']:
        assert normalized(evidence/'intermediate-source'/name)==intermediate_gate['runtime'][name]
    assert {r['key'] for r in manifest['intermediate_runs']}=={'layout_1_seed_3/adaptive','layout_2_seed_2/adaptive'}
    assert len(manifest['intermediate_runs'])==2
    intermediate=[audit_run(evidence,r,intermediate_gate['runtime'],'intermediate') for r in manifest['intermediate_runs']]
    assert [r['accepted'] for r in intermediate]==[False,True],'Intermediate failure must remain visible'
    return {'scope':manifest['scope'],'runtime_matches_current':matches,'component_checks':135,'post_install_checks':157,
            'planned_total':14,'accepted_total':sum(r['accepted'] for r in results),
            'all_accepted':all(r['accepted'] for r in results),
            'maximum_return_error_m':max(r['true_return_error_m'] for r in results),
            'inspection_contacts':sum(r['inspection_contacts'] for r in results),
            'runs':results,'intermediate_runs_excluded_from_qualification':intermediate}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,default=DEFAULT)
    parser.add_argument('--historical',action='store_true')
    parser.add_argument('--require-pass',action='store_true')
    args=parser.parse_args()
    result=verify(args.evidence,args.historical)
    print(json.dumps(result,indent=2))
    if args.require_pass and not result['all_accepted']:raise SystemExit(1)
