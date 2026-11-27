"""Audit productive-translation protection and its physical checkpoint controls."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.verify_guarded_turn_qualification import audit_run,normalized,read
from scripts.verify_dynamic_study import evaluate_policy,verify as verify_study

DEFAULT=ROOT/'docs/validation/2026-11-26-translation-refuge-recovery'


def verify(folder,historical=False):
    inventory={p.relative_to(folder).as_posix() for p in folder.rglob('*') if p.is_file()
               and p.name not in ('evidence-index.json','verification.json')}
    index=read(folder/'evidence-index.json')
    assert inventory==set(index),'Retained inventory changed'
    for name,entry in index.items():
        data=(folder/name).read_bytes()
        assert len(data)==entry['bytes'] and hashlib.sha256(data).hexdigest()==entry['sha256'],name
    runtime=read(folder/'runtime-source.json')
    matches=all(normalized(ROOT/name)==h for name,h in runtime.items())
    assert historical or matches,'Runtime differs: use --historical for an earlier source'
    baseline=read(folder/'baseline-runtime.json')
    assert baseline==read(ROOT/'docs/validation/2026-11-26-guarded-turn-qualification/runtime-source.json')
    assert sorted(k for k in runtime if runtime[k]!=baseline[k])==['integration/inspection.py']
    assert normalized(folder/'source/inspection.py')==runtime['integration/inspection.py']
    assert normalized(folder/'source/baseline-inspection.py')==baseline['integration/inspection.py']
    gate=read(folder/'component-gate.json')
    expected={'test_autonomy.py':70,'test_navigation_regressions.py':19,'test_integration.py':13,
              'test_localisation.py':10,'test_pose_correction_guard.py':7,'test_refuge_recovery.py':7,
              'test_guarded_turn.py':9,'test_logical_refuge.py':7}
    assert gate['passed'] and gate['total']==142 and gate['runtime']==runtime
    assert {r['test']:r['passed'] for r in gate['tests']}==expected
    for name,count in expected.items():
        text=(folder/'component-tests'/f'{name}.txt').read_text(encoding='utf-8')
        assert re.search(rf'Ran {count} tests?\b',text) and text.rstrip().endswith('OK'),name
    manifest=read(folder/'manifest.json')
    assert manifest['baseline_commit']=='4ce0b71be1e5f6bf4a273fa335f520c064c6a69d'
    cases={'layout_1_seed_1/uniform','layout_1_seed_3/adaptive',
           'checkpoints/static-l0s4-uniform','checkpoints/static-l1s4-uniform'}
    assert {r['key'] for r in manifest['runs']}==cases and len(manifest['runs'])==4
    for run in manifest['runs']:
        assert run['dynamic']==(not run['key'].startswith('checkpoints/'))
        base='docs/validation/2026-11-26-repaired-five-seed-dynamic/' if run['dynamic'] else 'docs/validation/2026-11-26-encoder-refuge-recovery/'
        assert run['original_phase']==base+run['key']
    after=[audit_run(folder,r,runtime) for r in manifest['runs']]
    before_pair=folder/'before/layout_1_seed_1'
    before=evaluate_policy(before_pair,'uniform')
    assert before['state']=='incomplete' and before['reason']=='dynamic_obstacle_timeout'
    assert not before['accepted'] and before['visited']==8 and before['mandatory']==10
    after_pair=folder/'layout_1_seed_1'
    for name in ('map.json','primary_lidar_map.json','handoff.json'):
        assert (before_pair/'mapping'/name).read_bytes()==(after_pair/'mapping'/name).read_bytes(),name
    for name in ('inspection','noise','experiment_field'):
        assert read(before_pair/'uniform'/f'config-{name}.json')==read(after_pair/'uniform'/f'config-{name}.json')
    canonical=lambda p:re.sub(r'("--load-map"\s+)"[^"\n]+"','MAP',p.read_text(encoding='utf-8'))
    assert canonical(before_pair/'uniform/experiment.wbt')==canonical(after_pair/'uniform/experiment.wbt')
    a,b=read(before_pair/'uniform/mission.json'),read(after_pair/'uniform/mission.json')
    assert a['candidate_cells']==b['candidate_cells'] and a['snapped_cells']==b['snapped_cells']
    fresh=None
    if manifest['selected_for_main']:
        installed=read(folder/'post-install-gate.json')
        installed_expected={**expected,'test_recovery_replay.py':14,'test_refuge_audit.py':3,
                            'test_dynamic_study_audit.py':4,'test_experiment_launcher.py':12}
        assert installed['runtime']==runtime and installed['total']==175
        assert {r['test']:r['passed'] for r in installed['tests']}==installed_expected
        for name,count in installed_expected.items():
            text=(folder/'post-install-checks'/f'{name}.txt').read_text(encoding='utf-8')
            assert re.search(rf'Ran {count} tests?\b',text) and text.rstrip().endswith('OK'),name
        study=ROOT/'docs/validation/2026-11-26-translation-five-seed-dynamic'
        assert read(study/'runtime-source.json')==runtime
        fresh=verify_study(study,historical)
        assert fresh['all_accepted'] and fresh['accepted_runs']==30
        assert all(r['accepted'] for r in after),'Do not select a candidate with a failed control'
    return {'runtime_matches_current':matches,'selected_for_main':manifest['selected_for_main'],
            'component_checks':142,'planned_checkpoints':4,'accepted_checkpoints':sum(r['accepted'] for r in after),
            'all_accepted':all(r['accepted'] for r in after),'runs':after,'unchanged_source_failure':before,
            'fresh_campaign_accepted':fresh['accepted_runs'] if fresh else None,
            'note':'Checkpoint outcomes and the separate fresh campaign are not pooled or substituted.'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,default=DEFAULT)
    parser.add_argument('--historical',action='store_true')
    parser.add_argument('--require-pass',action='store_true')
    args=parser.parse_args()
    result=verify(args.evidence,args.historical)
    print(json.dumps(result,indent=2))
    if args.require_pass and not result['all_accepted']:raise SystemExit(1)
