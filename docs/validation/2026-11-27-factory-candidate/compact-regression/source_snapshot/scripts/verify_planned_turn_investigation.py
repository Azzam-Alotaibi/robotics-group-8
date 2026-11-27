"""Audit a mixed-outcome investigation without declaring candidates deployed."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.verify_dynamic_study import evaluate_policy

DEFAULT=ROOT/'docs/validation/2026-11-26-planned-turn-investigation'
def read(path):return json.loads(path.read_text(encoding='utf-8-sig'))
def normalized(path):return hashlib.sha256(path.read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()).hexdigest()


def verify(folder,historical=False):
    index=read(folder/'evidence-index.json')
    inventory={p.relative_to(folder).as_posix() for p in folder.rglob('*') if p.is_file() and p.name not in ('evidence-index.json','verification.json')}
    assert inventory==set(index),'Retained inventory changed'
    for name,entry in index.items():
        content=(folder/name).read_bytes()
        assert len(content)==entry['bytes'] and hashlib.sha256(content).hexdigest()==entry['sha256'],name
    manifest=read(folder/'manifest.json')
    assert manifest['candidate_selected_for_main'] is False
    assert manifest['candidate_physical_results']=='pending'
    assert manifest['combined_candidate']['selected_for_main'] is False
    assert manifest['combined_candidate']['physical_results']=='pending'
    baseline=read(folder/'baseline-runtime.json')
    matches=all(normalized(ROOT/name)==digest for name,digest in baseline.items())
    assert historical or matches,'Main runtime changed; use --historical for these archived observations'
    for prefix,gate_name,logs in [('candidate','candidate-gate.json','component-tests'),
                                  ('combined-candidate','combined-candidate-gate.json','combined-component-tests')]:
        gate=read(folder/gate_name)
        assert gate['passed'] is True and gate['total']==135
        assert set(gate['runtime'])==set(baseline)
        expected={'test_autonomy.py':70,'test_navigation_regressions.py':19,'test_integration.py':13,
                  'test_localisation.py':10,'test_pose_correction_guard.py':7,'test_refuge_recovery.py':7,
                  'test_guarded_turn.py':9}
        assert len(gate['tests'])==len(expected) and {t['test']:t['passed'] for t in gate['tests']}==expected
        changed=sorted(name for name in baseline if gate['runtime'][name]!=baseline[name])
        assert changed==gate['changed']==['integration/footprint_search.py','integration/inspection.py']
        for name in changed:assert normalized(folder/prefix/name)==gate['runtime'][name],name
        assert sum(test['passed'] for test in gate['tests'])==135
        for test in gate['tests']:
            text=(folder/logs/(test['test']+'.txt')).read_text(encoding='utf-8')
            assert int(re.search(r'Ran (\d+) tests?',text)[1])==test['passed']
            assert '\nOK\n' in text and 'FAILED' not in text and 'Traceback' not in text
    campaign=ROOT/'docs/validation/2026-11-26-repaired-five-seed-dynamic'
    outcomes=[]
    for family,case,expected_runtime in [('unchanged-source','layout_2_seed_2',baseline),
                                        ('complete-refuge','layout_1_seed_3',read(folder/'complete-refuge-runtime.json'))]:
        pair=folder/family/case
        phase=pair/'adaptive'
        original=campaign/case/'adaptive'
        meta=read(phase/'replay-inputs.json')
        assert meta['runtime_sha256']==expected_runtime
        for name,digest in meta['checkpoint_sha256'].items():
            content=(pair/'mapping'/name).read_bytes()
            assert hashlib.sha256(content).hexdigest()==digest
            assert content==(campaign/case/'mapping'/name).read_bytes()
        for name in ('inspection','noise','experiment_field'):
            assert read(phase/f'config-{name}.json')==read(original/f'config-{name}.json')
        pattern=r'("--load-map"\s+)"[^"\n]+"'
        canonical=lambda p:re.sub(pattern,'MAP',(p/'experiment.wbt').read_text(encoding='utf-8'))
        assert canonical(phase)==canonical(original),'Changed world beyond its checkpoint path'
        result=evaluate_policy(pair,'adaptive')
        outcomes.append(result)
    assert outcomes[0]['state']=='no_result' and outcomes[0]['reason']=='wall_timeout' and not outcomes[0]['accepted']
    assert outcomes[1]['accepted'] and outcomes[1]['mandatory']==outcomes[1]['visited']==8
    assert outcomes[0]==manifest['unchanged_source_repeat']
    assert outcomes[1]==manifest['separate_complete_refuge_trial']
    changed=sorted(name for name in baseline if read(folder/'complete-refuge-runtime.json')[name]!=baseline[name])
    assert changed==['integration/inspection.py']
    assert normalized(folder/'complete-refuge-inspection.py')==read(folder/'complete-refuge-runtime.json')['integration/inspection.py']
    for variant in ('turn_direction','guarded_turn'):
        assert read(folder/'rejected'/variant/'decision.json')['selected'] is False
        assert 'FAILED (failures=1)' in (folder/'rejected'/variant/'autonomy-test.txt').read_text(encoding='utf-8')
    demonstration=read(folder/'recorded-candidate-command.json')
    assert hashlib.sha256((folder/'recorded-input.json').read_bytes()).hexdigest()==demonstration['input_sha256']
    assert demonstration['candidate_source_sha256']==read(folder/'candidate-gate.json')['runtime']['integration/footprint_search.py']
    assert demonstration['legacy_command'] is None and demonstration['new_command'][0]==0
    assert abs(demonstration['planned_turn_rad'])>math.pi
    assert demonstration['planned_turn_rad']*demonstration['legacy_shortest_turn_rad']<0
    assert demonstration['new_command'][1]*demonstration['planned_turn_rad']>0
    return {'scope':manifest['scope'],'baseline_runtime_matches_current':matches,
            'retained_physical_outcomes':outcomes,'accepted_physical_trials':1,'physical_trials':2,
            'candidate_selected_for_main':False,'candidate_physical_results':'pending',
            'candidate_component_tests':135,'combined_candidate_component_tests':135,
            'note':'Audit success reproduces this mixed-outcome report; it is not a deployment or all-missions-pass gate.'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,default=DEFAULT)
    parser.add_argument('--historical',action='store_true')
    args=parser.parse_args()
    print(json.dumps(verify(args.evidence,args.historical),indent=2))
