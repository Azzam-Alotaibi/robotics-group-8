"""Independently verify retained contacts, physical return and mandatory coverage."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import zipfile

ROOT=Path(__file__).resolve().parents[1]


def rows(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence',type=Path,default=ROOT/'docs/validation/2026-11-23-navigation-regressions')
    parser.add_argument('--expected-outcomes',type=int,default=18)
    args=parser.parse_args();root=args.evidence
    index=json.loads((root/'evidence-index.json').read_text())
    for relative,expected in index['current_file_hashes'].items():
        actual=hashlib.sha256((ROOT/relative).read_bytes().replace(b'\r\n',b'\n')).hexdigest()
        assert actual==expected, f'Runtime/config/world changed after evidence collection: {relative}'
    for relative in {trial['source_archive'] for trial in index['trials']}:
        with zipfile.ZipFile(root/relative) as archive:
            assert archive.testzip() is None,relative
            for name,expected in json.loads(archive.read('hashes.json')).items():
                assert hashlib.sha256(archive.read(name).replace(b'\r\n',b'\n')).hexdigest()==expected,(relative,name)
    checked=[]
    for trial in index['trials']:
        if not trial['final_source']:continue
        assert trial['runtime_config_world_match'] and not trial['interrupted']
        result=json.loads((root/'trials'/trial['trial']/'results.json').read_text())
        assert len(result['pairs'])==result['planned_pairs'],'The recorded trial has unfinished pairs'
        for pair in result['pairs']:
            pairdir=root/'trials'/trial['trial']/f"layout_{pair['layout']}_seed_{pair['seed']}"
            mapping=rows(pairdir/'mapping/truth-trace.csv')
            grid=json.loads((pairdir/'map.json').read_text())
            assert (pairdir/'primary_lidar_map.json').exists(),'Missing height-specific likelihood map'
            for policy in pair.get('policies',[]):
                phase=pairdir/policy['strategy']
                assert json.loads((phase/'runtime-check.json').read_text())['matches_archived_source']
                config=json.loads((phase/'config/inspection.json').read_text())
                assert config['map_resolution_m']==.1 and config['require_safety_lidar']
                sensor=json.loads((phase/'sensor-metadata.json').read_text())['safety_lidar']
                assert sensor['horizontal_resolution']==360
                assert sensor['mount_translation_m']==[0.,0.,.165]
                assert abs(sensor['field_of_view_rad']-2*math.pi)<1e-12
                truth=rows(pairdir/policy['strategy']/'truth-trace.csv')
                last=truth[-1]
                error=math.hypot(float(last['x_m']),float(last['y_m'])+1.5)
                contacts=max(int(r['collision_events']) for r in mapping)+max(int(r['collision_events']) for r in truth)
                metrics=policy.get('metrics',{})
                assert abs(error-metrics['true_return_error_m'])<1e-8
                assert contacts==metrics['collisions']
                snapped={tuple(c) for c in policy.get('snapped_cells',[])}
                refinements={tuple(c) for c in policy.get('refinement_cells',[])}
                required={tuple(c) for c in policy['candidate_cells']}-snapped
                visited={tuple(math.floor((p-o)/grid['resolution_m']) for p,o in
                               zip(s['target_position_m'],grid['origin_xy_m'])) for s in policy['samples']}
                assert {tuple(c) for c in policy.get('abandoned_cells',[])}<=snapped|refinements
                passed=(policy['state']=='complete' and required<=visited and policy['remaining']==0
                        and contacts==0 and error<.35)
                checked.append({'trial':trial['trial'],'layout':pair['layout'],'seed':pair['seed'],
                                'policy':policy['strategy'],'passed':passed,'contacts':contacts,
                                'return_error_m':error,'mandatory_visited':len(required&visited),
                                'mandatory_total':len(required),'optional_abandoned':policy.get('abandoned_cells',[])})
    recorded=[r for r in index['outcomes'] if r['final_source']]
    assert len(checked)==len(recorded),'Some current-source outcomes lack independent physical traces'
    assert len(checked)==args.expected_outcomes, f'Expected {args.expected_outcomes} outcomes, retained {len(checked)}'
    print(json.dumps({'verified_current_source_outcomes':len(checked),
                      'passed':sum(c['passed'] for c in checked),'checks':checked},indent=2))
    if not checked or not all(c['passed'] for c in checked):raise SystemExit(1)


if __name__=='__main__':main()
