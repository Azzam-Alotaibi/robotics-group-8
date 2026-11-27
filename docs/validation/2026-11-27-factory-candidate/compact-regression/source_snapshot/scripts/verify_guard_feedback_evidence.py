"""Recompute guard-feedback physical acceptance from retained raw traces."""
import gzip
import ast
import hashlib
import json
import math
from pathlib import Path
import re

ROOT=Path(__file__).resolve().parents[1]
EVIDENCE=ROOT/'docs/validation/2026-11-25-guard-feedback'


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def samples(path):
    with gzip.open(path,'rt',encoding='utf-8') as handle:
        return [row for line in handle if (row:=json.loads(line)).get('type')=='sample']


def main():
    for name,record in read(EVIDENCE/'evidence-index.json').items():
        content=(EVIDENCE/name).read_bytes()
        assert len(content)==record['bytes'], f'Evidence size changed: {name}'
        assert hashlib.sha256(content).hexdigest()==record['sha256'], f'Evidence changed: {name}'
    source=read(EVIDENCE/'runtime-source.json')
    for name,expected in source['files'].items():
        content=(ROOT/name).read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()
        assert hashlib.sha256(content).hexdigest()==expected, f'Runtime changed: {name}'
    results=read(EVIDENCE/'physical-results.json')
    assert len(results)==7
    assert len({row['case'] for row in results})==7
    maximum=0.
    for row in results:
        folder=EVIDENCE/'physical'/row['case']
        mission=read(folder/'inspection.json')
        grid=read(folder/'map.json')
        assert hashlib.sha256((folder/'map.json').read_bytes()).hexdigest()==row['map_sha256']
        assert read(folder/'actual-config.json')==read(folder/'config.json')
        clean=lambda s:re.sub(r'"--load-map"\s*"[^"]+"','"--load-map" "CHECKPOINT"',s)
        assert clean((folder/'experiment.wbt').read_text())==clean((folder/'original-world.wbt').read_text())
        cell=lambda xy:tuple(math.floor((xy[i]-grid['origin_xy_m'][i])/grid['resolution_m']) for i in range(2))
        mandatory=set(map(tuple,mission['candidate_cells']))-set(map(tuple,mission['snapped_cells']))
        visited={cell(sample['target_position_m']) for sample in mission['samples']}
        assert not mandatory-visited, f'Missing mandatory points: {row["case"]}'
        truth=samples(folder/'truth.jsonl.gz')
        mapping=samples(folder/'mapping-truth.jsonl.gz')
        contacts=max(sample['collision_events'] for sample in truth)
        assert contacts==row['inspection_contacts']==0
        assert max(sample['collision_events'] for sample in mapping)==row['mapping_contacts_from_original']
        end=truth[-1]['true_pose']
        error=math.dist((end['x_m'],end['y_m']),(0.,-1.5))
        assert math.isclose(error,row['true_return_error_m'],abs_tol=1e-10)
        assert mission['state']==row['state']=='complete' and error<.35
        assert row['runtime_fingerprint']==source['runtime_fingerprint']
        assert row['accepted'] is True
        maximum=max(maximum,error)
    for suffix in ('l1s4','l2s3'):
        assert read(EVIDENCE/f'replay-before-{suffix}.json')['longest_idle_veto_latch_s']>1.
        assert read(EVIDENCE/f'replay-after-{suffix}.json')['longest_idle_veto_latch_s']==0.
    compatibility=read(EVIDENCE/'compatibility-results.json')
    assert len(compatibility)==3
    variant=EVIDENCE/'compatibility-runtime-inspection.py'
    def method(path,name):
        tree=ast.parse(path.read_text(encoding='utf-8'))
        node=next(n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and n.name==name)
        return ast.dump(node,include_attributes=False)
    assert method(variant,'update')==method(ROOT/'integration/inspection.py','update')
    for name in ('snap_to_reachable','near_small_obstacles'):
        assert method(variant,name)==method(EVIDENCE/'received-mac-inspection.py',name)
    for row in compatibility:
        folder=EVIDENCE/'compatibility'/row['case']
        mission=read(folder/'inspection.json')
        received=read(folder/'received-mac-outcome.json')
        assert mission['candidate_cells']==received['candidate_cells']
        grid=read(folder/'map.json')
        cell=lambda xy:tuple(math.floor((xy[i]-grid['origin_xy_m'][i])/grid['resolution_m']) for i in range(2))
        mandatory=set(map(tuple,mission['candidate_cells']))-set(map(tuple,mission['snapped_cells']))
        assert mandatory<={cell(sample['target_position_m']) for sample in mission['samples']}
        truth=samples(folder/'truth.jsonl.gz');end=truth[-1]['true_pose']
        error=math.dist((end['x_m'],end['y_m']),(0.,-1.5))
        assert max(sample['collision_events'] for sample in truth)==0
        assert mission['state']=='complete' and error<.35
        assert math.isclose(error,row['true_return_error_m'],abs_tol=1e-10)
        maximum=max(maximum,error)
    print(json.dumps({'verified_physical_runs':len(results),'inspection_contacts':0,
                      'verified_Mac_selector_compatibility_runs':len(compatibility),
                      'max_true_return_error_m':maximum,'replay_idle_latches_removed':2,
                      'runtime_fingerprint':source['runtime_fingerprint']},indent=2))


if __name__=='__main__':
    main()
