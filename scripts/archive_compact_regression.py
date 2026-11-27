"""Seal one three-layout, one-seed paired regression, not a five-seed study."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.archive_dynamic_study import copy,compress,digest,normalized,read
from scripts.archive_factory_run import full_chunks
from scripts.verify_dynamic_study import evaluate_policy


def archive(source,destination):
    source=source.resolve();destination=destination.resolve()
    result=read(source/'results.json')
    pairs=result['pairs']
    assert result['planned_pairs']==3 and len(pairs)==3
    assert {(p['layout'],p['seed']) for p in pairs}=={(0,0),(1,0),(2,0)}
    assert result['dynamic'] and result['random_hotspots'] and result['cart_route_y_m']==-1.5
    runtime={name:normalized(source/'source_snapshot'/name) for name in read(source/'runtime_manifest.json')}
    destination.mkdir(parents=True,exist_ok=False)
    (destination/'.gitattributes').write_text('* -text whitespace=cr-at-eol\n')
    copy(source/'results.json',destination/'runner-results.json')
    for name in runtime:copy(source/'source_snapshot'/name,destination/'source_snapshot'/name)
    (destination/'runtime-source.json').write_text(json.dumps(runtime,indent=2))
    outcomes=[]
    for pair in pairs:
        pair_name=f'layout_{pair["layout"]}_seed_0'
        for phase in ('mapping','uniform','adaptive'):
            original=source/pair_name/phase;saved=destination/pair_name/phase
            if not original.exists():continue
            launch=read(original/'launcher_outcome.json')
            assert launch['status'] in ('exited','wall_timeout','launch_failed')
            saved.mkdir(parents=True)
            for name,h in runtime.items():
                actual=original/name
                if name=='controllers/robot_interface/robot_interface.py':actual=actual.with_name('implementation.txt')
                assert normalized(actual)==h,(pair_name,phase,name)
            for name in ('launcher_outcome.json','observer_result.json','controller_error.txt','webots_stdout.txt','webots_stderr.txt'):
                if (original/name).exists():copy(original/name,saved/name)
            copy(original/'worlds/experiment.wbt',saved/'experiment.wbt')
            for name in ('inspection.json','noise.json','experiment_field.json'):
                copy(original/'config'/name,saved/('config-'+name))
            for pattern,name in (('inspection_*.json','mission.json'),('exploration_*.json','exploration.json')):
                paths=list((original/'logs').glob(pattern))
                assert len(paths)<=1
                if paths:copy(paths[0],saved/name)
            maps=list((original/'logs').glob('slam_*/map.json'))
            if phase=='mapping' and maps:
                assert len(maps)==1
                for name in ('map.json','primary_lidar_map.json','handoff.json'):
                    path=maps[0].with_name(name)
                    if path.exists():copy(path,saved/name)
            truths=list((original/'logs').glob('ground_truth_*.jsonl'))
            if truths:
                assert len(truths)==1;compress(truths[0],saved/'truth.jsonl.gz')
            robots=list((original/'logs').glob('robot_data_*.jsonl'))
            provenance={'runtime_files_verified':len(runtime),'controller_recording_truncated_tail':False}
            if robots:
                assert len(robots)==1
                provenance.update(full_controller_recording_retained=True,
                    full_controller_chunks=full_chunks(robots[0],saved/'full-controller'))
                with robots[0].open('rb') as stream:
                    stream.seek(-1,2)
                    provenance['controller_recording_truncated_tail']=stream.read()!=b'\n'
            (saved/'provenance.json').write_text(json.dumps(provenance,indent=2))
        for policy in ('uniform','adaptive'):
            outcomes.append({'layout':pair['layout'],'seed':0,**evaluate_policy(destination/pair_name,policy)})
    verdict={'scope':'Three compact layouts, seed 0, uniform/adaptive, low noise, central moving cart; six-policy regression only',
             'planned_policy_runs':6,'accepted_runs':sum(r['accepted'] for r in outcomes),
             'all_accepted':all(r['accepted'] for r in outcomes),'runs':outcomes}
    (destination/'acceptance.json').write_text(json.dumps(verdict,indent=2))
    index={p.relative_to(destination).as_posix():{'bytes':p.stat().st_size,'sha256':digest(p)}
           for p in destination.rglob('*') if p.is_file()}
    (destination/'evidence-index.json').write_text(json.dumps(index,indent=2))
    return verdict


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    verdict=archive(args.source,args.output)
    print(json.dumps(verdict,indent=2))
    if not verdict['all_accepted']:raise SystemExit(1)
