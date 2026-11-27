"""Seal one three-layout, one-seed paired regression, not a five-seed study."""
import argparse
import hashlib
import json
import re
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from integration.mission_lifecycle import mission_checkpoint_key

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.archive_dynamic_study import copy,compress,digest,normalized,read
from scripts.archive_factory_run import full_chunks
from scripts.verify_dynamic_study import evaluate_policy


def check_protocol(folder):
    """Verify pairing and the declared regression conditions from retained inputs."""
    report=read(folder/'runner-results.json')
    assert report['noise']=='low' and report['dynamic'] and report['random_hotspots']
    assert report['speed_m_s']==.25 and report['spacing_m']==1.2 and report['map_resolution_m']==.1
    for layout in (0,1,2):
        pair=folder/f'layout_{layout}_seed_0';missions=[];inputs=[];worlds=[]
        for policy in ('uniform','adaptive'):
            phase=pair/policy
            if not phase.exists():continue
            cfg=read(phase/'config-inspection.json');settings=cfg['inspection']
            assert cfg['require_safety_lidar'] is True and cfg['map_resolution_m']==.1
            for key,value in {'radius_m':.32,'spacing_m':1.2,'linear_speed_m_s':.25,
                              'repeats':3,'timeout_s':1790.,'snap_margin':False}.items():
                assert settings[key]==value,(layout,policy,key)
            noise=read(phase/'config-noise.json')
            assert noise['seed']==0 and noise['odometry_level']==noise['lidar_level']=='low'
            inputs.append([cfg,noise,read(phase/'config-experiment_field.json')])
            world=(phase/'experiment.wbt').read_text(encoding='utf-8')
            worlds.append(re.sub(r'"--strategy"\s+"(?:uniform|adaptive)"','"--strategy" "PAIRED"',world))
            if (phase/'mission.json').exists():
                mission=read(phase/'mission.json');assert mission['return_tolerance_m']==.08
                missions.append(mission['candidate_cells'])
        if len(inputs)==2:assert inputs[0]==inputs[1],'Unpaired configuration or temperature field'
        if len(worlds)==2:assert worlds[0]==worlds[1],'Unpaired world or saved-map reference'
        if len(missions)==2:assert missions[0]==missions[1],'Unpaired candidate identities'
    return True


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
    for name,h in read(source/'source_manifest.json').items():
        assert digest(source/'source_snapshot'/name)==h,name
        copy(source/'source_snapshot'/name,destination/'source_snapshot'/name)
    for name in ('source_manifest.json','runtime_manifest.json'):
        copy(source/name,destination/name)
    (destination/'runtime-source.json').write_text(json.dumps(runtime,indent=2))
    outcomes=[]
    for pair in pairs:
        pair_name=f'layout_{pair["layout"]}_seed_0'
        for phase in ('mapping','uniform','adaptive'):
            original=source/pair_name/phase;saved=destination/pair_name/phase
            if not original.exists():continue
            launch=read(original/'launcher_outcome.json')
            assert launch['status'] in ('exited','wall_timeout','spawn_error','interrupted'), 'Refuse possibly live or unknown launcher state'
            saved.mkdir(parents=True)
            for name,h in runtime.items():
                actual=original/name
                if name=='controllers/robot_interface/robot_interface.py':actual=actual.with_name('implementation.txt')
                assert normalized(actual)==h,(pair_name,phase,name)
            assert (original/'perception/marker_ids.json').read_bytes()==(source/'source_snapshot/perception/marker_ids.json').read_bytes()
            for name in ('launcher_outcome.json','observer_result.json','controller_error.txt','webots_stdout.txt','webots_stderr.txt'):
                if (original/name).exists():copy(original/name,saved/name)
            copy(original/'worlds/experiment.wbt',saved/'experiment.wbt')
            for name in ('inspection.json','noise.json','experiment_field.json'):
                copy(original/'config'/name,saved/('config-'+name))
            for pattern,name in (('inspection_*.json','mission.json'),('exploration_*.json','exploration.json')):
                paths=list((original/'logs').glob(pattern))
                if pattern=='inspection_*.json':
                    paths.sort(key=mission_checkpoint_key)
                    for path in paths:copy(path,saved/'mission-checkpoints'/path.name)
                else:
                    assert len(paths)<=1
                if paths:copy(paths[-1],saved/name)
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
    check_protocol(destination)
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
