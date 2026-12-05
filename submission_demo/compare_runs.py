"""Describe two completed demo runs without claiming a replicated study."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def compare(uniform,adaptive,output):
    uniform,adaptive,output=map(Path,(uniform,adaptive,output))
    output.mkdir(parents=True,exist_ok=True)
    sys.path.insert(0,str(uniform))
    from integration.metrics import accessible_regions,detection_metrics,room_metrics
    results={};missions={};map_hashes={}
    for name,run in [('uniform',uniform),('adaptive',adaptive)]:
        mission_path=max((run/'logs').glob('inspection_*.json'),key=lambda p:int(p.stem.split('_')[-1]))
        mission=json.loads(mission_path.read_text());missions[name]=mission
        geometry=json.loads((run/'evaluation/geometry.json').read_text())
        field=json.loads((run/'config/experiment_field.json').read_text())
        truth=[]
        with next((run/'logs').glob('ground_truth*.jsonl')).open() as stream:
            for line in stream:
                row=json.loads(line)
                if row.get('type')=='sample':truth.append(row)
        with next((run/'logs').glob('robot_data*.jsonl')).open() as stream:
            stamp=next(json.loads(line)['simulation_time_s'] for line in stream if '"type": "sample"' in line)
        first=min(truth,key=lambda r:abs(r['simulation_time_s']-stamp))['true_pose']
        origin=[first[k] for k in ('x_m','y_m','theta_rad')]
        obstacles=[box['bounds'] for box in geometry['boxes']]
        regions=accessible_regions(field,geometry['bounds'],obstacles,geometry['spawn'])
        metrics=detection_metrics(mission['samples'],regions,origin)
        metrics['room_identification']=room_metrics(mission['samples'],truth,geometry['rooms'])
        metrics.update(mission_state=mission['state'],inspection_time_s=mission['elapsed_s'],
                       estimated_distance_m=mission['distance_estimated_m'],samples=len(mission['samples']),
                       acceptance=json.loads((run/'acceptance.json').read_text())['accepted'])
        results[name]=metrics
        map_hashes[name]=hashlib.sha256(next((run/'logs').glob('slam_*/map.json')).read_bytes()).hexdigest()
    def same_file(name):return (uniform/name).read_bytes()==(adaptive/name).read_bytes()
    checks=dict(identical_learned_map=map_hashes['uniform']==map_hashes['adaptive'],
                identical_candidates=missions['uniform']['candidate_cells']==missions['adaptive']['candidate_cells'],
                identical_first_sample=missions['uniform']['samples'][:1]==missions['adaptive']['samples'][:1],
                identical_noise=same_file('config/noise.json'),
                identical_hidden_temperature_field=same_file('config/experiment_field.json'),
                shared_checkpoint_restored=False)
    summary=dict(scope='One independently mapped full demo per policy under the same configured condition; '
                       'descriptive results only, not a replicated shared-checkpoint experiment',
                 comparability_checks=checks,runs=results,
                 conclusion='No general strategy superiority can be inferred from one condition.')
    (output/'comparison.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    figure,axes=plt.subplots(1,2,figsize=(10,4),constrained_layout=True)
    for name,metrics in results.items():
        curve=metrics['recall_curve']
        if not curve:continue
        for axis,key,label in [(axes[0],'distance_m','Estimated inspection distance (m)'),
                               (axes[1],'time_s','Simulation time (s)')]:
            points=[p for p in curve if p[key] is not None and p['recall'] is not None]
            axis.step([0]+[p[key] for p in points],[0]+[p['recall'] for p in points],where='post',label=name)
            axis.set(xlabel=label,ylabel='Accessible hotspot recall',ylim=(-.03,1.05))
            axis.grid(alpha=.2);axis.legend()
    figure.suptitle('One condition: measured demonstration outcomes')
    figure.savefig(output/'recall-comparison.png',dpi=180);plt.close(figure)
    return summary


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('uniform',type=Path);parser.add_argument('adaptive',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();print(json.dumps(compare(args.uniform,args.adaptive,args.output),indent=2))
