"""Small declared parameter study; keep production configuration unchanged."""
import argparse
import copy
import csv
import json
from pathlib import Path
import sys
import numpy as np
from benchmark_localisation import run_trial, PROFILES, ROOT


def save(path, value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False))


def suite(output, config, cases):
    output.mkdir(parents=True,exist_ok=False)
    runs=[];all_rows=[]
    for route,profile,seed in cases:
        rows,result=run_trial(route,profile,seed,config)
        runs.append(result);all_rows.extend(rows)
        save(output/'summary.json',{'scope':'synthetic_pose_pipeline_tuning','config':config,'runs':runs})
        print(output.name,route,profile,seed,result['state'],flush=True)
    if all_rows:
        with (output/'trajectories.csv').open('w',newline='') as handle:
            writer=csv.DictWriter(handle,fieldnames=list(all_rows[0]));writer.writeheader();writer.writerows(all_rows)
    return runs


def compare(baseline,candidate):
    keys=lambda r:(r['route'],r['profile'],r['seed'])
    a={keys(r):r for r in baseline};b={keys(r):r for r in candidate}
    if a.keys()!=b.keys():raise ValueError('Unpaired runs')
    if any(a[k]['input_sha256']!=b[k]['input_sha256'] for k in a):raise ValueError('Sensor inputs differ')
    failed=any(r['state']!='complete' for r in baseline+candidate)
    if failed:return {'accepted':False,'reason':'incomplete_runs'}
    mean=lambda rows,key:float(np.mean([r[key] for r in rows]))
    key='localisation_position_rmse_m'
    old,new=mean(baseline,key),mean(candidate,key)
    profiles={}
    limits_ok=True
    for p in sorted({r['profile'] for r in baseline}):
        x=[r for r in baseline if r['profile']==p];y=[r for r in candidate if r['profile']==p]
        op,np_=mean(x,key),mean(y,key)
        oh,nh=mean(x,'localisation_heading_rmse_rad'),mean(y,'localisation_heading_rmse_rad')
        # Small absolute allowance avoids ratios against a near-zero reference.
        passed=np_<=op*1.1+.005 and nh<=oh*1.1+.01
        limits_ok &= passed
        profiles[p]={'baseline_position_rmse_m':op,'candidate_position_rmse_m':np_,
                     'baseline_heading_rmse_rad':oh,'candidate_heading_rmse_rad':nh,'within_limits':bool(passed)}
    ot,nt=mean(baseline,'update_median_ms'),mean(candidate,'update_median_ms')
    accuracy_gain=new<=old*.95
    runtime_gain=nt<=ot*.8 and new<=old*1.02
    accepted=limits_ok and nt<=ot*1.25 and (accuracy_gain or runtime_gain)
    return {'accepted':bool(accepted),'baseline_position_rmse_m':old,'candidate_position_rmse_m':new,
            'baseline_mean_median_update_ms':ot,'candidate_mean_median_update_ms':nt,
            'profiles':profiles,'paired_input_hashes_match':True}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--baseline',type=Path,default=ROOT/'results/localisation/baseline/summary.json')
    args=parser.parse_args();base=json.loads(args.baseline.read_text());config=base['config']
    args.output.mkdir(parents=True,exist_ok=False)
    save(args.output/'protocol.json',{
        'screening':'turn and curve, clean and high profiles, seed 0',
        'selection':'lowest mean position RMSE among candidates passing declared limits',
        'heldout':'zigzag, all four profiles, seeds 100-102, paired baseline and candidate',
        'acceptance':'all runs complete; each profile position <= baseline*1.1 + .005 m and heading <= baseline*1.1 + .01 rad; mean median time <= 1.25*baseline; either >=5% position improvement or >=20% time improvement with <=2% position increase',
        'scope':'synthetic known-map replay only; no production settings are automatically changed',
        'candidates':[{'sensor_sigma_m':.12},{'sensor_sigma_m':.12,'max_beams':16}]})
    cases=[(r,p,0) for r in ('turn','curve') for p in ('clean','high')]
    refs=[r for r in base['runs'] if (r['route'],r['profile'],r['seed']) in cases]
    eligible=[];screening=[]
    for name,overrides in [('narrow',{'sensor_sigma_m':.12}),('fewer_beams',{'sensor_sigma_m':.12,'max_beams':16})]:
        candidate=copy.deepcopy(config);candidate['filter'].update(overrides)
        runs=suite(args.output/name,candidate,cases)
        comparison=compare(refs,runs);screening.append({'name':name,**comparison})
        if comparison['accepted']:eligible.append((comparison['candidate_position_rmse_m'],name,candidate))
    save(args.output/'screening.json',screening)
    if not eligible:
        save(args.output/'decision.json',{'accepted':False,'reason':'No candidate passed development screening; keep defaults'})
        print('No candidate selected. Defaults retained.',flush=True);return 0
    _,name,candidate=min(eligible)
    # Freeze the choice before looking at held-out noisy data.
    save(args.output/'selection.json',{'candidate':name,'config':candidate})
    cases=[('zigzag',p,seed) for p in PROFILES for seed in range(100,103)]
    old=suite(args.output/'heldout_baseline',config,cases)
    new=suite(args.output/'heldout_candidate',candidate,cases)
    decision=compare(old,new);decision['candidate']=name
    decision['production_changed']=False
    save(args.output/'decision.json',decision)
    if decision['accepted']:save(args.output/'candidate_config.json',candidate)
    print(json.dumps(decision,indent=2),flush=True)
    return 0


if __name__=='__main__':
    raise SystemExit(main())
