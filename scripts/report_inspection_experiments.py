"""Export all outcomes, including failures, and plot measured recall curves."""
import argparse
import csv
import json
import hashlib
import statistics
from pathlib import Path
from collections import Counter
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def paired_thermal_results(pairs):
    """Compare both policies only within the same frozen experiment pair."""
    differences = []
    excluded = []
    def exclude(pair, reason):
        excluded.append({'layout': pair['layout'], 'seed': pair['seed'],
                         'hotspot_count': pair.get('hotspot_count'),
                         'temperature_noise_c': pair.get('temperature_noise_c'), 'reason': reason})

    for pair in pairs:
        policies = {p['strategy']: p for p in pair.get('policies', [])}
        if 'uniform' not in policies or 'adaptive' not in policies:
            exclude(pair, 'missing_policy')
            continue
        if not pair.get('identical_candidates') or pair.get('identical_first_sample') is not True:
            exclude(pair, 'unmatched_candidates_or_first_sample')
            continue
        a, u = policies['adaptive'], policies['uniform']
        launches = [('mapping', pair.get('mapping_launcher_outcome') or {}),
                    ('uniform', u.get('launcher_outcome') or {}),
                    ('adaptive', a.get('launcher_outcome') or {})]
        failed_launches = [phase for phase, outcome in launches if not (
            outcome.get('status') == 'exited' and outcome.get('returncode') == 0
            and outcome.get('observer_result_exists') is True)]
        if failed_launches:
            exclude(pair, 'unverified_launch:' + ','.join(failed_launches))
            continue
        if not all(p.get('state') == 'complete' and p.get('remaining') == 0 for p in (a, u)):
            exclude(pair, 'mission_not_complete')
            continue
        am, um = a.get('metrics', {}), u.get('metrics', {})
        if not all(p.get('return_success') is True and p.get('collisions') == 0 for p in (am, um)):
            exclude(pair, 'physical_return_or_zero_contacts_not_verified')
            continue
        diff = dict(layout=pair['layout'], seed=pair['seed'], hotspot_count=pair['hotspot_count'],
                    temperature_noise_c=pair['temperature_noise_c'])
        for key in ('hotspot_recall', 'false_positive_clusters', 'inspection_ground_truth_distance_m'):
            if am.get(key) is not None and um.get(key) is not None:
                diff[key] = am[key] - um[key]
        if a.get('elapsed_s') is not None and u.get('elapsed_s') is not None:
            diff['inspection_time_s'] = a['elapsed_s'] - u['elapsed_s']
        differences.append(diff)
    averages = {}
    for key in ('hotspot_recall', 'false_positive_clusters', 'inspection_ground_truth_distance_m', 'inspection_time_s'):
        values = [d[key] for d in differences if key in d]
        averages[key] = {'n': len(values), 'mean': statistics.mean(values) if values else None}
    return {'attempted_pairs': len(pairs), 'verified_matched_pairs': len(differences),
            'adaptive_minus_uniform': differences, 'means_among_verified_matched_pairs': averages,
            'excluded_pairs': excluded}


def report(path):
    report=json.loads(path.read_text(encoding='utf-8'))
    rows=[]
    for pair in report['pairs']:
        # Earlier runner snapshots counted inspection contacts only. Recover
        # mapping contacts from the retained raw evidence, never assume zero.
        mapping_contacts=None
        if pair.get('shared_map'):
            log_dir=Path(pair['shared_map']).parent
            truth_files=list(log_dir.glob('ground_truth_*.jsonl'))
            if truth_files:
                mapping_contacts=0
                for line in truth_files[0].read_text().splitlines():
                    try: value=json.loads(line)
                    except ValueError: continue
                    mapping_contacts=max(mapping_contacts,value.get('collision_events',0))
        for strategy in ('uniform','adaptive'):
            run=next((r for r in pair['policies'] if r['strategy']==strategy),{})
            metrics=run.get('metrics',{})
            if metrics and 'inspection_collisions' not in metrics:
                metrics['inspection_collisions']=metrics.get('collisions')
                metrics['mapping_collisions']=mapping_contacts
                metrics['collisions']=(mapping_contacts+metrics['inspection_collisions']
                    if mapping_contacts is not None and metrics['inspection_collisions'] is not None else None)
            errors=metrics.get('position_error_to_region_m',[])
            rows.append({'layout':pair['layout'],'seed':pair['seed'],'strategy':strategy,
                         'hotspot_count':pair.get('hotspot_count'),
                         'temperature_noise_c':pair.get('temperature_noise_c'),
                         'identical_first_sample':pair.get('identical_first_sample'),
                         'cart_route_y_m':report.get('cart_route_y_m'),
                         'state':run.get('state',pair['state'] if pair['state']!='evaluated' else 'no_result'),
                         'reason':run.get('reason'),
                         'paired_candidates':pair.get('identical_candidates',False),
                         'mission_time_s':run.get('elapsed_s'),
                         'distance_estimated_m':run.get('distance_estimated_m'),
                         'visited':run.get('visited'),
                         'mean_position_error_to_region_m':sum(errors)/len(errors) if errors else None,
                         'room_accuracy':metrics.get('room_identification',{}).get('room_accuracy'),
                         'actor_distance_m':metrics.get('dynamic_actor',{}).get('distance_m'),
                         'actor_x_span_m':metrics.get('dynamic_actor',{}).get('x_span_m'),
                         'actor_patrol_observed':metrics.get('dynamic_actor',{}).get('patrol_observed'),
                         'actor_drive_tracking_verified':metrics.get('dynamic_actor',{}).get('drive_tracking_verified'),
                         'actor_longest_commanded_stall_s':metrics.get('dynamic_actor',{}).get('longest_commanded_stall_s'),
                         **{k:metrics.get(k) for k in ('hotspot_recall','false_positive_clusters',
                           'mapping_position_rmse_m','inspection_position_rmse_m','collisions',
                           'mapping_collisions','inspection_collisions','accessible_hotspot_regions','matched_regions',
                           'inspection_ground_truth_distance_m','mapping_ground_truth_distance_m',
                           'true_return_error_m','return_success')}})
    if not rows:
        raise ValueError('No attempted pairs in report')
    report['offline_report_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    report['collision_scope']='Mapping plus inspection; original input is preserved.'
    path.with_name('evaluated_results.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    with path.with_suffix('.csv').open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    summary={'scope':report['scope'],'planned_pairs':report['planned_pairs'],
             'attempted_pairs':len(report['pairs']),
             'states':dict(Counter(row['state'] for row in rows)),
             'verified_return_successes':sum(r['return_success'] is True for r in rows),
             'all_planned_runs_complete':len(report['pairs'])==report['planned_pairs'] and all(r['state']=='complete' for r in rows),
             'note':'Failures are retained. Empty-hotspot recall is null, never a fabricated 100%.'}
    summary['contact_free_completed_runs']=sum(r['state']=='complete' and r['collisions']==0 for r in rows)
    summary['collision_scope']='Mapping plus inspection contact events; phase counts are also included.'
    summary['dynamic_actor_patrol_observed']=(all(r['actor_patrol_observed'] is True for r in rows)
                                             if report.get('dynamic') else None)
    summary['dynamic_actor_drive_verified']=(all(r['actor_drive_tracking_verified'] is True for r in rows)
                                            if report.get('dynamic') else None)
    summary['dynamic_actor_motion_verified']=(summary['dynamic_actor_patrol_observed']
                                             and summary['dynamic_actor_drive_verified']
                                             if report.get('dynamic') else None)
    summary['strategies']={}
    for strategy in ('uniform','adaptive'):
        selected=[r for r in rows if r['strategy']==strategy]
        recalls=[r['hotspot_recall'] for r in selected if r['hotspot_recall'] is not None]
        summary['strategies'][strategy]={
            'completed':sum(r['state']=='complete' for r in selected),
            'verified_returns':sum(r['return_success'] is True for r in selected),
            'completion_rate_over_planned_runs':sum(r['state']=='complete' for r in selected)/report['planned_pairs'],
            'runs_with_recall_metrics':len(recalls),
            'mean_recall_among_evaluated_runs':sum(recalls)/len(recalls) if recalls else None}
    if report.get('proposal_sweep'):
        summary['thermal_comparison'] = paired_thermal_results(report['pairs'])
    path.with_name('summary.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    colors={'uniform':'#007a9e','adaptive':'#bf641d'}
    labelled=set()
    for pair in report['pairs']:
        for run in pair['policies']:
            strategy=run['strategy'];curve=run.get('metrics',{}).get('recall_curve',[])
            curve=[r for r in curve if r['distance_m'] is not None and r['recall'] is not None]
            final_recall=run.get('metrics',{}).get('hotspot_recall')
            final_distance=run.get('distance_estimated_m')
            if curve or (final_recall is not None and final_distance is not None):
                distances=[0]+[r['distance_m'] for r in curve]
                recalls=[0]+[r['recall'] for r in curve]
                if final_distance is not None and final_distance>=distances[-1]:
                    distances.append(final_distance);recalls.append(final_recall if final_recall is not None else recalls[-1])
                axes[0].step(distances,recalls,
                             where='post',color=colors[strategy],alpha=.55,
                             label=strategy if strategy not in labelled else None)
                labelled.add(strategy)
    axes[0].set(xlabel='Estimated travel distance (m)',ylabel='Hotspot region recall',ylim=(0,1.03),
                title='Individual runs, including zero detections')
    if labelled: axes[0].legend()
    else: axes[0].text(.5,.5,'No confirmed observations available',ha='center',transform=axes[0].transAxes)
    counts=Counter(r['state'] for r in rows)
    axes[1].bar(list(counts),list(counts.values()),color='#486878')
    axes[1].set(ylabel='Number of policy runs',title='All attempted outcomes')
    fig.suptitle('Webots compact-layout experiments (not full-factory certification)')
    fig.tight_layout();fig.savefig(path.with_name('results.png'),dpi=160);plt.close(fig)
    return summary


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('results',type=Path)
    print(json.dumps(report(p.parse_args().results),indent=2))
