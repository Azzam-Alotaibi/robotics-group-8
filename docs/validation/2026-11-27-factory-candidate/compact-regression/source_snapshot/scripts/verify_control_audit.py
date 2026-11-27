"""Independently check retained physical traces against runner outcomes."""
import csv
import argparse
import datetime
import json
import math
from pathlib import Path

root=Path(__file__).resolve().parents[1]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('audit',nargs='?',type=Path,default=root/'docs/validation/2026-11-20-control-audit')
audit=parser.parse_args().audit
records=[]
for name in ('route_priority_static','route_priority_cart','route_priority_dense'):
    report_path=audit/name/'results.json'
    if not report_path.exists():continue
    report=json.loads(report_path.read_text())
    for pair in report['pairs']:
        base=audit/name/f"layout_{pair['layout']}_seed_{pair['seed']}"
        mapping=list(csv.DictReader((base/'mapping/truth-trace.csv').open()))
        mapping_contacts=max(int(r['collision_events']) for r in mapping)
        for policy in pair['policies']:
            path=base/policy['strategy']/'truth-trace.csv'
            truth=list(csv.DictReader(path.open()))
            last=truth[-1]
            error=math.hypot(float(last['x_m']),float(last['y_m'])+1.5)
            contacts=mapping_contacts+max(int(r['collision_events']) for r in truth)
            metrics=policy['metrics']
            if abs(error-metrics['true_return_error_m'])>=1e-9 or contacts!=metrics['collisions']:
                raise ValueError(f"Trace/metric mismatch: {name}, {pair['layout']}, {policy['strategy']}")
            accepted=(policy['state']=='complete' and error<.35 and contacts==0
                      and policy['visited']==len(policy['candidate_cells']))
            records.append({'trial':name,'layout':pair['layout'],'seed':pair['seed'],
                'policy':policy['strategy'],'state':policy['state'],'visited':policy['visited'],
                'candidates':len(policy['candidate_cells']),'return_error_m':error,
                'contacts':contacts,'accepted':accepted,
                'retained_truth_samples':len(truth),
                'actor_patrol_observed':metrics.get('dynamic_actor',{}).get('patrol_observed'),
                'actor_drive_tracking_verified':metrics.get('dynamic_actor',{}).get('drive_tracking_verified')})
if not records:raise ValueError('No completed pairs with retained traces were found')
value={'generated_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
       'scope':'Independent trace checks for completed pairs only; planned unfinished pairs are not certified',
       'checks':records}
(audit/'trace-verification.json').write_text(json.dumps(value,indent=2),encoding='utf-8')
print(json.dumps(value,indent=2))
