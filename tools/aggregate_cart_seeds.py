"""Summarise moving-cart runs (one folder per run) and pair them with the
no-cart seed study runs of the same seed and policy.

    python tools/aggregate_cart_seeds.py OUT.json CART_RUN... --baseline-root DIR
"""
import argparse
import json
import statistics
import subprocess
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent


def tool(name, run):
    out = subprocess.run([sys.executable, str(TOOLS / name), str(run)], capture_output=True, text=True)
    return json.loads(out.stdout)


def summary(run):
    a = json.loads((run / 'acceptance.json').read_text())
    r = json.loads((run / 'run-report.json').read_text())
    h = tool('score_factory_hotspots.py', run)
    found, total = map(int, h['recall'].split('/'))
    return dict(accepted=a['accepted'], contacts=a['collision_events'], return_m=a['physical_return_error_m'],
                time_s=a['last_simulation_time_s'], mapping_rmse_m=r['mapping_position_rmse_m'],
                inspection_rmse_m=r['inspection_position_rmse_m'], hotspots_found=found, hotspots=total,
                false_positives=h['false_positive_clusters'], distance_m=h['estimated_distance_m'])


def mean_sd(values):
    return [round(statistics.mean(values), 3), round(statistics.stdev(values), 3) if len(values) > 1 else 0.0]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('out', type=Path)
    parser.add_argument('runs', type=Path, nargs='+')
    parser.add_argument('--baseline-root', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    for run in sorted(args.runs):
        name = run.name                      # three_<policy>_seed<k>_cart
        policy, seed = name.split('_')[1], int(name.split('seed')[1].split('_')[0])
        row = dict(run=name, policy=policy, seed=seed, **summary(run), cart=tool('check_cart_run.py', run))
        base = args.baseline_root / f'three_{policy}_seed{seed}'
        if (base / 'acceptance.json').exists():
            row['without_cart'] = summary(base)
        rows.append(row)
    table = {}
    for policy in sorted({r['policy'] for r in rows}):
        rs = [r for r in rows if r['policy'] == policy]
        paired = [r for r in rs if 'without_cart' in r]
        table[policy] = dict(
            runs=len(rs), accepted=sum(r['accepted'] for r in rs), contacts=sum(r['contacts'] for r in rs),
            return_m=mean_sd([r['return_m'] for r in rs]),
            hotspot_recall=round(sum(r['hotspots_found'] for r in rs) / sum(r['hotspots'] for r in rs), 3),
            false_positives=sum(r['false_positives'] for r in rs),
            encounters_within_0_8_m=sum(r['cart']['encounters_within_0_8_m'] for r in rs),
            min_centre_distance_m=min(r['cart']['min_centre_distance_m'] for r in rs),
            yielding_s=mean_sd([r['cart']['yielding_s'] for r in rs]),
            extra_time_s=mean_sd([r['time_s'] - r['without_cart']['time_s'] for r in paired]),
            same_hotspots_as_without_cart=sum(r['hotspots_found'] == r['without_cart']['hotspots_found'] for r in paired),
            paired=len(paired))
    args.out.write_text(json.dumps(dict(by_policy=table, runs=rows), indent=1))
    print(json.dumps(table, indent=1))


if __name__ == '__main__':
    main()
