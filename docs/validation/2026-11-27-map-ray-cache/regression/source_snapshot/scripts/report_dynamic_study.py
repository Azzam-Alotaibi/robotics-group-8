"""Summarize the independently audited study, retaining all planned failures."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics


def read(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))


def report(folder):
    audit = read(folder / 'verification.json')
    assert audit['planned_policy_runs'] == len(audit['runs']) == 30
    original = {}
    for path in sorted(folder.glob('layout-*-runner-results.json')):
        for pair in read(path)['pairs']:
            for run in pair['policies']:
                key = pair['layout'], pair['seed'], run['strategy']
                assert key not in original
                original[key] = run
    rows = []
    for run in audit['runs']:
        metrics = original.get((run['layout'], run['seed'], run['strategy']), {}).get('metrics') or {}
        actor = run.get('actor') or {}
        rows.append({key: run.get(key) for key in ('layout', 'seed', 'strategy', 'state', 'reason',
                    'accepted', 'mandatory', 'visited', 'elapsed_s', 'mapping_contacts',
                    'inspection_contacts', 'true_return_error_m', 'physical_phase_distance_m',
                    'estimated_distance_m')} | {
                        'failure_checks': ';'.join(run['failure_checks']),
                        'missing_mandatory': json.dumps(run['missing_mandatory']),
                        'actor_x_span_m': actor.get('x_span_m'),
                        'actor_longest_commanded_stall_s': actor.get('longest_commanded_stall_s'),
                        'runner_hotspot_recall': metrics.get('hotspot_recall'),
                        'runner_false_positive_clusters': metrics.get('false_positive_clusters'),
                        'runner_mapping_position_rmse_m': metrics.get('mapping_position_rmse_m'),
                        'runner_inspection_position_rmse_m': metrics.get('inspection_position_rmse_m'),
                        'runner_room_accuracy': metrics.get('room_identification', {}).get('room_accuracy')})
    with (folder / 'all-outcomes.csv').open('w', newline='', encoding='utf-8') as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    keyed = {(r['layout'], r['seed'], r['strategy']): r for r in rows}
    common = [(layout, seed) for layout in range(3) for seed in range(5)
              if all(keyed[layout, seed, strategy]['accepted'] for strategy in ('uniform', 'adaptive'))]
    mean = lambda values: statistics.mean(values) if values else None
    summary = {'scope': audit['scope'], 'planned_policy_runs': 30,
               'completed_runs': audit['completed_runs'], 'accepted_runs': audit['accepted_runs'],
               'fully_accepted_pairs': len(common), 'accepted_pair_ids': common,
               'runtime_matches_current': audit['runtime_matches_current'], 'by_strategy': {},
               'failure_counts': {},
               'controller_complete_but_physical_return_failed': sum(
                   r['state'] == 'complete' and r['true_return_error_m'] is not None and r['true_return_error_m'] >= .35 for r in rows),
               'note': 'All planned outcomes retained. Failure checks overlap. Policy comparisons use only pairs where both physically passed; this selection is explicit.'}
    for row in rows:
        for reason in row['failure_checks'].split(';'):
            if reason:
                summary['failure_counts'][reason] = summary['failure_counts'].get(reason, 0) + 1
    for strategy in ('uniform', 'adaptive'):
        selected = [r for r in rows if r['strategy'] == strategy]
        paired = [keyed[layout, seed, strategy] for layout, seed in common]
        summary['by_strategy'][strategy] = {
            'planned': 15, 'accepted': sum(r['accepted'] for r in selected),
            'complete': sum(r['state'] == 'complete' for r in selected),
            'mapping_failed': sum(r['state'] == 'mapping_failed' for r in selected),
            'no_result': sum(r['state'] == 'no_result' for r in selected),
            'paired_mean_simulation_time_s': mean([r['elapsed_s'] for r in paired]),
            'paired_mean_physical_phase_distance_m': mean([r['physical_phase_distance_m'] for r in paired]),
            'paired_mean_runner_hotspot_recall': mean([r['runner_hotspot_recall'] for r in paired if r['runner_hotspot_recall'] is not None]),
            'maximum_final_distance_from_entrance_m': max((r['true_return_error_m'] for r in selected
                                                          if r['true_return_error_m'] is not None), default=None)}
    differences = [keyed[l, s, 'adaptive']['elapsed_s'] - keyed[l, s, 'uniform']['elapsed_s'] for l, s in common]
    summary['paired_adaptive_minus_uniform_time_s'] = {
        'n': len(differences), 'mean': mean(differences),
        'median': statistics.median(differences) if differences else None,
        'minimum': min(differences, default=None), 'maximum': max(differences, default=None),
        'note': 'Descriptive paired differences; no population-level significance claim.'}
    (folder / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    plot(rows, folder)
    print(json.dumps(summary, indent=2))


def plot(rows, folder):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch

    fig, (ax, errors) = plt.subplots(1, 2, figsize=(12, 10), gridspec_kw={'width_ratios': [1.4, 1.3]})
    colors = {'uniform': '#087e8b', 'adaptive': '#b45309'}
    pairs = [(layout, seed) for layout in range(3) for seed in range(5)]
    for row in rows:
        y = pairs.index((row['layout'], row['seed']))
        x = 0 if row['strategy'] == 'uniform' else 1
        color = '#087e8b' if row['accepted'] else '#64748b' if row['state'] == 'mapping_failed' else '#b91c1c'
        ax.add_patch(plt.Rectangle((x - .48, y - .43), .96, .86, facecolor=color))
        if row['accepted']:
            text = f"PASS  {row['visited']}/{row['mandatory']}\n{row['true_return_error_m']:.3f} m"
        elif row['state'] == 'complete' and row['true_return_error_m'] is not None:
            text = f"FAIL: physical check\n{row['true_return_error_m']:.3f} m"
        else:
            text = row['state'].replace('_', ' ')
        ax.text(x, y, text, ha='center', va='center', color='white', fontsize=9)
        error = row['true_return_error_m']
        if error is not None and math.isfinite(error):
            errors.scatter(error, y + (-.13 if x == 0 else .13), s=35,
                           color=colors[row['strategy']], marker='o' if row['accepted'] else 'x')
    labels = [f'Layout {l} / seed {s}' for l, s in pairs]
    ax.set(xlim=(-.55, 1.55), ylim=(14.6, -.6), xticks=[0, 1], xticklabels=['Uniform', 'Adaptive'],
           yticks=range(15), yticklabels=labels, title='All 30 planned policy outcomes')
    ax.tick_params(length=0)
    for spine in ax.spines.values():
        spine.set_visible(False)
    errors.axvline(.35, color='#b91c1c', ls='--', lw=1.5, label='0.35 m physical limit')
    errors.set(ylim=(14.6, -.6), yticks=range(15), yticklabels=[], xlabel='Final physical distance from entrance (m)',
               title='Actual end positions, including failures', xlim=(-.02, None))
    for y in (4.5, 9.5):
        errors.axhline(y, color='#cbd5e1', lw=.8)
    errors.grid(axis='x', alpha=.2)
    errors.legend(handles=[Patch(color=colors[s], label=s.title()) for s in colors] +
                  [Line2D([0], [0], color='#b91c1c', ls='--', label='0.35 m limit')], loc='upper right')
    fig.suptitle('Five-seed central moving-cart study', fontsize=17, y=.98)
    fig.text(.5, .945, 'Windows Webots R2025a | three compact layouts | random hotspot placement | failures retained', ha='center', fontsize=10)
    fig.text(.5, .02, 'Circles: accepted; crosses: failed physical/mission check. Blank positions mean no physical result, not zero error.',
             ha='center', fontsize=9)
    fig.tight_layout(rect=(0, .04, 1, .92))
    fig.savefig(folder / 'outcomes.png', dpi=150)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('evidence', type=Path)
    report(parser.parse_args().evidence)
