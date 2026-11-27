"""Recompute published candidate evidence without launching Webots or changing it."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.archive_compact_regression import check_protocol, evaluate_policy
from scripts.archive_factory_run import verify_archive
from scripts.audit_factory_run import audit


def verify(folder):
    layout_path = folder / 'evaluation-layout.json'
    layout = json.loads(layout_path.read_text())
    layout_provenance = json.loads((folder / 'evaluation-layout-provenance.json').read_text())
    assert hashlib.sha256(layout_path.read_bytes()).hexdigest() == layout_provenance['sha256']
    compact = folder / 'compact-regression'
    index = json.loads((compact / 'evidence-index.json').read_text())
    actual = {p.relative_to(compact).as_posix() for p in compact.rglob('*')
              if p.is_file() and p.name != 'evidence-index.json'}
    assert actual == set(index), 'Compact archive inventory changed'
    for name, expected in index.items():
        path = compact / name
        assert path.stat().st_size == expected['bytes'], name
        assert hashlib.sha256(path.read_bytes()).hexdigest() == expected['sha256'], name
    check_protocol(compact)
    runs = [evaluate_policy(compact / f'layout_{layout}_seed_0', strategy)
            for layout in range(3) for strategy in ('uniform', 'adaptive')]
    assert all(run['accepted'] for run in runs), 'Compact physical regression failed'
    prior = []
    for attempt in sorted((folder / 'previous-factory-attempts').iterdir()):
        if not attempt.is_dir():
            continue
        verify_archive(attempt)
        verdict = audit(attempt, layout=layout)
        assert not verdict['accepted'], attempt.name
        prior.append({'attempt': attempt.name, 'accepted': verdict['accepted']})
    assert len(prior) == 9, 'Expected nine separately retained attempts/probes'
    return {'compact_runs_accepted': len(runs),
            'maximum_compact_true_return_error_m': max(r['true_return_error_m'] for r in runs),
            'retained_factory_attempts_and_probes': prior,
            'scope': 'Compact regression and historical non-acceptances only; no full-factory success claim'}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, nargs='?',
                        default=ROOT / 'docs/validation/2026-11-27-factory-candidate')
    args = parser.parse_args()
    print(json.dumps(verify(args.folder), indent=2))
