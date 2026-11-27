"""Verify exact-map cache qualification and its six compact physical runs."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.archive_compact_regression import check_protocol,evaluate_policy


def verify(folder,benchmark=True):
    index=json.loads((folder/'evidence-index.json').read_text())
    actual={p.relative_to(folder).as_posix() for p in folder.rglob('*')
            if p.is_file() and p!=folder/'evidence-index.json'}
    assert actual==set(index),'Qualification inventory changed'
    for name,expected in index.items():
        path=folder/name
        assert path.stat().st_size==expected['bytes'],name
        assert hashlib.sha256(path.read_bytes()).hexdigest()==expected['sha256'],name
    gate=json.loads((folder/'nov27_factory_cache_gate.json').read_text())
    assert gate['passed'] and gate['total']==202
    regression=folder/'regression'
    check_protocol(regression)
    for name,h in json.loads((regression/'source_manifest.json').read_text()).items():
        assert hashlib.sha256((regression/'source_snapshot'/name).read_bytes()).hexdigest()==h,name
    for name,h in gate['runtime'].items():
        data=(regression/'source_snapshot'/name).read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()
        assert hashlib.sha256(data).hexdigest()==h,name
    for layout in range(3):
        pair=regression/f'layout_{layout}_seed_0'
        for phase in ('mapping','uniform','adaptive'):
            cfg=json.loads((pair/phase/'config-inspection.json').read_text())
            assert cfg['exploration']['cache_map_rays'] is True,(layout,phase)
        stats=json.loads((pair/'mapping/exploration.json').read_text())['map_ray_cache']
        assert stats['hits']>0 and stats['coordinate_bytes']<=stats['coordinate_byte_budget']
    runs=[evaluate_policy(regression/f'layout_{layout}_seed_0',policy)
          for layout in range(3) for policy in ('uniform','adaptive')]
    assert all(r['accepted'] for r in runs),'Physical regression failed'
    if benchmark:
        env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1')
        subprocess.run([sys.executable,'-B',str(folder/'benchmark.py')],env=env,check=True)
    return {'accepted_compact_policies':6,
            'maximum_true_return_error_m':max(r['true_return_error_m'] for r in runs),
            'map_benchmark_recomputed':benchmark,
            'scope':'Map equality and compact regression only; no full-factory success claim'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path,nargs='?',default=ROOT/'docs/validation/2026-11-27-map-ray-cache')
    parser.add_argument('--skip-benchmark',action='store_true')
    args=parser.parse_args()
    print(json.dumps(verify(args.folder.resolve(),not args.skip_benchmark),indent=2))
