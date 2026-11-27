"""Recompute two retained nonacceptances without Webots or raw sensor chunks."""
from pathlib import Path
import hashlib
import json
import sys
import subprocess

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.audit_factory_run import audit


def verify(folder):
    folder=Path(folder)
    index=json.loads((folder/'evidence-index.json').read_text())
    actual={p.relative_to(folder).as_posix() for p in folder.rglob('*')
            if p.is_file() and p.name!='evidence-index.json'}
    assert actual==set(index),'Evidence inventory changed'
    for name,expected in index.items():
        assert hashlib.sha256((folder/name).read_bytes()).hexdigest()==expected,name
    results=[]
    for name in ('uncached','cached'):
        run=folder/name
        expected=json.loads((run/'factory-acceptance.json').read_text())
        result=audit(run)
        assert result['gates']==expected['gates'],name
        assert not result['accepted'],name
        assert result['gates']['source_unchanged'] and result['gates']['zero_physical_contacts']
        assert result['gates']['physical_trace_complete'] and result['gates']['normal_observed_exit']
        assert result['exploration'][0]['reason']=='exploration_timeout'
        results.append({'attempt':name,'accepted':False,
                        'rooms_visited':len(result['physical_room_visits']),
                        'unvisited':result['unvisited_layout_rooms'],
                        'collision_events':result['collision_events']})
    candidate=folder/'candidate'
    gate=json.loads((candidate/'gate.json').read_text())
    assert gate['passed'] and gate['total']==296 and gate['upstream_base']=='e44f1d9'
    for name,expected in gate['runtime'].items():
        value=(candidate/'source'/name).read_text(encoding='utf-8-sig').replace('\r\n','\n').encode()
        assert hashlib.sha256(value).hexdigest()==expected,name
    for name,expected in gate['input_sha256'].items():
        assert hashlib.sha256((candidate/'source'/name).read_bytes()).hexdigest()==expected,name
    assert hashlib.sha256((candidate/'source/config/inspection_factory.json').read_bytes()).hexdigest()==gate['factory_config_sha256']
    assert hashlib.sha256((candidate/'source/scripts/run_inspection_experiments.py').read_bytes()).hexdigest()==gate['runner_sha256']
    subprocess.run([sys.executable,'-B',str(folder/'verify-coverage.py')],check=True,capture_output=True)
    return {'indexed_files':len(index),'attempts':results,
            'candidate_component_checks':gate['total'],
            'candidate_physical_acceptance':'Not certified by this evidence bundle'}


if __name__=='__main__':
    path=Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'docs/validation/2026-11-27-factory-timeouts'
    print(json.dumps(verify(path),indent=2))
