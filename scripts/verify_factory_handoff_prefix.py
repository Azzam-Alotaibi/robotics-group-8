"""Check derived frozen-map entrance planning; this does not replay raw sensors."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from integration.inspection import InspectionMission
from localisation import GridMap


def verify(folder):
    index=json.loads((folder/'evidence-index.json').read_text())
    assert {p.name for p in folder.iterdir() if p.is_file() and p.name!='evidence-index.json'}==set(index), \
        'Diagnostic inventory changed'
    for name,entry in index.items():
        data=(folder/name).read_bytes()
        assert len(data)==entry['bytes'] and hashlib.sha256(data).hexdigest()==entry['sha256'],name
    with gzip.open(folder/'map.json.gz','rt') as handle:value=json.load(handle)
    with gzip.open(folder/'handoff.json.gz','rt') as handle:handoff=json.load(handle)
    config=json.loads((folder/'inspection_factory.json').read_text())
    recorded=json.loads((folder/'result.json').read_text())
    grid=GridMap(value['data'],value['resolution_m'],value['origin_xy_m'])
    mission=InspectionMission(grid,handoff['pose'],**config['inspection'])
    home=mission.cell((0.,0.))
    path=mission.plan(mission.home,home,set()) if mission.is_free(home) else []
    assert path,'Saved prefix map no longer admits the entrance route'
    assert len(mission.candidates)==recorded['candidates'],'Candidate lattice changed'
    return {'entrance_reachable':True,'candidates':len(mission.candidates),
            'entrance_route_cells':len(path),
            'scope':'Derived frozen-map planner recheck only; not sensor replay or physical completion'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder',type=Path,nargs='?',default=ROOT/
        'docs/validation/2026-11-27-factory-candidate/handoff-prefix-7000')
    args=parser.parse_args()
    print(json.dumps(verify(args.folder),indent=2))
