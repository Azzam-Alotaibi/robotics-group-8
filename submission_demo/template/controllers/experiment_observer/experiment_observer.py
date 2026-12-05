from controller import Supervisor
from pathlib import Path
import json
r=Supervisor()
root=Path(__file__).resolve().parents[2]
import sys
sys.path.insert(0,str(root))
from integration.mission_lifecycle import terminal_mission
settings=json.loads((root/'config/observer.json').read_text())
ts=int(r.getBasicTimeStep())
last=0
finished_since=None
while r.step(ts)!=-1:
    now=r.getTime()
    if now-last<1: continue
    last=now
    done=[]
    for result in (root/'logs').glob('inspection_*.json'):
        try:
            if terminal_mission(json.loads(result.read_text())):done.append(result)
        except (ValueError,OSError):pass
    if settings['mapping']:
        done=list((root/'logs').glob('slam_*/handoff.json'))
    failed=(root/'controller_error.txt').exists() or (root/'inspection_start_failure.json').exists()
    for result in (root/'logs').glob('exploration_*.json'):
        try:
            failed |= json.loads(result.read_text()).get('state')=='incomplete'
        except (ValueError,OSError): pass
    if done or failed or now>=settings['limit_s']:
        if (done or failed) and finished_since is None:
            finished_since=now
            continue
        if finished_since is not None and now-finished_since<1.1:
            continue
        node=r.getFromDef('INSPECTION_ROBOT')
        checkpoint={'translation':node.getField('translation').getSFVec3f(),
                    'rotation':node.getField('rotation').getSFRotation()}
        (root/'observer_result.json').write_text(json.dumps(
            {'time_s':now,'finished':bool(done),'physical_checkpoint':checkpoint}))
        r.simulationQuit(0)
