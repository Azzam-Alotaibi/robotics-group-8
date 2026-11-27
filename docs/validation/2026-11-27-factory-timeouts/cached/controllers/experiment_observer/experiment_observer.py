from controller import Supervisor
from pathlib import Path
import json
r=Supervisor()
root=Path(__file__).resolve().parents[2]
settings=json.loads((root/'config/observer.json').read_text())
ts=int(r.getBasicTimeStep())
last=0
finished_since=None

recording=None
def controller_fault():
    global recording
    if recording is None:
        files=list((root/'logs').glob('robot_data_*.jsonl'))
        if not files: return False
        recording=files[0].open(encoding='utf-8')
    while True:
        position=recording.tell()
        line=recording.readline()
        if not line.endswith('\n'):
            recording.seek(position)
            return False
        if ('"type": "integration_error"' in line or
                '"type": "inspection_refused"' in line):
            event=json.loads(line)
            (root/'observer_failure.json').write_text(json.dumps(event))
            return True

while r.step(ts)!=-1:
    now=r.getTime()
    if now-last<1: continue
    last=now
    done=list((root/'logs').glob('inspection_*.json'))
    if settings['mapping']:
        done=list((root/'logs').glob('slam_*/handoff.json'))
    failed=(root/'controller_error.txt').exists() or controller_fault()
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
