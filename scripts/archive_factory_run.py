"""Seal a terminated factory attempt with physical truth and replay provenance."""
import argparse
import gzip
import hashlib
import json
from pathlib import Path
import shutil
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.archive_dynamic_study import compress,copy,digest


def write(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,indent=2),encoding='utf-8')


def full_chunks(source,destination,limit=64*1024*1024):
    """Retain every byte, including an interrupted final line, below Git's limit."""
    destination.mkdir(parents=True)
    chunks=[];total=hashlib.sha256();size=0;handle=None;current_size=0
    current_hash=None;path=None
    def close():
        if handle is not None:
            handle.close()
            chunks.append({'path':path.name,'uncompressed_bytes':current_size,
                           'uncompressed_sha256':current_hash.hexdigest(),'compressed_sha256':digest(path)})
    try:
        with source.open('rb') as stream:
            for line in stream:
                if handle is None or current_size+len(line)>limit:
                    close();path=destination/f'part-{len(chunks):04d}.jsonl.gz'
                    handle=gzip.GzipFile(filename=str(path),mode='wb',mtime=0)
                    current_size=0;current_hash=hashlib.sha256()
                handle.write(line);current_hash.update(line);current_size+=len(line)
                total.update(line);size+=len(line)
        close();handle=None
    finally:
        if handle is not None:handle.close()
    return {'bytes':size,'sha256':total.hexdigest(),'chunks':chunks}


def archive(source,destination,retain_full=False):
    source=source.resolve();destination=destination.resolve()
    launch=source/'launcher_outcome.json'
    if not launch.exists():raise ValueError('Refuse to seal a still-running attempt')
    status=json.loads(launch.read_text())['status']
    if status not in ('exited','wall_timeout','spawn_error','interrupted','interrupted_unknown'):
        raise ValueError('Refuse to seal a possibly live or unknown launcher state')
    if status=='interrupted_unknown' and not (source/'interruption.json').exists():
        raise ValueError('Unexpected process loss requires an explicit interruption record')
    manifest=json.loads((source/'source-manifest.json').read_text())
    for name,value in manifest.items():
        if Path(name).is_absolute() or '..' in Path(name).parts:raise ValueError('Invalid manifest path')
        assert digest(source/name)==value,name
    destination.mkdir(parents=True,exist_ok=False)
    (destination/'.gitattributes').write_text('* -text whitespace=cr-at-eol\n',encoding='utf-8')
    for name in manifest:copy(source/name,destination/name)
    for path in (source/'evaluation').rglob('*'):
        if path.is_file():copy(path,destination/path.relative_to(source))
    for folder in ('textures','factory_textures'):
        for path in (source/'worlds'/folder).rglob('*'):
            if path.is_file():copy(path,destination/path.relative_to(source))
    # The first baseline pin omitted some non-runtime inputs. Preserve their
    # actual bytes as additional indexed evidence, without inventing old pins.
    for name in ('source-manifest.json','launcher_outcome.json','observer_result.json','observer_failure.json',
                 'controller_error.txt','webots_stdout.txt','webots_stderr.txt','acceptance-protocol.json',
                 'candidate-gate.json','controlled-stop.json','interruption.json','source-pin-provenance.json',
                 'factory-report.json','factory-acceptance.json','worlds/experiment.wbt'):
        if (source/name).exists():copy(source/name,destination/name)
    for name in ('inspection_factory.json','temperature_field.json','noise.json'):
        copy(source/'config'/name,destination/'config'/name)
    for path in (source/'logs').rglob('*.json'):
        copy(path,destination/path.relative_to(source))
    robots=list((source/'logs').glob('robot_data_*.jsonl'));truths=list((source/'logs').glob('ground_truth_*.jsonl'))
    if len(robots)>1 or len(truths)>1:raise ValueError('Refuse ambiguous recordings')
    robot=robots[0] if robots else None;truth=truths[0] if truths else None
    (destination/'logs').mkdir(exist_ok=True)
    if truth is not None:compress(truth,destination/'logs'/(truth.name+'.gz'))
    keep=('type','simulation_time_s','odometry','pose_estimate','room','door_room','guard_state',
          'exploration_state','inspection_state','navigation','requested_motion','next_command')
    truncated=False
    if robot is not None:
        with robot.open(encoding='utf-8') as inp,gzip.open(destination/'logs'/(robot.name+'.gz'),'wt',encoding='utf-8') as out:
            for line in inp:
                try:row=json.loads(line)
                except ValueError:
                    if line.endswith('\n') or inp.read(1):raise
                    truncated=True;break
                if row.get('type')=='sample':row={key:row[key] for key in keep if key in row}
                out.write(json.dumps(row)+'\n')
    provenance={'original_root':str(source),'controller_recording_bytes':robot.stat().st_size if robot else None,
                'controller_recording_sha256':digest(robot) if robot else None,'truth_sha256':digest(truth) if truth else None,
                'controller_recording_truncated_tail':truncated,'projected_controller_recording':True,
                'full_controller_recording_retained':bool(retain_full and robot is not None)}
    if retain_full and robot is not None:
        retained=full_chunks(robot,destination/'full-controller')
        assert retained['bytes']==provenance['controller_recording_bytes']
        assert retained['sha256']==provenance['controller_recording_sha256']
        provenance['full_controller_chunks']=retained
    write(destination/'provenance.json',provenance)
    index={p.relative_to(destination).as_posix():{'bytes':p.stat().st_size,'sha256':digest(p)}
           for p in sorted(destination.rglob('*')) if p.is_file()}
    write(destination/'evidence-index.json',index)
    return provenance


def verify_archive(folder):
    index=json.loads((folder/'evidence-index.json').read_text())
    inventory={p.relative_to(folder).as_posix() for p in folder.rglob('*') if p.is_file()
               and p.name not in ('evidence-index.json','verification.json')}
    assert inventory==set(index),'Retained inventory changed'
    for name,expected in index.items():
        path=folder/name
        assert path.stat().st_size==expected['bytes'] and digest(path)==expected['sha256'],name
    provenance=json.loads((folder/'provenance.json').read_text())
    if provenance['full_controller_recording_retained']:
        h=hashlib.sha256();size=0
        for entry in provenance['full_controller_chunks']['chunks']:
            chunk=folder/'full-controller'/entry['path'];part=hashlib.sha256();part_size=0
            assert digest(chunk)==entry['compressed_sha256']
            with gzip.open(chunk,'rb') as stream:
                while block:=stream.read(1024*1024):
                    h.update(block);part.update(block);size+=len(block);part_size+=len(block)
            assert part_size==entry['uncompressed_bytes'] and part.hexdigest()==entry['uncompressed_sha256']
        assert size==provenance['controller_recording_bytes']
        assert h.hexdigest()==provenance['controller_recording_sha256']
    return {'indexed_files':len(index),'full_controller_recording_retained':provenance['full_controller_recording_retained']}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path);parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--retain-full',action='store_true')
    args=parser.parse_args()
    print(json.dumps(archive(args.source,args.output,args.retain_full),indent=2))
