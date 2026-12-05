"""Prepare or run three marked storage rooms and one shared corridor.

This is a compact replacement scene, not evidence for either original factory layout.
Ground-truth room rectangles remain evaluation-only.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.run_inspection_experiments import project,layout_world,random_hotspots,launch,box
from scripts.audit_factory_run import audit
from scripts.report_factory_run import report
from integration.test_speed import fast_test_settings


def three_room_layout(layout=0):
    if type(layout) is not int or layout not in (0,1,2):
        raise ValueError('Choose layout 0, 1 or 2')
    offsets=((0.,0.,0.),(-.2,.2,0.),(.2,-.2,.2))[layout]
    boxes,rooms,markers,racks=[],[],[],[]
    wall=.08

    def add(name,a,b,c,d,height=2.5):
        boxes.append(dict(name=name,bounds=[a,b,c,d],height_m=height))

    add('corridor_south',-4.58,4.58,-2.58,-2.42)
    add('corridor_west',-4.58,-4.42,-2.5,-.5)
    add('corridor_east',4.42,4.58,-2.5,-.5)
    for i in range(3):
        left=-4.5+3*i;right=left+3;front=-.5;back=2.5
        code=f'W{i+1:02}'
        door=(left+right)/2+offsets[i]
        add(f'{code}_west',left-wall,left+wall,front-wall,back+wall)
        if i==2:
            add(f'{code}_east',right-wall,right+wall,front-wall,back+wall)
        add(f'{code}_back',left,right,back-wall,back+wall)
        add(f'{code}_door_left',left,door-.72,front-wall,front+wall)
        add(f'{code}_door_right',door+.72,right,front-wall,front+wall)
        rack_x=left+.8 if (i+layout)%2==0 else right-.8
        racks.append(dict(code=code,x=rack_x,y=2.05))
        # The low plinth is seen by the safety lidar; three shelf boards and
        # four posts are added separately to the visible/collision world.
        add(f'{code}_rack_plinth',rack_x-.55,rack_x+.55,1.8,2.3,.3)
        ids=[12+2*i,13+2*i]
        markers.extend(dict(id=mid,x=x,y=-.585,yaw=math.pi/2)
                       for mid,x in zip(ids,(door-.87,door+.87)))
        rooms.append(dict(code=code,bounds=[left+wall,right-wall,front+wall,back-wall],
                          door_side='south',door_centre_m=[door,front],marker_ids=ids))
    return dict(layout=layout,bounds=[-4.5,4.5,-2.5,2.5],floor_m=[11,7],
                spawn=[0.,-1.5,math.pi/2],rooms=rooms,markers=markers,boxes=boxes,racks=racks)


def prepare(destination,layout=0,strategy='uniform',seed=0,noise_level='none',graph_interval=None):
    if strategy not in ('uniform','adaptive'):
        raise ValueError('Choose uniform or adaptive sampling')
    if noise_level not in ('none','low','medium','high'):
        raise ValueError('Choose a supported sensor noise level')
    if graph_interval is not None and (type(graph_interval) is not int or graph_interval<5):
        raise ValueError('Graph interval must be an integer of at least five keyframes')
    geometry=three_room_layout(layout)
    world,obstacles=layout_world(layout,five_rooms=geometry)
    world=world.replace('Floor { size 11 13 }','Floor { size 11 7 }')
    world=world.replace('SPAWN_POSITION','0 -1.5 .0975').replace('SPAWN_YAW',str(math.pi/2))
    world=world.replace('ROBOT_ARGUMENTS',f'"--slam" "--rooms" "--auto" "--strategy" "{strategy}"')
    for rack in geometry['racks']:
        x,y,code=rack['x'],rack['y'],rack['code']
        for n,z in enumerate((.35,.95,1.55),1):
            world+=box(f'{code}_shelf_level_{n}',x,y,1.1,.5,z,.06)
        for n,(dx,dy) in enumerate(((-.51,-.21),(-.51,.21),(.51,-.21),(.51,.21)),1):
            world+=box(f'{code}_shelf_post_{n}',x+dx,y+dy,.08,.08,.9,1.8)
    field=dict(base_temperature_c=20.,threshold_c=25.,sensor_noise_c=.1,seed=seed,
               hotspots=random_hotspots(obstacles,seed,2,geometry['rooms']))
    noise=json.loads((ROOT/'config/noise.json').read_text())
    noise.update(odometry_level=noise_level,lidar_level=noise_level,seed=seed+1)
    settings=fast_test_settings(json.loads((ROOT/'config/inspection.json').read_text()))
    settings['max_keyframes']=5000
    settings['slam']['submap_keyframes']=5
    if graph_interval is not None:
        settings['slam']['optimise_every_keyframes']=graph_interval
    settings['exploration']['timeout_s']=1800
    settings['inspection']['timeout_s']=2700
    settings['filter']['beam_support_rescue']=True
    limit=settings['exploration']['timeout_s']+settings['inspection']['timeout_s']+30
    project(destination,world,field,noise,False,limit)
    (destination/'config/inspection.json').write_text(json.dumps(settings,indent=2),encoding='utf-8')
    markers={str(mid):room['code'] for room in geometry['rooms'] for mid in room['marker_ids']}
    (destination/'perception/marker_ids.json').write_text(json.dumps(markers,indent=2),encoding='utf-8')
    evaluation=destination/'evaluation';evaluation.mkdir()
    for name,value in (('plant_layout.json',dict(rooms=geometry['rooms'])),
                       ('geometry.json',geometry),('installed_markers.json',markers)):
        (evaluation/name).write_text(json.dumps(value,indent=2),encoding='utf-8')
    (destination/'README.txt').write_text(
        'THREE-ROOM STORAGE DEMO\nOpen worlds/experiment.wbt in Webots R2025a.\n'
        'Three storage rooms, one 2 m wide corridor, 1.44 m door gaps.\n'
        'Each room has three shelf levels, four posts and a low plinth.\n'
        'Six ArUco signs, temperature hotspots and automatic mapping/inspection/return.\n'
        'The robot builds its own map. Evaluation geometry is never a navigation input.\n'
        'This new compact scene does not validate the original factory worlds.\n'
        'Do not reuse previous maps or mix its results with previous layouts.\n',encoding='utf-8')
    inputs=('integration','slam','localisation','perception','simulated_sensors',
            'temperature_mapping','config','controllers','worlds','evaluation')
    pins={p.relative_to(destination).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
          for folder in inputs for p in (destination/folder).rglob('*') if p.is_file()}
    (destination/'source-manifest.json').write_text(json.dumps(pins,indent=2),encoding='utf-8')
    return destination


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--layout',type=int,choices=(0,1,2),default=0)
    parser.add_argument('--strategy',choices=('uniform','adaptive'),default='uniform')
    parser.add_argument('--seed',type=int,default=0)
    parser.add_argument('--noise',choices=('none','low','medium','high'),default='none')
    parser.add_argument('--graph-interval',type=int,help='Optional bounded online graph solve interval in keyframes')
    parser.add_argument('--webots',type=Path)
    parser.add_argument('--port',type=int,default=1956)
    parser.add_argument('--wall-timeout',type=float,default=10800)
    args=parser.parse_args()
    destination=prepare(args.output.resolve(),args.layout,args.strategy,args.seed,args.noise,args.graph_interval)
    print('Compact three-room project:',destination,flush=True)
    if args.webots is None:
        return
    launch(destination,args.webots,args.port,args.wall_timeout)
    report(destination,destination/'run-report.json')
    result=audit(destination,json.loads((destination/'evaluation/plant_layout.json').read_text()),
                 json.loads((destination/'evaluation/installed_markers.json').read_text()))
    (destination/'acceptance.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2),flush=True)
    if not result['accepted']:
        sys.exit(1)


if __name__=='__main__':
    main()
