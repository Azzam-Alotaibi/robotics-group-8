"""Isolated Webots experiments: one mapping checkpoint, two paired policies.

Every phase is a separate project copy. No changes to the user's open world,
Python settings, or source configs are required. Truth is used only by the
simulator/observer and offline evaluator. Failed runs remain failed in reports.
"""
import argparse
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import hashlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.process_cleanup import isolated_process_options,stop_owned_process_tree
from scripts.five_room_layouts import five_room_layout
from integration.robot_geometry import PIONEER_DISCS
from integration.mission_lifecycle import mission_checkpoint_key
from simulated_sensors.hotspot_generator import generate_hotspots


def read_rows(path):
    if path is None:
        return []
    rows = []
    for line in path.read_text(encoding='utf-8').splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            pass  # A concurrently written final line is read on the next poll.
    return rows


def latest(folder, pattern):
    return next(iter(sorted(folder.glob(pattern),reverse=True,
        key=mission_checkpoint_key if pattern=='inspection_*.json' else None)),None)


def box(name, x,y,sx,sy,z=1.25,sz=2.5):
    return f'''SolidBox {{ translation {x} {y} {z} name "{name}" size {sx} {sy} {sz}
 appearance PBRAppearance {{ baseColor .65 .72 .78 roughness 1 metalness 0 }} }}\n'''


def layout_world(layout, dynamic=False, cart_y=-1.5, five_rooms=None):
    if not math.isfinite(cart_y) or not -2.1<=cart_y<=-1.0:
        raise ValueError('Cart lane must remain within the corridor')
    source = (ROOT/'worlds/inspection_demo.wbt').read_text()
    head = source[:source.index('Floor {')]
    start = source.index('DEF INSPECTION_ROBOT')
    depth,end = 0,start
    opened = False
    for end in range(start,len(source)):
        if source[end]=='{': depth+=1; opened=True
        if source[end]=='}': depth-=1
        if opened and depth==0: break
    robot = source[start:end+1]
    # Replace only the top-level spawn and arguments, never sensor mounts.
    import re
    robot = re.sub(r'translation [^\n]*','translation SPAWN_POSITION',robot,count=1)
    robot = re.sub(r'rotation [^\n]*','rotation 0 0 1 SPAWN_YAW',robot,count=1)
    robot = re.sub(r'controllerArgs\s*\[[^\]]*\]','controllerArgs [ ROBOT_ARGUMENTS ]',robot,count=1)
    if five_rooms is not None:
        if dynamic:
            raise ValueError('The five-room temperature experiment uses a static environment')
        from tools.make_markers import marker_node
        text = head + 'Floor { size 11 13 }\n'
        for item in five_rooms['boxes']:
            xa, xb, ya, yb = item['bounds']
            height = item['height_m']
            text += box(item['name'], (xa+xb)/2, (ya+yb)/2, xb-xa, yb-ya, height/2, height)
        for marker in five_rooms['markers']:
            text += marker_node(marker['id'], marker['x'], marker['y'], .3475, marker['yaw']) + '\n'
        return text + simulation_robots(robot, False), [item['bounds'] for item in five_rooms['boxes']]
    obstacles = [(-3.1,-2.9,-2.6,2.6),(2.9,3.1,-2.6,2.6),
                 (-3.1,3.1,-2.6,-2.4),(-3.1,3.1,2.4,2.6)]
    # Two storage-room door segments and a corridor; vary shelving/partition.
    obstacles += [(-3,-.7,-.7,-.5),(.7,3,-.7,-.5)]
    if layout>=1:
        obstacles += [(-.1,.1,.7,2.4)]
    if layout==2:
        obstacles += [(1.3,2.7,.8,1.0)]
    text = head+'Floor { size 8 7 }\n'
    if dynamic:
        # Approximate a trolley's rolling base with a low-friction contact.
        # Default box/floor friction can cancel the imposed velocity entirely.
        # A yielding body can enter ODE sleep; velocity commands alone may
        # then leave it parked after the robot moves away. An idle timeout
        # longer than the experiment keeps this driven fixture awake without resetting physics
        # or teleporting it. Static experiments retain the normal settings.
        text=text.replace('WorldInfo {','WorldInfo {\n  physicsDisableTime 1000000000\n  contactProperties [ ContactProperties { material1 "cart_rollers" material2 "default" coulombFriction [ 0.02 ] bounce 0 } ]',1)
    for i,(xa,xb,ya,yb) in enumerate(obstacles):
        text += box('wall_'+str(i),(xa+xb)/2,(ya+yb)/2,xb-xa,yb-ya)
    # A three-level shelf with posts visible at the lidar plane.
    for z in (.25,.8,1.35):
        text += box('shelf_'+str(z),-2.1,1.7,1.1,.45,z,.06)
    for x in (-2.65,-1.55):
        for y in (1.475,1.925):
            text += box(f'post_{x}_{y}',x,y,.06,.06,.8,1.6)
            obstacles.append((x-.03,x+.03,y-.03,y+.03))
    # Physical shelf footprint also counts for truth accessibility.
    obstacles.append((-2.65,-1.55,1.475,1.925))
    from tools.make_markers import marker_node
    text += marker_node(12,-.95,-.705,.3475,-math.pi/2)+'\n'
    text += marker_node(13,.95,-.705,.3475,-math.pi/2)+'\n'
    if dynamic:
        text += 'DEF DYNAMIC_OBSTACLE Solid { translation -1 '+str(cart_y)+' .4 contactMaterial "cart_rollers" children [ Shape { appearance PBRAppearance { baseColor .9 .4 .1 } geometry Box { size .45 .45 .8 } } ] boundingObject Box { size .45 .45 .8 } physics Physics { density -1 mass 20 centerOfMass [ 0 0 -.25 ] } }\n'
    return text + simulation_robots(robot, dynamic), obstacles


def simulation_robots(robot, dynamic):
    return (robot+'\nRobot { name "environment_supervisor" supervisor TRUE controller "environment_supervisor" controllerArgs [ "--field" "config/experiment_field.json" '+('"--dynamic"' if dynamic else '')+' ] children [ Emitter { name "temperature emitter" channel 7 } ] }\n'
            +'\nRobot { name "experiment_observer" supervisor TRUE controller "experiment_observer" }\n')


OBSERVER = '''from controller import Supervisor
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
'''


def project(destination, world, field, noise, mapping, limit, speed=.12, spacing=.8,map_resolution=None,
            snap=False, refine=0, en_route=False, exploration_radius=.32, *, five_rooms=False):
    destination.mkdir(parents=True,exist_ok=False)
    for sub in ('integration','slam','localisation','perception','simulated_sensors','temperature_mapping','config'):
        shutil.copytree(ROOT/sub,destination/sub,ignore=shutil.ignore_patterns('__pycache__'))
    for sub in ('robot_interface','environment_supervisor'):
        shutil.copytree(ROOT/'controllers'/sub,destination/'controllers'/sub,
                        ignore=shutil.ignore_patterns('__pycache__','runtime.ini'))
    # Record controller startup failures even when the Windows Webots launcher
    # does not forward its embedded console to stdout/stderr.
    control=destination/'controllers/robot_interface/robot_interface.py'
    original=control.read_text(encoding='utf-8')
    control.with_name('implementation.txt').write_text(original,encoding='utf-8')
    control.write_text('''from pathlib import Path
import traceback
try:
    exec(compile(Path(__file__).with_name('implementation.txt').read_text(encoding='utf-8'),__file__,'exec'),globals())
except BaseException:
    (Path(__file__).resolve().parents[2]/'controller_error.txt').write_text(traceback.format_exc())
    raise
''')
    shutil.copytree(ROOT/'worlds/textures',destination/'worlds/textures')
    (destination/'worlds/experiment.wbt').write_text(world,encoding='utf-8')
    (destination/'config/experiment_field.json').write_text(json.dumps(field))
    (destination/'config/noise.json').write_text(json.dumps(noise))
    settings=json.loads((destination/'config/inspection.json').read_text())
    if five_rooms:
        settings['max_keyframes'] = 5000
    if map_resolution is not None:settings['map_resolution_m']=map_resolution
    settings['exploration']={**settings.get('exploration', {}),
                             'timeout_s':limit-10,'refresh_s':4,'radius_m':exploration_radius,
                             'linear_speed_m_s':speed}
    settings['inspection']['timeout_s']=limit-10
    settings['inspection']['linear_speed_m_s']=speed
    settings['inspection']['spacing_m']=spacing
    settings['inspection']['snap_margin']=snap
    settings['inspection']['refine_rounds']=refine
    settings['inspection']['en_route_readings']=en_route
    # sensor spec only, so the robot's map weights readings right; no hotspot data
    settings['inspection']['reading_sd_c']=field['sensor_noise_c']
    (destination/'config/inspection.json').write_text(json.dumps(settings))
    (destination/'config/observer.json').write_text(json.dumps({'mapping':mapping,'limit_s':limit}))
    folder=destination/'controllers/experiment_observer'
    folder.mkdir(parents=True)
    (folder/'experiment_observer.py').write_text(OBSERVER)
    for sub in ('robot_interface','environment_supervisor','experiment_observer'):
        (destination/'controllers'/sub/'runtime.ini').write_text('[python]\nCOMMAND = '+Path(sys.executable).as_posix()+'\n')


def launch(project_dir, webots, port, timeout):
    if not math.isfinite(timeout) or timeout<=0:
        raise ValueError('Wall timeout must be finite and positive')
    started=time.monotonic()
    command=[str(webots),'--batch','--minimize','--mode=fast','--no-rendering','--stdout','--stderr',
             f'--port={port}',str(project_dir/'worlds/experiment.wbt')]
    outcome={'status':'starting','command':command,'wall_timeout_s':timeout}
    def save():
        outcome['elapsed_wall_s']=time.monotonic()-started
        outcome['observer_result_exists']=(project_dir/'observer_result.json').exists()
        (project_dir/'launcher_outcome.json').write_text(json.dumps(outcome,indent=2),encoding='utf-8')
    with (project_dir/'webots_stdout.txt').open('w') as out, (project_dir/'webots_stderr.txt').open('w') as err:
        try:
            process=subprocess.Popen(command,stdout=out,stderr=err,**isolated_process_options())
        except OSError as error:
            outcome.update(status='spawn_error',error=str(error));save()
            return False
        outcome['pid']=process.pid
        try:
            outcome.update(status='exited',returncode=process.wait(timeout=timeout))
        except subprocess.TimeoutExpired:
            outcome['status']='wall_timeout'
            try:
                outcome['cleanup']=stop_owned_process_tree(process)
            except Exception as error:
                outcome.update(status='cleanup_failed',error=str(error));save()
                raise
            save()
            return False
        except BaseException:
            outcome['status']='interrupted'
            try:
                outcome['cleanup']=stop_owned_process_tree(process)
            except Exception as error:
                outcome.update(status='cleanup_failed',error=str(error));save()
                raise
            save()
            raise
    save()
    return outcome['returncode']==0 and outcome['observer_result_exists']


def launcher_outcome(project_dir):
    path=project_dir/'launcher_outcome.json'
    return json.loads(path.read_text(encoding='utf-8')) if path.exists() else None


def random_hotspots(obstacles, seed, count=2, rooms=None):
    """Place heat sources reproducibly, clear of walls and the shelf."""
    bounds = ({r['code']: [r['bounds']] for r in rooms} if rooms else {'room':[(-2.9,2.9,-2.4,2.4)]})
    settings={'rooms_in_use':list(bounds),'rooms':bounds,
              'obstacles':obstacles,'margin_m':.4,'count_min':count,'count_max':count,
              'min_separation_m':1.5,'peak_rise_c':8,'radius_m':.6}
    return [{k:v for k,v in h.items() if k!='room'} for h in generate_hotspots(settings,1000+seed)]


def thermal_condition(args, layout, seed):
    if args.proposal_sweep:
        # Four combinations plus a middle condition. Rotate their seed
        # assignments so a source count is not tied to one seed across layouts.
        cases = ((1, .1), (3, .5), (2, .3), (1, .5), (3, .1))
        return cases[(seed + 2 * layout) % len(cases)]
    return args.hotspot_count, args.temperature_noise_c


def truth_distance(rows):
    points = [(row['true_pose']['x_m'], row['true_pose']['y_m']) for row in rows]
    return sum(math.dist(a, b) for a, b in zip(points, points[1:])) if points else None


def run_pair(args, layout, seed):
    from integration.metrics import accessible_regions,detection_metrics,position_rmse,room_metrics,actor_motion_metrics
    pair=args.output/f'layout_{layout}_seed_{seed}'
    pair.mkdir(parents=True,exist_ok=False)
    geometry = five_room_layout(layout) if args.five_rooms else None
    if geometry:
        (pair/'geometry.json').write_text(json.dumps(geometry,indent=2),encoding='utf-8')
    world,obstacles=layout_world(layout,args.dynamic,args.cart_y,geometry)
    spawn=[0,-1.5,math.pi/2]
    bounds = geometry['bounds'] if geometry else [-3,3,-2.5,2.5]
    rooms = geometry['rooms'] if geometry else [{'code':'W01','bounds':[-3,3,-.6,2.5]}]
    count, temperature_noise = thermal_condition(args, layout, seed)
    field={'base_temperature_c':20,'threshold_c':25,'sensor_noise_c':temperature_noise,
           'seed':seed,'hotspots':[{'x_m':1.6,'y_m':1.5,'peak_rise_c':9,'radius_m':.65},
                                  {'x_m':-1.7,'y_m':.6,'peak_rise_c':8,'radius_m':.55}]}
    if args.random_hotspots or count is not None or geometry:
        field['hotspots']=random_hotspots(obstacles,seed,count if count is not None else 2,
                                          rooms if geometry else None)
    condition = {'hotspot_count': len(field['hotspots']), 'temperature_noise_c': temperature_noise}
    noise={'odometry_level':args.noise,'lidar_level':args.noise,'seed':seed}
    mapping=pair/'mapping'
    text=world.replace('SPAWN_POSITION','0 -1.5 .0975').replace('SPAWN_YAW',str(spawn[2]))
    text=text.replace('ROBOT_ARGUMENTS','"--slam" "--rooms" "--auto" "--mapping-only"')
    # Map in the static world; introduce the actor only during inspection.
    if args.dynamic:
        text=text.replace('"--dynamic"','')
        # This fixture writes the actor as one complete line. Remove its body
        # as well as its controller argument: otherwise the supposedly static
        # mapping run learns a parked cart as a permanent wall.
        text='\n'.join(line for line in text.split('\n')
                       if not line.startswith('DEF DYNAMIC_OBSTACLE '))
    project(mapping,text,field,noise,True,args.limit,args.speed,args.spacing,args.map_resolution,
            args.snap,args.refine,args.en_route,args.exploration_radius,five_rooms=args.five_rooms)
    mapping_ok=launch(mapping,args.webots,args.port,args.wall_timeout)
    handoff=latest(mapping/'logs','slam_*/handoff.json')
    results=[]
    if not mapping_ok or handoff is None:
        failures=[]
        for f in (mapping/'logs').glob('exploration_*.json'):
            failures.append(json.loads(f.read_text()))
        return {'layout':layout,'seed':seed,**condition,'state':'mapping_failed','hotspots':field['hotspots'],
                'detail':str(mapping),'launcher_outcome':launcher_outcome(mapping),
                'exploration_outcomes':failures,'policies':[]}
    map_directory=handoff.parent
    map_truth=[r for r in read_rows(latest(mapping/'logs','ground_truth_*.jsonl')) if r['type']=='sample']
    map_robot=[r for r in read_rows(latest(mapping/'logs','robot_data_*.jsonl')) if r['type']=='sample']
    checkpoint=map_truth[-1]['true_pose']
    physical=json.loads((mapping/'observer_result.json').read_text())['physical_checkpoint']
    # Static layouts have an identical origin: the mapping spawn. Truth is
    # used to restore physical experimental state, never passed to navigation.
    regions=accessible_regions(field,bounds,obstacles,spawn)
    for strategy in args.strategies:
        dest=pair/strategy
        text=world.replace('SPAWN_POSITION',' '.join(map(str,physical['translation'])))
        text=text.replace('rotation 0 0 1 SPAWN_YAW',
                          'rotation '+' '.join(map(str,physical['rotation'])))
        text=text.replace('ROBOT_ARGUMENTS',f'"--rooms" "--auto" "--strategy" "{strategy}" "--load-map" "{map_directory.as_posix()}"')
        project(dest,text,field,noise,False,args.limit,args.speed,args.spacing,args.map_resolution,
                args.snap,args.refine,args.en_route,args.exploration_radius,five_rooms=args.five_rooms)
        launch(dest,args.webots,args.port,args.wall_timeout)
        path=latest(dest/'logs','inspection_*.json')
        if path is None:
            events=[r for r in read_rows(latest(dest/'logs','robot_data_*.jsonl'))
                    if r.get('type') in ('inspection_refused','estimation_error','integration_error')]
            results.append({'strategy':strategy,'state':'no_result','directory':str(dest),
                            'diagnostics':events[-5:],'launcher_outcome':launcher_outcome(dest)})
            continue
        result=json.loads(path.read_text())
        truth=[r for r in read_rows(latest(dest/'logs','ground_truth_*.jsonl')) if r['type']=='sample']
        robot=[r for r in read_rows(latest(dest/'logs','robot_data_*.jsonl')) if r['type']=='sample']
        actual_end=truth[-1]['true_pose'] if truth else None
        return_error=math.dist([actual_end['x_m'],actual_end['y_m']],spawn[:2]) if actual_end else None
        metrics=detection_metrics(result['samples'],regions,spawn)
        metrics['room_identification']=room_metrics(result['samples'],truth,rooms)
        if args.dynamic:
            metrics['dynamic_actor']=actor_motion_metrics(truth)
        metrics.update(mapping_position_rmse_m=position_rmse(map_robot,map_truth,spawn,mode='mapping'),
                       inspection_position_rmse_m=position_rmse(robot,truth,spawn,mode='localising'),
                       inspection_ground_truth_distance_m=truth_distance(truth),
                       mapping_ground_truth_distance_m=truth_distance(map_truth),
                       mapping_collisions=max((r['collision_events'] for r in map_truth),default=0),
                       inspection_collisions=max((r['collision_events'] for r in truth),default=0),
                       collisions=max((r['collision_events'] for r in map_truth),default=0)+
                                  max((r['collision_events'] for r in truth),default=0),
                       actor_yield_steps=sum(r.get('actor_yielding',False) for r in truth),
                       true_return_error_m=return_error,
                       return_success=result['state']=='complete' and return_error is not None and return_error<.35)
        results.append({'strategy':strategy,**result,'metrics':metrics,
                        'launcher_outcome':launcher_outcome(dest)})
    paired=(len(results)==len(args.strategies) and all('candidate_cells' in r for r in results) and
            all(r['candidate_cells']==results[0]['candidate_cells'] for r in results))
    first = [r['samples'][0] for r in results if r.get('samples')]
    initial_match = (all(f == first[0] for f in first) if len(first) == len(args.strategies) else None)
    return {'layout':layout,'seed':seed,**condition,'state':'evaluated','identical_candidates':paired,
            'identical_first_sample':initial_match,
            'hotspots':field['hotspots'],
            'shared_map':str(map_directory),'shared_physical_checkpoint':checkpoint,
            'shared_physical_transform':physical,'mapping_launcher_outcome':launcher_outcome(mapping),
            'policies':results}


def main():
    global ROOT
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--webots',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--layouts',type=int,nargs='+',choices=(0,1,2),default=[0,1,2])
    parser.add_argument('--seeds',type=int,default=5)
    parser.add_argument('--seed-start',type=int,default=0)
    parser.add_argument('--noise',choices=('none','low','medium','high'),default='low')
    parser.add_argument('--dynamic',action='store_true')
    parser.add_argument('--cart-y',type=float,default=-1.5,
                        help='Cart lane: -1.5 is the central-blockage stress case; -1.95 leaves a passing lane')
    parser.add_argument('--limit',type=float,default=1800)
    parser.add_argument('--wall-timeout',type=float,default=1800)
    parser.add_argument('--port',type=int,default=1300)
    parser.add_argument('--speed',type=float,default=.12)
    parser.add_argument('--spacing',type=float,default=.8)
    parser.add_argument('--strategies',nargs='+',choices=('uniform','adaptive','route'),
                        default=['uniform','adaptive'],help='Inspection strategies to run on each shared map')
    parser.add_argument('--snap',action='store_true',
                        help='Move grid points that fall in the wall margin to the nearest reachable cell')
    parser.add_argument('--refine',type=int,default=0,
                        help='Rounds of extra points where the temperature map suggests an unconfirmed hotspot')
    parser.add_argument('--en-route',action='store_true',
                        help='Keep temperature readings taken while driving, for the map and refinement')
    parser.add_argument('--random-hotspots',action='store_true',
                        help='Place the two hotspots at random for each seed instead of the fixed pair')
    parser.add_argument('--hotspot-count', type=int, help='Number of randomly placed heat sources')
    parser.add_argument('--temperature-noise-c', type=float, default=.1,
                        help='Standard deviation of the thermometer noise in degrees Celsius')
    parser.add_argument('--proposal-sweep', action='store_true',
                        help='Vary thermometer noise, source count and source locations across five paired seeds')
    parser.add_argument('--five-rooms', action='store_true',
                        help='Use five marked storage rooms and sample heat sources inside those rooms')
    parser.add_argument('--exploration-radius',type=float,default=.32,
                        help='Inflation radius for frontier exploration only; inspection keeps its own')
    parser.add_argument('--map-resolution',type=float,choices=(.05,.1,.2),default=None,
                        help='Explicit occupancy and histogram spatial resolution; default uses config')
    args=parser.parse_args()
    args.output=args.output.resolve()
    args.webots=args.webots.resolve()
    if args.seeds<1 or args.seed_start<0 or args.limit<=20:
        parser.error('Require positive seeds and simulation limit > 20 seconds')
    if not math.isfinite(args.wall_timeout) or args.wall_timeout<=0:
        parser.error('Require a finite positive wall-timeout')
    if not 0<args.speed<=.4 or args.spacing<=0:
        parser.error('Require 0 < speed <= .4 and positive spacing')
    if args.refine<0:
        parser.error('Require refine >= 0')
    if args.hotspot_count is not None and args.hotspot_count < 1:
        parser.error('Require at least one hotspot')
    if not math.isfinite(args.temperature_noise_c) or args.temperature_noise_c <= 0:
        parser.error('Require positive finite thermometer noise')
    if args.proposal_sweep and (args.hotspot_count is not None or args.temperature_noise_c != .1):
        parser.error('Choose either the proposal sweep or explicit thermal conditions')
    if args.five_rooms and args.dynamic:
        parser.error('The five-room temperature experiment uses a static environment')
    # the circle still has to cover the padded Pioneer body when it turns
    body_reach=max(math.hypot(x,y)+r for x,y,r in PIONEER_DISCS)
    if not body_reach<=args.exploration_radius<=.5:
        parser.error(f'Require {body_reach:.3f} <= exploration-radius <= 0.5')
    if not math.isfinite(args.cart_y) or not -2.1<=args.cart_y<=-1.0:
        parser.error('Require -2.1 <= cart-y <= -1.0')
    args.output.mkdir(parents=True,exist_ok=False)
    # Freeze code/config/templates once so later edits to the working tree
    # cannot silently change the implementation between seeds or policies.
    snapshot=args.output/'source_snapshot'
    snapshot.mkdir()
    for sub in ('integration','slam','localisation','perception','simulated_sensors','temperature_mapping',
                'controllers','config','worlds','scripts','tools'):
        shutil.copytree(ROOT/sub,snapshot/sub,ignore=shutil.ignore_patterns(
            '__pycache__','runtime.ini','*.wbproj','logs'))
    shutil.copyfile(ROOT/'requirements.txt',snapshot/'requirements.txt')
    manifest={p.relative_to(snapshot).as_posix():hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(snapshot.rglob('*')) if p.is_file()}
    fingerprint=hashlib.sha256(json.dumps(manifest,sort_keys=True).encode()).hexdigest()
    runtime_manifest={path:value for path,value in manifest.items()
                      if path.endswith('.py') and (path.split('/')[0] in (
                          'integration','slam','localisation','perception','simulated_sensors',
                          'temperature_mapping') or
                          path.startswith(('controllers/robot_interface/','controllers/environment_supervisor/')))}
    runtime_fingerprint=hashlib.sha256(json.dumps(runtime_manifest,sort_keys=True).encode()).hexdigest()
    (args.output/'source_manifest.json').write_text(json.dumps(manifest,indent=2))
    (args.output/'runtime_manifest.json').write_text(json.dumps(runtime_manifest,indent=2))
    ROOT=snapshot
    report={'scope':'Webots compact room/corridor experiment suite; not full-factory certification',
            'noise':args.noise,'dynamic':args.dynamic,'speed_m_s':args.speed,
            'cart_route_y_m':args.cart_y if args.dynamic else None,
            'spacing_m':args.spacing,'snap_margin':args.snap,'refine_rounds':args.refine,
            'en_route_readings':args.en_route,'exploration_radius_m':args.exploration_radius,
            'random_hotspots':bool(args.random_hotspots or args.proposal_sweep
                                   or args.hotspot_count is not None or args.five_rooms),
            'proposal_sweep':args.proposal_sweep,
            'room_count':5 if args.five_rooms else 1,
            'source_fingerprint':fingerprint,
            'map_resolution_m':args.map_resolution or json.loads((ROOT/'config/inspection.json').read_text())['map_resolution_m'],
            'runtime_implementation_fingerprint':runtime_fingerprint,
            'planned_pairs':len(args.layouts)*args.seeds,'pairs':[]}
    for layout in args.layouts:
        for seed in range(args.seed_start,args.seed_start+args.seeds):
            print(f'Running layout={layout}, seed={seed}',flush=True)
            result=run_pair(args,layout,seed)
            report['pairs'].append(result)
            (args.output/'results.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
            print(f"Finished: {result['state']}",flush=True)


if __name__=='__main__':
    main()
