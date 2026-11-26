"""Seeded known-map sensor replay through PosePipeline; not a Webots mission."""
import argparse
import csv
import hashlib
import json
import math
import platform
from pathlib import Path
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from integration.pose_pipeline import PosePipeline
from localisation import GridMap, relative_motion, wrap_angle
from localisation.demo import BOXES, synthetic_scan
from slam.geometry import compose

# Synthetic profiles only, not the team's hardware/noise-model calibration.
PROFILES = {
    'clean': (0., 0., 0., 0., 0., 0.),
    'low': (.02, .02, .002, .001, .01, .01),
    'medium': (.08, .05, .005, .003, .025, .05),
    'high': (.15, .10, .01, .006, .05, .10),
}
ROUTES = ('turn', 'curve', 'zigzag')


def route(name):
    if name == 'turn':
        return ([(float(x), 1.1, 0.) for x in np.linspace(1.1, 2.7, 21)] +
                [(2.7, 1.1, float(a)) for a in np.linspace(0, math.pi/2, 12)[1:]] +
                [(2.7, float(y), math.pi/2) for y in np.linspace(1.1, 2.7, 21)[1:]])
    if name == 'curve':
        return [(2.1 + .8*math.cos(a), 2.1 + .8*math.sin(a), float(wrap_angle(a+math.pi/2)))
                for a in np.linspace(-math.pi/2, math.pi, 55)]
    if name != 'zigzag':
        raise ValueError('Unknown route')
    # Held-out route: oblique headings and direction changes, away from obstacles.
    points = [(1.1, 1.1), (2.7, 1.9), (1.1, 2.7), (2.7, 3.1)]
    poses = []
    for start, end in zip(points, points[1:]):
        yaw = math.atan2(end[1]-start[1], end[0]-start[0])
        if poses:
            previous = poses[-1][2]
            delta = float(wrap_angle(yaw-previous))
            poses.extend([(start[0], start[1], float(wrap_angle(previous+t*delta)))
                          for t in np.linspace(0,1,12)[1:]])
        poses.extend([(float(x),float(y),yaw) for x,y in np.linspace(start,end,22)])
    return poses


def fixture_map(resolution):
    if resolution not in (.05, .1, .2):
        raise ValueError('Fixture supports resolutions .05, .1 or .2 m')
    h, w = round(5.4/resolution), round(6.4/resolution)
    yy, xx = np.mgrid[:h, :w]
    x, y = -.2+(xx+.5)*resolution, -.2+(yy+.5)*resolution
    cells = np.zeros((h,w))
    for xmin,xmax,ymin,ymax in BOXES:
        cells[(x>=xmin)&(x<xmax)&(y>=ymin)&(y<ymax)] = 1
    return GridMap(cells,resolution,(-.2,-.2),'benchmark_map')


def observations(name, profile, seed):
    rng = np.random.default_rng(np.random.SeedSequence([seed,ROUTES.index(name),list(PROFILES).index(profile)]))
    travel_bias, turn_bias, translation_sd, turn_sd, lidar_sd, dropout = PROFILES[profile]
    truth = route(name)
    angles = 4.18879/2 - (np.arange(100)+.5)*4.18879/100
    odom = np.array(truth[0])
    rows = []
    for i, pose in enumerate(truth):
        if i:
            motion = np.array(relative_motion(truth[i-1], pose))
            motion[:2] *= 1+travel_bias
            motion[:2] += rng.normal(0,translation_sd,2)
            motion[2] = motion[2]*(1+turn_bias)+rng.normal(0,turn_sd)
            odom = compose(odom,motion)
        ideal = synthetic_scan(pose,angles,4.096)
        scan = ideal.copy()
        hits = ideal < 4.096
        scan[hits] = np.clip(scan[hits]+rng.normal(0,lidar_sd,int(hits.sum())),.06,4.095999)
        scan[rng.random(len(scan)) < dropout] = np.nan
        rows.append((i*.5, pose, odom.copy(), scan))
    return rows


def run_trial(name, profile, seed, config):
    data = observations(name,profile,seed)
    metadata = {'type':'metadata','schema_version':1,'distance_unit':'m','angle_unit':'rad','lidar':{'horizontal_resolution':100,'number_of_layers':1,
        'field_of_view_rad':4.18879,'min_range_m':.06,'max_range_m':4.096,
        'mount_translation_m':[0,0,.3],'mount_rotation_axis_angle':[0,0,1,0]}}
    rows, elapsed = [], []
    digest = hashlib.sha256()
    for stamp,truth,odom,scan in data:
        for value in (np.array([stamp]),np.array(truth),odom,scan):
            digest.update(np.asarray(value,dtype='<f8').tobytes())
    result = {'route':name,'profile':profile,'seed':seed,'input_sha256':digest.hexdigest(),
              'planned_samples':len(data),'state':'complete'}
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        grid = fixture_map(config.get('map_resolution_m',.2)); grid.save(folder/'map.json')
        (folder/'handoff.json').write_text(json.dumps({'pose':data[0][1],
            'initial_uncertainty':{'position_sigma_m':.25,'heading_sigma_rad':.2}}))
        start = time.perf_counter()
        try:
            p = PosePipeline(metadata,config); p.resume(folder)
            result['setup_ms'] = (time.perf_counter()-start)*1000
            origin_odom = data[0][2]
            for index,(stamp,truth,odom,scan) in enumerate(data):
                # Encoder origin matches checkpoint semantics; both methods share observations.
                relative_odom = relative_motion(origin_odom,odom)
                start = time.perf_counter()
                report = p.update(scan,relative_odom,stamp)
                elapsed.append((time.perf_counter()-start)*1000)
                pose = report['pose']
                rows.append({'route':name,'profile':profile,'seed':seed,'step':index,'time_s':stamp,
                    'truth_x_m':truth[0],'truth_y_m':truth[1],'truth_heading_rad':truth[2],
                    'odom_x_m':float(odom[0]),'odom_y_m':float(odom[1]),'odom_heading_rad':float(odom[2]),
                    'estimate_x_m':pose['x_m'],'estimate_y_m':pose['y_m'],'estimate_heading_rad':pose['theta_rad'],
                    'odometry_position_error_m':math.hypot(odom[0]-truth[0],odom[1]-truth[1]),
                    'localisation_position_error_m':math.hypot(pose['x_m']-truth[0],pose['y_m']-truth[1]),
                    'odometry_heading_error_rad':float(wrap_angle(odom[2]-truth[2])),
                    'localisation_heading_error_rad':float(wrap_angle(pose['theta_rad']-truth[2])),
                    'update_ms':elapsed[-1], 'health_state':report['localisation_health']['state']})
        except (ValueError,RuntimeError) as error:
            result.update(state='failed',error=str(error))
    result['samples'] = len(rows)
    for method in ('odometry','localisation'):
        for quantity,unit in (('position','m'),('heading','rad')):
            key=f'{method}_{quantity}_error_{unit}'
            result[f'{method}_{quantity}_rmse_{unit}'] = (
                float(np.sqrt(np.mean([r[key]**2 for r in rows]))) if rows else None)
    result['update_median_ms'] = float(np.median(elapsed)) if elapsed else None
    result['update_p95_ms'] = float(np.percentile(elapsed,95)) if elapsed else None
    result['degraded_samples'] = sum(r['health_state']=='degraded' for r in rows)
    return rows,result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--config',type=Path,default=ROOT/'config/inspection.json')
    parser.add_argument('--seeds',type=int,default=3)
    parser.add_argument('--seed-start',type=int,default=0)
    parser.add_argument('--split',choices=('development','heldout'),default='development')
    parser.add_argument('--profiles',nargs='+',choices=tuple(PROFILES),default=list(PROFILES))
    args=parser.parse_args()
    if args.seeds<1 or args.seed_start<0:parser.error('Seeds must be positive; seed-start nonnegative')
    config=json.loads(args.config.read_text())
    fixture_map(config.get('map_resolution_m',.2))
    args.output.mkdir(parents=True,exist_ok=False)
    names=('turn','curve') if args.split=='development' else ('zigzag',)
    summary={'scope':'synthetic_known_map_pose_pipeline_replay_not_Webots',
             'split':args.split,'config':config,'profiles':PROFILES,
             'profile_columns':['travel_bias','turn_bias','translation_sd_m','turn_sd_rad','lidar_sd_m','dropout_probability'],
             'python':platform.python_version(),'numpy':np.__version__,
             'platform':platform.platform(),'routes':list(names),'seeds':list(range(args.seed_start,args.seed_start+args.seeds)),
             'source_sha256':{},'runs':[]}
    for name in ('scripts/benchmark_localisation.py','localisation/demo.py','localisation/grid_markov.py',
                 'integration/pose_pipeline.py','integration/window_filter.py','integration/localisation_health.py',
                 'slam/geometry.py','slam/pipeline.py'):
        summary['source_sha256'][name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
    all_rows=[]
    for name in names:
        for profile in args.profiles:
            for seed in summary['seeds']:
                rows,result=run_trial(name,profile,seed,config)
                all_rows.extend(rows);summary['runs'].append(result)
                (args.output/'summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
                print(name,profile,seed,result['state'],flush=True)
    if all_rows:
        with (args.output/'trajectories.csv').open('w',newline='') as handle:
            writer=csv.DictWriter(handle,fieldnames=list(all_rows[0]));writer.writeheader();writer.writerows(all_rows)
    print('Results:',args.output,flush=True)
    return int(any(r['state']!='complete' for r in summary['runs']))


if __name__=='__main__':
    raise SystemExit(main())
