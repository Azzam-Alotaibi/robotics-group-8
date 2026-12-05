"""Evaluate online SLAM on recorded ranges/encoders; truth is evaluation-only.

Example: python scripts/replay_slam_quality.py --recording RUN/logs/robot_data.jsonl
  --truth RUN/logs/ground_truth.jsonl --config RUN/config/inspection.json
  --submap-keyframes 5 --max-time 200 --output replay.json
Loop closure is disabled here to isolate local tracking. A replay is not a
physical task-completion test and does not measure collision avoidance.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from slam.geometry import between,wrap_angle
from slam.pipeline import LidarModel,Slam


def read_prefix(path,max_time):
    with path.open(encoding='utf-8') as stream:
        for line in stream:
            try:
                row=json.loads(line)
            except ValueError:
                if not line.endswith('\n'):
                    break
                raise
            if row.get('type')=='sample' and row['simulation_time_s']>max_time:
                break
            yield row


def evaluate(recording,truth_path,config_path,count=5,max_time=200.):
    if not np.isfinite(max_time) or max_time<=0:
        raise ValueError('Replay cutoff must be finite and positive')
    rows=iter(read_prefix(recording,max_time))
    metadata=next(rows)
    settings=json.loads(config_path.read_text(encoding='utf-8'))
    options={**settings.get('slam',{}),'submap_keyframes':count,'loop_closure':False}
    estimator=Slam(LidarModel.from_metadata(metadata),max_keyframes=settings.get('max_keyframes',5000),**options)
    stamps,estimates=[],[]
    started=time.perf_counter()
    for row in rows:
        if row.get('type')!='sample':
            continue
        odometry=row['odometry']
        stamp=row['simulation_time_s']
        pose=estimator.update(row['lidar_ranges_m'],[odometry[k] for k in ('x_m','y_m','theta_rad')],stamp)
        stamps.append(stamp);estimates.append(pose.copy())
    elapsed=time.perf_counter()-started
    if not stamps:
        raise ValueError('No sensor samples within replay cutoff')
    # The estimator has finished before any simulator truth is read.
    truth=[row for row in read_prefix(truth_path,stamps[-1]+1.) if row.get('type')=='sample']
    if not truth:
        raise ValueError('Missing physical reference observations')
    times=np.array([row['simulation_time_s'] for row in truth])
    if times[0]>stamps[0] or times[-1]<stamps[-1] or (np.diff(times)<=0).any():
        raise ValueError('Truth must bracket the recording with increasing timestamps')
    poses=np.array([[row['true_pose'][k] for k in ('x_m','y_m','theta_rad')] for row in truth])
    poses[:,2]=np.unwrap(poses[:,2])
    actual=np.column_stack([np.interp(stamps,times,poses[:,i]) for i in range(3)])
    actual=np.array([between(actual[0],pose) for pose in actual])
    errors=np.array(estimates)-actual;errors[:,2]=wrap_angle(errors[:,2])
    return dict(scope='Recorded local-tracking replay, loop closure off; truth read only after estimation. Not physical acceptance.',
                submap_keyframes=count,samples=len(stamps),last_simulation_time_s=stamps[-1],elapsed_s=elapsed,
                keyframes=len(estimator.keyframes),mapped_keyframes=sum(frame.mapped for frame in estimator.keyframes),
                reanchors=estimator.reanchors,position_rmse_m=float(np.sqrt(np.mean(np.sum(errors[:,:2]**2,axis=1)))),
                heading_rmse_deg=float(np.degrees(np.sqrt(np.mean(errors[:,2]**2)))),
                settings_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest())


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--recording',type=Path,required=True)
    parser.add_argument('--truth',type=Path,required=True)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--submap-keyframes',type=int,default=5)
    parser.add_argument('--max-time',type=float,default=200.)
    args=parser.parse_args()
    result=evaluate(args.recording,args.truth,args.config,args.submap_keyframes,args.max_time)
    args.output.write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))
