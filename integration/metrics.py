"""Offline ground-truth evaluation. Never imported by the robot controller."""
import math
import numpy as np
from scipy.ndimage import label, distance_transform_edt
from scipy.optimize import linear_sum_assignment
from integration.hotspot_groups import group_points


def actor_motion_metrics(truth):
    """Verify observed physical motion, never infer it from velocity commands."""
    samples=[r for r in truth if r.get('actor_position_m') is not None]
    if not samples:
        return {'patrol_observed':False,'samples':0}
    positions=np.asarray([r['actor_position_m'] for r in samples],dtype=float)
    travelled=float(np.linalg.norm(np.diff(positions[:,:2],axis=0),axis=1).sum())
    span=float(np.ptp(positions[:,0]))
    distances=[math.hypot(r['true_pose']['x_m']-p[0],r['true_pose']['y_m']-p[1])
               for r,p in zip(samples,positions)]
    # A cart may complete a lap, then sleep permanently after yielding.
    # Aggregate span/distance alone cannot detect that fixture failure.
    # Compare each displacement with the command active over that interval.
    longest_stall=stall=commanded_duration=0.
    for previous,current,p0,p1 in zip(samples,samples[1:],positions,positions[1:]):
        command=previous.get('actor_command_m_s')
        dt=current.get('simulation_time_s',0)-previous.get('simulation_time_s',0)
        if command is None or not 0<dt<=.5:
            stall=0.;continue
        if abs(command)>=.05:
            commanded_duration+=dt
            speed=float(np.linalg.norm(p1[:2]-p0[:2]))/dt
            stall=stall+dt if speed<.02 else 0.
            longest_stall=max(longest_stall,stall)
        else:
            stall=0.
    return {'samples':len(samples),'distance_m':travelled,'x_span_m':span,
            'centre_height_min_m':float(positions[:,2].min()),
            'centre_height_max_m':float(positions[:,2].max()),
            'nearest_robot_centre_m':min(distances),
            'yield_steps':sum(bool(r.get('actor_yielding')) for r in samples),
            'commanded_motion_s':commanded_duration,
            'longest_commanded_stall_s':longest_stall if commanded_duration else None,
            'drive_tracking_verified':longest_stall<=2. if commanded_duration>=2. else None,
            'patrol_observed':span>=1.5 and travelled>=2.}


def to_world(points, origin):
    points = np.asarray(points,dtype=float)
    c,s = math.cos(origin[2]),math.sin(origin[2])
    return points @ np.array([[c,s],[-s,c]]) + origin[:2]


def position_rmse(records, truth, origin, mode=None):
    if not records or not truth:
        return None
    times = np.array([r['simulation_time_s'] for r in truth])
    xy = np.array([[r['true_pose']['x_m'],r['true_pose']['y_m']] for r in truth])
    errors = []
    for r in records:
        estimate = r.get('pose_estimate') or {}
        if mode is not None and estimate.get('mode') != mode:
            continue
        pose = estimate.get('pose')
        if pose is None:
            continue
        t = r['simulation_time_s']
        if not times[0] <= t <= times[-1]:
            continue
        actual = [np.interp(t,times,xy[:,k]) for k in range(2)]
        predicted = to_world([[pose['x_m'],pose['y_m']]],origin)[0]
        errors.append(float(np.sum((predicted-actual)**2)))
    return math.sqrt(sum(errors)/len(errors)) if errors else None


def accessible_regions(field, bounds, obstacles, spawn, resolution=.1, radius=.32):
    """Threshold connected components on collision-inflated ground truth.

    Uses the same 2D Gaussian field as the simulator, including overlapping
    hotspots. This evaluates accessible above-threshold *regions*, not Gaussian
    source centres. Closed/inaccessible components are excluded.
    """
    x0,x1,y0,y1 = bounds
    xs = np.arange(x0+resolution/2,x1,resolution)
    ys = np.arange(y0+resolution/2,y1,resolution)
    x,y = np.meshgrid(xs,ys)
    blocked = np.zeros(x.shape,dtype=bool)
    for xa,xb,ya,yb in obstacles:
        blocked |= (x>=xa)&(x<=xb)&(y>=ya)&(y<=yb)
    padded = np.pad(~blocked,1,constant_values=False)
    clear = distance_transform_edt(padded)[1:-1,1:-1]*resolution > radius
    components,_ = label(clear)
    sx,sy = np.floor((np.array(spawn[:2])-[x0,y0])/resolution).astype(int)
    if not (0<=sy<len(ys) and 0<=sx<len(xs)) or components[sy,sx] == 0:
        raise ValueError('Evaluation spawn is outside accessible ground-truth space')
    accessible = components == components[sy,sx]
    temperature = np.full(x.shape,float(field['base_temperature_c']))
    for h in field['hotspots']:
        temperature += h['peak_rise_c']*np.exp(-((x-h['x_m'])**2+(y-h['y_m'])**2)/(2*h['radius_m']**2))
    regions,n = label(accessible & (temperature>=field['threshold_c']))
    return [np.column_stack((x[regions==k],y[regions==k])) for k in range(1,n+1)]


def detection_metrics(samples, regions, origin, tolerance=.35, link_m=.8):
    confirmed = [s for s in samples if s['confirmed_above_threshold']]
    points = to_world([s['position_m'] for s in confirmed],origin) if confirmed else np.empty((0,2))
    # Group repeated detections spatially, before one-to-one region matching.
    # Same linking as the mission's own clusters, so neighbouring grid points
    # over one hotspot are not counted as extra false positives.
    # A cluster is as close to a region as its nearest member.
    detections = [points[g] for g in group_points([list(p) for p in points], link_m)]
    costs = np.array([[min(np.linalg.norm(region-p,axis=1).min() for p in members) for region in regions]
                      for members in detections]).reshape(len(detections),len(regions))
    matches = []
    if costs.size:
        rows,cols = linear_sum_assignment(np.where(costs<=tolerance,costs,1e6))
        matches = [(int(r),int(c),float(costs[r,c])) for r,c in zip(rows,cols) if costs[r,c]<=tolerance]
    tp = len(matches)
    # Recall curve counts each true region at most once, using every confirmed
    # observation; final matching is reported separately for duplicate FPs.
    seen,curve = set(),[]
    for sample,point in zip(confirmed,points):
        ds = [np.linalg.norm(region-point,axis=1).min() for region in regions]
        if ds and min(ds)<=tolerance:
            seen.add(int(np.argmin(ds)))
        curve.append({'distance_m':sample.get('distance_estimated_m'),
                      'time_s':sample['time_s'],
                      'recall':len(seen)/len(regions) if regions else None})
    return {'accessible_hotspot_regions':len(regions), 'matched_regions':tp,
            'hotspot_recall':tp/len(regions) if regions else None,
            'false_positive_clusters':len(detections)-tp,
            'position_error_to_region_m':[m[2] for m in matches],
            'matching_tolerance_m':tolerance, 'recall_curve':curve}


def room_metrics(samples, truth, rooms, boundary_band=.35):
    """Evaluate room labels on true interior/corridor samples, away from doors."""
    if not truth:
        return {'evaluated_samples':0,'room_accuracy':None}
    times=np.array([r['simulation_time_s'] for r in truth])
    xy=np.array([[r['true_pose']['x_m'],r['true_pose']['y_m']] for r in truth])
    evaluated=correct=interior=inside_correct=0
    for sample in samples:
        t=sample['time_s']
        x,y=[np.interp(t,times,xy[:,k]) for k in range(2)]
        expected=None;ambiguous=False
        for room in rooms:
            xa,xb,ya,yb=room['bounds']
            if xa-boundary_band<x<xb+boundary_band and ya-boundary_band<y<yb+boundary_band:
                if xa+boundary_band<x<xb-boundary_band and ya+boundary_band<y<yb-boundary_band:
                    expected=room['code']
                else:
                    ambiguous=True
        if ambiguous: continue
        evaluated+=1
        good=sample.get('room')==expected
        correct+=good
        if expected is not None:
            interior+=1;inside_correct+=good
    return {'evaluated_samples':evaluated,'room_accuracy':correct/evaluated if evaluated else None,
            'marked_interior_samples':interior,'correct_marked_interior_samples':inside_correct,
            'boundary_exclusion_m':boundary_band}
