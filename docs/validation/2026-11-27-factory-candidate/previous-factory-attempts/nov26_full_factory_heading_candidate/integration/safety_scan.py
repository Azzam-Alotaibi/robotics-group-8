"""Project a measured auxiliary scan from its mount into the robot frame."""
import math

SAFETY_MOUNT=(0.,0.,.165)


def body_observations(ranges,angles,min_range,max_range):
    distances=[];bearings=[]
    for r,a in zip(ranges,angles):
        if r is None or not math.isfinite(r) or not min_range<=r<max_range:continue
        x=SAFETY_MOUNT[0]+r*math.cos(a)
        y=SAFETY_MOUNT[1]+r*math.sin(a)
        distances.append(math.hypot(x,y));bearings.append(math.atan2(y,x))
    return distances,bearings
