"""Pioneer R2025a sonar hits expressed as body-frame polar observations.

Mounts and linear lookup calibration come from the official Pioneer3dx and
Pioneer3DistanceSensor PROTOs. These observations supplement local avoidance;
they are not passed to the planar lidar SLAM/measurement model.
"""
import math

MOUNTS=((.061,.1402,90),(.1103,.1223,50),(.1455,.0801,30),(.1642,.0285,10),
        (.1642,-.0264,-10),(.1455,-.078,-30),(.1103,-.1201,-50),(.061,-.1381,-90),
        (-.1549,-.1373,-90),(-.2041,-.1194,-130),(-.2392,-.0774,-150),
        (-.2578,-.0259,-170),(-.2578,.0289,170),(-.2392,.0804,150),
        (-.2041,.1224,130),(-.1549,.1403,90))


def sonar_observations(values):
    ranges=[];angles=[]
    if len(values)!=16:return ranges,angles
    for value,(x,y,yaw) in zip(values,MOUNTS):
        if value is None or not math.isfinite(value) or value<=0:continue
        # A noisy response above the near endpoint means a near hit, never
        # absence of an obstacle. Zero is the sensor's no-return response.
        distance=5.*(1.-min(value,1024.)/1024.)
        if distance>1.5:continue
        angle=math.radians(yaw)
        px=x+distance*math.cos(angle);py=y+distance*math.sin(angle)
        ranges.append(math.hypot(px,py));angles.append(math.atan2(py,px))
    return ranges,angles
