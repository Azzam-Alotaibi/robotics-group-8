"""Short, sensor-checked clearance recovery when a planned turn cannot fit."""
import math
from integration.motion_guard import clearance,guard_motion


class ClearanceRecovery:
    def __init__(self):
        self.blocked_since=None
        self.active_until=-math.inf
        self.command=(0.,0.)
        self.events=0
        self.last_attempt=-math.inf
        self.wait_until=-math.inf
        self.wait_next=-math.inf
        self.wait_cycles=0
        self.wait_retreat_events=0

    def cancel(self):
        self.active_until=-math.inf
        self.blocked_since=None
        self.wait_until=-math.inf
        self.wait_next=-math.inf
        self.wait_cycles=0

    def update(self,ranges,angles,linear,angular,now,ready,measured_v,measured_w,
               reverse_on_recent_trail=False,force_recovery=False,
               allow_wait_retreat=False,clearance_fn=clearance):
        def guard(v,w):
            return guard_motion(ranges,angles,v,w,ready,measured_v,measured_w,
                                clearance_fn=clearance_fn)
        guarded=guard(linear,angular)
        if linear==angular==0:
            if allow_wait_retreat and reverse_on_recent_trail and ready:
                if now>=self.wait_until and now>=self.wait_next and self.wait_cycles<3:
                    self.wait_cycles+=1
                    self.wait_retreat_events+=1
                    self.wait_until=now+1.25
                    self.wait_next=now+5.
                if now<self.wait_until:
                    v,w,state=guard(-.08,0.)
                    if state not in ('path_blocked','scan_not_ready'):
                        return v,w,'waiting_trail_retreat'
                return guarded
            self.cancel()
            return guarded
        self.wait_until=-math.inf
        self.wait_next=-math.inf
        self.wait_cycles=0
        if now<self.active_until:
            v,w,state=guard(*self.command)
            if state not in ('path_blocked','scan_not_ready'):
                return v,w,'clearance_recovery'
            self.active_until=-math.inf
        if guarded[2]!='path_blocked' and not force_recovery:
            self.blocked_since=None
            return guarded
        if self.blocked_since is None:
            self.blocked_since=now-1. if force_recovery else now
        if now-self.blocked_since<1.:
            return guarded
        if now-self.last_attempt<.25:
            return guarded
        self.last_attempt=now
        points=[(r*math.cos(a),r*math.sin(a)) for r,a in zip(ranges,angles)
                if r is not None and math.isfinite(r) and 0<r<1.5]
        if not points:return guarded
        initial=min(clearance_fn(x,y) for x,y in points)
        best=(.005,None)
        velocities=(.12,0.,-.12) if reverse_on_recent_trail else (.12,0.)
        for v in velocities:
            for w in (-.4,-.2,0.,.2,.4):
                if v==w==0:continue
                a,b,state=guard(v,w)
                if state in ('path_blocked','scan_not_ready') or (a,b)!=(v,w):continue
                minimum=math.inf
                for step in range(1,17):
                    duration=step*.25
                    yaw=w*duration
                    x=v*duration if w==0 else v*math.sin(yaw)/w
                    y=0. if w==0 else v*(1-math.cos(yaw))/w
                    c,s=math.cos(yaw),math.sin(yaw)
                    future=min(clearance_fn(c*(px-x)+s*(py-y),-s*(px-x)+c*(py-y)) for px,py in points)
                    minimum=min(minimum,future)
                    if minimum<min(initial,0)-.002:break
                if minimum<min(initial,0)-.002:continue
                score=future-initial-.001*abs(w)-(.002 if v<0 else 0)
                if score>best[0]:best=(score,(v,w))
        if best[1] is None and force_recovery:
            # A parallel wall can keep minimum clearance unchanged while a
            # short forward move reaches a place where the body can rotate.
            # The braking guard still checks each following simulation step.
            for v in velocities:
                if not v:continue
                a,b,state=guard(v,0.)
                future=min(clearance_fn(px-v*1.5,py) for px,py in points)
                if state not in ('path_blocked','scan_not_ready') and a==v and b==0 and future>=initial-.002:
                    best=(0.,(v,0.));break
        if best[1] is None:return guarded
        self.command=best[1]
        self.active_until=now+.8
        self.blocked_since=None
        self.events+=1
        return *self.command,'clearance_recovery'
