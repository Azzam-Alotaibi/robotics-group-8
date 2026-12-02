"""Bounded SE(2) search using the drive guard's padded Pioneer body."""
import heapq
import math
import numpy as np
from integration.motion_guard import guard_motion
from slam.geometry import between, compose
from integration.robot_geometry import PIONEER_DISCS,pioneer_clearance,pioneer_distances


def blocked_clearances(grid,center,yaw):
    """Signed distances from the padded body to complete blocked cell areas."""
    result={}
    c,s=math.cos(yaw),math.sin(yaw)
    for bx,by,radius in PIONEER_DISCS:
        xy=np.asarray(center)+np.array([c*bx-s*by,s*bx+c*by])
        low=np.floor((xy-radius-grid.origin)/grid.resolution).astype(int)
        high=np.floor((xy+radius-grid.origin)/grid.resolution).astype(int)
        if np.any(low<0) or high[0]>=grid.width or high[1]>=grid.height:return None
        yy,xx=np.where(~grid.free[low[1]:high[1]+1,low[0]:high[0]+1])
        if not len(xx):continue
        dx=np.abs(grid.origin[0]+(xx+low[0]+.5)*grid.resolution-xy[0])
        dy=np.abs(grid.origin[1]+(yy+low[1]+.5)*grid.resolution-xy[1])
        distance=np.hypot(np.maximum(0,dx-grid.resolution/2),
                          np.maximum(0,dy-grid.resolution/2))-radius
        for x,y,d in zip(xx+low[0],yy+low[1],distance):
            if d<=0:
                cell=(int(x),int(y));result[cell]=min(float(d),result.get(cell,math.inf))
    return result


def map_escape_limits(grid,center,yaw):
    cell=np.floor((np.asarray(center)-grid.origin)/grid.resolution).astype(int)
    if not (0<=cell[0]<grid.width and 0<=cell[1]<grid.height and grid.free[cell[1],cell[0]]):return {}
    return {cell:d for cell,d in (blocked_clearances(grid,center,yaw) or {}).items()
            if grid.occupied[cell[1],cell[0]]}


def known_footprint(grid,center,yaw,escape_limits=None):
    """Reject new overlaps; an existing occupied margin may only be exited.

    Unknown cells never receive an escape exemption. The frozen map is unchanged.
    """
    blocked=blocked_clearances(grid,center,yaw)
    if blocked is None:return False
    limits=escape_limits or {}
    return all(grid.occupied[y,x] and (x,y) in limits and depth>=limits[x,y]-1e-9
               for (x,y),depth in blocked.items())


def compact_route(trail,pose,increment):
    """Store the signed planned extent of each compressed in-place turn."""
    c0,s0=math.cos(pose[2]),math.sin(pose[2])
    route=[];kinds=[];previous=(0.,0.,0);turn_extent=0.
    for xx,yy,hh,velocity in trail:
        kind=('turn' if math.dist((xx,yy),previous[:2])<1e-8 else
              'reverse' if velocity<0 else 'arc' if hh!=previous[2] else 'forward')
        point=(pose[0]+c0*xx-s0*yy,pose[1]+s0*xx+c0*yy,pose[2]+hh*increment,velocity,kind)
        turn_step=math.atan2(math.sin((hh-previous[2])*increment),
                             math.cos((hh-previous[2])*increment)) if kind=='turn' else 0.
        previous=(xx,yy,hh)
        if (route and kind==kinds[-1]=='turn' and math.dist(route[-1][:2],point[:2])<1e-8
                and turn_extent*turn_step>0):
            turn_extent+=turn_step
            route[-1]=(*point,turn_extent)
        elif route and kind==kinds[-1]=='forward' and abs(math.atan2(math.sin(route[-1][2]-point[2]),
                                           math.cos(route[-1][2]-point[2])))<1e-6:
            route[-1]=point
            turn_extent=0.
        else:
            route.append((*point,turn_step) if kind=='turn' else point)
            kinds.append(kind)
            turn_extent=turn_step
    return route


def known_command(grid,pose,v,w,anchor,limits):
    """Match the follower's ten full-body map samples for a candidate command."""
    x,y,yaw=pose
    for _ in range(10):
        x+=v*math.cos(yaw+w*.025)*.05
        y+=v*math.sin(yaw+w*.025)*.05;yaw+=w*.05
        limits_here=limits if math.dist((x,y),anchor[:2])<=.6 else None
        if not known_footprint(grid,(x,y),yaw,limits_here):return False
    return True


def escape_command(grid,pose,v,w):
    """A command that only backs the body out of cells it already overlaps.

    known_command gives no way out once the body overlaps an unknown or
    uncertain cell, so every command fails and the robot sits still. Here any
    cell the body overlaps now may be left or kept at the same depth, but not
    entered further, and no new cell may be touched. Search planning still
    uses the stricter known_footprint."""
    start=blocked_clearances(grid,pose[:2],pose[2])
    if not start:return False
    x,y,yaw=pose
    for _ in range(10):
        x+=v*math.cos(yaw+w*.025)*.05
        y+=v*math.sin(yaw+w*.025)*.05;yaw+=w*.05
        blocked=blocked_clearances(grid,(x,y),yaw)
        if blocked is None or math.dist((x,y),pose[:2])>.6:return False
        if any(cell not in start or depth<start[cell]-1e-9 for cell,depth in blocked.items()):
            return False
    return True


def escape_move(grid,pose,v,w,limits,turn=.3):
    """The wanted command if it backs out of an existing overlap, otherwise
    the gentlest move that does.

    Only for an overlap the occupied-cell escape limits do not cover; with no
    overlap, or one they already handle, this stays (0, 0) as before."""
    start=blocked_clearances(grid,pose[:2],pose[2])
    if not (v or w) or not start or all(cell in limits for cell in start):return 0.,0.
    turn=abs(w) or turn
    side=1. if w>=0 else -1.
    for command in ((v,w),(0.,side*turn),(0.,-side*turn),(-.05,0.),(.05,0.)):
        if (command[0] or command[1]) and escape_command(grid,pose,*command):
            return command
    return 0.,0.


def passage_command(grid, pose, ranges, angles, target, speed, return_path=False, angular_speed=.5,
                    allow_reverse=False,search_budget=12000):
    points=np.array([(r*math.cos(a),r*math.sin(a)) for r,a in zip(ranges,angles)
                     if r is not None and math.isfinite(r) and 0<r<4.096])
    if not len(points):return None
    def body_distances(x,y):
        return pioneer_distances(x,y)
    # Match the guard's non-worsening escape rule for an existing noisy
    # boundary return; no new point may enter the body envelope.
    initial=body_distances(points[:,0],points[:,1])
    limits=np.where(initial<=0,initial-.002,0.)
    c0,s0=math.cos(pose[2]),math.sin(pose[2])
    goal=(c0*(target[0]-pose[0])+s0*(target[1]-pose[1]),
          -s0*(target[0]-pose[0])+c0*(target[1]-pose[1]))
    # Use obstacle-aware distances to find doors before exhausting the pose
    # lattice against a wall. This is guidance only: every motion still needs
    # the complete body and live-scan collision checks below.
    goal_cell=tuple(np.floor((np.asarray(target)-grid.origin)/grid.resolution).astype(int))
    distances={goal_cell:0.}
    frontier=[(0.,goal_cell)]
    while frontier:
        distance,cell=heapq.heappop(frontier)
        if distance>distances[cell]:continue
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
            neighbor=(cell[0]+dx,cell[1]+dy)
            xx,yy=neighbor
            if not (0<=xx<grid.width and 0<=yy<grid.height and grid.free[yy,xx]):continue
            center=grid.origin+(np.asarray(neighbor)+.5)*grid.resolution
            if np.linalg.norm(center-np.asarray(pose[:2]))>3.4:continue
            updated=distance+grid.resolution
            if updated<distances.get(neighbor,math.inf):
                distances[neighbor]=updated;heapq.heappush(frontier,(updated,neighbor))
    def estimate(x,y):
        center=np.array([pose[0]+c0*x-s0*y,pose[1]+s0*x+c0*y])
        cell=tuple(np.floor((center-grid.origin)/grid.resolution).astype(int))
        return distances.get(cell,math.hypot(goal[0]-x,goal[1]-y)+6.)
    bins=32;increment=2*math.pi/bins
    # Leave room for the follower's 45 mm waypoint tolerance inside the
    # mission's arrival radius, including maps finer than 20 cm.
    goal_tolerance=.06
    map_limits=map_escape_limits(grid,pose[:2],pose[2])
    def valid(x,y,heading):
        if math.hypot(x,y)>3.:return False
        yaw=heading*increment;c,s=math.cos(yaw),math.sin(yaw)
        dx,dy=points[:,0]-x,points[:,1]-y
        distance=body_distances(c*dx+s*dy,-s*dx+c*dy)
        if np.any(distance<limits-1e-9):return False
        center=np.array([pose[0]+c0*x-s0*y,pose[1]+s0*x+c0*y])
        # Outside the existing 0.6 m escape region, require strict free space.
        # A single query is equivalent to strict AND escaped checks there.
        limits_here=map_limits if math.hypot(x,y)<=.6 else None
        return known_footprint(grid,center,pose[2]+yaw,limits_here)
    def key(x,y,h):return round(x/.05),round(y/.05),h
    start=(0.,0.,0)
    if not valid(*start):return None
    queue=[(estimate(0.,0.),0.,0,start,None,[])]
    costs={key(*start):0.};counter=0
    for _ in range(search_budget):
        if not queue:break
        _,cost,_,state,first,trail=heapq.heappop(queue)
        x,y,h=state
        if cost>costs.get(key(*state),math.inf)+1e-9:continue
        if math.hypot(goal[0]-x,goal[1]-y)<goal_tolerance:
            if first is None:return None
            if return_path:
                return compact_route(trail,pose,increment)
            checked=guard_motion(ranges,angles,*first,clearance_fn=pioneer_clearance)
            return first if checked[:2]==first else None
        yaw=h*increment
        candidates=[((x+.08*math.cos(yaw),y+.08*math.sin(yaw),h),.08,(min(speed,.16),0.)),
                    ((x,y,(h+1)%bins),.08,(0.,min(.5,angular_speed))),
                    ((x,y,(h-1)%bins),.08,(0.,-min(.5,angular_speed)))]
        for direction in (-1,1):
            middle=yaw+direction*increment/2
            candidates.append(((x+.08*math.cos(middle),y+.08*math.sin(middle),
                                (h+direction)%bins),.1,(min(speed,.12),direction*.3)))
        if allow_reverse and h==0 and abs(y)<1e-8 and -.12<x<=1e-8:
            candidates.append(((x-.08,y,h),.16,(-min(speed,.08),0.)))
        for dest,step,command in candidates:
            new=cost+step;k=key(*dest)
            if new>=costs.get(k,math.inf) or not valid(*dest):continue
            if first is None:
                if guard_motion(ranges,angles,*command,clearance_fn=pioneer_clearance)[:2]!=command:continue
                # The follower samples the complete next command, not just
                # this lattice edge's midpoint and endpoint. Reject an initial
                # action it would immediately refuse, and search alternatives.
                if not known_command(grid,pose,*command,pose,map_limits):continue
            if dest[2]==h:
                if not valid((x+dest[0])/2,(y+dest[1])/2,h):continue
            elif not valid((x+dest[0])/2,(y+dest[1])/2,h+math.copysign(.5,command[1])):continue
            costs[k]=new;counter+=1
            heuristic=estimate(dest[0],dest[1])
            heapq.heappush(queue,(new+1.15*heuristic,new,counter,dest,first or command,
                                  trail+[(*dest,command[0])]))
    return None


class FootprintPassage:
    """Follow a validated pose route without alternating between new searches."""
    def __init__(self):
        self.path=[]
        self.target=None
        self.anchor_pose=None
        self.anchor_odometry=None
        self.tracking_pose=None
        self.current_pose=None
        self.escape_origin=None
        self.map_limits={}
        self.turn_direction=None

    def reset(self):
        self.path=[]
        self.target=None
        self.anchor_pose=None
        self.anchor_odometry=None
        self.tracking_pose=None
        self.current_pose=None
        self.escape_origin=None
        self.map_limits={}
        self.turn_direction=None

    def clearance_turn(self,grid,pose,ranges,angles,angular_speed):
        """Make a bounded observed improvement when no complete pose route exists."""
        if self.escape_origin is None:self.escape_origin=tuple(pose)
        extent=abs(math.atan2(math.sin(pose[2]-self.escape_origin[2]),
                              math.cos(pose[2]-self.escape_origin[2])))
        if extent>.6:return None
        points=np.array([(r*math.cos(a),r*math.sin(a)) for r,a in zip(ranges,angles)
                         if r is not None and math.isfinite(r) and 0<r<2.5])
        if not len(points):return None
        initial=float(pioneer_distances(points[:,0],points[:,1]).min())
        choices=[]
        for direction in (-1,1):
            w=direction*min(.3,angular_speed)
            if guard_motion(ranges,angles,0.,w,clearance_fn=pioneer_clearance)[:2]!=(0.,w):continue
            limits=map_escape_limits(grid,self.escape_origin[:2],self.escape_origin[2])
            if not all(known_footprint(grid,pose[:2],pose[2]+w*t,limits) for t in (.1,.2,.3,.4,.5)):continue
            a=w*.5;c,s=math.cos(a),math.sin(a)
            improved=float(pioneer_distances(c*points[:,0]+s*points[:,1],
                                              -s*points[:,0]+c*points[:,1]).min())-initial
            if improved>.001:choices.append((improved,w))
        return (0.,max(choices)[1]) if choices else None

    def safe_command(self,grid,pose,ranges,angles,v,w):
        """Use the unchanged live guard and ten full-body map samples."""
        if guard_motion(ranges,angles,v,w,clearance_fn=pioneer_clearance)[:2]!=(v,w):
            return False
        anchor=self.anchor_pose if self.anchor_pose is not None else (self.escape_origin if self.escape_origin is not None else pose)
        poses=[pose]
        # Encoder tracking keeps a short route smooth, but must not replace
        # the latest corrected map pose in the independent safety decision.
        # Both hypotheses must accept the same commanded body trajectory.
        if self.current_pose is not None:poses.append(self.current_pose)
        return all(known_command(grid,origin,v,w,anchor,self.map_limits) for origin in poses)

    def update(self,grid,pose,ranges,angles,target,speed,angular_speed=.5,odometry=None,
               allow_reverse=False,allow_clearance_turn=True,allow_planned_turn=False):
        self.current_pose=tuple(map(float,pose))
        if not self.path:
            self.turn_direction=None
            self.map_limits=map_escape_limits(grid,pose[:2],pose[2])
            self.target=tuple(target)
            self.path=passage_command(grid,pose,ranges,angles,target,speed,True,angular_speed,
                                      allow_reverse) or []
            if not self.path:
                return self.clearance_turn(grid,pose,ranges,angles,angular_speed) if allow_clearance_turn else None
            self.escape_origin=None
            self.anchor_pose=np.asarray(pose).copy()
            self.anchor_odometry=None if odometry is None else np.asarray(odometry).copy()
        if self.anchor_odometry is not None and odometry is not None:
            # A histogram correction changes the map estimate in cell-sized
            # steps. Short body manoeuvres follow continuous wheel motion
            # relative to their measured map anchor, never simulator truth.
            tracked=compose(self.anchor_pose,between(self.anchor_odometry,odometry))
            self.tracking_pose=tuple(map(float,tracked))
            difference=abs(math.atan2(math.sin(tracked[2]-pose[2]),math.cos(tracked[2]-pose[2])))
            if math.dist(tracked[:2],pose[:2])>.5 or difference>.5:
                self.path=[];return None
            pose=tracked
        self.tracking_pose=tuple(map(float,pose))
        while self.path:
            point=self.path[0];distance=math.dist(point[:2],pose[:2])
            reversing=len(point)>3 and point[3]<0
            curved=len(point)>4 and point[4]=='arc'
            tolerance=.015 if curved else .045
            if reversing and not allow_reverse:
                self.path=[];return None
            angle=((math.atan2(point[1]-pose[1],point[0]-pose[0])+(math.pi if reversing else 0.))
                   if distance>tolerance else point[2])-pose[2]
            angle=math.atan2(math.sin(angle),math.cos(angle))
            if distance<=tolerance and abs(angle)<.06:
                self.path.pop(0)
                self.turn_direction=None
                continue
            turning=distance<=tolerance and len(point)>5 and point[4]=='turn'
            if not turning:self.turn_direction=None
            if turning and self.turn_direction is not None and angle*self.turn_direction<0:
                angle+=self.turn_direction*2*math.pi
            v=min(speed,.16,.8*distance) if distance>tolerance and abs(angle)<.15 else 0.
            if curved and distance>tolerance and abs(angle)<.15:
                v=min(speed,.12,max(.05,1.5*distance))
            if reversing:v=-min(v,.08)
            limit=min(.5,angular_speed)
            w=max(-limit,min(limit,angle*1.5))
            if curved and v>0:
                w=max(-limit,min(limit,2*v*math.sin(angle)/distance))
            if not self.safe_command(grid,pose,ranges,angles,v,w):
                # A merged >pi turn can make shortest-angle tracking choose
                # the opposite direction to the validated lattice route.
                # Retain existing safe shortcuts; use the planned direction
                # only after refusal, with exactly the same live/map checks.
                if (allow_planned_turn and turning and self.turn_direction is None and abs(point[5])>math.pi
                        and angle*point[5]<0):
                    alternate=math.copysign(limit,point[5])
                    if self.safe_command(grid,pose,ranges,angles,0.,alternate):
                        self.turn_direction=math.copysign(1.,point[5])
                        return 0.,alternate
                self.path=[]
                self.turn_direction=None
                return None
            return v,w
        return None
