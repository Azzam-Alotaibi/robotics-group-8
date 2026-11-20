"""Known-map inspection with A*, live-obstacle replanning and paired sampling.

Only the learned occupancy map, estimated pose, observed lidar and measured
temperature enter this module. No world layout or hotspot truth is read.
"""
import heapq
import math
from collections import deque

import numpy as np
from scipy.ndimage import distance_transform_edt


class InspectionMission:
    def __init__(self, grid, start_pose, strategy='uniform', spacing_m=.8,
                 radius_m=.32, threshold_c=25.0, repeats=3,
                 sample_period_s=.25, timeout_s=1800.0,
                 linear_speed_m_s=.12, angular_speed_rad_s=.5,
                 allow_start_margin=False, settle_s=.6, dynamic_wait_s=60.,
                 max_dynamic_backoffs=3):
        if strategy not in ('uniform', 'adaptive'):
            raise ValueError('Unknown sampling strategy')
        if spacing_m <= 0 or radius_m <= 0 or repeats < 1 or timeout_s <= 0:
            raise ValueError('Invalid inspection parameters')
        self.grid = grid
        if not 0 < linear_speed_m_s <= .4 or not 0 < angular_speed_rad_s <= .8:
            raise ValueError('Inspection speed exceeds supported limits')
        self.linear_speed = linear_speed_m_s
        self.angular_speed = angular_speed_rad_s
        if not math.isfinite(settle_s) or settle_s<0:
            raise ValueError('Sample settling time must be finite and nonnegative')
        self.settle_s=settle_s
        if not math.isfinite(dynamic_wait_s) or dynamic_wait_s<=0:
            raise ValueError('Dynamic obstacle waiting time must be positive and finite')
        self.dynamic_wait=dynamic_wait_s
        self.target_deferrals=0
        if not isinstance(max_dynamic_backoffs,int) or max_dynamic_backoffs<0:
            raise ValueError('Dynamic backoff budget must be a nonnegative integer')
        self.max_backoffs=max_dynamic_backoffs
        self.backoffs=0
        self.backoffs_since_sample=0
        self.holding_cell=None
        self.holding_started=None
        self.holding_budget=15.
        self.shelter_backoffs=0
        self.lateral_backoffs=0
        self.hold_until=None
        self.holding_clear_since=None
        self.arrived_since=None
        self.strategy = strategy
        self.threshold = threshold_c
        self.repeats = repeats
        self.period = sample_period_s
        self.timeout = timeout_s
        self.radius = radius_m
        self.dynamic_hits = {}
        self.free = self._inflate(~grid.free)
        self.clearance_map=distance_transform_edt(np.pad(grid.free,1,constant_values=False))[1:-1,1:-1]*grid.resolution
        self.home = self.cell(start_pose[:2])
        escape=self.escape_path(self.home,set()) if allow_start_margin else []
        marginal=bool(escape)
        if not self.is_free(self.home) and not marginal:
            raise ValueError('Inspection start is not clear of occupied/unknown space')
        anchor=self.home if self.is_free(self.home) else escape[-1]
        reachable = {anchor}
        queue = deque([anchor])
        while queue:
            for cell, _ in self.neighbours(queue.popleft(), set()):
                if cell not in reachable:
                    reachable.add(cell)
                    queue.append(cell)
        stride = max(1, math.ceil(spacing_m / grid.resolution))
        candidates = sorted((p for p in reachable if p[0] % stride == 0 and p[1] % stride == 0),
                            key=lambda p: (p[1], p[0] if (p[1] // stride) % 2 == 0 else -p[0]))
        self.candidates = tuple(candidates or [anchor])
        self.remaining = list(self.candidates)
        self.samples = []
        self.hotspots = []
        self.state = 'inspecting'
        self.target = None
        self.path = []
        self.path_anchor = None
        self.dynamic = {}
        self.blocked_since = None
        self.readings = []
        self.reading_positions = []
        self.last_sample_time = -math.inf
        self.last_plan = -math.inf
        self.started = None
        self.last_pose = None
        self.distance = 0.0
        self.reason = None
        self.progress_time = None
        self.best_distance = math.inf
        self.arrival_radius = max(.12, grid.resolution * .8)

    def _inflate(self, blocked):
        radius = math.ceil(self.radius / self.grid.resolution)
        h, w = blocked.shape
        padded = np.pad(blocked, radius, constant_values=True)
        inflated = np.zeros_like(blocked)
        # Cell diagonal allowance makes cell-centre paths conservative.
        limit = self.radius / self.grid.resolution + math.sqrt(2) / 2
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if math.hypot(dx,dy) <= limit:
                    inflated |= padded[radius+dy:radius+dy+h,radius+dx:radius+dx+w]
        return ~inflated

    def cell(self, xy):
        return tuple(map(int, np.floor((np.asarray(xy)-self.grid.origin)/self.grid.resolution)))

    def xy(self, cell):
        return self.grid.origin + (np.asarray(cell)+.5)*self.grid.resolution

    def is_free(self, cell, dynamic=frozenset()):
        x,y = cell
        return 0 <= y < self.free.shape[0] and 0 <= x < self.free.shape[1] and self.free[y,x] and cell not in dynamic

    def neighbours(self, cell, dynamic):
        x,y = cell
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            dest = x+dx,y+dy
            if not self.is_free(dest,dynamic):
                continue
            if dx and dy and (not self.is_free((x+dx,y),dynamic) or not self.is_free((x,y+dy),dynamic)):
                continue
            yield dest, math.hypot(dx,dy)

    def escape_path(self,start,dynamic):
        """Exit a known-free inflation margin within 0.6 m, without relocation.

        Each actual prefix step is cardinal and known free. An initial static
        margin cannot get worse; an already statically clear start may use any
        inflated-free passage. The driving guard remains active.
        No unknown cells or synthetic free cells are introduced.
        """
        x,y=start
        if not (0<=y<self.grid.height and 0<=x<self.grid.width and self.grid.free[y,x]):
            return []
        if self.is_free(start,dynamic):return [start]
        # At a doorway both inflation margins can cover the current cell.
        # Requiring the first step to leave either entire margin deadlocks
        # an otherwise clear exit. Move away from measured hits, without
        # worsening an existing static margin or entering a new one.
        live_margin=start in dynamic
        static_margin=not self.is_free(start)
        if live_margin and not self.dynamic_hits:return []
        distance=lambda cell:min((math.dist(cell,p) for p in self.dynamic_hits),default=math.inf)
        queue=deque([[start]]);seen={start}
        while queue:
            path=queue.popleft();x,y=path[-1]
            if (len(path)-1)*self.grid.resolution>=.8-1e-9:continue
            for dest in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                xx,yy=dest
                if dest in seen or not (0<=yy<self.grid.height and 0<=xx<self.grid.width):continue
                if dest in dynamic and not live_margin:continue
                if dest in self.dynamic_hits:continue
                if not self.grid.free[yy,xx] or math.dist(dest,start)*self.grid.resolution>.6+1e-9:continue
                if static_margin:
                    if self.clearance_map[yy,xx]+1e-9<self.clearance_map[y,x]:continue
                elif not self.is_free(dest):
                    continue
                if live_margin and distance(dest)+1e-9<distance((x,y)):continue
                candidate=path+[dest]
                if self.is_free(dest,dynamic):return candidate
                seen.add(dest);queue.append(candidate)
        return []

    def plan(self, start, goal, dynamic):
        sx,sy = start
        start_known_free = (0 <= sy < self.grid.height and 0 <= sx < self.grid.width
                            and self.grid.free[sy,sx])
        if not start_known_free or not self.is_free(goal,dynamic):
            return []
        # A quantised pose can land in the inflation margin beside a clear route.
        # Keep the real start and execute a bounded, nondecreasing-clearance
        # prefix through known-free cells before joining the inflated-free A*.
        # The live braking guard checks the actual movement throughout.
        escape=self.escape_path(start,dynamic)
        if not escape:return []
        start=escape[-1]
        queue = [(0.0,start)]
        costs, previous = {start:0.0}, {}
        while queue:
            _, current = heapq.heappop(queue)
            if current == goal:
                path = [current]
                while current != start:
                    current = previous[current]
                    path.append(current)
                return escape[:-1]+path[::-1]
            for dest, step in self.neighbours(current,dynamic):
                new = costs[current]+step
                if new < costs.get(dest,math.inf):
                    costs[dest],previous[dest] = new,current
                    heapq.heappush(queue,(new+math.dist(dest,goal),dest))
        return []

    def observe_obstacles(self, pose, ranges, angles, now):
        self.dynamic = {p:t for p,t in self.dynamic.items() if t > now}
        self.dynamic_hits = {p:t for p,t in self.dynamic_hits.items() if t > now}
        c,s = math.cos(pose[2]),math.sin(pose[2])
        cells = math.ceil(self.radius/self.grid.resolution)
        for r,a in zip(ranges,angles):
            if r is None or not math.isfinite(r) or not .06 < r < 4.096:
                continue
            bx,by = r*math.cos(a),r*math.sin(a)
            hit = self.cell((pose[0]+c*bx-s*by,pose[1]+s*bx+c*by))
            # Static wall hits are already inflated in the learned map. Do not
            # turn uncertain boundary returns into permanent occupied cells.
            if not self.is_free(hit):
                continue
            self.dynamic_hits[hit]=now+1.5
            for dy in range(-cells,cells+1):
                for dx in range(-cells,cells+1):
                    if math.hypot(dx,dy)*self.grid.resolution <= self.radius+self.grid.resolution/2:
                        self.dynamic[(hit[0]+dx,hit[1]+dy)] = now+1.5

    def choose_target(self, pose, candidates=None):
        candidates=self.remaining if candidates is None else candidates
        if self.strategy == 'uniform' or not self.samples:
            return candidates[0]
        # Same candidates and stopping rule as uniform; warm measured areas
        # only change the order, so policies remain directly comparable.
        def score(cell):
            point = self.xy(cell)
            warmth = max((max(0,s['mean_c']-20.0)/(1+math.dist(point,s['position_m'])**2)
                          for s in self.samples),default=0)
            return math.dist(point,pose[:2])/(1+warmth)
        return min(candidates,key=score)

    def waypoint(self, path, pose, dynamic):
        """Look ahead on a clear segment to avoid braking at every grid cell."""
        point = self.xy(path[0])
        for cell in path[1:]:
            candidate = self.xy(cell)
            distance = math.dist(candidate,pose[:2])
            if distance > .8:
                break
            points = np.linspace(pose[:2],candidate,max(2,math.ceil(distance/(self.grid.resolution/4))))
            cells = [self.cell(p) for p in points]
            if not all(self.is_free(c,dynamic) for c in cells[1:]):
                break
            point = candidate
        return point

    def lateral_refuge(self, start, dest):
        """Require side clearance relative to the nearest observed live hit."""
        if not self.dynamic_hits:return False
        hit=min(self.dynamic_hits,key=lambda cell:math.dist(start,cell))
        bx,by=hit[0]-start[0],hit[1]-start[1]
        length=math.hypot(bx,by)
        if length==0:return False
        dx,dy=dest[0]-start[0],dest[1]-start[1]
        lateral=abs(bx*dy-by*dx)/length*self.grid.resolution
        return lateral>=.8 and self.is_free(dest)

    def holding_path(self, start, dynamic):
        """Find a nearby clear waiting place farther from observed obstacles.

        This uses only the learned map and live returns. It does not assume
        another actor's position, route, or yielding rule. All movement uses
        ordinary known-free A* and the independent driving guard.
        """
        if not dynamic:return []
        separation=lambda cell:min(math.dist(cell,p) for p in dynamic)*self.grid.resolution
        initial=separation(start)
        # A side refuge must be entered before the obstacle's inflated hits
        # close its doorway. Ordinary longitudinal retreats remain local.
        # Prefer a mapped passing bay or open room over backing repeatedly
        # along the same narrow corridor. No actor route or truth is used.
        initial_static=self.clearance_map[start[1],start[0]]
        pocket_radius=math.ceil(2./self.grid.resolution)
        pockets=[]
        for dy in range(-pocket_radius,pocket_radius+1):
            for dx in range(-pocket_radius,pocket_radius+1):
                cell=(start[0]+dx,start[1]+dy)
                distance=math.hypot(dx,dy)*self.grid.resolution
                if not .4<=distance<=2.+1e-9 or not self.is_free(cell,dynamic):continue
                static_gain=self.clearance_map[cell[1],cell[0]]-initial_static
                live_gain=separation(cell)-initial
                lateral=self.lateral_refuge(start,cell)
                if (lateral or (initial<=.35 and static_gain>=.25)) and live_gain>=.35:
                    # A safe side room need not be wider than the doorway
                    # where we stopped. Moving sideways lets a following
                    # obstacle pass instead of repeatedly retreating ahead.
                    pockets.append((.1*distance-2*static_gain-.5*live_gain-int(lateral),cell))
        for _,cell in sorted(pockets):
            path=self.plan(start,cell,dynamic)
            length=sum(math.dist(a,b)*self.grid.resolution for a,b in zip(path,path[1:]))
            if path and length<=3.2:return path
        if initial>.35:return []
        radius=math.ceil(.8/self.grid.resolution)
        choices=[]
        for dy in range(-radius,radius+1):
            for dx in range(-radius,radius+1):
                cell=(start[0]+dx,start[1]+dy)
                distance=math.hypot(dx,dy)*self.grid.resolution
                if not .4<=distance<=.8+1e-9 or not self.is_free(cell,dynamic):continue
                gain=separation(cell)-initial
                if gain>=.35:choices.append((distance-.5*gain,cell))
        for _,cell in sorted(choices):
            path=self.plan(start,cell,dynamic)
            if path and (len(path)-1)*self.grid.resolution<=1.2:return path
        return []

    def advance_path(self,path,pose):
        """Project a corrected pose onto its route without chasing past cells."""
        current=self.cell(pose[:2])
        if current in path:
            del path[:path.index(current)]
            self.path_anchor=current
        while len(path)>1 and (path[0]==current or
                math.dist(pose[:2],self.xy(path[0]))<self.arrival_radius):
            path.pop(0)

    def drive_path(self,path,pose):
        self.advance_path(path,pose)
        point=self.waypoint(path,pose,set(self.dynamic))
        error=math.atan2(point[1]-pose[1],point[0]-pose[0])-pose[2]
        error=math.atan2(math.sin(error),math.cos(error))
        return (min(self.linear_speed,math.dist(pose[:2],point)*.8) if abs(error)<.25 else 0.,
                max(-self.angular_speed,min(self.angular_speed,error*1.5)))

    def update(self, pose, ranges, angles, temperature, now):
        if self.started is None:
            self.started = now
        if self.last_pose is not None:
            self.distance += math.dist(self.last_pose[:2],pose[:2])
        self.last_pose = tuple(pose)
        if self.state in ('complete','incomplete','cancelled'):
            return 0.0,0.0
        if now-self.started > self.timeout:
            self.state,self.reason = 'incomplete','mission_timeout'
            return 0.0,0.0
        self.observe_obstacles(pose,ranges,angles,now)
        if self.holding_cell is not None:
            if math.dist(pose[:2],self.xy(self.holding_cell))<self.arrival_radius:
                if self.hold_until is None:self.hold_until=now+3.
                if now<self.hold_until:return 0.,0.
                route=self.plan(self.cell(pose[:2]),self.target,set(self.dynamic))
                if not route:
                    self.holding_clear_since=None
                elif self.holding_clear_since is None:
                    self.holding_clear_since=now
                if self.holding_clear_since is None or now-self.holding_clear_since<2.:
                    if now-self.hold_until>self.dynamic_wait:
                        self.state,self.reason='incomplete','holding_route_timeout'
                    return 0.,0.
                self.holding_cell,self.hold_until=None,None
                self.holding_clear_since=None
                self.blocked_since=None
                self.progress_time,self.best_distance=now,math.inf
            else:
                path=self.plan(self.cell(pose[:2]),self.holding_cell,set(self.dynamic))
                if path and now-self.holding_started<self.holding_budget:return self.drive_path(path,pose)
                self.holding_cell=None
        if self.target is None:
            if self.remaining:
                self.target = self.choose_target(pose)
            else:
                self.state,self.target = 'returning',self.home
            self.path,self.readings,self.reading_positions = [],[],[]
            self.arrived_since=None
            self.progress_time,self.best_distance = now,math.inf
        point = self.xy(self.target)
        target_distance = math.dist(pose[:2],point)
        if target_distance < self.arrival_radius:
            if self.state == 'returning':
                self.state = 'complete'
                return 0.0,0.0
            if self.arrived_since is None:
                self.arrived_since=now
            if now-self.arrived_since<self.settle_s:
                return 0.0,0.0
            if temperature is not None and math.isfinite(temperature) and now-self.last_sample_time >= self.period:
                self.readings.append(float(temperature))
                self.reading_positions.append(list(pose[:2]))
                self.last_sample_time = now
            if len(self.readings) >= self.repeats:
                confirmed = all(t >= self.threshold for t in self.readings)
                measured_position = np.mean(self.reading_positions,axis=0).tolist()
                record = {'position_m':measured_position,'target_position_m':point.tolist(),'estimated_pose_m_rad':list(pose),
                          'readings_c':self.readings[:], 'mean_c':sum(self.readings)/len(self.readings),
                          'confirmed_above_threshold':confirmed,'time_s':now,
                          'distance_estimated_m':self.distance}
                self.samples.append(record)
                self.backoffs_since_sample=0
                if confirmed:
                    nearby = next((h for h in self.hotspots if math.dist(h['position_m'],measured_position) <= .8),None)
                    if nearby is None:
                        self.hotspots.append({'position_m':measured_position,'confirmations':1})
                    else:
                        nearby['confirmations'] += 1
                self.remaining.remove(self.target)
                self.target,self.path = None,[]
            return 0.0,0.0
        if self.arrived_since is not None:
            self.arrived_since=None
            self.readings,self.reading_positions=[],[]
        current = self.cell(pose[:2])
        if (not self.path or now-self.last_plan > .5 or
                (current!=self.path_anchor and current not in self.path)):
            self.path = self.plan(current,self.target,set(self.dynamic))
            self.path_anchor=current
            self.last_plan = now
        if not self.path:
            static_path=self.plan(current,self.target,set())
            if static_path and self.state=='inspecting':
                # A transient obstacle may cover the next sampling point.
                # Visit another reachable candidate, retaining every deferred
                # point and its original sampling requirement for a later try.
                choices=[p for p in self.remaining if p!=self.target]
                while choices:
                    alternative=self.choose_target(pose,choices)
                    candidate_path=self.plan(current,alternative,set(self.dynamic))
                    if candidate_path:
                        self.target,self.path=alternative,candidate_path
                        self.path_anchor=current
                        self.target_deferrals+=1
                        self.blocked_since=None
                        self.progress_time,self.best_distance=now,math.inf
                        self.arrived_since=None
                        self.readings,self.reading_positions=[],[]
                        return 0.,0.
                    choices.remove(alternative)
            if self.blocked_since is None:
                self.blocked_since = now
            if (static_path and now-self.blocked_since>.5
                  and self.backoffs_since_sample<self.max_backoffs):
                # A short staging prefix can end at the current grid cell.
                # Do not keep rotating towards that cell ahead of a needed
                # yielding retreat: it prevents both actors from making room.
                retreat=self.holding_path(current,set(self.dynamic))
                if retreat and (self.lateral_refuge(current,retreat[-1]) or now-self.blocked_since>3.):
                    self.holding_cell=retreat[-1]
                    shelter=(self.clearance_map[self.holding_cell[1],self.holding_cell[0]]
                             -self.clearance_map[current[1],current[0]]>=.25)
                    lateral=self.lateral_refuge(current,self.holding_cell)
                    self.holding_budget=25. if shelter or lateral else 15.
                    self.shelter_backoffs+=int(shelter)
                    self.lateral_backoffs+=int(lateral)
                    self.holding_started=now
                    self.hold_until=None
                    self.holding_clear_since=None
                    self.backoffs+=1
                    self.backoffs_since_sample+=1
                    return self.drive_path(retreat,pose)
            if static_path:
                # A blocked destination must not stop us far from a doorway.
                # Follow only the contiguous live-clear prefix, retaining the
                # original logical target and all sampling requirements.
                prefix=[]
                for cell in static_path:
                    if cell!=current and not self.is_free(cell,self.dynamic):break
                    if prefix and cell not in dict(self.neighbours(prefix[-1],self.dynamic)):break
                    prefix.append(cell)
                if (len(prefix)>1 and math.dist(pose[:2],self.xy(prefix[-1]))>self.arrival_radius
                        and now-self.blocked_since<=self.dynamic_wait):
                    if target_distance<self.best_distance-.04:
                        self.best_distance=target_distance
                        self.blocked_since=now
                    return self.drive_path(prefix,pose)
            if now-self.blocked_since > (self.dynamic_wait if static_path else 15):
                # Never silently mark a blocked candidate as inspected.
                self.state,self.reason = 'incomplete',('dynamic_obstacle_timeout' if static_path else 'path_blocked')
            return 0.0,0.0
        if self.blocked_since is not None:
            # Waiting for an obstacle is not a navigation-progress failure.
            self.progress_time,self.best_distance=now,math.inf
        self.blocked_since = None
        self.advance_path(self.path,pose)
        # A legitimate detour can initially move away from the destination.
        # Measure progress along the planned route rather than Euclidean goal
        # distance, which previously timed out a moving robot around partitions.
        remaining_length = math.dist(pose[:2],self.xy(self.path[0])) + sum(
            math.dist(a,b)*self.grid.resolution for a,b in zip(self.path,self.path[1:]))
        if remaining_length < self.best_distance-.04:
            self.best_distance,self.progress_time = remaining_length,now
        if now-self.progress_time > 30:
            self.state,self.reason = 'incomplete','no_navigation_progress'
            return 0.0,0.0
        waypoint = self.waypoint(self.path,pose,set(self.dynamic))
        error = math.atan2(waypoint[1]-pose[1],waypoint[0]-pose[0])-pose[2]
        error = math.atan2(math.sin(error),math.cos(error))
        angular = max(-self.angular_speed,min(self.angular_speed,error*1.5))
        speed = min(self.linear_speed,math.dist(pose[:2],waypoint)*.8) if abs(error)<.25 else 0.0
        return speed,angular

    def cancel(self):
        self.state,self.reason = 'cancelled','manual_override'

    def summary(self, now):
        return {'strategy':self.strategy,'state':self.state,'reason':self.reason,
                'frame':'map','candidate_cells':[list(c) for c in self.candidates],
                'visited':len(self.samples),'remaining':len(self.remaining),
                'target_deferrals':self.target_deferrals,
                'dynamic_backoffs':self.backoffs,
                'shelter_backoffs':self.shelter_backoffs,
                'lateral_backoffs':self.lateral_backoffs,
                'samples':self.samples,'hotspots':self.hotspots,
                'distance_estimated_m':self.distance,
                'elapsed_s':0 if self.started is None else now-self.started,
                'return_success':self.state=='complete',
                'note':'Hotspot clusters are detections, not ground-truth recall or accuracy.'}
