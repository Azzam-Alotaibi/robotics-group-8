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
                 allow_start_margin=False, settle_s=.6):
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
        self.arrived_since=None
        self.strategy = strategy
        self.threshold = threshold_c
        self.repeats = repeats
        self.period = sample_period_s
        self.timeout = timeout_s
        self.radius = radius_m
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

        Each actual prefix step is cardinal, known free and does not decrease
        clearance to occupied/unknown cells. The driving guard remains active.
        No unknown cells or synthetic free cells are introduced.
        """
        x,y=start
        if not (0<=y<self.grid.height and 0<=x<self.grid.width and self.grid.free[y,x]):
            return []
        if self.is_free(start,dynamic):return [start]
        queue=deque([[start]]);seen={start}
        while queue:
            path=queue.popleft();x,y=path[-1]
            if (len(path)-1)*self.grid.resolution>=.8-1e-9:continue
            for dest in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                xx,yy=dest
                if dest in seen or dest in dynamic or not (0<=yy<self.grid.height and 0<=xx<self.grid.width):continue
                if not self.grid.free[yy,xx] or math.dist(dest,start)*self.grid.resolution>.6+1e-9:continue
                if self.clearance_map[yy,xx]+1e-9<self.clearance_map[y,x]:continue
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
            for dy in range(-cells,cells+1):
                for dx in range(-cells,cells+1):
                    if math.hypot(dx,dy)*self.grid.resolution <= self.radius+self.grid.resolution/2:
                        self.dynamic[(hit[0]+dx,hit[1]+dy)] = now+1.5

    def choose_target(self, pose):
        if self.strategy == 'uniform' or not self.samples:
            return self.remaining[0]
        # Same candidates and stopping rule as uniform; warm measured areas
        # only change the order, so policies remain directly comparable.
        def score(cell):
            point = self.xy(cell)
            warmth = max((max(0,s['mean_c']-20.0)/(1+math.dist(point,s['position_m'])**2)
                          for s in self.samples),default=0)
            return math.dist(point,pose[:2])/(1+warmth)
        return min(self.remaining,key=score)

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
        if not self.path or now-self.last_plan > .5:
            self.path = self.plan(current,self.target,set(self.dynamic))
            self.last_plan = now
        if not self.path:
            if self.blocked_since is None:
                self.blocked_since = now
            elif now-self.blocked_since > 15:
                # Never silently mark a blocked candidate as inspected.
                self.state,self.reason = 'incomplete','path_blocked'
            return 0.0,0.0
        self.blocked_since = None
        while len(self.path)>1 and math.dist(pose[:2],self.xy(self.path[0])) < self.arrival_radius:
            self.path.pop(0)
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
                'samples':self.samples,'hotspots':self.hotspots,
                'distance_estimated_m':self.distance,
                'elapsed_s':0 if self.started is None else now-self.started,
                'return_success':self.state=='complete',
                'note':'Hotspot clusters are detections, not ground-truth recall or accuracy.'}
