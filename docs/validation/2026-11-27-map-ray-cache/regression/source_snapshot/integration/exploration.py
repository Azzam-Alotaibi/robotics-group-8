"""Reachable frontier exploration using only the current learned occupancy map."""
import math
from collections import deque
import numpy as np
from integration.inspection import InspectionMission
from localisation import GridMap
from slam.mapping import build_map, RasterCache
from slam.mapping import ray_cells
from integration.progress import MotionProgress
from integration.room_observation import viewpoints as room_viewpoints


class FrontierExplorer:
    def __init__(self, timeout_s=3600, refresh_s=4, radius_m=.32,
                 linear_speed_m_s=.12, angular_speed_rad_s=.5,
                 scan_sweep_rad=2*math.pi+.1, viewpoint_separation_m=.4,
                 max_scan_s=30., observe_room_signs=False, cache_map_rays=False):
        if not 0 < linear_speed_m_s <= .4 or not 0 < angular_speed_rad_s <= .8:
            raise ValueError('Exploration speed exceeds supported limits')
        self.linear_speed = linear_speed_m_s
        self.angular_speed = angular_speed_rad_s
        if not 0<scan_sweep_rad<=2*math.pi+.2 or viewpoint_separation_m<=0:
            raise ValueError('Invalid exploration sweep or viewpoint separation')
        self.scan_sweep = scan_sweep_rad
        self.default_scan_sweep = scan_sweep_rad
        self.observe_room_signs = observe_room_signs
        self.room_view_attempts = set()
        self.room_view_log = []
        if not isinstance(cache_map_rays,bool):
            raise ValueError('Map ray cache flag must be boolean')
        self.map_cache=RasterCache() if cache_map_rays else None
        self.separation = viewpoint_separation_m
        if not math.isfinite(max_scan_s) or max_scan_s<=0:
            raise ValueError('Scan time budget must be positive and finite')
        self.max_scan_s=max_scan_s
        self.scan_started=None
        self.partial_views=[]
        self.partial_scans=0
        self.timeout = timeout_s
        self.refresh = refresh_s
        self.radius = radius_m
        self.state = 'scanning'
        self.reason = None
        self.started = None
        self.last_refresh = -math.inf
        self.navigator = None
        self.target = None
        self.path = []
        self.last_yaw = None
        self.swept = 0.0
        self.sweep_yaw = self.sweep_low = self.sweep_high = 0.
        self.scan_direction = 1
        self.scan_last_progress=None
        self.best_sweep=0.
        self.failed = []
        self.visited = []
        self.progress = None
        self.best = math.inf
        self.empty_checks = 0
        self.invalidated_goals = 0
        self.disconnected_goals = []
        self.route_recovery_views = []
        self.motion_progress=MotionProgress()
        self.passage_goal=None
        self.passage_velocity=None
        self.last_passage_plan=-math.inf
        self.guard_blocked=False
        self.footprint_passage_steps=0

    def cancel(self):
        self.state, self.reason = 'cancelled', 'manual_override'

    def _refresh(self, slam, pose, now, resolution):
        value = build_map(slam, resolution, cache=self.map_cache)
        grid = GridMap(value['data'], resolution, value['origin_xy_m'],require_occupied=False)
        # Use the same inflated map and no-corner-cut planner as inspection.
        nav = InspectionMission(grid, pose, spacing_m=2, radius_m=self.radius,
                                allow_start_margin=True)
        if self.navigator is not None:
            # A map refresh must not cancel a committed odometry-tracked turn.
            nav.passage=self.navigator.passage
        self.navigator = nav
        self.last_refresh = now

    def frontiers(self, pose):
        nav = self.navigator
        start = nav.cell(pose[:2])
        reachable, queue = {start}, deque([start])
        while queue:
            for dest, _ in nav.neighbours(queue.popleft(), set()):
                if dest not in reachable:
                    reachable.add(dest); queue.append(dest)
        unknown = nav.grid.data < 0
        frontier = np.zeros_like(unknown)
        frontier[1:,:] |= unknown[:-1,:]
        frontier[:-1,:] |= unknown[1:,:]
        frontier[:,1:] |= unknown[:,:-1]
        frontier[:,:-1] |= unknown[:,1:]
        frontier &= nav.grid.free
        # Goals stay in inflated known-free space, within sensor sight of
        # unknown space. Never drive onto an unknown frontier cell itself.
        reach = max(1, math.ceil(.8 / nav.grid.resolution))
        choices = []
        for cell in reachable:
            x, y = cell
            xa,ya = max(0,x-reach),max(0,y-reach)
            patch = frontier[ya:y+reach+1, xa:x+reach+1]
            visible = []
            for fy,fx in np.argwhere(patch):
                target = (int(fx+xa),int(fy+ya))
                if all(nav.grid.free[cy,cx] for cx,cy in ray_cells(cell,target)):
                    visible.append(target)
            gain = len(visible)
            point = nav.xy(cell)
            if gain < 2 or math.dist(point, pose[:2]) < .3:
                continue
            if any(math.dist(point, p) < .65 for p in self.failed):
                continue
            if any(math.dist(point,p)<(.3 if p in self.partial_views else self.separation)
                   for p in self.visited):
                continue
            choices.append((math.dist(point, pose[:2]) / math.sqrt(gain), cell))
        return sorted(choices)

    def update(self, slam, pose, ranges, angles, now, resolution=.2, scan_yaw=None,odometry=None,
               allow_reverse=False, room_perception=None, room_markers=None):
        if self.started is None:
            self.started = now
            self.scan_last_progress = now
            self.scan_started = now
        if self.state in ('complete', 'incomplete', 'cancelled'):
            return 0., 0.
        if now-self.started > self.timeout:
            self.state, self.reason = 'incomplete', 'exploration_timeout'
            return 0., 0.
        observed=odometry if odometry is not None else pose
        if self.state=='exploring' and self.motion_progress.observe(observed):
            self.progress=now
        yaw=pose[2] if scan_yaw is None else scan_yaw
        if self.last_yaw is not None and self.state == 'scanning':
            delta = math.atan2(math.sin(yaw-self.last_yaw), math.cos(yaw-self.last_yaw))
            if abs(delta)<.2:
                self.sweep_yaw+=delta
                self.sweep_low=min(self.sweep_low,self.sweep_yaw)
                self.sweep_high=max(self.sweep_high,self.sweep_yaw)
                self.swept=self.sweep_high-self.sweep_low
                if self.swept>self.best_sweep+.05:
                    self.best_sweep,self.scan_last_progress=self.swept,now
        self.last_yaw = yaw
        if self.state=='scanning' and now-self.scan_started>self.max_scan_s:
            # A narrow aisle need not permit an in-place revolution. Keep its
            # unobserved cells unknown, and seek the next reachable viewpoint.
            # This records a partial sweep, never fabricated angular coverage.
            anchor=self.visited[-1] if self.visited else list(map(float,pose[:2]))
            if anchor not in self.partial_views:
                self.partial_views.append(anchor)
            self.partial_scans+=1
            self.state='exploring'
            self.last_refresh=-math.inf
        if self.state == 'scanning' and self.swept < self.scan_sweep:
            return 0., self.angular_speed*self.scan_direction
        if self.state == 'scanning':
            self.state = 'exploring'
            self.last_refresh = -math.inf
        if now-self.last_refresh >= self.refresh:
            try:
                self._refresh(slam, pose, now, resolution)
            except ValueError as error:
                # Incomplete scans or an unsafe start cannot justify movement.
                self.state, self.reason = 'incomplete', 'no_clear_learned_start'
                self.detail = str(error)
                return 0., 0.
            self.path = []
            self.disconnected_goals=[point for point in self.disconnected_goals
                if not self.navigator.plan(self.navigator.cell(pose[:2]),
                                           self.navigator.cell(point),set())]
            if self.target is not None and not self.navigator.plan(
                    self.navigator.cell(pose[:2]),self.navigator.cell(self.target),set()):
                # New observations/graph corrections can invalidate an old
                # route even if its endpoint remains clear. Select a new
                # reachable viewpoint instead of waiting,
                # then permanently blacklisting an otherwise reachable doorway.
                disconnected=self.navigator.is_free(self.navigator.cell(self.target))
                if disconnected and not any(math.dist(self.target,p)<.2 for p in self.disconnected_goals):
                    self.disconnected_goals.append(self.target.tolist())
                self.target = None
                self.invalidated_goals += 1
                if disconnected and not any(math.dist(pose[:2],p)<.3 for p in self.route_recovery_views):
                    # A newly disconnected route needs an actual fresh view,
                    # not a false completion of the smaller map component.
                    self.route_recovery_views.append(list(map(float,pose[:2])))
                    self.state,self.swept='scanning',0.
                    self.sweep_yaw=self.sweep_low=self.sweep_high=0.
                    self.best_sweep,self.scan_last_progress=0.,now
                    self.scan_started=now
                    return 0.,0.
        nav = self.navigator
        if self.target is None:
            views = []
            if self.observe_room_signs and room_perception is not None:
                markers = room_perception.marker_map() if room_markers is None else room_markers
                paired = room_perception.confirmed_door_marker_ids(markers)
                views = room_viewpoints(nav, pose, markers, paired, self.room_view_attempts)
            choices = [(cost, cell, key) for cost, key, cell in views]
            choices += [(cost, cell, None) for cost, cell in self.frontiers(pose)]
            for _, cell, room_key in choices:
                path = nav.plan(nav.cell(pose[:2]), cell, set())
                if path:
                    self.scan_sweep = self.default_scan_sweep
                    if room_key is not None:
                        self.room_view_attempts.add(room_key)
                        self.room_view_log.append({'room':room_key[0], 'marker_id':room_key[1], 'side':room_key[2],
                                                   'viewpoint':nav.xy(cell).tolist(), 'time_s':now})
                        # The camera has a narrower FOV than the lidar. At an
                        # observation waypoint, try a full guarded revolution.
                        # The existing scan time cap still bounds a blocked turn.
                        self.scan_sweep = 2*math.pi
                    nav.passage.reset()
                    self.passage_velocity=None
                    self.last_passage_plan=-math.inf
                    self.target = nav.xy(cell)
                    self.path = path
                    self.progress, self.best = now, math.inf
                    self.motion_progress=MotionProgress()
                    self.motion_progress.observe(observed)
                    self.empty_checks = 0
                    break
            if self.target is None:
                self.empty_checks += 1
                if self.disconnected_goals:
                    self.state,self.reason='incomplete','disconnected_frontiers'
                    return 0.,0.
                self.state = 'complete'
                self.reason = ('no_reachable_frontiers' if not self.failed else
                               'unresolved_frontiers')
                if self.failed:
                    self.state = 'incomplete'
                return 0., 0.
        distance = math.dist(pose[:2], self.target)
        if distance < .18:
            self.visited.append(self.target.tolist())
            self.target = None
            self.state, self.swept = 'scanning', 0.
            self.sweep_yaw=self.sweep_low=self.sweep_high=0.
            self.best_sweep,self.scan_last_progress=0.,now
            self.scan_started=now
            return 0., 0.
        nav.observe_obstacles(pose, ranges, angles, now)
        if nav.passage.path:
            command=nav.passage.update(nav.grid,pose,ranges,angles,self.passage_goal,
                                      self.linear_speed,self.angular_speed,observed,allow_reverse)
            if command is not None:
                if now-self.progress>30:
                    self.failed.append(self.target.tolist())
                    self.target,self.path=None,[]
                    nav.passage.reset()
                    return 0.,0.
                self.footprint_passage_steps+=1
                return command
            self.passage_velocity=None
        if not self.path or now-nav.last_plan >= .5:
            self.path = nav.plan(nav.cell(pose[:2]), nav.cell(self.target), set(nav.dynamic))
            nav.last_plan = now
        if self.guard_blocked:self.path=[]
        if not self.path:
            if now-self.progress > 25:
                self.failed.append(self.target.tolist())
                self.target = None
                return 0., 0.
            if now-self.last_passage_plan>=.5:
                self.last_passage_plan=now
                guide=(nav.plan(nav.cell(pose[:2]),nav.cell(self.target),set()) or
                       nav.raw_guide(nav.cell(pose[:2]),nav.cell(self.target)))
                self.passage_velocity=None
                if guide:
                    goal=self.target
                    for cell in guide:
                        if math.dist(pose[:2],nav.xy(cell))>2.2:break
                        goal=self.target if cell==nav.cell(self.target) else nav.xy(cell)
                    self.passage_goal=goal
                    self.passage_velocity=nav.passage.update(nav.grid,pose,ranges,angles,goal,
                        self.linear_speed,self.angular_speed,observed,allow_reverse,
                        allow_clearance_turn=False)
            if self.passage_velocity is not None:
                self.footprint_passage_steps+=1
                return self.passage_velocity
            # A stopped robot may need a fresh view to distinguish a transient
            # obstacle from an incorrect scan alignment. The independent
            # braking guard still checks this slow turn on every time step.
            return 0., .5*self.angular_speed*self.scan_direction
        while len(self.path)>1 and math.dist(pose[:2],nav.xy(self.path[0]))<nav.arrival_radius:
            self.path.pop(0)
        remaining = math.dist(pose[:2],nav.xy(self.path[0])) + sum(
            math.dist(a,b)*nav.grid.resolution for a,b in zip(self.path,self.path[1:]))
        if remaining < self.best-.05:
            self.best,self.progress = remaining,now
        if now-self.progress>30:
            self.failed.append(self.target.tolist())
            self.target,self.path = None,[]
            return 0.,0.
        point = nav.waypoint(self.path,pose,set(nav.dynamic))
        error = math.atan2(point[1]-pose[1],point[0]-pose[0])-pose[2]
        error = math.atan2(math.sin(error),math.cos(error))
        return (min(self.linear_speed, math.dist(point,pose[:2])*.8) if abs(error)<.25 else 0.), max(-self.angular_speed,min(self.angular_speed,1.5*error))

    def summary(self, now):
        return {'state':self.state, 'reason':self.reason, 'visited_frontiers':self.visited,
                'detail':getattr(self,'detail',None),
                'failed_frontiers':self.failed, 'elapsed_s':0. if self.started is None else now-self.started,
                'invalidated_goals':self.invalidated_goals,
                'disconnected_goals':self.disconnected_goals,
                'route_recovery_viewpoints':self.route_recovery_views,
                'partial_scan_viewpoints':self.partial_views,
                'partial_scans':self.partial_scans,
                'footprint_passage_steps':self.footprint_passage_steps,
                'room_observation_attempts':self.room_view_log,
                'map_ray_cache':({'hits':self.map_cache.hits,'misses':self.map_cache.misses,
                                  'coordinate_bytes':self.map_cache.bytes,
                                  'coordinate_byte_budget':self.map_cache.max_bytes}
                                 if self.map_cache is not None else None),
                'scope':'reachable observed component; closed or unreachable rooms are not certified explored'}
