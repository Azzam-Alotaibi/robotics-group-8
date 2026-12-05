"""Reachable frontier exploration using only the current learned occupancy map."""
import math
import numpy as np
from scipy.ndimage import maximum_filter, label
from integration.footprint_search import known_command, known_footprint, map_escape_limits
from integration.inspection import InspectionMission
from localisation import GridMap
from slam.mapping import build_map, RasterCache
from slam.mapping import ray_cells
from integration.progress import MotionProgress
from integration.robot_geometry import PIONEER_DISCS, pioneer_clearance
from integration.motion_guard import guard_motion


def frontier_gains(free, frontier, xs, ys, reach):
    """Count identical integer visibility rays in batches across viewpoints."""
    gains = np.zeros(len(xs), dtype=np.int32)
    height, width = free.shape
    for dy in range(-reach, reach + 1):
        for dx in range(-reach, reach + 1):
            tx, ty = xs + dx, ys + dy
            indices = np.flatnonzero((tx >= 0) & (tx < width) & (ty >= 0) & (ty < height))
            indices = indices[frontier[ty[indices], tx[indices]]]
            if not len(indices):
                continue
            # Integer Bresenham rays are translation invariant. Batch indexing
            # uses the same cells, including both endpoints, as ray_cells.
            for rx, ry in ray_cells((0, 0), (dx, dy)):
                indices = indices[free[ys[indices] + ry, xs[indices] + rx]]
                if not len(indices):
                    break
            gains[indices] += 1
    return gains


class FrontierExplorer:
    handoff_route_limit_m = .6
    handoff_time_limit_s = 30.

    def __init__(self, timeout_s=3600, refresh_s=4, radius_m=.32,
                 linear_speed_m_s=.12, angular_speed_rad_s=.5,
                 scan_sweep_rad=2*math.pi+.1, viewpoint_separation_m=.4,
                 max_scan_s=30., cache_map_rays=False, map_cache_bytes=256*1024*1024,
                 smooth_tracking=False, body_routes=True):
        if not isinstance(smooth_tracking, bool):
            raise ValueError('Smooth tracking flag must be boolean')
        self.smooth_tracking = smooth_tracking
        # body_routes=False: only goals the inflated (radius_m) planner reaches
        # are pursued. Space reachable only by squeezing the padded body
        # through gaps narrower than the inflated width is reported as
        # margin-limited, never entered, and does not hold mapping open.
        if not isinstance(body_routes, bool):
            raise ValueError('Body-route flag must be boolean')
        self.body_routes = body_routes
        self.margin_limited = []
        self.retries = {}
        # Margin mode: consecutive body-route attempts without a new
        # inflated-reachable goal before cut-off views are reported.
        self.failed_body_attempts = 0
        self.max_body_attempts = 3
        self.rejoin_attempts = 0
        self.rejoin_limit = 3
        self.max_goal_retries = 2
        if not isinstance(cache_map_rays, bool):
            raise ValueError('Map ray cache flag must be boolean')
        if type(map_cache_bytes) is not int or map_cache_bytes < 0:
            raise ValueError('Map cache byte budget must be a nonnegative integer')
        self.map_cache = RasterCache(map_cache_bytes) if cache_map_rays else None
        if not 0 < linear_speed_m_s <= .4 or not 0 < angular_speed_rad_s <= .8:
            raise ValueError('Exploration speed exceeds supported limits')
        self.linear_speed = linear_speed_m_s
        self.angular_speed = angular_speed_rad_s
        if not 0<scan_sweep_rad<=2*math.pi+.2 or viewpoint_separation_m<=0:
            raise ValueError('Invalid exploration sweep or viewpoint separation')
        self.scan_sweep = scan_sweep_rad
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
        self.body_route_attempts = []
        self.motion_progress=MotionProgress()
        self.overall_motion_progress=MotionProgress()
        self.overall_progress_time=None
        self.passage_goal=None
        self.passage_velocity=None
        self.last_passage_plan=-math.inf
        self.guard_blocked=False
        self.footprint_passage_steps=0
        self.staging_handoff = False
        self.handoff_started = None
        self.handoff_position = None
        self.refresh_failed_since = None
        self.refresh_failures = 0
        self.refresh_grace_s = 20.
        self.reverse_speed = .06
        self.scan_reversals = 0

    def cancel(self):
        self.state, self.reason = 'cancelled', 'manual_override'

    def _refresh(self, slam, pose, now, resolution):
        value = build_map(slam, resolution, cache=self.map_cache)
        grid = GridMap(value['data'], resolution, value['origin_xy_m'],require_occupied=False)
        # Use the same inflated map and no-corner-cut planner as inspection.
        nav = InspectionMission(grid, pose, spacing_m=2, radius_m=self.radius,
                                allow_start_margin=True, allow_body_start=True, linear_speed_m_s=self.linear_speed,
                                angular_speed_rad_s=self.angular_speed, smooth_tracking=self.smooth_tracking)
        if self.navigator is not None:
            # A map refresh must not cancel a committed odometry-tracked turn.
            nav.passage=self.navigator.passage
            nav.turn_commit=self.navigator.turn_commit
        nav.long_turns = not self.body_routes
        self.navigator = nav
        self.last_refresh = now

    def frontiers(self, pose, *, raw_connected=False):
        nav = self.navigator
        start = nav.cell(pose[:2])
        escape = nav.escape_path(start, set())
        if not escape and not (raw_connected and known_footprint(nav.grid, pose[:2], pose[2])):
            return []
        anchor = escape[-1] if escape else start
        reachable = nav.reachable if anchor in nav.reachable else nav.reachable_from(anchor)
        if raw_connected:
            # This identifies goals only. Actual movement still needs the
            # full-body passage planner and live braking guard to approve it.
            regions, _ = label(nav.grid.free)
            x, y = start
            ys, xs = np.nonzero(regions == regions[y, x])
            reachable = set(zip(xs.tolist(), ys.tolist()))
        frontier = self.frontier_cells()
        # Goals stay in inflated known-free space, within sensor sight of
        # unknown space. Never drive onto an unknown frontier cell itself.
        reach = max(1, math.ceil(.8 / nav.grid.resolution))
        choices = []
        nearby = maximum_filter(frontier, size=2 * reach + 1, mode='constant')
        ys, xs = np.nonzero(nearby & nav.free)
        connected = np.array([(int(x), int(y)) in reachable for x, y in zip(xs, ys)], dtype=bool)
        xs, ys = xs[connected], ys[connected]
        gains = frontier_gains(nav.grid.free, frontier, xs, ys, reach)
        for x, y, gain in zip(xs.tolist(), ys.tolist(), gains.tolist()):
            cell = (x, y)
            point = nav.xy(cell)
            distance = math.dist(point, pose[:2])
            if gain < 2 or distance < .3:
                continue
            if any(math.dist(point, p) < .65 for p in self.failed):
                continue
            if any(math.dist(point,p)<(.3 if p in self.partial_views else self.separation)
                   for p in self.visited):
                continue
            choices.append((distance / math.sqrt(gain), cell))
        return sorted(choices)

    def _handoff_clear(self, cell):
        nav = self.navigator
        if not nav.comfortable(cell):
            return False
        # Even a planner configured with a small radius must fit the actual
        # padded body at adjacent cell centres for any quantised heading.
        x, y = cell
        body_radius = max(math.hypot(dx, dy) + radius for dx, dy, radius in PIONEER_DISCS)
        required = body_radius + nav.grid.resolution / math.sqrt(2)
        return np.all(nav.clearance_map[y-1:y+2, x-1:x+2] > required)

    def _handoff_choices(self, pose):
        """Nearby observed cells with a clear one-cell localisation margin."""
        nav = self.navigator
        x, y = nav.cell(pose[:2])
        reach = math.ceil(self.handoff_route_limit_m / nav.grid.resolution)
        choices = []
        for yy in range(y-reach, y+reach+1):
            for xx in range(x-reach, x+reach+1):
                cell = (xx, yy)
                if self._handoff_clear(cell):
                    distance = math.dist(nav.xy(cell), pose[:2])
                    if distance <= self.handoff_route_limit_m:
                        choices.append((distance, cell))
        return sorted(choices)

    def rejoin_start_component(self, pose, now, observed):
        """Before finishing, leave a pocket entered by a body route.

        Inspection plans with the inflated margin from the robot to the
        entrance (the map origin). If a body-route attempt left the robot in
        a pocket outside that component, drive back (one body-route attempt
        per call, at most rejoin_limit) to the nearest cell inside it.
        """
        nav = self.navigator
        home = nav.cell((0., 0.))
        if not nav.is_free(home) or self.rejoin_attempts >= self.rejoin_limit:
            return
        main = nav.reachable_from(home)
        escape = nav.escape_path(nav.cell(pose[:2]), set())
        if escape and escape[-1] in main:
            return
        start = nav.cell(pose[:2])
        for cell in sorted(main, key=lambda c: math.dist(nav.xy(c), pose[:2]))[:200]:
            if not nav.raw_guide(start, cell):
                continue
            point = nav.xy(cell).tolist()
            self.rejoin_attempts += 1
            self.body_route_attempts.append(point)
            nav.passage.reset()
            self.passage_velocity = None
            self.last_passage_plan = -math.inf
            self.target = np.array(point)
            self.path = []
            self.progress, self.best = now, math.inf
            self.motion_progress = MotionProgress()
            self.motion_progress.observe(observed)
            return

    def body_attempt(self):
        """The current goal is a one-off body-route attempt at a cut-off view."""
        return self.target is not None and self.target.tolist() in self.body_route_attempts

    def _abandon_target(self):
        if self.staging_handoff:
            self.staging_handoff = False
            self.last_refresh = -math.inf
        else:
            self.failed.append(self.target.tolist())
        self.target, self.path = None, []

    def unresolved(self, pose):
        """Failed goals that still have unexplored space beside them.

        A goal the robot could not reach is often seen from the next viewpoint.
        In Webots one such goal ended a compact run as incomplete although the
        finished map had no frontier left anywhere."""
        failed, self.failed = self.failed, []
        try:
            # Failed viewpoints across a narrow known-free passage still
            # count as unfinished work, even outside the inflated component.
            goals = [self.navigator.xy(cell)
                     for _, cell in self.frontiers(pose, raw_connected=self.body_routes)]
        finally:
            self.failed = failed
        return [point for point in failed if any(math.dist(point, goal) < .65 for goal in goals)]
    
    def frontier_cells(self):
        nav = self.navigator
        unknown = nav.grid.data < 0
        frontier = np.zeros_like(unknown)
        frontier[1:,:] |= unknown[:-1,:]
        frontier[:-1,:] |= unknown[1:,:]
        frontier[:,1:] |= unknown[:,:-1]
        frontier[:,:-1] |= unknown[:,1:]
        return frontier & nav.grid.free

    def still_open(self, point):
        nav = self.navigator
        x, y = nav.cell(point)
        reach = max(1, math.ceil(.8 / nav.grid.resolution))
        xa, ya = max(0, x-reach), max(0, y-reach)
        patch = self.frontier_cells()[ya:y+reach+1, xa:x+reach+1]
        seen = 0
        for fy, fx in np.argwhere(patch):
            target = (int(fx+xa), int(fy+ya))
            if all(nav.grid.free[cy,cx] for cx,cy in ray_cells((x, y), target)):
                seen += 1
        return seen >= 5

    def viewpoint_feasible(self, point):
        """Retire obsolete endpoints without excluding body-safe narrow goals.

        A graph correction or fresh scan can put a previously clear endpoint
        inside a wall. Nearby unknown space does not make that endpoint valid.
        Keep non-circular goals if the unchanged padded body fits at any of
        the passage planner's heading bins; never clear cells to fit a goal.
        """
        nav = self.navigator
        if nav.is_free(nav.cell(point)):
            return True
        return any(known_footprint(nav.grid, point, i * math.pi / 16)
                   for i in range(32))

    def update(self, slam, pose, ranges, angles, now, resolution=.2, scan_yaw=None,odometry=None,
               allow_reverse=False, prepare_handoff=False):
        if self.started is None:
            self.started = now
            self.scan_last_progress = now
            self.scan_started = now
        if self.state in ('complete', 'incomplete', 'cancelled'):
            return 0., 0.
        if now-self.started > self.timeout:
            self.state, self.reason = 'incomplete', 'exploration_timeout'
            return 0., 0.
        if self.staging_handoff and now-self.handoff_started >= self.handoff_time_limit_s:
            self._abandon_target()
            return 0., 0.
        observed=odometry if odometry is not None else pose
        # Retargeting must not renew the whole explorer's motion deadline.
        # This measures encoder motion, not changing goals or graph poses.
        if self.overall_progress_time is None or self.overall_motion_progress.observe(observed):
            if self.overall_progress_time is None:
                self.overall_motion_progress.observe(observed)
            self.overall_progress_time=now
        if now-self.overall_progress_time>90.:
            self.state,self.reason='incomplete','exploration_no_motion'
            self.detail='No new encoder translation or turn extent for 90 seconds across target changes'
            return 0.,0.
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
            refreshed = True
            try:
                self._refresh(slam, pose, now, resolution)
            except ValueError as error:
                self.detail = str(error)
                if self.refresh_failed_since is None:
                    self.refresh_failed_since = now
                self.refresh_failures += 1
                # A pose in a narrow aisle can briefly fall outside the known-free
                # map while scans settle. Keep the previous helper, whose
                # commands the live body guard still checks, and retry; stop only
                # if this persists (factory, route, seed 2, 4 Dec 2026).
                if self.navigator is None or now - self.refresh_failed_since > self.refresh_grace_s:
                    self.state, self.reason = 'incomplete', 'no_clear_learned_start'
                    return 0., 0.
                self.last_refresh = now
                refreshed = False
            else:
                self.refresh_failed_since = None
            if refreshed:
                self.path = []
                self.disconnected_goals=[point for point in self.disconnected_goals
                    if self.viewpoint_feasible(point) and self.still_open(point) and not self.navigator.plan(
                        self.navigator.cell(pose[:2]),self.navigator.cell(point),set())]
                if self.staging_handoff and self.target is not None:
                    goal = self.navigator.cell(self.target)
                    if not self._handoff_clear(goal) or not self.navigator.plan(self.navigator.cell(pose[:2]), goal, set()):
                        self.target = None
                elif self.target is not None and not self.viewpoint_feasible(self.target):
                    # A body-route attempt must not exempt an obsolete endpoint
                    # from map refresh validation and hide other reachable views.
                    self.target = None
                    self.invalidated_goals += 1
                    self.navigator.passage.reset()
                    self.passage_velocity = None
                elif (self.target is not None and self.target.tolist() not in self.body_route_attempts
                        and not self.navigator.plan(
                        self.navigator.cell(pose[:2]),self.navigator.cell(self.target),set())):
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
            choices = self.frontiers(pose)
            self.staging_handoff = False
            if choices:
                self.failed_body_attempts = 0
            elif not self.body_routes and self.failed_body_attempts >= self.max_body_attempts:
                pass   # margin mode: stop trying cut-off views, report them below
            else:
                # A cleared current component does not finish exploration if
                # a known-free narrow passage leads to unobserved space.
                # Try each distinct viewpoint once using the existing body
                # planner. An earlier cut-off goal must not hide alternatives.
                # Do not remove inflation or change any map evidence.
                for _, cell in self.frontiers(pose, raw_connected=True):
                    point = nav.xy(cell).tolist()
                    if any(math.dist(point, tried) < .65 for tried in self.body_route_attempts):
                        continue
                    if not any(math.dist(point, pending) < .2 for pending in self.disconnected_goals):
                        self.disconnected_goals.append(point)
                    break
            # A failed goal that has since been seen from elsewhere does not
            # hold mapping open, so it should not skip the staging either.
            # In margin mode a cut-off view that has had its body-route attempt
            # is reported, not pursued; it must not also skip the staging that
            # moves the robot to a clear handoff spot (factory, route, seed 3,
            # 4 Dec 2026: inspection began 0.27 m from a rack and timed out).
            reported_only = bool(self.disconnected_goals) and (not self.body_routes and all(
                any(math.dist(p, q) < .2 for q in self.body_route_attempts) for p in self.disconnected_goals))
            if (prepare_handoff and not choices and (not self.disconnected_goals or reported_only)
                    and not self.unresolved(pose)):
                # The strict footprint requirement keeps its original scope; a
                # margin-mode finish only gains the optional move to a clear spot
                # (applying it there failed seed 1, which finishes in a usable spot).
                if not reported_only and not known_footprint(nav.grid, pose[:2], pose[2]):
                    self.state, self.reason = 'incomplete', 'no_clear_handoff_position'
                    return 0., 0.
                time_left = self.timeout - (now-self.started)
                if (self.handoff_started is None and time_left > self.handoff_time_limit_s + self.refresh
                        and not self._handoff_clear(nav.cell(pose[:2]))):
                    self.handoff_started = now
                    self.staging_handoff = True
                    choices = self._handoff_choices(pose)
            for _, cell in choices:
                path = nav.plan(nav.cell(pose[:2]), cell, set())
                if self.staging_handoff:
                    length = sum(math.dist(a, b) for a, b in zip(path, path[1:])) * nav.grid.resolution
                    if length > self.handoff_route_limit_m + 1e-9:
                        continue
                if path:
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
                self.staging_handoff = False
                # The inflated planner can box the robot into a one-cell strip
                # when a wall cell flips on a map refresh. Before giving up,
                # try each cut-off goal once through known-free cells with the
                # body planner, which checks the real footprint against the
                # live scan instead of the circular margin.
                start = nav.cell(pose[:2])
                for point in self.disconnected_goals:
                    if (not self.body_routes and self.failed_body_attempts >= self.max_body_attempts):
                        break
                    if point in self.body_route_attempts or not nav.raw_guide(start, nav.cell(point)):
                        continue
                    self.body_route_attempts.append(point)
                    self.failed_body_attempts += 1
                    nav.passage.reset()
                    self.passage_velocity=None
                    self.last_passage_plan=-math.inf
                    self.target = np.array(point)
                    self.path = []
                    self.progress, self.best = now, math.inf
                    self.motion_progress=MotionProgress()
                    self.motion_progress.observe(observed)
                    break
            if self.target is None and not self.body_routes:
                self.rejoin_start_component(pose, now, observed)
            if self.target is None:
                self.empty_checks += 1
                if not nav.escape_path(nav.cell(pose[:2]), set()):
                    self.state, self.reason = 'incomplete', 'no_clear_learned_start'
                    return 0., 0.
                if self.disconnected_goals and not self.body_routes:
                    # Each cut-off viewpoint has had one body-route attempt.
                    # Report what lies beyond gaps narrower than the margin.
                    self.margin_limited = [list(p) for p in self.disconnected_goals]
                elif self.disconnected_goals:
                    self.state,self.reason='incomplete','disconnected_frontiers'
                    return 0.,0.
                unresolved = self.unresolved(pose)
                tried = lambda p: max((n for q, n in self.retries.items() if math.dist(q, p) < .65), default=0)
                retry = [p for p in unresolved if tried(p) < self.max_goal_retries]
                if not self.body_routes and retry:
                    # A goal can fail transiently (live returns, a map refresh).
                    # Retry it a bounded number of times from the current map.
                    for p in retry:
                        key = tuple(float(v) for v in np.round(p, 2))
                        self.retries[key] = self.retries.get(key, 0) + 1
                        self.failed = [f for f in self.failed if math.dist(f, p) > 1e-6]
                    self.last_refresh = -math.inf
                    return 0., 0.
                if unresolved:
                    self.state,self.reason='incomplete','unresolved_frontiers'
                else:
                    self.state,self.reason='complete','no_reachable_frontiers'
                return 0., 0.
        distance = math.dist(pose[:2], self.target)
        if self.staging_handoff and distance <= nav.grid.resolution / 3 and self._handoff_clear(nav.cell(pose[:2])):
            self.handoff_position = list(map(float,pose[:2]))
            self.staging_handoff = False
            self.target, self.path = None, []
            self.last_refresh = -math.inf
            return 0., 0.
        if not self.staging_handoff and distance < .18:
            self.handoff_started = None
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
                    self._abandon_target()
                    nav.passage.reset()
                    return 0.,0.
                self.footprint_passage_steps+=1
                return command
            self.passage_velocity=None
        if not self.path or now-nav.last_plan >= .5:
            self.path = nav.plan(nav.cell(pose[:2]), nav.cell(self.target), set(nav.dynamic))
            if not self.path and not self.body_routes:
                # Live returns of mapped static objects can momentarily close
                # the inflated route at the robot's own cell. Keep the static
                # inflated route rather than alternating with in-place turns;
                # the independent live guard still checks every command.
                self.path = nav.plan(nav.cell(pose[:2]), nav.cell(self.target), set())
            nav.last_plan = now
        if self.guard_blocked:self.path=[]
        grid_command = nav.drive_path(self.path, pose) if self.path else None
        if grid_command == (0., 0.):
            self.path = []
        if not self.path:
            if now-self.progress > 25:
                self._abandon_target()
                return 0., 0.
            if (not self.body_routes and not self.body_attempt() and grid_command != (0., 0.) and not self.guard_blocked
                    and not nav.plan(nav.cell(pose[:2]), nav.cell(self.target), set())):
                # No inflated route even ignoring live returns: a refresh
                # revealed a gap narrower than the margin. Choose another goal
                # rather than squeezing the body through it. (Live returns
                # alone only pause here; the 25 s progress limit still applies.)
                self._abandon_target()
                self.invalidated_goals += 1
                return 0., 0.
            if (self.body_routes or self.body_attempt()) and now-self.last_passage_plan>=.5:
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
            if self.guard_blocked or grid_command == (0., 0.):
                turn = nav.passage.clearance_turn(nav.grid, pose, ranges, angles, self.angular_speed)
                if turn is not None:
                    return turn
            # A stopped robot may need a fresh view to distinguish a transient
            # obstacle from an incorrect scan alignment. The independent
            # braking guard still checks this slow turn on every time step.
            return self.observed_scan_turn(pose,ranges,angles,allow_reverse)
        remaining = math.dist(pose[:2],nav.xy(self.path[0])) + sum(
            math.dist(a,b)*nav.grid.resolution for a,b in zip(self.path,self.path[1:]))
        if remaining < self.best-.05:
            self.best,self.progress = remaining,now
        if now-self.progress>30:
            self._abandon_target()
            return 0.,0.
        return grid_command

    def observed_scan_turn(self,pose,ranges,angles,allow_reverse=False):
        """Try either observed-safe direction; retain the chosen preference.

        A blocked preferred turn does not imply that the opposite turn is
        blocked. Both must pass the existing full-body map and live guard.
        The independent encoder-progress deadlines still bound recovery.

        If neither turn is possible and the rear is observed clear, back off
        slowly in a straight line, under the same map and live checks
        (factory, seed 1, Windows, 4 Dec 2026: 0.28 m from a wall, both turns
        and forward motion blocked, no motion for 90 s).
        """
        grid=self.navigator.grid
        limits=map_escape_limits(grid,pose[:2],pose[2])
        for direction in (self.scan_direction,-self.scan_direction):
            angular=.5*self.angular_speed*direction
            if (known_command(grid,pose,0.,angular,pose,limits) and
                    guard_motion(ranges,angles,0.,angular,clearance_fn=pioneer_clearance)[:2]==(0.,angular)):
                self.scan_direction=direction
                return 0.,angular
        linear=-self.reverse_speed
        if (allow_reverse and known_command(grid,pose,linear,0.,pose,limits) and
                guard_motion(ranges,angles,linear,0.,clearance_fn=pioneer_clearance)[:2]==(linear,0.)):
            self.scan_reversals+=1
            return linear,0.
        return 0.,0.

    def summary(self, now):
        return {'state':self.state, 'reason':self.reason, 'visited_frontiers':self.visited,
                'detail':getattr(self,'detail',None),
                'failed_frontiers':self.failed, 'elapsed_s':0. if self.started is None else now-self.started,
                'invalidated_goals':self.invalidated_goals,'refresh_failures':self.refresh_failures,'scan_reversals':self.scan_reversals,
                'overall_progress_time_s':self.overall_progress_time,
                'disconnected_goals':self.disconnected_goals,
                'route_recovery_viewpoints':self.route_recovery_views,
                'body_route_attempts':self.body_route_attempts,
                'partial_scan_viewpoints':self.partial_views,
                'partial_scans':self.partial_scans,
                'body_routes':self.body_routes,
                'margin_limited_frontiers':self.margin_limited,
                'goal_retries':[list(k)+[v] for k,v in self.retries.items()],
                'handoff_staging_position_m':self.handoff_position,
                'footprint_passage_steps':self.footprint_passage_steps,
                'map_ray_cache':None if self.map_cache is None else {
                    'hits':self.map_cache.hits,'misses':self.map_cache.misses,
                    'coordinate_bytes':self.map_cache.bytes,
                    'coordinate_byte_budget':self.map_cache.max_bytes},
                'scope':'reachable observed component; closed or unreachable rooms are not certified explored'}
