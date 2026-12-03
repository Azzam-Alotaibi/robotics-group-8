"""Known-map inspection with A*, live-obstacle replanning and paired sampling.

Only the learned occupancy map, estimated pose, observed lidar and measured
temperature enter this module. No world layout or hotspot truth is read.
"""
import heapq
import math
from collections import deque

import numpy as np
from scipy.ndimage import center_of_mass, distance_transform_edt, label
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree
from integration.hotspot_groups import hotspot_clusters
from integration.footprint_search import FootprintPassage, escape_move, known_command, known_footprint, map_escape_limits
from integration.progress import MotionProgress
from integration.robot_geometry import pioneer_clearance
from slam.geometry import between, compose


class InspectionMission:
    temperature_timeout_s = 30.
    # Turn extent is the whole heading sweep since the last move (progress.py).
    # A logged left-right swing of about 0.5 rad either way reads about 1.0,
    # while small corrections of up to 0.3 rad stay below this.
    turn_stall_extent = .6
    # The guard can also veto a turn before it sweeps much heading: the robot
    # then swaps between the vetoed grid turn and a small clearance turn while
    # the heading hardly changes. A few vetoes with no translation is a stall.
    veto_stall_count = 3

    def __init__(self, grid, start_pose, strategy='uniform', spacing_m=.8,
                 radius_m=.32, threshold_c=25.0, repeats=3,
                 sample_period_s=.25, timeout_s=1800.0,
                 linear_speed_m_s=.12, angular_speed_rad_s=.5,
                 allow_start_margin=False, settle_s=.6, dynamic_wait_s=60.,
                 max_dynamic_backoffs=3, snap_margin=False, refine_rounds=0,
                 reading_sd_c=.2, extra_point_budget_s=90., en_route_readings=False,
                 en_route_spacing_m=.2, prefer_static_clearance=False, allow_body_start=False):
        if strategy not in ('uniform', 'adaptive', 'route', 'tour'):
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
        self.deferrals_since_sample=0
        self.blocked_candidates={}
        self.deferral_counts={}
        self.max_point_deferrals=3
        # Points deferred max_point_deferrals times wait at the back of the
        # queue instead of being dropped; only a second round of deferrals
        # at the end gives them up.
        self.parked=[]
        # parked points given one more turn once nothing fresh was left
        self.last_round_tried=set()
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
        self.refuge_attempted_targets=set()
        self.refuge_check_time=-math.inf
        self.refuge_route_since=None
        self.refuge_target=None
        self.logical_best_distance=math.inf
        self.logical_progress_time=None
        self.proactive_backoffs=0
        self.body_refuge_releases=0
        self.last_passage_plan=-math.inf
        self.passage_velocity=None
        self.footprint_passage_steps=0
        self.passage=FootprintPassage()
        self.passage_goal=None
        self.guard_blocked=False
        self.guard_veto_times=[]
        self.last_guard_veto=None
        self.kept_after_veto=0
        self.passage_progress_anchor=None
        self.motion_progress=MotionProgress()
        self.translation_progress_time=None
        self.encoder_progress_time=None
        self.arrived_since=None
        self.strategy = strategy
        self.tour_rank = None
        self.threshold = threshold_c
        self.repeats = repeats
        self.period = sample_period_s
        self.timeout = timeout_s
        self.prefer_static_clearance = prefer_static_clearance
        self.radius = radius_m
        self.dynamic_hits = {}
        self.free = self._inflate(~grid.free)
        self.clearance_map=distance_transform_edt(np.pad(grid.free,1,constant_values=False))[1:-1,1:-1]*grid.resolution
        self.home = self.cell(start_pose[:2])
        self.home_position=np.asarray(start_pose[:2],dtype=float).copy()
        escape=self.escape_path(self.home,set()) if allow_start_margin else []
        marginal=bool(escape)
        if not isinstance(allow_body_start, bool):
            raise ValueError('Body-start permission must be boolean')
        # Exploration may be in a body-safe passage whose circular margins
        # overlap. This only permits constructing its navigation helper;
        # executable commands still require the full-body and live guards.
        body_start=allow_body_start and known_footprint(grid,start_pose[:2],start_pose[2])
        if not self.is_free(self.home) and not marginal and not body_start:
            raise ValueError('Inspection start is not clear of occupied/unknown space')
        anchor=escape[-1] if marginal else self.home
        reachable = self.reachable_from(anchor)
        if not isinstance(refine_rounds,int) or refine_rounds<0:
            raise ValueError('Refinement rounds must be a nonnegative integer')
        if not math.isfinite(reading_sd_c) or reading_sd_c<=0:
            raise ValueError('Temperature reading sd must be positive and finite')
        if not math.isfinite(extra_point_budget_s) or extra_point_budget_s<=0:
            raise ValueError('Extra point budget must be positive and finite')
        if not math.isfinite(en_route_spacing_m) or en_route_spacing_m<=0:
            raise ValueError('En-route reading spacing must be positive and finite')
        self.reachable = reachable
        stride = max(1, math.ceil(spacing_m / grid.resolution))
        covered = self.under_furniture()
        candidates = [p for p in reachable
                      if p[0] % stride == 0 and p[1] % stride == 0 and not covered[p[1], p[0]]]
        self.snapped = self.snap_to_reachable(stride, candidates) if snap_margin else []
        candidates = sorted(candidates + self.snapped,
                            key=lambda p: (p[1], p[0] if (p[1] // stride) % 2 == 0 else -p[0]))
        self.candidates = tuple(candidates or [anchor])
        self.remaining = list(self.candidates)
        self.refine_rounds = refine_rounds
        self.refine_round = 0
        self.refine_done = False
        self.refinement_cells = []
        self.reading_sd = reading_sd_c
        self.visited = set()
        # readings taken while driving between points: one per en_route_spacing_m
        # travelled. They only feed the temperature map and refinement; a
        # hotspot is still confirmed only by stopping and reading at a point
        self.en_route_enabled = en_route_readings
        self.en_route_spacing = en_route_spacing_m
        self.en_route = []
        # snapped and refinement points are best effort: the map can show free
        # floor where the robot can't go (a shelf below the lidar plane), so
        # each gets a time budget and is dropped if that runs out or the
        # robot stops getting closer; only a grid point can fail the mission
        self.extra_points = set(self.snapped)
        self.extra_budget = extra_point_budget_s
        self.extra_spent = {}
        self.extra_clock = (None, 0.)
        self.abandoned = []
        self.samples = []
        self.hotspots = []
        # neighbouring grid points over one hot patch are a spacing apart, so
        # they have to link at a bit more than that to stay one cluster
        self.hotspot_link = 1.5 * spacing_m
        self.state = 'inspecting'
        self.target = None
        self.path = []
        self.path_anchor = None
        self.dynamic = {}
        self.blocked_since = None
        self.blocked_by_guard = False
        self.readings = []
        self.reading_positions = []
        self.last_sample_time = -math.inf
        self.last_plan = -math.inf
        self.started = None
        self.last_pose = None
        self.distance = 0.0
        self.last_odometry = None
        self.reason = None
        self.progress_time = None
        self.best_distance = math.inf
        self.arrival_radius = max(.12, grid.resolution * .8)
        # This is an estimated-pose stopping tolerance, not physical accuracy.
        # Keep margin for localisation error inside the independent 0.35 m
        # physical return criterion; do not stop at the sampling tolerance.
        self.return_radius=.08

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

    def snap_to_reachable(self, stride, chosen):
        """Grid points that land on open floor inside the wall margin would be
        dropped, leaving no point near a wall or partition. Move each to the
        nearest reachable cell within half a stride, preferring one off the
        edge of the margin, unless a point already covers that spot.

        Cells near small isolated obstacles are left out. Those are usually
        the posts of a shelf or table, and the lidar can't see the low parts
        between them: in the Webots runs a snapped cell under the shelf
        looked like free floor and the robot kept driving into the bottom
        board trying to reach it."""
        reach = stride // 2
        free = self.grid.free
        near_post = self.near_small_obstacles()
        taken = list(chosen)
        added = []
        for y in range(0, self.grid.height, stride):
            for x in range(0, self.grid.width, stride):
                if (x, y) in self.reachable or not free[y, x]:
                    continue
                # nearest cell off the edge of the margin if there is one,
                # else the nearest reachable one
                near = [(not self.comfortable((x+dx, y+dy)), math.hypot(dx, dy), (x+dx, y+dy))
                        for dy in range(-reach, reach+1) for dx in range(-reach, reach+1)
                        if (x+dx, y+dy) in self.reachable and not near_post[y+dy, x+dx]]
                if not near:
                    continue
                cell = min(near)[2]
                if all(math.dist(cell, p) >= stride / 2 for p in taken):
                    taken.append(cell)
                    added.append(cell)
        return added

    def record_en_route(self, pose, temperature, now):
        if not self.en_route_enabled or temperature is None or not math.isfinite(temperature):
            return
        if self.en_route and math.dist(self.en_route[-1]['position_m'], pose[:2]) < self.en_route_spacing:
            return
        self.en_route.append({'position_m':[float(pose[0]),float(pose[1])],
                              'readings_c':[float(temperature)],'time_s':now})

    def map_inputs(self):
        """Stops first, then the en-route readings, all as map samples."""
        return self.samples + [dict(r, mean_c=r['readings_c'][0]) for r in self.en_route]

    def near_small_obstacles(self, max_cells=4, within_m=.8):
        """Cells within within_m of an occupied blob of at most max_cells
        cells, like a post, as opposed to a wall."""
        blobs, _ = label(self.grid.occupied, structure=np.ones((3, 3)))
        sizes = np.bincount(blobs.ravel())
        small = (blobs > 0) & (sizes[blobs] <= max_cells)
        if not small.any():
            return small
        return distance_transform_edt(~small) * self.grid.resolution <= within_m

    def under_furniture(self, max_cells=4, span_m=1.6):
        """Cells between two posts that stand within span_m of each other.

        The lidar sees the posts of a shelf or table but not a board at
        another height, so the map shows free floor between them. In Webots a
        grid point between the shelf posts could never be reached: the robot
        circled in front of the shelf until the mission timed out."""
        covered = np.zeros(self.grid.occupied.shape, dtype=bool)
        blobs, count = label(self.grid.occupied, structure=np.ones((3, 3)))
        sizes = np.bincount(blobs.ravel())
        posts = [i for i in range(1, count+1) if sizes[i] <= max_cells]
        if len(posts) < 2:
            return covered
        centres = np.array(center_of_mass(self.grid.occupied, blobs, posts))
        for a, b in cKDTree(centres).query_pairs(span_m / self.grid.resolution):
            steps = 2 * math.ceil(np.linalg.norm(centres[a] - centres[b])) + 1
            rows, cols = np.rint(np.linspace(centres[a], centres[b], steps)).astype(int).T
            covered[rows, cols] = True
        if not covered.any():
            return covered
        # the body must clear the board, so widen each line by the robot radius
        return distance_transform_edt(~covered) * self.grid.resolution <= self.radius

    def comfortable(self, cell):
        """Reachable with all eight neighbours reachable too, so not right on
        the edge of the wall margin, where the robot often can't settle."""
        x, y = cell
        return all((x+dx, y+dy) in self.reachable for dx in (-1, 0, 1) for dy in (-1, 0, 1))

    def local_heat_map(self, with_sd):
        """Temperature map around the warm samples, or None if none is warm.

        Hotspots can only be near warm samples, so the map covers just those
        and their neighbours. On a factory-sized run this keeps it to a
        fraction of a second instead of a minute.
        """
        from temperature_mapping.heat_map import build_heat_map, NEIGHBOURHOOD
        inputs = self.map_inputs()
        if not inputs:
            return None
        xy = np.array([s['position_m'] for s in inputs])
        mean = np.array([s['mean_c'] for s in inputs])
        ambient = float(np.median(mean))
        warm = xy[mean >= ambient + 1.]
        if not len(warm):
            return None
        gap = np.hypot(xy[:, None, 0] - warm[None, :, 0], xy[:, None, 1] - warm[None, :, 1]).min(1)
        near = gap <= NEIGHBOURHOOD
        local = [s for s, keep in zip(inputs, near) if keep]
        (x0, y0), (x1, y1) = xy[near].min(0) - 1., xy[near].max(0) + 1.
        return build_heat_map(local, (x0, x1, y0, y1), self.grid.resolution / 2, self.reading_sd,
                              ambient=ambient, with_sd=with_sd)

    def refinement_targets(self):
        """After the grid, cells where the temperature map says a hotspot may
        be but no sample has confirmed it (temperature_mapping/refine.py)."""
        from temperature_mapping.refine import refinement_points
        heat = self.local_heat_map(with_sd=True)
        if heat is None:
            return []
        xy = np.array([s['position_m'] for s in self.samples])
        confirmed = [s['position_m'] for s in self.samples if s['confirmed_above_threshold']]

        # off the edge of the margin if possible, else anywhere reachable
        points = refinement_points(heat, xy, confirmed, self.threshold,
                                   lambda px, py: self.comfortable(self.cell((px, py))))
        if not points:
            points = refinement_points(heat, xy, confirmed, self.threshold,
                                       lambda px, py: self.cell((px, py)) in self.reachable)
        cells = []
        for point in points:
            cell = self.cell(point)
            if cell not in self.visited and cell not in self.remaining and cell not in cells:
                cells.append(cell)
        return cells

    def map_hotspots(self):
        """Hotspots in the temperature map of the samples, in the map frame."""
        heat = self.local_heat_map(with_sd=False)
        if heat is None:
            return [], None
        return heat.hotspots(self.threshold), heat.length_scale

    def map_summary(self):
        # a failed fit, or a copy of the code without temperature_mapping/,
        # must not stop the mission result being saved
        try:
            hotspots, length = self.map_hotspots()
        except (ImportError, ValueError, np.linalg.LinAlgError) as error:
            return {'map_hotspots':None,'map_error':str(error)}
        return {'map_hotspots':hotspots,'map_length_scale_m':length}

    def cell(self, xy):
        return tuple(map(int, np.floor((np.asarray(xy)-self.grid.origin)/self.grid.resolution)))

    def xy(self, cell):
        return self.grid.origin + (np.asarray(cell)+.5)*self.grid.resolution

    def goal_point(self,cell):
        if self.state=='returning' and cell==self.home:return np.asarray(self.home_position)
        return self.xy(cell)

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

    def reachable_from(self, anchor):
        # A legal diagonal always has a cardinal route through either side.
        # Four-connected labels therefore match the static planner's component.
        if not self.is_free(anchor):
            return set()
        regions, _ = label(self.free)
        x, y = anchor
        ys, xs = np.nonzero(regions == regions[y, x])
        return set(zip(xs.tolist(), ys.tolist()))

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
                if self.prefer_static_clearance and self.clearance_map[dest[1],dest[0]] < self.radius + self.grid.resolution:
                    step *= 2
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
            # The low lidar and the sonars sometimes graze the robot's own body.
            if pioneer_clearance(bx,by) <= 0:
                continue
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

    def raw_guide(self,start,goal):
        """Known-cell centreline guidance only, never an executable body path.

        A valid body manoeuvre can end inside the conservative circular
        inflation margin. Do not require that same circular planner to approve
        recovery before asking the full body planner to find a route.
        """
        def free(cell):
            x,y=cell
            return 0<=x<self.grid.width and 0<=y<self.grid.height and self.grid.free[y,x]
        if not free(start) or not free(goal):return []
        queue=[(math.dist(start,goal),0,start)];costs={start:0};previous={}
        for _ in range(10000):
            if not queue:break
            _,cost,cell=heapq.heappop(queue)
            if cost!=costs.get(cell):continue
            if cell==goal:
                path=[cell]
                while cell!=start:cell=previous[cell];path.append(cell)
                return path[::-1]
            x,y=cell
            for dest in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                new=cost+1
                if not free(dest) or new>=costs.get(dest,math.inf):continue
                costs[dest]=new;previous[dest]=cell
                heapq.heappush(queue,(new+math.dist(dest,goal),new,dest))
        return []

    def nearest_by_route(self, pose, candidates):
        """The candidate with the shortest drivable route from the robot."""
        straight = min(candidates, key=lambda cell: math.dist(self.xy(cell), pose[:2]))
        escape = self.escape_path(self.cell(pose[:2]), set())
        if not escape:
            return straight
        wanted = set(candidates)
        queue, costs = [(0., escape[-1])], {escape[-1]: 0.}
        while queue:
            cost, cell = heapq.heappop(queue)
            if cost > costs[cell]:
                continue
            if cell in wanted:
                return cell
            for dest, step in self.neighbours(cell, set()):
                if cost + step < costs.get(dest, math.inf):
                    costs[dest] = cost + step
                    heapq.heappush(queue, (cost + step, dest))
        return straight

    def route_distances(self, cells):
        """Shortest drivable distances (m) between cells on the inflated map."""
        free = self.free
        h, w = free.shape
        index = -np.ones((h, w), dtype=int)
        ys, xs = np.nonzero(free)
        index[ys, xs] = np.arange(len(ys))
        rows, cols, steps = [], [], []
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            x2, y2 = xs + dx, ys + dy
            ok = (x2 >= 0) & (x2 < w) & (y2 >= 0) & (y2 < h)
            ok[ok] &= free[y2[ok], x2[ok]]
            if dx and dy:
                # Same corner rule as neighbours(): no cutting past a blocked cell.
                ok[ok] &= free[ys[ok], x2[ok]] & free[y2[ok], xs[ok]]
            rows.append(index[ys[ok], xs[ok]])
            cols.append(index[y2[ok], x2[ok]])
            steps.append(np.full(int(ok.sum()), math.hypot(dx, dy) * self.grid.resolution))
        graph = coo_matrix((np.concatenate(steps), (np.concatenate(rows), np.concatenate(cols))),
                           shape=(len(ys), len(ys))).tocsr()
        # A cell outside the inflated free space (the start margin) uses the
        # nearest free cell; the drive there is short and planned as usual.
        _, (iy, ix) = distance_transform_edt(~free, return_indices=True)
        nodes = [index[iy[y, x], ix[y, x]] for x, y in cells]
        distances = dijkstra(graph, directed=False, indices=nodes)[:, nodes]
        distances[~np.isfinite(distances)] = 1e4
        return distances

    def tour_order(self, start, cells, end=None, max_passes=50):
        """One visit order for all cells, planned before the first move.

        Nearest-by-route builds a first order, then 2-opt reverses stretches
        while that shortens the whole drive, which ends at `end` (home) or
        back at the start. Offline on the layout1 map this cut the drive
        about 9% against picking the nearest point each time."""
        if not cells:
            return []
        last = len(cells) + 1
        distances = self.route_distances([start] + list(cells) + [start if end is None else end])
        left = set(range(1, last))
        tour, current = [0], 0
        while left:
            current = min(left, key=lambda j: (distances[current, j], j))
            left.discard(current)
            tour.append(current)
        tour = np.array(tour + [last])
        for _ in range(max_passes):
            improved = False
            for a in range(1, len(tour) - 2):
                before, first = tour[a - 1], tour[a]
                ends, afters = tour[a + 1:-1], tour[a + 2:]
                gain = (distances[before, first] + distances[ends, afters]
                        - distances[before, ends] - distances[first, afters])
                best = int(np.argmax(gain))
                if gain[best] > 1e-6:
                    tour[a:a + best + 2] = tour[a:a + best + 2][::-1]
                    improved = True
            if not improved:
                break
        return [cells[i - 1] for i in tour[1:-1]]

    def choose_target(self, pose, candidates=None):
        candidates=self.remaining if candidates is None else candidates
        candidates=self.queue_order(candidates)
        if self.strategy == 'tour':
            if self.tour_rank is None:
                order = self.tour_order(self.cell(pose[:2]), list(self.remaining), self.home)
                self.tour_rank = {cell: i for i, cell in enumerate(order)}
            planned = [cell for cell in candidates if cell in self.tour_rank]
            if planned:
                return min(planned, key=self.tour_rank.get)
        if self.strategy in ('route', 'tour'):
            return self.nearest_by_route(pose, candidates)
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
        point = self.goal_point(path[0])
        for cell in path[1:]:
            candidate = self.goal_point(cell)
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

    def begin_holding(self,retreat,pose,now):
        current=self.cell(pose[:2])
        self.holding_cell=retreat[-1]
        self.refuge_attempted_targets={self.target}
        self.reset_passage()
        shelter=(self.clearance_map[self.holding_cell[1],self.holding_cell[0]]
                 -self.clearance_map[current[1],current[0]]>=.25)
        lateral=self.lateral_refuge(current,self.holding_cell)
        self.holding_budget=25. if shelter or lateral else 15.
        self.shelter_backoffs+=int(shelter)
        self.lateral_backoffs+=int(lateral)
        self.holding_started=now
        self.hold_until=None
        self.holding_clear_since=None
        self.refuge_route_since=None
        self.backoffs+=1
        self.backoffs_since_sample+=1
        return self.drive_path(retreat,pose)

    def proactive_refuge(self,pose,now):
        """Yield before a staging body route closes an available safe retreat.

        A temporary body route can stay active while a moving obstacle blocks
        the complete circular route. Check sustained live blockage independently
        of that staging route, using the same mapped refuges and backoff budget.
        """
        key=(self.state,self.target)
        if key!=self.refuge_target:
            self.refuge_target=key
            self.refuge_route_since=None
            self.logical_best_distance=math.dist(pose[:2],self.goal_point(self.target))
            self.logical_progress_time=now
        distance=math.dist(pose[:2],self.goal_point(self.target))
        if distance<self.logical_best_distance-.08:
            self.logical_best_distance=distance
            self.logical_progress_time=now
        if not self.dynamic_hits or self.backoffs_since_sample>=self.max_backoffs:
            self.refuge_route_since=None
            return None
        if now-self.refuge_check_time<.5:return None
        self.refuge_check_time=now
        current=self.cell(pose[:2])
        if (self.plan(current,self.target,set(self.dynamic)) or
                not self.plan(current,self.target,set())):
            self.refuge_route_since=None
            return None
        if self.refuge_route_since is None:self.refuge_route_since=now
        if now-self.refuge_route_since<3.:return None
        # An unavailable circular path alone does not invalidate a productive
        # body route. Yield only after measured translation and new turn
        # extent both stop progressing; map corrections cannot reset this.
        encoder_stalled=(self.encoder_progress_time is not None and now-self.encoder_progress_time>=2.)
        translation_stalled=(self.translation_progress_time is not None
                             and now-self.translation_progress_time>=2.)
        # A detour can increase goal distance while the body still advances.
        # Logical nonprogress must not preempt that productive translation.
        goal_stalled=(self.logical_progress_time is not None and now-self.logical_progress_time>=30.
                      and translation_stalled)
        if not encoder_stalled and not goal_stalled:return None
        retreat=self.holding_path(current,set(self.dynamic))
        if not retreat:return None
        self.proactive_backoffs+=1
        return self.begin_holding(retreat,pose,now)

    def advance_path(self,path,pose):
        """Project a corrected pose onto its route without chasing past cells."""
        current=self.cell(pose[:2])
        if current in path:
            del path[:path.index(current)]
            self.path_anchor=current
        while len(path)>1 and (path[0]==current or
                math.dist(pose[:2],self.xy(path[0]))<self.arrival_radius):
            path.pop(0)

    def passage_candidates(self,pose,goal):
        """Retain the sampling goal while considering clear staging poses.

        A moving obstacle may occupy the goal itself. A body route must then
        finish at a clear temporary pose, rather than repeatedly trying to
        plan a collision-free footprint inside the observed obstacle.
        """
        yield goal
        if not self.dynamic_hits:return
        direction=np.asarray(goal)-pose[:2]
        length=float(np.linalg.norm(direction))
        if length<.1:return
        direction/=length
        choices=[]
        cx,cy=self.cell(pose[:2]);radius=math.ceil(2.8/self.grid.resolution)
        xa,ya=max(0,cx-radius),max(0,cy-radius)
        for yy,xx in np.argwhere(self.free[ya:cy+radius+1,xa:cx+radius+1]):
            y,x=int(yy+ya),int(xx+xa)
            cell=(int(x),int(y));point=self.xy(cell)
            delta=point-pose[:2];distance=float(np.linalg.norm(delta))
            if not .6<=distance<=2.8 or float(delta@direction)<.2:continue
            separation=min(math.dist(cell,hit)*self.grid.resolution for hit in self.dynamic_hits)
            if separation<1.:continue
            choices.append((math.dist(point,goal)+.2*distance,point))
        selected=[]
        for _,point in sorted(choices,key=lambda item:item[0]):
            if any(math.dist(point,p)<.6 for p in selected):continue
            selected.append(point)
            yield point
            if len(selected)==3:break

    def drive_path(self,path,pose):
        self.advance_path(path,pose)
        point=self.waypoint(path,pose,set(self.dynamic))
        error=math.atan2(point[1]-pose[1],point[0]-pose[0])-pose[2]
        error=math.atan2(math.sin(error),math.cos(error))
        speed = min(self.linear_speed, math.dist(pose[:2], point)*.8) if abs(error)<.25 else 0.
        angular = max(-self.angular_speed, min(self.angular_speed, error*1.5))
        # A clear grid route can still require an unsafe turn from its margin.
        limits = map_escape_limits(self.grid, pose[:2], pose[2])
        if not known_command(self.grid, pose, speed, angular, pose, limits):
            # Once the body overlaps a cell the map cannot vouch for, no
            # command passes that check and the robot would wait forever.
            # Back out of the overlap first; the live guard still checks it.
            return escape_move(self.grid, pose, speed, angular, limits)
        return speed, angular

    def refuge_body_route(self,pose,ranges,angles,now,odometry,allow_reverse,allow_planned_turn=False):
        """Validate an executable full-body route before leaving a refuge.

        A circular grid may stay disconnected in a narrow passage even when
        the existing SE(2) body planner can move safely. Retain the logical
        measurement target, map constraints and independent live drive guard.
        Clearance-only turns do not qualify as a release route.
        """
        if now-self.last_passage_plan<.5:
            return bool(self.passage.path and self.passage_velocity is not None)
        self.last_passage_plan=now
        # While stationary, recertify the full route with fresh observations.
        # A follower's next-step check alone cannot certify its far end.
        self.passage.reset()
        self.passage_velocity=None
        current=self.cell(pose[:2])
        guide=self.plan(current,self.target,set()) or self.raw_guide(current,self.target)
        if not guide:return False
        goal=self.goal_point(self.target)
        for cell in guide:
            if math.dist(pose[:2],self.xy(cell))>2.2:break
            goal=self.goal_point(cell)
        for candidate in self.passage_candidates(pose,goal):
            # A temporary pose qualifies only with a live-clear global suffix.
            # Reaching a staging prefix alone is not a route to the real goal.
            if (math.dist(candidate,self.goal_point(self.target))>1e-8 and
                    not self.plan(self.cell(candidate),self.target,set(self.dynamic))):
                continue
            self.passage_goal=candidate
            self.passage_velocity=self.passage.update(self.grid,pose,ranges,angles,candidate,
                self.linear_speed,self.angular_speed,odometry,allow_reverse,
                allow_clearance_turn=False,allow_planned_turn=allow_planned_turn)
            if self.passage.path and self.passage_velocity is not None:return True
        return False

    def defer_refuge_target(self,pose,now):
        """Do reachable mandatory work while a refuge exit target is blocked."""
        if self.state!='inspecting' or self.hold_until is None or now-self.hold_until<3.:
            return False
        # A pre-refuge deferral can have exhausted the ordinary per-sample
        # budget before the obstacle moved. Fresh refuge observations can
        # justify another target, but each target gets at most one attempt
        # during this refuge stay. Never reset ordinary deferral counters.
        self.refuge_attempted_targets.add(self.target)
        choices=[cell for cell in self.remaining
                 if cell not in self.refuge_attempted_targets and cell not in self.blocked_candidates]
        current=self.cell(pose[:2])
        while choices:
            alternative=self.choose_target(pose,choices)
            route=self.plan(current,alternative,set(self.dynamic))
            if route:
                # Retain the original target and every sampling requirement.
                # The ordinary two-second refuge release gate will certify
                # this new route on later observations before any movement.
                self.count_deferral(self.target)
                self.blocked_candidates[self.target]=now+30.
                self.target,self.path=alternative,route
                self.refuge_attempted_targets.add(alternative)
                self.reset_passage()
                self.path_anchor=current
                self.target_deferrals+=1
                self.deferrals_since_sample+=1
                self.holding_clear_since=None
                self.arrived_since=None
                self.readings,self.reading_positions=[],[]
                self.progress_time,self.best_distance=now,math.inf
                return True
            choices.remove(alternative)
        return False

    def checked_passage_velocity(self,pose,ranges,angles,odometry):
        """Recheck cached movement on every tick without repeating route search."""
        if self.passage_velocity is None:return 0.,0.
        self.passage.current_pose=tuple(map(float,pose))
        tracked=pose
        if self.passage.anchor_odometry is not None and odometry is not None:
            tracked=compose(self.passage.anchor_pose,between(self.passage.anchor_odometry,odometry))
        self.passage.tracking_pose=tuple(map(float,tracked))
        if not self.passage.safe_command(self.grid,tracked,ranges,angles,*self.passage_velocity):
            self.reset_passage(retry=False)
            return 0.,0.
        return self.passage_velocity

    def update(self, pose, ranges, angles, temperature, now, odometry=None, allow_reverse=False):
        # A veto describes the previous command, not every future route.
        # Consume it once so an idle replan/target change cannot latch it.
        # The controller still guards every new command against live scans.
        guard_blocked,self.guard_blocked=self.guard_blocked,False
        if self.started is None:
            self.started = now
        # Distance comes from wheel odometry when the controller passes it:
        # summing the estimate also adds every small jump the filter makes when
        # a scan corrects it, which counted 4-13% too much on full runs.
        if odometry is not None:
            if self.last_odometry is not None:
                self.distance += math.dist(self.last_odometry[:2],odometry[:2])
            self.last_odometry = tuple(odometry)
        elif self.last_pose is not None:
            self.distance += math.dist(self.last_pose[:2],pose[:2])
        self.last_pose = tuple(pose)
        if self.state in ('complete','incomplete','cancelled'):
            return 0.0,0.0
        self.observe_navigation_motion(odometry if odometry is not None else pose,now)
        turn_stalled=self.turn_stalled(now,guard_blocked)
        # A veto with no other in the last 2 s, see the deferral below.
        lone_veto=guard_blocked and (self.last_guard_veto is None or now-self.last_guard_veto>2.)
        if guard_blocked:
            self.last_guard_veto=now
        if now-self.started > self.timeout:
            self.state,self.reason = 'incomplete','mission_timeout'
            return 0.0,0.0
        self.record_en_route(pose, temperature, now)
        self.observe_obstacles(pose,ranges,angles,now)
        self.blocked_candidates={cell:until for cell,until in self.blocked_candidates.items() if until>now}
        if guard_blocked and self.target is not None:
            self.blocked_candidates[self.target]=now+30.
        if self.holding_cell is not None:
            if math.dist(pose[:2],self.xy(self.holding_cell))<self.arrival_radius:
                if self.hold_until is None:self.hold_until=now+3.
                if now<self.hold_until:return 0.,0.
                route=self.plan(self.cell(pose[:2]),self.target,set(self.dynamic))
                body_route=(not route and self.refuge_body_route(pose,ranges,angles,now,odometry,allow_reverse,turn_stalled))
                if not route and not body_route:
                    self.holding_clear_since=None
                    if self.defer_refuge_target(pose,now):return 0.,0.
                elif self.holding_clear_since is None:
                    self.holding_clear_since=now
                if self.holding_clear_since is None or now-self.holding_clear_since<2.:
                    if now-self.hold_until>self.dynamic_wait:
                        self.state,self.reason='incomplete','holding_route_timeout'
                    return 0.,0.
                self.holding_cell,self.hold_until=None,None
                self.holding_clear_since=None
                if body_route:
                    self.body_refuge_releases+=1
                else:
                    self.reset_passage()
                self.blocked_since=None
                self.logical_progress_time=now
                self.logical_best_distance=math.dist(pose[:2],self.goal_point(self.target))
                self.refuge_route_since=None
                self.progress_time,self.best_distance=now,math.inf
            else:
                path=self.plan(self.cell(pose[:2]),self.holding_cell,set(self.dynamic))
                if path and now-self.holding_started<self.holding_budget:
                    grid_command = self.drive_path(path, pose)
                    if guard_blocked or self.passage.path or grid_command == (0., 0.):
                        self.passage_goal=self.xy(self.holding_cell)
                        command=self.passage.update(self.grid,pose,ranges,angles,self.passage_goal,
                            self.linear_speed,self.angular_speed,odometry,allow_reverse)
                        if command is not None:
                            self.footprint_passage_steps+=1
                            return command
                    return grid_command
                self.holding_cell=None
                self.reset_passage()
        if self.target is None:
            self.reset_passage()
            if (not self.remaining and self.state == 'inspecting' and not self.refine_done
                    and self.refine_round < self.refine_rounds):
                extra = self.refinement_targets()
                if extra:
                    self.refine_round += 1
                    self.refinement_cells += extra
                    self.extra_points.update(extra)
                    self.remaining += extra
                else:
                    self.refine_done = True
            if self.remaining:
                self.target = self.choose_target(pose)
            else:
                self.state,self.target = 'returning',self.home
            self.path,self.readings,self.reading_positions = [],[],[]
            self.arrived_since=None
            self.progress_time,self.best_distance = now,math.inf
        point = self.goal_point(self.target)
        target_distance = math.dist(pose[:2],point)
        arrival_radius=self.return_radius if self.state=='returning' else self.arrival_radius
        if self.extra_point_overdue(self.target in self.extra_points and target_distance >= arrival_radius, now):
            self.abandon_extra_point()
            return 0.0, 0.0
        if target_distance < arrival_radius:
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
            # A stopped robot cannot make sampling progress without a live
            # finite reading. Bound this wait separately from the hours-long
            # factory mission, retaining all unfinished measurement targets.
            last_reading = max(self.arrived_since + self.settle_s, self.last_sample_time)
            if now-last_reading > max(self.temperature_timeout_s, 2*self.period):
                self.state, self.reason = 'incomplete', 'temperature_unavailable'
                return 0., 0.
            if len(self.readings) >= self.repeats:
                confirmed = all(t >= self.threshold for t in self.readings)
                measured_position = np.mean(self.reading_positions,axis=0).tolist()
                record = {'position_m':measured_position,'target_position_m':point.tolist(),'estimated_pose_m_rad':list(pose),
                          'readings_c':self.readings[:], 'mean_c':sum(self.readings)/len(self.readings),
                          'confirmed_above_threshold':confirmed,'time_s':now,
                          'distance_estimated_m':self.distance,
                          'refinement':self.target in self.refinement_cells}
                self.samples.append(record)
                self.backoffs_since_sample=0
                self.deferrals_since_sample=0
                if confirmed:
                    self.hotspots = hotspot_clusters(self.samples, self.hotspot_link)
                self.remaining.remove(self.target)
                self.visited.add(self.target)
                self.target,self.path = None,[]
            return 0.0,0.0
        if self.arrived_since is not None:
            self.arrived_since=None
            self.readings,self.reading_positions=[],[]
        refuge=self.proactive_refuge(pose,now)
        if refuge is not None:return refuge
        # Keep a committed pose route until it finishes or current sensor/map
        # checks reject it. A briefly reopened circular route must not cancel
        # the side-step half way through a narrow passage.
        if self.passage.path:
            if now-self.last_passage_plan>=.128:
                self.last_passage_plan=now
                self.passage_velocity=self.passage.update(self.grid,pose,ranges,angles,
                    self.passage_goal,self.linear_speed,self.angular_speed,odometry,allow_reverse,
                            allow_planned_turn=turn_stalled)
            if self.passage_velocity is not None:
                self.record_passage_progress(pose,odometry,now)
                if target_distance<self.best_distance-.04:
                    self.best_distance,self.progress_time=target_distance,now
                if self.no_progress(now):return 0.,0.
                self.blocked_since=None
                self.footprint_passage_steps+=1
                return self.checked_passage_velocity(pose,ranges,angles,odometry)
            self.reset_passage(retry=False)
        current = self.cell(pose[:2])
        if (not self.path or now-self.last_plan > .5 or
                (current!=self.path_anchor and current not in self.path)):
            self.path = self.plan(current,self.target,set(self.dynamic))
            self.path_anchor=current
            self.last_plan = now
        # Live/grid boundary changes can alternate the global waypoint while
        # every individual turn remains guard-safe. Commit a body route after
        # sustained turning without translation instead of chasing new turns.
        if guard_blocked or turn_stalled:self.path=[]
        grid_command = self.drive_path(self.path, pose) if self.path else None
        if grid_command == (0., 0.):
            self.path = []
        if not self.path:
            static_path=self.plan(current,self.target,set())
            guide_path=static_path or self.raw_guide(current,self.target)
            # A single guard veto while the live route to the target is still
            # open is not a reason to leave it: in final2_noise a W03 aisle
            # point was dropped this way 0.4 m short of it after returns
            # inside the body outline. Try the body planner below instead;
            # a second veto soon after, or a blocked route, defers as before.
            keep_target=(lone_veto and not turn_stalled
                         and bool(self.plan(current,self.target,set(self.dynamic))))
            if keep_target:
                self.kept_after_veto+=1
            if (static_path and not turn_stalled and not keep_target and grid_command != (0., 0.)
                    and self.state=='inspecting' and self.deferrals_since_sample<max(1,len(self.remaining)-1)):
                # A transient obstacle may cover the next sampling point.
                # Visit another reachable candidate, retaining every deferred
                # point and its original sampling requirement for a later try.
                choices=[p for p in self.remaining if p!=self.target and p not in self.blocked_candidates]
                while choices:
                    alternative=self.choose_target(pose,choices)
                    candidate_path=self.plan(current,alternative,set(self.dynamic))
                    if candidate_path:
                        self.count_deferral(self.target)
                        self.target,self.path=alternative,candidate_path
                        self.reset_passage()
                        self.path_anchor=current
                        self.target_deferrals+=1
                        self.deferrals_since_sample+=1
                        self.blocked_since=None
                        self.progress_time,self.best_distance=now,math.inf
                        self.arrived_since=None
                        self.readings,self.reading_positions=[],[]
                        return 0.,0.
                    choices.remove(alternative)
            # Complete accessible measurements before attempting a narrow
            # passage or a temporary staging pose for a blocked measurement.
            if guide_path:
                if now-self.last_passage_plan>=.5:
                    self.last_passage_plan=now
                    goal=point
                    for cell in guide_path:
                        if math.dist(pose[:2],self.xy(cell))>2.2:break
                        goal=point if cell==self.target else self.xy(cell)
                    self.passage_velocity=None
                    for candidate in self.passage_candidates(pose,goal):
                        self.passage_goal=candidate
                        self.passage_velocity=self.passage.update(self.grid,pose,ranges,angles,
                            candidate,self.linear_speed,self.angular_speed,odometry,allow_reverse,
                            allow_clearance_turn=False,allow_planned_turn=turn_stalled)
                        if self.passage_velocity is not None:break
                    # A small clearance improvement is a last resort, not a
                    # complete route. Check every staging route before turning.
                    if self.passage_velocity is None:
                        self.passage_velocity=self.passage.clearance_turn(
                            self.grid,pose,ranges,angles,self.angular_speed)
                if self.passage_velocity is not None:
                    self.record_passage_progress(pose,odometry,now)
                    if target_distance<self.best_distance-.04:
                        self.best_distance,self.progress_time=target_distance,now
                    if self.no_progress(now):return 0.,0.
                    self.blocked_since=None
                    self.footprint_passage_steps+=1
                    return self.checked_passage_velocity(pose,ranges,angles,odometry)
            if self.blocked_since is None:
                self.blocked_since = now
                self.blocked_by_guard = guard_blocked
            if (static_path and now-self.blocked_since>.5
                  and self.backoffs_since_sample<self.max_backoffs):
                # A short staging prefix can end at the current grid cell.
                # Do not keep rotating towards that cell ahead of a needed
                # yielding retreat: it prevents both actors from making room.
                retreat=self.holding_path(current,set(self.dynamic))
                if retreat and (self.lateral_refuge(current,retreat[-1]) or now-self.blocked_since>3.):
                    return self.begin_holding(retreat,pose,now)
            # Repeated guard vetoes already ran against the 30 s progress
            # deadline before the stall was seen; waiting here must not
            # stretch that to the longer obstacle wait.
            if (turn_stalled and len(self.guard_veto_times)>=self.veto_stall_count
                    and self.no_progress(now)):return 0.,0.
            if (static_path and self.state=='inspecting' and self.target in self.parked
                    and now-self.blocked_since>20.):
                # Already put off again and again and still blocked. While
                # other points are waiting it goes back in the queue for a
                # later try; once nothing else is left it is recorded as
                # missed and the robot goes home instead of ending here.
                if self.retry_parked_later():
                    self.postpone_parked_target(now)
                else:
                    self.drop_parked_target()
                return 0.,0.
            if static_path:
                # A blocked destination must not stop us far from a doorway.
                # Follow only the contiguous live-clear prefix, retaining the
                # original logical target and all sampling requirements.
                prefix=[]
                for cell in static_path:
                    if cell!=current and not self.is_free(cell,self.dynamic):break
                    if prefix and cell not in dict(self.neighbours(prefix[-1],self.dynamic)):break
                    prefix.append(cell)
                if (not guard_blocked and len(prefix)>1 and math.dist(pose[:2],self.xy(prefix[-1]))>self.arrival_radius
                        and now-self.blocked_since<=self.dynamic_wait):
                    if target_distance<self.best_distance-.04:
                        self.best_distance=target_distance
                        self.blocked_since=now
                    return self.drive_path(prefix,pose)
            if now-self.blocked_since > (self.dynamic_wait if static_path else 15):
                # Never silently mark a blocked candidate as inspected.
                self.state,self.reason = 'incomplete',('dynamic_obstacle_timeout' if static_path else 'path_blocked')
            return 0.0,0.0
        if self.blocked_since is not None and not self.blocked_by_guard:
            # Waiting for an obstacle is not a navigation-progress failure.
            self.progress_time,self.best_distance=now,math.inf
        self.blocked_since = None
        self.reset_passage()
        # A legitimate detour can initially move away from the destination.
        # Measure progress along the planned route rather than Euclidean goal
        # distance, which previously timed out a moving robot around partitions.
        remaining_length = math.dist(pose[:2],self.xy(self.path[0])) + sum(
            math.dist(a,b)*self.grid.resolution for a,b in zip(self.path,self.path[1:]))
        if remaining_length < self.best_distance-.04:
            self.best_distance,self.progress_time = remaining_length,now
        if self.no_progress(now):return 0.0,0.0
        return grid_command

    def extra_point_overdue(self, heading_for_it, now):
        """Count only the time spent heading for a best-effort point against its budget."""
        cell, seen = self.extra_clock
        self.extra_clock = (self.target if heading_for_it else None, now)
        if not heading_for_it:
            return False
        if cell == self.target:
            self.extra_spent[cell] = self.extra_spent.get(cell, 0.) + now - seen
        return self.extra_spent.get(self.target, 0.) > self.extra_budget

    def abandon_extra_point(self):
        """Give up on the snapped or refinement point the robot is heading for."""
        self.remaining.remove(self.target)
        self.abandoned.append(self.target)
        self.target, self.path = None, []
        self.reset_passage()
        self.arrived_since = None
        self.readings, self.reading_positions = [], []

    def give_up_point(self, cell):
        if cell in self.remaining:
            self.remaining.remove(cell)
        if cell in self.parked:
            self.parked.remove(cell)
        self.abandoned.append(cell)

    def fresh_points_left(self, cell=None):
        """True while a point other than cell (default the target) has not been parked."""
        cell = self.target if cell is None else cell
        return any(c != cell and c not in self.parked for c in self.remaining)

    def retry_parked_later(self):
        """Should a stuck parked target go back in the queue instead of being dropped?

        Yes while fresh points are left. Once only parked points are left,
        each gets one more turn after the others before it is given up."""
        if self.fresh_points_left():
            return True
        if self.target in self.last_round_tried or not any(c != self.target for c in self.remaining):
            return False
        self.last_round_tried.add(self.target)
        return True

    def postpone_parked_target(self, now):
        """Leave a stuck parked point in the queue and go to another one first."""
        stuck = self.target
        self.blocked_candidates[stuck] = now + 30.
        others = [c for c in self.remaining if c != stuck]
        pose = self.last_pose or (*self.home_position, 0.)
        self.target = self.choose_target(pose, others)
        self.path = []
        self.reset_passage()
        self.blocked_since = None
        self.arrived_since = None
        self.readings, self.reading_positions = [], []
        self.progress_time, self.best_distance = now, math.inf

    def drop_parked_target(self):
        """Give up the parked point being tried and pick the next target."""
        self.give_up_point(self.target)
        self.target, self.path = None, []
        self.reset_passage()
        self.blocked_since = None
        self.arrived_since = None
        self.readings, self.reading_positions = [], []

    def queue_order(self, cells):
        """Leave parked points until nothing else is left to try."""
        fresh=[c for c in cells if c not in self.parked]
        return fresh or list(cells)

    def count_deferral(self, cell):
        """Park a point after a few deferrals and only give it up after a
        few more once it is all that is left.

        Every grid point is needed for acceptance, so a point that is blocked
        for now goes to the back of the queue rather than being dropped, and
        is only given up while every other point left is parked too."""
        self.deferral_counts[cell] = self.deferral_counts.get(cell, 0) + 1
        count = self.deferral_counts[cell]
        if count >= 2 * self.max_point_deferrals and not self.fresh_points_left(cell):
            self.give_up_point(cell)
        elif count >= self.max_point_deferrals and cell not in self.parked:
            self.parked.append(cell)

    def no_progress(self, now):
        """True once the robot has gone 30 s without getting closer.

        For a grid point or the way home that ends the mission. A best-effort
        point, or a grid point already parked after repeated deferrals, is
        dropped instead and the mission carries on with the rest."""
        if now - self.progress_time <= 30:
            return False
        if self.state == 'inspecting' and self.target in self.extra_points:
            self.abandon_extra_point()
        elif self.state == 'inspecting' and self.target in self.parked:
            if self.retry_parked_later():
                self.postpone_parked_target(now)
            else:
                self.drop_parked_target()
            self.progress_time = now
        else:
            self.state, self.reason = 'incomplete', 'no_navigation_progress'
        return True

    def resume_after_localisation(self, now, pose):
        """Keep completed work, discard stale routes, and collect fresh readings."""
        phase = getattr(self, '_localisation_resume_state', None)
        if self.state != 'paused_localisation' or phase not in ('inspecting', 'returning'):
            return False
        if self.started is not None and now-self.started > self.timeout:
            self.state, self.reason = 'incomplete', 'mission_timeout'
            return False
        self.state, self.reason = phase, None
        self.path, self.path_anchor = [], None
        self.reset_passage(retry=False)
        self.last_plan = -math.inf
        self.readings, self.reading_positions = [], []
        self.arrived_since = None
        self.last_sample_time = now
        self.last_pose = tuple(pose)
        self.motion_progress = MotionProgress()
        self.progress_time = self.translation_progress_time = now
        self.encoder_progress_time = now
        self.refuge_check_time = -math.inf
        self.refuge_route_since = self.refuge_target = None
        self.logical_best_distance = math.inf
        self.logical_progress_time = now
        self.best_distance = math.inf
        self.blocked_since = None
        self.guard_blocked = False
        self.holding_cell = self.holding_started = self.hold_until = self.holding_clear_since = None
        self.dynamic_hits.clear()
        self.dynamic.clear()
        self.blocked_candidates.clear()
        return True

    def cancel(self):
        self.reset_passage()
        self.state,self.reason = 'cancelled','manual_override'

    def reset_passage(self,retry=True):
        self.passage.reset()
        self.passage_velocity=None
        self.passage_goal=None
        self.passage_progress_anchor=None
        if retry:self.last_passage_plan=-math.inf

    def turn_stalled(self,now,guard_blocked):
        """True once the robot has turned in place for 8 s without moving off.

        Either it has swung through a wide arc, or the guard keeps vetoing its
        turns. Only vetoes since the last translation count."""
        since=self.translation_progress_time
        self.guard_veto_times=[t for t in self.guard_veto_times if t>=since]
        if guard_blocked:
            self.guard_veto_times.append(now)
        if now-since<=8.:
            return False
        return (self.motion_progress.turn_extent>self.turn_stall_extent
                or len(self.guard_veto_times)>=self.veto_stall_count)

    def record_passage_progress(self,pose,odometry,now):
        observed=tuple(odometry if odometry is not None else pose)
        if self.blocked_since is not None and not self.blocked_by_guard:
            # Waiting for a route is distinct from failing to execute it.
            self.progress_time=now
        self.observe_navigation_motion(observed,now)

    def observe_navigation_motion(self,odometry,now):
        """Track real progress across changes between global and local routes.

        Route length and Euclidean distance are different metrics. Switching
        between them must not time out a robot whose encoders show movement.
        A repeated turn oscillation cannot keep extending the deadline.
        """
        previous_anchor=self.motion_progress.anchor
        if self.encoder_progress_time is None:self.encoder_progress_time=now
        if self.motion_progress.observe(odometry):
            self.encoder_progress_time=now
            self.progress_time=now
        if previous_anchor is None or self.motion_progress.anchor!=previous_anchor:
            self.translation_progress_time=now

    def navigation_diagnostics(self,goal=None):
        """Explain a stopped route using observations, never simulator truth."""
        pose=self.last_pose or (*self.home_position,0.)
        current=self.cell(pose[:2])
        target=goal if goal is not None else self.target
        detail={'map_resolution_m':self.grid.resolution,
                'configured_radius_m':self.radius,'pose_m_rad':list(pose),
                'current_cell':current,'current_inflated_free':bool(self.is_free(current)),
                'target_cell':target,'blocked_since_s':self.blocked_since,
                'last_progress_s':self.progress_time,
                'odometry_progress_anchor':self.motion_progress.anchor,
                'turn_progress_extent_rad':self.motion_progress.turn_extent}
        if target is not None:
            detail.update(target_kind=('entrance' if target==self.home and not self.remaining else
                                      'refinement' if target in self.refinement_cells else
                                      'snapped' if target in self.snapped else 'grid'),
                          target_inflated_free=bool(self.is_free(target)),
                          raw_known_free_connection=bool(self.raw_guide(current,target)),
                          static_inflated_connection=bool(self.plan(current,target,set())))
        return detail

    def summary(self, now):
        return {'strategy':self.strategy,'state':self.state,'reason':self.reason,
                'frame':'map','candidate_cells':[list(c) for c in self.candidates],
                'visited':len(self.samples),'remaining':len(self.remaining),
                'target_deferrals':self.target_deferrals,
                'dynamic_backoffs':self.backoffs,
                'proactive_backoffs':self.proactive_backoffs,'body_refuge_releases':self.body_refuge_releases,
                'shelter_backoffs':self.shelter_backoffs,
                'lateral_backoffs':self.lateral_backoffs,
                'footprint_passage_steps':self.footprint_passage_steps,
                'samples':self.samples,'hotspots':self.hotspots,'hotspot_link_m':self.hotspot_link,
                'snapped_cells':[list(c) for c in self.snapped],
                'refinement_cells':[list(c) for c in self.refinement_cells],
                'refine_rounds_used':self.refine_round,
                'abandoned_cells':[list(c) for c in self.abandoned],
                'parked_cells':[list(c) for c in self.parked],
                'en_route_readings':self.en_route,
                **self.map_summary(),
                'distance_estimated_m':self.distance,
                'home_position_m':list(self.home_position),'return_tolerance_m':self.return_radius,
                'estimated_return_error_m':None if self.last_pose is None else math.dist(self.last_pose[:2],self.home_position),
                'navigation_diagnostics':self.navigation_diagnostics(),
                'elapsed_s':0 if self.started is None else now-self.started,
                'return_success':self.state=='complete',
                'note':'Hotspot clusters are detections, not ground-truth recall or accuracy.'}
