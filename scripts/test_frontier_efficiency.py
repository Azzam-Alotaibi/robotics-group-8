"""Batched visibility preserves exact rays and exhaustive viewpoint ranking."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer, frontier_gains
from integration.inspection import InspectionMission
from localisation import GridMap
from slam.mapping import ray_cells


def exhaustive_choices(explorer, pose, raw_connected=False):
    """Evaluate every reachable cell's visibility before excluding viewpoints."""
    nav = explorer.navigator
    reachable = nav.reachable
    if raw_connected:
        from scipy.ndimage import label
        regions, _ = label(nav.grid.free)
        x, y = nav.cell(pose[:2])
        ys, xs = np.nonzero(regions == regions[y, x])
        reachable = set(zip(xs.tolist(), ys.tolist()))
    reach = max(1, math.ceil(.8 / nav.grid.resolution))
    frontier = explorer.frontier_cells()
    choices = []
    for y, x in np.argwhere(nav.free):
        cell = (int(x), int(y))
        if cell not in reachable:
            continue
        xa, ya = max(0, x-reach), max(0, y-reach)
        gain = 0
        for fy, fx in np.argwhere(frontier[ya:y+reach+1, xa:x+reach+1]):
            target = (int(fx+xa), int(fy+ya))
            gain += all(nav.grid.free[cy, cx] for cx, cy in ray_cells(cell, target))
        point = nav.xy(cell)
        if gain < 2 or math.dist(point, pose[:2]) < .3:
            continue
        if any(math.dist(point, p) < .65 for p in explorer.failed):
            continue
        if any(math.dist(point, p) < (.3 if p in explorer.partial_views else explorer.separation)
               for p in explorer.visited):
            continue
        choices.append((math.dist(point, pose[:2]) / math.sqrt(gain), cell))
    return sorted(choices)


def fixture(seed):
    rng = np.random.default_rng(seed)
    data = np.zeros((24, 32))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    data[2:22, 15:30] = rng.choice([-1., 0., 1.], (20, 15), p=[.22, .73, .05])
    data[10:14, 1:31] = 0
    pose = (1.5, 2.3, 0.)
    explorer = FrontierExplorer()
    explorer.navigator = InspectionMission(GridMap(data, .2), pose, allow_start_margin=True)
    explorer.failed = [[3.1, 3.1], [4.7, 1.1]]
    explorer.visited = [[2.9, 2.3], [3.1, 1.7], [4.3, 2.1]]
    explorer.partial_views = [explorer.visited[1]]
    return explorer, pose


class FrontierEfficiencyTests(unittest.TestCase):
    def test_complete_rankings_match_exhaustive_visibility_with_unknowns_and_obstacles(self):
        for seed in range(8):
            explorer, pose = fixture(seed)
            for raw in (False, True):
                with self.subTest(seed=seed, raw_connected=raw):
                    self.assertEqual(explorer.frontiers(pose, raw_connected=raw),
                                     exhaustive_choices(explorer, pose, raw))

    def test_ray_counts_match_scalar_reference_at_edges_and_behind_obstacles(self):
        rng = np.random.default_rng(42)
        for reach in (1, 2, 4, 8):
            free = rng.random((19, 23)) > .18
            frontier = free & (rng.random(free.shape) > .7)
            ys, xs = np.nonzero(free)
            counts = frontier_gains(free, frontier, xs, ys, reach)
            for x, y, count in zip(xs, ys, counts):
                expected = sum(
                    frontier[ty, tx] and all(free[cy, cx] for cx, cy in ray_cells((x, y), (tx, ty)))
                    for ty in range(max(0, y-reach), min(free.shape[0], y+reach+1))
                    for tx in range(max(0, x-reach), min(free.shape[1], x+reach+1)))
                self.assertEqual(count, expected)

    def test_empty_candidate_set(self):
        empty = np.array([], dtype=int)
        self.assertEqual(frontier_gains(np.ones((3, 3), bool), np.ones((3, 3), bool),
                                        empty, empty, 4).tolist(), [])


if __name__ == '__main__':
    unittest.main()
