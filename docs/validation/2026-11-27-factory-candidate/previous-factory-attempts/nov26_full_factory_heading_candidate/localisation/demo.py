"""Known-map test fixture, not a substitute for the final SLAM map.

Synthetic measurements use analytic ray/rectangle intersections, independently
of the filter's occupancy-distance sensor model.
"""

import math
import numpy as np

from .grid_markov import GridMap

# Axis-aligned rectangles: xmin, xmax, ymin, ymax (metres).
BOXES = [(-0.2, 0.0, -0.2, 5.2), (6.0, 6.2, -0.2, 5.2),
         (0.0, 6.0, -0.2, 0.0), (0.0, 6.0, 5.0, 5.2),
         (3.8, 4.4, 1.8, 2.8), (1.6, 2.2, 3.8, 4.4)]


def make_map():
    r = 0.2
    yy, xx = np.mgrid[0:27, 0:32]
    x, y = -0.2 + (xx + 0.5) * r, -0.2 + (yy + 0.5) * r
    cells = np.zeros((27, 32))
    for xmin, xmax, ymin, ymax in BOXES:
        cells[(x >= xmin) & (x < xmax) & (y >= ymin) & (y < ymax)] = 1.0
    return GridMap(cells, r, (-0.2, -0.2), "localisation_test_map")


def synthetic_scan(pose, angles, max_range=8.0):
    """Find the first positive intersection with the physical rectangles."""
    x, y, yaw = pose
    result = []
    for angle in angles:
        dx, dy = math.cos(yaw + angle), math.sin(yaw + angle)
        nearest = max_range
        for xmin, xmax, ymin, ymax in BOXES:
            if abs(dx) > 1e-12:
                for wall_x in (xmin, xmax):
                    t = (wall_x - x) / dx
                    if t > 0 and ymin <= y + t * dy <= ymax:
                        nearest = min(nearest, t)
            if abs(dy) > 1e-12:
                for wall_y in (ymin, ymax):
                    t = (wall_y - y) / dy
                    if t > 0 and xmin <= x + t * dx <= xmax:
                        nearest = min(nearest, t)
        result.append(nearest)
    return np.array(result)


def trajectory():
    """Short L-shaped route with a turn, away from walls and obstacles."""
    yield (1.1, 1.1, 0.0)
    for x in np.linspace(1.1, 2.5, 15)[1:]:
        yield (float(x), 1.1, 0.0)
    for angle in np.linspace(0, math.pi / 2, 10)[1:]:
        yield (2.5, 1.1, float(angle))
    for y in np.linspace(1.1, 3.1, 21)[1:]:
        yield (2.5, float(y), math.pi / 2)
