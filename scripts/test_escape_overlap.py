"""A robot whose body already overlaps an unknown or uncertain cell must still be able to back out."""
from pathlib import Path
import json
import math
import sys
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from integration.footprint_search import (blocked_clearances, escape_move, known_command,
                                          map_escape_limits)
from integration.inspection import InspectionMission
from localisation import GridMap

FIXTURES = ROOT / 'scripts/fixtures/escape_overlap'
COMMANDS = [(0., .3), (0., -.3), (0., .6), (0., -.6), (.1, 0.), (-.1, 0.), (.1, .3), (.1, -.3), (.3, 0.)]


def load(name):
    value = json.loads((FIXTURES / f'{name}.json').read_text())
    return GridMap(np.asarray(value['grid']), value['resolution'], value['origin']), tuple(value['pose'])


def path_of(pose, v, w):
    """Body samples along a command, as the follower checks it."""
    x, y, yaw = pose
    for _ in range(10):
        x += v * math.cos(yaw + w * .025) * .05
        y += v * math.sin(yaw + w * .025) * .05
        yaw += w * .05
        yield x, y, yaw


class RecordedOverlapTests(unittest.TestCase):
    # Factory: exploration sat still for 876 s and ended unresolved_frontiers.
    # Compact: inspection sat still for 57 s and ended dynamic_obstacle_timeout.
    cases = ('factory_exploration', 'compact_inspection')

    def test_body_overlaps_one_cell_the_map_cannot_vouch_for(self):
        for name in self.cases:
            with self.subTest(name):
                grid, pose = load(name)
                blocked = blocked_clearances(grid, pose[:2], pose[2])
                self.assertEqual(len(blocked), 1)
                (x, y), depth = next(iter(blocked.items()))
                self.assertFalse(grid.occupied[y, x])
                self.assertGreater(depth, -.02)

    def test_old_check_rejects_every_move(self):
        for name in self.cases:
            with self.subTest(name):
                grid, pose = load(name)
                limits = map_escape_limits(grid, pose[:2], pose[2])
                self.assertFalse(any(known_command(grid, pose, *c, pose, limits) for c in COMMANDS))

    def test_a_way_out_is_found_and_never_goes_deeper(self):
        for name in self.cases:
            grid, pose = load(name)
            limits = map_escape_limits(grid, pose[:2], pose[2])
            start = blocked_clearances(grid, pose[:2], pose[2])
            for wanted in COMMANDS:
                with self.subTest(name, wanted=wanted):
                    command = escape_move(grid, pose, *wanted, limits)
                    self.assertNotEqual(command, (0., 0.))
                    for sample in path_of(pose, *command):
                        blocked = blocked_clearances(grid, sample[:2], sample[2])
                        for cell, depth in blocked.items():
                            self.assertIn(cell, start)
                            self.assertGreaterEqual(depth, start[cell] - 1e-9)

    def test_drive_path_backs_out_instead_of_holding_still(self):
        grid, pose = load('compact_inspection')
        mission = InspectionMission(grid, pose, allow_start_margin=True)
        here = mission.cell(pose[:2])
        # A waypoint to the right asks for a right turn that would go deeper.
        heading = pose[2] - math.pi / 2
        ahead = mission.cell((pose[0] + math.cos(heading), pose[1] + math.sin(heading)))
        command = mission.drive_path([here, ahead], pose)
        self.assertNotEqual(command, (0., 0.))


class UnchangedCasesTests(unittest.TestCase):
    def test_no_overlap_still_holds_an_unsafe_turn(self):
        # A wall cell beside a clear body: the map check alone decides, as before.
        data = np.zeros((60, 60))
        data[24, 25] = 1.
        grid = GridMap(data, .1, (-1.7, -3.3))
        pose = (.65, -.55, math.pi / 2)
        self.assertEqual(blocked_clearances(grid, pose[:2], pose[2]), {})
        self.assertFalse(known_command(grid, pose, 0., .5, pose, {}))
        self.assertEqual(escape_move(grid, pose, 0., .5, {}), (0., 0.))

    def test_occupied_overlap_is_left_to_the_existing_limits(self):
        data = np.zeros((64, 54))
        data[30, 32:44] = 1.
        grid = GridMap(data, .1, (-1.1, -3.1))
        pose = (2.68829, -.27473, -.47208)
        limits = map_escape_limits(grid, pose[:2], pose[2])
        self.assertTrue(limits)
        self.assertEqual(escape_move(grid, pose, 0., -.5, limits), (0., 0.))


if __name__ == '__main__':
    unittest.main()
