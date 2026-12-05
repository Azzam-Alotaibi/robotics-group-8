"""Back off a wall when neither in-place turn is allowed.

Factory, seed 1, Windows run (4 Dec 2026): the robot stood 0.28 m from a wall
at heading 2.31 rad. The full-body map check rejected both in-place turns and
forward motion, the scan turn therefore returned (0, 0), and exploration ended
with exploration_no_motion after 90 s. The rear was observed clear and a
straight reverse passes the same map check.
"""
from pathlib import Path
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer
from integration.footprint_search import known_command, map_escape_limits
from integration.inspection import InspectionMission
from localisation import GridMap

FIXTURE = Path(__file__).resolve().parent / 'fixtures/wall_pocket_map.json'
STUCK = (-1.07, 2.34, 2.31)
CLEAR_RANGES = [3.0] * 360                      # nothing within the guard horizon
ANGLES = [math.radians(a) for a in range(-180, 180)]


class WallPocketTests(unittest.TestCase):
    def setUp(self):
        self.grid = GridMap.load(FIXTURE)
        self.e = FrontierExplorer(body_routes=False)
        open_pose = (-1.07 + 0.6 * math.cos(STUCK[2] + math.pi), 2.34 + 0.6 * math.sin(STUCK[2] + math.pi), 0.)
        self.e.navigator = InspectionMission(self.grid, open_pose, spacing_m=2, radius_m=.32,
                                             allow_start_margin=True, allow_body_start=True)

    def test_the_recorded_pose_blocks_both_turns_but_not_reversing(self):
        limits = map_escape_limits(self.grid, STUCK[:2], STUCK[2])
        self.assertFalse(known_command(self.grid, STUCK, 0., .3, STUCK, limits))
        self.assertFalse(known_command(self.grid, STUCK, 0., -.3, STUCK, limits))
        self.assertTrue(known_command(self.grid, STUCK, -.06, 0., STUCK, limits))

    def test_backs_off_when_reversing_is_permitted(self):
        command = self.e.observed_scan_turn(STUCK, CLEAR_RANGES, ANGLES, allow_reverse=True)
        self.assertEqual(command, (-self.e.reverse_speed, 0.))
        self.assertEqual(self.e.scan_reversals, 1)

    def test_stays_put_when_the_rear_is_not_known_clear(self):
        self.assertEqual(self.e.observed_scan_turn(STUCK, CLEAR_RANGES, ANGLES, allow_reverse=False), (0., 0.))

    def test_a_possible_turn_is_still_preferred(self):
        open_pose = self.e.navigator.home_position.tolist() + [0.]
        command = self.e.observed_scan_turn(tuple(open_pose), CLEAR_RANGES, ANGLES, allow_reverse=True)
        self.assertEqual(command[0], 0.)
        self.assertNotEqual(command[1], 0.)


if __name__ == '__main__':
    unittest.main()
