"""Optional smooth following retains full-body command validation."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from integration.exploration import FrontierExplorer
from integration.footprint_search import known_footprint
from localisation import GridMap


def corridor_grid():
    data = np.ones((80, 80))
    data[8:21, 8:55] = 0
    data[8:60, 42:55] = 0
    return GridMap(data, .1)


def follow_corridor(smooth):
    grid = corridor_grid()
    pose = np.array([1.35, 1.45, 0.])
    goal = np.array([4.85, 5.35])
    nav = InspectionMission(grid, pose, linear_speed_m_s=.24, angular_speed_rad_s=.6,
                            smooth_tracking=smooth)
    path = []
    turning = 0.
    for tick in range(4000):
        if math.dist(pose[:2], goal) < .12:
            return dict(reached=True, time_s=tick*.064, turning_s=turning)
        if tick % 8 == 0:
            path = nav.plan(nav.cell(pose[:2]), nav.cell(goal), set())
        v, w = nav.drive_path(path, pose)
        if not (0 <= v <= .24 and abs(w) <= .6+1e-12):
            raise AssertionError('Command limits exceeded')
        dt = .064
        if abs(v) < .02 and abs(w) > .02:
            turning += dt
        if abs(w) > 1e-12:
            pose[:2] += v/w*np.array([math.sin(pose[2]+w*dt)-math.sin(pose[2]),
                                      math.cos(pose[2])-math.cos(pose[2]+w*dt)])
        else:
            pose[:2] += v*dt*np.array([math.cos(pose[2]), math.sin(pose[2])])
        pose[2] += w*dt
        if not known_footprint(grid, pose[:2], pose[2]):
            raise AssertionError('Body left known-free space')
    return dict(reached=False)


class SmoothTrackingTests(unittest.TestCase):
    def test_corridor_corner_uses_less_in_place_turning_without_body_overlap(self):
        old, new = follow_corridor(False), follow_corridor(True)
        self.assertTrue(old['reached'] and new['reached'])
        self.assertLess(new['turning_s'], old['turning_s'])
        self.assertLess(new['time_s'], old['time_s'])

    def test_rejected_arc_falls_back_to_existing_turn_command(self):
        grid = GridMap(np.zeros((60, 60)), .1, require_occupied=False)
        pose = (2., 2., -.4)
        nav = InspectionMission(grid, pose, smooth_tracking=True)
        path = nav.plan(nav.cell(pose[:2]), nav.cell((4., 2.)), set())
        with patch('integration.inspection.known_command', side_effect=[False, True]) as check:
            v, w = nav.drive_path(path, pose)
            self.assertEqual(v, 0.)
            self.assertGreater(w, 0.)
            self.assertEqual(check.call_count, 2)

    def test_no_motion_when_both_arc_and_fallback_fail_validation(self):
        grid = GridMap(np.zeros((60, 60)), .1, require_occupied=False)
        nav = InspectionMission(grid, (2., 2., 0.), smooth_tracking=True)
        path = nav.plan(nav.cell((2., 2.)), nav.cell((4., 2.)), set())
        with patch('integration.inspection.known_command', return_value=False):
            self.assertEqual(nav.drive_path(path, (2., 2., 0.)), (0., 0.))

    def test_option_is_off_by_default_and_requires_boolean(self):
        self.assertFalse(FrontierExplorer().smooth_tracking)
        for invalid in ('yes', 1, None):
            with self.assertRaises(ValueError):
                FrontierExplorer(smooth_tracking=invalid)
            with self.assertRaises(ValueError):
                InspectionMission(corridor_grid(), (1.35, 1.45, 0.), smooth_tracking=invalid)


if __name__ == '__main__':
    unittest.main()
