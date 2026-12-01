"""Grid points are not placed between the posts of a shelf or table."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integration.inspection import InspectionMission
from localisation import GridMap

START = (1.05, 1.05, 0.0)
SHELF = [(40, 27), (40, 38), (44, 27), (44, 38)]     # posts 1.1 m apart along the shelf, 0.4 m across


def mission(posts=(), wall=None):
    """6 m room at 0.1 m cells with single-cell posts given as (x, y)."""
    data = np.zeros((60, 60))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    for x, y in posts:
        data[y, x] = 1
    if wall is not None:
        data[wall] = 1
    return InspectionMission(GridMap(data, 0.1), START, spacing_m=0.8)


class UnderFurnitureTests(unittest.TestCase):
    def test_point_between_shelf_posts_is_left_out(self):
        # Webots, compact layout 0: this point sat under the shelf, where the
        # map shows free floor. The robot spent 20 minutes failing to reach it.
        plain, shelved = mission(), mission(SHELF)
        self.assertIn((40, 32), plain.candidates)
        self.assertNotIn((40, 32), shelved.candidates)
        self.assertNotIn((40, 32), shelved.remaining)

    def test_points_in_front_of_and_behind_the_shelf_stay(self):
        shelved = mission(SHELF)
        for cell in ((32, 32), (48, 32), (40, 16), (40, 48)):
            self.assertIn(cell, shelved.candidates)

    def test_only_the_points_under_the_shelf_change(self):
        shelved = mission(SHELF)
        nothing = np.zeros((60, 60), dtype=bool)
        with patch.object(InspectionMission, 'under_furniture', return_value=nothing):
            unfiltered = mission(SHELF)
        self.assertEqual(set(unfiltered.candidates) - set(shelved.candidates), {(40, 32)})
        self.assertEqual(set(shelved.candidates) - set(unfiltered.candidates), set())

    def test_posts_too_far_apart_to_be_one_piece_of_furniture(self):
        apart = mission([(40, 22), (40, 42)])     # 2 m
        self.assertIn((40, 32), apart.candidates)
        self.assertFalse(apart.under_furniture().any())

    def test_a_single_post_or_a_wall_covers_nothing(self):
        self.assertFalse(mission([(40, 27)]).under_furniture().any())
        walled = mission(wall=(slice(20, 40), 30))     # a 2 m partition is not a post
        self.assertFalse(walled.under_furniture().any())
        self.assertFalse(mission().under_furniture().any())

    def test_covered_strip_is_one_robot_radius_wide(self):
        covered = mission([(40, 27), (40, 38)]).under_furniture()
        self.assertTrue(covered[32, 40] and covered[32, 37] and covered[32, 43])
        self.assertFalse(covered[32, 36] or covered[32, 44])


if __name__ == '__main__':
    unittest.main()
