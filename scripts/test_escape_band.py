"""Escape from an inflation margin when the way out dips once.

Three rooms, moving cart, seed 3 (4 Dec 2026): after a localisation pause the
robot stood at cell (27, 87), clearance 0.28 m, inside the 0.32 m inflation.
The only exit runs 0.28 -> 0.30 -> 0.32 -> 0.30 -> 0.32 -> 0.36 m. Requiring
every step to be at least as clear as the previous one found no exit, so no
route existed and the mission ended incomplete after 15 s. The documented rule
is that the margin never gets worse than at the start.
"""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from integration.inspection import InspectionMission
from localisation import GridMap

FIXTURE = Path(__file__).resolve().parent / 'fixtures/escape_band_map.json'
START_POSE = (0.84999, 3.14995, -1.76221)   # recorded inspection start
STUCK, TARGET = (27, 87), (40, 40)


class EscapeBandTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.m = InspectionMission(GridMap.load(FIXTURE), START_POSE, 'uniform')

    def test_strict_search_alone_finds_no_exit(self):
        self.assertEqual(self.m._escape_path(STUCK, set(), True), [])

    def test_exit_never_drops_below_the_start_clearance(self):
        path = self.m.escape_path(STUCK, set())
        self.assertTrue(path)
        start = self.m.clearance_map[STUCK[1], STUCK[0]]
        for x, y in path:
            self.assertTrue(self.m.grid.free[y, x])
            self.assertGreaterEqual(self.m.clearance_map[y, x] + 1e-9, start)
        self.assertTrue(self.m.is_free(path[-1]))
        self.assertLessEqual((len(path) - 1) * self.m.grid.resolution, 0.8)

    def test_the_last_target_is_reachable_again(self):
        self.assertTrue(self.m.plan(STUCK, TARGET, set()))

    def test_a_strict_exit_is_unchanged(self):
        # Wherever the strict search succeeds, the result is exactly the old one.
        checked = 0
        for y in range(self.m.grid.height):
            for x in range(self.m.grid.width):
                cell = (x, y)
                if not self.m.grid.free[y, x] or self.m.is_free(cell):
                    continue
                strict = self.m._escape_path(cell, set(), True)
                if strict:
                    self.assertEqual(self.m.escape_path(cell, set()), strict)
                    checked += 1
        self.assertGreater(checked, 50)


if __name__ == '__main__':
    unittest.main()
