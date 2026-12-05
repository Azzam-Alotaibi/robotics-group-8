"""Raw guidance must not nominate wall-hugging body-impossible waypoints."""
import json
import math
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from integration.footprint_search import known_footprint
from localisation import GridMap


class ClearanceGuideTests(unittest.TestCase):
    def setUp(self):
        self.fixture = json.loads((Path(__file__).parent / 'fixtures/factory_disconnected_frontier.json').read_text())
        value = self.fixture
        self.grid = GridMap(value['data'], value['resolution_m'], value['origin_xy_m'], require_occupied=False)
        self.pose = value['pose']
        self.nav = InspectionMission(self.grid, self.pose, allow_start_margin=True, allow_body_start=True)

    def test_recorded_failure_has_a_body_feasible_intermediate_goal_without_lowering_inflation(self):
        nav, grid, pose = self.nav, self.grid, self.pose
        start, goal = nav.cell(pose[:2]), nav.cell(self.fixture['goal'])
        before = grid.data.copy()
        self.assertEqual(nav.plan(start, goal, set()), [])
        old_goal = self.fixture['old_local_goal']
        self.assertFalse(any(known_footprint(grid, old_goal, i*math.pi/16) for i in range(32)))
        guide = nav.raw_guide(start, goal)
        self.assertTrue(guide)
        self.assertEqual((guide[0], guide[-1]), (start, goal))
        self.assertTrue(all(grid.free[y, x] for x, y in guide))
        self.assertGreaterEqual(min(nav.clearance_map[y, x] for x, y in guide), .3-1e-9)
        local = nav.xy(start)
        for cell in guide:
            if math.dist(pose[:2], nav.xy(cell)) > 2.2:
                break
            local = nav.xy(cell)
        self.assertTrue(any(known_footprint(grid, local, i*math.pi/16) for i in range(32)))
        np.testing.assert_array_equal(grid.data, before)

    def test_raw_guidance_cannot_cross_a_solid_barrier(self):
        data = np.zeros((30, 40))
        data[:, 20] = 1
        data[[0, -1], :] = 1
        data[:, [0, -1]] = 1
        grid = GridMap(data, .1, (0., 0.))
        nav = InspectionMission(grid, (1., 1., 0.), allow_start_margin=True)
        self.assertEqual(nav.raw_guide(nav.cell((1., 1.)), nav.cell((3., 1.))), [])
        grid.data[:, 20] = -1
        self.assertEqual(nav.raw_guide(nav.cell((1., 1.)), nav.cell((3., 1.))), [])


if __name__ == '__main__':
    unittest.main()
