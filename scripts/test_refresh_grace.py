"""A map refresh that cannot place the robot in known-free space is retried.

Factory, route, seed 2 (4 Dec 2026): returning through a narrow aisle, one
map refresh rejected the robot's pose ("Inspection start is not clear of
occupied/unknown space") and exploration ended at once, 2095 s in, with
0 contacts. The previous navigation helper was valid moments before and
every command is still checked by the live body guard, so a refresh failure
now keeps that helper and retries; exploration stops only if it persists.
"""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.exploration import FrontierExplorer
from integration.inspection import InspectionMission
from localisation import GridMap


def room():
    data = np.zeros((20, 40))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    data[9:12, 31:33] = -1          # something left to explore
    return GridMap(data.tolist(), .2, (0., 0.), require_occupied=False)


class RefreshGraceTests(unittest.TestCase):
    def setUp(self):
        self.pose = (2., 2., 0.)
        self.e = FrontierExplorer(body_routes=False)
        self.e.state, self.e.started, self.e.last_refresh = 'exploring', 0., -1e9
        self.e.navigator = InspectionMission(room(), self.pose, spacing_m=2, radius_m=self.e.radius,
                                             allow_start_margin=True)
        self.fail = True

        def refresh(*args):
            # A successful refresh is represented by keeping the same helper.
            if self.fail:
                raise ValueError('Inspection start is not clear of occupied/unknown space')
        self.e._refresh = refresh

    def step(self, now):
        return self.e.update(None, self.pose, [], [], now, odometry=self.pose)

    def test_one_failed_refresh_keeps_exploring(self):
        helper = self.e.navigator
        self.step(1.)
        self.assertEqual(self.e.state, 'exploring')
        self.assertIs(self.e.navigator, helper)
        self.assertEqual(self.e.refresh_failures, 1)

    def test_recovery_clears_the_failure_clock(self):
        self.step(1.)
        self.fail = False
        self.e.last_refresh = -1e9
        self.step(5.)
        self.assertEqual(self.e.state, 'exploring')
        self.assertIsNone(self.e.refresh_failed_since)

    def test_persistent_failure_still_stops(self):
        now = 1.
        while self.e.state == 'exploring' and now < 60:
            self.e.last_refresh = -1e9
            self.step(now)
            now += 4.
        self.assertEqual((self.e.state, self.e.reason), ('incomplete', 'no_clear_learned_start'))
        self.assertGreater(now, 1. + self.e.refresh_grace_s)

    def test_without_a_previous_helper_it_stops_at_once(self):
        self.e.navigator = None
        self.step(1.)
        self.assertEqual((self.e.state, self.e.reason), ('incomplete', 'no_clear_learned_start'))


if __name__ == '__main__':
    unittest.main()
