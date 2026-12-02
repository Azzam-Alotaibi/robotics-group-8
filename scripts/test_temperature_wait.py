"""Missing temperature data must not leave a stopped mission waiting for hours."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from integration.inspection import InspectionMission
from localisation import GridMap


def at_sample():
    data = np.zeros((40, 40))
    data[[0, -1], :] = 1
    data[:, [0, -1]] = 1
    mission = InspectionMission(GridMap(data, .2), (3., 3., 0.))
    cell = mission.remaining[0]
    mission.remaining = [cell]
    mission.target = cell
    point = mission.xy(cell)
    return mission, (*point, 0.)


class TemperatureWaitTests(unittest.TestCase):
    def test_missing_or_nonfinite_sensor_fails_while_retaining_mandatory_work(self):
        for reading in (None, float('nan'), float('inf')):
            with self.subTest(reading=reading):
                mission, pose = at_sample()
                required = mission.remaining[:]
                mission.update(pose, [], [], reading, 0.)
                self.assertEqual(mission.update(pose, [], [], reading, 32.), (0., 0.))
                self.assertEqual((mission.state, mission.reason), ('incomplete', 'temperature_unavailable'))
                self.assertEqual(mission.remaining, required)
                self.assertFalse(mission.samples)

    def test_sensor_loss_after_a_partial_sample_does_not_confirm_it(self):
        mission, pose = at_sample()
        mission.update(pose, [], [], 27., 0.)
        mission.update(pose, [], [], 27., 1.)
        self.assertEqual(mission.readings, [27.])
        mission.update(pose, [], [], None, 32.)
        self.assertEqual(mission.reason, 'temperature_unavailable')
        self.assertFalse(mission.samples)

    def test_brief_sensor_gap_can_recover_with_three_finite_readings(self):
        mission, pose = at_sample()
        mission.update(pose, [], [], None, 0.)
        mission.update(pose, [], [], None, 10.)
        for now in (11., 11.3, 11.6):
            mission.update(pose, [], [], 27., now)
        self.assertEqual(len(mission.samples), 1)
        self.assertEqual(mission.samples[0]['readings_c'], [27., 27., 27.])
        self.assertFalse(mission.remaining)
        self.assertEqual(mission.state, 'inspecting')


if __name__ == '__main__':
    unittest.main()
