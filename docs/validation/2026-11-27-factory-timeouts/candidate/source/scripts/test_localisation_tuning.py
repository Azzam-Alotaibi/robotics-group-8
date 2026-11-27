"""Check that tuning decisions preserve accuracy and use paired inputs."""
import unittest
from tune_localisation import compare


def run(position=.1, heading=.1, duration=100., **changes):
    result = dict(route='turn', profile='high', seed=0, input_sha256='same',
                  state='complete', localisation_position_rmse_m=position,
                  localisation_heading_rmse_rad=heading, update_median_ms=duration)
    result.update(changes)
    return result


class TuningTests(unittest.TestCase):
    def test_accuracy_improvement_is_accepted(self):
        self.assertTrue(compare([run()], [run(position=.09)])['accepted'])

    def test_speed_cannot_hide_accuracy_loss(self):
        self.assertFalse(compare([run()], [run(position=.106, duration=60)])['accepted'])

    def test_heading_regression_is_rejected(self):
        self.assertFalse(compare([run()], [run(position=.08, heading=.2)])['accepted'])

    def test_excessive_runtime_is_rejected(self):
        self.assertFalse(compare([run()], [run(position=.08, duration=130)])['accepted'])

    def test_failed_run_is_rejected(self):
        self.assertFalse(compare([run()], [run(state='failed')])['accepted'])

    def test_different_inputs_are_rejected(self):
        with self.assertRaises(ValueError):
            compare([run()], [run(input_sha256='different')])
        with self.assertRaises(ValueError):
            compare([run()], [run(seed=1)])


if __name__ == '__main__':
    unittest.main()
