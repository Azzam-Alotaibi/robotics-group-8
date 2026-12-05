"""Room labels clear after witnessed exits without weakening entry confirmation."""
import math
import unittest
from perception.aruco_rooms import RoomLocator
from perception.room_perception import RoomPerception


class RoomExitTests(unittest.TestCase):
    markers = {12: {'room': 'A', 'x': -1., 'y': 0., 'yaw': -math.pi/2, 'hits': 5},
               13: {'room': 'A', 'x': 1., 'y': 0., 'yaw': -math.pi/2, 'hits': 5}}

    def test_exit_clears_room_before_robot_moves_entry_band_into_corridor(self):
        locator = RoomLocator(exit_band=.05)
        self.assertEqual(locator.update(self.markers, (0., -1., 0.)), (None, None))
        self.assertEqual(locator.update(self.markers, (0., 1., 0.)), ('A', None))
        self.assertEqual(locator.update(self.markers, (0., -.04, 0.)), (None, None))
        self.assertEqual(locator.current, 'A')
        self.assertEqual(locator.update(self.markers, (0., -.06, 0.)), (None, 'A'))
        self.assertIsNone(locator.current)
        # Doorway jitter must not re-enter without reaching the original entry band.
        for y in (.1, -.1, .2, -.15, .29):
            self.assertEqual(locator.update(self.markers, (0., y, 0.)), (None, None))
            self.assertIsNone(locator.current)
        self.assertEqual(locator.update(self.markers, (0., .31, 0.)), ('A', None))

    def test_outside_door_segment_does_not_clear_the_room(self):
        locator = RoomLocator(exit_band=.05)
        locator.update(self.markers, (0., -1., 0.))
        locator.update(self.markers, (0., 1., 0.))
        locator.update(self.markers, (2., 1., 0.))
        self.assertEqual(locator.update(self.markers, (2., -1., 0.)), (None, None))
        self.assertEqual(locator.current, 'A')

    def test_default_locator_retains_legacy_symmetric_hysteresis(self):
        locator = RoomLocator()
        locator.update(self.markers, (0., -1., 0.))
        locator.update(self.markers, (0., 1., 0.))
        self.assertEqual(locator.update(self.markers, (0., -.1, 0.)), (None, None))
        self.assertEqual(locator.current, 'A')
        self.assertEqual(locator.update(self.markers, (0., -.31, 0.)), (None, 'A'))

    def test_perception_reset_keeps_prompt_exit_policy(self):
        perception = RoomPerception.__new__(RoomPerception)
        perception.min_hits = 3
        perception.reset()
        self.assertEqual(perception.locator.band, .3)
        self.assertEqual(perception.locator.exit_band, .05)
        perception.restore_history([])
        self.assertEqual(perception.locator.exit_band, .05)

    def test_invalid_exit_bands_are_rejected(self):
        for band in (-.1, .31, math.inf, math.nan):
            with self.subTest(band=band), self.assertRaises(ValueError):
                RoomLocator(exit_band=band)


if __name__ == '__main__':
    unittest.main()
