"""Room labels clear, or change to the outer room after witnessed exits without weakening entry confirmation."""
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

    # room B sits inside A with its door on a wall of A; room C is another room beside A, with its door on the corridor
    nested = dict(markers)
    nested.update({14: {'room': 'B', 'x': 2., 'y': 2.2, 'yaw': math.pi, 'hits': 5},
                   15: {'room': 'B', 'x': 2., 'y': 3.8, 'yaw': math.pi, 'hits': 5},
                   16: {'room': 'C', 'x': -5., 'y': 0., 'yaw': -math.pi/2, 'hits': 5},
                   17: {'room': 'C', 'x': -3., 'y': 0., 'yaw': -math.pi/2, 'hits': 5}})

    def walk(self, locator, points):
        return [locator.update(self.nested, (x, y, 0.)) for x, y in points]

    def test_leaving_inner_room_goes_back_to_outer_room(self):
        locator = RoomLocator(exit_band=.05)
        self.walk(locator, [(0., -1.), (0., 1.), (1., 3.)])
        self.assertEqual(locator.current, 'A')
        self.assertEqual(self.walk(locator, [(3., 3.)]), [('B', None)])
        self.assertEqual(self.walk(locator, [(1., 3.)]), [(None, 'B')])
        self.assertEqual(locator.current, 'A')
        self.assertEqual(self.walk(locator, [(0., 1.), (0., -1.)])[-1], (None, 'A'))
        self.assertIsNone(locator.current)

    def test_missed_exit_is_not_brought_back(self):
        locator = RoomLocator(exit_band=.05)
        self.walk(locator, [(-4., -1.), (-4., 1.), (-1.5, 1.), (-1.5, -1.), (0., -1.)])
        self.assertEqual(locator.current, 'C')
        self.walk(locator, [(0., 1.)])
        self.assertEqual(locator.current, 'A')
        self.walk(locator, [(0., -1.)])
        self.assertIsNone(locator.current)

    def test_leaving_outer_room_clears_inner_room(self):
        locator = RoomLocator(exit_band=.05)
        self.walk(locator, [(0., -1.), (0., 1.), (1., 3.), (3., 3.), (3., 5.), (1., 5.)])
        self.assertEqual(locator.current, 'B')
        self.assertEqual(self.walk(locator, [(0., 1.), (0., -1.)])[-1], (None, 'A'))
        self.assertIsNone(locator.current)


if __name__ == '__main__':
    unittest.main()
