"""Door signs seen briefly, and doors confirmed after the robot crossed them.

Regression for a three-room run on Linux (2 Dec 2026): the W03 door sign 16
was seen in only two frames before the map handoff, so it was never confirmed
(3 hits required), the handoff reported 5/6 signs and the robot inspected W03
without a room label until it crossed the door again.
"""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from perception.aruco_rooms import MarkerMap, Observation
from perception.room_perception import RoomPerception


def sign(marker_id, room, x, y, yaw=0.0):
    """Robot-frame observation of a sign straight ahead at (x, y)."""
    return Observation(marker_id=marker_id, room=room, x=x, y=y, yaw=yaw,
                       dist=math.hypot(x, y), err=0.05, side_px=80.0)


def perception():
    p = object.__new__(RoomPerception)
    p.min_hits = 3
    p.reset()
    return p


class BriefSightingTests(unittest.TestCase):
    def test_two_agreeing_sightings_confirm_a_sign(self):
        m = MarkerMap()
        m.add(sign(16, 'W03', 1.0, 0.0, math.pi), (0.0, 0.0, 0.0))
        self.assertNotIn(16, m.confirmed())
        m.add(sign(16, 'W03', 1.01, 0.02, math.pi), (0.0, 0.0, 0.0))
        self.assertIn(16, m.confirmed())

    def test_two_disagreeing_sightings_wait_for_a_third(self):
        m = MarkerMap()
        m.add(sign(16, 'W03', 1.0, 0.0, math.pi), (0.0, 0.0, 0.0))
        m.add(sign(16, 'W03', 1.4, 0.0, math.pi), (0.0, 0.0, 0.0))
        self.assertNotIn(16, m.confirmed())
        m.add(sign(16, 'W03', 1.0, 0.0, math.pi), (0.0, 0.0, 0.0))
        self.assertIn(16, m.confirmed())

    def test_a_flipped_facing_does_not_confirm_with_two_hits(self):
        m = MarkerMap()
        m.add(sign(16, 'W03', 1.0, 0.0, math.pi), (0.0, 0.0, 0.0))
        m.add(sign(16, 'W03', 1.0, 0.0, math.pi - math.radians(80)), (0.0, 0.0, 0.0))
        self.assertNotIn(16, m.confirmed())


class LateDoorTests(unittest.TestCase):
    # Door of W03 (signs 16 and 17) on the line x = 0 between y = -0.5 and
    # y = 0.5. The corridor is at x > 0 and the signs face it (map yaw 0).
    LEFT, RIGHT = (0.0, 0.5), (0.0, -0.5)

    def observe(self, p, pose, marker_id, point):
        x, y, th = pose
        dx, dy = point[0] - x, point[1] - y
        c, s = math.cos(-th), math.sin(-th)
        p.map.add(sign(marker_id, 'W03', c * dx - s * dy, s * dx + c * dy, -th), pose)

    def walk(self, p, poses):
        for pose in poses:
            confirmed = p.map.confirmed()
            p._poses.append(tuple(pose))
            if frozenset(confirmed) != p._confirmed_ids:
                p._relocate(confirmed)
            else:
                p.locator.update(confirmed, pose)

    def test_door_confirmed_inside_the_room_still_explains_the_entry(self):
        p = perception()
        corridor = [(2.0 - 0.1 * i, 0.0, math.pi) for i in range(15)]
        # One sign is mapped in the corridor; the other only gets its
        # confirming frames after the robot is already inside W03.
        for _ in range(3):
            self.observe(p, corridor[0], 17, self.LEFT)
        self.observe(p, corridor[0], 16, self.RIGHT)
        self.walk(p, corridor)
        inside = [(-1.0 - 0.1 * i, 0.0, math.pi) for i in range(10)]
        self.walk(p, inside)
        self.assertIsNone(p.room)
        self.observe(p, (-1.5, 0.0, 0.0), 16, self.RIGHT)
        self.observe(p, (-1.5, 0.0, 0.0), 16, self.RIGHT)
        self.walk(p, [(-1.5, 0.0, 0.0)])
        self.assertEqual(p.room, 'W03')

    def test_restore_history_and_live_replay_agree(self):
        history = [{'pose': [2.0 - 0.2 * i, 0.0, math.pi], 'observations': []} for i in range(20)]
        p = perception()
        p.restore_history(history)
        self.assertIsNone(p.room)
        for marker_id, point in ((17, self.LEFT), (16, self.RIGHT)):
            for _ in range(3):
                self.observe(p, (-1.8, 0.0, 0.0), marker_id, point)
        self.walk(p, [(-1.8, 0.0, 0.0)])
        self.assertEqual(p.room, 'W03')


if __name__ == '__main__':
    unittest.main()
