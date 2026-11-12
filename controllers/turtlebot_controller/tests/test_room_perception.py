"""End-to-end check of RoomPerception with a fake Webots camera.

The robot sits at a known pose, a marker is rendered where it would appear
in the camera, and the marker map position is compared with the true one.
This covers the camera offset, the robot-to-map transform and the room
confirmation, which the synthetic detector test does not.

Run from the controller folder:
    python tests/test_room_perception.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import test_aruco_synthetic as synth  # noqa: E402
from aruco_rooms import ArucoDetector, ROOM_TABLE  # noqa: E402
from room_perception import CAMERA_OFFSET, RoomPerception  # noqa: E402

TIMESTEP = 32
POS_TOL = 0.03   # m
YAW_TOL = 5.0    # deg


class FakeCamera:
    def __init__(self, w, h, fov):
        self.w, self.h, self.fov = w, h, fov
        self.frame = None
        self.period = None

    def enable(self, period):
        self.period = period

    def getWidth(self):
        return self.w

    def getHeight(self):
        return self.h

    def getFov(self):
        return self.fov

    def getImage(self):
        if self.frame is None:
            return None
        return cv2.cvtColor(self.frame, cv2.COLOR_GRAY2BGRA).tobytes()


def run_case(robot_pose, marker_id, fwd, left, turn, frames=4):
    """Marker sits `fwd` ahead / `left` of the camera; returns map entry and truth."""
    cam = FakeCamera(synth.W, synth.H, synth.FOV)
    perception = RoomPerception(cam, TIMESTEP)
    det = ArucoDetector(synth.W, synth.H, synth.FOV, synth.SIZE)
    img, true_yaw_robot, _ = synth.render(det, marker_id, fwd, left, turn)

    px, py, th = robot_pose
    rx, ry = CAMERA_OFFSET[0] + fwd, CAMERA_OFFSET[1] + left
    truth = (px + math.cos(th) * rx - math.sin(th) * ry,
             py + math.sin(th) * rx + math.cos(th) * ry,
             math.degrees(th) + true_yaw_robot)

    rooms = []
    for k in range(frames):
        cam.frame = img
        upd = perception.step(k * 0.2, pose=robot_pose)
        if upd is not None and upd.new_door_room:
            rooms.append(upd.new_door_room)
    return perception.marker_map().get(marker_id), truth, rooms, cam.period


def main():
    failures = 0
    cases = [
        ((-34.0, 11.5, math.radians(132.9)), 0, 1.80, 0.10, 0),
        ((-34.0, 11.5, math.radians(149.4)), 0, 1.70, 0.60, -30),
        ((5.0, -3.0, math.radians(-90.0)), 1, 1.00, 0.0, 20),
        ((0.0, 0.0, 0.0), 1, 2.40, -0.40, 40),
    ]
    for pose, mid, fwd, left, turn in cases:
        m, truth, rooms, period = run_case(pose, mid, fwd, left, turn)
        if m is None:
            print(f"pose {pose} id {mid}: not on the map  FAIL")
            failures += 1
            continue
        e_pos = math.hypot(m["x"] - truth[0], m["y"] - truth[1])
        e_yaw = synth.angle_diff(math.degrees(m["yaw"]), truth[2])
        ok = e_pos < POS_TOL and e_yaw < YAW_TOL and rooms == [ROOM_TABLE[mid]]
        failures += not ok
        print(f"id {mid} fwd {fwd} left {left} turn {turn:3d}: pos err {e_pos * 100:4.1f} cm, "
              f"yaw err {e_yaw:4.1f} deg, rooms {rooms}, hits {m['hits']}  {'ok' if ok else 'FAIL'}")

    # no pose: still detects, but the map stays empty
    cam = FakeCamera(synth.W, synth.H, synth.FOV)
    perception = RoomPerception(cam, TIMESTEP)
    img, _, _ = synth.render(ArucoDetector(synth.W, synth.H, synth.FOV, synth.SIZE), 0, 1.5, 0, 0)
    seen = 0
    for k in range(4):
        cam.frame = img
        upd = perception.step(k * 0.2, pose=None)
        seen += len(upd.observations)
    no_pose_ok = seen == 4 and perception.marker_map() == {}
    failures += not no_pose_ok
    print(f"no pose: {seen} detections, map {perception.marker_map()}  {'ok' if no_pose_ok else 'FAIL'}")

    # frames come only every period, steps in between return None
    cam.frame = img
    p2 = RoomPerception(cam, TIMESTEP)
    got = [p2.step(t) is not None for t in (0.0, 0.032, 0.064, 0.2)]
    rate_ok = got == [True, False, False, True] and cam.period == 192
    failures += not rate_ok
    print(f"rate: {got}, camera period {cam.period} ms  {'ok' if rate_ok else 'FAIL'}")

    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
