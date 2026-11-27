"""Checks RoomPerception with a fake camera: marker map position against
the truth, room confirmation and frame timing, on both robots.

Run from the repository root:
    python perception/tests/test_room_perception.py
"""
import math
import os
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(HERE, "..", "..")))
sys.path.insert(0, HERE)
import test_aruco_synthetic as synth  # noqa: E402
from perception.aruco_rooms import ArucoDetector, ROOM_TABLE  # noqa: E402
from perception.room_perception import CAMERA_MOUNTS, RoomPerception  # noqa: E402

TIMESTEP = 32
POS_TOL = 0.03   # m
YAW_TOL = synth.YAW_TOL   # same facing tolerance as the detector test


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


def run_case(robot, robot_pose, marker_id, fwd, left, turn, frames=4):
    """Marker sits `fwd` ahead / `left` of the camera; returns map entry and truth."""
    cam = FakeCamera(synth.W, synth.H, synth.FOV)
    perception = RoomPerception(cam, TIMESTEP, robot=robot)
    det = ArucoDetector(synth.W, synth.H, synth.FOV, synth.SIZE)
    img, true_yaw_robot, _ = synth.render(det, marker_id, fwd, left, turn)

    px, py, th = robot_pose
    rx, ry = CAMERA_MOUNTS[robot][0] + fwd, CAMERA_MOUNTS[robot][1] + left
    truth = (px + math.cos(th) * rx - math.sin(th) * ry,
             py + math.sin(th) * rx + math.cos(th) * ry,
             math.degrees(th) + true_yaw_robot)

    rooms = []
    cam.frame = img
    for k in range(frames * perception.every):
        upd = perception.step(k * TIMESTEP / 1000, pose=robot_pose)
        if upd is not None and upd.new_door_room:
            rooms.append(upd.new_door_room)
    return perception.marker_map().get(marker_id), truth, rooms, cam.period


CAMERA_FOV = {"turtlebot3": 0.7854, "pioneer3dx": 1.0472}


def main():
    failures = 0
    # all within 1.8 m so the marker is big enough on both cameras
    cases = [
        ((-34.0, 11.5, math.radians(132.9)), 0, 1.80, 0.10, 0),
        ((-34.0, 11.5, math.radians(149.4)), 0, 1.60, 0.40, -30),
        ((5.0, -3.0, math.radians(-90.0)), 1, 1.00, 0.0, 20),
        ((0.0, 0.0, 0.0), 1, 1.40, -0.30, 40),
    ]
    for robot, fov in CAMERA_FOV.items():
        synth.FOV = fov
        for pose, mid, fwd, left, turn in cases:
            m, truth, rooms, period = run_case(robot, pose, mid, fwd, left, turn)
            if m is None:
                print(f"{robot} pose {pose} id {mid}: not on the map  FAIL")
                failures += 1
                continue
            e_pos = math.hypot(m["x"] - truth[0], m["y"] - truth[1])
            e_yaw = synth.angle_diff(math.degrees(m["yaw"]), truth[2])
            ok = e_pos < POS_TOL and e_yaw < YAW_TOL and rooms == [ROOM_TABLE[mid]]
            failures += not ok
            print(f"{robot:<10} id {mid} fwd {fwd} left {left:4.1f} turn {turn:3d}: "
                  f"pos err {e_pos * 100:4.1f} cm, yaw err {e_yaw:4.1f} deg, "
                  f"rooms {rooms}, hits {m['hits']}  {'ok' if ok else 'FAIL'}")
    synth.FOV = CAMERA_FOV["turtlebot3"]

    # no pose: still detects, but the map stays empty
    cam = FakeCamera(synth.W, synth.H, synth.FOV)
    perception = RoomPerception(cam, TIMESTEP, robot="turtlebot3")
    img, _, _ = synth.render(ArucoDetector(synth.W, synth.H, synth.FOV, synth.SIZE), 0, 1.5, 0, 0)
    cam.frame = img
    seen = 0
    for k in range(4 * perception.every):
        upd = perception.step(k * TIMESTEP / 1000, pose=None)
        if upd is not None:
            seen += len(upd.observations)
    no_pose_ok = seen == 4 and perception.marker_map() == {}
    failures += not no_pose_ok
    print(f"no pose: {seen} detections, map {perception.marker_map()}  {'ok' if no_pose_ok else 'FAIL'}")

    # a frame is processed on every 6th step (6 x 32 ms = 192 ms) and nowhere else
    p2 = RoomPerception(cam, TIMESTEP, robot="turtlebot3")
    got = [i + 1 for i in range(13) if p2.step(i * TIMESTEP / 1000) is not None]
    rate_ok = got == [6, 12] and cam.period == 192
    failures += not rate_ok
    print(f"rate: processed on steps {got}, camera period {cam.period} ms  {'ok' if rate_ok else 'FAIL'}")

    # the project robot is the default
    default_ok = RoomPerception(cam, TIMESTEP).robot == "pioneer3dx"
    failures += not default_ok
    print(f"default robot: {RoomPerception(cam, TIMESTEP).robot}  {'ok' if default_ok else 'FAIL'}")

    # unknown robot names are refused rather than silently using a wrong mount
    try:
        RoomPerception(cam, TIMESTEP, robot="pioneer")
        failures += 1
        print("unknown robot: accepted  FAIL")
    except ValueError:
        print("unknown robot: refused  ok")

    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
