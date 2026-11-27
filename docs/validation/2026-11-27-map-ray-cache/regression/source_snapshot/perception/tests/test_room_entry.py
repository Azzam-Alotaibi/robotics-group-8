"""Drives into every marked room on the Webots stand-in and checks the room label.

For each door in the evaluation scan plan the robot does the door scan
(240 deg turn in place), turns to face the door using odometry, drives 1.5 m
into the room and reverses back out. Only the camera and odometry go into
RoomPerception; the true pose is used to check when entered/left fired.
Wheels don't slip here, as for Pioneer3dx in Webots. An optional camera
noise level works like the Webots Camera noise field.

--grid-pose gives RoomPerception a pose like the grid Markov localiser's
instead of odometry: the true pose plus gaussian noise, then snapped to the
centre of a 0.2 m cell and to one of 36 heading bins, as estimate() returns
the most likely cell. The noise here is independent per step; a real filter's
error drifts and can stick, so treat these numbers as a best case.

Run from the repository root:
    python perception/tests/test_room_entry.py [--noise N] [--grid-pose SD_CM SD_DEG]
"""
import argparse
import json
import math
import os
import random
import sys

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, REPO)
sys.path.insert(0, HERE)
import webots_mock  # noqa: E402
from perception.room_perception import CAMERA_MOUNTS, RoomPerception  # noqa: E402

FOV = {"turtlebot3": 0.7854, "pioneer3dx": 1.0472}
DRIVES = {"turtlebot3": {"left": "left wheel motor", "right": "right wheel motor",
                         "radius": 0.033, "axle": 0.160},
          "pioneer3dx": {"left": "left wheel", "right": "right wheel",
                         "radius": 0.0975, "axle": 0.33}}
TURN_RATE = 0.5   # rad/s
SPEED = 0.5       # m/s
INSIDE = 1.5      # m driven past the door line
# entered/left should fire once the robot is through the 0.3 m band, within a frame or two
LATE = 0.3 + 2 * SPEED * 0.192


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def grid_pose_model(sd_m, sd_rad, seed, cell=0.2, bins=36):
    rng = random.Random(seed)
    ox, oy = rng.uniform(0, cell), rng.uniform(0, cell)   # grid origin is arbitrary
    width = 2 * math.pi / bins

    def model(x, y, th):
        x, y, th = x + rng.gauss(0, sd_m), y + rng.gauss(0, sd_m), th + rng.gauss(0, sd_rad)
        return (ox + (math.floor((x - ox) / cell) + 0.5) * cell,
                oy + (math.floor((y - oy) / cell) + 0.5) * cell,
                (round((th + math.pi) / width) % bins) * width - math.pi)
    return model


class Run:
    def __init__(self, robot, markers, scan, noise=0.0, pose_model=None):
        board = 0.15 * 512 / 384
        tex = {m["id"]: cv2.imread(os.path.join(REPO, "worlds", "textures", f"aruco_{m['id']}.png"),
                                   cv2.IMREAD_GRAYSCALE) for m in markers}
        self.drive = DRIVES[robot]
        self.sim = webots_mock.Sim(robot, self.drive, CAMERA_MOUNTS[robot], markers, board,
                                   tex.__getitem__, fov=FOV[robot], slip=1.0, noise=noise)
        self.sim.pose = (scan["x"], scan["y"], scan["start_yaw"])
        self.perception = RoomPerception(self.sim.camera, self.sim.timestep, robot=robot)
        self.pose_model = pose_model
        self.odom = list(self.sim.pose)
        self.prev = (0.0, 0.0)
        self.events = []
        ms = [m for m in markers if m["door"] == scan["door"]]
        self.door = ((ms[0]["x"] + ms[1]["x"]) / 2, (ms[0]["y"] + ms[1]["y"]) / 2)
        self.facing = tuple(ms[0]["facing"])

    def true_side(self):
        x, y, _ = self.sim.pose
        return (x - self.door[0]) * self.facing[0] + (y - self.door[1]) * self.facing[1]

    def step(self, wl, wr):
        self.sim.left.setVelocity(wl)
        self.sim.right.setVelocity(wr)
        self.sim.advance()
        r, axle = self.drive["radius"], self.drive["axle"]
        l, rr = self.sim.enc_l.getValue(), self.sim.enc_r.getValue()
        dl, dr = (l - self.prev[0]) * r, (rr - self.prev[1]) * r
        self.prev = (l, rr)
        dc, dth = (dl + dr) / 2, (dr - dl) / axle
        x, y, th = self.odom
        self.odom = [x + dc * math.cos(th + dth / 2), y + dc * math.sin(th + dth / 2), wrap(th + dth)]
        pose = self.pose_model(*self.sim.pose) if self.pose_model else tuple(self.odom)
        upd = self.perception.step(self.sim.time, pose=pose)
        if upd is not None:
            if upd.entered:
                self.events.append(("in", upd.entered, self.true_side()))
            if upd.left:
                self.events.append(("out", upd.left, self.true_side()))

    def turn(self, rate, steps):
        w = rate * self.drive["axle"] / 2 / self.drive["radius"]
        for _ in range(steps):
            self.step(-w, w)

    def face(self, heading):
        # proportional turn on the odometry heading
        for _ in range(400):
            err = wrap(heading - self.odom[2])
            if abs(err) < math.radians(0.5):
                return
            self.turn(max(-TURN_RATE, min(TURN_RATE, 2 * err)), 1)

    def drive_for(self, dist, speed):
        w = speed / self.drive["radius"]
        start = self.odom[:2]
        while math.hypot(self.odom[0] - start[0], self.odom[1] - start[1]) < dist:
            self.step(w, w)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--noise", type=float, default=0.0, help="Webots camera noise field")
    ap.add_argument("--grid-pose", nargs=2, type=float, metavar=("SD_CM", "SD_DEG"),
                    help="use a grid-localiser-like pose instead of odometry")
    args = ap.parse_args()
    failures = 0
    for robot in FOV:
        markers = json.load(open(os.path.join(REPO, "worlds", f"aruco_eval_{robot}_markers.json")))["markers"]
        truth = {m["id"]: m for m in markers}
        plan = json.load(open(os.path.join(REPO, "worlds", f"aruco_eval_{robot}_scans.json")))
        pose_src = (f"grid pose, noise {args.grid_pose[0]:g} cm {args.grid_pose[1]:g} deg"
                    if args.grid_pose else "odometry pose")
        print(f"{robot}, camera noise {args.noise}, {pose_src}")
        map_err = []
        for i, scan in enumerate(plan["scans"]):
            model = (grid_pose_model(args.grid_pose[0] / 100, math.radians(args.grid_pose[1]), seed=i)
                     if args.grid_pose else None)
            run = Run(robot, markers, scan, args.noise, model)
            run.turn(-TURN_RATE, math.ceil(scan["sweep"] / TURN_RATE * 1000 / run.sim.timestep))
            door_map = {k: v for k, v in run.perception.marker_map().items() if v["room"] == scan["room"]}
            mapped = sorted(door_map)
            errs = [math.hypot(v["x"] - truth[k]["x"], v["y"] - truth[k]["y"]) * 100 for k, v in door_map.items()]
            map_err += errs
            run.face(math.atan2(-run.facing[1], -run.facing[0]))
            run.drive_for(scan["standoff"] + INSIDE, SPEED)
            inside = run.perception.room
            run.drive_for(scan["standoff"] + INSIDE, -SPEED)
            ev = [(k, r) for k, r, _ in run.events]
            sides = [s for _, _, s in run.events]
            ok = (len(mapped) == 2 and run.perception.door_room == scan["room"]
                  and ev == [("in", scan["room"]), ("out", scan["room"])]
                  and inside == scan["room"] and run.perception.room is None
                  and -LATE <= sides[0] < 0 < sides[1] <= LATE)
            failures += not ok
            where = ", ".join(f"{k} {r} at {s:+.2f} m" for k, r, s in run.events) or "no events"
            print(f"  {scan['door']:<20} mapped {mapped} (err max {max(errs, default=float('nan')):.1f} cm), "
                  f"{where}  {'ok' if ok else 'FAIL'}")
        if map_err:
            map_err.sort()
            print(f"  door marker map error: median {map_err[len(map_err) // 2]:.1f}, max {map_err[-1]:.1f} cm")

    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
