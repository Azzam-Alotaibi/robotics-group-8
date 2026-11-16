"""Door scan test for the ArUco perception, on TurtleBot3 or Pioneer3dx.

Goes to each door in the scan plan (from place_markers.py --eval) and turns on
the spot so both door markers pass the camera, once per turn rate.
Supervisor is only used here to move the robot and log the true pose;
perception still only gets the camera image and odometry.

Writes logs/aruco_eval_<robot>_<time>.jsonl, see tools/analyse_door_scans.py.
"""
import json
import math
import os
import sys
import time

from controller import Supervisor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "controllers", "turtlebot_controller"))
from room_perception import CAMERA_MOUNTS, RoomPerception  # noqa: E402

# wheel names and geometry per robot
DRIVES = {
    "turtlebot3": {"left": "left wheel motor", "right": "right wheel motor",
                   "radius": 0.033, "axle": 0.160},
    "pioneer3dx": {"left": "left wheel", "right": "right wheel",
                   "radius": 0.0975, "axle": 0.33},
}


def plan_path():
    args = sys.argv[1:]
    if "--plan" not in args:
        sys.exit("aruco_eval needs --plan <scans.json> in controllerArgs")
    return os.path.join(ROOT, args[args.index("--plan") + 1])


def detect_robot(robot):
    names = {robot.getDeviceByIndex(i).getName() for i in range(robot.getNumberOfDevices())}
    for name, d in DRIVES.items():
        if d["left"] in names and d["right"] in names:
            return name
    sys.exit(f"unknown robot, devices: {sorted(names)}")


def true_pose(node):
    x, y, _ = node.getPosition()
    r = node.getOrientation()   # 3x3, row major
    return x, y, math.atan2(r[3], r[0])


def true_pitch(node):
    """Body pitch, nose up is positive."""
    r = node.getOrientation()
    return math.asin(max(-1.0, min(1.0, r[6])))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    sup = Supervisor()
    timestep = int(sup.getBasicTimeStep())
    plan = json.load(open(plan_path()))
    robot_name = detect_robot(sup)
    if robot_name != plan["robot"]:
        sys.exit(f"plan is for {plan['robot']} but this robot is {robot_name}")
    drive = DRIVES[robot_name]

    left = sup.getDevice(drive["left"])
    right = sup.getDevice(drive["right"])
    for m in (left, right):
        m.setPosition(float("inf"))
        m.setVelocity(0.0)
    enc_l = sup.getDevice("left wheel sensor")
    enc_r = sup.getDevice("right wheel sensor")
    enc_l.enable(timestep)
    enc_r.enable(timestep)

    camera = sup.getDevice("camera")
    perception = RoomPerception(camera, timestep, robot=robot_name)
    me = sup.getSelf()
    trans_f, rot_f = me.getField("translation"), me.getField("rotation")
    spawn_z = trans_f.getSFVec3f()[2]

    os.makedirs(os.path.join(ROOT, "logs"), exist_ok=True)
    stem = os.path.join(ROOT, "logs", f"aruco_eval_{robot_name}_{time.strftime('%Y%m%d_%H%M%S')}")
    log_path, n = stem + ".jsonl", 1
    while os.path.exists(log_path):   # two runs in the same second
        log_path, n = f"{stem}_{n}.jsonl", n + 1
    log = open(log_path, "x")

    def write(rec):
        log.write(json.dumps(rec) + "\n")

    write({"type": "meta", "robot": robot_name, "plan": os.path.relpath(plan_path(), ROOT),
           "timestep_ms": timestep, "camera_period_ms": perception.camera_period,
           "every": perception.every, "width": camera.getWidth(), "height": camera.getHeight(),
           "fov": camera.getFov(), "camera_noise": plan.get("camera_noise", 0.0),
           "mount": CAMERA_MOUNTS[robot_name],
           "min_side_px": perception.detector.min_side_px, "drive": drive})
    print("aruco_eval:", perception.describe())
    print(f"aruco_eval: {len(plan['scans'])} doors x {len(plan['rates'])} rates, log {log_path}")

    step_no = 0

    def step():
        # perception needs every step to stay in phase with the camera
        nonlocal step_no
        if sup.step(timestep) == -1:
            log.close()
            sys.exit(0)
        step_no += 1

    run = 0
    for rate in plan["rates"]:
        for scan in plan["scans"]:
            run += 1
            # move to the start pose and let the robot settle
            left.setVelocity(0.0)
            right.setVelocity(0.0)
            trans_f.setSFVec3f([scan["x"], scan["y"], spawn_z])
            rot_f.setSFRotation([0.0, 0.0, 1.0, scan["start_yaw"]])
            me.resetPhysics()
            for _ in range(int(plan["settle_s"] * 1000 / timestep)):
                step()
                perception.step(sup.getTime())   # just keeps the frame count going

            # start odometry from the known start pose
            ox, oy, oth = true_pose(me)
            prev_l, prev_r = enc_l.getValue(), enc_r.getValue()
            perception.reset()
            write({"type": "scan", "run": run, "room": scan["room"], "door": scan["door"],
                   "rate": rate, "step": step_no, "time": sup.getTime(),
                   "start_true": true_pose(me), "plan": scan})

            # turn clockwise on the spot
            wheel = rate * drive["axle"] / 2 / drive["radius"]
            left.setVelocity(wheel)
            right.setVelocity(-wheel)
            n_steps = int(math.ceil(scan["sweep"] / rate * 1000 / timestep))
            for _ in range(n_steps):
                step()
                l, r = enc_l.getValue(), enc_r.getValue()
                dl = (l - prev_l) * drive["radius"]
                dr = (r - prev_r) * drive["radius"]
                prev_l, prev_r = l, r
                dc, dth = (dl + dr) / 2, (dr - dl) / drive["axle"]
                ox += dc * math.cos(oth + dth / 2)
                oy += dc * math.sin(oth + dth / 2)
                oth = wrap(oth + dth)

                tx, ty, tth = true_pose(me)
                write({"type": "step", "run": run, "step": step_no, "time": sup.getTime(),
                       "true": [tx, ty, tth], "pitch": true_pitch(me), "odom": [ox, oy, oth]})
                upd = perception.step(sup.getTime(), pose=(ox, oy, oth))
                if upd is not None:
                    rec = upd.to_dict()
                    rec.update({"type": "frame", "run": run, "step": step_no})
                    write(rec)
                    if upd.new_door_room:
                        print(f"  run {run} {scan['door']} @ {rate} rad/s: at door of {upd.new_door_room}")

            left.setVelocity(0.0)
            right.setVelocity(0.0)
            write({"type": "end", "run": run, "step": step_no, "end_true": true_pose(me),
                   "end_odom": [ox, oy, oth], "map": {str(k): v for k, v in perception.marker_map().items()}})
            log.flush()

    log.close()
    print(f"aruco_eval: done, {run} runs, log {log_path}")
    sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
    while sup.step(timestep) != -1:
        pass


if __name__ == "__main__":
    main()
