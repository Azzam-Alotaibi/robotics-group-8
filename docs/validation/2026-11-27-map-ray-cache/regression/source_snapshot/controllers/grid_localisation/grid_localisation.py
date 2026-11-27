"""Pioneer3dx controller with fixed-map Grid Markov localisation.

This is a separate controller; Letian's robot_interface is preserved.
Exactly one component owns the wheel motors. No ground-truth API is used here.
"""

from datetime import datetime
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from controller import Robot, Keyboard
from localisation import GridMap, GridMarkov, relative_motion, wrap_angle
from simulated_sensors import OdometryNoise, LidarNoise


def main():
    if len(sys.argv) != 2:
        raise ValueError("Set controllerArgs to a localisation configuration path relative to project root")
    config_path = ROOT / sys.argv[1]
    config = json.loads(config_path.read_text(encoding="utf-8"))
    grid = GridMap.load(ROOT / config["map"])
    initial_pose = config["initial_pose_map"]
    estimator = GridMarkov(grid, **config.get("filter", {}))
    estimator.initialise(initial_pose, **config.get("initial_uncertainty", {}))
    odometry_noise = OdometryNoise.from_config(ROOT / "config" / "noise.json")
    lidar_noise = LidarNoise.from_config(ROOT / "config" / "noise.json")
    robot = Robot()
    dt = int(robot.getBasicTimeStep())
    devices = {}
    for name in ("lidar", "camera", "left wheel sensor", "right wheel sensor", "left wheel", "right wheel"):
        devices[name] = robot.getDevice(name)
        if devices[name] is None:
            raise RuntimeError(f"Missing device: {name}")
    lidar, camera = devices["lidar"], devices["camera"]
    left_sensor, right_sensor = devices["left wheel sensor"], devices["right wheel sensor"]
    left_motor, right_motor = devices["left wheel"], devices["right wheel"]
    for sensor in (lidar, camera, left_sensor, right_sensor):
        sensor.enable(dt)
    if lidar.getNumberOfLayers() != 1:
        raise ValueError("A single planar LiDAR layer is required")
    lidar.enablePointCloud()
    keyboard = robot.getKeyboard()
    keyboard.enable(dt)
    for motor in (left_motor, right_motor):
        motor.setPosition(float("inf"))
        motor.setVelocity(0)
    demo = config.get("known_map_test_only", False)
    emitter = robot.getDevice("localisation telemetry") if demo else None
    radius, axle = .0975, .33
    settle_until = robot.getTime() + 1
    while robot.getTime() < settle_until:
        if robot.step(dt) == -1:
            return
    previous_left, previous_right = left_sensor.getValue(), right_sensor.getValue()
    odom = [0.0, 0.0, 0.0]
    last_filter_odom = None
    last_report = -math.inf
    start = robot.getTime()
    sensor_pose = tuple(config["lidar_pose_robot"])
    log_dir = ROOT / "logs"
    log_dir.mkdir(exist_ok=True)
    path = log_dir / ("localisation_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f") + ".jsonl")
    print(f"LOCALISATION: {grid.frame}; log: {path}", flush=True)
    print("Known-map automatic test" if demo else "Manual W/S, A/D, Space; click the 3D view", flush=True)
    try:
        with path.open("x", encoding="utf-8") as log:
            log.write(json.dumps({"type": "metadata", "config": config, "map_frame": grid.frame,
                                  "lidar_angles": "atan2(y,x) from native point cloud",
                                  "wheel_radius_m": radius, "axle_length_m": axle}) + "\n")
            while robot.step(dt) != -1:
                now = robot.getTime()
                left, right = left_sensor.getValue(), right_sensor.getValue()
                if not all(math.isfinite(v) for v in (left, right, previous_left, previous_right)):
                    raise RuntimeError("Non-finite wheel encoder reading")
                dl, dr = (left - previous_left) * radius, (right - previous_right) * radius
                dl, dr = odometry_noise.apply(dl, dr)
                previous_left, previous_right = left, right
                ds, da = (dl + dr) / 2, (dr - dl) / axle
                odom[0] += ds * math.cos(odom[2] + da / 2)
                odom[1] += ds * math.sin(odom[2] + da / 2)
                odom[2] = float(wrap_angle(odom[2] + da))
                motion = (0, 0, 0) if last_filter_odom is None else relative_motion(last_filter_odom, odom)
                update = last_filter_odom is None or math.hypot(*motion[:2]) >= .06 or abs(motion[2]) >= .05
                if update:
                    estimator.predict(*motion)
                    # Point coordinates remove ambiguity over scan endpoints/bin centres.
                    points = lidar.getPointCloud()
                    ranges = [math.hypot(p.x, p.y) for p in points]
                    ranges = lidar_noise.apply(ranges)
                    angles = [math.atan2(p.y, p.x) for p in points]
                    estimator.correct(ranges, angles, lidar.getMinRange(), lidar.getMaxRange(), sensor_pose)
                    record = {"type": "estimate", "simulation_time_s": now,
                              "odometry": dict(zip(("x_m", "y_m", "theta_rad"), odom)),
                              "pose": estimator.estimate(), **estimator.last_update}
                    log.write(json.dumps(record, allow_nan=False) + "\n")
                    if emitter is not None:
                        emitter.send(json.dumps(record).encode("utf-8"))
                    last_filter_odom = tuple(odom)
                    if now - last_report >= 1:
                        p = record["pose"]
                        print(f"MAP pose x={p['x_m']:.2f}, y={p['y_m']:.2f}, heading={math.degrees(p['theta_rad']):.1f}; beams={record['used_beams']}", flush=True)
                        log.flush()
                        last_report = now
                if demo:
                    elapsed = now - start
                    if elapsed < 11.7:
                        v, omega = .12, 0
                    elif elapsed < 14.84:
                        v, omega = 0, .5
                    elif elapsed < 31.5:
                        v, omega = .12, 0
                    else:
                        v, omega = 0, 0
                else:
                    keys = set()
                    key = keyboard.getKey()
                    while key != -1:
                        keys.add(key & Keyboard.KEY)
                        key = keyboard.getKey()
                    v = .12 * (int(ord("W") in keys) - int(ord("S") in keys))
                    omega = .5 * (int(ord("A") in keys) - int(ord("D") in keys))
                    if ord(" ") in keys:
                        v, omega = 0, 0
                valid = [r for r in lidar.getRangeImage() if math.isfinite(r) and r > 0]
                if not valid or min(valid) < .35:
                    v, omega = 0, 0
                left_motor.setVelocity((v - omega * axle / 2) / radius)
                right_motor.setVelocity((v + omega * axle / 2) / radius)
    finally:
        left_motor.setVelocity(0)
        right_motor.setVelocity(0)


if __name__ == "__main__":
    main()
