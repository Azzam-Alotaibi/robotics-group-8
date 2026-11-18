from controller import Robot, Keyboard
from pathlib import Path
from datetime import datetime
import json
import math
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from simulated_sensors import OdometryNoise, LidarNoise

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get and validate the required devices.
names = [
    "lidar",
    "camera",
    "left wheel sensor",
    "right wheel sensor",
    "left wheel",
    "right wheel",
]
devices = {}
for name in names:
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Device not found: {name}")
    devices[name] = device

lidar = devices["lidar"]
camera = devices["camera"]
left_encoder = devices["left wheel sensor"]
right_encoder = devices["right wheel sensor"]
left_motor = devices["left wheel"]
right_motor = devices["right wheel"]

for sensor in (lidar, camera, left_encoder, right_encoder):
    sensor.enable(timestep)

keyboard = robot.getKeyboard()
keyboard.enable(timestep)

for motor in (left_motor, right_motor):
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)

temperature_receiver = robot.getDevice("temperature receiver")
if temperature_receiver is not None:
    temperature_receiver.enable(timestep)
temperature_c = None

# Robot geometry and manual control settings.
WHEEL_RADIUS = 0.0975
AXLE_LENGTH = 0.33
LINEAR_SPEED = 0.12
ANGULAR_SPEED = 0.5
STOP_DISTANCE = 0.35

# Odometry noise level is set in config/noise.json.
odometry_noise = OdometryNoise.from_config(ROOT / "config" / "noise.json")
lidar_noise = LidarNoise.from_config(ROOT / "config" / "noise.json") 

# Log approximately 10 samples per second, aligned to simulation steps.
LOG_STEPS = max(1, math.ceil(100.0 / timestep))

# Use a unique file for each controller run.
project_dir = Path(__file__).resolve().parents[2]
log_dir = project_dir / "logs"
log_dir.mkdir(parents=True, exist_ok=True)
run_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
log_path = log_dir / f"robot_data_{run_id}.jsonl"


def write_json(handle, record):
    handle.write(json.dumps(record, allow_nan=False) + "\n")


def read_keys():
    pressed = set()
    key = keyboard.getKey()
    while key != -1:
        pressed.add(key & Keyboard.KEY)
        key = keyboard.getKey()
    return pressed


print("Waiting for the robot to settle.", flush=True)

# Keep the robot stationary during initialization.
settle_until = robot.getTime() + 1.0
while robot.getTime() < settle_until:
    if robot.step(timestep) == -1:
        raise SystemExit

previous_left = left_encoder.getValue()
previous_right = right_encoder.getValue()

if not all(math.isfinite(v) for v in (previous_left, previous_right)):
    raise RuntimeError("Invalid initial encoder readings.")

# The odometry frame starts at the robot's current pose.
# Its x axis points forward, y axis points left, and z axis points up.
x, y, theta = 0.0, 0.0, 0.0
start_time = robot.getTime()
next_print = start_time
sample_count = 0
step_count = 0

metadata = {
    "type": "metadata",
    "schema_version": 1,
    "robot": "Pioneer3dx",
    "distance_unit": "m",
    "angle_unit": "rad",
    "time_unit": "s",
    "odometry_frame": "initial_robot_pose",
    "wheel_radius_m": WHEEL_RADIUS,
    "axle_length_m": AXLE_LENGTH,
    "odometry_noise": {"level": odometry_noise.level, "seed": odometry_noise.seed},
    "lidar_noise": {"level": lidar_noise.level, "seed": lidar_noise.seed},
    "basic_time_step_ms": timestep,
    "log_period_ms": LOG_STEPS * timestep,
    "lidar": {
        "name": "lidar",
        "horizontal_resolution": lidar.getHorizontalResolution(),
        "number_of_layers": lidar.getNumberOfLayers(),
        "field_of_view_rad": lidar.getFov(),
        "min_range_m": lidar.getMinRange(),
        "max_range_m": lidar.getMaxRange(),
        "scan_order": "native Webots order, left to right per layer",
        "invalid_range": None,
        "mount_translation_m": [0.0, 0.0, 0.3],
        "mount_rotation_axis_angle": [0.0, 0.0, 1.0, 0.0],
    },
    "camera": {
        "width": camera.getWidth(),
        "height": camera.getHeight(),
        "field_of_view_rad": camera.getFov(),
        "mount_translation_m": [0.15, 0.0, 0.25],
        "mount_rotation_axis_angle": [0.0, 0.0, 1.0, 0.0],
        "images_saved": False,
    },
}

slam = None
slam_save_count = 0
save_key_down = False
if '--slam' in sys.argv[1:]:
    from slam import LidarModel, Slam
    from slam.io import save_run
    slam = Slam(LidarModel.from_metadata(metadata))
    print('SLAM enabled. Press M to stop and save a map snapshot.', flush=True)


def save_slam():
    global slam_save_count
    if slam is not None and any(frame.mapped for frame in slam.keyframes):
        destination = log_dir / f'slam_{run_id}_{slam_save_count}'
        save_run(slam, destination, source=log_path)
        slam_save_count += 1
        print(f'SLAM map saved to {destination}', flush=True)

print(f"Log file: {log_path}", flush=True)
print("Click the 3D view to enable keyboard control.", flush=True)
print("W/S: forward/backward | A/D: turn | SPACE: stop", flush=True)
print("Release all movement keys to stop.", flush=True)
print(f"Odometry noise level: {odometry_noise.level}", flush=True)
print(f"LiDAR noise level: {lidar_noise.level}", flush=True)

try:
    with log_path.open("x", encoding="utf-8") as log_file:
        write_json(log_file, metadata)
        log_file.flush()

        while robot.step(timestep) != -1:
            now = robot.getTime()
            left = left_encoder.getValue()
            right = right_encoder.getValue()

            if not all(math.isfinite(v) for v in (left, right)):
                raise RuntimeError("Invalid encoder readings.")

            # Update odometry using wheel encoder increments only.
            dl = (left - previous_left) * WHEEL_RADIUS
            dr = (right - previous_right) * WHEEL_RADIUS
            dl, dr = odometry_noise.apply(dl, dr)
            previous_left, previous_right = left, right

            ds = (dl + dr) / 2.0
            dtheta = (dr - dl) / AXLE_LENGTH
            midpoint = theta + dtheta / 2.0
            x += ds * math.cos(midpoint)
            y += ds * math.sin(midpoint)
            theta = math.atan2(
                math.sin(theta + dtheta),
                math.cos(theta + dtheta),
            )

            if temperature_receiver is not None:
                while temperature_receiver.getQueueLength() > 0:
                    message = json.loads(temperature_receiver.getString())
                    temperature_c = message["temperature_c"]
                    temperature_receiver.nextPacket()

            # Preserve scan indices; encode invalid ranges as JSON null.
            raw_ranges = lidar.getRangeImage()
            ranges = [
                r if math.isfinite(r) and r > 0.0 else None
                for r in raw_ranges
            ]
            ranges = lidar_noise.apply(ranges)
            valid = [r for r in ranges if r is not None]
            nearest = min(valid) if valid else None

            pressed = read_keys()
            forward = int(ord("W") in pressed) - int(ord("S") in pressed)
            turn = int(ord("A") in pressed) - int(ord("D") in pressed)

            v = LINEAR_SPEED * forward
            omega = ANGULAR_SPEED * turn

            # Basic proximity stop using all visible scan directions.
            # The 240-degree lidar does not cover the entire rear sector.
            # This check is not a complete obstacle-avoidance system.
            blocked = nearest is None or nearest < STOP_DISTANCE
            if ord(" ") in pressed or blocked:
                v, omega = 0.0, 0.0

            save_pressed = slam is not None and ord('M') in pressed
            if save_pressed:
                v, omega = 0.0, 0.0

            left_speed = (v - omega * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
            right_speed = (v + omega * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
            left_motor.setVelocity(left_speed)
            right_motor.setVelocity(right_speed)

            # Commands apply to the following simulation interval.
            if step_count % LOG_STEPS == 0:
                if slam is not None:
                    slam.update(ranges, (x, y, theta), now)
                write_json(log_file, {
                    "type": "sample",
                    "time_s": now - start_time,
                    "simulation_time_s": now,
                    "odometry": {"x_m": x, "y_m": y, "theta_rad": theta},
                    "encoders_rad": {"left": left, "right": right},
                    "lidar_ranges_m": ranges,
                    "camera_ready": bool(camera.getImage()),
                    "next_command": {
                        "linear_m_s": v,
                        "angular_rad_s": omega,
                        "left_wheel_rad_s": left_speed,
                        "right_wheel_rad_s": right_speed,
                    },
                    "proximity_stop": blocked,
                    "temperature_c": temperature_c,
                })
                sample_count += 1

            if save_pressed and not save_key_down:
                save_slam()
            save_key_down = save_pressed

            step_count += 1

            if now >= next_print:
                log_file.flush()
                state = "PROXIMITY STOP" if blocked else "READY"
                temp_text = "n/a" if temperature_c is None else f"{temperature_c:.1f} C"
                print(
                    f"x={x:.3f} m | y={y:.3f} m | "
                    f"heading={math.degrees(theta):.1f} deg | "
                    f"temp={temp_text} | "
                    f"samples={sample_count} | {state}",
                    flush=True,
                )
                next_print = now + 1.0

finally:
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
    save_slam()
