from controller import Robot, Keyboard
from pathlib import Path
from datetime import datetime
import json
import math
from motion_guard import guard_motion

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
lidar.enablePointCloud()

keyboard = robot.getKeyboard()
keyboard.enable(timestep)

for motor in (left_motor, right_motor):
    motor.setPosition(float("inf"))
    motor.setAcceleration(8.0)
    motor.setVelocity(0.0)

# Robot geometry and manual control settings.
WHEEL_RADIUS = 0.16
AXLE_LENGTH = 0.68
LINEAR_SPEED = 1.2
FAST_SPEED = 1.5
SLOW_SPEED = 0.2
ANGULAR_SPEED = 0.8
MAX_WHEEL_SPEED = min(left_motor.getMaxVelocity(), right_motor.getMaxVelocity())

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
    modifiers = 0
    key = keyboard.getKey()
    while key != -1:
        modifiers |= key
        pressed.add(key & Keyboard.KEY)
        key = keyboard.getKey()
    return pressed, bool(modifiers & Keyboard.SHIFT), bool(modifiers & Keyboard.CONTROL)


def manual_command(pressed, boost=False, precision=False):
    """Use vehicle-style steering; reverse changes the sign of yaw rate."""
    forward = int(ord("W") in pressed) - int(ord("S") in pressed)
    turn = int(ord("A") in pressed) - int(ord("D") in pressed)
    speed = SLOW_SPEED if precision else FAST_SPEED if boost else LINEAR_SPEED
    linear = speed * forward
    angular = (0.4 if precision else ANGULAR_SPEED) * turn
    if forward < 0:
        angular = -angular
    if ord(" ") in pressed:
        return 0.0, 0.0
    # Scale both commands together to respect the wheel limit in fast turns.
    peak = (abs(linear) + abs(angular) * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    if peak > MAX_WHEEL_SPEED:
        scale = MAX_WHEEL_SPEED / peak
        linear *= scale
        angular *= scale
    return linear, angular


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
    "schema_version": 2,
    "robot": "FactoryInspectionRobot",
    "distance_unit": "m",
    "angle_unit": "rad",
    "time_unit": "s",
    "odometry_frame": "initial_robot_pose",
    "wheel_radius_m": WHEEL_RADIUS,
    "axle_length_m": AXLE_LENGTH,
    "basic_time_step_ms": timestep,
    "log_period_ms": LOG_STEPS * timestep,
    "motion_guard": "directional_braking_sweep_v1",
    "steering_mode": "vehicle_style_reverse_yaw",
    "speed_settings_m_s": {"normal": LINEAR_SPEED, "fast": FAST_SPEED, "precision": SLOW_SPEED},
    "max_wheel_speed_rad_s": MAX_WHEEL_SPEED,
    "lidar": {
        "name": "lidar",
        "horizontal_resolution": lidar.getHorizontalResolution(),
        "number_of_layers": lidar.getNumberOfLayers(),
        "field_of_view_rad": lidar.getFov(),
        "min_range_m": lidar.getMinRange(),
        "max_range_m": lidar.getMaxRange(),
        "scan_order": "native Webots order, left to right per layer",
        "invalid_range": None,
        "mount_translation_m": [0.28, 0.0, 0.42],
        "mount_rotation_axis_angle": [0.0, 0.0, 1.0, 0.0],
    },
    "camera": {
        "width": camera.getWidth(),
        "height": camera.getHeight(),
        "field_of_view_rad": camera.getFov(),
        "mount_translation_m": [0.36, 0.0, 0.50],
        "mount_rotation_axis_angle": [0.0, 0.0, 1.0, 0.0],
        "images_saved": False,
    },
}

print(f"Log file: {log_path}", flush=True)
print("Click the 3D view to enable keyboard control.", flush=True)
print("W/S: forward/backward | A/D: turn | SPACE: stop", flush=True)
print("Vehicle-style steering: reverse flips yaw direction. A/D alone turn in place.", flush=True)
print(f"SHIFT: fast {FAST_SPEED:.1f} m/s | CTRL: precision {SLOW_SPEED:.1f} m/s | Normal: {LINEAR_SPEED:.1f} m/s", flush=True)
print("Release all movement keys to stop.", flush=True)
print("Directional protection enabled. Reverse is limited to 0.2 m/s; the rear lidar sector is blind.", flush=True)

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

            # Preserve scan indices; encode invalid ranges as JSON null.
            raw_ranges = lidar.getRangeImage()
            ranges = [
                r if math.isfinite(r) and r > 0.0 else None
                for r in raw_ranges
            ]
            valid = [r for r in ranges if r is not None]
            nearest = min(valid) if valid else None

            pressed, boost, precision = read_keys()
            v, omega = manual_command(pressed, boost, precision)

            # Transform native lidar points into the robot's local frame.
            # The guard checks the requested path instead of all directions.
            points = [(p.x + 0.28, p.y) for p in lidar.getPointCloud()]
            requested_v, requested_omega = v, omega
            scan_ready = len(raw_ranges) == lidar.getHorizontalResolution() and any(
                math.isfinite(r) and r >= lidar.getMinRange() for r in raw_ranges
            )
            v, omega, guard_state = guard_motion(
                points, v, omega, scan_ready,
                ds / (timestep / 1000.0), dtheta / (timestep / 1000.0),
            )
            blocked = guard_state in ("PATH BLOCKED", "SCAN NOT READY")
            if ord(" ") in pressed:
                v, omega = 0.0, 0.0
                guard_state = "MANUAL STOP"

            left_speed = (v - omega * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
            right_speed = (v + omega * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
            left_motor.setVelocity(left_speed)
            right_motor.setVelocity(right_speed)

            # Commands apply to the following simulation interval.
            if step_count % LOG_STEPS == 0:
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
                    "guard_state": guard_state,
                    "requested_command": {"linear_m_s": requested_v, "angular_rad_s": requested_omega},
                    "nearest_visible_return_m": nearest,
                })
                sample_count += 1

            step_count += 1

            if now >= next_print:
                log_file.flush()
                state = guard_state
                print(
                    f"x={x:.3f} m | y={y:.3f} m | "
                    f"heading={math.degrees(theta):.1f} deg | "
                    f"samples={sample_count} | {state}",
                    flush=True,
                )
                next_print = now + 1.0

finally:
    left_motor.setVelocity(0.0)
    right_motor.setVelocity(0.0)
