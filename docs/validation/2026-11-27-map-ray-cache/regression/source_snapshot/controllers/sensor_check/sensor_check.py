from controller import Robot
import math

robot = Robot()
timestep = int(robot.getBasicTimeStep())

# Get and validate all required devices.
device_names = [
    "lidar",
    "camera",
    "left wheel sensor",
    "right wheel sensor",
    "left wheel",
    "right wheel",
]

devices = {}
for name in device_names:
    device = robot.getDevice(name)
    if device is None:
        raise RuntimeError(f"Device not found: {name}")
    devices[name] = device

lidar = devices["lidar"]
camera = devices["camera"]
left_sensor = devices["left wheel sensor"]
right_sensor = devices["right wheel sensor"]
left_motor = devices["left wheel"]
right_motor = devices["right wheel"]

# Enable sensors.
for sensor in (lidar, camera, left_sensor, right_sensor):
    sensor.enable(timestep)

# Enable velocity control and initially stop both wheels.
for motor in (left_motor, right_motor):
    motor.setPosition(float("inf"))
    motor.setVelocity(0.0)

# Robot geometry, in metres.
WHEEL_RADIUS = 0.0975
AXLE_LENGTH = 0.33

# Rotation test settings.
TARGET_ANGLE = math.radians(90.0)
WHEEL_SPEED = 0.5
MAX_TEST_TIME = 10.0
STOP_DISTANCE = 0.35

# Odometry relative to the initial robot frame.
x = 0.0
y = 0.0
theta = 0.0

print("Waiting for the robot to settle.", flush=True)

settle_until = robot.getTime() + 1.0
simulation_running = True

while robot.getTime() < settle_until:
    if robot.step(timestep) == -1:
        simulation_running = False
        break

if simulation_running:
    previous_left = left_sensor.getValue()
    previous_right = right_sensor.getValue()

    if not all(
        math.isfinite(v)
        for v in (previous_left, previous_right)
    ):
        raise RuntimeError("Invalid initial encoder readings.")

    start_time = robot.getTime()
    next_print = start_time
    stopped = False

    print("Starting a 90-degree counterclockwise turn.", flush=True)

    try:
        while robot.step(timestep) != -1:
            current_left = left_sensor.getValue()
            current_right = right_sensor.getValue()

            if not all(
                math.isfinite(v)
                for v in (current_left, current_right)
            ):
                raise RuntimeError("Invalid wheel encoder readings.")

            # Convert encoder changes into wheel travel distances.
            dl = (current_left - previous_left) * WHEEL_RADIUS
            dr = (current_right - previous_right) * WHEEL_RADIUS
            previous_left = current_left
            previous_right = current_right

            # Integrate differential-drive odometry.
            ds = (dl + dr) / 2.0
            dtheta = (dr - dl) / AXLE_LENGTH

            midpoint_heading = theta + dtheta / 2.0
            x += ds * math.cos(midpoint_heading)
            y += ds * math.sin(midpoint_heading)

            # Keep the angle unwrapped to measure this turn.
            theta += dtheta

            ranges = lidar.getRangeImage()
            valid_ranges = [
                r for r in ranges
                if math.isfinite(r) and r > 0.0
            ]
            nearest = min(valid_ranges) if valid_ranges else None

            stop_reason = None
            if theta >= TARGET_ANGLE:
                stop_reason = "Target angle reached."
            elif nearest is None:
                stop_reason = "No valid LiDAR ranges."
            elif nearest < STOP_DISTANCE:
                stop_reason = "Obstacle within the stop distance."
            elif robot.getTime() - start_time >= MAX_TEST_TIME:
                stop_reason = "Test timed out."

            # Once stopped, do not restart automatically.
            if stop_reason is not None and not stopped:
                stopped = True
                print(f"STOP: {stop_reason}", flush=True)

            # Opposite wheel speeds produce a left turn in place.
            left_motor.setVelocity(0.0 if stopped else -WHEEL_SPEED)
            right_motor.setVelocity(0.0 if stopped else WHEEL_SPEED)

            if robot.getTime() >= next_print:
                nearest_text = (
                    f"{nearest:.3f} m"
                    if nearest is not None else "unavailable"
                )
                camera_text = (
                    "ready" if camera.getImage() else "waiting"
                )
                state_text = "STOPPED" if stopped else "TURNING"

                print(
                    f"Time={robot.getTime() - start_time:.1f} s | "
                    f"x={x:.4f} m | y={y:.4f} m | "
                    f"heading={math.degrees(theta):.2f} deg | "
                    f"nearest={nearest_text} | "
                    f"camera={camera_text} | "
                    f"{state_text}",
                    flush=True,
                )
                next_print = robot.getTime() + 0.5

    finally:
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)