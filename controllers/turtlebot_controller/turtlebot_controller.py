# TurtleBot3 Burger controller: keyboard driving (W/S/A/D, Space to stop), wheel odometry, LiDAR front-obstacle stop, ArUco room detection, and CSV logging.

import csv
import math
import os

from controller import Robot
from aruco_rooms import ArucoDetector, RoomTracker, webots_gray

WHEEL_RADIUS = 0.033    # m
AXLE_LENGTH = 0.160     # m, distance between wheels
LINEAR_SPEED = 0.2      # m/s (max about 0.22)
ANGULAR_SPEED = 1.0     # rad/s
STOP_DISTANCE = 0.25    # m
FRONT_RAYS = 20         # rays each side of straight ahead

MARKER_SIZE = 0.15      # m, side of the black part, same as SIZE in make_markers.py
ARUCO_PERIOD = 0.2      # s, how often to run detection


robot = Robot()
timestep = int(robot.getBasicTimeStep())

def get_device(name):
    device = robot.getDevice(name)
    if device is None:
        print("Device not found:", name)
        print("Devices on this robot:")
        for i in range(robot.getNumberOfDevices()):
            print("   ", robot.getDeviceByIndex(i).getName())
        raise SystemExit
    return device


left_motor = get_device("left wheel motor")
right_motor = get_device("right wheel motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
max_wheel_speed = left_motor.getMaxVelocity()


left_encoder = get_device("left wheel sensor")
right_encoder = get_device("right wheel sensor")
left_encoder.enable(timestep)
right_encoder.enable(timestep)


lidar = get_device("LDS-01")
lidar.enable(timestep)
camera = get_device("camera")
# only render as often as ArUco runs, a 640x480 frame every step slows the sim down
camera_period = timestep * max(1, round(ARUCO_PERIOD * 1000 / timestep))
camera.enable(camera_period)
print(f"camera: {camera.getWidth()}x{camera.getHeight()} px, "
      f"fov={camera.getFov():.4f} rad, period={camera_period} ms")

# camera sits 0.07 m ahead of the robot centre: extensionSlot Pose x = -0.03
# (TurtleBot3Burger.proto) plus Camera translation x = 0.1 (world file)
aruco = ArucoDetector.from_webots(camera, marker_size=MARKER_SIZE, cam_offset=(0.07, 0.0))
tracker = RoomTracker()
next_aruco = 0.0

keyboard = robot.getKeyboard()
keyboard.enable(timestep)

robot.step(timestep)
prev_left = left_encoder.getValue()
prev_right = right_encoder.getValue()

x = 0.0
y = 0.0
theta = 0.0

project_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
log_dir = os.path.join(project_dir, "logs")
os.makedirs(log_dir, exist_ok=True)
log_file = open(os.path.join(log_dir, "turtlebot_odometry.csv"), "w", newline="")
writer = csv.writer(log_file)
writer.writerow(["time_s", "x_m", "y_m", "theta_rad", "front_distance_m"])

print("Click the 3D view, then use W/S/A/D to drive and Space to stop.")
next_print = robot.getTime()


def read_pressed_keys():
    keys = set()
    key = keyboard.getKey()
    while key != -1:
        keys.add(key)
        key = keyboard.getKey()
    return keys


def front_distance(ranges):
    # Nearest obstacle straight ahead (the middle rays of a 360° Webots LiDAR point forward).
    middle = len(ranges) // 2
    sector = ranges[middle - FRONT_RAYS: middle + FRONT_RAYS + 1]
    valid = [r for r in sector if math.isfinite(r) and r > 0.0]
    if len(valid) == 0:
        return float("inf")
    return min(valid)


while robot.step(timestep) != -1:

    left = left_encoder.getValue()
    right = right_encoder.getValue()
    d_left = (left - prev_left) * WHEEL_RADIUS     # distance moved by left wheel
    d_right = (right - prev_right) * WHEEL_RADIUS  # distance moved by right wheel
    prev_left = left
    prev_right = right

    d_centre = (d_left + d_right) / 2.0            # distance moved by robot centre
    d_theta = (d_right - d_left) / AXLE_LENGTH     # change in heading

    x += d_centre * math.cos(theta + d_theta / 2.0)
    y += d_centre * math.sin(theta + d_theta / 2.0)
    theta += d_theta
    theta = math.atan2(math.sin(theta), math.cos(theta))  # keep between -pi and pi

    ranges = lidar.getRangeImage()
    front = front_distance(ranges)

    keys = read_pressed_keys()
    forward = 0
    turn = 0
    if ord("W") in keys:
        forward += 1
    if ord("S") in keys:
        forward -= 1
    if ord("A") in keys:
        turn += 1
    if ord("D") in keys:
        turn -= 1
    if ord(" ") in keys:
        forward = 0
        turn = 0

    v = LINEAR_SPEED * forward      # linear speed (m/s)
    w = ANGULAR_SPEED * turn        # angular speed (rad/s)

    if v > 0 and front < STOP_DISTANCE:
        v = 0.0

    left_speed = (v - w * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    right_speed = (v + w * AXLE_LENGTH / 2.0) / WHEEL_RADIUS
    left_speed = max(-max_wheel_speed, min(max_wheel_speed, left_speed))
    right_speed = max(-max_wheel_speed, min(max_wheel_speed, right_speed))
    left_motor.setVelocity(left_speed)
    right_motor.setVelocity(right_speed)

    now = robot.getTime()

    # no need to run ArUco every step
    if now >= next_aruco:
        next_aruco = now + ARUCO_PERIOD
        gray = webots_gray(camera)
        obs = aruco.detect(gray) if gray is not None else []
        for o in obs:
            print(f"  aruco id={o.marker_id} room={o.room} dist={o.dist:.2f} m  "
                  f"x={o.x:.2f} y={o.y:.2f} yaw={math.degrees(o.yaw):.0f} deg  "
                  f"reproj={o.err:.2f} px")
        room = tracker.update(obs)
        if room:
            print("  at door of:", room)

    if now >= next_print:
        print(f"t={now:6.1f} s  x={x:6.2f} m  y={y:6.2f} m  "
              f"heading={math.degrees(theta):6.1f} deg  front={front:4.2f} m")
        writer.writerow([round(now, 3), round(x, 4), round(y, 4),
                         round(theta, 4), round(front, 3)])
        log_file.flush()
        next_print = now + 1.0

log_file.close()
