from controller import Robot, Keyboard
from pathlib import Path
from datetime import datetime
import json
import math
import sys
import argparse

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from simulated_sensors import OdometryNoise, LidarNoise
from integration.motion_guard import guard_motion

parser = argparse.ArgumentParser()
parser.add_argument('--slam', action='store_true')
parser.add_argument('--rooms', action='store_true')
parser.add_argument('--inspection-config', default='config/inspection.json')
args = parser.parse_args()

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
    motor.setAcceleration(8.0)
    motor.setVelocity(0.0)

temperature_receiver = robot.getDevice("temperature receiver")
if temperature_receiver is not None:
    temperature_receiver.enable(timestep)
temperature_c = None
temperature_received_time = -math.inf

# Robot geometry and manual control settings.
WHEEL_RADIUS = 0.0975
AXLE_LENGTH = 0.33
LINEAR_SPEED = 0.12
ANGULAR_SPEED = 0.5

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
pose_pipeline = None
perception = None
perception_update = None
slam_save_count = 0
pending_action = None
integration_fault = None
mission = None
mission_saved = False
mission_key_down = set()
previous_action_keys = set()
ray_count = lidar.getHorizontalResolution()
ray_angles = [lidar.getFov() / 2 - (i + .5) * lidar.getFov() / ray_count for i in range(ray_count)]
if args.slam:
    from integration.pose_pipeline import PosePipeline
    settings = json.loads((ROOT / args.inspection_config).read_text(encoding='utf-8'))
    pose_pipeline = PosePipeline(metadata, settings)
    slam = pose_pipeline.slam
    print('SLAM enabled. M: save snapshot. H: freeze map and start localisation.', flush=True)
if args.rooms:
    from perception import RoomPerception
    perception = RoomPerception(camera, timestep, robot='pioneer3dx')
    print('Room perception enabled. Door mapping starts after the frozen-map handoff.', flush=True)
metadata['integration'] = {'slam': args.slam, 'rooms': args.rooms,
                         'map_frame': 'first_SLAM_observation', 'guard': 'directional_braking_sweep'}


def save_mission(now):
    global mission_saved
    if mission is not None and not mission_saved:
        path = log_dir / f'inspection_{run_id}_{int(now*1000)}.json'
        record = mission.summary(now)
        record['pose_source'] = 'GridMarkov_plus_unconsumed_encoder_motion'
        record['map_directory'] = str(pose_pipeline.frozen_directory)
        record['room'] = perception.room if perception is not None else None
        path.write_text(json.dumps(record, allow_nan=False, indent=2), encoding='utf-8')
        mission_saved = True
        print(f'INSPECTION {mission.state}: {path}', flush=True)


def save_slam():
    global slam_save_count
    if slam is not None and pose_pipeline.mode == 'mapping' and any(frame.mapped for frame in slam.keyframes):
        destination = log_dir / f'slam_{run_id}_{slam_save_count}'
        pose_pipeline.snapshot(destination, source=log_path)
        slam_save_count += 1
        print(f'SLAM map saved to {destination}', flush=True)

print(f"Log file: {log_path}", flush=True)
print("Click the 3D view to enable keyboard control.", flush=True)
print("W/S: forward/backward | A/D: turn | SPACE: stop", flush=True)
print("Release all movement keys to stop.", flush=True)
print("After H handoff: N starts uniform inspection; B starts adaptive inspection. Movement keys or Space cancel.", flush=True)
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
            raw_dl = (left - previous_left) * WHEEL_RADIUS
            raw_dr = (right - previous_right) * WHEEL_RADIUS
            dl, dr = raw_dl, raw_dr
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
                    temperature_received_time = now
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

            pose_state = None
            if pose_pipeline is not None:
                pose_state = pose_pipeline.update(ranges, (x, y, theta), now)

            # Call every simulation step; the module gates camera frames itself.
            # Mapping poses can change at loop closure, so do not accumulate a
            # marker map until the SLAM map has been frozen into a fixed frame.
            if perception is not None:
                perception_pose = (pose_pipeline.pose if pose_pipeline is not None
                                   and pose_pipeline.mode == 'localising' else None)
                perception_update = perception.step(now, pose=perception_pose)
                if perception_update is not None:
                    write_json(log_file, {'type': 'perception', 'simulation_time_s': now,
                                         'frame': 'map' if perception_pose is not None else None,
                                         **perception_update.to_dict()})
                    if perception_update.entered or perception_update.left:
                        print(f'ROOM: entered={perception_update.entered} left={perception_update.left}', flush=True)

            pressed = read_keys()
            forward = int(ord("W") in pressed) - int(ord("S") in pressed)
            turn = int(ord("A") in pressed) - int(ord("D") in pressed)

            v = LINEAR_SPEED * forward
            omega = ANGULAR_SPEED * turn

            mission_keys = pressed & {ord('N'), ord('B')}
            manual_override = bool(pressed & {ord('W'), ord('S'), ord('A'), ord('D'), ord(' '), ord('M'), ord('H')})
            if pressed & {ord('M'), ord('H')}:
                v, omega = 0.0, 0.0
            if mission is not None and mission.state in ('inspecting','returning') and manual_override:
                mission.cancel()
                save_mission(now)
            if mission_keys - mission_key_down and (mission is None or mission.state in ('complete','cancelled','incomplete')):
                if pose_pipeline is None or pose_pipeline.mode != 'localising':
                    print('INSPECTION refused: first freeze a learned map using H.', flush=True)
                    write_json(log_file, {'type':'inspection_refused','simulation_time_s':now,
                                         'reason':'frozen_map_required'})
                else:
                    from integration.inspection import InspectionMission
                    strategy = 'adaptive' if ord('B') in mission_keys else 'uniform'
                    try:
                        mission = InspectionMission(pose_pipeline.filter.map, pose_pipeline.pose, strategy,
                                                    **settings.get('inspection', {}))
                        mission_saved = False
                        # Return to the entrance in the learned map frame, not the
                        # robot's arbitrary inspection starting point.
                        home = mission.cell((0,0))
                        if not mission.is_free(home) or not mission.plan(mission.home,home,set()):
                            raise ValueError('Entrance is not reachable on the frozen known-free map')
                        mission.home = home
                        print(f'INSPECTION started: {strategy}, {len(mission.candidates)} candidates', flush=True)
                        write_json(log_file, {'type':'inspection_started','simulation_time_s':now,
                                             'strategy':strategy,'candidates':len(mission.candidates)})
                    except ValueError as error:
                        mission = None
                        print(f'INSPECTION refused: {error}', flush=True)
                        write_json(log_file, {'type':'inspection_refused','simulation_time_s':now,
                                             'reason':str(error)})
            mission_key_down = mission_keys
            if mission is not None and mission.state in ('inspecting','returning') and not manual_override:
                measured_temperature = temperature_c if now-temperature_received_time <= .5 else None
                samples_before = len(mission.samples)
                v, omega = mission.update(pose_pipeline.pose, ranges, ray_angles, measured_temperature, now)
                if len(mission.samples) > samples_before:
                    mission.samples[-1]['room'] = perception.room if perception is not None else None
                if mission.state in ('complete','incomplete'):
                    save_mission(now)

            action_keys = pressed & {ord('M'), ord('H')}
            if pose_pipeline is not None and pose_pipeline.mode == 'mapping' and pending_action is None:
                if ord('H') in action_keys - previous_action_keys:
                    pending_action = ('freeze', now)
                elif ord('M') in action_keys - previous_action_keys:
                    pending_action = ('snapshot', now)
            previous_action_keys = action_keys
            if pending_action is not None:
                v, omega = 0.0, 0.0
                # Stop and settle before expensive optimisation or switching frames.
                left_motor.setVelocity(0.0)
                right_motor.setVelocity(0.0)
                if now - pending_action[1] >= .6 and max(abs(raw_dl), abs(raw_dr)) < .0001:
                    action = pending_action[0]
                    try:
                        pose_pipeline.update(ranges, (x, y, theta), now, force=True)
                        if action == 'freeze':
                            destination = log_dir / f'slam_{run_id}_{slam_save_count}'
                            # Reserve each path even if loading/initialising rejects it.
                            slam_save_count += 1
                            handoff = pose_pipeline.freeze(destination, source=log_path)
                            if perception is not None:
                                perception.reset()
                            write_json(log_file, {'type': 'handoff', 'simulation_time_s': now,
                                                 'directory': str(destination), **handoff})
                            print(f'LOCALISATION enabled using {destination}', flush=True)
                        else:
                            save_slam()
                        integration_fault = None
                    except (ValueError, RuntimeError, OSError) as error:
                        integration_fault = str(error)
                        print(f'INTEGRATION: {action} refused: {error}. Remain stopped and check the map/config.', flush=True)
                        write_json(log_file, {'type':'integration_error', 'simulation_time_s':now,
                                             'action':action, 'error':str(error)})
                    pending_action = None

            scan_ready = len(raw_ranges) == ray_count and any(
                r > 0 and not math.isnan(r) for r in raw_ranges)
            dt = timestep / 1000.0
            v, omega, guard_state = guard_motion(ranges, ray_angles, v, omega, scan_ready,
                                                (raw_dl + raw_dr) / (2 * dt),
                                                (raw_dr - raw_dl) / (AXLE_LENGTH * dt))
            blocked = guard_state in ('path_blocked', 'scan_not_ready')
            if ord(' ') in pressed:
                integration_fault = None
            if integration_fault is not None:
                v, omega = 0.0, 0.0
                guard_state = 'integration_fault_press_space_to_acknowledge'
            if ord(' ') in pressed or (pose_pipeline is not None and pose_pipeline.mapping_limit
                                       and pose_pipeline.mode == 'mapping'):
                v, omega = 0.0, 0.0
                guard_state = 'mapping_limit' if pose_pipeline is not None and pose_pipeline.mapping_limit else 'manual_stop'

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
                    "temperature_c": temperature_c,
                    "pose_estimate": pose_pipeline.describe() if pose_pipeline is not None else None,
                    "door_room": perception.door_room if perception is not None else None,
                    "room": perception.room if perception is not None else None,
                    "guard_state": guard_state,
                    "nearest_visible_return_m": nearest,
                    "inspection_state": mission.state if mission is not None else None,
                })
                sample_count += 1

            step_count += 1

            if now >= next_print:
                log_file.flush()
                state = guard_state.upper()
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
    if mission is not None and not mission_saved:
        mission.cancel()
        save_mission(robot.getTime())
    save_slam()
