from controller import Robot, Keyboard
from pathlib import Path
from datetime import datetime
import json
import math
import sys
import argparse
from dataclasses import asdict

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from simulated_sensors import OdometryNoise, LidarNoise
from integration.motion_guard import guard_motion
from integration.robot_geometry import pioneer_clearance
from integration.rear_clearance import rear_clear
from integration.proximity import sonar_observations
from integration.recovery import ClearanceRecovery
from integration.localisation_guard import LocalisationGuard
from integration.mission_lifecycle import InspectionStartup
from integration.safety_scan import SAFETY_MOUNT,body_observations

parser = argparse.ArgumentParser()
parser.add_argument('--slam', action='store_true')
parser.add_argument('--rooms', action='store_true')
parser.add_argument('--auto', action='store_true', help='Explore, freeze and inspect without keyboard input')
parser.add_argument('--strategy', choices=('uniform','adaptive','route'), default='uniform')
parser.add_argument('--mapping-only', action='store_true', help='Stop after autonomous map handoff')
parser.add_argument('--load-map', help='Resume at the matching saved physical checkpoint')
parser.add_argument('--inspection-config', default='config/inspection.json')
args = parser.parse_args()
if args.auto or args.load_map:
    args.slam = True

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
safety_lidar=robot.getDevice('safety lidar')
if safety_lidar is not None:safety_lidar.enable(timestep)

for sensor in (lidar, camera, left_encoder, right_encoder):
    sensor.enable(timestep)

# The existing sonar ring also observes the Hokuyo's blind sector.
sonars=[robot.getDevice(f'so{i}') for i in range(16)]
for sensor in sonars:
    if sensor is not None:sensor.enable(timestep)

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
safety_noise=LidarNoise(lidar_noise.level,lidar_noise.seed+7919)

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

if safety_lidar is not None:
    metadata['safety_lidar']={
        'horizontal_resolution':safety_lidar.getHorizontalResolution(),
        'number_of_layers':safety_lidar.getNumberOfLayers(),
        'field_of_view_rad':safety_lidar.getFov(),
        'min_range_m':safety_lidar.getMinRange(),'max_range_m':safety_lidar.getMaxRange(),
        'mount_translation_m':list(SAFETY_MOUNT),
        'mount_rotation_axis_angle':[0.,0.,1.,0.],
        'purpose':'Low shelf collision observations; occupancy layer, not ICP or pose measurement'}

slam = None
pose_pipeline = None
perception = None
perception_update = None
perception_history = []
slam_save_count = 0
pending_action = None
integration_fault = None
mission = None
explorer = None
recovery = ClearanceRecovery()
recent_trail = []
encoder_trail = []
auto_inspection_pending = False
auto_startup = None
mission_saved = False
mission_key_down = set()
previous_action_keys = set()
ray_count = lidar.getHorizontalResolution()
ray_angles = [lidar.getFov() / 2 - (i + .5) * lidar.getFov() / ray_count for i in range(ray_count)]
safety_angles=([safety_lidar.getFov()/2-(i+.5)*safety_lidar.getFov()/safety_lidar.getHorizontalResolution()
                for i in range(safety_lidar.getHorizontalResolution())] if safety_lidar is not None else [])
localisation_guard = LocalisationGuard()
if args.slam:
    from integration.pose_pipeline import PosePipeline
    settings = json.loads((ROOT / args.inspection_config).read_text(encoding='utf-8'))
    localisation_guard = LocalisationGuard(**settings.get('localisation_guard', {}))
    if settings.get('require_safety_lidar',False) and safety_lidar is None:
        raise RuntimeError('This configuration requires the low safety lidar; update the robot world')
    pose_pipeline = PosePipeline(metadata, settings)
    slam = pose_pipeline.slam
    if args.load_map:
        pose_pipeline.resume(ROOT / args.load_map)
        auto_inspection_pending = args.auto
    elif args.auto:
        from integration.exploration import FrontierExplorer
        explorer = FrontierExplorer(**settings.get('exploration', {}))
    print('SLAM enabled. M: save snapshot. H: freeze map and start localisation.', flush=True)
if args.rooms:
    from perception import RoomPerception
    perception = RoomPerception(camera, timestep, robot='pioneer3dx')
    if args.load_map:
        checkpoint = (ROOT/args.load_map)/'perception_checkpoint.json'
        if checkpoint.exists():
            perception.restore_history(json.loads(checkpoint.read_text(encoding='utf-8')))
    print('Room perception enabled. Door mapping starts after the frozen-map handoff.', flush=True)
metadata['integration'] = {'slam': args.slam, 'rooms': args.rooms,
                         'map_frame': 'first_SLAM_observation', 'guard': 'directional_braking_sweep'}


def save_mission(now):
    global mission_saved
    if mission is not None and not mission_saved:
        path = log_dir / f'inspection_{run_id}_{int(now*1000)}.json'
        record = mission.summary(now)
        if hasattr(mission, 'localisation_recovery'):
            record['localisation_recovery'] = dict(mission.localisation_recovery)
        record['pose_source'] = 'GridMarkov_plus_unconsumed_encoder_motion'
        record['map_directory'] = str(pose_pipeline.frozen_directory)
        record['room'] = perception.room if perception is not None else None
        path.write_text(json.dumps(record, allow_nan=False, indent=2), encoding='utf-8')
        mission_saved = True
        print(f'INSPECTION {mission.state}: {path}', flush=True)


def save_exploration(now):
    if explorer.navigator is not None:
        explorer.navigator.grid.save(log_dir/f'mapping_view_{run_id}.json')
    record = explorer.summary(now)
    (log_dir/f'exploration_{run_id}.json').write_text(
        json.dumps(record, indent=2), encoding='utf-8')
    write_json(log_file, {'type':'exploration_finished', 'simulation_time_s':now, **record})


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
print("After H handoff: N starts uniform inspection; B starts adaptive; R starts route order. Movement keys or Space cancel.", flush=True)
print('E: autonomous frontier exploration. --auto also freezes and inspects on successful exploration.', flush=True)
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
            encoder_trail=[(t,p) for t,p in encoder_trail if now-t<15.]
            if not encoder_trail or math.dist((x,y),encoder_trail[-1][1])>.04:
                encoder_trail.append((now,(x,y)))
            encoder_behind=(x-.2*math.cos(theta),y-.2*math.sin(theta))
            encoder_reverse=any(math.dist(encoder_behind,p)<.08 for _,p in encoder_trail)
            sonar_values=[sensor.getValue() if sensor is not None else None for sensor in sonars]
            rear_values=sonar_values[8:]
            rear_observed_clear=rear_clear(rear_values)
            reverse_permitted=encoder_reverse or rear_observed_clear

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
            # Positive infinity is an explicit no-return beam: it clears space
            # to the sensor limit without creating a wall. NaN/null stays invalid.
            # Preserve this distinction in the log so offline replay agrees.
            ranges = [lidar.getMaxRange() if raw == math.inf else
                      (min(r, lidar.getMaxRange()) if r is not None else None)
                      for raw,r in zip(raw_ranges,ranges)]
            valid = [r for r in ranges if r is not None]
            nearest = min(valid) if valid else None
            sonar_ranges,sonar_angles=sonar_observations(sonar_values)
            safety_ranges=None
            safety_raw=[]
            low_ranges=[];low_angles=[]
            if safety_lidar is not None:
                safety_raw=safety_lidar.getRangeImage()
                safety_ranges=safety_noise.apply([r if math.isfinite(r) and r>0 else None for r in safety_raw])
                safety_ranges=[safety_lidar.getMaxRange() if raw==math.inf else
                               min(r,safety_lidar.getMaxRange()) if r is not None else None
                               for raw,r in zip(safety_raw,safety_ranges)]
                low_ranges,low_angles=body_observations(safety_ranges,safety_angles,
                    safety_lidar.getMinRange(),safety_lidar.getMaxRange())
            drive_ranges=ranges+sonar_ranges
            drive_angles=ray_angles+sonar_angles
            drive_ranges+=low_ranges;drive_angles+=low_angles

            pose_state = None
            if pose_pipeline is not None:
                try:
                    pose_state = pose_pipeline.update(ranges, (x, y, theta), now,safety_ranges=safety_ranges)
                except (ValueError, RuntimeError) as error:
                    if integration_fault != str(error):
                        write_json(log_file, {'type':'estimation_error','simulation_time_s':now,
                                             'error':str(error)})
                    integration_fault = str(error)
                    if mission is not None and mission.state in ('inspecting','returning'):
                        mission.state,mission.reason = 'incomplete','estimation_error'
                        save_mission(now)
                    if explorer is not None and explorer.state in ('exploring', 'scanning'):
                        explorer.state,explorer.reason = 'incomplete','estimation_error'
                        save_exploration(now)

            # Call every simulation step; the module gates camera frames itself.
            # Mapping poses can change at loop closure, so do not accumulate a
            # marker map until the SLAM map has been frozen into a fixed frame.
            if perception is not None:
                perception_pose = (pose_pipeline.pose if pose_pipeline is not None
                                   and pose_pipeline.mode == 'localising' else None)
                perception_update = perception.step(now, pose=perception_pose)
                if perception_update is not None:
                    if pose_pipeline is not None and pose_pipeline.mode == 'mapping' and slam.keyframes:
                        from slam.geometry import between
                        perception_history.append((len(slam.keyframes)-1,
                            between(slam.keyframes[-1].odometry,[x,y,theta]),
                            [asdict(o) for o in perception_update.observations]))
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

            mission_keys = pressed & {ord('N'), ord('B'), ord('R')}
            if auto_inspection_pending and pressed & {ord('W'),ord('S'),ord('A'),ord('D'),ord(' '),ord('M'),ord('H')}:
                auto_inspection_pending,auto_startup=False,None
            if auto_inspection_pending:
                v,omega=0.,0.
                report=pose_pipeline.describe()
                if auto_startup is None:
                    auto_startup=InspectionStartup(localisation_guard,now,report)
                readiness=auto_startup.update(now,report)
                if readiness['state']=='ready_to_start':
                    mission_keys = {ord({'adaptive': 'B', 'route': 'R'}.get(args.strategy, 'N'))}
                    auto_inspection_pending = False
                elif readiness['state']=='failed':
                    auto_inspection_pending = False
                    failure={'type':'inspection_refused','simulation_time_s':now,
                             'reason':'Localisation startup timed out while stopped',
                             'diagnostics':readiness}
                    write_json(log_file,failure)
                    (ROOT/'inspection_start_failure.json').write_text(json.dumps(failure))
            manual_override = bool(pressed & {ord('W'), ord('S'), ord('A'), ord('D'), ord(' '), ord('M'), ord('H')})
            if pressed & {ord('M'), ord('H')}:
                v, omega = 0.0, 0.0
            if mission is not None and mission.state in ('inspecting','returning','paused_localisation') and manual_override:
                mission.cancel()
                save_mission(now)
            if explorer is not None and manual_override:
                explorer.cancel()
            if ord('E') in pressed and ord('E') not in previous_action_keys and pose_pipeline is not None and pose_pipeline.mode == 'mapping':
                from integration.exploration import FrontierExplorer
                explorer = FrontierExplorer(**settings.get('exploration', {}))
            if explorer is not None and explorer.state not in ('complete','incomplete','cancelled'):
                if pose_pipeline.mapping_limit:
                    explorer.state,explorer.reason = 'incomplete','mapping_limit'
                v,omega = explorer.update(slam, pose_pipeline.pose, drive_ranges, drive_angles, now,
                                         settings.get('map_resolution_m',.2),scan_yaw=theta,
                                         odometry=(x,y,theta),allow_reverse=reverse_permitted,prepare_handoff=args.auto)
                if explorer.state in ('complete','incomplete'):
                    save_exploration(now)
                    if args.auto and explorer.state == 'complete':
                        pending_action = ('freeze',now)
            if mission_keys - mission_key_down and (mission is None or mission.state in ('complete','cancelled','incomplete','paused_localisation')):
                if pose_pipeline is None or pose_pipeline.mode != 'localising':
                    print('INSPECTION refused: first freeze a learned map using H.', flush=True)
                    write_json(log_file, {'type':'inspection_refused','simulation_time_s':now,
                                         'reason':'frozen_map_required'})
                else:
                    from integration.inspection import InspectionMission
                    strategy = ('adaptive' if ord('B') in mission_keys else
                                'route' if ord('R') in mission_keys else 'uniform')
                    entrance_diagnostics=None
                    previous_mission = mission
                    try:
                        health_reasons = localisation_guard.reasons(pose_pipeline.describe())
                        if health_reasons:
                            raise ValueError('Localisation not ready: ' + ', '.join(health_reasons))
                        mission = InspectionMission(pose_pipeline.navigation_map, pose_pipeline.pose, strategy,
                                                    **settings.get('inspection', {}))
                        mission_saved = False
                        # Return to the entrance in the learned map frame, not the
                        # robot's arbitrary inspection starting point.
                        home = mission.cell((0,0))
                        if not mission.is_free(home) or not mission.plan(mission.home,home,set()):
                            entrance_diagnostics=mission.navigation_diagnostics(home)
                            entrance_diagnostics['target_kind']='entrance'
                            raise ValueError('Entrance is not reachable on the frozen known-free map')
                        mission.home = home
                        mission.home_position=(0.,0.)
                        print(f'INSPECTION started: {strategy}, {len(mission.candidates)} candidates', flush=True)
                        write_json(log_file, {'type':'inspection_started','simulation_time_s':now,
                                             'strategy':strategy,'candidates':len(mission.candidates)})
                    except ValueError as error:
                        mission = previous_mission if previous_mission is not None and previous_mission.state == 'paused_localisation' else None
                        print(f'INSPECTION refused: {error}', flush=True)
                        write_json(log_file, {'type':'inspection_refused','simulation_time_s':now,
                                             'reason':str(error),'diagnostics':entrance_diagnostics})
            mission_key_down = mission_keys
            if mission is not None and mission.state in ('inspecting','returning','paused_localisation') and not manual_override:
                measured_temperature = temperature_c if now-temperature_received_time <= .5 else None
                samples_before = len(mission.samples)
                previous_mission_state = mission.state
                previous_recovery_state = getattr(mission, 'localisation_recovery', {}).get('state')
                v, omega = localisation_guard.step(mission, pose_pipeline.describe(),
                                          pose_pipeline.pose, drive_ranges, drive_angles, measured_temperature, now, recovery_time_s=now,
                                          odometry=(x,y,theta),allow_reverse=reverse_permitted)
                if mission.state == 'paused_localisation' and previous_mission_state != mission.state:
                    recovery.cancel()
                    write_json(log_file, {'type':'localisation_paused', 'simulation_time_s':now,
                                         'reason':mission.reason, 'pose_estimate':pose_pipeline.describe()})
                    save_mission(now)
                recovery_status = getattr(mission, 'localisation_recovery', None)
                if recovery_status and recovery_status['state'] != previous_recovery_state:
                    write_json(log_file, {'type':'localisation_recovery', 'simulation_time_s':now,
                                         **recovery_status})
                    if previous_recovery_state is not None:
                        mission_saved = False
                        if mission.state == 'paused_localisation':
                            save_mission(now)
                if previous_mission_state == 'paused_localisation' and mission.state in ('inspecting','returning'):
                    mission_saved = False
                    write_json(log_file, {'type':'localisation_resumed', 'simulation_time_s':now,
                                         'phase':mission.state, 'recovery':recovery_status})
                if len(mission.samples) > samples_before:
                    mission.samples[-1]['room'] = perception.room if perception is not None else None
                    # Preserve each confirmed stop immediately, including its
                    # actual readings, rather than waiting for the final file.
                    write_json(log_file, {'type':'inspection_sample', 'simulation_time_s':now,
                                         'sample':dict(mission.samples[-1]),
                                         'completed':len(mission.samples), 'remaining':len(mission.remaining)})
                if mission.state in ('complete','incomplete'):
                    save_mission(now)

            action_keys = pressed & {ord('M'), ord('H'), ord('E')}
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
                        pose_pipeline.update(ranges, (x, y, theta), now, force=True,safety_ranges=safety_ranges)
                        if action == 'freeze':
                            destination = log_dir / f'slam_{run_id}_{slam_save_count}'
                            # Reserve each path even if loading/initialising rejects it.
                            slam_save_count += 1
                            handoff = pose_pipeline.freeze(destination, source=log_path)
                            recent_trail.clear()
                            recovery.cancel()
                            if perception is not None:
                                from slam.geometry import compose
                                corrected = [{'pose':compose(slam.graph.poses[index],motion).tolist(),
                                              'observations':observations}
                                             for index,motion,observations in perception_history]
                                perception.restore_history(corrected)
                                (destination/'perception_checkpoint.json').write_text(
                                    json.dumps(corrected,allow_nan=False),encoding='utf-8')
                                perception_history.clear()
                                handoff['restored_room'] = perception.room
                                handoff['confirmed_markers'] = len(perception.marker_map())
                            write_json(log_file, {'type': 'handoff', 'simulation_time_s': now,
                                                 'directory': str(destination), **handoff})
                            print(f'LOCALISATION enabled using {destination}', flush=True)
                            auto_inspection_pending = args.auto and not args.mapping_only
                            auto_startup = None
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
            if safety_lidar is not None:
                scan_ready=scan_ready and len(safety_raw)==len(safety_angles) and any(
                    r>0 and not math.isnan(r) for r in safety_raw)
            dt = timestep / 1000.0
            measured_v=(raw_dl+raw_dr)/(2*dt)
            measured_w=(raw_dr-raw_dl)/(AXLE_LENGTH*dt)
            requested_motion={'linear_m_s':v,'angular_rad_s':omega}
            autonomous=((explorer is not None and explorer.state in ('exploring','scanning')) or
                        (mission is not None and mission.state in ('inspecting','returning')))
            if autonomous and pose_pipeline.pose is not None and pending_action is None:
                p=pose_pipeline.pose
                recent_trail=[(t,q) for t,q in recent_trail if now-t<15]
                if recent_trail and math.dist(p[:2],recent_trail[-1][1][:2])>.2:
                    recent_trail.clear()
                if not recent_trail or math.dist(p[:2],recent_trail[-1][1][:2])>.05:
                    recent_trail.append((now,p.copy()))
                behind=(p[0]-.2*math.cos(p[2]),p[1]-.2*math.sin(p[2]))
                reverse_known=any(math.dist(behind,q[:2])<.12 for _,q in recent_trail)
                scan_stalled=(explorer is not None and explorer.state=='scanning' and
                              explorer.scan_last_progress is not None and now-explorer.scan_last_progress>4)
                wait_retreat=(mission is not None and mission.state in ('inspecting','returning')
                              and mission.blocked_since is not None and now-mission.blocked_since>3.
                              and mission.holding_cell is None)
                if mission is not None and mission.state in ('inspecting','returning'):
                    # A second recovery controller must not override a
                    # committed pose route. Braking remains authoritative.
                    recovery.cancel()
                    if v<0 and not reverse_permitted:
                        v,omega=0.,0.
                        mission.reset_passage(retry=False)
                    v,omega,guard_state=guard_motion(drive_ranges,drive_angles,v,omega,scan_ready,
                                                     measured_v,measured_w,clearance_fn=pioneer_clearance)
                    if guard_state=='path_blocked':
                        mission.guard_blocked=True
                    elif guard_state in ('ready','reverse_slow','turn_only'):
                        mission.guard_blocked=False
                    if guard_state in ('path_blocked','scan_not_ready'):
                        mission.reset_passage(retry=False)
                else:
                    v,omega,guard_state=recovery.update(drive_ranges,drive_angles,v,omega,now,
                                                        scan_ready,measured_v,measured_w,reverse_known,scan_stalled,
                                                        allow_wait_retreat=wait_retreat,
                                                        clearance_fn=pioneer_clearance)
                if (guard_state=='clearance_recovery' and omega!=0 and
                        explorer is not None and explorer.state=='scanning'):
                    explorer.scan_direction=1 if omega>0 else -1
                if (guard_state=='path_blocked' and explorer is not None and explorer.state=='scanning'):
                    _,alternative,state=guard_motion(drive_ranges,drive_angles,0.,-explorer.angular_speed*explorer.scan_direction,
                                                    scan_ready,measured_v,measured_w,
                                                    clearance_fn=pioneer_clearance)
                    if state not in ('path_blocked','scan_not_ready'):
                        explorer.scan_direction*=-1
                        v,omega,guard_state=0.,alternative,'scan_turn_reversed'
            else:
                recovery.cancel()
                v,omega,guard_state=guard_motion(drive_ranges,drive_angles,v,omega,scan_ready,
                                                measured_v,measured_w,clearance_fn=pioneer_clearance)
            blocked = guard_state in ('path_blocked', 'scan_not_ready')
            if explorer is not None:
                explorer.guard_blocked=blocked
            if ord(' ') in pressed:
                integration_fault = None
            if integration_fault is not None:
                v, omega = 0.0, 0.0
                guard_state = 'integration_fault_press_space_to_acknowledge'
            if ord(' ') in pressed or (pose_pipeline is not None and pose_pipeline.mapping_limit
                                       and pose_pipeline.mode == 'mapping'):
                v, omega = 0.0, 0.0
                guard_state = 'mapping_limit' if pose_pipeline is not None and pose_pipeline.mapping_limit else 'manual_stop'

            if mission is not None and mission.state == 'paused_localisation':
                v, omega = 0.0, 0.0
                guard_state = 'localisation_paused'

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
                    "safety_lidar_ranges_m": safety_ranges,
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
                    "requested_motion": requested_motion,
                    "reverse_trail_known": encoder_reverse,
                    "sonar_values": [value if value is not None and math.isfinite(value) else None for value in sonar_values],
                    "rear_sonar_values": [value if value is not None and math.isfinite(value) else None for value in rear_values],
                    "rear_observed_clear": rear_observed_clear,
                    "navigation": ({'target_cell':mission.target,
                                    'holding_cell':mission.holding_cell,
                                    'passage_route':mission.passage.path[:6],
                                    'passage_tracking_pose':mission.passage.tracking_pose,
                                    'global_route':mission.path[:6],
                                    'blocked_since_s':mission.blocked_since,
                                    'progress_time_s':mission.progress_time,
                                    'odometry_progress_anchor':mission.motion_progress.anchor,
                                    'turn_progress_extent_rad':mission.motion_progress.turn_extent,
                                    'target_kind':('entrance' if mission.state=='returning' else
                                                   'refinement' if mission.target in mission.refinement_cells else
                                                   'snapped' if mission.target in mission.snapped else 'grid')}
                                   if mission is not None else None),
                    "exploration_state": explorer.state if explorer is not None else None,
                    "exploration_navigation": ({
                        'target_m':explorer.target.tolist() if explorer.target is not None else None,
                        'progress_time_s':explorer.progress,
                        'global_route_cells':len(explorer.path),
                        'body_route_waypoints':len(explorer.navigator.passage.path) if explorer.navigator is not None else 0,
                        'failed_viewpoints':len(explorer.failed),
                        'invalidated_goals':explorer.invalidated_goals,
                        'guard_blocked':explorer.guard_blocked,
                    } if explorer is not None else None),
                    "clearance_recovery_events": recovery.events,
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
