# Supervisor: reads the robot's true pose, sends only the temperature to the robot, and logs the true pose for evaluation.
import json
import math
import random
import sys
import argparse
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from controller import Supervisor
from simulated_sensors import TemperatureField

parser = argparse.ArgumentParser()
parser.add_argument('--field', default='config/temperature_field.json')
parser.add_argument('--dynamic', action='store_true', help='Move the experiment obstacle on its specified route')
args = parser.parse_args()
field_path = ROOT / args.field

supervisor = Supervisor()
timestep = int(supervisor.getBasicTimeStep())

robot_node = supervisor.getFromDef("INSPECTION_ROBOT")
if robot_node is None:
    raise RuntimeError("Cannot find DEF INSPECTION_ROBOT in the world")
robot_node.enableContactPointsTracking(timestep, True)
actor = supervisor.getFromDef('DYNAMIC_OBSTACLE') if args.dynamic else None
actor_direction = 1
previous_contact = False
collision_events = 0

emitter = supervisor.getDevice("temperature emitter")
field = TemperatureField.from_config(field_path)
rng = random.Random(field.seed)   # fixed seed so runs can be repeated


def true_pose():
    """Robot's true x, y (m) and heading (rad) in the world frame."""
    x, y, _ = robot_node.getPosition()
    r = robot_node.getOrientation()   # 3x3 rotation matrix, row by row
    theta = math.atan2(r[3], r[0])
    return x, y, theta


log_dir = ROOT / "logs"
log_dir.mkdir(parents=True, exist_ok=True)
run_id = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
log_path = log_dir / f"ground_truth_{run_id}.jsonl"

print(f"Ground-truth log: {log_path}", flush=True)
print(f"Temperature field: {len(field.hotspots)} hotspots (hotspot seed {field.hotspot_seed}), "
      f"sensor noise {field.sensor_noise_c} C", flush=True)

with log_path.open("x", encoding="utf-8") as log_file:
    log_file.write(json.dumps({
        "type": "metadata",
        "frame": "world",
        "temperature_field": {
            "base_temperature_c": field.base_temperature_c,
            "threshold_c": field.threshold_c,
            "sensor_noise_c": field.sensor_noise_c,
            "hotspot_seed": field.hotspot_seed,
            "hotspots": field.hotspots,
        },
    }) + "\n")

    step_count = 0
    while supervisor.step(timestep) != -1:
        now = supervisor.getTime()
        x, y, theta = true_pose()
        actor_yielding = False
        actor_command = None
        if actor is not None:
            # A physical cart patrols and yields when a robot is ahead. Do not
            # teleport a kinematic box through a stationary/braking robot.
            # This is a reciprocal-yield scenario, not adversarial avoidance.
            ax,ay,_ = actor.getPosition()
            if ax>=1: actor_direction=-1
            if ax<=-1: actor_direction=1
            ahead = actor_direction*(x-ax)>-.1
            actor_yielding = ahead and math.hypot(x-ax,y-ay)<.75
            actor_command = 0. if actor_yielding else actor_direction*.15
            actor.setVelocity([actor_command,0,0,0,0,0])
        contact_points=[list(p.point) for p in robot_node.getContactPoints(True) if p.point[2]>.05]
        contact = bool(contact_points)
        collision_events += int(contact and not previous_contact)
        previous_contact = contact

        true_temperature = field.temperature_at(x, y)
        measured_temperature = true_temperature + rng.gauss(0.0, field.sensor_noise_c)
        emitter.send(json.dumps({"temperature_c": measured_temperature}).encode("utf-8"))

        log_file.write(json.dumps({
            "type": "sample",
            "simulation_time_s": now,
            "true_pose": {"x_m": x, "y_m": y, "theta_rad": theta},
            "true_temperature_c": true_temperature,
            "measured_temperature_c": measured_temperature,
            "body_contact": contact,
            "contact_points_world_m": contact_points,
            "collision_events": collision_events,
            "actor_yielding": actor_yielding,
            "actor_command_m_s": actor_command,
            "actor_position_m": actor.getPosition() if actor is not None else None,
        }) + "\n")

        step_count += 1
        if step_count % 30 == 0:   # flush about once per second
            log_file.flush()
