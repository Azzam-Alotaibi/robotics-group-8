"""Check from the truth log that the moving cart really moved and met the robot."""
import glob
import json
import math
import sys
from pathlib import Path

run = Path(sys.argv[1])
rows = [r for r in map(json.loads, open(glob.glob(str(run / 'logs/ground_truth_*.jsonl'))[0])) if r.get('type') == 'sample']
active = [r for r in rows if r.get('actor_position_m') and r['actor_position_m'][2] > 0]
if not active:
    print(json.dumps({'cart_active': False}))
    raise SystemExit(1)
xs = [r['actor_position_m'][0] for r in active]
dist = [math.hypot(r['true_pose']['x_m'] - r['actor_position_m'][0], r['true_pose']['y_m'] - r['actor_position_m'][1]) for r in active]
dt = active[1]['simulation_time_s'] - active[0]['simulation_time_s']
moving = [r for r in active if r.get('actor_command_m_s')]
travel = sum(abs(b['actor_position_m'][0] - a['actor_position_m'][0]) for a, b in zip(active, active[1:]))
# longest commanded-motion interval in which the cart did not actually move
stall = longest = 0.
for a, b in zip(active, active[1:]):
    if a.get('actor_command_m_s') and abs(b['actor_position_m'][0] - a['actor_position_m'][0]) < 1e-4:
        stall += dt; longest = max(longest, stall)
    else:
        stall = 0.
encounters, near = 0, False
for d in dist:
    if d < 0.8 and not near:
        encounters += 1
    near = d < 0.8
out = dict(cart_active=True, entered_s=round(active[0]['simulation_time_s'], 2), active_s=round(len(active) * dt, 1),
           patrol_span_m=round(max(xs) - min(xs), 2), cart_travel_m=round(travel, 1),
           yielding_s=round(sum(dt for r in active if r.get('actor_yielding')), 1),
           commanded_motion_s=round(len(moving) * dt, 1), longest_commanded_stall_s=round(longest, 2),
           min_centre_distance_m=round(min(dist), 3), encounters_within_0_8_m=encounters,
           robot_body_contacts=rows[-1]['collision_events'])
print(json.dumps(out, indent=1))
