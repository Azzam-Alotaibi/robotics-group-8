"""TEST ONLY: separate ground-truth observer. Sends no data to the estimator."""

import json
import math
from pathlib import Path
from controller import Supervisor

root = Path(__file__).resolve().parents[2]
supervisor = Supervisor()
dt = int(supervisor.getBasicTimeStep())
robot = supervisor.getFromDef("LOCALISATION_TEST_ROBOT")
if robot is None:
    print("LOCALISATION_TEST_ERROR: test robot missing; check Pioneer3dx PROTO download", flush=True)
    supervisor.simulationQuit(1)
    raise SystemExit(1)
receiver = supervisor.getDevice("telemetry receiver")
receiver.enable(dt)
truth_by_step = {}
rows = []
unmatched = 0
elevated_contact_steps = 0
max_displacement = 0
while supervisor.step(dt) != -1:
    now = supervisor.getTime()
    position = robot.getPosition()
    matrix = robot.getOrientation()
    yaw = math.atan2(matrix[3], matrix[0])
    truth_by_step[round(now * 1000 / dt)] = (position[0], position[1], yaw)
    max_displacement = max(max_displacement, math.hypot(position[0] - 1.1, position[1] - 1.1))
    if any(p.point[2] > .05 for p in robot.getContactPoints(True)):
        elevated_contact_steps += 1
    while receiver.getQueueLength():
        record = json.loads(receiver.getString())
        receiver.nextPacket()
        truth = truth_by_step.get(round(record["simulation_time_s"] * 1000 / dt))
        if truth is None:
            unmatched += 1
            continue
        p, o = record["pose"], record["odometry"]
        rows.append({"simulation_time_s": record["simulation_time_s"],
                     "truth": truth, "estimate": p, "odometry": o,
                     "position_error_m": math.hypot(p["x_m"] - truth[0], p["y_m"] - truth[1]),
                     "odometry_error_m": math.hypot(1.1 + o["x_m"] - truth[0], 1.1 + o["y_m"] - truth[1]),
                     "heading_error_rad": math.atan2(math.sin(p["theta_rad"] - truth[2]), math.cos(p["theta_rad"] - truth[2]))})
    if now >= 34:
        out = root / "logs"
        out.mkdir(exist_ok=True)
        summary = {"test_type": "webots_known_map_component_test", "matched_samples": len(rows),
                   "unmatched_samples": unmatched, "elevated_contact_steps": elevated_contact_steps,
                   "max_displacement_m": max_displacement,
                   "position_rmse_m": math.sqrt(sum(r["position_error_m"] ** 2 for r in rows) / len(rows)) if rows else None,
                   "odometry_rmse_m": math.sqrt(sum(r["odometry_error_m"] ** 2 for r in rows) / len(rows)) if rows else None}
        (out / "localisation_webots_summary.json").write_text(json.dumps(summary, indent=2))
        (out / "localisation_webots_evaluation.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
        print("LOCALISATION_TEST_RESULT " + json.dumps(summary), flush=True)
        passed = len(rows) >= 20 and unmatched == 0 and max_displacement > 1.0 and summary["position_rmse_m"] < .4 and elevated_contact_steps == 0
        supervisor.simulationQuit(0 if passed else 1)
        break
