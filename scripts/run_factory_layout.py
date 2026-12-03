# Run the full-factory acceptance test on one of the factory layouts.

import argparse
import hashlib
import json
import re
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.run_factory_acceptance import prepare
from scripts.run_inspection_experiments import launch

def use_layout(destination, layout):
    folder = ROOT / "config" / "factory_layouts" / layout
    world = (ROOT / "worlds" / f"factory_{layout}.wbt").read_text(encoding="utf-8")
    world += '\nRobot { name "experiment_observer" supervisor TRUE controller "experiment_observer" }\n'
    (destination / "worlds" / "experiment.wbt").write_text(world, encoding="utf-8")
    shutil.copyfile(folder / "plant_layout.json", destination / "evaluation" / "plant_layout.json")
    shutil.copyfile(folder / "marker_ids.json", destination / "perception" / "marker_ids.json")
    refresh_manifest(destination)

def refresh_manifest(destination):
    # the audit checks these fingerprints, so update them after the swap
    manifest_path = destination / "source-manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    for name in manifest:
        manifest[name] = hashlib.sha256((destination / name).read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

def start_from_map(destination, map_directory):
    # Skip exploration: put the robot where it stood when this map was handed
    # over and let the controller load the map. For working on the inspection
    # phase without mapping the factory again; not an acceptance run.
    stopped_at = json.loads((map_directory / "summary.json").read_text(encoding="utf-8"))["final_timestamp_s"]
    pose = origin = None
    with next(map_directory.parent.glob("ground_truth_*.jsonl")).open(encoding="utf-8") as truth:
        for line in truth:
            record = json.loads(line)
            if record.get("type") != "sample":
                continue
            if origin is None:
                origin = [record["true_pose"]["x_m"], record["true_pose"]["y_m"]]
            if record["simulation_time_s"] >= stopped_at:
                pose = record["true_pose"]
                break
    if pose is None:
        raise ValueError("The run that made this map has no ground truth at the handoff time")
    path = destination / "worlds" / "experiment.wbt"
    world = path.read_text(encoding="utf-8")
    start = world.index("DEF INSPECTION_ROBOT")
    robot = world[start:]
    robot = re.sub(r"translation [^\n]*", f"translation {pose['x_m']} {pose['y_m']} 0.0975", robot, count=1)
    robot = re.sub(r"rotation [^\n]*", f"rotation 0 0 1 {pose['theta_rad']}", robot, count=1)
    if '"--slam"' not in robot:
        raise ValueError("Factory automatic startup contract changed")
    robot = robot.replace('"--slam"', f'"--load-map" "{map_directory.as_posix()}"', 1)
    path.write_text(world[:start] + robot, encoding="utf-8")
    # The robot's home is still where that map was started, not where this
    # run starts, and the mapping-phase gates have nothing to check here.
    # The audit reads this to score the run as inspection only.
    (destination / "from_map.json").write_text(json.dumps({
        "map_directory": map_directory.as_posix(), "handoff_time_s": stopped_at,
        "home_world_m": origin}, indent=2), encoding="utf-8")
    refresh_manifest(destination)

def use_strategy(destination, strategy):
    path = destination / "worlds" / "experiment.wbt"
    world = path.read_text(encoding="utf-8")
    if world.count('"--strategy" "uniform"') != 1:
        raise ValueError("Factory automatic startup contract changed")
    path.write_text(world.replace('"--strategy" "uniform"', f'"--strategy" "{strategy}"'), encoding="utf-8")
    refresh_manifest(destination)

def use_noise(destination, level):
    # the controller reads this file at startup, as in the compact experiments
    path = destination / "config" / "noise.json"
    noise = json.loads(path.read_text(encoding="utf-8"))
    noise.update(odometry_level=level, lidar_level=level)
    path.write_text(json.dumps(noise, indent=2), encoding="utf-8")
    refresh_manifest(destination)

def main():
    parser = argparse.ArgumentParser(description="Run the factory acceptance test on a factory layout.")
    parser.add_argument("--layout", required=True, choices=["layout1", "layout2", "layout_a"])
    parser.add_argument("--webots", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--port", type=int, default=1780)
    parser.add_argument("--wall-timeout", type=float, default=43200)
    parser.add_argument("--simulation-limit", type=float, default=43230)
    parser.add_argument("--strategy", choices=["uniform", "adaptive", "route", "tour"], default="uniform")
    parser.add_argument("--noise", choices=["none", "low", "medium", "high"], default="none",
                        help="odometry and lidar noise level for this run; the repository config is not changed")
    parser.add_argument("--from-map", type=Path,
                        help="slam_* folder from an earlier run of this layout: skip exploration and inspect from its map")
    args = parser.parse_args()

    destination = prepare(args.output.resolve(), args.simulation_limit)
    use_layout(destination, args.layout)
    if args.from_map:
        start_from_map(destination, args.from_map.resolve())
    if args.strategy != "uniform":
        use_strategy(destination, args.strategy)
    if args.noise != "none":
        use_noise(destination, args.noise)
    print(f"Factory {args.layout} project: {destination}", flush=True)
    finished = launch(destination, args.webots, args.port, args.wall_timeout)
    print("Launcher finished:", finished, "(not an acceptance verdict)", flush=True)

    from scripts.report_factory_run import report
    print(json.dumps(report(destination, destination / "factory-report.json"), indent=2))
    from scripts.audit_factory_run import audit
    result = audit(destination)
    (destination / "factory-acceptance.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    if not result["accepted"]:
        sys.exit(1)

if __name__ == "__main__":
    main()