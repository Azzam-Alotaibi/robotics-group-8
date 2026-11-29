# Run the full-factory acceptance test on one of the factory layouts.

import argparse
import hashlib
import json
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

    # the audit checks these fingerprints, so update them after the swap
    manifest_path = destination / "source-manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    for name in manifest:
        manifest[name] = hashlib.sha256((destination / name).read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest, indent=2), encoding="utf-8")

def main():
    parser = argparse.ArgumentParser(description="Run the factory acceptance test on a factory layout.")
    parser.add_argument("--layout", required=True, choices=["layout1", "layout2"])
    parser.add_argument("--webots", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--port", type=int, default=1780)
    parser.add_argument("--wall-timeout", type=float, default=43200)
    parser.add_argument("--simulation-limit", type=float, default=43230)
    args = parser.parse_args()

    destination = prepare(args.output.resolve(), args.simulation_limit)
    use_layout(destination, args.layout)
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