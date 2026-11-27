"""Runs the whole evaluation offline for both robots: place_markers --eval,
aruco_eval on webots_mock, then analyse_door_scans.

Checks the code around the detector (marker placement, camera mounts, frame
timing, map transform, analysis). It doesn't replace running in Webots.

Run from the repository root:
    python perception/tests/test_eval_pipeline.py
"""
import importlib.util
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import types

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import webots_mock  # noqa: E402

FOV = {"turtlebot3": 0.7854, "pioneer3dx": 1.0472}

# range reads slightly long even with the right mount (+0.26 / +0.88 cm here,
# +-1 cm with distance), so allow some bias
BIAS_LIMIT_CM = 1.2

# corridor south of W01, plus a store with a door in its east wall
WALLS = [("wall_103", -37.5, 13, 5, 0.18), ("wall_104", -28, 13, 10, 0.18),
         ("wall_200", -31.5, 10, 17, 0.18),
         ("wall_300", 43, 4, 0.18, 6), ("wall_301", 43, 11, 0.18, 6), ("wall_302", 46, 7.5, 0.18, 9)]
ROBOT_NODES = {
    "turtlebot3": """DEF INSPECTION_ROBOT TurtleBot3Burger {
  translation -34 -13.5 0
  rotation 0 0 1 0
  name "inspection_robot"
  controller "turtlebot_controller"
  extensionSlot [
    Camera {
      translation 0.1 0 0
      width 640
      height 480
    }
    RobotisLds01 {
    }
  ]
}
""",
    "pioneer3dx": """DEF INSPECTION_ROBOT Pioneer3dx {
  translation -34 -13.5 0.0975
  rotation 0 0 1 0
  name "inspection_robot"
  controller "robot_interface"
  extensionSlot [
    Camera {
      translation 0.15 0 0.25
      fieldOfView 1.0472
      width 640
      height 480
    }
    HokuyoUrg04lx {
      translation 0 0 0.3
      name "lidar"
      enablePhysics FALSE
    }
  ]
}
""",
}
LAYOUT = {"rooms": [{"code": "W01", "bounds": [-40, -28, 13, 22], "category": "quarantine"},
                    {"code": "CTS", "bounds": [35, 43, 5, 10], "category": "warehouse"}],
          "doors": [{"code": "W01_entry", "orientation": "h", "coord": 13, "lo": -35, "hi": -33},
                    {"code": "CTS_internal", "orientation": "v", "coord": 43, "lo": 6.5, "hi": 8.5}]}


def make_repo(tmp):
    for sub in ("perception", "controllers/aruco_eval", "tools", "worlds", "docs/factory_scene"):
        os.makedirs(os.path.join(tmp, sub), exist_ok=True)
    for f in ("__init__.py", "aruco_rooms.py", "room_perception.py"):
        shutil.copy(os.path.join(REPO, "perception", f), os.path.join(tmp, "perception", f))
    shutil.copy(os.path.join(REPO, "controllers/aruco_eval/aruco_eval.py"),
                os.path.join(tmp, "controllers/aruco_eval/aruco_eval.py"))
    for f in ("place_markers.py", "make_markers.py", "analyse_door_scans.py"):
        shutil.copy(os.path.join(REPO, "tools", f), os.path.join(tmp, "tools", f))
    walls = "".join(f'SolidBox {{\n  translation {x} {y} 1.4\n  name "{n}"\n  size {sx} {sy} 2.8\n}}\n'
                    for n, x, y, sx, sy in WALLS)
    for robot, node in ROBOT_NODES.items():
        with open(os.path.join(tmp, f"worlds/base_{robot}.wbt"), "w") as f:
            f.write("#VRML_SIM R2025a utf8\nDEF ENVIRONMENT Group {\n  children [\n"
                    + walls + "  ]\n}\n" + node)
    json.dump(LAYOUT, open(os.path.join(tmp, "docs/factory_scene/plant_layout.json"), "w"))


def run_robot(tmp, robot, image_lag_steps=0, rates=None, mount_error=0.0, extra=()):
    world = f"worlds/eval_{robot}.wbt"
    subprocess.run([sys.executable, "tools/place_markers.py", "--robot", robot,
                    "--base", f"worlds/base_{robot}.wbt", "--out", world, "--eval", *extra],
                   cwd=tmp, check=True, capture_output=True)
    plan_path = os.path.join(tmp, f"worlds/eval_{robot}_scans.json")
    if rates:
        plan = json.load(open(plan_path))
        plan["rates"] = rates
        json.dump(plan, open(plan_path, "w"))
    truth = json.load(open(os.path.join(tmp, f"worlds/eval_{robot}_markers.json")))
    board = 0.15 * 512 / 384
    textures = {m["id"]: cv2.imread(os.path.join(tmp, f"worlds/textures/aruco_{m['id']}.png"),
                                    cv2.IMREAD_GRAYSCALE) for m in truth["markers"]}

    # fresh imports so each run sees its own repo copy and mock
    for mod in list(sys.modules):
        if mod in ("controller", "make_markers") or mod.split(".")[0] == "perception":
            sys.modules.pop(mod)
    spec = importlib.util.spec_from_file_location(
        "aruco_eval", os.path.join(tmp, "controllers/aruco_eval/aruco_eval.py"))
    drives = {"turtlebot3": {"left": "left wheel motor", "right": "right wheel motor",
                             "radius": 0.033, "axle": 0.160},
              "pioneer3dx": {"left": "left wheel", "right": "right wheel",
                             "radius": 0.0975, "axle": 0.33}}
    # the mock camera sits where perception thinks it is, plus an optional error
    sys.path.insert(0, tmp)
    from perception.room_perception import CAMERA_MOUNTS
    fwd, left, h = CAMERA_MOUNTS[robot]
    sys.path.pop(0)
    sim = webots_mock.Sim(robot, drives[robot], (fwd + mount_error, left, h), truth["markers"], board,
                          textures.__getitem__, fov=FOV[robot], image_lag_steps=image_lag_steps)
    sys.modules["controller"] = webots_mock.make_module(sim)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    # same timestamp for every run, to catch log name clashes
    mod.time = types.SimpleNamespace(strftime=lambda fmt: "20260101_000000")
    sys.argv = ["aruco_eval", "--plan", f"worlds/eval_{robot}_scans.json"]
    log_dir = os.path.join(tmp, "logs")
    before = set(os.listdir(log_dir)) if os.path.isdir(log_dir) else set()
    try:
        mod.main()
    except SystemExit:
        pass
    new = sorted(f for f in set(os.listdir(log_dir)) - before if f.endswith(".jsonl"))
    assert len(new) == 1, f"expected one new log, got {new}"
    return os.path.join(log_dir, new[0])


def main():
    failures = 0
    tmp = tempfile.mkdtemp()
    make_repo(tmp)
    sys.path.insert(0, os.path.join(tmp, "tools"))
    import analyse_door_scans as ana

    base_bias = {}
    for robot in FOV:
        path = run_robot(tmp, robot)
        meta, rows, lag_med = ana.analyse(path)
        base_bias[robot] = meta["bias"]["forward_cm"]

        # one image per door marker on the first rate, within a frame of pointing at it
        snaps = [json.loads(line) for line in open(path) if '"type": "snap"' in line]
        first = json.load(open(os.path.join(tmp, meta["plan"])))["rates"][0]
        turn_per_frame = math.degrees(first * meta["camera_period_ms"] / 1000)
        n_markers = sum(r["door_markers"] for r in rows if r["rate"] == first)
        ok = (len(snaps) == n_markers
              and all(os.path.exists(os.path.join(tmp, s["path"])) for s in snaps)
              and all(-turn_per_frame - 1 <= s["off_marker_deg"] <= 0 for s in snaps))
        failures += not ok
        print(f"{robot:<10} marker images: {len(snaps)} for {n_markers} markers, "
              f"{min(s['off_marker_deg'] for s in snaps):.1f} to {max(s['off_marker_deg'] for s in snaps):.1f} deg "
              f"off pointing at them  {'ok' if ok else 'FAIL'}")
        best = min(lag_med, key=lag_med.get)
        for rate in sorted({r["rate"] for r in rows}):
            sel = [r for r in rows if r["rate"] == rate]
            s = ana.summarise(sel)
            ok = (s["confirmed"] == s["doors"] and s["wrong_rooms"] == 0 and s["false_pos"] == 0
                  and s["recall"] >= 0.9 and s["pos_err_p95_cm"] < 5 and best == 0
                  and s["max_drift_cm"] < 1 and abs(meta["bias"]["forward_cm"]) < BIAS_LIMIT_CM)
            failures += not ok
            print(f"{robot:<10} {rate} rad/s: doors {s['confirmed']}/{s['doors']}, recall {s['recall']:.2f} "
                  f"of {s['detectable_frames']}, false pos {s['false_pos']}, pos err med "
                  f"{s['pos_err_med_cm']:.1f} p95 {s['pos_err_p95_cm']:.1f} cm, facing err med "
                  f"{s['yaw_err_med_deg']:.1f} max {s['yaw_err_max_deg']:.1f} deg, map {s['mapped']} "
                  f"err max {s['map_err_max_cm']:.0f} cm, odom heading err {s['odom_heading_err_med_deg']:.0f} deg, "
                  f"best lag {best}, forward bias {meta['bias']['forward_cm']:+.2f} cm  {'ok' if ok else 'FAIL'}")

    # if images were two steps late, the analysis has to say so
    path = run_robot(tmp, "turtlebot3", image_lag_steps=2, rates=[1.0])
    _, _, lag_med = ana.analyse(path)
    best = min(lag_med, key=lag_med.get)
    ok = best == 2
    failures += not ok
    print(f"delayed images: best lag {best} (expected 2)  {'ok' if ok else 'FAIL'}")

    # straight passes: the robot has to follow the planned line and the log has
    # to analyse; how many markers get seen is the experiment, not checked here
    for dist in (0.75, 1.0):
        path = run_robot(tmp, "pioneer3dx", extra=("--pass", str(dist)))
        meta, rows, _ = ana.analyse(path)
        plan = json.load(open(os.path.join(tmp, meta["plan"])))
        ok = (len(rows) == 2 * len(plan["scans"]) == 4 and all(r["kind"] == "pass" for r in rows)
              and max(r["drift_m"] for r in rows) < 0.01
              and all(abs(r["travelled_m"] - 7.0) < 0.1 for r in rows)
              and all(r["standoff"] == dist for r in rows))
        failures += not ok
        print(f"pass {dist} m out: {len(rows)} runs, off line max {max(r['drift_m'] for r in rows) * 100:.2f} cm, "
              f"drove {min(r['travelled_m'] for r in rows):.2f} m, detectable frames "
              f"{sum(r['detectable'] for r in rows)}, detected {sum(r['detected'] for r in rows)}, "
              f"doors confirmed {sum(r['confirmed'] for r in rows)}/{len(rows)}  {'ok' if ok else 'FAIL'}")

    # camera 2 cm further forward than assumed: markers should look ~2 cm closer
    # (frames differ from the clean run, so leave room for the detector spread)
    path = run_robot(tmp, "turtlebot3", mount_error=0.02)
    meta, _, _ = ana.analyse(path)
    shift = meta["bias"]["forward_cm"] - base_bias["turtlebot3"]
    ok = -3.0 < shift < -1.0
    failures += not ok
    print(f"camera 2 cm forward of the assumed mount: forward bias moved {shift:+.2f} cm "
          f"(expected about -2)  {'ok' if ok else 'FAIL'}")

    shutil.rmtree(tmp)
    print(f"\n{failures} failures")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
