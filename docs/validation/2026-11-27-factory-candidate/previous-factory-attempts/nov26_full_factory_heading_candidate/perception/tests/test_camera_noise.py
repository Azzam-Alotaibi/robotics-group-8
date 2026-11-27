"""Camera noise on the Webots stand-in: the noise model, then the door scans.

First checks that the mock adds noise the way the Webots Camera `noise` field
does (sd noise * 255 per colour channel, which comes out as about 0.67 of
that after the grey conversion). Then runs the Pioneer3dx evaluation plan
(11 doors x 2 turn rates, wheels not slipping) at each noise level, with and
without the detector's denoising, and prints the same numbers as
analyse_door_scans.py. Markers are drawn as bright or dark as they came out in
Webots, since half the doors are in the shade there. These are offline
numbers; the Webots runs are the ones to report.

Run from the repository root:
    python perception/tests/test_camera_noise.py [noise levels...]
"""
import importlib.util
import json
import math
import os
import shutil
import sys
import tempfile
import types

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, HERE)
import webots_mock  # noqa: E402

ROBOT = "pioneer3dx"
DRIVE = {"left": "left wheel", "right": "right wheel", "radius": 0.0975, "axle": 0.33}
LEVELS = [0.0, 0.05, 0.10, 0.15, 0.20]
# BGR to grey weights 0.114, 0.587, 0.299 on independent channels
GREY_SD = math.sqrt(0.114 ** 2 + 0.587 ** 2 + 0.299 ** 2)

# Grey levels (black cells, white margin, wall next to it) measured on the
# noise-free Webots images in logs/snaps: markers facing -x are in the light,
# the ones facing +x and -y in the shade.
LIT, SHADE = (27, 208, 181), (12, 77, 63)


def lighting(marker):
    return LIT if marker["facing"][0] < -0.5 else SHADE


def make_repo(tmp, noise):
    for sub in ("perception", "controllers/aruco_eval", "tools", "worlds/textures"):
        os.makedirs(os.path.join(tmp, sub), exist_ok=True)
    for f in ("__init__.py", "aruco_rooms.py", "room_perception.py", "marker_ids.json"):
        shutil.copy(os.path.join(REPO, "perception", f), os.path.join(tmp, "perception", f))
    shutil.copy(os.path.join(REPO, "controllers/aruco_eval/aruco_eval.py"),
                os.path.join(tmp, "controllers/aruco_eval/aruco_eval.py"))
    shutil.copy(os.path.join(REPO, "tools/analyse_door_scans.py"), os.path.join(tmp, "tools"))
    stem = f"worlds/aruco_eval_{ROBOT}"
    shutil.copy(os.path.join(REPO, stem + "_markers.json"), os.path.join(tmp, stem + "_markers.json"))
    plan = json.load(open(os.path.join(REPO, stem + "_scans.json")))
    plan["camera_noise"] = noise
    json.dump(plan, open(os.path.join(tmp, stem + "_scans.json"), "w"))
    return stem


def check_noise_model():
    """Noise on a flat grey image, as perception sees it after webots_gray,
    and the detector's estimate of it."""
    fails = 0
    sys.path.insert(0, REPO)
    from perception.aruco_rooms import ArucoDetector, webots_gray
    sys.path.pop(0)
    for noise in (0.0, 0.05, 0.10, 0.20):
        sim = webots_mock.Sim(ROBOT, DRIVE, (0.14, 0, 0.35), [], 0.2, None, fov=1.0472, noise=noise)
        sim.camera.enable(sim.timestep)
        sim.advance()
        grey = webots_gray(sim.camera).astype(float)
        sd, want = grey.std(), GREY_SD * noise * 255
        est = ArucoDetector.estimate_noise(grey.astype(np.uint8))
        ok = (abs(sd - want) <= 0.05 * want and abs(est - sd) <= 0.05 * sd + 0.5
              and abs(grey.mean() - 150) < 0.5)
        fails += not ok
        print(f"noise {noise:.2f}: grey sd {sd:.2f} (expected {want:.2f}), detector estimate {est:.2f}, "
              f"mean {grey.mean():.1f}  {'ok' if ok else 'FAIL'}")
    return fails


def run_level(noise, denoise=True):
    tmp = tempfile.mkdtemp()
    stem = make_repo(tmp, noise)
    truth = json.load(open(os.path.join(tmp, stem + "_markers.json")))
    tex = {m["id"]: cv2.imread(os.path.join(REPO, "worlds/textures", f"aruco_{m['id']}.png"),
                               cv2.IMREAD_GRAYSCALE) for m in truth["markers"]}
    sys.path.insert(0, tmp)
    for mod in list(sys.modules):
        if mod == "controller" or mod.split(".")[0] == "perception":
            sys.modules.pop(mod)
    from perception import aruco_rooms, room_perception
    if not denoise:
        aruco_rooms.ArucoDetector.smooth = lambda self, gray: gray
    mount = room_perception.CAMERA_MOUNTS[ROBOT]
    sim = webots_mock.Sim(ROBOT, DRIVE, mount, truth["markers"], 0.15 * 512 / 384, tex.__getitem__,
                          fov=1.0472, slip=1.0, noise=noise, seed=1, levels=lighting)
    sys.modules["controller"] = webots_mock.make_module(sim)
    spec = importlib.util.spec_from_file_location("aruco_eval", os.path.join(tmp, "controllers/aruco_eval/aruco_eval.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.time = types.SimpleNamespace(strftime=lambda fmt: "offline")
    mod.print = lambda *a, **k: None
    sys.argv = ["aruco_eval", "--plan", stem + "_scans.json"]
    try:
        mod.main()
    except SystemExit:
        pass
    sys.path.pop(0)
    log = next(os.path.join(tmp, "logs", f) for f in os.listdir(os.path.join(tmp, "logs")) if f.endswith(".jsonl"))
    sys.path.insert(0, os.path.join(tmp, "tools"))
    sys.modules.pop("analyse_door_scans", None)
    import analyse_door_scans as ana
    meta, rows, _ = ana.analyse(log)
    sys.path.pop(0)
    out = [(rate, ana.summarise([r for r in rows if r["rate"] == rate]))
           for rate in sorted({r["rate"] for r in rows})]
    shutil.rmtree(tmp)
    return meta, out


def main():
    levels = [float(a) for a in sys.argv[1:]] or LEVELS
    fails = check_noise_model()
    print()
    print("denoise  noise  rate  doors  wrong  recall  false pos  pos err med/p95/max cm  "
          "facing err max deg  map err max cm / deg")
    for denoise in (False, True):
        for noise in levels:
            meta, out = run_level(noise, denoise)
            fails += meta.get("camera_noise") != noise
            for rate, s in out:
                print(f"{'on' if denoise else 'off':>7}  {noise:5.2f}  {rate:4.1f}  "
                      f"{s['confirmed']:2d}/{s['doors']:<2d}  {s['wrong_rooms']:5d}  "
                      f"{s['recall']:6.3f}  {s['false_pos']:9d}  "
                      f"{s['pos_err_med_cm']:5.2f} / {s['pos_err_p95_cm']:5.2f} / {s['pos_err_max_cm']:5.2f}"
                      f"    {s['yaw_err_max_deg']:15.1f}  {s['map_err_max_cm']:9.2f} / {s['map_yaw_err_max_deg']:4.1f}")
    print(f"\n{fails} failures (noise model and logging only; the table is the result)")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
