"""Measures the door markers in the images aruco_eval saves (logs/snaps/<world>/).

For each image: grey level of the black cells and of the white margin, the
noise estimate, and whether the detector finds the marker with and without
blurring. Used to find out why shaded doors failed with camera noise.

    python3 tools/marker_contrast.py results/aruco/snaps/aruco_eval_pioneer3dx [more dirs]
"""
import glob
import os
import sys

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)
from perception.aruco_rooms import ARUCO_DICT, ArucoDetector  # noqa: E402

# marker textures are 512 px: a 384 px black square inside a 64 px white margin
SQUARE = np.float32([[64, 64], [448, 64], [448, 448], [64, 448]])


def levels(gray, corners):
    """Median grey of the outer row of black cells and of the white margin above it."""
    h = cv2.getPerspectiveTransform(corners.astype(np.float32), SQUARE)
    tex = cv2.warpPerspective(gray, h, (512, 512))
    return float(np.median(tex[74:118, 74:438])), float(np.median(tex[12:54, 80:432]))


def main():
    find = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT),
                                   cv2.aruco.DetectorParameters())
    for d in sys.argv[1:]:
        print(d)
        found = {True: 0, False: 0}
        files = sorted(glob.glob(os.path.join(d, "*.png")))
        for f in files:
            name = os.path.basename(f)[:-4]
            mid = int(name.rsplit("_", 1)[1])
            gray = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2GRAY)
            hits = {}
            for blur in (False, True):
                det = ArucoDetector(gray.shape[1], gray.shape[0], 1.0472, 0.15, denoise=blur)
                hits[blur] = any(o.marker_id == mid for o in det.detect(gray))
                found[blur] += hits[blur]
            noise = ArucoDetector.estimate_noise(gray)
            corners, ids, _ = find.detectMarkers(gray)
            if ids is not None and mid in ids.flatten():
                black, white = levels(gray, corners[list(ids.flatten()).index(mid)][0])
                lv = f"black {black:5.0f}  white {white:5.0f}  contrast {white - black:5.0f}"
            else:
                lv = "marker not found without blurring, levels not measured"
            print(f"  {name:<24} noise {noise:5.1f}  found {'yes' if hits[False] else 'no ':<3} / "
                  f"{'yes' if hits[True] else 'no ':<3} (plain / blurred)  {lv}")
        print(f"  found {found[False]}/{len(files)} plain, {found[True]}/{len(files)} blurred\n")


if __name__ == "__main__":
    main()
