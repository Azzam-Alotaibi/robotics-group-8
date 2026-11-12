"""Checks the ArUco pose maths on rendered images with known ground truth.

Each case draws a marker with a pinhole camera that matches the Webots
model (horizontal fov, square pixels, no distortion), runs the detector
and compares the result with the true position and facing direction.

Run from the controller folder:
    python tests/test_aruco_synthetic.py            # 640x480
    python tests/test_aruco_synthetic.py 320 240    # any resolution
"""
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from aruco_rooms import ARUCO_DICT, ArucoDetector  # noqa: E402
from make_markers import BORDER, PX, SIZE  # noqa: E402

W, H, FOV = 640, 480, 0.7854

DIST_TOL = 0.05     # m
LAT_TOL = 0.03      # m
YAW_TOL = 10.0      # deg


def render(det, marker_id, fwd, left, turn_deg, mirror=False):
    """Draw a marker `fwd` m ahead and `left` m to the left of the camera,
    turned by `turn_deg` about the vertical axis (0 = facing the camera)."""
    d = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    tex = cv2.aruco.generateImageMarker(d, marker_id, PX)
    tex = cv2.copyMakeBorder(tex, BORDER, BORDER, BORDER, BORDER,
                             cv2.BORDER_CONSTANT, value=255)
    if mirror:
        tex = cv2.flip(tex, 1)
    n = tex.shape[0]
    half = SIZE * n / PX / 2

    # OpenCV camera frame: x right, y down, z forward
    a = math.radians(turn_deg)
    ex = np.array([math.cos(a), 0.0, math.sin(a)])  # marker right, seen from the front
    ey = np.array([0.0, -1.0, 0.0])                 # marker up
    centre = np.array([-left, 0.0, fwd])
    pts3 = [centre - half * ex + half * ey, centre + half * ex + half * ey,
            centre + half * ex - half * ey, centre - half * ex - half * ey]
    pts2 = []
    for p in pts3:
        q = det.K @ p
        pts2.append(q[:2] / q[2])

    src = np.float32([[0, 0], [n, 0], [n, n], [0, n]])
    hom = cv2.getPerspectiveTransform(src, np.float32(pts2))
    img = cv2.warpPerspective(tex, hom, (W, H), flags=cv2.INTER_AREA, borderValue=150)
    mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), hom, (W, H))
    out = np.full((H, W), 150, np.uint8)
    out[mask > 0] = img[mask > 0]

    # facing direction in the robot frame (forward x, left y)
    normal = np.cross(ex, ey)
    true_yaw = math.degrees(math.atan2(-normal[0], normal[2]))
    # needs a few pixels of margin, the detector ignores contours touching the edge
    m = 10
    in_view = all(m <= u < W - m and m <= v < H - m for u, v in pts2)
    return out, true_yaw, in_view


def angle_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def main():
    # the robot uses max_dist=2.5; 3.0 m is run as well to show why
    det = ArucoDetector(W, H, FOV, SIZE, max_dist=10.0)
    failures = 0
    rows = []

    for fwd in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0]:
        for left in [0.0, 0.3, -0.3]:
            for turn in [0, 30, -30, 50, -50]:
                img, true_yaw, in_view = render(det, 1, fwd, left, turn)
                if not in_view:
                    rows.append((fwd, left, turn, "out of view"))
                    continue
                obs = det.detect(img)
                true_dist = math.hypot(fwd, left)
                if not obs:
                    rows.append((fwd, left, turn, "missed"))
                    failures += fwd <= 2.5
                    continue
                o = obs[0]
                e_d = abs(o.dist - true_dist)
                e_l = abs(o.y - left)
                e_y = angle_diff(math.degrees(o.yaw), true_yaw)
                ok = e_d < DIST_TOL and e_l < LAT_TOL and e_y < YAW_TOL
                if fwd <= 2.5:
                    failures += not ok
                    tag = "ok" if ok else "FAIL"
                else:
                    tag = "ok" if ok else "off (beyond max_dist)"
                rows.append((fwd, left, turn, e_d, e_l, e_y, o.err, tag))

    print(f"{'fwd':>4} {'left':>5} {'turn':>5} {'d_err':>6} {'l_err':>6} {'yaw_err':>7} {'px':>5}")
    for r in rows:
        if isinstance(r[3], str):
            print(f"{r[0]:4.1f} {r[1]:5.1f} {r[2]:5d}  {r[3]}")
        else:
            print(f"{r[0]:4.1f} {r[1]:5.1f} {r[2]:5d} {r[3]:6.3f} {r[4]:6.3f} {r[5]:7.1f} {r[6]:5.2f}  {r[7]}")

    # a mirrored marker should never decode, otherwise a texture that Webots
    # flips on one face could be read as a valid id
    mirror_hits = []
    for mid in range(3):
        img, _, _ = render(det, mid, 1.0, 0.0, 0, mirror=True)
        for o in det.detect(img):
            mirror_hits.append((mid, o.marker_id))

    seen = [r for r in rows if not isinstance(r[3], str)]
    missed = sum(1 for r in rows if r[3] == "missed")
    out = sum(1 for r in rows if r[3] == "out of view")
    print(f"\n{len(rows)} cases: {out} out of view, {missed} missed, "
          f"{failures - len(mirror_hits)} pose failures within 2.5 m")
    if mirror_hits:
        for mid, got in mirror_hits:
            print(f"mirror check: mirrored id {mid} was read as id {got}")
        failures += len(mirror_hits)
    else:
        print("mirror check: no mirrored marker decoded")
    if seen:
        near = [r for r in seen if r[0] <= 2.5]
        print(f"within 2.5 m: max dist err {max(r[3] for r in near):.3f} m, "
              f"max lateral err {max(r[4] for r in near):.3f} m, "
              f"max yaw err {max(r[5] for r in near):.1f} deg")
    return 1 if failures else 0


if __name__ == "__main__":
    if len(sys.argv) == 3:
        W, H = int(sys.argv[1]), int(sys.argv[2])
    print(f"camera {W}x{H}, fov {FOV} rad")
    sys.exit(main())