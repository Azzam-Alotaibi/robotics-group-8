"""Checks detector accuracy on rendered markers at known positions.

Uses the same pinhole model as Webots (horizontal fov, square pixels).
Run from the repository root:
    python perception/tests/test_aruco_synthetic.py [width height [fov]]
"""
import math
import os
import sys

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "tools"))
from perception.aruco_rooms import ARUCO_DICT, ArucoDetector  # noqa: E402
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
    det = ArucoDetector(W, H, FOV, SIZE)
    fx = det.K[0, 0]
    must_see_px = det.min_side_px + 6   # clearly above the size limit
    failures = 0
    rows = []

    for fwd in [0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5]:
        for left in [0.0, 0.3, -0.3]:
            for turn in [0, 30, -30, 50, -50]:
                img, true_yaw, in_view = render(det, 1, fwd, left, turn)
                expect_px = fx * SIZE / fwd   # edge height, not shortened by the turn
                if not in_view:
                    rows.append((fwd, left, turn, expect_px, "out of view"))
                    continue
                obs = det.detect(img)
                if not obs:
                    must = expect_px >= must_see_px
                    failures += must
                    rows.append((fwd, left, turn, expect_px, "MISSED" if must else "dropped, too small"))
                    continue
                o = obs[0]
                e_d = abs(o.dist - math.hypot(fwd, left))
                e_l = abs(o.y - left)
                e_y = angle_diff(math.degrees(o.yaw), true_yaw)
                ok = e_d < DIST_TOL and e_l < LAT_TOL and e_y < YAW_TOL
                failures += not ok
                rows.append((fwd, left, turn, expect_px, e_d, e_l, e_y, o.side_px, "ok" if ok else "FAIL"))

    print(f"{'fwd':>4} {'left':>5} {'turn':>5} {'exp_px':>6} {'d_err':>6} {'l_err':>6} {'yaw_err':>7} {'px':>5}")
    for r in rows:
        if isinstance(r[4], str):
            print(f"{r[0]:4.1f} {r[1]:5.1f} {r[2]:5d} {r[3]:6.0f}  {r[4]}")
        else:
            print(f"{r[0]:4.1f} {r[1]:5.1f} {r[2]:5d} {r[3]:6.0f} {r[4]:6.3f} {r[5]:6.3f} {r[6]:7.1f} {r[7]:5.0f}  {r[8]}")

    # mirrored markers should never decode as a valid id
    mirror_hits = []
    for mid in range(3):
        img, _, _ = render(det, mid, 1.0, 0.0, 0, mirror=True)
        for o in det.detect(img):
            mirror_hits.append((mid, o.marker_id))

    seen = [r for r in rows if not isinstance(r[4], str)]
    count = lambda tag: sum(1 for r in rows if r[4] == tag)
    print(f"\n{len(rows)} cases: {len(seen)} detected, {count('dropped, too small')} dropped as too small, "
          f"{count('out of view')} out of view")
    print(f"{failures} failures (pose out of tolerance, or missed with marker >= {must_see_px} px)")
    if mirror_hits:
        for mid, got in mirror_hits:
            print(f"mirror check: mirrored id {mid} was read as id {got}")
        failures += len(mirror_hits)
    else:
        print("mirror check: no mirrored marker decoded")
    if seen:
        print(f"detected: max dist err {max(r[4] for r in seen):.3f} m, "
              f"max lateral err {max(r[5] for r in seen):.3f} m, "
              f"max yaw err {max(r[6] for r in seen):.1f} deg, "
              f"farthest {max(r[0] for r in seen):.1f} m")
    return 1 if failures else 0


if __name__ == "__main__":
    if len(sys.argv) >= 3:
        W, H = int(sys.argv[1]), int(sys.argv[2])
    if len(sys.argv) >= 4:
        FOV = float(sys.argv[3])
    print(f"camera {W}x{H}, fov {FOV} rad")
    sys.exit(main())
