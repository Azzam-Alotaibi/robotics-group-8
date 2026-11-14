"""ArUco detection and room identification.

The detector doesn't depend on Webots, it just takes a grayscale image,
so it can be tested on its own.
"""
import json
import math
import os
from dataclasses import dataclass

import cv2
import numpy as np

ARUCO_DICT = cv2.aruco.DICT_4X4_50

# marker id -> room code, written by tools/place_markers.py
# (the robot knows this table, not where the markers are)
ROOM_TABLE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "marker_ids.json")


def load_room_table(path=ROOM_TABLE_FILE):
    if not os.path.exists(path):
        # old single-marker test world
        return {0: "CORRIDOR", 1: "W01", 2: "W02"}
    with open(path) as f:
        return {int(k): v for k, v in json.load(f).items()}


ROOM_TABLE = load_room_table()


@dataclass
class Observation:
    marker_id: int
    room: str
    x: float     # robot frame, forward is positive
    y: float     # robot frame, left is positive
    yaw: float   # direction the marker faces, robot frame
    dist: float  # distance on the ground plane
    err: float   # worst corner reprojection error in pixels
    side_px: float  # longest marker edge in the image


def webots_gray(camera):
    raw = camera.getImage()
    if raw is None:
        return None  # no frame yet, e.g. before the first camera sample
    w, h = camera.getWidth(), camera.getHeight()
    img = np.frombuffer(raw, np.uint8).reshape(h, w, 4)
    return cv2.cvtColor(img, cv2.COLOR_BGRA2GRAY)


class ArucoDetector:
    def __init__(self, width, height, fov, marker_size,
                 cam_offset=(0.0, 0.0), min_side_px=42, max_dist=None, max_err=2.0):
        # Webots fov is horizontal and pixels are square, so fy = fx
        fx = width / (2 * math.tan(fov / 2))
        self.K = np.array([[fx, 0, width / 2],
                           [0, fx, height / 2],
                           [0, 0, 1]], dtype=np.float64)
        self.dist_coeffs = np.zeros(5)  # simulated camera has no distortion

        h = marker_size / 2
        self.obj_pts = np.array([[-h, h, 0], [h, h, 0],
                                 [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
        self.cam_offset = cam_offset  # camera position from robot centre (forward, left), metres
        # small markers give bad poses (the facing direction can flip), so drop
        # anything under min_side_px; 40 px was the smallest with no failures
        # in the synthetic tests on both cameras
        self.min_side_px = min_side_px
        self.max_dist = max_dist
        self.max_err = max_err

        params = cv2.aruco.DetectorParameters()
        # sub-pixel corners make the pose much steadier
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(ARUCO_DICT), params)

    @classmethod
    def from_webots(cls, camera, marker_size, cam_offset=(0.0, 0.0), **kwargs):
        return cls(camera.getWidth(), camera.getHeight(), camera.getFov(),
                   marker_size, cam_offset, **kwargs)

    def _solve_pose(self, img_pts):
        # IPPE_SQUARE alone sometimes gave a wrong rotation, so try both
        # solvers and keep the one that reprojects best
        candidates = []
        try:
            _, rvecs, tvecs, _ = cv2.solvePnPGeneric(
                self.obj_pts, img_pts, self.K, self.dist_coeffs,
                flags=cv2.SOLVEPNP_IPPE_SQUARE)
            candidates += list(zip(rvecs, tvecs))
        except cv2.error:
            pass
        ok, rvec, tvec = cv2.solvePnP(self.obj_pts, img_pts, self.K, self.dist_coeffs,
                                      flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            candidates.append((rvec, tvec))

        best = None
        for rvec, tvec in candidates:
            # NaN poses can come back and would pass every check below
            if not (np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec))):
                continue
            if tvec[2, 0] <= 0:
                continue  # behind the camera
            proj, _ = cv2.projectPoints(self.obj_pts, rvec, tvec, self.K, self.dist_coeffs)
            err = float(np.abs(proj.reshape(-1, 2) - img_pts).max())
            if not math.isfinite(err):
                continue
            if best is None or err < best[0]:
                best = (err, rvec, tvec)
        return best

    def detect(self, gray):
        corners, ids, _ = self.detector.detectMarkers(gray)
        out = []
        if ids is None:
            return out

        for c, mid in zip(corners, ids.flatten()):
            mid = int(mid)
            if mid not in ROOM_TABLE:
                continue
            pts = c[0].astype(np.float32)
            side = max(float(np.linalg.norm(pts[i] - pts[(i + 1) % 4])) for i in range(4))
            if side < self.min_side_px:
                continue
            best = self._solve_pose(pts)
            if best is None or best[0] > self.max_err:
                continue
            err, rvec, tvec = best

            # OpenCV camera frame: x right, y down, z forward
            tx, _, tz = tvec.flatten()
            d = math.hypot(tx, tz)
            if self.max_dist is not None and d > self.max_dist:
                continue

            # the marker's own z axis is its face normal
            R, _ = cv2.Rodrigues(rvec)
            nx, _, nz = R[:, 2]

            out.append(Observation(
                marker_id=mid,
                room=ROOM_TABLE[mid],
                x=self.cam_offset[0] + tz,
                y=self.cam_offset[1] - tx,
                yaw=math.atan2(-nx, nz),
                dist=d,
                err=err,
                side_px=side,
            ))
        return out


class MarkerMap:
    """Puts observations in the map frame with the estimated pose and
    averages repeated sightings. The pose must come from localisation.
    """

    def __init__(self, min_hits=5):
        self.min_hits = min_hits
        self._acc = {}  # id -> [wx, wy, wcos, wsin, wsum, n]

    def add(self, obs, pose):
        px, py, pth = pose
        c, s = math.cos(pth), math.sin(pth)
        mx = px + c * obs.x - s * obs.y
        my = py + s * obs.x + c * obs.y
        myaw = pth + obs.yaw

        # closer sightings are more accurate, so weight them more
        w = 1.0 / (1.0 + obs.dist ** 2)
        a = self._acc.setdefault(obs.marker_id, [0.0, 0.0, 0.0, 0.0, 0.0, 0])
        a[0] += w * mx
        a[1] += w * my
        a[2] += w * math.cos(myaw)
        a[3] += w * math.sin(myaw)
        a[4] += w
        a[5] += 1

    def confirmed(self):
        res = {}
        for mid, (sx, sy, sc, ss, sw, n) in self._acc.items():
            if n < self.min_hits:
                continue
            res[mid] = {
                "room": ROOM_TABLE[mid],
                "x": sx / sw,
                "y": sy / sw,
                "yaw": math.atan2(ss, sc),
                "hits": n,
            }
        return res


class RoomTracker:
    """Reports a room after its door sign is seen a few frames in a row.

    This means the robot is at the door, not inside the room. Turning into a
    door at full speed gave 3-6 frames per marker, so 2 frames leaves some
    margin and still ignores one-off detections.
    """

    def __init__(self, confirm_frames=2, enter_dist=2.5):
        self.confirm_frames = confirm_frames
        self.enter_dist = enter_dist
        self._streak = {}
        self.current = None

    def update(self, observations):
        near = {o.marker_id for o in observations if o.dist < self.enter_dist}
        for mid in list(self._streak):
            if mid not in near:
                self._streak[mid] = 0

        changed = None
        for mid in near:
            self._streak[mid] = self._streak.get(mid, 0) + 1
            if self._streak[mid] == self.confirm_frames:
                room = ROOM_TABLE[mid]
                if room != self.current:
                    self.current = room
                    changed = room
        return changed
