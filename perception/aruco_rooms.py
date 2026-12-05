"""ArUco detection and room identification.

The detector doesn't depend on Webots, it just takes a grayscale image,
so it can be tested on its own.
"""
import json
import math
import os
import warnings
from dataclasses import dataclass

import cv2
import numpy as np

ARUCO_DICT = cv2.aruco.DICT_4X4_50

# noise estimate; the grey sd is about 0.67 * 255 * the Webots camera noise field
LAPLACE_DIFF = np.array([[1, -2, 1], [-2, 4, -2], [1, -2, 1]], np.float32)
NOISE_BLUR_FROM = 12.0    # grey levels, between camera noise 0.05 (8.6) and 0.10 (17)
NOISE_BLUR_5_FROM = 20.0  # between 0.10 (17) and 0.15 (25)

# marker id -> room code, written by tools/place_markers.py
# (the robot knows this table, not where the markers are)
ROOM_TABLE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "marker_ids.json")


def load_room_table(path=ROOM_TABLE_FILE):
    if not os.path.exists(path):
        # place_markers.py imports this before it has written the table;
        # with no table every marker is ignored rather than given a room
        warnings.warn(f"{path} not found, no marker ids known")
        return {}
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
                 cam_offset=(0.0, 0.0), min_side_px=42, max_dist=None, max_err=2.0, denoise=True):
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
        self.denoise = denoise
        self.noise_sd = 0.0   # grey-level noise estimated on the last frame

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

    @staticmethod
    def estimate_noise(gray):
        """Sd of pixel noise in grey levels (Immerkaer 1996). Flat walls make
        up most of the image, so edges barely move it."""
        h, w = gray.shape
        r = cv2.filter2D(gray.astype(np.float32), -1, LAPLACE_DIFF)[1:-1, 1:-1]
        return math.sqrt(math.pi / 2) * float(np.abs(r).sum()) / (6 * (w - 2) * (h - 2))

    def smooth(self, gray):
        # On Webots images with added camera noise, markers in the shade
        # (half the doors) stopped decoding from noise 0.10. Blurring first
        # brought them back; 3x3 kept poses closer at 0.10, 5x5 decoded more
        # above that. Below 0.10 every marker decoded anyway and blurring only
        # cost accuracy, so those images are left alone.
        self.noise_sd = self.estimate_noise(gray)
        if self.noise_sd < NOISE_BLUR_FROM:
            return gray
        k = 3 if self.noise_sd < NOISE_BLUR_5_FROM else 5
        return cv2.GaussianBlur(gray, (k, k), 0)

    def detect(self, gray):
        if self.denoise:
            gray = self.smooth(gray)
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
    combines repeated sightings. The pose must come from localisation.

    Uses the median of the sightings rather than the mean: with a noisy
    camera a few percent of poses come out with the facing turned by ~80 deg
    (a flat marker's pose has two near solutions), and the median ignores them.
    """

    def __init__(self, min_hits=3, agree_hits=2, agree_m=0.15, agree_deg=20.0):
        self.min_hits = min_hits
        # A short pass can give only two frames of a sign. Two sightings that
        # agree on position and facing are as strong as three loose ones; a
        # one-off or a flipped-facing solution still cannot confirm a marker.
        self.agree_hits = min(agree_hits, min_hits)
        self.agree_m = agree_m
        self.agree_rad = math.radians(agree_deg)
        self._obs = {}  # id -> list of (x, y, yaw) in the map frame

    def _agrees(self, seen):
        if len(seen) < self.agree_hits:
            return False
        xs, ys, yaws = zip(*seen)
        spread = max(math.hypot(a - c, b - d) for a, b in zip(xs, ys) for c, d in zip(xs, ys))
        turn = max(abs(math.atan2(math.sin(a - b), math.cos(a - b))) for a in yaws for b in yaws)
        return spread <= self.agree_m and turn <= self.agree_rad

    def add(self, obs, pose):
        px, py, pth = pose
        c, s = math.cos(pth), math.sin(pth)
        mx = px + c * obs.x - s * obs.y
        my = py + s * obs.x + c * obs.y
        self._obs.setdefault(obs.marker_id, []).append((mx, my, pth + obs.yaw))

    def confirmed(self):
        res = {}
        for mid, seen in self._obs.items():
            if len(seen) < self.min_hits and not self._agrees(seen):
                continue
            xs, ys, yaws = zip(*seen)
            # median angle around the mean direction, so it doesn't break at +-pi
            ref = math.atan2(sum(map(math.sin, yaws)), sum(map(math.cos, yaws)))
            off = float(np.median([math.atan2(math.sin(a - ref), math.cos(a - ref)) for a in yaws]))
            res[mid] = {
                "room": ROOM_TABLE[mid],
                "x": float(np.median(xs)),
                "y": float(np.median(ys)),
                "yaw": math.atan2(math.sin(ref + off), math.cos(ref + off)),
                "hits": len(seen),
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


class RoomLocator:
    """Tracks which marked room the robot is in, from door crossings.

    A door is the two mapped markers of one room either side of the opening.
    The doorway is the line between them and they face out of the room, so the
    robot is inside once it has passed between them against their facing
    direction, and outside again once it passes back. Uses the same pose frame
    as the marker map. None means not inside any marked room.
    """

    def __init__(self, max_span=3.0, band=0.3, max_facing_err=60.0, exit_band=None):
        self.max_span = max_span   # widest marker pair counted as one door, m
        # mapped facings can be off by tens of degrees with a noisy camera, so
        # the doorway direction comes from the positions and facing only has
        # to agree roughly with it
        self.max_facing_err = max_facing_err
        self.band = band           # how far past the door line counts as through it, m
        self.exit_band = band if exit_band is None else exit_band
        if not math.isfinite(self.exit_band) or not 0 <= self.exit_band <= band:
            raise ValueError('exit_band must be finite and between zero and band')
        self._sides = {}           # (id, id) -> [side, crossed since then]
        self._last = None
        self.current = None

    @staticmethod
    def doors(marker_map, max_span, max_facing_err=60.0):
        """Pairs each room's markers into doors: (ids, room, mid, along, normal)."""
        by_room = {}
        for mid, m in marker_map.items():
            by_room.setdefault(m["room"], []).append(mid)
        doors = []
        for room, ids in by_room.items():
            pairs = []
            for i, a in enumerate(ids):
                for b in ids[i + 1:]:
                    ma, mb = marker_map[a], marker_map[b]
                    span = math.hypot(mb["x"] - ma["x"], mb["y"] - ma["y"])
                    if not 0 < span <= max_span:
                        continue
                    ux, uy = (mb["x"] - ma["x"]) / span, (mb["y"] - ma["y"]) / span
                    # normal to the doorway, on the side the markers face
                    nx, ny = -uy, ux
                    if nx * (math.cos(ma["yaw"]) + math.cos(mb["yaw"])) \
                            + ny * (math.sin(ma["yaw"]) + math.sin(mb["yaw"])) < 0:
                        nx, ny = -nx, -ny
                    lim = math.cos(math.radians(max_facing_err))
                    if all(math.cos(m["yaw"]) * nx + math.sin(m["yaw"]) * ny > lim for m in (ma, mb)):
                        pairs.append((span, a, b, (ux, uy), (nx, ny)))
            used = set()
            for span, a, b, (ux, uy), normal in sorted(pairs):
                if a in used or b in used:
                    continue
                used |= {a, b}
                ma, mb = marker_map[a], marker_map[b]
                doors.append((tuple(sorted((a, b))), room,
                              ((ma["x"] + mb["x"]) / 2, (ma["y"] + mb["y"]) / 2),
                              (ux, uy, span), normal))
        return doors

    def update(self, marker_map, pose):
        """Returns (entered, left) room codes for this update, either can be None."""
        x, y = pose[0], pose[1]
        last, self._last = self._last, (x, y)
        entered = left = None
        doors = self.doors(marker_map, self.max_span, self.max_facing_err)
        for key, room, (cx, cy), (ux, uy, span), (fx, fy) in doors:
            s = float((x - cx) * fx + (y - cy) * fy)   # > 0 on the corridor side
            state = self._sides.get(key)
            if state is None:
                # first time this door is known: note the side, 0 if too close to tell
                side = 0 if abs(s) <= self.band else (1 if s > 0 else -1)
                self._sides[key] = [side, False]
                continue
            # did the robot pass the door line between the markers since last time?
            if last is not None:
                s0 = (last[0] - cx) * fx + (last[1] - cy) * fy
                if s0 * s < 0 or (s == 0 and s0 != 0):
                    k = s0 / (s0 - s)
                    px, py = last[0] + k * (x - last[0]), last[1] + k * (y - last[1])
                    t = (px - cx) * ux + (py - cy) * uy
                    if abs(t) <= span / 2:
                        state[1] = True
            # Entry needs the full hysteresis band. Once a room is occupied,
            # clear its label promptly after a witnessed outward crossing;
            # retaining it for the entry band mislabels corridor readings.
            threshold = self.exit_band if self.current == room and s > 0 else self.band
            if abs(s) <= threshold:
                continue
            side = 1 if s > 0 else -1
            if side != state[0] and state[0] != 0 and state[1]:
                if side < 0:
                    entered = self.current = room
                else:
                    left = room
                    if self.current == room:
                        self.current = None
            state[0], state[1] = side, False
        return entered, left
