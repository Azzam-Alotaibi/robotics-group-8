"""ArUco room perception wrapped up for the other controllers.

    from perception import RoomPerception   # with the project root on sys.path

    perception = RoomPerception(robot.getDevice("camera"), timestep)
    while robot.step(timestep) != -1:
        update = perception.step(robot.getTime(), pose=(x, y, theta))

Call step() on every time step. pose is the estimated pose (m, rad), not
ground truth; with pose=None markers are still detected but not mapped, and
the room the robot is in is not tracked.
"""
import math
from dataclasses import dataclass, field

from .aruco_rooms import ArucoDetector, MarkerMap, RoomLocator, RoomTracker, Observation, webots_gray

MARKER_SIZE = 0.15   # m, black square of the printed marker
PERIOD = 0.2         # s, roughly how often a frame is processed

# Pioneer3dx body tilts nose-up on its rear caster, measured in Webots
PIONEER_PITCH_DEG = 2.22

# Camera position relative to the robot origin: forward, left, height above floor.
CAMERA_MOUNTS = {
    # extensionSlot sits at (-0.03, 0, 0.153) in TurtleBot3Burger.proto and the
    # camera at (0.1, 0, 0) in it; origin is on the floor
    "turtlebot3": (0.07, 0.0, 0.153),
    # extensionSlot is at the origin (axle height) and the camera at (0.15, 0, 0.25)
    # on the body; the body pitch moves the camera back about 1 cm
    "pioneer3dx": (0.15 * math.cos(math.radians(PIONEER_PITCH_DEG))
                   - 0.25 * math.sin(math.radians(PIONEER_PITCH_DEG)),
                   0.0,
                   0.0949 + 0.15 * math.sin(math.radians(PIONEER_PITCH_DEG))
                   + 0.25 * math.cos(math.radians(PIONEER_PITCH_DEG))),
}

# sightings before a marker goes on the map (a door turn gives 3-6 frames)
MIN_HITS = 3


@dataclass
class PerceptionUpdate:
    time: float
    observations: list = field(default_factory=list)  # aruco_rooms.Observation, robot frame
    new_door_room: str = None   # set only on the frame a new door sign is confirmed
    door_room: str = None       # last confirmed door sign, None until the first one
    room: str = None            # marked room the robot is in, None outside them
    entered: str = None         # set only on the frame the robot went into a room
    left: str = None            # set only on the frame it came back out

    def to_dict(self):
        return {
            "time": self.time,
            "door_room": self.door_room,
            "new_door_room": self.new_door_room,
            "room": self.room,
            "entered": self.entered,
            "left": self.left,
            "observations": [
                {"id": o.marker_id, "room": o.room, "x": o.x, "y": o.y,
                 "yaw": o.yaw, "dist": o.dist, "reproj_px": o.err, "side_px": o.side_px}
                for o in self.observations
            ],
        }


class RoomPerception:
    def __init__(self, camera, timestep, robot="pioneer3dx", marker_size=MARKER_SIZE,
                 period=PERIOD, min_hits=MIN_HITS):
        if robot not in CAMERA_MOUNTS:
            raise ValueError(f"unknown robot {robot!r}, expected one of {sorted(CAMERA_MOUNTS)}")
        self.robot = robot
        self.camera = camera
        # only process the steps the camera renders on, so image and pose match
        self.every = max(1, round(period * 1000 / timestep))
        self.camera_period = timestep * self.every
        camera.enable(self.camera_period)
        self._steps = 0
        fwd, left, _ = CAMERA_MOUNTS[robot]
        self.detector = ArucoDetector.from_webots(camera, marker_size, (fwd, left))
        self.min_hits = min_hits
        self.reset()

    def reset(self):
        """Forget door signs, the marker map and the room, e.g. between test runs."""
        self.tracker = RoomTracker()
        self.map = MarkerMap(min_hits=self.min_hits)
        self.locator = RoomLocator(exit_band=0.05)
        # Estimated poses in the current map frame, so a door confirmed after
        # the robot crossed it can still explain that crossing (as below).
        self._poses = []
        self._confirmed_ids = frozenset()

    def describe(self):
        return (f"{self.robot}: camera {self.camera.getWidth()}x{self.camera.getHeight()} px, "
                f"fov {self.camera.getFov():.4f} rad, every {self.camera_period} ms, "
                f"markers kept from {self.detector.min_side_px} px")

    def step(self, now, pose=None):
        """Call every time step. Returns a PerceptionUpdate when a new frame
        was processed, otherwise None."""
        self._steps += 1
        if self._steps % self.every:
            return None

        gray = webots_gray(self.camera)
        if gray is None:
            return None
        obs = self.detector.detect(gray)
        entered = left = None
        if pose is not None:
            for o in obs:
                self.map.add(o, pose)
            confirmed = self.map.confirmed()
            self._poses.append(tuple(pose))
            if frozenset(confirmed) != self._confirmed_ids:
                entered, left = self._relocate(confirmed)
            else:
                entered, left = self.locator.update(confirmed, pose)
        new_room = self.tracker.update(obs)
        return PerceptionUpdate(time=now, observations=obs,
                                new_door_room=new_room, door_room=self.tracker.current,
                                room=self.locator.current, entered=entered, left=left)

    @property
    def door_room(self):
        return self.tracker.current

    @property
    def room(self):
        """Marked room the robot is in, from door crossings, or None."""
        return self.locator.current

    def marker_map(self):
        """Confirmed markers: {id: {room, x, y, yaw, hits}} in the frame the poses were given in."""
        return self.map.confirmed()

    def restore_history(self, history):
        """Rebuild door mapping/crossings in the final optimised SLAM frame.

        Each item contains a corrected pose and saved robot-frame observations.
        No camera images, layout metadata or simulator positions are required.
        Use the final confirmed door map for the entire trajectory so doors
        first confirmed after a crossing can still explain that crossing.
        """
        self.reset()
        for item in history:
            observations = [Observation(**o) for o in item['observations']]
            for observation in observations:
                self.map.add(observation,item['pose'])
            self.tracker.update(observations)
        self._poses = [tuple(item['pose']) for item in history]
        self._relocate(self.map.confirmed())

    def _relocate(self, confirmed):
        """Replay the stored pose trail through the current confirmed doors.

        Uses only estimated poses and camera-derived markers in one map frame.
        Returns (entered, left) relative to the room before the replay.
        """
        before = self.locator.current
        self.locator = RoomLocator(exit_band=0.05)
        for pose in self._poses:
            self.locator.update(confirmed, pose)
        self._confirmed_ids = frozenset(confirmed)
        after = self.locator.current
        if after == before:
            return None, None
        return after, before
