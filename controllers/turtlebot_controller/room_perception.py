"""ArUco room perception in one object, for the other controllers to call.

Usage inside a Webots controller loop:

    from room_perception import RoomPerception

    perception = RoomPerception(robot.getDevice("camera"), timestep)
    while robot.step(timestep) != -1:
        update = perception.step(robot.getTime(), pose=(x, y, theta))
        if update is not None and update.new_door_room:
            print("at door of", update.new_door_room)

`pose` is the robot's estimated pose (x, y, theta) in metres and radians.
Pass the localisation estimate, never ground truth. It can be None, then
markers are still detected but not added to the marker map.
"""
from dataclasses import dataclass, field

from aruco_rooms import ArucoDetector, MarkerMap, RoomTracker, webots_gray

MARKER_SIZE = 0.15        # m, black square of the printed marker
CAMERA_OFFSET = (0.07, 0.0)  # m, camera ahead of the TurtleBot3 centre (see turtlebot_controller.py)
PERIOD = 0.2              # s, how often a frame is processed

# a marker is put on the map after 3 sightings; turning into a door at full
# speed gave 3-6 frames per marker in Webots
MIN_HITS = 3


@dataclass
class PerceptionUpdate:
    time: float
    observations: list = field(default_factory=list)  # aruco_rooms.Observation, robot frame
    new_door_room: str = None   # set only on the frame a new door sign is confirmed
    door_room: str = None       # last confirmed door sign, None until the first one

    def to_dict(self):
        return {
            "time": self.time,
            "door_room": self.door_room,
            "new_door_room": self.new_door_room,
            "observations": [
                {"id": o.marker_id, "room": o.room, "x": o.x, "y": o.y,
                 "yaw": o.yaw, "dist": o.dist, "reproj_px": o.err}
                for o in self.observations
            ],
        }


class RoomPerception:
    def __init__(self, camera, timestep, marker_size=MARKER_SIZE,
                 cam_offset=CAMERA_OFFSET, period=PERIOD, min_hits=MIN_HITS):
        self.camera = camera
        # only render as often as frames are processed, 640x480 every step is slow
        self.camera_period = timestep * max(1, round(period * 1000 / timestep))
        camera.enable(self.camera_period)
        self.period = period
        self.detector = ArucoDetector.from_webots(camera, marker_size, cam_offset)
        self.tracker = RoomTracker()
        self.map = MarkerMap(min_hits=min_hits)
        self._next = 0.0

    def describe(self):
        return (f"camera {self.camera.getWidth()}x{self.camera.getHeight()} px, "
                f"fov {self.camera.getFov():.4f} rad, every {self.camera_period} ms")

    def step(self, now, pose=None):
        """Process a frame if one is due. Returns a PerceptionUpdate, or None
        when nothing new was processed this step."""
        if now < self._next:
            return None
        self._next = now + self.period

        gray = webots_gray(self.camera)
        if gray is None:
            return None
        obs = self.detector.detect(gray)
        if pose is not None:
            for o in obs:
                self.map.add(o, pose)
        new_room = self.tracker.update(obs)
        return PerceptionUpdate(time=now, observations=obs,
                                new_door_room=new_room, door_room=self.tracker.current)

    @property
    def door_room(self):
        return self.tracker.current

    def marker_map(self):
        """Confirmed markers: {id: {room, x, y, yaw, hits}} in the frame the poses were given in."""
        return self.map.confirmed()
