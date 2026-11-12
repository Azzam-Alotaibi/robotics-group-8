# ArUco door markers and room identification

Owner: Kaiyu Feng. Branch: `kaiyu/aruco-room-id`.

## What it does

Each storage-room door has two ArUco markers (DICT_4X4_50, 0.15 m black square),
one on each side of the opening, on the corridor face of the wall at camera height.
The robot detects them with its camera, estimates where they are relative to the
robot, reports which room's door it is at, and builds a map of the markers from
the pose estimate it is given.

The robot only knows which marker id belongs to which room (`marker_ids.json`,
like reading a door sign). It never reads where the markers are. Marker positions
and the plant layout are used only to build the world and to evaluate.

## Using it from a controller

```python
from room_perception import RoomPerception

perception = RoomPerception(robot.getDevice("camera"), timestep)

while robot.step(timestep) != -1:
    update = perception.step(robot.getTime(), pose=(x, y, theta))
    if update is None:
        continue                      # no new frame this step
    for o in update.observations:     # markers seen in this frame, robot frame
        ...                           # o.marker_id, o.room, o.x, o.y, o.yaw, o.dist, o.err
    if update.new_door_room:          # set once, when a new door sign is confirmed
        ...

perception.door_room                  # last confirmed door sign, or None
perception.marker_map()               # {id: {room, x, y, yaw, hits}}
```

- `pose` is the estimated robot pose `(x, y, theta)` in metres and radians.
  Pass the localisation estimate, never ground truth. With `pose=None` markers
  are still detected but nothing is added to the map.
- Robot frame: x forward, y left, from the robot centre. `yaw` is the direction
  the marker faces; a marker seen head-on is at about 180 degrees.
- `door_room` means the robot is at that room's door, not inside it.
- `RoomPerception` enables the camera itself at about 200 ms
  (a multiple of the basic time step).

## Files

| File | Purpose |
|---|---|
| `controllers/turtlebot_controller/aruco_rooms.py` | detector, pose solver, `MarkerMap`, `RoomTracker` |
| `controllers/turtlebot_controller/room_perception.py` | the interface above |
| `controllers/turtlebot_controller/marker_ids.json` | id -> room, written by the placement tool |
| `controllers/turtlebot_controller/make_markers.py` | marker textures and Webots nodes |
| `tools/place_markers.py` | puts markers beside the doors of chosen rooms and writes a new world |
| `worlds/*_markers.json` | true marker poses, evaluation only |
| `controllers/turtlebot_controller/tests/` | synthetic accuracy test and end-to-end interface test |

## Placing markers

```bash
python3 tools/place_markers.py --rooms W01 --out worlds/aruco_door_test.wbt --robot-pose -28 11.5 3.14159
python3 tools/place_markers.py --out worlds/aruco_all_rooms.wbt     # all warehouse + quarantine rooms
```

Rooms and doors come from `docs/factory_scene/plant_layout.json`; walls come from
the base world. The tool stops if a marker would not sit fully on a wall.
The base world is never modified. It also sets the camera to 640x480.

## Tests

Run from `controllers/turtlebot_controller/`:

```bash
python3 tests/test_aruco_synthetic.py 640 480   # detector accuracy on rendered images
python3 tests/test_room_perception.py           # interface end to end with a fake camera
```

## Measured results

- Synthetic, 640x480, within 2.5 m (90 cases): max range error 3.3 cm,
  max lateral error 0.5 cm, max facing error 6.8 deg, no misses in view,
  mirrored markers never decoded. Facing direction can flip past about 3 m,
  so detections beyond 2.5 m are dropped.
- Camera resolution: at the Webots default 64x64 the range was 4% too long at
  0.9 m against the true pose. At 640x480 the error at 1.19 m was under 1 cm.
- Door test (W01, TurtleBot3, true pose from Webots): with the true heading the
  measured marker position matched within 1-2 cm and the facing within about 1 deg.
- Turning into the door at full speed (1 rad/s), each marker was in view for
  3-6 frames at 1.73-1.77 m. Room confirmation uses 2 consecutive frames within
  2.5 m; the map adds a marker after 3 sightings.

## Known limits

- Markers are only seen while turning towards a door; driving straight along
  the corridor they are edge-on to the camera.
- A single frame's facing angle can be off by several degrees while moving;
  the map averages sightings, weighted towards closer ones.
- Wheel odometry over-counted an in-place turn by about 11% (91.7 deg vs 82.5 deg
  true). Until localisation is connected, the marker map is in the odometry frame
  and inherits that drift.
- Marker height assumes the TurtleBot3 camera (0.15 m).
