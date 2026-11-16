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

## Dependencies

`opencv-python` (4.10 or later; tested with 4.10 and 5.0) and `numpy`, listed in
`requirements.txt` at the repository root. Install them into the Python
interpreter Webots runs controllers with:

```bash
python3 -m pip install -r requirements.txt
```

Keep only one OpenCV package in that interpreter: `opencv-python`,
`opencv-contrib-python` and the `-headless` variants all install the same `cv2`
module and break each other if mixed. Any one of them works here.

## Using it from a controller

```python
from room_perception import RoomPerception

perception = RoomPerception(robot.getDevice("camera"), timestep, robot="turtlebot3")  # or "pioneer3dx"

while robot.step(timestep) != -1:                 # call step() on every time step
    update = perception.step(robot.getTime(), pose=(x, y, theta))
    if update is None:
        continue                      # no new frame this step
    for o in update.observations:     # markers seen in this frame, robot frame
        ...                           # o.marker_id, o.room, o.x, o.y, o.yaw, o.dist, o.err, o.side_px
    if update.new_door_room:          # set once, when a new door sign is confirmed
        ...
    if update.entered:                # set once, when the robot has gone into a room
        ...
    if update.left:                   # set once, when it has come back out
        ...

perception.door_room                  # last confirmed door sign, or None
perception.room                       # marked room the robot is in, or None
perception.marker_map()               # {id: {room, x, y, yaw, hits}}
```

- `pose` is the estimated robot pose `(x, y, theta)` in metres and radians.
  Pass the localisation estimate, never ground truth. With `pose=None` markers
  are still detected but nothing is added to the map and `room` is not tracked.
- Robot frame: x forward, y left, from the robot origin. `yaw` is the direction
  the marker faces; a marker seen head-on is at about 180 degrees.
- `door_room` means the robot is at that room's door, not inside it.
- `room` comes from door crossings (see below). It is None in the corridor and
  in rooms without markers.
- `RoomPerception` enables the camera itself at about 200 ms (a multiple of
  the basic time step) and processes a frame only on the steps the camera
  renders, so each image is paired with the pose of the same moment. This only
  works if `step()` is called on every time step.
- Camera mounts per robot are in `CAMERA_MOUNTS` in `room_perception.py`. The
  Pioneer3dx mount includes the body's resting nose-up pitch (see results).

## Files

| File | Purpose |
|---|---|
| `controllers/turtlebot_controller/aruco_rooms.py` | detector, pose solver, `MarkerMap`, `RoomTracker`, `RoomLocator` |
| `controllers/turtlebot_controller/room_perception.py` | the interface above, camera mounts |
| `controllers/turtlebot_controller/marker_ids.json` | id -> room, written by the placement tool |
| `controllers/turtlebot_controller/make_markers.py` | marker textures and Webots nodes |
| `controllers/turtlebot_controller/tests/` | detector, interface and whole-pipeline tests, Webots stand-in |
| `controllers/aruco_eval/aruco_eval.py` | door-scan evaluation controller (either robot) |
| `tools/place_markers.py` | puts markers beside the doors of chosen rooms and writes a new world |
| `tools/analyse_door_scans.py` | turns evaluation logs into detection, accuracy and map numbers |
| `worlds/aruco_eval_<robot>.wbt` | evaluation worlds with all markers |
| `worlds/aruco_eval_<robot>_markers.json` | true marker poses, evaluation only |
| `worlds/aruco_eval_<robot>_scans.json` | door-scan plan, evaluation only |
| `results/aruco/` | summary tables and the raw logs they were computed from |

## Placing markers

```bash
python3 tools/place_markers.py --robot pioneer3dx --out worlds/<name>.wbt              # all warehouse + quarantine rooms
python3 tools/place_markers.py --robot turtlebot3 --rooms W01 --out worlds/<name>.wbt \
    --robot-pose -28 11.5 3.14159                                                       # one room, robot placed nearby
```

Rooms and doors come from `docs/factory_scene/plant_layout.json`; walls come from
the base world. Markers go at the robot's camera height. Doors to the outside
(named `*_external*` in the layout) get no markers, since they are never seen
from inside the plant. The tool stops if a marker would not sit fully on a wall,
or if `--robot` does not match the robot in the base world. It also sets the
camera to 640x480 and its `noise` field to `--noise` (default 0, none). The
base world is never modified.

`marker_ids.json` is rewritten every run, so generate every world in use with
the same set of rooms, otherwise ids map to the wrong rooms.

## Which room the robot is in

Seeing a door sign only says the robot is at that door. To know it is inside,
`RoomLocator` uses the two markers of a door once both are on the marker map:
they sit either side of the opening and face out of the room, so the line
between them is the doorway and their facing direction says which side is the
room. The robot has entered when its pose passes that line between the two
markers, against the facing direction, and is more than 0.3 m past it; it has
left when it passes back the same way. Crossing the line beyond the markers
(through the wall, which only happens with a bad pose) does not count, and
moving back and forth inside the 0.3 m band changes nothing.

Markers of the same room are paired into a door if they are at most 3 m apart
(the marked doors here are 1.8-2.3 m wide). The doorway direction comes from
the two mapped positions; the mapped facings only decide which side is the
room and have to be within 60 deg of the doorway normal, because with a noisy
camera they can be tens of degrees off (see camera noise below) while the
positions stay within a few centimetres.
The doorway is in the marker map's frame, so the pose used later to cross it
has to be in the same frame (the localisation estimate for both).

Offline results:

- `test_room_locator.py`: 10 paths (straight in and out on doors facing all
  three directions, the narrower SEC door, entering at 40 deg off centre, one
  room after another, nosing into a door and backing out, driving along the
  corridor past doors, crossing through the wall, standing in the doorway).
  All give the right events with the exact map, with the map off by up to 5 cm
  and 3 deg, with 5 cm pose noise added (20 seeds each), and with the mapped
  facings off by up to 45 deg. One mapped marker is not treated as a door, nor
  are two markers on walls at right angles, and the 22 evaluation markers pair
  into 11 doors, one per room.
- `test_room_entry.py`: on the Webots stand-in, both robots scan each of the
  11 doors, turn to it on odometry, drive 1.5 m in and reverse out. All 22
  entries and 22 exits are reported, with the robot 0.37 m inside at "entered"
  and 0.34 m outside at "left" (true pose).

## Comparing robots

`--eval` builds an evaluation world: the robot runs `aruco_eval`, which moves
to a start pose 1.5 m in front of every marked door, settles for 1 s, and turns
240 deg clockwise in place through the door direction, at 0.5 and then 1.0 rad/s.
It logs the true pose, body pitch, odometry and every processed frame to `logs/`,
and on the first rate saves the camera image when it points at each door marker
to `logs/snaps/<world>/`.
Odometry starts from the true start pose of each scan, as a localiser would.
Supervisor access is used only by this harness, to move the robot and log the
true pose; perception still only sees the camera image and odometry.

To reproduce the results below (base worlds taken from fixed commits):

```bash
git show e58bb6c:worlds/pharmaceutical_plant.wbt > /tmp/base_turtlebot3.wbt   # room-models, TurtleBot3
git show fb180a1:worlds/pharmaceutical_plant.wbt > /tmp/base_pioneer3dx.wbt   # main, Pioneer3dx
python3 tools/place_markers.py --robot turtlebot3 --base /tmp/base_turtlebot3.wbt --out worlds/aruco_eval_turtlebot3.wbt --eval
python3 tools/place_markers.py --robot pioneer3dx --base /tmp/base_pioneer3dx.wbt --out worlds/aruco_eval_pioneer3dx.wbt --eval
# open each world in Webots R2025a and run until "aruco_eval: done, 22 runs", then
python3 tools/analyse_door_scans.py logs/aruco_eval_turtlebot3_<time>.jsonl logs/aruco_eval_pioneer3dx_<time>.jsonl --out results/aruco
```

## Camera noise

The Webots Camera `noise` field adds gaussian noise with standard deviation
`noise * 255` to each colour channel (Webots R2025a reference, Camera node);
after the grey conversion that is about 0.67 of it. To run the door scans at a
noise level on Pioneer3dx:

```bash
git show fb180a1:worlds/pharmaceutical_plant.wbt > /tmp/base_pioneer3dx.wbt
python3 tools/place_markers.py --robot pioneer3dx --base /tmp/base_pioneer3dx.wbt \
    --out worlds/aruco_eval_pioneer3dx_noise10.wbt --eval --noise 0.10
# run it in Webots until "aruco_eval: done, 22 runs", then
python3 tools/analyse_door_scans.py logs/aruco_eval_pioneer3dx_<time>.jsonl ... --out results/aruco/noise
```

The noise worlds are not committed (`.gitignore`); the command above rebuilds
them. Their `_scans.json` and `_markers.json` are kept, since the analysis
reads them.

## Tests

Run from `controllers/turtlebot_controller/`:

```bash
python3 tests/test_aruco_synthetic.py 640 480 0.7854   # detector accuracy, TurtleBot3 camera
python3 tests/test_aruco_synthetic.py 640 480 1.0472   # detector accuracy, Pioneer3dx camera
python3 tests/test_room_perception.py                  # interface with a fake camera, both robots
python3 tests/test_room_locator.py                     # room labels from door crossings, hand-made paths
python3 tests/test_room_entry.py                       # scan, drive into every marked room and back, both robots
python3 tests/test_eval_pipeline.py                    # whole evaluation chain on a Webots stand-in
python3 tests/test_camera_noise.py                     # noise model, then door scans at each noise level (slow)
```

## Results

### Door scans in Webots (11 doors x 2 turn rates per robot)

Logs: `results/aruco/logs/aruco_eval_turtlebot3_20261114_024921.jsonl` and
`aruco_eval_pioneer3dx_20261114_025011.jsonl`; tables in `results/aruco/summary.csv`
(per robot and rate) and `runs.csv` (per door). Ranges below cover both rates.

| | TurtleBot3 | Pioneer3dx |
|---|---|---|
| Camera | 640x480, fov 0.7854 rad | 640x480, fov 1.0472 rad |
| Doors confirmed / wrong room | 22/22, 0 | 22/22, 0 |
| Detection recall / false positives | 100%, 0 | 100%, 0 |
| Marker position error, true pose (median, 95th) | 0.33-0.35, 0.71-0.77 cm | 0.36-0.53, 1.04-1.05 cm |
| Marker facing error (max) | 0.67 deg | 0.87 deg |
| Odometry heading error after the 240 deg turn | 24.0-24.1 deg | 0.001-0.056 deg |
| Marker map error, odometry pose (median, max) | 28.9-29.2, 56.6 cm | 1.0-1.2, 1.5 cm |
| Robot displacement while turning (max) | 0.04 cm | 0.89 cm |

- Room identification and detection are the same on both robots. The camera
  pipeline is slightly more precise on TurtleBot3 (narrower field of view, so
  more pixels per marker).
- The large difference is odometry: TurtleBot3 over-counts in-place turns by
  about 11% (24 deg on a turn it measured as 240 deg, matching an earlier manual
  test: 91.7 deg measured, 82.5 deg true), which puts its marker map up to
  57 cm off. Pioneer3dx odometry
  stayed within 0.06 deg, so its map is within 1.5 cm.
- Frame timing: placing each detection with the true pose of the same step gives
  0.3 cm (TurtleBot3) and 0.5 cm (Pioneer3dx) median error; using the pose 1, 2
  or 3 steps earlier gives 2.8, 5.4, 8.0 cm and 3.2, 6.1, 9.0 cm. Each image is
  paired with the pose of its own step.

### Pioneer3dx camera mount

With the camera assumed at (0.15, 0, 0.25) on a level body, every marker came
out 1.44 cm too far forward (range sd 0.37 cm; log
`aruco_eval_pioneer3dx_20261114_023740.jsonl`). The true orientation showed the
body resting 2.22 deg nose-up on its rear caster, which moves the camera back by
about 1 cm. With the mount corrected for that pitch, the forward bias fell to
+0.45 cm, the 95th percentile position error from 2.0 to 1.0 cm and the worst
map error from 2.4 to 1.5 cm. The body pitch logged over the whole corrected run
had a median of 2.21 deg, confirming the value used.

### Detector

- Small markers give unreliable poses (the facing direction can flip). Over
  1,050 synthetic detections on both cameras there were no failures once the
  longest marker edge was at least 40 px, so detections under 42 px are
  dropped. That limit is about 2.8 m on the TurtleBot3 camera and 2.0 m on the
  Pioneer3dx camera.
- Synthetic, 640x480, kept detections: TurtleBot3 max range error 3.3 cm,
  facing 6.8 deg; Pioneer3dx 2.4 cm, 1.9 deg. Mirrored markers never decoded.
- Range comes out slightly long, by +0.3 to +0.5 cm in Webots and +0.26 to
  +0.88 cm on the offline renders, varying by about +-1 cm with distance. Corner
  localisation on anti-aliased edges makes markers look slightly smaller. It is
  left uncorrected.
- The detector misses a marker whose black square is closer than about 19 px
  to the image edge.
- At the Webots default 64x64 camera the range was 4% too long at 0.9 m; at
  640x480 the error at 1.19 m was under 1 cm (manual test against the true pose).

### Camera noise, offline (Webots stand-in)

`test_camera_noise.py`, Pioneer3dx, 11 doors at each turn rate, wheels not
slipping. Ranges cover both rates.

| noise | doors confirmed / wrong | recall | false pos | position error p95, max | facing error max | map error max |
|---|---|---|---|---|---|---|
| 0 | 22/22, 0 | 1.00 | 0 | 1.7-1.9, 2.3 cm | 1.7 deg | 1.1 cm, 0.6 deg |
| 0.05 | 22/22, 0 | 0.96-0.99 | 0 | 1.7-2.0, 2.4 cm | 1.7 deg | 1.3 cm, 0.6 deg |
| 0.10 | 22/22, 0 | 0.95-0.99 | 0 | 1.7-2.0, 3.7 cm | 4.2 deg | 1.3 cm, 1.2 deg |
| 0.15 | 22/22, 0 | 1.00 | 0 | 2.7-3.3, 9.4 cm | 85 deg | 1.2 cm, 14.6 deg |
| 0.20 | 22/22, 0 | 1.00 | 0 | 5.1-5.9, 9.9 cm | 85 deg | 3.4 cm, 31.8 deg |

- Doors are confirmed with the right room at every level and there are no
  false detections. Positions stay within a few centimetres.
- From 0.15 a few detections come out with the marker facing turned by about
  80 deg (the facing error column), about 1-2% of them. This is
  the two-way ambiguity of a flat marker's pose: with noisy corners the wrong
  solution sometimes fits slightly better. These drag the averaged facing on
  the map by up to 32 deg, which is why `RoomLocator` takes the doorway
  direction from positions rather than facings.
- `test_room_entry.py 0.1` and `0.2` still give all 44 entries and exits on
  both robots.
- One noise seed per level, so differences in recall under 5% are not
  meaningful. The Webots runs are still to do.

## Known limits

- Markers are only seen while turning towards a door; driving straight along
  the corridor they are edge-on to the camera.
- Only in-place turns were evaluated in Webots. Odometry while driving and
  passing doors at speed are not covered yet, and camera noise has only been
  run offline.
- Room labels (`room`, `entered`, `left`) are tested offline only so far.
  They only cover marked rooms entered through their marked door; leaving
  through an unmarked opening would leave the label set.
- Until localisation is connected, the marker map is built in the odometry frame
  and inherits its drift (see the TurtleBot3 results).
- The Pioneer3dx pitch correction is a fixed calibration. If the robot's load or
  mounts change, re-measure it; the analysis prints the logged body pitch.
- Marker height follows the robot's camera height (0.15 m TurtleBot3, 0.35 m
  Pioneer3dx), so worlds have to be regenerated if the robot changes.
