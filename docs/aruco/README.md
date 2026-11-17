# ArUco door markers and room identification

Owner: Kaiyu Feng. Code in `perception/`; the step-by-step history is on the
branch `kaiyu/aruco-room-id`.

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

`opencv-python` (4.10 or later; tested with 4.10 and 5.0) and `numpy`, both in
the shared `requirements.txt`. Install them into the Python interpreter Webots
runs controllers with:

```bash
python3 -m pip install -r requirements.txt
```

Keep only one OpenCV package in that interpreter: `opencv-python`,
`opencv-contrib-python` and the `-headless` variants all install the same `cv2`
module and break each other if mixed. Any one of them works here.

## Using it from a controller

The package sits at the repository root, like `localisation/`, so a controller
puts the root on `sys.path` first:

```python
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from perception import RoomPerception

perception = RoomPerception(robot.getDevice("camera"), timestep)  # Pioneer3dx; robot="turtlebot3" for that one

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
  From the grid Markov localiser: `e = filter.estimate()`, then
  `pose=(e["x_m"], e["y_m"], e["theta_rad"])`. The marker map is then in the
  same map frame. Use one pose source throughout, since doorways found on the
  map are compared with later poses.
- Robot frame: x forward, y left, from the robot origin. `yaw` is the direction
  the marker faces; a marker seen head-on is at about 180 degrees.
- `door_room` means the robot is at that room's door, not inside it.
- `room` comes from door crossings (see below). It is None in the corridor and
  in rooms without markers.
- `RoomPerception` enables the camera itself at about 200 ms (a multiple of
  the basic time step) and processes a frame only on the steps the camera
  renders, so each image is paired with the pose of the same moment. This only
  works if `step()` is called on every time step. Create it before the main
  loop, as in the evaluation; creating it part way through a run was not tested.
- `robot_interface` also enables the camera, every time step. Whichever call
  comes last sets the rate; either way the frame processed is the one from
  that step, so creating `RoomPerception` after the device setup only means
  the camera renders less often.
- The project uses Pioneer3dx, which is the default. Camera mounts per robot
  are in `CAMERA_MOUNTS` in `room_perception.py`. The
  Pioneer3dx mount includes the body's resting nose-up pitch (see results).

## Files

| File | Purpose |
|---|---|
| `perception/aruco_rooms.py` | detector, pose solver, `MarkerMap`, `RoomTracker`, `RoomLocator` |
| `perception/room_perception.py` | the interface above, camera mounts |
| `perception/marker_ids.json` | id -> room, written by the placement tool |
| `perception/tests/` | detector, interface and whole-pipeline tests, Webots stand-in |
| `worlds/pharmaceutical_plant.wbt`, `worlds/textures/aruco_*.png` | the factory scene with the 22 door markers |
| `worlds/pharmaceutical_plant_markers.json` | their true poses, evaluation only |
| `tools/make_markers.py` | marker textures and Webots nodes |
| `controllers/aruco_eval/aruco_eval.py` | door-scan evaluation controller (either robot) |
| `tools/place_markers.py` | puts markers beside the doors of chosen rooms and writes a new world |
| `tools/analyse_door_scans.py` | turns evaluation logs into detection, accuracy and map numbers |
| `tools/marker_contrast.py` | marker brightness, noise estimate and detection on the saved door images |
| `worlds/aruco_eval_pioneer3dx.wbt` | evaluation world (the other evaluation worlds are rebuilt with the commands below) |
| `worlds/aruco_eval_*_markers.json`, `*_scans.json` | true marker poses and scan plans of every evaluation world, read by the analysis |
| `results/aruco/` | summary tables, the raw logs they were computed from, noise-free door images |

## Placing markers

```bash
python3 tools/place_markers.py --robot pioneer3dx --out worlds/<name>.wbt              # all warehouse + quarantine rooms
python3 tools/place_markers.py --robot pioneer3dx --rooms W01 --out worlds/<name>.wbt \
    --robot-pose -28 11.5 3.14159                                                       # one room, robot placed nearby
```

Rooms and doors come from `docs/factory_scene/plant_layout.json`; walls come from
the base world. Markers go at the robot's camera height. Doors to the outside
(named `*_external*` in the layout) get no markers, since they are never seen
from inside the plant. The tool stops if a marker would not sit fully on a wall,
or if `--robot` does not match the robot in the base world. It also sets the
camera to 640x480 and its `noise` field to `--noise` (default 0, none).
Markers already in the base world are taken out first, so the tool can be run
on the factory scene, which has them, without doubling them.

The factory scene itself was made with
`--base worlds/pharmaceutical_plant.wbt --out worlds/pharmaceutical_plant.wbt`:
this only added the 22 marker nodes (418 lines) and changed nothing else.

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

### With the grid Markov localiser's pose

The localiser on main (`localisation/grid_markov.py`) reports the most likely
cell of a 0.2 m grid and one of 36 heading bins (10 deg), in the frozen SLAM
map frame. `test_room_entry.py --grid-pose SD_CM SD_DEG` feeds RoomPerception
such a pose instead of odometry: the true pose plus gaussian noise, snapped to
the cell centre and heading bin. Pioneer3dx, 11 doors:

| pose | rooms right | door marker map error, median / max |
|---|---|---|
| odometry | 11/11 | 0.8 / 0.9 cm |
| grid, no extra noise | 11/11 | 7.0 / 13.7 cm |
| grid, 10 cm and 5 deg noise | 11/11 | 7.4 / 19.7 cm |

Room labels are unaffected; "entered" and "left" come about 0.1 m later
(0.46 m past the door line instead of 0.37 m). The marker map gets worse,
mostly from the +-5 deg heading steps: at 1.5-2 m, 5 deg moves a marker
13-17 cm. The noise in this test is independent per step, which lets the
median average much of it out; a real filter's error drifts and can stay on a
wrong cell, so the real map error may be larger. Not yet run with the actual
localiser.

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

`--standoff D` moves the turn start to D m from the wall (capped at half the
free space in front of the door; the plan records the distance used).
`--pass D` plans straight drives instead: parallel to the wall, D m out, from
3.5 m before the door centre to 3.5 m after it, at 0.3 and then 0.6 m/s. The
frame timing check in the analysis only uses turns: on straight drives the
detector's small range bias points partly along the motion, so an earlier pose
can look better than the right one (on the stand-in, where the timing is right
by construction, the best lag went from 0 to 2 as the bias was increased).

Several worlds can also be run one after another from a terminal (macOS path
shown); with `ARUCO_EVAL_QUIT=1` the controller quits Webots when it is done:

```bash
for w in aruco_eval_pioneer3dx aruco_eval_turtlebot3; do
  ARUCO_EVAL_QUIT=1 /Applications/Webots.app/Contents/MacOS/webots \
      --mode=fast --minimize --batch --stdout --stderr worlds/$w.wbt
done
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

The detector estimates the pixel noise on every frame from the image itself
(Immerkaer's method, logged as `noise_sd`) and blurs the frame before
detection when it is noisy: not below 12 grey levels, 3x3 Gaussian up to 20,
5x5 above. Results and the reason for this are under Results.

## Tests

Run from the repository root:

```bash
python3 perception/tests/test_aruco_synthetic.py 640 480 0.7854   # detector accuracy, TurtleBot3 camera
python3 perception/tests/test_aruco_synthetic.py 640 480 1.0472   # detector accuracy, Pioneer3dx camera
python3 perception/tests/test_room_perception.py                  # interface with a fake camera, both robots
python3 perception/tests/test_room_locator.py                     # room labels from door crossings, hand-made paths
python3 perception/tests/test_room_entry.py                       # scan, drive into every marked room and back, both robots
python3 perception/tests/test_room_entry.py --grid-pose 10 5      # the same with a grid-localiser-like pose
python3 perception/tests/test_eval_pipeline.py                    # whole evaluation chain on a Webots stand-in
python3 perception/tests/test_camera_noise.py                     # noise model and estimate, door scans with and without blurring (slow)
```

## Results

### Door scans in Webots (11 doors x 2 turn rates per robot)

Logs: `results/aruco/logs/aruco_eval_turtlebot3_20261116_154359.jsonl` and
`aruco_eval_pioneer3dx_20261116_154135.jsonl`; tables in `results/aruco/summary.csv`
(per robot and rate) and `runs.csv` (per door). Ranges below cover both rates.

| | TurtleBot3 | Pioneer3dx |
|---|---|---|
| Camera | 640x480, fov 0.7854 rad | 640x480, fov 1.0472 rad |
| Doors confirmed / wrong room | 22/22, 0 | 22/22, 0 |
| Detection recall / false positives | 100%, 0 | 100%, 0 |
| Marker position error, true pose (median, 95th) | 0.33-0.35, 0.71-0.77 cm | 0.36-0.53, 1.04-1.05 cm |
| Marker facing error (max) | 0.67 deg | 0.87 deg |
| Odometry heading error after the 240 deg turn | 24.0-24.1 deg | 0.001-0.056 deg |
| Marker map error, odometry pose (median, max) | 28.8-29.2, 56.6 cm | 1.1-1.2, 1.5 cm |
| Marker map facing error (max) | 17.8 deg | 0.31 deg |
| Robot displacement while turning (max) | 0.04 cm | 0.89 cm |

- Room identification and detection are the same on both robots. The camera
  pipeline is slightly more precise on TurtleBot3 (narrower field of view, so
  more pixels per marker).
- The large difference is odometry: TurtleBot3 over-counts in-place turns by
  about 11% (24 deg on a turn it measured as 240 deg, matching an earlier manual
  test: 91.7 deg measured, 82.5 deg true), which puts its marker map up to
  57 cm and 18 deg off. Pioneer3dx odometry stayed within 0.06 deg, so its
  map is within 1.5 cm. The project uses Pioneer3dx.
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

### Camera noise in Webots (Pioneer3dx, 11 doors x 2 turn rates)

Ranges cover both rates. "Before" is the detector without blurring and with a
mean marker map (logs `results/aruco/logs/aruco_eval_pioneer3dx_20261114_025011.jsonl`
and `..._20261116_132253`, `132406`, `132451`, `132602`, tables in
`results/aruco/noise_no_denoise/`). "After" is the current code (logs
`..._20261116_154135`, `154302`, `154317`, `154331`, `154344`, tables in
`results/aruco/noise/`).

| noise | doors confirmed, before / after | recall, before / after | position error p95, after | map error max, after | map facing error max, before / after |
|---|---|---|---|---|---|
| 0 | 22/22 / 22/22 | 1.00 / 1.00 | 1.04-1.05 cm | 1.5 cm | 0.3 / 0.3 deg |
| 0.05 | 22/22 / 22/22 | 1.00 / 1.00 | 1.6-1.7 cm | 1.9 cm | 1.0 / 1.1 deg |
| 0.10 | 22/22 / 22/22 | 0.90-0.93 / 1.00 | 3.2-4.0 cm | 3.8 cm | 17.9 / 1.7 deg |
| 0.15 | 17/22 / 22/22 | 0.49-0.50 / 1.00 | 5.8-5.9 cm | 5.1 cm | 27.1 / 2.6 deg |
| 0.20 | 6/22 / 22/22 | 0.26-0.27 / 0.98-0.99 | 7.0-8.4 cm | 5.2 cm | 13.2 / 4.0 deg |

No wrong rooms and no false detections at any level, before or after.

- Before, the failures were all at the doors whose markers face +x or -y.
  Measured on the noise-free camera images (`results/aruco/snaps/`, with
  `tools/marker_contrast.py`), those markers are
  in the shade: black 12, white 77 grey levels (contrast 65), against 27 and
  208 (contrast 181) for the ones facing -x. The grey-level noise is about
  0.67 x 255 x noise, i.e. 17, 26 and 34 at 0.10, 0.15 and 0.20, so the
  shaded markers drop below about four times the noise first.
- The noise estimate on the Webots noise 0.20 images was 31.6 (median), the
  same as for the noise-free images with the documented noise added offline
  (31.5), so the noise model in the docs matches what Webots does.
- On the 22 marker images saved at noise 0.20 the detector found 6 without
  blurring and 22 with it (`tools/marker_contrast.py` on
  `logs/snaps/aruco_eval_pioneer3dx_noise20`; these images are 27 MB so are not
  committed, running that world saves them again). Noise-free images estimate
  at 0.1-0.3 grey levels and are not blurred, so results without noise are
  unchanged.
- From 0.10 a few single frames still come out with the marker facing turned
  by about 80 deg (the two-way ambiguity of a flat marker's pose; up to 84 deg
  per frame). The map takes the median of the sightings, so these no longer
  move it: the map facing error stays at 4 deg or less. `RoomLocator` also
  takes the doorway direction from positions, not facings.
- Position error grows with noise (95th percentile 1.0 cm at 0 to 8.4 cm at
  0.20 per frame), but the median map stays within 5.2 cm.

Offline, `test_camera_noise.py` draws the markers as bright or dark as
measured in Webots. Without blurring it gives 10 and 7 doors at 0.15 and 4 and
3 at 0.20 (Webots: 10 and 7, 3 and 3), with blurring 11/11 at every level.
`test_room_entry.py --noise 0.1` and `--noise 0.2` give all 44 entries and exits on both robots.

### Distance from the wall and driving past (Pioneer3dx, no noise)

Logs `results/aruco/logs/aruco_eval_pioneer3dx_20261116_154135` (turns, 1.5 m),
`160614` (turns, 1.0 m), `160625`, `160647`, `161604` (passes 0.75, 1.0 and
1.5 m out); tables in `results/aruco/motion/`. Distances are from the wall
centre line. SEC was left out of the passes: a straight line past its door
runs into another wall.

| scan | out | rate or speed | doors confirmed | detectable frames | position error p95 | map error max |
|---|---|---|---|---|---|---|
| turn | 1.5 m | 0.5 / 1.0 rad/s | 11/11, 11/11 | 196, 99 | 1.04, 1.05 cm | 1.45, 1.51 cm |
| turn | 1.0 m | 0.5 / 1.0 rad/s | 11/11, 11/11 | 192, 98 | 0.46, 0.52 cm | 0.98, 1.06 cm |
| pass | 0.75 m | 0.3 / 0.6 m/s | 10/10, 10/10 | 47, 22 | 2.33, 2.34 cm | 0.92, 2.17 cm |
| pass | 1.0 m | 0.3 / 0.6 m/s | 10/10, 10/10 | 53, 22 | 2.32, 1.55 cm | 1.47, 2.78 cm |
| pass | 1.5 m | 0.3 / 0.6 m/s | 0/10, 0/10 | 0, 0 | - | - |

No wrong rooms in any run. On passes the robot also confirmed the next door
along the corridor 4 times (2 per speed, at both 0.75 and 1.0 m); those doors
were in view, so they are counted separately and not as wrong rooms.

- Turning in place works at both distances; 1.0 m halves the position error
  (bigger markers in the image).
- Driving past works up to 1.0 m from the wall. At 0.6 m/s there are only
  about 2 detectable frames per run (22 over 10 doors), and confirming a door
  needs 2 frames in a row, so there is no margin; 0.3 m/s gives about 5.
- At 1.5 m out, the middle of these 3 m corridors, nothing was detected. The
  markers are then 1.41 m to the side, so they only enter the 60 deg field of
  view from about 2.44 m ahead, 2.8 m away, where they are under the 42 px
  limit (about 2.0 m on this camera). At 1.0 m out the same sum gives 1.8 m,
  just inside.
- Pioneer3dx odometry over the 7 m drives was off by 0.4-0.6 cm (median) and
  under 0.001 deg; the robot stayed within 0.01 cm of the planned line.
- The corridors here are about 3 m wide, so a 2.0 m standoff is not possible:
  `--standoff 2.0` was capped at 1.5 m for every door but SEC.

So the robot should either stop in front of a door (1.0-1.5 m out) and turn
through it, or drive past at most 1.0 m from the wall, slowly. Driving down the
middle of the corridor does not see the doors.

### Distance from the wall and driving past (Pioneer3dx, no noise)

Logs `results/aruco/logs/aruco_eval_pioneer3dx_20261116_154135` (turns, 1.5 m),
`160614` (turns, 1.0 m), `160625`, `160647`, `161604` (passes 0.75, 1.0 and
1.5 m out); tables in `results/aruco/motion/`. Distances are from the wall
centre line. SEC was left out of the passes: a straight line past its door
runs into another wall.

| scan | out | rate or speed | doors confirmed | detectable frames | position error p95 | map error max |
|---|---|---|---|---|---|---|
| turn | 1.5 m | 0.5 / 1.0 rad/s | 11/11, 11/11 | 196, 99 | 1.04, 1.05 cm | 1.45, 1.51 cm |
| turn | 1.0 m | 0.5 / 1.0 rad/s | 11/11, 11/11 | 192, 98 | 0.46, 0.52 cm | 0.98, 1.06 cm |
| pass | 0.75 m | 0.3 / 0.6 m/s | 10/10, 10/10 | 47, 22 | 2.33, 2.34 cm | 0.92, 2.17 cm |
| pass | 1.0 m | 0.3 / 0.6 m/s | 10/10, 10/10 | 53, 22 | 2.32, 1.55 cm | 1.47, 2.78 cm |
| pass | 1.5 m | 0.3 / 0.6 m/s | 0/10, 0/10 | 0, 0 | - | - |

No wrong rooms in any run. On passes the robot also confirmed the next door
along the corridor 4 times (2 per speed, at both 0.75 and 1.0 m); those doors
were in view, so they are counted separately and not as wrong rooms.

- Turning in place works at both distances; 1.0 m halves the position error
  (bigger markers in the image).
- Driving past works up to 1.0 m from the wall. At 0.6 m/s there are only
  about 2 detectable frames per run (22 over 10 doors), and confirming a door
  needs 2 frames in a row, so there is no margin; 0.3 m/s gives about 5.
- At 1.5 m out, the middle of these 3 m corridors, nothing was detected. The
  markers are then 1.41 m to the side, so they only enter the 60 deg field of
  view from about 2.44 m ahead, 2.8 m away, where they are under the 42 px
  limit (about 2.0 m on this camera). At 1.0 m out the same sum gives 1.8 m,
  just inside.
- Pioneer3dx odometry over the 7 m drives was off by 0.4-0.6 cm (median) and
  under 0.001 deg; the robot stayed within 0.01 cm of the planned line.
- The corridors here are about 3 m wide, so a 2.0 m standoff is not possible:
  `--standoff 2.0` was capped at 1.5 m for every door but SEC.

So the robot should either stop in front of a door (1.0-1.5 m out) and turn
through it, or drive past at most 1.0 m from the wall, slowly. Driving down the
middle of the corridor does not see the doors.

## Known limits

- Driving past was only tested in straight lines parallel to the wall, with
  no camera noise. Paths that curve towards a door, and passes with noise,
  are not covered.
- The `other_doors` count in the analysis assumes a confirmed room whose
  markers were in view was seen correctly; a misread id that happens to name a
  door also in view would not be caught.
- Camera noise was the only sensor noise tested. The blur thresholds were set
  from these Webots images; a different camera or lighting may need them
  checked again (`noise_sd` is logged per frame).
- Room labels (`room`, `entered`, `left`) are tested offline only so far.
  They only cover marked rooms entered through their marked door; leaving
  through an unmarked opening would leave the label set.
- Until localisation is connected, the marker map is built in the odometry frame
  and inherits its drift (see the TurtleBot3 results).
- The Pioneer3dx pitch correction is a fixed calibration. If the robot's load or
  mounts change, re-measure it; the analysis prints the logged body pitch.
- Marker height follows the robot's camera height (0.15 m TurtleBot3, 0.35 m
  Pioneer3dx), so worlds have to be regenerated if the robot changes.
