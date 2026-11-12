# Pioneer3dx factory integration validation

Checked on 12 November 2026 against the project proposal. This change integrates
existing branches only. Temperature simulation, deliberate odometry noise and
the autonomous mapping/inspection algorithms remain unimplemented.

## Source history and preservation

The integration starts from GitHub `room-models` at
`e333150f76729cdfd6eaae3d60423b9045978a61` and merges GitHub
`letian/room-sensors-odometry` at `e4762356c6448dcaa56023ca3d04732524ca6b79`.
Both refs were fetched directly from `Azzam-Alotaibi/robotics-group-8`.
The university remote and original local branches were left unchanged.

Run `python3 scripts/validate_factory_integration.py` from the repository root.
The script compares against those pinned commits and checks:

- Factory world content before the robot is identical apart from its two PROTO
  imports, organisation into containers with identity transforms, and ten cone colliders
  replaced by supported cylinders. Visible cone
  geometry is unchanged; each cylinder retains the cone's radius and height.
- Factory textures are byte-identical. Room and doorway metadata is identical;
  only `robot_start` height changes from the stale 0.16 m to 0.0975 m.
- Both original worlds, Letian's two controllers, handoff and samples are unchanged.
- Retained controllers parse as Python. The factory selects `robot_interface`.
- A conservative 0.35 m radius spawn envelope clears all 786 collision shapes
  checked in XY. The nearest projection is `ADM_service_lintel`, 1.39 m from
  the axle centre, leaving 1.04 m beyond the envelope. This calculation includes
  overhead geometry and overbounds rotated cylinders with spheres.

The spawn is `(-34, -13.5, 0.0975)` m, with zero yaw, in the service corridor.
The [R2025a Pioneer3dx definition](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/robots/adept/pioneer3/protos/Pioneer3dx.proto)
confirms 0.0975 m wheel radius, wheel anchors at y=+/-0.165 m and the expected
motor/encoder names. The extension slot is an untransformed Group.
The [R2025a Hokuyo definition](https://raw.githubusercontent.com/cyberbotics/webots/R2025a/projects/devices/hokuyo/protos/HokuyoUrg04lx.proto)
confirms the sensor contract. Mounts match the controller's JSON metadata.

## Webots runtime

Webots ran successfully outside the execution sandbox. Inside the sandbox,
even `--help` aborted with an incompatible processor/NEON error.
The actual integrated factory ran with its unchanged `robot_interface` using
`--batch --mode=fast --minimize --stdout --stderr` for 40 wall-clock seconds.
Webots selected `/opt/homebrew/bin/python3` for the controller.

The generated log contained 1,300 samples between simulation times 1.056 and
167.328 seconds. All samples had 667 LiDAR entries, available camera image
buffers, finite encoder readings and strictly increasing timestamps.
The last scan contained 294 finite ranges. Metadata reported one LiDAR layer,
4.18879 rad field of view, 0.06 to 4.096 m range, a 640 x 480 camera,
32 ms simulation steps and 128 ms logging intervals. The stationary controller
reported READY. Camera image content was not visually inspected.

Letian's unchanged `sensor_check` ran in a temporary copy of the factory and
reached its 90-degree target, then stopped at encoder heading 90.46 degrees.
A separate test-only supervisor measured pose and contacts. It is not part of
the shipping world or controller. See `integration_runtime_summary.json`.

## Cone collision fix verification

A fresh temporary copy of the corrected factory ran in Webots for 20 wall-clock
seconds. No unsupported Cone collision warnings appeared. The controller
produced 480 samples, each with 667 LiDAR entries and an available camera image
buffer. The static preservation and spawn checks passed after allowing exactly
the ten collider substitutions. The LiDAR casing physics warning remains.

## Scene Tree grouping verification

The factory's 1,000 environment nodes are organised under ENVIRONMENT, with
FLOORS_AND_WALLS, LABELS_AND_ROUTES, SHELVES_AND_STORAGE and
EQUIPMENT_AND_FURNITURE containers. FLOORS_AND_WALLS is a static Solid with
locked TRUE, which prevents dragging it or its descendants. The other containers
are Groups. The robot remains unlocked at the top level.
The preservation check compares complete node contents independently of order
and indentation. The robot block is unchanged from the cone-fix commit.
A temporary copy loaded in Webots without errors or skipped-node warnings and
produced 527 samples with camera image buffers and 667-entry LiDAR scans.
The LiDAR casing physics warning remains.

## Floor and wall lock verification

The locked container loaded in Webots and the Scene Tree showed locked TRUE.
The simulation stepped for 5.024 seconds, the controller reported READY and the
camera overlay displayed the corridor. Preservation and spawn checks passed.
Camera and robot spawn fields on disk still match the committed starting poses.
The local preference that suppressed save prompts for viewpoint/drag changes
was disabled, and the expected save prompt appeared on reload. Accidental
in-memory changes were discarded without saving them into the world.

## Warnings and limits

The original integration run reported ten unsupported Cone bounding objects.
The follow-up collision fix replaces these with cylinders of the same radius
and height, preserving the visible cones. The cylinders conservatively fill
the space around the tapered surfaces. The LiDAR's disabled casing physics
produced its expected warning.
A graphics driver warning reported an unloadable texture. Asset preservation
was checked, but complete visual correctness is not established by this run.

This integration does not claim all-doorway traversal, keyboard driving
coverage, braking validation, scan-to-map alignment, full-route return,
SLAM accuracy or temperature behaviour. Historical factory validation JSON
files and `legacy_robot_notes.txt` describe older configurations and must not
be treated as tests of this Pioneer3dx integration.
