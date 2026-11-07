PHARMACEUTICAL PLANT - ROBOTICS SIMULATION
Group 8 | 7 November 2026

QUICK START
Open worlds/pharmaceutical_plant.wbt in Webots R2025a.
Use the configured Webots Python 3 interpreter; no additional Python packages
are needed. The default controller is factory_robot_interface.
Run, wait one second, click the 3D view, then hold W/S to move or A/D to turn.
Steering follows a vehicle convention: W+A curves left, S+A reverses with
the rear moving left and the nose rotating right. D gives the opposite turn.
A/D without W/S rotate in place. Directions are robot-relative, not screen-relative.
Hold SHIFT for 1.5 m/s travel or CTRL for precision 0.2 m/s; normal speed is 1.2 m/s.
Release movement keys or press Space to stop. Show the camera using
Overlays > Camera Devices > camera. Logs are written to logs/ at project root.
The robot starts at (-34, -13.5, 0.16) m in the service corridor, facing +X.

SCOPE
A conceptual, single-storey, non-sterile oral solid dosage finished-product
plant for robot exploration, SLAM and inspection research. It covers material
receipt through finished-product dispatch, with staff, laboratory and utility
support. It is not a replica of a specific plant or a commissioned GMP design.
The roof is omitted to allow an overview. Doors are open passages with lintels;
interlocked leaves, differential pressure and access permissions are not modeled.

FUNCTIONAL LAYOUT
- 112 x 56 m overall floor and external dock/staff aprons.
- 62 functional spaces, including 20 personnel/material airlocks.
- 82 modeled passage openings.
- Three main horizontal corridors: material transfer, personnel, service.
- Ten processing suites P01-P10 with separate personnel and material buffers.
- Warehousing: raw quarantine, released raw materials, packaging materials,
  finished-goods quarantine, released finished goods and dispatch assembly.
- Dedicated sampling booth, secure store, returns/recall and rejected holds.
- Receiving and dispatch loading bays with external openings.
- Initial changing/final gowning, chemical and microbiological QC laboratories,
  dirty equipment washing, clean equipment hold, retained samples and QA/IPC.
- Reception/admin, washrooms, break room, HVAC, water/compressed air,
  electrical plant, maintenance, waste, spares and cleaning-material stores.
- 15 three-level shelving units with stocked boxes, plus pallets and cabinets.
Room codes and names are shown on floor labels and in factory_floorplan.svg.
The plan and plant_layout.json are reference/evaluation artifacts; the robot
controller does not consume these files as prior map or ground truth.

PROCESS REPRESENTATION
Representative wet-granulation tablet branch:
Receipt -> quarantine -> sampling/QC release -> raw-material storage ->
P01 dispensing/weighing -> P02 wet granulation -> P03 drying/milling ->
P04 final blending -> P05 compression -> P07 coating -> P08 bulk holding ->
P09 primary packaging -> P10 secondary packaging -> finished-goods quarantine ->
QA release -> released finished goods/dispatch assembly -> loading bay.
Alternative capsule branch: P04 -> P06 capsule filling -> P08, then packaging.
This is a selected illustrative route. Not every product uses wet granulation,
and capsule filling is not a serial operation after tablet compression.

EQUIPMENT
Simplified static collision geometry represents dispensing booths/balances,
granulators, fluid-bed dryers, mills, IBC bins, tablet/capsule machines, coating
drums, tanks, packaging machines/conveyors, lab benches, instruments, AHUs,
electrical cabinets and utility tanks. It is not manufacturer CAD.
There is no simulated product chemistry, machine throughput, conveyor product
motion, temperature field, actual refrigeration, validated HVAC or pressure
cascade. Named controlled-temperature/stability rooms are geometric zones only.
Closed-loop robotic navigation, SLAM, localisation and ArUco are not added.

SENSORS AND CONTROLLER
FactoryInspectionRobot is an approximately 1.04 x 0.78 m industrial inspection
AMR with two powered wheels and two passive ball casters. Wheel radius is
0.16 m; wheel separation is 0.68 m. It replaces Pioneer3dx in this world only.
Normal / SHIFT-fast / CTRL-precision speeds are 1.2 / 1.5 / 0.2 m/s. Normal
turn rate is 0.8 rad/s, reduced to 0.4 rad/s in precision mode. Wheel acceleration
is limited to 8 rad/s^2. The initial view is a close overhead tracking view.
Combined linear/angular commands are scaled together to respect the actual
motor velocity limit (10 rad/s). Fast turns can therefore travel below 1.5 m/s.
Device names remain left wheel, right wheel, left wheel sensor, right wheel
sensor, lidar and camera. LiDAR: HokuyoUrg04lx, 667 rays, about 240 degrees and
4.1 m maximum range. Camera: 640 x 480, horizontal FOV 1.0472 rad.
LiDAR mount is (0.28, 0, 0.42) m; camera mount is (0.36, 0, 0.50) m relative
to the axle frame, with identity rotations. The robot initially settles from
z=0.16 m. Logging metadata and encoder odometry use the new wheel dimensions.
Odometry starts at zero in the initial robot frame. With 32 ms steps, logs are
written every 128 ms (about 7.8 Hz). Directional protection checks a rectangular
1.04 x 0.78 m footprint with 0.06 m padding against native lidar point-cloud
returns. Predicted braking sweeps include requested and measured motion.
Nearby side walls do not block straight travel when the path is clear.
Safe motion away from an existing close return remains possible. Reverse is
limited to 0.2 m/s because the rear sector is blind. This is a manual-driving
aid, not full obstacle avoidance; low objects outside the scan plane are unseen.
Console states distinguish IDLE, READY, REVERSE SLOW, PATH BLOCKED and SCAN NOT READY.
Schema v2 logs retain requested commands and guard decisions for diagnosis.
VERIFICATION
- Generated equipment does not intersect walls under conservative box checks.
- Spawn and all 62 room goals are connected on a 0.25 m grid with 0.66 m
  horizontal clearance; all 82 doorway test endpoints are clear.
- A separate Webots copy physically crossed all 82 openings independently.
  All targets were reached with zero recorded contacts above 0.05 m elevation.
- LiDAR: 667 rays, 298 finite readings at the initial sensor-check pose.
- Camera: nonuniform 640 x 480 frame; both encoders returned finite readings.
- Door tests reset the robot between crossings and use true pose only in the
  test harness. This does not establish end-to-end SLAM-based navigation.
- A separate preview copy was loaded and stepped for 0.96 s. Final visual-only
  floor/label changes do not change physical collision geometry.
See geometric_validation.json and runtime_validation.json for the test results.
The user's existing scenes and controller were preserved.

FILES AND DEPENDENCIES
worlds/pharmaceutical_plant.wbt and worlds/factory_textures/: runnable scene.
controllers/factory_robot_interface/factory_robot_interface.py: current driving/logging.
controllers/factory_robot_interface/motion_guard.py: directional braking protection.
protos/FactoryInspectionRobot.proto: enlarged robot geometry and wheel physics.
worlds/robotics.wbt: retained original TurtleBot3 project world.
factory_floorplan.svg: zoomable departmental plan and conceptual batch flow.
plant_layout.json: room and doorway metadata for evaluation/reference.
Official PROTO files are pinned to Webots R2025a URLs; internet/cache may be
needed on first opening. No real pharmaceutical product data is included.

DESIGN REFERENCES
European Commission, EU GMP Chapter 3 (functional segregation and premises):
https://health.ec.europa.eu/document/download/18d76565-137b-41d2-a602-794527f708c1_en?filename=chapter_3.pdf
Syntegon, processing of oral solid dosages (unit-operation/equipment references):
https://www.syntegon.com/solutions/pharma-solid-osd/
CRB, oral solid dosage manufacturing overview (process variability):
https://www.crbgroup.com/insights/pharmaceuticals/oral-solid-dosage-manufacturing
These references inform the conceptual zoning and equipment selection; they do
not endorse or validate this generated floor plan.


ROBOT UPGRADE CHECKS
The larger robot passed all 82 independent doorway crossings with zero
recorded contacts above 0.05 m. Measured steady speeds were approximately
0.600 and 1.000 m/s. The normal controller produced a valid sensor log and
the SHIFT/CTRL key-decoding cases passed. A close-follow preview was exported.
The sampling bench moved 0.2 m toward its rear wall and the dispensing booth
moved 0.2 m left to preserve conservative clearance for the larger vehicle.
See upgraded_robot_runtime_validation.json and upgraded_robot_geometric_validation.json.
DIRECTIONAL GUARD FIX
The old global minimum-range stop could lock forward, reverse and turning
when only a side wall was close. It has been replaced by braking-sweep checks.
Six synthetic directional cases passed. All 82 doorway crossings passed with
the new guard active, with no contacts recorded above 0.05 m. A front-wall
approach stopped without contact and a subsequent reverse command retreated
0.69 m. The actual shipping controller also loaded, enabled point clouds and
wrote schema-v2 sensor logs. See directional_guard_validation.json.
Generated room-label textures now use 512 x 256 pixels to avoid automatic
power-of-two resizing warnings. The lidar physics=NULL warning concerns its
nonphysical sensor casing; it is unrelated to guard decisions.
Restart the controller to load the updated Python files. Reload the world
if needed to refresh cached textures.

STEERING CHECKS
Vehicle-style reverse yaw mapping passed nine key cases and six physical
Webots maneuvers with the directional guard active and no elevated contacts.
See steering_validation.json. Restart the controller to apply the mapping.

SPEED UPDATE CHECKS
Normal speed is now 1.2 m/s and SHIFT-fast speed is 1.5 m/s. Measured steady
speeds were 1.200 and 1.500 m/s, with braking distances of 0.544 and 0.855 m
in the test world. Both front-wall approaches stopped without elevated
contacts. The directional guard remains active and extends its braking sweep
with speed. CTRL precision and the 0.2 m/s reverse limit remain unchanged.
Fast turn commands are scaled to the wheel velocity limit. Six steering
maneuvers, nine key cases and four wheel-limit cases passed.
See speed_validation.json. Restart the controller to use the new speeds.
