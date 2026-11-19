PHARMACEUTICAL PLANT WITH PIONEER3DX

CURRENT SHARED CONTROLLER
The factory now runs --slam --rooms. M saves a stopped SLAM snapshot; H freezes
the learned map and starts Grid Markov localisation. N/B start the known-map
uniform/adaptive inspection prototype after a successful handoff. See
docs/integration.md for clearance checks, partial-result states and limitations.
The temperature field/receiver and adjustable odometry/LiDAR noise are present.
E starts frontier exploration. worlds/pharmaceutical_plant_autonomous.wbt
chains exploration, stopped map handoff, inspection and return. The factory
configuration uses sparse graph optimisation and a bounded Grid Markov window.
worlds/inspection_demo_autonomous.wbt provides a smaller automatic example.
See docs/autonomy.md for paired layout experiments, source manifests, metrics
and the separately reported full-factory validation outcomes.
The scope/verification sections below describe the original scene integration.

QUICK START
Open worlds/pharmaceutical_plant.wbt in Webots R2025a with Python 3 configured.
The active robot is Pioneer3dx with the robot_interface controller.
Wait one second, click the 3D view, hold W/S to move and A/D to turn.
Release keys or press Space to stop. Speed is 0.12 m/s and turn rate 0.5 rad/s.
A always commands counterclockwise yaw, including while reversing.
There are no Shift/Ctrl speed modes. Directional braking protection is enabled.
Camera overlay: Overlays > Camera Devices > camera.
Logs are timestamped schema-v1 JSONL files in the ignored logs/ directory.

SCENE TREE
The robot remains at the top level as DEF INSPECTION_ROBOT.
Collapse DEF ENVIRONMENT to hide the factory objects. Inside it:
- FLOORS_AND_WALLS: floor, room floor patches, walls, lintels and partitions.
- LABELS_AND_ROUTES: room labels, corridor markings and route arrows.
- SHELVES_AND_STORAGE: racks, shelf bases, stocked boxes, pallets and cartons.
- EQUIPMENT_AND_FURNITURE: process machines, benches, cabinets and utilities.
FLOORS_AND_WALLS is a locked static Solid container. Its descendants remain
selectable but cannot be dragged in the 3D view. Unlock its locked field in the
Scene Tree for deliberate movement. The other containers are Group nodes.
All containers have identity transforms; object positions, appearance and
collision shapes are unchanged. The robot remains independently movable.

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

ROBOT AND SENSOR CONTRACT
Spawn: (-34, -13.5, 0.0975) m in the service corridor, yaw zero, facing +X.
Pioneer3dx uses two driven wheels and a passive caster. Wheel radius is
0.0975 m and axle separation is 0.33 m, matching both Letian controllers.
A conservative 0.35 m radius envelope is used for static spawn clearance.
The official body collision bounds are approximately x=[-0.267, 0.179] m,
y=[-0.2, 0.2] m relative to the axle frame, including the top discs.
The camera mount is (0.15, 0, 0.25) m, identity rotation, 640 x 480,
horizontal FOV 1.0472 rad. The LiDAR mount is (0, 0, 0.3) m,
identity rotation, HokuyoUrg04lx with physics disabled for its casing.
The extension slot has no additional transform. Camera and LiDAR are above
the chassis; their nominal world heights at spawn are 0.3475 and 0.3975 m.
Device names: left wheel, right wheel, left wheel sensor, right wheel sensor,
lidar, camera. The robot is not a supervisor. Odometry starts at zero after
settling and uses wheel increments only, without world ground truth.
At 32 ms steps, samples are logged every 128 ms. Images are not saved.
The simple proximity stop blocks all motion below 0.35 m or without valid
ranges. Its rear blind sector and low obstacles remain limitations.

VALIDATION AND HISTORY
See integration_validation.md for checks of this integration and runtime limits.
The older *_validation.json reports and legacy_robot_notes.txt describe earlier
robots and controllers. They do not establish Pioneer3dx doorway traversal,
braking performance or sensor accuracy in the factory.
plant_layout.json retains room and doorway metadata; only robot_start height
has changed to match the Pioneer3dx. Textures and visible factory geometry are
unchanged. Ten cone collision shapes now use enclosing cylinders with the same
radius and height because Webots does not support Cone bounding objects.
These conservative colliders also occupy space around each tapered cone.
worlds/robotics.wbt retains its original TurtleBot3Burger and default controller.
worlds/temperature_mapping.wbt retains Letian's original sensor baseline.
Unused FactoryInspectionRobot, factory_robot_interface and turtlebot_controller
assets were removed. No retained scene selects those controllers.
Letian's sensor_check, handoff and sample recordings are retained unchanged.
See ../letian-handoff.txt for log fields and the original observed sensor tests.
No deliberate odometry noise, temperature sensor/field, ArUco, SLAM, localisation
or autonomous navigation is added by this integration.
