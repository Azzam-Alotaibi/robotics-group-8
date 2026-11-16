# Robotics Group 8

## Localisation component

The fixed-map Grid Markov component and its tests are described in
[docs/localisation.md](docs/localisation.md). This addition includes synthetic
evaluation and a separate Webots test scene; factory integration with the
learned SLAM map remains pending. The baseline integration notes below describe
the original shared scene.

Webots and Python project for autonomous temperature hotspot mapping.

## Integrated factory scene

Open `worlds/pharmaceutical_plant.wbt` in Webots R2025a. The 112 x 56 m
factory retains 62 functional spaces, 82 passage openings, shelves, textures
and room metadata from `room-models`. Its active robot is Letian's Pioneer3dx
with the `robot_interface` Python controller.

Click the 3D view after the one-second settling period. Hold W/S to move at
0.12 m/s, A/D to turn at 0.5 rad/s, or Space to stop. Releasing keys stops.
The controller provides wheel encoder odometry, 2D LiDAR, camera access and
timestamped schema-v1 JSONL logs in `logs/`. The proximity stop is a basic
manual driving aid with a rear blind sector, not autonomous navigation.

See the [factory guide](docs/factory_scene/README.txt),
[floor plan](docs/factory_scene/factory_floorplan.svg), and
[integration validation](docs/factory_scene/integration_validation.md).
Older factory validation reports apply to superseded robot configurations.
The factory is a conceptual research environment, not a validated GMP design.

## Retained baselines

`worlds/temperature_mapping.wbt` retains Letian's Pioneer3dx room scene.
`worlds/robotics.wbt` retains the original TurtleBot3Burger world and its
built-in default controller. Pioneer3dx controllers cannot be assigned to the
TurtleBot without adapting device names and dimensions.

[Letian's handoff](docs/letian-handoff.txt), `controllers/sensor_check/` and
`data/samples/` are preserved. Selecting `sensor_check` on a Pioneer3dx starts
an automatic 90-degree turn test. Old samples are not recordings of the factory.

## Scope and setup

The proposal calls for noisy odometry, a local temperature sensor and a hidden
static 2D temperature field. These remain future work, as do ArUco, SLAM,
Grid Markov localisation, autonomous navigation and sampling policies.
This branch integrates the existing scene and sensors only.

Configure a working Python 3 interpreter in Webots. The controllers use only
the standard library and Webots' controller module. `.python-version` retains
the inherited 3.15.2 pin; it is not evidence that this interpreter was validated.
Official PROTO URLs are pinned to R2025a and need internet access or a cache.
Generated recordings, GUI settings and Python build files are ignored.
