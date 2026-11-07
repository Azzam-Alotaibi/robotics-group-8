# Robotics Group 8

Group robotics project using Webots.

The project targets Python 3.15.2, recorded in `.python-version` for compatible Python version managers. Install that version and run `python3 --version` to check your terminal. Webots may use a different Python interpreter, so check its controller output or configuration separately.

This repository is the project root. Add Webots worlds in `worlds/`, robot controllers in `controllers/`, and custom robot definitions in `protos/` as the project develops.

Commit simulation worlds, controller source code, PROTO files, and required assets. Local Webots GUI settings and generated build files are ignored.

## Pharmaceutical factory room models

Open `worlds/pharmaceutical_plant.wbt` in Webots R2025a. The 112 x 56 m
conceptual factory contains 62 functional spaces, 82 passage openings,
production suites, airlocks, laboratories, storage areas and three-level shelves.
The existing `worlds/robotics.wbt` is retained.

The custom `FactoryInspectionRobot` uses the Python `factory_robot_interface`
controller. Click the 3D view to drive: W/S moves, A/D steers, and Space stops.
Normal forward speed is 1.2 m/s; hold Shift for 1.5 m/s or Ctrl for 0.2 m/s
precision. Reverse is limited to 0.2 m/s. Steering follows a vehicle convention:
S+A moves the rear left while the nose turns right; A/D alone rotate in place.

The controller provides encoder odometry, LiDAR/camera access, directional
braking protection and JSONL logging to the ignored `logs/` directory. This
manual driving aid has a rear blind sector. Autonomous navigation, SLAM,
localisation and temperature simulation are not implemented by this scene.

See the [setup and model guide](docs/factory_scene/README.txt),
[floor plan](docs/factory_scene/factory_floorplan.svg), and
[latest speed and braking checks](docs/factory_scene/speed_validation.json).
The factory layout is a conceptual robotics environment, not a validated GMP design.
