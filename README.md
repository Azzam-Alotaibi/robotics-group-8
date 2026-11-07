# Robotics Group 8

Group robotics project using Webots.

The project targets Python 3.15.2, recorded in `.python-version` for compatible Python version managers. Install that version and run `python3 --version` to check your terminal. Webots may use a different Python interpreter, so check its controller output or configuration separately.

This repository is the project root. Add Webots worlds in `worlds/`, robot controllers in `controllers/`, and custom robot definitions in `protos/` as the project develops.

Commit simulation worlds, controller source code, PROTO files, and required assets. Local Webots GUI settings and generated build files are ignored.

## Room, sensors and odometry baseline

Open `worlds/temperature_mapping.wbt` in Webots R2025a for Letian's one-corridor,
one-storage-room scene with a three-level shelf. This additional scene uses
Pioneer3dx; the existing `worlds/robotics.wbt` and its TurtleBot3Burger are retained.
The added controllers target Pioneer3dx and cannot be attached to TurtleBot3
without adapting device names and robot geometry.

The default `robot_interface` Python controller provides keyboard driving,
encoder odometry, LiDAR/camera access and timestamped JSONL recording. Click the
3D view and hold W/S to move or A/D to turn; release the keys or press Space to
stop. The basic proximity stop is not a navigation or obstacle-avoidance system.
New recordings go to the ignored `logs/` directory. Two recorded examples are
included under `data/samples/`.

See [the handoff guide](docs/letian-handoff.txt) for setup, sensor names, frames,
log fields, observed checks and integration limitations. SLAM, Grid Markov
localisation, temperature sampling and ArUco detection are not implemented by
this baseline. Scan alignment and full-route return have not been verified.