# Temperature hotspot mapping

Terms used in the environment and sensor handoff.

## Language

**Factory scene**:
The conceptual pharmaceutical environment used for robot integration.

**Sensor baseline**:
The existing manual driving, sensor observation and wheel odometry setup.
It does not include autonomous mapping or temperature inspection.

**Odometry frame**:
The robot's initial pose after settling, with forward x, left y and upward z.
It is distinct from the factory's world frame.

**Temperature field**:
The hidden static spatial temperature distribution planned for local sampling.
Room labels alone do not define temperature readings.

**SLAM map**:
The occupancy map learned from the robot's laser scans while estimating its
trajectory. Its origin is the robot pose at the first observation.

**Frozen map**:
A completed SLAM map that the localisation component uses without changing it.

**Loop closure**:
A recognised return to a previously observed place that constrains the robot's
earlier and current poses together.
